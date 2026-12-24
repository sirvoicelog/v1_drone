#pragma once
#include <array>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <type_traits>

//Command Structure
namespace cmd {

// ESP-NOW v1 payload limit. comms.cpp static_asserts that this matches the SDK.
constexpr size_t kLinkMaxPayload = 250;

// A device address (the Wi-Fi STA MAC). Same type as sendq::Message::dest.
constexpr size_t kMacLen = 6;
using Mac = std::array<uint8_t, kMacLen>;

// A usable destination for one device: not 00:00:00:00:00:00, and the group bit is
// clear, which excludes both multicast and the broadcast address FF:FF:FF:FF:FF:FF.
inline bool is_unicast(const Mac &m)
{
    if (m[0] & 0x01) return false;
    for (uint8_t b : m) if (b != 0) return true;
    return false;
}

constexpr uint8_t kVersion = 2;   // bump when an existing enum value or body layout changes meaning: boards that disagree then drop each other's packets (rx_bad_packet) instead of misreading them. Adding a new value needs no bump: old firmware just drops it
constexpr size_t  kTagLen  = 0;       // becomes 8 when the tag is added
constexpr size_t  kMaxBody = 160;     // largest body is TofBody (132)

// 0 is deliberately invalid so a zeroed buffer can't decode as a command.
enum class Cmd : uint8_t {
    Motion = 1, SensorReq = 2, Log = 3, Config = 4, MotionRaw = 5, SensorData = 6, Heartbeat = 7, Test = 8,
};

constexpr size_t kNumCmds = 9;   // array size for per-Cmd tables (Cmd values 1..8)
static_assert(static_cast<size_t>(Cmd::Test) < kNumCmds, "kNumCmds too small for Cmd");
enum class TestType : uint8_t {
    Test = 1, Ramp = 2, Corner = 3, BiasCorner = 4,   // Test: 1 s spin. Ramp: all motors up until motion. Corner: one motor at a time. BiasCorner: the same with the other three held near lift
    Liftoff = 5,   // all motors up, scaled by the live motor strengths, until it moves; tipping cuts, a level lift hovers briefly
    Accept  = 6,   // answer "y" to the liftoff test's "apply est?": store the proposed motor strengths
    Decline = 7,   // answer "n": forget the proposal
};
enum class HeartbeatType : uint8_t { Request = 1, Send = 2 };
enum class MotionType : uint8_t {
    Prearm = 1, Arm = 2, Disarm = 3, Cut = 4, Launch = 5, Land = 6, Hover = 7,
    SetAltitude = 8, SetYaw = 9, MoveTo = 10, AbsMoveTo = 11
};
enum class SensorType   : uint8_t { Imu = 1, Flow = 2, Tof = 3, Uwb = 4, Voltage = 5, Temp = 6 };
enum class SensorAction : uint8_t { RequestData = 1, Restart = 2 };
enum class LogType      : uint8_t { Info = 1, Warning = 2, Error = 3 };
enum class ConfigType   : uint8_t { SetParam = 1, GetParam = 2, Reset = 3 };

// Run-time tunable values, the `key` of SetParam / GetParam. Each one lives in cfg:: as a non-constexpr
// value (see config.hpp, "Live-tunable values").
enum class Param : uint8_t {
    MotorStrength1 = 1, MotorStrength2 = 2, MotorStrength3 = 3, MotorStrength4 = 4,   // relative thrust of motor m1..m4, 1.0 = average
};

// One setpoint per packet, all axes together, so a lost packet is replaced whole.
enum class MotionRawType : uint8_t {
    SetRates    = 1,   // Float4: roll, pitch, yaw rate (deg/s), thrust (0..1)
    SetAttitude = 2,   // Quat5:  qw qx qy qz, thrust (0..1)
    SetVelocity = 3    // Float4: vx, vy, vz (m/s, body frame), yaw rate (deg/s)
};

struct __attribute__((packed)) Header {
    uint8_t  version;
    Cmd      cmd;
    uint8_t  sub;
    uint32_t counter;
};
static_assert(sizeof(Header) == 7, "Header layout changed");

// Controller -> drone bodies
struct __attribute__((packed)) Float1    { float f; };
struct __attribute__((packed)) Float4    { float f[4]; };
struct __attribute__((packed)) Quat5     { float q[4]; float thrust; };
struct __attribute__((packed)) SensorSel { uint8_t sensor; };
struct __attribute__((packed)) ParamKey  { uint8_t key; };
struct __attribute__((packed)) SetParamBody { uint8_t key; float value; };   // key is a Param

// Drone -> controller bodies (t_ms = drone uptime)
struct __attribute__((packed)) LogBody    { uint8_t len; char text[24]; };
struct __attribute__((packed)) ImuBody    { uint32_t t_ms; float acc[3]; float gyro[3]; float rpy[3]; };
struct __attribute__((packed)) FlowBody   { uint32_t t_ms; int32_t dist_mm; uint8_t range_q; uint8_t flow_q; float vx, vy; };
struct __attribute__((packed)) TofBody    { uint32_t t_ms; uint16_t mm[64]; };   // 0 = invalid zone
struct __attribute__((packed)) ScalarBody { uint32_t t_ms; float value; };       // volts or deg C

static_assert(sizeof(Float4)     == 16,  "Float4 layout");
static_assert(sizeof(Quat5)      == 20,  "Quat5 layout");
static_assert(sizeof(SetParamBody) == 5, "SetParamBody layout");
static_assert(sizeof(LogBody)    == 25,  "LogBody layout");
static_assert(sizeof(ImuBody)    == 40,  "ImuBody layout");
static_assert(sizeof(FlowBody)   == 18,  "FlowBody layout");
static_assert(sizeof(TofBody)    == 132, "TofBody layout");
static_assert(sizeof(ScalarBody) == 8,   "ScalarBody layout");
static_assert(sizeof(TofBody) <= kMaxBody, "kMaxBody too small");

// A parsed packet. The body is a raw copy; read it with get<T>().
// Receive side only: comms::on_recv creates these, control consumes them.
struct Message {
    Header  h{};
    uint8_t body[kMaxBody]{};
    size_t  body_len = 0;
    int64_t rx_us    = 0;   // esp_timer time of arrival, stamped by comms::on_recv
    Mac     src{};          // sender's MAC, stamped by comms::on_recv: reply to THIS

    template <typename T> T get() const
    {
        static_assert(std::is_trivially_copyable<T>::value, "T must be trivially copyable");
        static_assert(sizeof(T) <= kMaxBody, "T too large");
        T v{};
        if (body_len >= sizeof(T)) std::memcpy(&v, body, sizeof(T));   // memcpy: no alignment assumptions
        return v;
    }
};


constexpr size_t kMaxPacket = sizeof(Header) + kMaxBody + kTagLen;
static_assert(kMaxPacket <= kLinkMaxPayload, "packet exceeds link payload limit");

// Heartbeat goes both ways.
constexpr bool for_drone(Cmd c)
{
    return c == Cmd::Motion || c == Cmd::MotionRaw || c == Cmd::Config ||
           c == Cmd::SensorReq || c == Cmd::Heartbeat || c == Cmd::Test;
}
constexpr bool for_controller(Cmd c)
{
    return c == Cmd::SensorData || c == Cmd::Log || c == Cmd::Heartbeat;
}

// Body length for a valid (cmd, sub), or -1 if the pair doesn't exist.
// No `default:` in the switches, so the compiler warns if an enum value is
// added and forgotten here.
constexpr int body_size(Cmd c, uint8_t sub)
{
    switch (c) {
    case Cmd::Motion:
        switch (static_cast<MotionType>(sub)) {
        case MotionType::Prearm:    case MotionType::Arm:       case MotionType::Disarm: case MotionType::Hover:
        case MotionType::Cut:       case MotionType::Launch: case MotionType::Land:
            return 0;
        case MotionType::SetAltitude:
        case MotionType::SetYaw:    return sizeof(Float1);
        case MotionType::MoveTo:
        case MotionType::AbsMoveTo: return sizeof(Float4);
        }
        return -1;

    case Cmd::MotionRaw:
        switch (static_cast<MotionRawType>(sub)) {
        case MotionRawType::SetRates:
        case MotionRawType::SetVelocity: return sizeof(Float4);
        case MotionRawType::SetAttitude: return sizeof(Quat5);
        }
        return -1;

    case Cmd::SensorReq:
        switch (static_cast<SensorAction>(sub)) {
        case SensorAction::RequestData:
        case SensorAction::Restart: return sizeof(SensorSel);
        }
        return -1;

    case Cmd::SensorData:
        switch (static_cast<SensorType>(sub)) {
        case SensorType::Imu:     return sizeof(ImuBody);
        case SensorType::Flow:    return sizeof(FlowBody);
        case SensorType::Tof:     return sizeof(TofBody);
        case SensorType::Voltage:
        case SensorType::Temp:    return sizeof(ScalarBody);
        case SensorType::Uwb:     return -1;   // body not defined yet
        }
        return -1;

    case Cmd::Config:
        switch (static_cast<ConfigType>(sub)) {
        case ConfigType::SetParam: return sizeof(SetParamBody);
        case ConfigType::GetParam: return sizeof(ParamKey);
        case ConfigType::Reset:    return 0;   // every tunable back to its default
        }
        return -1;

    case Cmd::Log:
        switch (static_cast<LogType>(sub)) {
        case LogType::Info: case LogType::Warning: case LogType::Error:
            return sizeof(LogBody);
        }
        return -1;

    case Cmd::Heartbeat:
        switch (static_cast<HeartbeatType>(sub)) {
        case HeartbeatType::Request:
        case HeartbeatType::Send: return 0;    // counter in the header is enough
        }
        return -1;
    case Cmd::Test:
        switch (static_cast<TestType>(sub)) {
        case TestType::Test: return 0;
        case TestType::Ramp: return 0;
        case TestType::Corner: return 0;
        case TestType::BiasCorner: return 0;
        case TestType::Liftoff: return 0;
        case TestType::Accept: return 0;
        case TestType::Decline: return 0;
        }
        return -1;
    }
    return -1;
}

// Parse one received packet. `out` is written only on success.
// The length comes from (cmd, sub), never from the packet.
inline bool parse(const uint8_t *d, int len, Message &out)
{
    if (d == nullptr || len < static_cast<int>(sizeof(Header))) return false;

    Header h;
    std::memcpy(&h, d, sizeof(h));
    if (h.version != kVersion) return false;

    const int bs = body_size(h.cmd, h.sub);
    if (bs < 0) return false;
    if (static_cast<size_t>(len) != sizeof(Header) + static_cast<size_t>(bs) + kTagLen) return false;

    out.h = h;
    out.body_len = static_cast<size_t>(bs);
    if (bs > 0) std::memcpy(out.body, d + sizeof(Header), out.body_len);
    return true;
}

// Build a packet. Returns the total length (pass it to node.send()), or 0 if
// (cmd, sub) doesn't exist, the body type is the wrong size, or buf is too small.
template <typename Body>
size_t build(uint8_t *buf, size_t cap, Cmd cmd, uint8_t sub, uint32_t counter, const Body &body)
{
    static_assert(std::is_trivially_copyable<Body>::value, "Body must be trivially copyable");
    static_assert(sizeof(Body) <= kMaxBody, "Body too large");
    if (body_size(cmd, sub) != static_cast<int>(sizeof(Body))) return 0;

    const size_t total = sizeof(Header) + sizeof(Body) + kTagLen;
    if (buf == nullptr || cap < total) return 0;

    const Header h{kVersion, cmd, sub, counter};
    std::memcpy(buf, &h, sizeof(h));
    std::memcpy(buf + sizeof(h), &body, sizeof(Body));
    return total;
}

// No body (Arm, Cut, Heartbeat, ...).
inline size_t build(uint8_t *buf, size_t cap, Cmd cmd, uint8_t sub, uint32_t counter)
{
    if (body_size(cmd, sub) != 0) return 0;

    const size_t total = sizeof(Header) + kTagLen;
    if (buf == nullptr || cap < total) return 0;

    const Header h{kVersion, cmd, sub, counter};
    std::memcpy(buf, &h, sizeof(h));
    return total;
}

inline size_t build_raw(uint8_t *buf, size_t cap, Cmd cmd, uint8_t sub, uint32_t counter,
                        const void *body, size_t len)
{
    const int bs = body_size(cmd, sub);
    if (bs < 0 || static_cast<size_t>(bs) != len) return 0;   // same check as the typed build
    if (len > 0 && body == nullptr) return 0;
    const size_t total = sizeof(Header) + len + kTagLen;
    if (buf == nullptr || cap < total) return 0;
    const Header h{kVersion, cmd, sub, counter};
    std::memcpy(buf, &h, sizeof(h));
    if (len > 0) std::memcpy(buf + sizeof(h), body, len);
    return total;
}


}  // namespace cmd
