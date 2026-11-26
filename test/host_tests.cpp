// Host-side tests for the ESP-free components (protocol, send_queue).
// No framework: plain asserts, so it builds anywhere with a C++17 compiler.
//
//   cmake -S test -B test/build && cmake --build test/build && ./test/build/host_tests
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <array>
#include <type_traits>
#include <cstring>
#include <cmath>
#include <cstdint>
#include <vector>

#include "failsafe.hpp"
#include "protocol.hpp"
#include "send_queue.hpp"
#include "sensor_decode.hpp"
#include "telem_core.hpp"

static int g_checks = 0;
#define CHECK(x) do { ++g_checks; if (!(x)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #x); std::fflush(stdout); std::abort(); } } while (0)

using namespace cmd;

// ---------------------------------------------------------------- protocol ---

static void test_wire_layout()
{
    uint8_t buf[kMaxPacket];

    // Arm, counter 5  ->  01 01 01 05 00 00 00
    size_t n = build(buf, sizeof(buf), Cmd::Motion, (uint8_t)MotionType::Arm, 5);
    const uint8_t arm[] = {0x01, 0x01, 0x01, 0x05, 0x00, 0x00, 0x00};
    CHECK(n == 7 && std::memcmp(buf, arm, 7) == 0);

    // SetAltitude 1.5f, counter 10  ->  01 01 07 0A 00 00 00 00 00 C0 3F
    n = build(buf, sizeof(buf), Cmd::Motion, (uint8_t)MotionType::SetAltitude, 10, Float1{1.5f});
    const uint8_t alt[] = {0x01, 0x01, 0x07, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0x3F};
    CHECK(n == 11 && std::memcmp(buf, alt, 11) == 0);

    // Heartbeat Send, counter 300  ->  01 07 02 2C 01 00 00
    n = build(buf, sizeof(buf), Cmd::Heartbeat, (uint8_t)HeartbeatType::Send, 300);
    const uint8_t hb[] = {0x01, 0x07, 0x02, 0x2C, 0x01, 0x00, 0x00};
    CHECK(n == 7 && std::memcmp(buf, hb, 7) == 0);
}

static void test_roundtrip()
{
    uint8_t buf[kMaxPacket];
    Message m;

    Float4 f{{1.0f, -2.5f, 3.25f, 0.5f}};
    size_t n = build(buf, sizeof(buf), Cmd::MotionRaw, (uint8_t)MotionRawType::SetRates, 77, f);
    CHECK(n == sizeof(Header) + sizeof(Float4));
    CHECK(parse(buf, (int)n, m));
    CHECK(m.h.cmd == Cmd::MotionRaw && m.h.counter == 77 && m.body_len == sizeof(Float4));
    Float4 g = m.get<Float4>();
    CHECK(g.f[0] == 1.0f && g.f[1] == -2.5f && g.f[2] == 3.25f && g.f[3] == 0.5f);

    // The biggest body (ToF, 132 bytes) still fits one packet.
    TofBody tof{}; tof.t_ms = 1234; tof.mm[63] = 999;
    n = build(buf, sizeof(buf), Cmd::SensorData, (uint8_t)SensorType::Tof, 1, tof);
    CHECK(n == 7 + 132 && n <= kLinkMaxPayload);
    CHECK(parse(buf, (int)n, m));
    CHECK(m.get<TofBody>().mm[63] == 999 && m.get<TofBody>().t_ms == 1234);
}

static void test_rejects_garbage()
{
    uint8_t buf[kMaxPacket];
    Message m;
    size_t n = build(buf, sizeof(buf), Cmd::Motion, (uint8_t)MotionType::SetAltitude, 1, Float1{2.0f});
    CHECK(n == 11);

    // wrong length: truncated, one byte extra, header only
    CHECK(!parse(buf, (int)n - 1, m));
    buf[n] = 0;                         CHECK(!parse(buf, (int)n + 1, m));
    CHECK(!parse(buf, (int)sizeof(Header), m));
    CHECK(!parse(buf, 0, m) && !parse(buf, -1, m) && !parse(nullptr, 7, m));

    // wrong version
    uint8_t bad[11]; std::memcpy(bad, buf, 11);
    bad[0] = 2;                         CHECK(!parse(bad, 11, m));

    // a zeroed buffer must not decode as a command
    uint8_t zeros[16] = {};             CHECK(!parse(zeros, 7, m));

    // unknown cmd / sub
    std::memcpy(bad, buf, 11); bad[1] = 0;    CHECK(!parse(bad, 11, m));
    std::memcpy(bad, buf, 11); bad[1] = 99;   CHECK(!parse(bad, 11, m));
    std::memcpy(bad, buf, 11); bad[2] = 0;    CHECK(!parse(bad, 11, m));
    std::memcpy(bad, buf, 11); bad[2] = 200;  CHECK(!parse(bad, 11, m));

    // Config SetParam / Reset and Uwb have no body defined yet: rejected, not guessed
    uint8_t cfgp[8] = {1, (uint8_t)Cmd::Config, (uint8_t)ConfigType::SetParam, 1, 0, 0, 0, 0};
    CHECK(!parse(cfgp, 8, m));
    CHECK(body_size(Cmd::SensorData, (uint8_t)SensorType::Uwb) == -1);

    // `m` untouched on failure
    Message untouched; untouched.h.counter = 424242;
    CHECK(!parse(zeros, 7, untouched) && untouched.h.counter == 424242);
}

static void test_build_rejects_misuse()
{
    uint8_t buf[kMaxPacket];
    CHECK(build(buf, sizeof(buf), Cmd::Motion, (uint8_t)MotionType::Arm, 1, Float1{1}) == 0);        // body where none allowed
    CHECK(build(buf, sizeof(buf), Cmd::Motion, (uint8_t)MotionType::SetAltitude, 1) == 0);           // body missing
    CHECK(build(buf, sizeof(buf), Cmd::Motion, (uint8_t)MotionType::SetAltitude, 1, Float4{}) == 0); // wrong body type
    CHECK(build(buf, 6, Cmd::Motion, (uint8_t)MotionType::Arm, 1) == 0);                             // buffer too small
    CHECK(build(nullptr, 16, Cmd::Motion, (uint8_t)MotionType::Arm, 1) == 0);
}

static void test_get_short_body_is_zero()
{
    Message m; m.body_len = 2; std::memset(m.body, 0xFF, sizeof(m.body));
    CHECK(m.get<Float1>().f == 0.0f);   // body shorter than T: zeroed, never garbage
}

static void test_direction_and_counts()
{
    CHECK(for_drone(Cmd::Motion) && for_drone(Cmd::Heartbeat) && !for_drone(Cmd::SensorData) && !for_drone(Cmd::Log));
    CHECK(for_controller(Cmd::SensorData) && for_controller(Cmd::Log) && for_controller(Cmd::Heartbeat) && !for_controller(Cmd::Motion));
    CHECK(kMaxPacket <= kLinkMaxPayload);
    CHECK(kNumCmds > (size_t)Cmd::Heartbeat);
}

// -------------------------------------------------------------- send_queue ---

static sendq::Message mk(uint8_t tag, sendq::Priority p)
{
    sendq::Message m; m.data[0] = tag; m.len = 1; m.priority = p; return m;
}
static std::vector<int> drain(sendq::SendQueue &q)
{
    std::vector<int> out; sendq::Message m;
    while (q.pop(m)) out.push_back(m.data[0]);
    return out;
}

static void test_queue_order()
{
    using P = sendq::Priority;
    sendq::SendQueue q(16);
    // the demo burst from the old producer: Low Low Normal Critical High
    q.push(mk(1, P::Low)); q.push(mk(2, P::Low)); q.push(mk(3, P::Normal));
    q.push(mk(4, P::Critical)); q.push(mk(5, P::High));
    CHECK(q.size() == 5);
    CHECK((drain(q) == std::vector<int>{4, 5, 3, 1, 2}));   // priority first, FIFO among equals
    CHECK(q.size() == 0);
    sendq::Message m; CHECK(!q.pop(m));
}

static void test_queue_eviction()
{
    using P = sendq::Priority;
    sendq::SendQueue q(3);
    CHECK(q.push(mk(1, P::Low))    == sendq::PushResult::Ok);
    CHECK(q.push(mk(2, P::Low))    == sendq::PushResult::Ok);
    CHECK(q.push(mk(3, P::Normal)) == sendq::PushResult::Ok);
    CHECK(q.push(mk(4, P::Low))    == sendq::PushResult::Full);      // not better than the tail
    CHECK(q.push(mk(5, P::High))   == sendq::PushResult::OkEvicted); // evicts newest Low (2)
    CHECK(q.size() == 3);
    CHECK((drain(q) == std::vector<int>{5, 3, 1}));

    sendq::SendQueue z(0);
    CHECK(z.push(mk(1, P::Critical)) == sendq::PushResult::Full);    // zero capacity never crashes
}

// --------------------------------------------------------------- failsafe ---

static void test_link_monitor()
{
    failsafe::LinkMonitor l(400'000);                      // 400 ms

    // never seen a heartbeat: not alive, and being armed without one trips at once
    CHECK(!l.alive(0) && !l.alive(5'000'000));
    CHECK(l.trip(1'000'000, true));
    CHECK(!l.trip(1'000'001, true));                       // latched: only once
    CHECK(!l.trip(1'000'002, false));                      // motors off: latch clears

    // alive within the timeout, expires just after it
    l.heartbeat(2'000'000);
    CHECK(l.alive(2'000'000) && l.alive(2'400'000));       // exactly at the limit: still alive
    CHECK(!l.alive(2'400'001));
    CHECK(!l.trip(2'300'000, true));                       // armed + healthy: no trip

    // loss while armed trips exactly once, and stays quiet through the ramp-down
    CHECK(l.trip(2'400'001, true));
    for (int64_t t = 2'405'000; t < 2'700'000; t += 5'000) CHECK(!l.trip(t, true));

    // a heartbeat arriving mid-ramp does not cancel it or re-trigger it
    l.heartbeat(2'500'000);
    CHECK(!l.trip(2'600'000, true));

    // ramp finished (not armed) -> latch clears -> can trip again on the next loss
    CHECK(!l.trip(2'700'000, false));
    l.heartbeat(3'000'000);
    CHECK(!l.trip(3'200'000, true));
    CHECK(l.trip(3'500'000, true));

    // out-of-order (stale) timestamps never move the clock backwards
    failsafe::LinkMonitor s(400'000);
    s.heartbeat(5'000'000);
    s.heartbeat(1'000'000);
    CHECK(s.alive(5'300'000) && !s.alive(5'400'001));

    // disarmed: never trips, whatever the link does
    failsafe::LinkMonitor d(400'000);
    for (int64_t t = 0; t < 10'000'000; t += 100'000) CHECK(!d.trip(t, false));
}

// ---------------------------------------------------------------- sensors ---
using namespace sensors;

static bool near(float a, float b, float eps = 1e-4f) { return std::fabs(a - b) <= eps; }

// 11-byte JY901 packet: 55 <type> <6 data bytes> <2 spare> <sum>
static void jy_make(uint8_t (&p)[11], uint8_t type, int16_t x, int16_t y, int16_t z)
{
    std::memset(p, 0, 11);
    p[0] = 0x55; p[1] = type;
    p[2] = x & 0xFF; p[3] = (x >> 8) & 0xFF;
    p[4] = y & 0xFF; p[5] = (y >> 8) & 0xFF;
    p[6] = z & 0xFF; p[7] = (z >> 8) & 0xFF;
    uint8_t s = 0; for (int i = 0; i < 10; i++) s += p[i];
    p[10] = s;
}

static void test_jy901_units()
{
    ImuData cur; uint8_t p[11];

    jy_make(p, 0x51, 2048, -2048, 0);              // +-1 g (16 g full scale)
    CHECK(decode::jy_apply(p, cur, 111));
    CHECK(near(cur.acc[0], 9.80665f) && near(cur.acc[1], -9.80665f) && near(cur.acc[2], 0.0f));
    CHECK(cur.acc_us == 111 && cur.gyro_us == 0);   // only the packet that arrived is stamped

    jy_make(p, 0x52, 16384, -16384, 1);            // half of 2000 dps
    CHECK(decode::jy_apply(p, cur, 222));
    CHECK(near(cur.gyro[0], 1000.0f) && near(cur.gyro[1], -1000.0f) && near(cur.gyro[2], 2000.0f / 32768.0f));
    CHECK(cur.gyro_us == 222 && cur.acc_us == 111);

    jy_make(p, 0x53, 16384, -16384, 32767);        // 90 deg, -90 deg, ~180 deg
    CHECK(decode::jy_apply(p, cur, 333));
    CHECK(near(cur.rpy[0], 90.0f) && near(cur.rpy[1], -90.0f) && near(cur.rpy[2], 180.0f, 0.01f));
    CHECK(cur.rpy_us == 333);

    jy_make(p, 0x54, 100, -200, 300);              // magnetometer: raw counts
    CHECK(decode::jy_apply(p, cur, 444));
    CHECK(cur.mag[0] == 100 && cur.mag[1] == -200 && cur.mag[2] == 300);

    ImuData before = cur;
    jy_make(p, 0x50, 1, 2, 3);                     // time packet: not used, must not touch anything
    CHECK(!decode::jy_apply(p, cur, 555));
    CHECK(std::memcmp(&before, &cur, sizeof(cur)) == 0);
}

static void test_jy901_parser()
{
    uint8_t a[11], b[11], c[11], out[11];
    jy_make(a, 0x51, 100, 200, 300);
    jy_make(b, 0x52, -5, 6, -7);
    jy_make(c, 0x53, 1000, 2000, 3000);

    // back-to-back packets, fed one byte at a time (so any read-chunking works)
    { decode::JY901Parser P; int got = 0; const uint8_t *all[3] = {a, b, c};
      for (auto *pk : all) for (int i = 0; i < 11; i++) if (P.feed(pk[i], out)) { CHECK(std::memcmp(out, pk, 11) == 0); ++got; }
      CHECK(got == 3 && P.good() == 3 && P.bad() == 0); }

    // garbage without a 0x55 is skipped
    { decode::JY901Parser P; int got = 0;
      for (uint8_t g : {0x00, 0x11, 0xFF, 0xAA}) CHECK(!P.feed(g, out));
      for (int i = 0; i < 11; i++) got += P.feed(a[i], out);
      CHECK(got == 1 && std::memcmp(out, a, 11) == 0); }

    // a 0x55 inside the payload must not break framing
    { uint8_t d[11]; jy_make(d, 0x51, 0x5555, 0x5555, 0x5555);
      decode::JY901Parser P; int got = 0; for (int i = 0; i < 11; i++) got += P.feed(d[i], out);
      CHECK(got == 1 && std::memcmp(out, d, 11) == 0); }

    // corrupted packet is dropped and counted; the next good one still arrives
    { uint8_t bad[11]; std::memcpy(bad, a, 11); bad[5] ^= 0x40;
      decode::JY901Parser P; int got = 0;
      for (int i = 0; i < 11; i++) got += P.feed(bad[i], out);
      CHECK(got == 0 && P.bad() == 1);
      for (int i = 0; i < 11; i++) got += P.feed(b[i], out);
      CHECK(got == 1 && std::memcmp(out, b, 11) == 0); }

    // false header: 55 AA 01 02 immediately followed by a real packet. The real
    // header sits inside the false 11-byte window and must be recovered.
    { decode::JY901Parser P; int got = 0; const uint8_t junk[4] = {0x55, 0xAA, 0x01, 0x02};
      for (uint8_t g : junk) got += P.feed(g, out);
      for (int i = 0; i < 11; i++) got += P.feed(c[i], out);
      for (int i = 0; i < 11; i++) got += P.feed(c[i], out);        // and the stream carries on
      CHECK(got == 2 && std::memcmp(out, c, 11) == 0); }

    // fuzz: random garbage prefix (may contain 0x55) then 5 good packets. Never
    // crashes (ASan/UBSan), and at most the first packet is lost to the false window.
    { uint32_t seed = 12345; auto rnd = [&]{ seed = seed * 1664525u + 1013904223u; return (uint8_t)(seed >> 24); };
      for (int trial = 0; trial < 3000; trial++) {
          decode::JY901Parser P; int exact = 0;
          const int pre = rnd() % 40;
          for (int i = 0; i < pre; i++) { uint8_t g = (rnd() % 4 == 0) ? 0x55 : rnd(); if (P.feed(g, out)) { /* accidental match is possible, ignore */ } }
          for (int k = 0; k < 5; k++) for (int i = 0; i < 11; i++) if (P.feed(a[i], out) && std::memcmp(out, a, 11) == 0) ++exact;
          CHECK(exact >= 4);
      } }
}

// MSPv2 frame: $ X > flag func_lo func_hi size_lo size_hi payload... crc  (crc over flag..payload)
static size_t msp_make(uint8_t *buf, uint16_t func, const uint8_t *payload, uint16_t size, char dir = '>', uint8_t flag = 0)
{
    size_t n = 0; buf[n++] = '$'; buf[n++] = 'X'; buf[n++] = (uint8_t)dir;
    uint8_t crc = 0; auto put = [&](uint8_t b){ buf[n++] = b; crc = decode::msp::crc8_dvb_s2(crc, b); };
    put(flag); put(func & 0xFF); put(func >> 8); put(size & 0xFF); put(size >> 8);
    for (uint16_t i = 0; i < size; i++) put(payload[i]);
    buf[n++] = crc; return n;
}
static void le32(uint8_t *p, int32_t v) { std::memcpy(p, &v, 4); }

static void test_msp_and_flow()
{
    uint8_t range[5], flow[9], buf[64]; decode::msp::Frame f; FlowData cur;
    range[0] = 200; le32(range + 1, 1000);                  // quality 200, 1000 mm
    flow[0]  = 150; le32(flow + 1, 10); le32(flow + 5, -20);// quality 150, motion (10, -20)

    { decode::msp::Parser P; size_t n = msp_make(buf, decode::msp::FN_RANGEFINDER, range, 5);
      int got = 0; for (size_t i = 0; i < n; i++) got += P.feed(buf[i], f);
      CHECK(got == 1 && f.func == decode::msp::FN_RANGEFINDER && f.size == 5 && P.bad_crc() == 0);
      CHECK(decode::flow_apply(f, cur, 1000));
      CHECK(cur.dist_mm == 1000 && cur.range_q == 200 && cur.dist_update_us == 1000 && cur.last_update_us == 0); }

    { decode::msp::Parser P; size_t n = msp_make(buf, decode::msp::FN_OPTIC_FLOW, flow, 9);
      int got = 0; for (size_t i = 0; i < n; i++) got += P.feed(buf[i], f);
      CHECK(got == 1);
      CHECK(decode::flow_apply(f, cur, 2000));
      CHECK(cur.raw_x == 10 && cur.raw_y == -20 && cur.flow_q == 150 && cur.last_update_us == 2000);
      CHECK(near(cur.vx, 10.0f) && near(cur.vy, -20.0f)); }          // motion * 1.0 m

    { FlowData z; decode::msp::Parser P; size_t n = msp_make(buf, decode::msp::FN_OPTIC_FLOW, flow, 9);   // no distance yet
      for (size_t i = 0; i < n; i++) P.feed(buf[i], f);
      CHECK(decode::flow_apply(f, z, 5));
      CHECK(z.vx == 0.0f && z.vy == 0.0f); }                         // dist unknown -> no velocity, not garbage

    // frames we don't use are reported as such
    { decode::msp::Frame other{}; other.func = 0x1234; other.size = 5; FlowData z;
      CHECK(!decode::flow_apply(other, z, 1));
      decode::msp::Frame wrong = {}; wrong.func = decode::msp::FN_RANGEFINDER; wrong.size = 4;
      CHECK(!decode::flow_apply(wrong, z, 1)); }

    // bad CRC is dropped and counted
    { decode::msp::Parser P; size_t n = msp_make(buf, decode::msp::FN_RANGEFINDER, range, 5); buf[n - 1] ^= 0xFF;
      int got = 0; for (size_t i = 0; i < n; i++) got += P.feed(buf[i], f);
      CHECK(got == 0 && P.bad_crc() == 1); }

    // resync: "$$X>" and noise before a real frame; request frames ('<') parse too
    { decode::msp::Parser P; int got = 0; size_t n = msp_make(buf, decode::msp::FN_RANGEFINDER, range, 5);
      for (uint8_t g : {(uint8_t)0x00, (uint8_t)'$', (uint8_t)'$', (uint8_t)'Y', (uint8_t)'$', (uint8_t)'X', (uint8_t)'?'}) P.feed(g, f);
      for (size_t i = 0; i < n; i++) got += P.feed(buf[i], f);
      CHECK(got == 1); }
    { decode::msp::Parser P; int got = 0; size_t n = msp_make(buf, decode::msp::FN_RANGEFINDER, range, 5, '<');
      for (size_t i = 0; i < n; i++) got += P.feed(buf[i], f);
      CHECK(got == 1); }

    // oversized length is rejected without overflowing the payload buffer, and the next frame still parses
    { decode::msp::Parser P; int got = 0; uint8_t big[2] = {0, 0};
      uint8_t hdr[] = {'$', 'X', '>', 0, 0x01, 0x1F, 33, 0};          // size = 33 > MAX_PAYLOAD
      for (uint8_t b : hdr) P.feed(b, f);
      for (int i = 0; i < 40; i++) P.feed(big[i & 1], f);              // 33+ bytes of payload-ish noise
      size_t n = msp_make(buf, decode::msp::FN_OPTIC_FLOW, flow, 9);
      for (size_t i = 0; i < n; i++) got += P.feed(buf[i], f);
      CHECK(got == 1 && f.func == decode::msp::FN_OPTIC_FLOW); }

    // a non-zero flag byte must be covered by the CRC (a zero byte can't show that, since CRC(0)=0)
    { decode::msp::Parser P; int got = 0; size_t n = msp_make(buf, decode::msp::FN_RANGEFINDER, range, 5, '>', 0x5A);
      for (size_t i = 0; i < n; i++) got += P.feed(buf[i], f);
      CHECK(got == 1 && P.bad_crc() == 0); }

    // back-to-back frames
    { decode::msp::Parser P; int got = 0; size_t n1 = msp_make(buf, decode::msp::FN_RANGEFINDER, range, 5);
      size_t n2 = msp_make(buf + n1, decode::msp::FN_OPTIC_FLOW, flow, 9);
      for (size_t i = 0; i < n1 + n2; i++) got += P.feed(buf[i], f);
      CHECK(got == 2); }
}

static void test_tof_zones()
{
    uint8_t st[64]; int16_t d[64]; uint16_t out[64];
    for (int z = 0; z < 64; z++) { st[z] = 255; d[z] = 777; }
    st[0] = 5; d[0] = 120;      // valid
    st[1] = 9; d[1] = 4000;     // valid (reduced confidence)
    st[2] = 0; d[2] = 300;      // not valid
    st[3] = 6; d[3] = 300;      // not valid
    st[4] = 5; d[4] = -1;       // valid status, nonsense distance
    st[63] = 5; d[63] = 65;     // last zone
    decode::tof_zones(st, d, out);
    CHECK(out[0] == 120 && out[1] == 4000 && out[2] == 0 && out[3] == 0 && out[4] == 0 && out[63] == 65);
    int valid = 0; for (int z = 0; z < 64; z++) valid += out[z] != 0; CHECK(valid == 3);
}

static void test_mcp3421()
{
    // 18-bit, 3 data bytes, sign-extended into the top 6 bits of byte 0
    { const uint8_t pos[3] = {0x01, 0xFF, 0xFF}; CHECK(decode::mcp3421_raw(pos, 3, 18) == 131071); }
    { const uint8_t neg[3] = {0x02, 0x00, 0x00}; CHECK(decode::mcp3421_raw(neg, 3, 18) == -131072); }
    { const uint8_t m1[3]  = {0xFF, 0xFF, 0xFF}; CHECK(decode::mcp3421_raw(m1, 3, 18) == -1); }
    { const uint8_t z[3]   = {0x00, 0x00, 0x00}; CHECK(decode::mcp3421_raw(z, 3, 18) == 0); }
    // 12-bit, 2 data bytes
    { const uint8_t p12[2] = {0x07, 0xFF}; CHECK(decode::mcp3421_raw(p12, 2, 12) == 2047); }
    { const uint8_t n12[2] = {0xF8, 0x00}; CHECK(decode::mcp3421_raw(n12, 2, 12) == -2048); }
    // scale: 18-bit LSB = 4.096 V / 2^18 = 15.625 uV  ->  raw 65536 = 1.024 V
    const float lsb = 4.096f / (float)(1u << 18);
    CHECK(near((float)65536 * lsb, 1.024f, 1e-5f));
}

static void test_mcp9808()
{
    { const uint8_t r[2] = {0x01, 0x90}; CHECK(near(decode::mcp9808_celsius(r), 25.0f)); }        // +25.0 C
    { const uint8_t r[2] = {0x00, 0x00}; CHECK(near(decode::mcp9808_celsius(r), 0.0f)); }
    { const uint8_t r[2] = {0x00, 0x01}; CHECK(near(decode::mcp9808_celsius(r), 0.0625f)); }      // 1 LSB
    // datasheet: 0x1FFC = -0.25 C, 0x1CE4 = -25.0 C (flag bits 7..5 of the upper byte are ignored)
    { const uint8_t r[2] = {0x1F, 0xFC}; CHECK(near(decode::mcp9808_celsius(r), -0.25f)); }
    { const uint8_t r[2] = {0x1E, 0xC0}; CHECK(near(decode::mcp9808_celsius(r), -20.0f)); }
    { const uint8_t r[2] = {0xE1, 0x90}; CHECK(near(decode::mcp9808_celsius(r), 25.0f)); }        // alert flags set, still +25
}

// ------------------------------------------------------------------ telem ---

// Build a SensorData packet from a wire body, parse it back, return the Message.
template <typename Body>
static Message roundtrip(SensorType t, const Body &b)
{
    uint8_t buf[kMaxPacket]; Message m;
    const size_t n = build(buf, sizeof(buf), Cmd::SensorData, (uint8_t)t, 7, b);
    CHECK(n > 0);                                  // the original bug: this was always 0
    CHECK(parse(buf, (int)n, m));
    CHECK(m.h.cmd == Cmd::SensorData && m.h.sub == (uint8_t)t && m.h.counter == 7);
    return m;
}

static void test_telem_bodies()
{
    // the bug in the first version of telem.cpp: sensors:: structs are not wire bodies
    uint8_t buf[kMaxPacket];
    CHECK(build(buf, sizeof(buf), Cmd::SensorData, (uint8_t)SensorType::Imu, 1, sensors::ImuData{}) == 0);
    CHECK(build(buf, sizeof(buf), Cmd::SensorData, (uint8_t)SensorType::Tof,  1, sensors::TofData{})  == 0);

    sensors::ImuData i; i.acc[0]=1; i.acc[1]=2; i.acc[2]=3; i.gyro[0]=4; i.gyro[1]=5; i.gyro[2]=6; i.rpy[0]=7; i.rpy[1]=8; i.rpy[2]=9;
    i.last_update_us = 12'345'678; i.mag[0] = 99; i.packets = 5;
    { Message m = roundtrip(SensorType::Imu, telem::to_body(i)); ImuBody b = m.get<ImuBody>();
      CHECK(b.t_ms == 12'345 && b.acc[0]==1 && b.acc[2]==3 && b.gyro[1]==5 && b.rpy[2]==9); }   // t_ms = ms of the SAMPLE

    sensors::FlowData f; f.dist_mm=1234; f.range_q=200; f.flow_q=150; f.vx=1.5f; f.vy=-2.5f; f.last_update_us=2'000'000;
    { Message m = roundtrip(SensorType::Flow, telem::to_body(f)); FlowBody b = m.get<FlowBody>();
      CHECK(b.t_ms==2000 && b.dist_mm==1234 && b.range_q==200 && b.flow_q==150 && b.vx==1.5f && b.vy==-2.5f); }

    sensors::TofData z; for (int k = 0; k < 64; k++) z.mm[k] = (k % 3 == 0) ? 0 : (uint16_t)(100 + k); z.last_update_us = 3'999'999;
    { Message m = roundtrip(SensorType::Tof, telem::to_body(z)); TofBody b = m.get<TofBody>();
      CHECK(b.t_ms == 3999); for (int k = 0; k < 64; k++) CHECK(b.mm[k] == z.mm[k]); }

    sensors::BatteryData bat; bat.adc_volts = 1.0f; bat.pack_volts = 11.7f; bat.last_update_us = 5'000'000;
    { Message m = roundtrip(SensorType::Voltage, telem::to_body(bat)); ScalarBody b = m.get<ScalarBody>();
      CHECK(b.t_ms == 5000 && b.value == 11.7f); }                                              // PACK volts, not the ADC pin

    sensors::TempData tp; tp.celsius = -3.25f; tp.last_update_us = 6'000'000;
    { Message m = roundtrip(SensorType::Temp, telem::to_body(tp)); ScalarBody b = m.get<ScalarBody>();
      CHECK(b.t_ms == 6000 && b.value == -3.25f); }

    CHECK(telem::to_ms(0) == 0 && telem::to_ms(-5) == 0 && telem::to_ms(999) == 0 && telem::to_ms(1000) == 1);
    CHECK(telem::to_ms(5'000'000'000LL) == (uint32_t)5'000'000);   // ~58 days of uptime still fits
}

static void test_telem_schedule()
{
    using ST = SensorType;
    telem::Schedule s;
    CHECK(s.add(ST::Imu, 50, 0, 1'000'000) && s.add(ST::Flow, 50, 5, 1'000'000) && s.add(ST::Tof, 250, 10, 1'000'000));
    CHECK(!s.add(ST::Temp, 0, 0, 0));                       // zero period rejected

    // simulate 1 s, waking exactly when the scheduler says to
    int n[8] = {}; std::vector<int> order; int64_t now = 1'000'000, end = 2'000'000;
    while (now < end) {
        int64_t wake = s.run_due(now, [&](ST t) { n[(int)t]++; if (now < 1'020'000) order.push_back((int)t); });
        CHECK(wake > now);                                  // never asks to wake in the past / spin
        now = wake;
    }
    CHECK(n[(int)ST::Imu] == 20 && n[(int)ST::Flow] == 20 && n[(int)ST::Tof] == 4);
    CHECK((order == std::vector<int>{(int)ST::Imu, (int)ST::Flow, (int)ST::Tof}));   // staggered: IMU, then flow 5 ms later, then ToF

    // task starved for 700 ms: ONE sample per stream afterwards, not a burst of 14
    { telem::Schedule b; b.add(ST::Imu, 50, 0, 0); int c = 0;
      b.run_due(0, [&](ST) { ++c; });                       // c == 1
      b.run_due(700'000, [&](ST) { ++c; });                 // stalled; catches up with a single send
      CHECK(c == 2);
      int64_t wake = b.run_due(700'001, [&](ST) { ++c; });
      CHECK(c == 2 && wake == 750'000); }                   // and the cadence continues from "now"

    // on-time operation keeps its cadence: even when every wake is 1 ms late, a 50 ms
    // stream sends exactly 400 samples in 20 s (a period of now+50 ms would give 392)
    { telem::Schedule d; d.add(ST::Imu, 50, 0, 0); int c = 0; int64_t t = 0;
      while (t < 20'000'000) { int64_t wake = d.run_due(t, [&](ST) { ++c; }); t = wake + 1000; }
      CHECK(c == 400); }

    // empty schedule: nothing to do, wakes "never"
    { telem::Schedule e; CHECK(e.run_due(5, [](ST) { CHECK(false); }) == INT64_MAX); }
}

// -------------------------------------------------------------- addressing ---

static void test_mac_addressing()
{
    using M = cmd::Mac;
    CHECK(sizeof(M) == 6 && sizeof(M) == sendq::kMacLen);
    static_assert(std::is_same<M, std::array<uint8_t, sendq::kMacLen>>::value, "cmd::Mac must be the same type as sendq::Message::dest");

    // usable single-device addresses
    CHECK(cmd::is_unicast(M{0x24, 0x6F, 0x28, 0xAA, 0xBB, 0xCC}));        // a typical Espressif MAC
    CHECK(cmd::is_unicast(M{0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA}));
    CHECK(cmd::is_unicast(M{0x02, 0x00, 0x00, 0x00, 0x00, 0x01}));        // locally administered, still unicast
    CHECK(cmd::is_unicast(M{0x00, 0x00, 0x00, 0x00, 0x00, 0x01}));        // only the last byte set
    CHECK(cmd::is_unicast(M{0xFE, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}));        // 0xFE: group bit clear, so unicast

    // everything that could reach more than one device, or none, is refused
    CHECK(!cmd::is_unicast(M{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}));       // broadcast
    CHECK(!cmd::is_unicast(M{0x00, 0x00, 0x00, 0x00, 0x00, 0x00}));       // unset
    CHECK(!cmd::is_unicast(M{0x01, 0x00, 0x5E, 0x00, 0x00, 0x01}));       // IPv4 multicast (group bit)
    CHECK(!cmd::is_unicast(M{0x33, 0x33, 0x00, 0x00, 0x00, 0x01}));       // IPv6 multicast
    CHECK(!cmd::is_unicast(M{0x01, 0x00, 0x00, 0x00, 0x00, 0x00}));       // group bit alone
    CHECK(!cmd::is_unicast(M{0xFF, 0x00, 0x00, 0x00, 0x00, 0x01}));       // first byte 0xFF: group bit set

    // a received Message starts with no sender until comms stamps it
    cmd::Message m; CHECK(!cmd::is_unicast(m.src));
}

int main()
{
    test_wire_layout();
    test_roundtrip();
    test_rejects_garbage();
    test_build_rejects_misuse();
    test_get_short_body_is_zero();
    test_direction_and_counts();
    test_queue_order();
    test_queue_eviction();
    test_link_monitor();
    test_jy901_units();
    test_jy901_parser();
    test_msp_and_flow();
    test_tof_zones();
    test_mcp3421();
    test_mcp9808();
    test_telem_bodies();
    test_telem_schedule();
    test_mac_addressing();
    std::printf("OK: %d checks passed\n", g_checks);
    return 0;
}
