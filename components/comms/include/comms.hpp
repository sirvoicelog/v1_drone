#pragma once
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "protocol.hpp"
#include "send_queue.hpp"

namespace comms {

using Mac = cmd::Mac;

constexpr uint8_t kDefaultRetries = 3;

// Init NVS, Wi-Fi, ESP-NOW and start the sender task. Call once.
void start();

// This device's own STA MAC. Valid after start(); it is what peers must address.
const Mac &own_mac();

// ---- Sending ----------------------------------------------------------------------
// Every packet has an explicit unicast destination. There is deliberately NO broadcast:
// a command can never reach more drones than you name, so a Cut cannot take down the fleet.
// send() refuses (Invalid) a destination that is not a unicast MAC: broadcast, multicast
// or all-zero. Unicast frames are ACKed by the receiving radio, so `retries` is meaningful.
//
// Non-blocking enqueue. Safe to call from any task (not from an ISR).
sendq::PushResult send(const Mac &dest, const void *data, size_t len, sendq::Priority prio,
                       uint8_t retries = kDefaultRetries);

// Per-Cmd tx counter. One counter per Cmd for the whole device: each receiver tracks the
// counters of each sender separately, so it only needs them to increase.
uint32_t next_counter(cmd::Cmd c);

template <typename Body>
sendq::PushResult send_cmd(const Mac &dest, cmd::Cmd c, uint8_t sub, const Body &body,
                           sendq::Priority prio, uint8_t retries = 0)
{
    if (!cmd::is_unicast(dest)) return sendq::PushResult::Invalid;   // checked first: don't burn a counter
    uint8_t buf[cmd::kMaxPacket];
    const size_t n = cmd::build(buf, sizeof(buf), c, sub, next_counter(c), body);
    if (n == 0) return sendq::PushResult::Invalid;   // bad (cmd, sub, body) combo
    return send(dest, buf, n, prio, retries);
}

inline sendq::PushResult send_cmd(const Mac &dest, cmd::Cmd c, uint8_t sub,
                                  sendq::Priority prio, uint8_t retries = 0)
{
    if (!cmd::is_unicast(dest)) return sendq::PushResult::Invalid;
    uint8_t buf[cmd::kMaxPacket];
    const size_t n = cmd::build(buf, sizeof(buf), c, sub, next_counter(c));
    if (n == 0) return sendq::PushResult::Invalid;
    return send(dest, buf, n, prio, retries);
}

// ---- Several drones at once -------------------------------------------------------
// ESP-NOW has no multicast, so this is N unicasts: the packet is built ONCE (one counter),
// then queued once per destination and sent back to back, each ACKed on its own. Within one
// priority they go out in the order given. Returns how many were queued (< count means the
// TX queue was full or an address was not a unicast MAC).
template <typename Body>
size_t send_cmd_multi(const Mac *dests, size_t count, cmd::Cmd c, uint8_t sub, const Body &body,
                      sendq::Priority prio, uint8_t retries = 0)
{
    if (dests == nullptr || count == 0) return 0;
    uint8_t buf[cmd::kMaxPacket];
    const size_t n = cmd::build(buf, sizeof(buf), c, sub, next_counter(c), body);
    if (n == 0) return 0;
    size_t queued = 0;
    for (size_t i = 0; i < count; i++) {
        const sendq::PushResult r = send(dests[i], buf, n, prio, retries);
        if (r == sendq::PushResult::Ok || r == sendq::PushResult::OkEvicted) ++queued;
    }
    return queued;
}

inline size_t send_cmd_multi(const Mac *dests, size_t count, cmd::Cmd c, uint8_t sub,
                             sendq::Priority prio, uint8_t retries = 0)
{
    if (dests == nullptr || count == 0) return 0;
    uint8_t buf[cmd::kMaxPacket];
    const size_t n = cmd::build(buf, sizeof(buf), c, sub, next_counter(c));
    if (n == 0) return 0;
    size_t queued = 0;
    for (size_t i = 0; i < count; i++) {
        const sendq::PushResult r = send(dests[i], buf, n, prio, retries);
        if (r == sendq::PushResult::Ok || r == sendq::PushResult::OkEvicted) ++queued;
    }
    return queued;
}

// Convenience: send_cmd_multi({a, b, c}, ...)
template <typename Body>
size_t send_cmd_multi(std::initializer_list<Mac> dests, cmd::Cmd c, uint8_t sub, const Body &body,
                      sendq::Priority prio, uint8_t retries = 0)
{
    return send_cmd_multi(dests.begin(), dests.size(), c, sub, body, prio, retries);
}

inline size_t send_cmd_multi(std::initializer_list<Mac> dests, cmd::Cmd c, uint8_t sub,
                             sendq::Priority prio, uint8_t retries = 0)
{
    return send_cmd_multi(dests.begin(), dests.size(), c, sub, prio, retries);
}

// ---- Receiving --------------------------------------------------------------------
// Only frames addressed to THIS device's MAC get this far (broadcast and anything else is
// dropped in the receive callback). on_recv pushes validated cmd::Message items here; each
// carries the sender's MAC in `src`, which is where a reply goes.
QueueHandle_t rx_queue();
bool cut_requested();
void clear_cut();

// ---- Link statistics --------------------------------------------------------------
// Why something did not arrive is otherwise invisible with unicast, so every drop is counted.
struct Stats {
    uint32_t rx_ok;               // accepted and queued for the control task
    uint32_t rx_bad_packet;       // failed parse(): version / cmd / sub / length
    uint32_t rx_not_for_me;       // destination MAC is not ours (e.g. a broadcast)
    uint32_t rx_wrong_direction;  // valid packet, but not one this role accepts
    uint32_t rx_unpaired;         // sender is not kPeerMac (when pairing is enforced)
    uint32_t rx_stale;            // old or duplicate counter from that sender
    uint32_t rx_peer_table_full;  // more distinct senders than cfg::kMaxRxPeers
    uint32_t rx_queue_full;       // valid, but the consumer was not draining fast enough
    uint32_t tx_ok;               // radio reported delivery (unicast: the peer ACKed)
    uint32_t tx_failed;           // gave up after retries (unicast: no ACK)
    uint32_t tx_rejected;         // never queued: bad destination/argument, or TX queue full
};
void get_stats(Stats &out);

}  // namespace comms
