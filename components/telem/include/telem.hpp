#pragma once

#include "protocol.hpp"
#include "send_queue.hpp"

namespace telem {

// Start the streaming task (drone only). Call after sensors::start() and comms::start().
// Samples are sent to `stream_dest`, normally the controller (cfg::kPeerMac). If that is not
// a unicast MAC (unset), the stream stays off and a warning is logged; request() still works.
void start(const cmd::Mac &stream_dest);

// One-shot: sample the sensor now and send a SensorData packet to `dest`, normally the MAC
// the SensorReq came from. Invalid = no sample yet, bad dest, Uwb (no body defined), or an
// unknown sensor id.
sendq::PushResult request(cmd::SensorType s, const cmd::Mac &dest);

}  // namespace telem
