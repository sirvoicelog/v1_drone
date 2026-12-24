#pragma once

namespace control {

// Creates the command task. Call after comms::start() so the rx queue exists.
void start();

}  // namespace control
