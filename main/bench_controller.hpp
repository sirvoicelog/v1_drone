#pragma once

// Props-off bench test: a stand-in controller for exercising the drone's
// heartbeat failsafe from a second board. Flash that board with
// cfg::kIsDrone = false. Delete this file once the real controller exists.
void bench_controller_start();
