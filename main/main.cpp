/*
 * Application entry point: initialises each component and starts its tasks.
 *
 * Drone (cfg::kIsDrone = true):
 *   motors  - LEDC outputs (single owner: the control task)
 *   sensors - IMU / flow / ToF / battery / temperature -> snapshot getters
 *   comms   - ESP-NOW node, validated receive queue
 *   control - command task
 *   telem   - streams SensorData to the controller, answers SensorReq
 *
 * Second board (kIsDrone = false): comms + bench_controller (stand-in controller)
 */

#include "bench_controller.hpp"
#include "comms.hpp"
#include "config.hpp"
#include "control.hpp"
#include "motors.hpp"
#include "sensors.hpp"
#include "telem.hpp"

extern "C" void app_main(void)
{
    if (cfg::kIsDrone) {
        motors::init();     // first: puts the motor outputs under LEDC control (low) as early as possible
        sensors::start();
    }

    comms::start();         // creates the rx queue

    if (cfg::kIsDrone) {
        control::start();   // reads from the rx queue
        telem::start(cfg::kPeerMac);   // needs sensors and comms; streams to the controller
    } else {
        bench_controller_start();
    }
}
