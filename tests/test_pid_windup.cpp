/// @file test_pid_windup.cpp
/// @brief Isolates the PID anti-windup behavior for a large setpoint step,
///        simulating the horizontal approach to waypoint 1 (50m away) without
///        sensor noise.

#include "flight_controller.h"
#include "drone_config.h"

#include <cmath>
#include <cstdio>

int main() {
    std::puts("=== PID Anti-Windup Analysis ===\n");
    std::puts("Simulating position X PID: target=50, start=0, no noise.\n");

    // Mirror the position X PID from FlightController
    control::PidController pid(config::kPositionKp, config::kPositionKi, config::kPositionKd,
                               -config::kMaxHorizontalSpeedMs, config::kMaxHorizontalSpeedMs);

    double position = 0.0;
    constexpr double target = 50.0;
    constexpr double dt = config::kSimTimeStepSec;
    double next_log = 0.0;

    for (int tick = 0; tick < 20000; ++tick) {  // 200 seconds max
        double t = tick * dt;
        double error = target - position;
        double velocity = pid.compute(target, position, dt);
        position += velocity * dt;

        if (t >= next_log || std::abs(error) < 2.5) {
            std::printf("  t=%6.2fs  pos=%7.2f  error=%7.2f  vel=%7.2f\n",
                        t, position, target - position, velocity);
            if (std::abs(error) < 2.5)
                next_log = t + 0.5;  // log more frequently near target
            else
                next_log = t + 2.0;
        }

        if (std::abs(target - position) < 0.1) {
            std::printf("\n  Converged at t=%.2fs\n", t);
            return 0;
        }
    }

    std::printf("\n  FAILED to converge within 200s. Final pos=%.2f, error=%.2f\n",
                position, target - position);
    return 1;
}
