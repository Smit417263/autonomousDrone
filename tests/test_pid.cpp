/// @file test_pid.cpp
/// @brief Unit tests for the PID controller.
///
/// These tests verify the fundamental behaviour of the PID loop:
///   - Proportional response to error.
///   - Integral accumulation over time.
///   - Derivative response to changing error.
///   - Output clamping / anti-windup.

#include "flight_controller.h"

#include <cassert>
#include <cmath>
#include <cstdio>

static constexpr double kEps = 1e-4;

static bool approx(double a, double b) {
    return std::abs(a - b) < kEps;
}

// ─── PID tests ──────────────────────────────────────────────────────────────

static bool test_pid_proportional_only() {
    // With Ki = Kd = 0, the output should be Kp * error.
    control::PidController pid(2.0, 0.0, 0.0, -100, 100);
    double out = pid.compute(/*setpoint=*/10.0, /*measured=*/6.0, /*dt=*/0.01);
    // error = 4, Kp = 2 → expected output = 8.
    assert(approx(out, 8.0));
    return true;
}

static bool test_pid_integral_accumulates() {
    control::PidController pid(0.0, 1.0, 0.0, -100, 100);
    // Feed a constant error of 5 for 10 steps of dt = 0.1 s.
    double out = 0;
    for (int i = 0; i < 10; ++i) {
        out = pid.compute(5.0, 0.0, 0.1);
    }
    // Integral ≈ 5 * 10 * 0.1 = 5.0; Ki = 1 → output ≈ 5.0.
    assert(approx(out, 5.0));
    return true;
}

static bool test_pid_derivative_responds_to_change() {
    control::PidController pid(0.0, 0.0, 1.0, -1000, 1000);
    // First call – derivative is zero (no previous error).
    (void)pid.compute(0.0, 0.0, 0.1);
    // Second call with a sudden error change.
    double out = pid.compute(10.0, 0.0, 0.1);
    // d(error)/dt = (10 - 0) / 0.1 = 100; Kd = 1 → output = 100.
    assert(approx(out, 100.0));
    return true;
}

static bool test_pid_output_clamping() {
    control::PidController pid(10.0, 0.0, 0.0, -5, 5);
    double out = pid.compute(100.0, 0.0, 0.01);
    // Kp * error = 1000 but output should be clamped to 5.
    assert(approx(out, 5.0));
    return true;
}

static bool test_pid_negative_clamping() {
    control::PidController pid(10.0, 0.0, 0.0, -5, 5);
    double out = pid.compute(-100.0, 0.0, 0.01);
    assert(approx(out, -5.0));
    return true;
}

static bool test_pid_reset() {
    control::PidController pid(1.0, 1.0, 1.0, -100, 100);
    (void)pid.compute(10.0, 0.0, 0.1);
    (void)pid.compute(10.0, 0.0, 0.1);
    pid.reset();
    // After reset the first call should behave like a fresh controller.
    double out = pid.compute(5.0, 0.0, 0.1);
    // P = 5, I = 5*0.1 = 0.5, D = 0 (first call after reset).
    assert(approx(out, 5.5));
    return true;
}

static bool test_pid_set_gains() {
    control::PidController pid(1.0, 0.0, 0.0, -100, 100);
    pid.set_gains(3.0, 0.0, 0.0);
    assert(approx(pid.kp(), 3.0));
    double out = pid.compute(4.0, 0.0, 0.01);
    assert(approx(out, 12.0));
    return true;
}

static bool test_pid_zero_dt_returns_zero() {
    control::PidController pid(1.0, 1.0, 1.0, -100, 100);
    double out = pid.compute(10.0, 0.0, 0.0);
    assert(approx(out, 0.0));
    return true;
}

// ─── Runner ─────────────────────────────────────────────────────────────────

#define RUN(test) do {                              \
    if (test()) {                                   \
        std::printf("  PASS  %s\n", #test);         \
    } else {                                        \
        std::printf("  FAIL  %s\n", #test);         \
        failures++;                                 \
    }                                               \
} while (0)

int main() {
    int failures = 0;
    std::puts("=== PID Controller Unit Tests ===\n");

    RUN(test_pid_proportional_only);
    RUN(test_pid_integral_accumulates);
    RUN(test_pid_derivative_responds_to_change);
    RUN(test_pid_output_clamping);
    RUN(test_pid_negative_clamping);
    RUN(test_pid_reset);
    RUN(test_pid_set_gains);
    RUN(test_pid_zero_dt_returns_zero);

    std::printf("\n%d test(s) failed.\n", failures);
    return failures;
}
