#pragma once
/// @file battery_model.h
/// @brief Realistic non-linear LiPo battery model (header-only).
///
/// Models voltage as a function of state-of-charge with a characteristic LiPo
/// discharge curve, voltage sag under load (internal resistance), temperature
/// rise under load, and current draw proportional to thrust.

#include "drone_config.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace battery {

/// Non-linear LiPo battery model with voltage sag, temperature, and
/// current-draw modelling.
class BatteryModel {
public:
    BatteryModel() = default;

    /// Advance the battery state by @p dt seconds.
    /// @param dt          Time step in seconds.
    /// @param thrust_frac Thrust fraction in [0, 1] (0 = idle, 1 = max speed).
    void update(double dt, double thrust_frac) {
        thrust_frac = std::clamp(thrust_frac, 0.0, 1.0);

        // ── Current draw model ──────────────────────────────────────────
        // Idle ~2 A, hover ~15 A, max thrust ~35 A.
        current_amps_ = kIdleCurrentA + thrust_frac * (kMaxCurrentA - kIdleCurrentA);

        // ── SOC depletion (coulomb counting) ────────────────────────────
        // capacity_mah_ is in mAh; convert current (A) * dt (s) to mAh.
        const double mah_used = current_amps_ * (dt / 3600.0) * 1000.0;
        charge_remaining_mah_ -= mah_used;
        if (charge_remaining_mah_ < 0.0) charge_remaining_mah_ = 0.0;

        soc_ = (charge_remaining_mah_ / effective_capacity_mah()) * 100.0;
        soc_ = std::clamp(soc_, 0.0, 100.0);

        // ── Temperature model ───────────────────────────────────────────
        // Heating: ~0.01 C per amp-second.
        // Cooling: exponential decay toward ambient.
        const double heating = kHeatingCoeff * current_amps_ * dt;
        const double cooling = kCoolingCoeff * (temperature_c_ - kAmbientTempC) * dt;
        temperature_c_ += heating - cooling;

        // ── Voltage computation ─────────────────────────────────────────
        voltage_ = nominal_voltage(soc_) - current_amps_ * internal_resistance();
        if (voltage_ < config::kBatteryEmptyVoltage) {
            voltage_ = config::kBatteryEmptyVoltage;
        }
    }

    // ── Accessors ───────────────────────────────────────────────────────────
    [[nodiscard]] double soc()              const { return soc_; }
    [[nodiscard]] double voltage()          const { return voltage_; }
    [[nodiscard]] double current_amps()     const { return current_amps_; }
    [[nodiscard]] double temperature_c()    const { return temperature_c_; }

    /// Estimated remaining flight time in seconds based on current draw rate.
    [[nodiscard]] double time_remaining_sec() const {
        if (current_amps_ < 0.01) return 99999.0;
        // remaining mAh / current (in mA) * 3600 → seconds
        const double remaining_hours = charge_remaining_mah_ / (current_amps_ * 1000.0);
        return remaining_hours * 3600.0;
    }

    /// Deplete or charge the battery by a delta SOC percentage.
    /// Used for compatibility with the existing adjust_battery() API.
    void adjust_soc(double delta_pct) {
        soc_ += delta_pct;
        soc_ = std::clamp(soc_, 0.0, 100.0);
        charge_remaining_mah_ = soc_ / 100.0 * config::kBatteryCapacityMah;
        voltage_ = nominal_voltage(soc_);
    }

private:
    // ── State ───────────────────────────────────────────────────────────────
    double soc_                  = 100.0;
    double voltage_              = config::kBatteryFullVoltage;
    double current_amps_         = 0.0;
    double temperature_c_        = kAmbientTempC;
    double charge_remaining_mah_ = config::kBatteryCapacityMah;

    // ── Constants ───────────────────────────────────────────────────────────
    static constexpr double kIdleCurrentA  = 2.0;
    static constexpr double kHoverCurrentA = 15.0;
    static constexpr double kMaxCurrentA   = 35.0;

    static constexpr double kAmbientTempC  = 20.0;
    static constexpr double kHeatingCoeff  = 0.01;   // degC per amp-second
    static constexpr double kCoolingCoeff  = 0.005;   // 1/s decay rate

    /// Base internal resistance (Ohm) at full charge.
    static constexpr double kBaseResistanceOhm = 0.015;

    // ── Non-linear discharge curve (lookup table) ───────────────────────────
    // Maps SOC percentage → per-cell voltage (4S LiPo: multiply by 4).
    // LiPo cells hold ~3.7 V across the middle range and drop sharply below 20%.
    struct LutEntry {
        double soc_pct;
        double cell_voltage;
    };

    static constexpr std::array<LutEntry, 11> kDischargeLut {{
        {100.0, 4.20},
        { 90.0, 4.06},
        { 80.0, 3.93},
        { 70.0, 3.83},
        { 60.0, 3.76},
        { 50.0, 3.72},
        { 40.0, 3.69},
        { 30.0, 3.65},
        { 20.0, 3.58},
        { 10.0, 3.40},
        {  0.0, 3.30},
    }};

    /// Interpolate the open-circuit voltage for a 4S pack from the LUT.
    [[nodiscard]] static double nominal_voltage(double soc_pct) {
        soc_pct = std::clamp(soc_pct, 0.0, 100.0);

        // Find the two bracketing entries.
        for (std::size_t i = 0; i + 1 < kDischargeLut.size(); ++i) {
            const auto& hi = kDischargeLut[i];
            const auto& lo = kDischargeLut[i + 1];
            if (soc_pct >= lo.soc_pct) {
                const double t = (soc_pct - lo.soc_pct) / (hi.soc_pct - lo.soc_pct);
                const double cell_v = lo.cell_voltage + t * (hi.cell_voltage - lo.cell_voltage);
                return cell_v * 4.0;   // 4S pack
            }
        }
        return kDischargeLut.back().cell_voltage * 4.0;
    }

    /// Internal resistance increases as the battery depletes and heats up.
    [[nodiscard]] double internal_resistance() const {
        // Resistance roughly doubles from 100 % → 0 % SOC.
        const double soc_factor = 1.0 + (100.0 - soc_) / 100.0;
        // High temperature also increases resistance slightly.
        const double temp_factor = 1.0 + std::max(0.0, temperature_c_ - 40.0) * 0.02;
        return kBaseResistanceOhm * soc_factor * temp_factor;
    }

    /// Effective capacity (mAh) reduced at high temperature.
    [[nodiscard]] double effective_capacity_mah() const {
        // Above 45 C, capacity degrades by 1 % per degree.
        if (temperature_c_ > 45.0) {
            const double penalty = 1.0 - 0.01 * (temperature_c_ - 45.0);
            return config::kBatteryCapacityMah * std::max(penalty, 0.5);
        }
        return config::kBatteryCapacityMah;
    }
};

} // namespace battery
