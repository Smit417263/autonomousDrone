#pragma once
/// @file navigation.h
/// @brief Waypoint-based mission planner and path follower.
///
/// The Navigator holds an ordered list of waypoints and drives the
/// FlightController from one waypoint to the next.  It supports optional
/// loiter times at each waypoint and automatic return-to-home when the
/// mission completes or the battery drops below a threshold.

#include "drone.h"
#include "flight_controller.h"

#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace nav {

// ─── Waypoint ───────────────────────────────────────────────────────────────

struct Waypoint {
    drone::Vec3 position;          ///< Target 3-D position (ENU, metres).
    double      loiter_time_sec;   ///< Time to hover at the waypoint (0 = fly through).
    std::string label;             ///< Optional human-readable label.
};

// ─── Mission state ──────────────────────────────────────────────────────────

enum class MissionState : uint8_t {
    kIdle,          ///< No mission loaded or mission complete.
    kTakingOff,     ///< Initial climb to first waypoint altitude.
    kNavigating,    ///< Flying between waypoints.
    kLoitering,     ///< Hovering at a waypoint for the specified duration.
    kReturningHome, ///< Flying back to launch point.
    kLanding,       ///< Descending at home position.
    kComplete,      ///< Mission finished successfully.
    kAborted        ///< Mission aborted (e.g. low battery, user command).
};

[[nodiscard]] std::string to_string(MissionState state);

// ─── Callbacks ──────────────────────────────────────────────────────────────
/// Optional callbacks the caller can register to be notified of mission
/// events (useful for logging, telemetry, or UI updates).

using WaypointReachedCb = std::function<void(std::size_t index,
                                              const Waypoint& wp)>;
using MissionCompleteCb = std::function<void()>;

// ─── Navigator ──────────────────────────────────────────────────────────────

class Navigator {
public:
    /// @param controller  Reference to the flight controller that will
    ///                    execute movement commands.
    /// @param drone       Reference to the drone (read-only, for state
    ///                    queries such as battery level).
    Navigator(control::FlightController& controller,
              const drone::Drone&        drone);

    // ── Mission building ────────────────────────────────────────────────

    /// Add a waypoint to the end of the current mission plan.
    void add_waypoint(const Waypoint& wp);

    /// Add a waypoint using just a position (no loiter, no label).
    void add_waypoint(const drone::Vec3& position);

    /// Remove all waypoints and reset mission state.
    void clear_mission();

    /// How many waypoints are in the current plan?
    [[nodiscard]] std::size_t waypoint_count() const;

    /// Get the index of the waypoint currently being targeted.
    [[nodiscard]] std::optional<std::size_t> current_waypoint_index() const;

    // ── Mission control ─────────────────────────────────────────────────

    /// Begin executing the loaded mission.  The drone must be disarmed and
    /// on the ground; takeoff is handled automatically.
    /// @return true if the mission was started, false on error.
    [[nodiscard]] bool start_mission();

    /// Pause the mission and hover in place.
    void pause();

    /// Resume a paused mission.
    void resume();

    /// Abort the mission and initiate return-to-home + landing.
    void abort();

    // ── Tick ────────────────────────────────────────────────────────────

    /// Call every control cycle.  Manages transitions between waypoints,
    /// loiter timers, and return-to-home logic.
    /// @param dt  Time since last call (seconds).
    void update(double dt);

    // ── State queries ───────────────────────────────────────────────────
    [[nodiscard]] MissionState mission_state() const { return state_; }

    // ── Callbacks ───────────────────────────────────────────────────────
    void on_waypoint_reached(WaypointReachedCb cb);
    void on_mission_complete(MissionCompleteCb cb);

private:
    control::FlightController& controller_;
    const drone::Drone&        drone_;

    std::vector<Waypoint> waypoints_;
    std::size_t           wp_index_ = 0;
    MissionState          state_    = MissionState::kIdle;

    drone::Vec3 home_position_;       ///< Recorded on takeoff.
    double      loiter_elapsed_ = 0;  ///< Seconds spent at current waypoint.
    bool        paused_         = false;

    WaypointReachedCb wp_reached_cb_;
    MissionCompleteCb mission_done_cb_;

    /// Advance to the next waypoint or begin return-to-home.
    void advance_waypoint();

    /// Check battery and trigger return-to-home if needed.
    void check_battery_for_rth();
};

} // namespace nav
