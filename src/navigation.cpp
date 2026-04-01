/// @file navigation.cpp
/// @brief Waypoint-following navigation and mission management.
///
/// The Navigator sequences through an ordered list of waypoints, commanding
/// the FlightController to fly to each one in turn.  It handles:
///   - Automatic takeoff to the altitude of the first waypoint.
///   - Loiter timers at each waypoint.
///   - Return-to-home when the mission completes or the battery is low.
///   - Pause / resume / abort commands.

#include "navigation.h"
#include "drone_config.h"

#include <cmath>

namespace nav {

// ═══════════════════════════════════════════════════════════════════════════
//  MissionState helpers
// ═══════════════════════════════════════════════════════════════════════════

std::string to_string(MissionState state) {
    switch (state) {
        case MissionState::kIdle:          return "Idle";
        case MissionState::kTakingOff:     return "Taking Off";
        case MissionState::kNavigating:    return "Navigating";
        case MissionState::kLoitering:     return "Loitering";
        case MissionState::kReturningHome: return "Returning Home";
        case MissionState::kLanding:       return "Landing";
        case MissionState::kComplete:      return "Complete";
        case MissionState::kAborted:       return "Aborted";
    }
    return "Unknown";
}

// ═══════════════════════════════════════════════════════════════════════════
//  Navigator
// ═══════════════════════════════════════════════════════════════════════════

Navigator::Navigator(control::FlightController& controller,
                     const drone::Drone&        drone)
    : controller_{controller}
    , drone_{drone}
{}

// ── Mission building ────────────────────────────────────────────────────────

void Navigator::add_waypoint(const Waypoint& wp) {
    if (waypoints_.size() < static_cast<std::size_t>(config::kMaxWaypoints)) {
        waypoints_.push_back(wp);
    }
}

void Navigator::add_waypoint(const drone::Vec3& position) {
    add_waypoint(Waypoint{position, config::kDefaultLoiterTimeSec, ""});
}

void Navigator::clear_mission() {
    waypoints_.clear();
    wp_index_ = 0;
    state_    = MissionState::kIdle;
    paused_   = false;
}

std::size_t Navigator::waypoint_count() const {
    return waypoints_.size();
}

std::optional<std::size_t> Navigator::current_waypoint_index() const {
    if (state_ == MissionState::kNavigating ||
        state_ == MissionState::kLoitering) {
        return wp_index_;
    }
    return std::nullopt;
}

// ── Mission control ─────────────────────────────────────────────────────────

bool Navigator::start_mission() {
    if (waypoints_.empty()) return false;
    if (state_ != MissionState::kIdle && state_ != MissionState::kComplete) {
        return false;   // A mission is already in progress.
    }

    // Record the current position as "home" for return-to-home.
    home_position_ = drone_.position();

    // Reset state.
    wp_index_       = 0;
    loiter_elapsed_ = 0.0;
    paused_         = false;

    // Begin by taking off to the altitude of the first waypoint.
    const double target_alt = waypoints_.front().position.z;
    controller_.takeoff(target_alt > 0 ? target_alt : config::kDefaultAltitudeM);
    state_ = MissionState::kTakingOff;

    return true;
}

void Navigator::pause() {
    if (state_ == MissionState::kNavigating ||
        state_ == MissionState::kLoitering) {
        paused_ = true;
        controller_.hover();
    }
}

void Navigator::resume() {
    if (!paused_) return;
    paused_ = false;

    // Re-issue the command to the current waypoint.
    if (wp_index_ < waypoints_.size()) {
        controller_.go_to(waypoints_[wp_index_].position);
        state_ = MissionState::kNavigating;
    }
}

void Navigator::abort() {
    paused_ = false;
    state_  = MissionState::kReturningHome;
    // Fly back to home at the current altitude, then descend.
    drone::Vec3 rth = home_position_;
    rth.z = drone_.position().z;   // Maintain altitude during transit.
    controller_.go_to(rth);
}

// ── Tick ────────────────────────────────────────────────────────────────────

void Navigator::update(double dt) {
    if (paused_) return;

    check_battery_for_rth();

    switch (state_) {

        // ── Taking off ──────────────────────────────────────────────────
        case MissionState::kTakingOff:
            if (controller_.is_target_reached()) {
                // Takeoff complete – head to the first waypoint.
                controller_.go_to(waypoints_[wp_index_].position);
                state_ = MissionState::kNavigating;
            }
            break;

        // ── Flying to a waypoint ────────────────────────────────────────
        case MissionState::kNavigating:
            if (controller_.is_target_reached()) {
                // Notify listener.
                if (wp_reached_cb_) {
                    wp_reached_cb_(wp_index_, waypoints_[wp_index_]);
                }

                // Start loiter timer if configured.
                if (waypoints_[wp_index_].loiter_time_sec > 0.0) {
                    controller_.hover();
                    loiter_elapsed_ = 0.0;
                    state_ = MissionState::kLoitering;
                } else {
                    advance_waypoint();
                }
            }
            break;

        // ── Hovering at a waypoint ──────────────────────────────────────
        case MissionState::kLoitering:
            loiter_elapsed_ += dt;
            if (loiter_elapsed_ >= waypoints_[wp_index_].loiter_time_sec) {
                advance_waypoint();
            }
            break;

        // ── Returning to home ───────────────────────────────────────────
        case MissionState::kReturningHome:
            if (controller_.is_target_reached()) {
                controller_.land();
                state_ = MissionState::kLanding;
            }
            break;

        // ── Landing ─────────────────────────────────────────────────────
        case MissionState::kLanding:
            if (drone_.state() == drone::DroneState::kDisarmed) {
                state_ = MissionState::kComplete;
                if (mission_done_cb_) mission_done_cb_();
            }
            break;

        // Nothing to do in these states.
        case MissionState::kIdle:
        case MissionState::kComplete:
        case MissionState::kAborted:
            break;
    }
}

// ── Callbacks ───────────────────────────────────────────────────────────────

void Navigator::on_waypoint_reached(WaypointReachedCb cb) { wp_reached_cb_   = std::move(cb); }
void Navigator::on_mission_complete(MissionCompleteCb cb) { mission_done_cb_ = std::move(cb); }

// ── Private helpers ─────────────────────────────────────────────────────────

void Navigator::advance_waypoint() {
    ++wp_index_;
    if (wp_index_ < waypoints_.size()) {
        // Fly to the next waypoint.
        controller_.go_to(waypoints_[wp_index_].position);
        state_ = MissionState::kNavigating;
    } else {
        // All waypoints visited – return to home.
        drone::Vec3 rth = home_position_;
        rth.z = drone_.position().z;
        controller_.go_to(rth);
        state_ = MissionState::kReturningHome;
    }
}

void Navigator::check_battery_for_rth() {
    // If the battery drops below the low threshold and we aren't already
    // heading home, trigger an automatic return-to-home.
    if (drone_.battery_pct() < config::kLowBatteryThresholdPct &&
        state_ != MissionState::kReturningHome &&
        state_ != MissionState::kLanding &&
        state_ != MissionState::kComplete &&
        state_ != MissionState::kAborted) {
        abort();
    }
}

} // namespace nav
