#pragma once
/// @file scenarios.h
/// @brief Predefined test scenarios for the drone simulation.

#include "flight_patterns.h"
#include "navigation.h"
#include "obstacle.h"

#include <string>
#include <vector>

namespace scenarios {

struct Scenario {
    std::string name;
    std::string description;
    std::vector<nav::Waypoint> waypoints;
    std::vector<obstacle::Obstacle> obstacles;
};

inline std::vector<Scenario> get_all() {
    return {
        {"Simple Square", "Basic rectangular course at 10m altitude", {
            {{0, 0, 10}, 2.0, "Launch"},
            {{50, 0, 10}, 0, "Leg 1"},
            {{50, 30, 10}, 0, "Leg 2"},
            {{0, 30, 10}, 0, "Leg 3"},
            {{0, 0, 10}, 0, "Return"},
        }, {}},
        {"Obstacle Slalom", "Navigate between towers", {
            {{0, 0, 15}, 2.0, "Launch"},
            {{35, -5, 15}, 0, "Dodge A"},
            {{50, 10, 20}, 0.5, "Climb turn"},
            {{50, 35, 12}, 0, "Descend"},
            {{30, 50, 25}, 0.5, "High cross"},
            {{5, 45, 15}, 0, "Dodge C"},
            {{0, 20, 10}, 0, "Return leg"},
            {{0, 0, 15}, 0, "Return"},
        }, {
            {{25, 5, 0}, 4, 3, "Tower A"},
            {{40, 20, 0}, 5, 3, "Tower B"},
            {{15, 35, 0}, 3.5, 2.5, "Tower C"},
            {{55, 45, 0}, 4.5, 3, "Tower D"},
        }},
        {"Altitude Challenge", "Rapid altitude changes", {
            {{0, 0, 5}, 1.0, "Low start"},
            {{30, 0, 25}, 0, "Climb"},
            {{30, 30, 5}, 0, "Dive"},
            {{0, 30, 20}, 0, "Climb again"},
            {{0, 0, 5}, 0, "Return low"},
        }, {}},
        {"Speed Run", "Long straight legs at max speed", {
            {{0, 0, 10}, 1.0, "Launch"},
            {{100, 0, 10}, 0, "Far east"},
            {{100, 80, 10}, 0, "Far NE"},
            {{0, 80, 10}, 0, "Far north"},
            {{0, 0, 10}, 0, "Return"},
        }, {}},
        {"Tight Corridors", "Navigate narrow gaps between obstacles", {
            {{0, 0, 12}, 2.0, "Launch"},
            {{20, 10, 12}, 0, "Enter corridor"},
            {{40, 10, 12}, 0, "Mid corridor"},
            {{40, 30, 12}, 0, "Turn"},
            {{20, 30, 12}, 0, "Exit corridor"},
            {{0, 0, 12}, 0, "Return"},
        }, {
            {{20, 5, 0}, 3, 2, "Wall 1"},
            {{20, 15, 0}, 3, 2, "Wall 2"},
            {{40, 5, 0}, 3, 2, "Wall 3"},
            {{40, 15, 0}, 3, 2, "Wall 4"},
            {{30, 25, 0}, 3, 2, "Wall 5"},
            {{30, 35, 0}, 3, 2, "Wall 6"},
        }},
        {"Grid Survey",
         "100x60m lawnmower survey at 15m altitude, 10m line spacing",
         flight_patterns::grid_survey({0, 0, 0}, 100, 60, 15, 10, "GS"),
         {}},
        {"Orbit POI",
         "20m-radius orbit at 12m altitude, 12 photo stations with 1s loiter",
         flight_patterns::orbit_pattern({30, 30, 0}, 20, 12, 12, 1.0, "ORB"),
         {}},
        {"Spiral Search",
         "Expanding spiral search from 5m to 40m radius at 10m altitude",
         flight_patterns::spiral_pattern({25, 25, 0}, 5, 40, 10, 24, "SPR"),
         {}},
    };
}

} // namespace scenarios
