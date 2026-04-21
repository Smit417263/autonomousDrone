/// @file visualizer.cpp
/// @brief Dear ImGui + GLFW/OpenGL3 visualizer for the drone simulation.
///
/// Layout:
///   Before mission: Left = 2-D map preview, Right = setup screen (scenario
///     selection, custom route builder, START MISSION button).
///   During mission: Left = FPV camera (top 48%) + 2-D map (bottom),
///     Right = telemetry + charts.  Bottom = timeline scrubber.

// ─── Suppress warnings from third-party headers ──────────────────────────────
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wformat-nonliteral"
#pragma GCC diagnostic ignored "-Wdouble-promotion"

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <GLFW/glfw3.h>

#pragma GCC diagnostic pop
// ─────────────────────────────────────────────────────────────────────────────

#include "visualizer.h"
#include "fpv_renderer.h"
#include "scenarios.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

// ─── Internal rendering helpers (anonymous namespace) ────────────────────────
namespace {

// ── Copyable render snapshot (no mutex) ─────────────────────────────────────
struct RenderSnap {
    TelemetryFrame           latest;
    std::vector<drone::Vec3> trail;
    std::vector<nav::Waypoint>      waypoints;
    std::vector<obstacle::Obstacle> obstacles;
    std::vector<float>       battery_history;
    std::vector<float>       altitude_history;
    std::vector<SharedState::HistoryEntry> history;
    bool                     sim_done    = false;
    bool                     sim_started = false;
};

RenderSnap take_snapshot(SharedState& state) {
    RenderSnap s;
    std::lock_guard<std::mutex> lk(state.mtx);
    s.latest           = state.latest;
    s.trail            = state.trail;
    s.waypoints        = state.waypoints;
    s.obstacles        = state.obstacles;
    s.battery_history  = state.battery_history;
    s.altitude_history = state.altitude_history;
    s.history          = state.history;
    s.sim_done         = state.sim_done.load();
    s.sim_started      = state.sim_started.load();
    return s;
}

// ── 2-D map coordinate transform ────────────────────────────────────────────
static constexpr float kMapPad = 30.f;

struct MapXform {
    ImVec2 origin, size;
    float  sx, sy, wx0, wy0;

    ImVec2 w2c(float wx, float wy) const {
        return {
            origin.x + kMapPad + (wx - wx0) * sx,
            origin.y + size.y - kMapPad - (wy - wy0) * sy
        };
    }
};

MapXform make_xform(const std::vector<nav::Waypoint>& wps,
                    const std::vector<obstacle::Obstacle>& obs,
                    ImVec2 origin, ImVec2 size) {
    float mn_x = 0.f, mx_x = 1.f, mn_y = 0.f, mx_y = 1.f;
    for (const auto& w : wps) {
        mn_x = std::min(mn_x, (float)w.position.x);
        mx_x = std::max(mx_x, (float)w.position.x);
        mn_y = std::min(mn_y, (float)w.position.y);
        mx_y = std::max(mx_y, (float)w.position.y);
    }
    for (const auto& o : obs) {
        float r = (float)o.avoidance_radius();
        mn_x = std::min(mn_x, (float)o.center.x - r);
        mx_x = std::max(mx_x, (float)o.center.x + r);
        mn_y = std::min(mn_y, (float)o.center.y - r);
        mx_y = std::max(mx_y, (float)o.center.y + r);
    }
    float margin = std::max(mx_x - mn_x, mx_y - mn_y) * 0.10f + 1.f;
    mn_x -= margin; mn_y -= margin;
    mx_x += margin; mx_y += margin;

    float avail = std::min(size.x, size.y) - 2.f * kMapPad;
    float rng   = std::max(mx_x - mn_x, mx_y - mn_y);
    float scale = (rng > 0.f) ? avail / rng : 1.f;

    MapXform t;
    t.origin = origin; t.size = size;
    t.sx = t.sy = scale;
    t.wx0 = mn_x; t.wy0 = mn_y;
    return t;
}

// ── 2-D map drawing ──────────────────────────────────────────────────────────
void draw_map(const RenderSnap& s, std::size_t trail_count,
              const TelemetryFrame& disp,
              ImDrawList* dl, ImVec2 origin, ImVec2 size) {
    const ImVec2 br = {origin.x + size.x, origin.y + size.y};
    dl->AddRectFilled(origin, br, IM_COL32(14, 16, 26, 255));
    dl->AddRect      (origin, br, IM_COL32(55, 65, 105, 255), 0.f, 0, 1.5f);
    dl->AddText({origin.x + 8.f, origin.y + 6.f},
                IM_COL32(90, 110, 170, 200),
                "TOP-DOWN VIEW  (X = east   Y = north)");

    if (s.waypoints.empty() && s.obstacles.empty()) return;
    const MapXform t = make_xform(s.waypoints, s.obstacles, origin, size);

    // Grid
    {
        const ImU32 gc = IM_COL32(30, 36, 58, 255);
        const int   gn = 8;
        for (int i = 0; i <= gn; ++i) {
            float fx = origin.x + kMapPad +
                       (float)i * (size.x - 2.f*kMapPad) / (float)gn;
            float fy = origin.y + kMapPad +
                       (float)i * (size.y - 2.f*kMapPad) / (float)gn;
            dl->AddLine({fx, origin.y+kMapPad}, {fx, origin.y+size.y-kMapPad}, gc);
            dl->AddLine({origin.x+kMapPad, fy}, {origin.x+size.x-kMapPad, fy}, gc);
        }
    }

    // Obstacles
    for (const auto& obs : s.obstacles) {
        const ImVec2 c = t.w2c((float)obs.center.x, (float)obs.center.y);
        const float pr = (float)obs.radius * t.sx;
        const float ar = (float)obs.avoidance_radius() * t.sx;

        dl->AddCircle(c, ar * 2.5f, IM_COL32(255, 80, 80, 40), 0, 1.0f);
        dl->AddCircleFilled(c, ar, IM_COL32(255, 50, 50, 35));
        dl->AddCircle      (c, ar, IM_COL32(255, 100, 60, 120), 0, 1.5f);
        dl->AddCircleFilled(c, pr, IM_COL32(200, 40, 40, 180));
        dl->AddCircle      (c, pr, IM_COL32(255, 120, 80, 220), 0, 2.0f);
        if (!obs.label.empty())
            dl->AddText({c.x + pr + 4.f, c.y - 7.f},
                        IM_COL32(255, 150, 100, 200),
                        obs.label.c_str());
    }

    // Planned path lines
    for (std::size_t i = 1; i < s.waypoints.size(); ++i) {
        ImVec2 a = t.w2c((float)s.waypoints[i-1].position.x,
                         (float)s.waypoints[i-1].position.y);
        ImVec2 b = t.w2c((float)s.waypoints[i].position.x,
                         (float)s.waypoints[i].position.y);
        dl->AddLine(a, b, IM_COL32(50, 90, 160, 180), 1.5f);
    }

    // Drone trail
    {
        const std::size_t n = std::min(trail_count, s.trail.size());
        for (std::size_t i = 1; i < n; ++i) {
            const int alpha = (int)(55 + 185 * ((float)i / (float)n));
            ImVec2 a = t.w2c((float)s.trail[i-1].x, (float)s.trail[i-1].y);
            ImVec2 b = t.w2c((float)s.trail[i].x,   (float)s.trail[i].y);
            dl->AddLine(a, b, IM_COL32(0, 210, 130, alpha), 2.2f);
        }
    }

    // Waypoint markers
    for (std::size_t i = 0; i < s.waypoints.size(); ++i) {
        const ImVec2 p = t.w2c((float)s.waypoints[i].position.x,
                                (float)s.waypoints[i].position.y);
        const bool cur  = (i == disp.current_wp);
        const bool past = (i <  disp.current_wp);
        const ImU32 fill = cur  ? IM_COL32(255, 210,  0, 255)
                         : past ? IM_COL32( 80, 175, 80, 220)
                                : IM_COL32( 80, 120, 210, 180);
        const float r = cur ? 9.f : 6.f;
        dl->AddCircleFilled(p, r, fill);
        dl->AddCircle      (p, r, IM_COL32(220, 220, 255, 200), 0, 1.5f);
        if (!s.waypoints[i].label.empty())
            dl->AddText({p.x + r + 4.f, p.y - 7.f},
                        IM_COL32(180, 190, 255, 200),
                        s.waypoints[i].label.c_str());
    }

    // Drone marker (only when sim is running)
    if (disp.sim_time > 0.0 || disp.drone_state != drone::DroneState::kDisarmed) {
        const ImVec2 c = t.w2c((float)disp.position.x, (float)disp.position.y);
        const float r = 10.f;
        dl->AddTriangleFilled({c.x,         c.y - r},
                              {c.x - r*0.6f, c.y + r*0.55f},
                              {c.x + r*0.6f, c.y + r*0.55f},
                              IM_COL32(255, 65, 65, 255));
        dl->AddTriangle      ({c.x,         c.y - r},
                              {c.x - r*0.6f, c.y + r*0.55f},
                              {c.x + r*0.6f, c.y + r*0.55f},
                              IM_COL32(255, 255, 255, 210), 1.5f);
    }
}

// ── Battery color: green -> yellow -> red ─────────────────────────────────────
ImVec4 bat_col(float pct) {
    if (pct > 50.f) return {0.20f, 0.85f, 0.30f, 1.f};
    if (pct > 20.f) return {0.95f, 0.75f, 0.10f, 1.f};
    return                 {0.90f, 0.20f, 0.15f, 1.f};
}

// ── Setup screen (scenario selection + custom route builder) ─────────────────
void render_setup_panel(SharedState& state, const RenderSnap& snap,
                        float width, float height) {
    ImGui::BeginChild("##setup_right", {width, height}, true);

    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.65f, 0.88f, 1.f, 1.f));
    ImGui::Text("MISSION SETUP");
    ImGui::PopStyleColor();
    ImGui::Separator();
    ImGui::Spacing();

    // ── Persistent setup state ──────────────────────────────────────────────
    static int  combo_idx = 0;   // 0 = Custom, 1+ = predefined scenarios
    static auto all_scenarios = scenarios::get_all();

    ImGui::TextDisabled("SELECT SCENARIO");
    const char* current_label = (combo_idx == 0)
        ? "Custom Route"
        : all_scenarios[(std::size_t)(combo_idx - 1)].name.c_str();
    if (ImGui::BeginCombo("##scenario", current_label)) {
        if (ImGui::Selectable("Custom Route", combo_idx == 0)) {
            combo_idx = 0;
            std::lock_guard<std::mutex> lk(state.mtx);
            state.waypoints.clear();
            state.obstacles.clear();
            state.selected_scenario.store(-1);
        }
        for (std::size_t i = 0; i < all_scenarios.size(); ++i) {
            int idx = (int)i + 1;
            bool selected = (combo_idx == idx);
            if (ImGui::Selectable(all_scenarios[i].name.c_str(), selected)) {
                combo_idx = idx;
                std::lock_guard<std::mutex> lk(state.mtx);
                state.waypoints = all_scenarios[i].waypoints;
                state.obstacles = all_scenarios[i].obstacles;
                state.selected_scenario.store((int)i);
            }
        }
        ImGui::EndCombo();
    }

    // Description
    if (combo_idx > 0) {
        const auto& sc = all_scenarios[(std::size_t)(combo_idx - 1)];
        ImGui::TextWrapped("%s", sc.description.c_str());
    }

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // ── Waypoint list ───────────────────────────────────────────────────────
    ImGui::TextDisabled("WAYPOINTS (%zu)", snap.waypoints.size());
    for (std::size_t i = 0; i < snap.waypoints.size(); ++i) {
        const auto& wp = snap.waypoints[i];
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.55f, 0.75f, 1.f, 1.f));
        ImGui::Text("  %zu  (%.0f, %.0f, %.0f)  %s",
                     i, wp.position.x, wp.position.y, wp.position.z,
                     wp.label.c_str());
        ImGui::PopStyleColor();
    }

    ImGui::Spacing();

    // ── Add Waypoint ────────────────────────────────────────────────────────
    ImGui::TextDisabled("ADD WAYPOINT");
    static float wp_x = 0.f, wp_y = 0.f, wp_z = 10.f, wp_loiter = 0.f;
    static char  wp_label[64] = "";

    ImGui::PushItemWidth(60.f);
    ImGui::InputFloat("X##wp", &wp_x, 0, 0, "%.0f");
    ImGui::SameLine();
    ImGui::InputFloat("Y##wp", &wp_y, 0, 0, "%.0f");
    ImGui::SameLine();
    ImGui::InputFloat("Z##wp", &wp_z, 0, 0, "%.0f");
    ImGui::PopItemWidth();

    ImGui::PushItemWidth(60.f);
    ImGui::InputFloat("Loiter##wp", &wp_loiter, 0, 0, "%.1f");
    ImGui::PopItemWidth();
    ImGui::SameLine();
    ImGui::PushItemWidth(120.f);
    ImGui::InputText("Label##wp", wp_label, sizeof(wp_label));
    ImGui::PopItemWidth();

    if (ImGui::Button("Add Waypoint")) {
        nav::Waypoint wp;
        wp.position = {(double)wp_x, (double)wp_y, (double)wp_z};
        wp.loiter_time_sec = (double)wp_loiter;
        wp.label = wp_label;

        std::lock_guard<std::mutex> lk(state.mtx);
        state.waypoints.push_back(wp);
        combo_idx = 0;
        state.selected_scenario.store(-1);
    }
    ImGui::SameLine();
    if (ImGui::Button("Remove Last##wp") && !snap.waypoints.empty()) {
        std::lock_guard<std::mutex> lk(state.mtx);
        if (!state.waypoints.empty()) {
            state.waypoints.pop_back();
        }
        combo_idx = 0;
        state.selected_scenario.store(-1);
    }

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // ── Obstacle list ───────────────────────────────────────────────────────
    ImGui::TextDisabled("OBSTACLES (%zu)", snap.obstacles.size());
    for (std::size_t i = 0; i < snap.obstacles.size(); ++i) {
        const auto& ob = snap.obstacles[i];
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.9f, 0.5f, 0.5f, 1.f));
        ImGui::Text("  %zu  (%.0f, %.0f)  r=%.1f  %s",
                     i, ob.center.x, ob.center.y, ob.radius,
                     ob.label.c_str());
        ImGui::PopStyleColor();
    }

    ImGui::Spacing();

    // ── Add Obstacle ────────────────────────────────────────────────────────
    ImGui::TextDisabled("ADD OBSTACLE");
    static float obs_x = 0.f, obs_y = 0.f, obs_r = 3.f, obs_m = 2.f;
    static char  obs_label[64] = "";

    ImGui::PushItemWidth(60.f);
    ImGui::InputFloat("X##obs", &obs_x, 0, 0, "%.0f");
    ImGui::SameLine();
    ImGui::InputFloat("Y##obs", &obs_y, 0, 0, "%.0f");
    ImGui::SameLine();
    ImGui::InputFloat("R##obs", &obs_r, 0, 0, "%.1f");
    ImGui::SameLine();
    ImGui::InputFloat("M##obs", &obs_m, 0, 0, "%.1f");
    ImGui::PopItemWidth();

    ImGui::PushItemWidth(120.f);
    ImGui::InputText("Label##obs", obs_label, sizeof(obs_label));
    ImGui::PopItemWidth();

    if (ImGui::Button("Add Obstacle")) {
        obstacle::Obstacle ob;
        ob.center = {(double)obs_x, (double)obs_y, 0.0};
        ob.radius = (double)obs_r;
        ob.margin = (double)obs_m;
        ob.label = obs_label;

        std::lock_guard<std::mutex> lk(state.mtx);
        state.obstacles.push_back(ob);
        combo_idx = 0;
        state.selected_scenario.store(-1);
    }
    ImGui::SameLine();
    if (ImGui::Button("Remove Last##obs") && !snap.obstacles.empty()) {
        std::lock_guard<std::mutex> lk(state.mtx);
        if (!state.obstacles.empty()) {
            state.obstacles.pop_back();
        }
        combo_idx = 0;
        state.selected_scenario.store(-1);
    }

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // ── Clear All ───────────────────────────────────────────────────────────
    if (ImGui::Button("Clear All")) {
        std::lock_guard<std::mutex> lk(state.mtx);
        state.waypoints.clear();
        state.obstacles.clear();
        combo_idx = 0;
        state.selected_scenario.store(-1);
    }

    ImGui::Spacing();
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // ── START MISSION button ────────────────────────────────────────────────
    bool can_start = !snap.waypoints.empty();
    if (!can_start) ImGui::BeginDisabled();

    ImGui::PushStyleColor(ImGuiCol_Button,        ImVec4(0.15f, 0.65f, 0.15f, 1.f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,  ImVec4(0.20f, 0.80f, 0.20f, 1.f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive,   ImVec4(0.10f, 0.50f, 0.10f, 1.f));
    ImGui::PushStyleColor(ImGuiCol_Text,           ImVec4(1.f, 1.f, 1.f, 1.f));

    float btn_w = ImGui::GetContentRegionAvail().x;
    if (ImGui::Button("START MISSION", {btn_w, 40.f})) {
        state.sim_started.store(true);
    }

    ImGui::PopStyleColor(4);

    if (!can_start) {
        ImGui::EndDisabled();
        ImGui::TextDisabled("Add at least one waypoint to start.");
    }

    ImGui::EndChild();
}

// ── Full UI frame ─────────────────────────────────────────────────────────────
void render_frame(const RenderSnap& s, SharedState& state, FpvRenderer& fpv) {
    ImGuiIO& io = ImGui::GetIO();

    const bool in_setup = !s.sim_started && !s.sim_done;

    // ── Replay state (persists across frames) ───────────────────────────────
    static bool replay_mode = false;
    static int  scrub_idx   = 0;
    static bool was_in_setup = true;

    // Reset replay statics when transitioning back to setup
    if (in_setup && !was_in_setup) {
        replay_mode = false;
        scrub_idx   = 0;
    }
    was_in_setup = in_setup;

    // Determine which frame / trail slice to display
    const TelemetryFrame* disp_frame = &s.latest;
    std::size_t trail_display = s.trail.size();
    std::size_t chart_display = s.battery_history.size();

    if (!in_setup && replay_mode && !s.history.empty()) {
        const int max_i = (int)s.history.size() - 1;
        scrub_idx = std::clamp(scrub_idx, 0, max_i);
        const auto& entry = s.history[(std::size_t)scrub_idx];
        disp_frame    = &entry.frame;
        trail_display = std::min(entry.trail_count, s.trail.size());
        chart_display = std::min(entry.chart_count, s.battery_history.size());
    } else if (!in_setup && !s.history.empty()) {
        scrub_idx = (int)s.history.size() - 1;
    }

    // ── Window setup ────────────────────────────────────────────────────────
    ImGui::SetNextWindowPos ({0.f, 0.f});
    ImGui::SetNextWindowSize(io.DisplaySize);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {8.f, 8.f});
    ImGui::Begin("##root", nullptr,
        ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoScrollbar);

    // ── Header bar ──────────────────────────────────────────────────────────
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.45f, 0.90f, 1.00f, 1.f));
    ImGui::Text("AUTONOMOUS DRONE CONTROL SYSTEM  v1.0.0");
    ImGui::PopStyleColor();
    ImGui::SameLine(0.f, 40.f);

    if (in_setup) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.6f, 0.8f, 1.0f, 1.f));
        ImGui::Text("SETUP");
        ImGui::PopStyleColor();
    } else {
        ImGui::TextDisabled("Sim: %.1f s", s.latest.sim_time);
        ImGui::SameLine(0.f, 30.f);
        if (replay_mode) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.65f, 0.1f, 1.f));
            ImGui::Text("REPLAY  t=%.1f s", disp_frame->sim_time);
            ImGui::PopStyleColor();
        } else if (s.sim_done) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.3f, 0.9f, 0.3f, 1.f));
            ImGui::Text("MISSION COMPLETE");
            ImGui::PopStyleColor();
        } else {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.9f, 0.9f, 0.25f, 1.f));
            ImGui::Text("RUNNING");
            ImGui::PopStyleColor();
        }
    }
    ImGui::Separator();

    // Reserve space for the timeline bar at the bottom
    const float timeline_h = in_setup ? 0.f : 50.f;
    const float avail_w    = ImGui::GetContentRegionAvail().x;
    const float avail_h    = ImGui::GetContentRegionAvail().y;
    const float content_h  = avail_h - timeline_h - 10.f;
    const float left_w     = avail_w * 0.63f;
    const float right_w    = avail_w - left_w - 8.f;

    // ── Left panel ──────────────────────────────────────────────────────────
    ImGui::BeginChild("##left", {left_w, content_h}, false,
                      ImGuiWindowFlags_NoScrollbar);
    {
        if (in_setup) {
            // Setup mode: full-size map preview
            const ImVec2 map_pos  = ImGui::GetCursorScreenPos();
            const ImVec2 map_size = {left_w - 4.f, content_h};
            ImGui::Dummy(map_size);
            draw_map(s, 0, s.latest,
                     ImGui::GetWindowDrawList(), map_pos, map_size);
        } else {
            // Runtime: FPV camera (top) + 2-D map (bottom)
            const float fpv_h = content_h * 0.48f;
            const float map_h = content_h - fpv_h - 4.f;
            const float fpv_w = left_w - 4.f;

            fpv.resize((int)fpv_w, (int)fpv_h);

            drone::Vec3 fpv_target = disp_frame->position;
            if (!s.waypoints.empty() && disp_frame->current_wp < s.waypoints.size()) {
                fpv_target = s.waypoints[disp_frame->current_wp].position;
            }

            fpv.render(disp_frame->position, disp_frame->velocity, fpv_target,
                       s.waypoints, s.obstacles, disp_frame->current_wp);

            const bool is_fpv = (fpv.camera_mode() == CameraMode::kFirstPerson);
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.90f, 0.55f, 0.20f, 1.f));
            ImGui::Text("%s", is_fpv ? "FPV CAMERA" : "CHASE CAMERA");
            ImGui::PopStyleColor();
            ImGui::SameLine();
            if (ImGui::SmallButton(is_fpv ? "Chase" : "FPV")) {
                fpv.set_camera_mode(is_fpv ? CameraMode::kThirdPerson
                                           : CameraMode::kFirstPerson);
            }
            ImGui::SameLine();
            ImGui::TextDisabled("  Alt: %.1f m  |  Spd: %.1f m/s",
                disp_frame->position.z,
                std::sqrt(disp_frame->velocity.x * disp_frame->velocity.x +
                          disp_frame->velocity.y * disp_frame->velocity.y +
                          disp_frame->velocity.z * disp_frame->velocity.z));

            ImGui::Image((ImTextureID)(uintptr_t)fpv.texture_id(),
                         {fpv_w, fpv_h - 20.f},
                         {0.f, 1.f}, {1.f, 0.f});

            // 2-D map below
            const ImVec2 map_pos  = ImGui::GetCursorScreenPos();
            const ImVec2 map_size = {fpv_w, map_h};
            ImGui::Dummy(map_size);
            draw_map(s, trail_display, *disp_frame,
                     ImGui::GetWindowDrawList(), map_pos, map_size);
        }
    }
    ImGui::EndChild();

    ImGui::SameLine();

    // ── Right panel ──────────────────────────────────────────────────────────
    if (in_setup) {
        render_setup_panel(state, s, right_w, content_h);
    } else {
        // Runtime telemetry panel
        ImGui::BeginChild("##right", {right_w, content_h}, true);
        {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.65f, 0.88f, 1.f, 1.f));
            ImGui::Text("TELEMETRY");
            ImGui::PopStyleColor();
            ImGui::Separator();
            ImGui::Spacing();

            const auto& p = disp_frame->position;
            const auto& v = disp_frame->velocity;

            ImGui::TextDisabled("POSITION (m)");
            ImGui::Text("  X  %+9.2f", p.x);
            ImGui::Text("  Y  %+9.2f", p.y);
            ImGui::Text("  Z  %+9.2f", p.z);

            ImGui::Spacing();
            ImGui::TextDisabled("VELOCITY (m/s)");
            ImGui::Text("  Vx %+9.2f", v.x);
            ImGui::Text("  Vy %+9.2f", v.y);
            ImGui::Text("  Vz %+9.2f", v.z);
            const double spd = std::sqrt(v.x*v.x + v.y*v.y + v.z*v.z);
            ImGui::Text("  |v|  %7.2f", spd);

            ImGui::Spacing();
            ImGui::TextDisabled("BATTERY");
            const float bat = disp_frame->battery_pct;
            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, bat_col(bat));
            ImGui::ProgressBar(bat / 100.f, {-1.f, 0.f});
            ImGui::PopStyleColor();
            ImGui::Text("  %.1f %%", (double)bat);

            ImGui::Spacing();
            ImGui::TextDisabled("STATES");
            ImGui::Text("  Drone    %s",
                        drone::to_string(disp_frame->drone_state).c_str());
            ImGui::Text("  Mission  %s",
                        nav::to_string(disp_frame->mission_state).c_str());

            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            ImGui::TextDisabled("WAYPOINTS");
            for (std::size_t i = 0; i < s.waypoints.size(); ++i) {
                const bool cur  = (i == disp_frame->current_wp);
                const bool past = (i <  disp_frame->current_wp);
                const ImVec4 col = cur  ? ImVec4(1.00f, 0.82f, 0.00f, 1.f)
                                 : past ? ImVec4(0.40f, 0.85f, 0.40f, 1.f)
                                        : ImVec4(0.55f, 0.55f, 0.60f, 1.f);
                ImGui::PushStyleColor(ImGuiCol_Text, col);
                const char* pfx = cur ? " >> " : past ? " ok " : "    ";
                ImGui::Text("%s%zu  %s", pfx, i, s.waypoints[i].label.c_str());
                ImGui::PopStyleColor();
            }

            // Show obstacles if present
            if (!s.obstacles.empty()) {
                ImGui::Spacing();
                ImGui::Separator();
                ImGui::Spacing();
                ImGui::TextDisabled("OBSTACLES");
                for (std::size_t i = 0; i < s.obstacles.size(); ++i) {
                    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.9f, 0.5f, 0.5f, 1.f));
                    ImGui::Text("  %zu  %s  (r=%.1f)",
                                i, s.obstacles[i].label.c_str(),
                                s.obstacles[i].radius);
                    ImGui::PopStyleColor();
                }
            }

            // ── Charts ─────────────────────────────────────────────────────
            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            if (chart_display > 0) {
                const float ch = 60.f;
                const float cw = right_w - 16.f;
                const float alt_max =
                    *std::max_element(s.altitude_history.begin(),
                                      s.altitude_history.begin() +
                                      (std::ptrdiff_t)chart_display);
                ImGui::PushStyleColor(ImGuiCol_PlotLines,
                                      ImVec4(0.30f, 0.80f, 1.00f, 1.f));
                ImGui::PlotLines("##alt",
                                 s.altitude_history.data(), (int)chart_display,
                                 0, "Altitude (m)",
                                 0.f, alt_max * 1.35f + 1.f,
                                 {cw, ch});
                ImGui::PopStyleColor();

                ImGui::PushStyleColor(ImGuiCol_PlotLines,
                                      bat_col(s.battery_history[(std::size_t)(chart_display-1)]));
                ImGui::PlotLines("##bat",
                                 s.battery_history.data(), (int)chart_display,
                                 0, "Battery (%)",
                                 0.f, 105.f,
                                 {cw, ch});
                ImGui::PopStyleColor();
            }

            // ── Reset button ───────────────────────────────────────────────
            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();

            // Show a prominent RESET button when mission is done, or a
            // smaller one while the mission is still running.
            if (s.sim_done) {
                ImGui::PushStyleColor(ImGuiCol_Button,
                                      ImVec4(0.75f, 0.20f, 0.20f, 1.f));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                                      ImVec4(0.90f, 0.30f, 0.30f, 1.f));
                ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                                      ImVec4(0.60f, 0.15f, 0.15f, 1.f));
                ImGui::PushStyleColor(ImGuiCol_Text,
                                      ImVec4(1.f, 1.f, 1.f, 1.f));
                float btn_w = ImGui::GetContentRegionAvail().x;
                if (ImGui::Button("RESET  (back to setup)", {btn_w, 36.f})) {
                    state.sim_started.store(false);
                    state.sim_done.store(false);
                    std::lock_guard<std::mutex> lk(state.mtx);
                    state.trail.clear();
                    state.history.clear();
                    state.altitude_history.clear();
                    state.battery_history.clear();
                    state.latest = TelemetryFrame{};
                }
                ImGui::PopStyleColor(4);
            } else {
                if (ImGui::SmallButton("Reset")) {
                    state.sim_started.store(false);
                    state.sim_done.store(false);
                    std::lock_guard<std::mutex> lk(state.mtx);
                    state.trail.clear();
                    state.history.clear();
                    state.altitude_history.clear();
                    state.battery_history.clear();
                    state.latest = TelemetryFrame{};
                }
                ImGui::SameLine();
                ImGui::TextDisabled("(abort & return to setup)");
            }
        }
        ImGui::EndChild();
    }

    // ── Timeline scrubber (runtime only) ────────────────────────────────────
    if (!in_setup) {
        ImGui::Separator();

        const bool has_history = !s.history.empty();
        const int  max_idx     = has_history ? (int)s.history.size() - 1 : 0;
        const float t_scrub    = has_history ? (float)s.history[(std::size_t)scrub_idx].frame.sim_time : 0.f;
        const float t_total    = has_history ? (float)s.history.back().frame.sim_time : 0.f;

        {
            const bool can_go_live = replay_mode;
            if (!can_go_live) ImGui::BeginDisabled();
            if (ImGui::Button("  LIVE  ")) replay_mode = false;
            if (!can_go_live) ImGui::EndDisabled();
        }

        ImGui::SameLine();

        ImGui::BeginDisabled(!has_history);
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - 130.f);
        if (ImGui::SliderInt("##timeline", &scrub_idx, 0, max_idx, "") && has_history)
            replay_mode = true;
        ImGui::EndDisabled();

        ImGui::SameLine();
        if (replay_mode) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.65f, 0.1f, 1.f));
            ImGui::Text("%5.1f / %.1f s", (double)t_scrub, (double)t_total);
            ImGui::PopStyleColor();
        } else {
            ImGui::TextDisabled("%5.1f / %.1f s", (double)t_scrub, (double)t_total);
        }
    }

    ImGui::End();
    ImGui::PopStyleVar();
}

} // anonymous namespace

// ─── Public entry point ───────────────────────────────────────────────────────
void run_visualizer(SharedState& state) {
    if (!glfwInit()) {
        std::fputs("[visualizer] glfwInit failed\n", stderr);
        return;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif

    GLFWwindow* win = glfwCreateWindow(1280, 820,
                                       "Autonomous Drone Control System",
                                       nullptr, nullptr);
    if (!win) {
        std::fputs("[visualizer] window creation failed\n", stderr);
        glfwTerminate();
        return;
    }
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;

    ImGui::StyleColorsDark();
    ImGuiStyle& st = ImGui::GetStyle();
    st.WindowRounding = 0.f;
    st.ChildRounding  = 4.f;
    st.FrameRounding  = 3.f;
    st.Colors[ImGuiCol_WindowBg] = {0.07f, 0.07f, 0.12f, 1.f};
    st.Colors[ImGuiCol_ChildBg]  = {0.10f, 0.11f, 0.17f, 1.f};

    ImGui_ImplGlfw_InitForOpenGL(win, true);
    ImGui_ImplOpenGL3_Init("#version 150");

    // Create the FPV 3-D renderer
    FpvRenderer fpv;
    fpv.init(640, 360);

    while (!glfwWindowShouldClose(win)) {
        glfwPollEvents();

        const RenderSnap snap = take_snapshot(state);

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        render_frame(snap, state, fpv);
        ImGui::Render();

        int fb_w, fb_h;
        glfwGetFramebufferSize(win, &fb_w, &fb_h);
        glViewport(0, 0, fb_w, fb_h);
        glClearColor(0.07f, 0.07f, 0.12f, 1.f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(win);
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(win);
    glfwTerminate();
}
