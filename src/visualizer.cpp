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
#include "flight_patterns.h"
#include "flight_stats.h"
#include "fpv_renderer.h"
#include "gpx_kml.h"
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
    std::vector<geofence::GeofenceZone> geofence_zones;
    geofence::GeofenceBounds geofence_bounds{};
    std::vector<float>       battery_history;
    std::vector<float>       altitude_history;
    std::vector<SharedState::HistoryEntry> history;
    std::vector<drone::Vec3> planned_path;
    bool                     sim_done    = false;
    bool                     sim_started = false;
    bool                     manual_mode = false;
    // Swarm
    bool                     swarm_enabled = false;
    std::vector<std::vector<drone::Vec3>> swarm_trails;
    std::vector<TelemetryFrame>           swarm_latest;
    // Failures
    std::vector<failure::FailureEvent> active_failures;
};

RenderSnap take_snapshot(SharedState& state) {
    RenderSnap s;
    std::lock_guard<std::mutex> lk(state.mtx);
    s.latest           = state.latest;
    s.trail            = state.trail;
    s.waypoints        = state.waypoints;
    s.obstacles        = state.obstacles;
    s.geofence_zones   = state.geofence_zones;
    s.geofence_bounds  = state.geofence_bounds;
    s.battery_history  = state.battery_history;
    s.altitude_history = state.altitude_history;
    s.history          = state.history;
    s.planned_path     = state.planned_path;
    s.sim_done         = state.sim_done.load();
    s.sim_started      = state.sim_started.load();
    s.manual_mode      = state.manual_mode.load();
    s.swarm_enabled    = state.swarm_enabled.load();
    s.active_failures  = state.active_failures;
    s.swarm_trails     = state.swarm_trails;
    s.swarm_latest     = state.swarm_latest;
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
                    const std::vector<geofence::GeofenceZone>& gzones,
                    const geofence::GeofenceBounds& gbounds,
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
    for (const auto& gz : gzones) {
        float r = (float)gz.radius;
        mn_x = std::min(mn_x, (float)gz.center.x - r);
        mx_x = std::max(mx_x, (float)gz.center.x + r);
        mn_y = std::min(mn_y, (float)gz.center.y - r);
        mx_y = std::max(mx_y, (float)gz.center.y + r);
    }
    // Include geofence bounds in the view.
    mn_x = std::min(mn_x, (float)gbounds.min_x);
    mx_x = std::max(mx_x, (float)gbounds.max_x);
    mn_y = std::min(mn_y, (float)gbounds.min_y);
    mx_y = std::max(mx_y, (float)gbounds.max_y);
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

    if (s.waypoints.empty() && s.obstacles.empty() && s.geofence_zones.empty()) return;
    const MapXform t = make_xform(s.waypoints, s.obstacles, s.geofence_zones,
                                  s.geofence_bounds, origin, size);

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

    // Geofence boundary rectangle (yellow dashed outline)
    {
        const ImVec2 bl = t.w2c((float)s.geofence_bounds.min_x, (float)s.geofence_bounds.min_y);
        const ImVec2 br_pt = t.w2c((float)s.geofence_bounds.max_x, (float)s.geofence_bounds.min_y);
        const ImVec2 tr = t.w2c((float)s.geofence_bounds.max_x, (float)s.geofence_bounds.max_y);
        const ImVec2 tl = t.w2c((float)s.geofence_bounds.min_x, (float)s.geofence_bounds.max_y);
        const ImU32 ycol = IM_COL32(255, 220, 0, 160);
        // Draw dashed rectangle by breaking each edge into segments.
        auto draw_dashed = [&](ImVec2 a, ImVec2 b) {
            const float dx = b.x - a.x;
            const float dy = b.y - a.y;
            const float len = std::sqrt(dx * dx + dy * dy);
            const float dash = 8.f;
            const float gap = 5.f;
            const float step = dash + gap;
            const int segs = (len > 0.f) ? (int)(len / step) : 0;
            for (int j = 0; j < segs; ++j) {
                float t0 = (float)j * step / len;
                float t1 = std::min(((float)j * step + dash) / len, 1.f);
                ImVec2 p0 = {a.x + dx * t0, a.y + dy * t0};
                ImVec2 p1 = {a.x + dx * t1, a.y + dy * t1};
                dl->AddLine(p0, p1, ycol, 1.5f);
            }
        };
        draw_dashed(bl, br_pt);
        draw_dashed(br_pt, tr);
        draw_dashed(tr, tl);
        draw_dashed(tl, bl);
        dl->AddText({tl.x + 4.f, tl.y + 4.f}, ycol, "BOUNDS");
    }

    // Geofence no-fly zones (semi-transparent red circles with diagonal lines)
    for (const auto& gz : s.geofence_zones) {
        const ImVec2 c = t.w2c((float)gz.center.x, (float)gz.center.y);
        const float r = (float)gz.radius * t.sx;
        const float det_r = r * 2.0f;  // detection zone

        // Detection zone (faint)
        dl->AddCircle(c, det_r, IM_COL32(255, 60, 60, 40), 0, 1.0f);

        // Semi-transparent red fill
        dl->AddCircleFilled(c, r, IM_COL32(200, 30, 30, 60));

        // Dashed circle outline
        {
            const int nseg = 36;
            const ImU32 rcol = IM_COL32(255, 50, 50, 200);
            for (int j = 0; j < nseg; j += 2) {
                float a0 = 2.f * 3.14159265f * (float)j / (float)nseg;
                float a1 = 2.f * 3.14159265f * (float)(j + 1) / (float)nseg;
                ImVec2 p0 = {c.x + r * std::cos(a0), c.y + r * std::sin(a0)};
                ImVec2 p1 = {c.x + r * std::cos(a1), c.y + r * std::sin(a1)};
                dl->AddLine(p0, p1, rcol, 2.0f);
            }
        }

        // Diagonal lines (hatching) inside the circle
        {
            const ImU32 hcol = IM_COL32(255, 50, 50, 50);
            const float step = std::max(r * 0.3f, 4.f);
            for (float d = -r; d <= r; d += step) {
                // Vertical slice at offset d from center
                float half = std::sqrt(std::max(r * r - d * d, 0.f));
                ImVec2 p0 = {c.x + d, c.y - half};
                ImVec2 p1 = {c.x + d + half, c.y + half * 0.5f};
                dl->AddLine(p0, p1, hcol, 1.0f);
            }
        }

        // Label
        const char* lbl = gz.label.empty() ? "NO FLY" : gz.label.c_str();
        dl->AddText({c.x - r * 0.4f, c.y - 7.f},
                    IM_COL32(255, 80, 80, 220), lbl);
    }

    // Planned path lines
    for (std::size_t i = 1; i < s.waypoints.size(); ++i) {
        ImVec2 a = t.w2c((float)s.waypoints[i-1].position.x,
                         (float)s.waypoints[i-1].position.y);
        ImVec2 b = t.w2c((float)s.waypoints[i].position.x,
                         (float)s.waypoints[i].position.y);
        dl->AddLine(a, b, IM_COL32(50, 90, 160, 180), 1.5f);
    }

    // RRT* planned path (thinner cyan lines)
    if (s.planned_path.size() >= 2) {
        drone::Vec3 origin_pt = {0.0, 0.0, 0.0};
        ImVec2 prev = t.w2c((float)origin_pt.x, (float)origin_pt.y);
        for (std::size_t i = 0; i < s.planned_path.size(); ++i) {
            ImVec2 cur = t.w2c((float)s.planned_path[i].x,
                               (float)s.planned_path[i].y);
            dl->AddLine(prev, cur, IM_COL32(0, 220, 255, 160), 1.0f);
            prev = cur;
        }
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

    // Swarm follower trails and markers (index 1+ ; leader is the main trail)
    if (s.swarm_enabled && s.swarm_trails.size() > 1) {
        constexpr ImU32 swarm_colors[] = {
            IM_COL32(  0, 180, 255, 200),  // cyan
            IM_COL32(255, 160,   0, 200),  // orange
            IM_COL32(180,  60, 255, 200),  // purple
            IM_COL32(255, 255,   0, 200),  // yellow
        };
        for (std::size_t di = 1; di < s.swarm_trails.size(); ++di) {
            ImU32 col = swarm_colors[(di - 1) % 4];
            // Trail
            const auto& st = s.swarm_trails[di];
            for (std::size_t j = 1; j < st.size(); ++j) {
                ImVec2 a = t.w2c((float)st[j-1].x, (float)st[j-1].y);
                ImVec2 b = t.w2c((float)st[j].x,   (float)st[j].y);
                int alpha = (int)(55 + 185 * ((float)j / (float)st.size()));
                dl->AddLine(a, b, (col & 0x00FFFFFFu) | ((ImU32)alpha << 24), 1.8f);
            }
            // Marker
            if (di < s.swarm_latest.size()) {
                const auto& sf = s.swarm_latest[di];
                if (sf.sim_time > 0.0 || sf.drone_state != drone::DroneState::kDisarmed) {
                    const ImVec2 c = t.w2c((float)sf.position.x, (float)sf.position.y);
                    dl->AddCircleFilled(c, 7.f, col);
                    dl->AddCircle(c, 7.f, IM_COL32(255, 255, 255, 180), 0, 1.5f);
                    char lbl[8];
                    std::snprintf(lbl, sizeof(lbl), "D%zu", di);
                    dl->AddText({c.x + 9.f, c.y - 6.f}, col, lbl);
                }
            }
        }
    }
}

// ── HUD overlay drawn on top of the FPV image ──────────────────────────────
void draw_hud(const TelemetryFrame& frame,
              const std::vector<nav::Waypoint>& waypoints,
              ImVec2 img_min, ImVec2 img_size) {
    ImDrawList* dl = ImGui::GetWindowDrawList();

    const float w = img_size.x;
    const float h = img_size.y;
    const float ox = img_min.x;
    const float oy = img_min.y;

    // Skip if area is too small
    if (w < 80.f || h < 80.f) return;

    // Common colors
    const ImU32 kHudGreen  = IM_COL32(0, 230, 120, 220);
    const ImU32 kHudCyan   = IM_COL32(0, 210, 255, 200);
    const ImU32 kHudBg     = IM_COL32(0, 0, 0, 120);
    const ImU32 kHudWhite  = IM_COL32(220, 230, 240, 220);
    const ImU32 kHudYellow = IM_COL32(255, 220, 0, 220);

    const float alt   = static_cast<float>(frame.position.z);
    const float vx    = static_cast<float>(frame.velocity.x);
    const float vy    = static_cast<float>(frame.velocity.y);
    const float vz    = static_cast<float>(frame.velocity.z);
    const float hspd  = std::sqrt(vx * vx + vy * vy);
    const float spd3d = std::sqrt(vx * vx + vy * vy + vz * vz);

    // ── 1. Altitude bar (left side) ────────────────────────────────────
    {
        const float bar_x = ox + 12.f;
        const float bar_top = oy + h * 0.18f;
        const float bar_bot = oy + h * 0.82f;
        const float bar_h = bar_bot - bar_top;
        const float bar_w = 6.f;

        // Background
        dl->AddRectFilled({bar_x - 4.f, bar_top - 4.f},
                          {bar_x + bar_w + 38.f, bar_bot + 4.f}, kHudBg, 3.f);

        // Bar outline
        dl->AddRect({bar_x, bar_top}, {bar_x + bar_w, bar_bot},
                    kHudCyan, 0.f, 0, 1.f);

        // Tick marks every 5m; show range centered on current alt
        const float range = 40.f;  // +/- 20m visible
        const float alt_top = alt + range * 0.5f;
        const float alt_bot = alt - range * 0.5f;
        const int tick_start = static_cast<int>(std::floor(alt_bot / 5.f)) * 5;
        const int tick_end   = static_cast<int>(std::ceil(alt_top / 5.f)) * 5;

        for (int t = tick_start; t <= tick_end; t += 5) {
            float frac = (static_cast<float>(t) - alt_bot) / range;
            float ty = bar_bot - frac * bar_h;
            if (ty < bar_top || ty > bar_bot) continue;
            dl->AddLine({bar_x + bar_w, ty}, {bar_x + bar_w + 6.f, ty},
                        kHudCyan, 1.f);
            char buf[16];
            std::snprintf(buf, sizeof(buf), "%d", t);
            dl->AddText({bar_x + bar_w + 9.f, ty - 5.f}, kHudCyan, buf);
        }

        // Current altitude pointer (center)
        float cy = bar_top + bar_h * 0.5f;
        dl->AddTriangleFilled(
            {bar_x + bar_w + 1.f, cy},
            {bar_x + bar_w + 7.f, cy - 5.f},
            {bar_x + bar_w + 7.f, cy + 5.f},
            kHudGreen);

        // Label
        dl->AddText({bar_x - 2.f, bar_top - 16.f}, kHudCyan, "ALT m");
    }

    // ── 2. Speed bar (right side) ──────────────────────────────────────
    {
        const float bar_x = ox + w - 18.f;
        const float bar_top = oy + h * 0.18f;
        const float bar_bot = oy + h * 0.82f;
        const float bar_h = bar_bot - bar_top;
        const float bar_w = 6.f;

        // Background
        dl->AddRectFilled({bar_x - 42.f, bar_top - 4.f},
                          {bar_x + bar_w + 4.f, bar_bot + 4.f}, kHudBg, 3.f);

        // Bar outline
        dl->AddRect({bar_x, bar_top}, {bar_x + bar_w, bar_bot},
                    kHudCyan, 0.f, 0, 1.f);

        // Ticks: range 0..max(spd*2, 10)
        const float max_spd = std::max(spd3d * 2.f, 10.f);
        const float spd_top = hspd + max_spd * 0.5f;
        const float spd_bot = std::max(hspd - max_spd * 0.5f, 0.f);
        const float vis_range = spd_top - spd_bot;
        const int tick_step = (max_spd > 20.f) ? 5 : 2;
        const int ts = (static_cast<int>(std::floor(spd_bot)) / tick_step) * tick_step;
        const int te = static_cast<int>(std::ceil(spd_top));

        for (int t = ts; t <= te; t += tick_step) {
            if (t < 0) continue;
            float frac = (vis_range > 0.f) ? (static_cast<float>(t) - spd_bot) / vis_range : 0.f;
            float ty = bar_bot - frac * bar_h;
            if (ty < bar_top || ty > bar_bot) continue;
            dl->AddLine({bar_x - 6.f, ty}, {bar_x, ty}, kHudCyan, 1.f);
            char buf[16];
            std::snprintf(buf, sizeof(buf), "%d", t);
            dl->AddText({bar_x - 30.f, ty - 5.f}, kHudCyan, buf);
        }

        // Current speed pointer
        float cy = bar_top + bar_h * 0.5f;
        dl->AddTriangleFilled(
            {bar_x - 1.f, cy},
            {bar_x - 7.f, cy - 5.f},
            {bar_x - 7.f, cy + 5.f},
            kHudGreen);

        // Label
        dl->AddText({bar_x - 24.f, bar_top - 16.f}, kHudCyan, "SPD m/s");
    }

    // ── 3. Heading indicator (top center) ──────────────────────────────
    {
        const float ribbon_w = std::min(w * 0.45f, 200.f);
        const float ribbon_h = 20.f;
        const float rx = ox + (w - ribbon_w) * 0.5f;
        const float ry = oy + 8.f;

        dl->AddRectFilled({rx, ry}, {rx + ribbon_w, ry + ribbon_h}, kHudBg, 3.f);

        // Heading from velocity (degrees, 0=N, 90=E)
        float heading_deg = 0.f;
        if (vx * vx + vy * vy > 0.01f) {
            heading_deg = std::atan2(vx, vy) * (180.f / 3.14159265f);
            if (heading_deg < 0.f) heading_deg += 360.f;
        }

        // Compass labels
        static const char* dirs[] = {"N","NE","E","SE","S","SW","W","NW"};
        static const float dir_angles[] = {0.f,45.f,90.f,135.f,180.f,225.f,270.f,315.f};

        for (int i = 0; i < 8; ++i) {
            float diff = dir_angles[i] - heading_deg;
            // Wrap to [-180, 180]
            while (diff > 180.f) diff -= 360.f;
            while (diff < -180.f) diff += 360.f;

            float px = rx + ribbon_w * 0.5f + diff * (ribbon_w / 120.f);
            if (px < rx + 4.f || px > rx + ribbon_w - 20.f) continue;
            ImU32 col = (i == 0) ? kHudYellow : kHudCyan;  // N in yellow
            dl->AddText({px, ry + 3.f}, col, dirs[i]);
        }

        // Center tick mark
        float cx = rx + ribbon_w * 0.5f;
        dl->AddTriangleFilled(
            {cx, ry + ribbon_h},
            {cx - 4.f, ry + ribbon_h + 5.f},
            {cx + 4.f, ry + ribbon_h + 5.f},
            kHudGreen);

        // Numeric heading
        char hbuf[16];
        std::snprintf(hbuf, sizeof(hbuf), "%03.0f", static_cast<double>(heading_deg));
        dl->AddText({cx - 10.f, ry + ribbon_h + 6.f}, kHudGreen, hbuf);
    }

    // ── 4. Battery indicator (top-right corner) ────────────────────────
    {
        const float bat = frame.battery_pct;
        const float bx = ox + w - 80.f;
        const float by = oy + 8.f;
        const float bw = 68.f;
        const float bh = 18.f;

        dl->AddRectFilled({bx, by}, {bx + bw, by + bh}, kHudBg, 3.f);

        ImU32 bat_color;
        if (bat > 50.f) bat_color = IM_COL32(30, 210, 80, 220);
        else if (bat > 20.f) bat_color = IM_COL32(240, 190, 30, 220);
        else bat_color = IM_COL32(230, 50, 40, 220);

        // Fill bar
        const float fill_w = (bw - 4.f) * std::max(bat, 0.f) / 100.f;
        dl->AddRectFilled({bx + 2.f, by + 2.f},
                          {bx + 2.f + fill_w, by + bh - 2.f},
                          bat_color, 2.f);
        dl->AddRect({bx, by}, {bx + bw, by + bh},
                    kHudCyan, 3.f, 0, 1.f);

        // Battery terminal nub
        dl->AddRectFilled({bx + bw, by + 5.f},
                          {bx + bw + 3.f, by + bh - 5.f}, kHudCyan);

        // Percentage text
        char bbuf[16];
        std::snprintf(bbuf, sizeof(bbuf), "%.0f%%", static_cast<double>(bat));
        dl->AddText({bx + 6.f, by + 2.f}, kHudWhite, bbuf);
    }

    // ── 5. Waypoint info (bottom-center) ───────────────────────────────
    {
        const float info_y = oy + h - 28.f;
        const float max_info_w = std::min(w * 0.6f, 280.f);
        const float info_x = ox + (w - max_info_w) * 0.5f;

        char wp_buf[128];
        if (!waypoints.empty() && frame.current_wp < waypoints.size()) {
            const auto& wp = waypoints[frame.current_wp];
            const float dx = static_cast<float>(wp.position.x - frame.position.x);
            const float dy = static_cast<float>(wp.position.y - frame.position.y);
            const float dz = static_cast<float>(wp.position.z - frame.position.z);
            const float dist = std::sqrt(dx*dx + dy*dy + dz*dz);
            std::snprintf(wp_buf, sizeof(wp_buf), "WP%zu %s  %.0f m",
                          frame.current_wp,
                          wp.label.empty() ? "" : wp.label.c_str(),
                          static_cast<double>(dist));
        } else {
            std::snprintf(wp_buf, sizeof(wp_buf), "NO WAYPOINT");
        }

        ImVec2 text_sz = ImGui::CalcTextSize(wp_buf);
        float tx = ox + (w - text_sz.x) * 0.5f;

        dl->AddRectFilled({tx - 6.f, info_y - 2.f},
                          {tx + text_sz.x + 6.f, info_y + text_sz.y + 2.f},
                          kHudBg, 3.f);
        dl->AddText({tx, info_y}, kHudGreen, wp_buf);
    }

    // ── 6. Crosshair (center) ──────────────────────────────────────────
    {
        const float cx = ox + w * 0.5f;
        const float cy = oy + h * 0.5f;
        const float sz = 12.f;
        const float gap = 4.f;

        dl->AddLine({cx - sz, cy}, {cx - gap, cy}, kHudGreen, 1.5f);
        dl->AddLine({cx + gap, cy}, {cx + sz, cy}, kHudGreen, 1.5f);
        dl->AddLine({cx, cy - sz}, {cx, cy - gap}, kHudGreen, 1.5f);
        dl->AddLine({cx, cy + gap}, {cx, cy + sz}, kHudGreen, 1.5f);
        dl->AddCircle({cx, cy}, 2.f, kHudGreen, 0, 1.5f);
    }

    // ── 7. Flight mode (top-left) ──────────────────────────────────────
    {
        const char* mode_str = nullptr;
        ImU32 mode_color = kHudGreen;

        switch (frame.mission_state) {
            case nav::MissionState::kTakingOff:
                mode_str = "TAKEOFF"; mode_color = kHudYellow; break;
            case nav::MissionState::kNavigating:
                mode_str = "NAV"; break;
            case nav::MissionState::kLoitering:
                mode_str = "LOITER"; mode_color = kHudCyan; break;
            case nav::MissionState::kReturningHome:
                mode_str = "RTH"; mode_color = kHudYellow; break;
            case nav::MissionState::kLanding:
                mode_str = "LANDING"; mode_color = kHudYellow; break;
            case nav::MissionState::kComplete:
                mode_str = "COMPLETE"; break;
            case nav::MissionState::kAborted:
                mode_str = "ABORT"; mode_color = IM_COL32(230, 50, 40, 220); break;
            case nav::MissionState::kIdle:
                mode_str = "IDLE"; mode_color = kHudWhite; break;
        }

        if (mode_str) {
            // If drone is in emergency, override
            if (frame.drone_state == drone::DroneState::kEmergency) {
                mode_str = "EMERGENCY";
                mode_color = IM_COL32(230, 50, 40, 255);
            }

            ImVec2 tsz = ImGui::CalcTextSize(mode_str);
            const float mx = ox + 10.f;
            const float my = oy + 8.f;
            dl->AddRectFilled({mx - 3.f, my - 2.f},
                              {mx + tsz.x + 5.f, my + tsz.y + 2.f},
                              kHudBg, 3.f);
            dl->AddText({mx, my}, mode_color, mode_str);
        }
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

    // ── Flight Pattern generators ──────────────────────────────────────────
    ImGui::TextDisabled("FLIGHT PATTERNS");

    static float fp_cx = 0.f, fp_cy = 0.f;
    static float fp_width = 100.f, fp_height = 60.f;
    static float fp_alt = 15.f, fp_spacing = 10.f;
    static float fp_radius = 20.f;

    ImGui::PushItemWidth(60.f);
    ImGui::InputFloat("CX##fp", &fp_cx, 0, 0, "%.0f");
    ImGui::SameLine();
    ImGui::InputFloat("CY##fp", &fp_cy, 0, 0, "%.0f");
    ImGui::SameLine();
    ImGui::InputFloat("Alt##fp", &fp_alt, 0, 0, "%.0f");
    ImGui::PopItemWidth();

    ImGui::PushItemWidth(60.f);
    ImGui::InputFloat("W##fp", &fp_width, 0, 0, "%.0f");
    ImGui::SameLine();
    ImGui::InputFloat("H##fp", &fp_height, 0, 0, "%.0f");
    ImGui::SameLine();
    ImGui::InputFloat("Sp##fp", &fp_spacing, 0, 0, "%.0f");
    ImGui::SameLine();
    ImGui::InputFloat("R##fp", &fp_radius, 0, 0, "%.0f");
    ImGui::PopItemWidth();

    if (ImGui::Button("Generate Grid Survey")) {
        auto wps = flight_patterns::grid_survey(
            {(double)fp_cx, (double)fp_cy, 0.0},
            (double)fp_width, (double)fp_height,
            (double)fp_alt, (double)fp_spacing);
        std::lock_guard<std::mutex> lk(state.mtx);
        for (auto& w : wps) state.waypoints.push_back(w);
        combo_idx = 0;
        state.selected_scenario.store(-1);
    }
    ImGui::SameLine();
    if (ImGui::Button("Generate Orbit")) {
        auto wps = flight_patterns::orbit_pattern(
            {(double)fp_cx, (double)fp_cy, 0.0},
            (double)fp_radius, (double)fp_alt, 12, 1.0);
        std::lock_guard<std::mutex> lk(state.mtx);
        for (auto& w : wps) state.waypoints.push_back(w);
        combo_idx = 0;
        state.selected_scenario.store(-1);
    }
    ImGui::SameLine();
    if (ImGui::Button("Generate Spiral")) {
        auto wps = flight_patterns::spiral_pattern(
            {(double)fp_cx, (double)fp_cy, 0.0},
            5.0, (double)fp_radius, (double)fp_alt, 24);
        std::lock_guard<std::mutex> lk(state.mtx);
        for (auto& w : wps) state.waypoints.push_back(w);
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

    // ── Geofence zone list ─────────────────────────────────────────────────
    ImGui::TextDisabled("GEOFENCE (%zu zones)", snap.geofence_zones.size());
    for (std::size_t i = 0; i < snap.geofence_zones.size(); ++i) {
        const auto& gz = snap.geofence_zones[i];
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.3f, 0.3f, 1.f));
        ImGui::Text("  %zu  (%.0f, %.0f)  r=%.1f  %s",
                     i, gz.center.x, gz.center.y, gz.radius,
                     gz.label.c_str());
        ImGui::PopStyleColor();
    }

    ImGui::Spacing();

    // ── Add Geofence Zone ──────────────────────────────────────────────────
    ImGui::TextDisabled("ADD NO-FLY ZONE");
    static float gf_x = 0.f, gf_y = 0.f, gf_r = 15.f;
    static char  gf_label[64] = "NO FLY";

    ImGui::PushItemWidth(60.f);
    ImGui::InputFloat("X##gf", &gf_x, 0, 0, "%.0f");
    ImGui::SameLine();
    ImGui::InputFloat("Y##gf", &gf_y, 0, 0, "%.0f");
    ImGui::SameLine();
    ImGui::InputFloat("R##gf", &gf_r, 0, 0, "%.1f");
    ImGui::PopItemWidth();

    ImGui::PushItemWidth(120.f);
    ImGui::InputText("Label##gf", gf_label, sizeof(gf_label));
    ImGui::PopItemWidth();

    if (ImGui::Button("Add No-Fly Zone")) {
        geofence::GeofenceZone gz;
        gz.center = {(double)gf_x, (double)gf_y, 0.0};
        gz.radius = (double)gf_r;
        gz.label = gf_label;

        std::lock_guard<std::mutex> lk(state.mtx);
        state.geofence_zones.push_back(gz);
        combo_idx = 0;
        state.selected_scenario.store(-1);
    }
    ImGui::SameLine();
    if (ImGui::Button("Remove Last##gf") && !snap.geofence_zones.empty()) {
        std::lock_guard<std::mutex> lk(state.mtx);
        if (!state.geofence_zones.empty()) {
            state.geofence_zones.pop_back();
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
        state.geofence_zones.clear();
        combo_idx = 0;
        state.selected_scenario.store(-1);
    }

    ImGui::Spacing();
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // ── Swarm controls ────────────────────────────────────────────────────
    if (ImGui::CollapsingHeader("Multi-Drone Swarm")) {
        ImGui::Indent(8.f);
        bool sw_en = state.swarm_enabled.load();
        if (ImGui::Checkbox("Enable Swarm", &sw_en)) {
            state.swarm_enabled.store(sw_en);
        }
        if (sw_en) {
            int sc = state.swarm_count.load();
            if (ImGui::SliderInt("Drone Count", &sc, 2, 5)) {
                state.swarm_count.store(sc);
            }
            const char* strategies[] = {"Waypoint Split", "Area Partition", "Leader-Follower"};
            int si = state.swarm_formation.load();
            if (si > 2) si = 0;
            if (ImGui::Combo("Strategy", &si, strategies, 3)) {
                state.swarm_formation.store(si);
            }
            const char* descs[] = {
                "  Divides waypoints evenly among drones.",
                "  Partitions the area into sectors per drone.",
                "  Leader scouts, followers do detailed passes.",
            };
            ImGui::TextDisabled("%s", descs[si]);
        }
        ImGui::Unindent(8.f);
    }
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // ── GPX / KML Import & Export ──────────────────────────────────────────
    {
        static char import_path[256] = "mission.gpx";
        static char export_msg[128]  = "";
        static double msg_time       = 0.0;

        if (ImGui::CollapsingHeader("Import / Export")) {
            ImGui::Indent(8.f);

            // Export buttons
            if (ImGui::Button("Export GPX")) {
                std::lock_guard<std::mutex> lk(state.mtx);
                auto xml = gpxkml::export_gpx(state.waypoints);
                if (gpxkml::save_to_file("mission.gpx", xml))
                    std::snprintf(export_msg, sizeof(export_msg),
                                  "Exported %zu waypoints to mission.gpx",
                                  state.waypoints.size());
                else
                    std::snprintf(export_msg, sizeof(export_msg), "Error writing mission.gpx");
                msg_time = ImGui::GetTime();
            }
            ImGui::SameLine();
            if (ImGui::Button("Export KML")) {
                std::lock_guard<std::mutex> lk(state.mtx);
                auto xml = gpxkml::export_kml(state.waypoints);
                if (gpxkml::save_to_file("mission.kml", xml))
                    std::snprintf(export_msg, sizeof(export_msg),
                                  "Exported %zu waypoints to mission.kml",
                                  state.waypoints.size());
                else
                    std::snprintf(export_msg, sizeof(export_msg), "Error writing mission.kml");
                msg_time = ImGui::GetTime();
            }

            ImGui::Spacing();

            // Import
            ImGui::SetNextItemWidth(180.f);
            ImGui::InputText("File path", import_path, sizeof(import_path));
            if (ImGui::Button("Import GPX")) {
                auto xml = gpxkml::load_from_file(import_path);
                if (xml.empty()) {
                    std::snprintf(export_msg, sizeof(export_msg), "Error: cannot read %s", import_path);
                } else {
                    auto wps = gpxkml::import_gpx(xml);
                    if (wps.empty()) {
                        std::snprintf(export_msg, sizeof(export_msg), "No waypoints found in GPX");
                    } else {
                        std::lock_guard<std::mutex> lk(state.mtx);
                        state.waypoints = wps;
                        std::snprintf(export_msg, sizeof(export_msg),
                                      "Imported %zu waypoints from GPX", wps.size());
                    }
                }
                msg_time = ImGui::GetTime();
            }
            ImGui::SameLine();
            if (ImGui::Button("Import KML")) {
                auto xml = gpxkml::load_from_file(import_path);
                if (xml.empty()) {
                    std::snprintf(export_msg, sizeof(export_msg), "Error: cannot read %s", import_path);
                } else {
                    auto wps = gpxkml::import_kml(xml);
                    if (wps.empty()) {
                        std::snprintf(export_msg, sizeof(export_msg), "No waypoints found in KML");
                    } else {
                        std::lock_guard<std::mutex> lk(state.mtx);
                        state.waypoints = wps;
                        std::snprintf(export_msg, sizeof(export_msg),
                                      "Imported %zu waypoints from KML", wps.size());
                    }
                }
                msg_time = ImGui::GetTime();
            }

            // Status message (fades after 3 seconds)
            if (export_msg[0] != '\0') {
                double elapsed = ImGui::GetTime() - msg_time;
                if (elapsed < 3.0) {
                    float alpha = static_cast<float>(1.0 - elapsed / 3.0);
                    ImGui::TextColored(ImVec4(0.2f, 1.f, 0.4f, alpha), "%s", export_msg);
                } else {
                    export_msg[0] = '\0';
                }
            }

            ImGui::Unindent(8.f);
        }
    }
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // ── Path planning toggle ───────────────────────────────────────────────
    {
        bool pp = state.use_path_planning.load();
        if (ImGui::Checkbox("Enable Path Planning (RRT*)", &pp)) {
            state.use_path_planning.store(pp);
        }
        if (pp) {
            ImGui::TextDisabled("  Planner runs once at mission start.");
        }
    }
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // ── Physics model ─────────────────────────────────────────────────────
    {
        bool phys_en = state.physics_enabled.load();
        if (ImGui::Checkbox("6-DOF Rigid Body Physics", &phys_en)) {
            state.physics_enabled.store(phys_en);
        }
        if (phys_en) {
            ImGui::SameLine();
            ImGui::TextDisabled("(inertia, drag, rotor dynamics)");
        }
    }

    // ── Terrain ──────────────────────────────────────────────────────────
    {
        bool terr_en = state.terrain_enabled.load();
        if (ImGui::Checkbox("Terrain Heightmap", &terr_en)) {
            state.terrain_enabled.store(terr_en);
        }
        if (terr_en) {
            int amp = state.terrain_amplitude.load();
            if (ImGui::SliderInt("Terrain Height (m)", &amp, 1, 50)) {
                state.terrain_amplitude.store(amp);
            }
        }
    }

    // ── Vehicle config indicator ────────────────────────────────────────
    {
        std::lock_guard<std::mutex> lk(state.mtx);
        if (!state.vehicle_name.empty()) {
            ImGui::TextColored(ImVec4(0.5f, 0.8f, 1.0f, 1.0f),
                               "Vehicle: %s", state.vehicle_name.c_str());
        }
    }
    ImGui::Spacing();

    // ── MAVLink SITL ─────────────────────────────────────────────────────
    if (ImGui::CollapsingHeader("MAVLink SITL")) {
        ImGui::Indent(8.f);
        bool mav_en = state.mavlink_enabled.load();
        if (ImGui::Checkbox("Enable MAVLink UDP", &mav_en)) {
            state.mavlink_enabled.store(mav_en);
        }
        if (mav_en) {
            int mav_port = state.mavlink_port.load();
            ImGui::SetNextItemWidth(120.f);
            if (ImGui::InputInt("Port", &mav_port)) {
                if (mav_port > 1024 && mav_port < 65536)
                    state.mavlink_port.store(mav_port);
            }
            ImGui::TextColored(ImVec4(0.3f, 1.f, 0.5f, 1.f),
                "  Bidirectional SITL on UDP 127.0.0.1:%d", mav_port);
            ImGui::TextDisabled("  Outbound: telemetry to GCS / autopilot");
            ImGui::TextDisabled("  Inbound:  arm, takeoff, position, velocity");
            if (state.mavlink_external_connected.load()) {
                ImGui::TextColored(ImVec4(0.2f, 1.f, 0.4f, 1.f),
                    "  EXTERNAL AUTOPILOT CONNECTED");
            }
        }
        ImGui::Unindent(8.f);
    }
    ImGui::Spacing();

    // ── ROS 2 Bridge ─────────────────────────────────────────────────────
    if (ImGui::CollapsingHeader("ROS 2 Bridge")) {
        ImGui::Indent(8.f);
        bool ros2_en = state.ros2_bridge_enabled.load();
        if (ImGui::Checkbox("Enable ROS 2 UDP Bridge", &ros2_en)) {
            state.ros2_bridge_enabled.store(ros2_en);
        }
        if (ros2_en) {
            int ros2_port = state.ros2_bridge_port.load();
            ImGui::SetNextItemWidth(120.f);
            if (ImGui::InputInt("ROS2 Port", &ros2_port)) {
                if (ros2_port > 1024 && ros2_port < 65536)
                    state.ros2_bridge_port.store(ros2_port);
            }
            ImGui::TextColored(ImVec4(0.5f, 0.8f, 1.f, 1.f),
                "  Publishing JSON/UDP to 127.0.0.1:%d", ros2_port);
            ImGui::TextDisabled("  Topics: /drone/pose, twist, battery, imu, gps, state");
            ImGui::TextDisabled("  Run: python3 scripts/ros2_bridge_node.py");
        }
        ImGui::Unindent(8.f);
    }
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // ── Failure Injection ────────────────────────────────────────────────
    if (ImGui::CollapsingHeader("Failure Injection")) {
        ImGui::Indent(8.f);
        ImGui::TextDisabled("Schedule hardware failures during the mission.");
        ImGui::Spacing();

        static int fi_type = 0;
        static float fi_trigger = 10.f;
        static float fi_duration = -1.f;
        static float fi_severity = 0.5f;
        static int fi_motor = 0;
        static bool fi_manual = false;

        const char* fi_types[] = {
            "Motor Failure", "GPS Dropout", "GPS Drift", "Barometer Bias",
            "IMU Drift", "Battery Failure", "Wind Gust", "Comms Loss"
        };
        ImGui::SetNextItemWidth(180.f);
        ImGui::Combo("Type", &fi_type, fi_types, 8);

        if (fi_type == 0) {
            ImGui::SetNextItemWidth(100.f);
            ImGui::SliderInt("Motor (0-3)", &fi_motor, 0, 3);
        }

        ImGui::Checkbox("Manual trigger", &fi_manual);
        if (!fi_manual) {
            ImGui::SetNextItemWidth(120.f);
            ImGui::InputFloat("Trigger time (s)", &fi_trigger, 1.f, 5.f, "%.0f");
        }

        ImGui::SetNextItemWidth(120.f);
        ImGui::InputFloat("Duration (s, -1=perm)", &fi_duration, 1.f, 5.f, "%.0f");

        ImGui::SetNextItemWidth(180.f);
        ImGui::SliderFloat("Severity", &fi_severity, 0.f, 1.f, "%.2f");

        if (ImGui::Button("Add Failure")) {
            failure::FailureEvent ev;
            ev.type = static_cast<failure::FailureType>(fi_type);
            ev.trigger_time = fi_manual ? -1.0 : static_cast<double>(fi_trigger);
            ev.duration = static_cast<double>(fi_duration);
            ev.severity = static_cast<double>(fi_severity);
            ev.motor_index = fi_motor;
            std::lock_guard<std::mutex> lk(state.mtx);
            state.scheduled_failures.push_back(ev);
        }

        // List scheduled failures
        {
            std::lock_guard<std::mutex> lk(state.mtx);
            int remove_idx = -1;
            for (std::size_t i = 0; i < state.scheduled_failures.size(); ++i) {
                const auto& ev = state.scheduled_failures[i];
                ImGui::PushID(static_cast<int>(i));
                ImGui::BulletText("%s  sev=%.0f%%  @%.0fs  dur=%.0fs",
                    failure::type_name(ev.type),
                    ev.severity * 100.0,
                    ev.trigger_time,
                    ev.duration);
                ImGui::SameLine();
                if (ImGui::SmallButton("X")) remove_idx = static_cast<int>(i);
                ImGui::PopID();
            }
            if (remove_idx >= 0) {
                state.scheduled_failures.erase(
                    state.scheduled_failures.begin() + remove_idx);
            }
        }

        ImGui::Unindent(8.f);
    }
    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    // ── Deterministic Replay / Seed ─────────────────────────────────────────
    if (ImGui::CollapsingHeader("Deterministic Replay")) {
        ImGui::Indent(8.f);
        int seed_val = static_cast<int>(state.sim_seed.load());
        if (ImGui::InputInt("Seed", &seed_val)) {
            if (seed_val < 0) seed_val = 0;
            state.sim_seed.store(static_cast<unsigned>(seed_val));
        }
        ImGui::SameLine();
        ImGui::TextDisabled("(0 = random)");

        {
            std::lock_guard<std::mutex> lk(state.mtx);
            if (!state.past_runs.empty())
                ImGui::Text("Past Runs: %zu", state.past_runs.size());
        }
        ImGui::Unindent(8.f);
    }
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
void render_frame(const RenderSnap& s, SharedState& state, FpvRenderer& fpv,
                  GLFWwindow* glfw_win) {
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
        if (s.manual_mode) {
            ImGui::SameLine(0.f, 20.f);
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.45f, 0.1f, 1.f));
            ImGui::Text("MANUAL CONTROL");
            ImGui::PopStyleColor();
        }
        if (state.mavlink_external_connected.load()) {
            ImGui::SameLine(0.f, 20.f);
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.2f, 0.9f, 1.0f, 1.f));
            ImGui::Text("SITL");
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
            ImGui::TextDisabled("WIND (m/s)");
            {
                const auto& w = disp_frame->wind;
                const double wspd = std::sqrt(w.x*w.x + w.y*w.y);
                ImGui::Text("  Wx %+7.2f  Wy %+7.2f", w.x, w.y);
                ImGui::Text("  |w|  %5.2f", wspd);
            }

            ImGui::Spacing();
            ImGui::TextDisabled("BATTERY");
            const float bat = disp_frame->battery_pct;
            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, bat_col(bat));
            ImGui::ProgressBar(bat / 100.f, {-1.f, 0.f});
            ImGui::PopStyleColor();
            ImGui::Text("  %.1f %%", (double)bat);
            ImGui::Text("  Voltage:  %.1f V", (double)disp_frame->battery_voltage);
            ImGui::Text("  Current:  %.1f A", (double)disp_frame->battery_current_a);
            {
                const float btemp = disp_frame->battery_temp_c;
                ImVec4 temp_col;
                if (btemp < 35.f) {
                    temp_col = ImVec4(0.3f, 0.9f, 0.3f, 1.f);   // green
                } else if (btemp < 45.f) {
                    temp_col = ImVec4(1.0f, 0.85f, 0.2f, 1.f);  // yellow
                } else {
                    temp_col = ImVec4(0.95f, 0.3f, 0.3f, 1.f);  // red
                }
                ImGui::PushStyleColor(ImGuiCol_Text, temp_col);
                ImGui::Text("  Temp:     %.1f C", (double)btemp);
                ImGui::PopStyleColor();
            }
            {
                const float eft = disp_frame->est_flight_time_sec;
                const int mins = static_cast<int>(eft / 60.f);
                const int secs = static_cast<int>(eft) % 60;
                ImGui::Text("  Est time: %d:%02d", mins, secs);
            }

            ImGui::Spacing();
            ImGui::TextDisabled("STATES");
            ImGui::Text("  Drone    %s",
                        drone::to_string(disp_frame->drone_state).c_str());
            ImGui::Text("  Mission  %s",
                        nav::to_string(disp_frame->mission_state).c_str());

            // -- Manual / Auto toggle --
            ImGui::Spacing();
            ImGui::Separator();
            ImGui::Spacing();
            {
                bool is_manual = s.manual_mode;
                if (is_manual) {
                    ImGui::PushStyleColor(ImGuiCol_Button,
                                          ImVec4(0.85f, 0.35f, 0.10f, 1.f));
                    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                                          ImVec4(0.95f, 0.45f, 0.15f, 1.f));
                    ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                                          ImVec4(0.70f, 0.25f, 0.08f, 1.f));
                } else {
                    ImGui::PushStyleColor(ImGuiCol_Button,
                                          ImVec4(0.15f, 0.50f, 0.25f, 1.f));
                    ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                                          ImVec4(0.20f, 0.60f, 0.30f, 1.f));
                    ImGui::PushStyleColor(ImGuiCol_ButtonActive,
                                          ImVec4(0.10f, 0.40f, 0.20f, 1.f));
                }
                const char* btn_label = is_manual ? "MANUAL" : "AUTO";
                float mode_btn_w = ImGui::GetContentRegionAvail().x;
                if (ImGui::Button(btn_label, {mode_btn_w, 28.f})) {
                    state.manual_mode.store(!is_manual);
                }
                ImGui::PopStyleColor(3);
                if (is_manual) {
                    ImGui::Spacing();
                    ImGui::TextDisabled("MANUAL KEY BINDINGS");
                    ImGui::Text("  W / S       = Fwd / Back  (Y)");
                    ImGui::Text("  A / D       = Left / Right (X)");
                    ImGui::Text("  Up / Down   = Ascend / Descend");
                    constexpr double kManualSpeed = 5.0;
                    drone::Vec3 mv{};
                    if (glfwGetKey(glfw_win, GLFW_KEY_W) == GLFW_PRESS)
                        mv.y += kManualSpeed;
                    if (glfwGetKey(glfw_win, GLFW_KEY_S) == GLFW_PRESS)
                        mv.y -= kManualSpeed;
                    if (glfwGetKey(glfw_win, GLFW_KEY_D) == GLFW_PRESS)
                        mv.x += kManualSpeed;
                    if (glfwGetKey(glfw_win, GLFW_KEY_A) == GLFW_PRESS)
                        mv.x -= kManualSpeed;
                    if (glfwGetKey(glfw_win, GLFW_KEY_UP) == GLFW_PRESS)
                        mv.z += kManualSpeed;
                    if (glfwGetKey(glfw_win, GLFW_KEY_DOWN) == GLFW_PRESS)
                        mv.z -= kManualSpeed;
                    {
                        std::lock_guard<std::mutex> lk(state.mtx);
                        state.manual_velocity = mv;
                    }
                    ImGui::Spacing();
                    ImGui::Text("  Vel: (%+.0f, %+.0f, %+.0f)",
                                mv.x, mv.y, mv.z);
                }
            }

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

            // ── Flight Statistics (shown when mission completes) ──────────
            if (s.sim_done && !s.history.empty()) {
                ImGui::Spacing();
                ImGui::Separator();
                ImGui::Spacing();

                const FlightStats fs = compute_stats(
                    s.trail, s.history, s.waypoints.size());

                ImGui::PushStyleColor(ImGuiCol_Text,
                                      ImVec4(0.3f, 0.9f, 0.95f, 1.f));
                ImGui::Text("FLIGHT STATISTICS");
                ImGui::PopStyleColor();
                ImGui::Spacing();

                ImGui::Text("  Distance:     %7.1f m",  fs.total_distance_m);
                ImGui::Text("  Max altitude: %7.1f m",  fs.max_altitude_m);

                // Max speed – green <10, yellow <20, red >=20
                {
                    ImVec4 col = (fs.max_speed_ms < 10.0)
                                     ? ImVec4(0.3f, 0.9f, 0.3f, 1.f)
                                 : (fs.max_speed_ms < 20.0)
                                     ? ImVec4(1.0f, 0.85f, 0.2f, 1.f)
                                     : ImVec4(0.95f, 0.3f, 0.3f, 1.f);
                    ImGui::PushStyleColor(ImGuiCol_Text, col);
                    ImGui::Text("  Max speed:    %7.1f m/s", fs.max_speed_ms);
                    ImGui::PopStyleColor();
                }

                ImGui::Text("  Avg speed:    %7.1f m/s", fs.avg_speed_ms);
                ImGui::Text("  Flight time:  %7.1f s",   fs.flight_time_sec);

                // Battery used – green <30, yellow <60, red >=60
                {
                    ImVec4 col = (fs.battery_used_pct < 30.0)
                                     ? ImVec4(0.3f, 0.9f, 0.3f, 1.f)
                                 : (fs.battery_used_pct < 60.0)
                                     ? ImVec4(1.0f, 0.85f, 0.2f, 1.f)
                                     : ImVec4(0.95f, 0.3f, 0.3f, 1.f);
                    ImGui::PushStyleColor(ImGuiCol_Text, col);
                    ImGui::Text("  Battery used: %7.1f %%", fs.battery_used_pct);
                    ImGui::PopStyleColor();
                }

                // Efficiency – green >8, yellow >4, red <=4
                {
                    ImVec4 col = (fs.efficiency > 8.0)
                                     ? ImVec4(0.3f, 0.9f, 0.3f, 1.f)
                                 : (fs.efficiency > 4.0)
                                     ? ImVec4(1.0f, 0.85f, 0.2f, 1.f)
                                     : ImVec4(0.95f, 0.3f, 0.3f, 1.f);
                    ImGui::PushStyleColor(ImGuiCol_Text, col);
                    ImGui::Text("  Efficiency:   %7.1f m/%%", fs.efficiency);
                    ImGui::PopStyleColor();
                }

                ImGui::Text("  Max wind:     %7.1f m/s", fs.max_wind_speed_ms);

                // Waypoints – green if all reached, yellow if partial, red if none
                {
                    ImVec4 col = (fs.waypoints_reached == fs.total_waypoints && fs.total_waypoints > 0)
                                     ? ImVec4(0.3f, 0.9f, 0.3f, 1.f)
                                 : (fs.waypoints_reached > 0)
                                     ? ImVec4(1.0f, 0.85f, 0.2f, 1.f)
                                     : ImVec4(0.95f, 0.3f, 0.3f, 1.f);
                    ImGui::PushStyleColor(ImGuiCol_Text, col);
                    ImGui::Text("  Waypoints:    %zu/%zu completed",
                                fs.waypoints_reached, fs.total_waypoints);
                    ImGui::PopStyleColor();
                }

                // ── Performance grade ──────────────────────────────────────
                ImGui::Spacing();
                const char* grade = "D";
                ImVec4 grade_col = ImVec4(0.95f, 0.3f, 0.3f, 1.f);

                const double wp_ratio = (fs.total_waypoints > 0)
                    ? static_cast<double>(fs.waypoints_reached) /
                      static_cast<double>(fs.total_waypoints)
                    : 0.0;

                if (wp_ratio >= 1.0 && fs.efficiency >= 8.0) {
                    grade = "A";
                    grade_col = ImVec4(0.3f, 0.95f, 0.3f, 1.f);
                } else if (wp_ratio >= 0.75 && fs.efficiency >= 4.0) {
                    grade = "B";
                    grade_col = ImVec4(0.6f, 0.9f, 0.3f, 1.f);
                } else if (wp_ratio >= 0.5 || fs.efficiency >= 2.0) {
                    grade = "C";
                    grade_col = ImVec4(1.0f, 0.85f, 0.2f, 1.f);
                }

                ImGui::PushStyleColor(ImGuiCol_Text, grade_col);
                ImGui::Text("  Grade:  %s", grade);
                ImGui::PopStyleColor();
            }

            // ── Active failures display ─────────────────────────────────────
            if (!s.active_failures.empty()) {
                ImGui::Spacing();
                ImGui::Separator();
                ImGui::Spacing();
                ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.f, 0.3f, 0.3f, 1.f));
                ImGui::Text("!! ACTIVE FAILURES");
                ImGui::PopStyleColor();
                for (const auto& af : s.active_failures) {
                    ImGui::TextColored(ImVec4(1.f, 0.6f, 0.2f, 1.f),
                        "  %s  sev=%.0f%%  %.1fs",
                        failure::type_name(af.type),
                        af.severity * 100.0,
                        af.elapsed);
                }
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
                    state.manual_mode.store(false);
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
                    state.manual_mode.store(false);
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

            // ── Run comparison table (post-mission) ───────────────────────
            if (s.sim_done) {
                std::lock_guard<std::mutex> lk(state.mtx);
                if (state.past_runs.size() > 1 &&
                    ImGui::CollapsingHeader("Run Comparison",
                                            ImGuiTreeNodeFlags_DefaultOpen)) {
                    ImGui::BeginTable("##runs", 6,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                        ImGuiTableFlags_SizingStretchProp);
                    ImGui::TableSetupColumn("Run");
                    ImGui::TableSetupColumn("Seed");
                    ImGui::TableSetupColumn("Time");
                    ImGui::TableSetupColumn("Dist");
                    ImGui::TableSetupColumn("Bat%");
                    ImGui::TableSetupColumn("WPs");
                    ImGui::TableHeadersRow();

                    for (const auto& run : state.past_runs) {
                        ImGui::TableNextRow();
                        ImGui::TableNextColumn();
                        ImGui::Text("%s", run.config.label.c_str());
                        ImGui::TableNextColumn();
                        ImGui::Text("%u", run.config.sensor_seed);
                        ImGui::TableNextColumn();
                        ImGui::Text("%.1fs", run.result.total_time);
                        ImGui::TableNextColumn();
                        ImGui::Text("%.0fm", run.result.total_distance);
                        ImGui::TableNextColumn();
                        ImGui::Text("%.1f%%", run.result.min_battery);
                        ImGui::TableNextColumn();
                        ImGui::Text("%zu/%zu",
                            run.result.waypoints_reached,
                            run.result.total_waypoints);
                    }
                    ImGui::EndTable();
                }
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
        render_frame(snap, state, fpv, win);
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
