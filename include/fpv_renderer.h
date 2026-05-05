#pragma once
/// @file fpv_renderer.h
/// @brief First-person-view 3-D renderer for the drone simulation.
///
/// Renders a 3-D scene from the drone's camera perspective into an OpenGL
/// framebuffer object (FBO).  The resulting texture can be displayed in ImGui
/// via ImGui::Image().  All OpenGL resources are managed internally.

#include "drone.h"
#include "navigation.h"
#include "obstacle.h"

#include <cstdint>
#include <vector>

/// Camera mode for the FPV renderer.
enum class CameraMode { kFirstPerson, kThirdPerson };

/// Manages an off-screen 3-D render of the drone's first-person view.
class FpvRenderer {
public:
    FpvRenderer();
    ~FpvRenderer();

    // Non-copyable.
    FpvRenderer(const FpvRenderer&) = delete;
    FpvRenderer& operator=(const FpvRenderer&) = delete;

    /// Initialise OpenGL resources (FBO, shaders, geometry).
    /// Call once after the GL context is current.
    /// @return true on success.
    bool init(int width, int height);

    /// Resize the FBO (call when the viewport size changes).
    void resize(int width, int height);

    /// Render the scene from the drone's perspective.
    /// @param cam_pos   Camera (drone) position in world space.
    /// @param cam_vel   Camera velocity — used to derive the look direction.
    /// @param target    Current navigation target (fallback look direction).
    /// @param waypoints Waypoint list to render as markers.
    /// @param obstacles Obstacle list to render as cylinders.
    /// @param current_wp Index of the currently active waypoint.
    void render(const drone::Vec3& cam_pos,
                const drone::Vec3& cam_vel,
                const drone::Vec3& target,
                const std::vector<nav::Waypoint>& waypoints,
                const std::vector<obstacle::Obstacle>& obstacles,
                std::size_t current_wp);

    /// Set / query the camera mode (first-person or third-person chase).
    void set_camera_mode(CameraMode mode) { camera_mode_ = mode; }
    [[nodiscard]] CameraMode camera_mode() const { return camera_mode_; }

    /// The GL texture ID for the rendered scene (use with ImGui::Image).
    [[nodiscard]] uint32_t texture_id() const { return color_tex_; }
    [[nodiscard]] int width()  const { return width_; }
    [[nodiscard]] int height() const { return height_; }

private:
    int      width_  = 0;
    int      height_ = 0;
    uint32_t fbo_        = 0;
    uint32_t color_tex_  = 0;
    uint32_t depth_rbo_  = 0;
    uint32_t shader_     = 0;
    uint32_t vao_        = 0;
    uint32_t vbo_        = 0;
    bool     inited_     = false;

    // Uniform locations.
    int u_mvp_   = -1;
    int u_color_ = -1;

    CameraMode camera_mode_ = CameraMode::kThirdPerson;

    /// Smoothed look direction (avoids jitter).
    float look_x_ = 1.f, look_y_ = 0.f;

    /// Smoothed camera position (interpolated between telemetry updates).
    float smooth_x_ = 0.f, smooth_y_ = 0.f, smooth_z_ = 0.f;
    bool  has_prev_pos_ = false;

    void create_fbo();
    void draw_ground(const float* vp);
    void draw_cylinder(const float* vp, float cx, float cy, float radius,
                       float height, float r, float g, float b, float a);
    void draw_cone(const float* vp, float cx, float cy, float base_z,
                   float radius, float height,
                   float r, float g, float b, float a);
    void draw_trees(const float* vp,
                    const std::vector<nav::Waypoint>& waypoints,
                    const std::vector<obstacle::Obstacle>& obstacles);
    void draw_clouds(const float* vp);
    void draw_pole(const float* vp, float cx, float cy, float height,
                   float r, float g, float b);
    void draw_ring(const float* vp, float cx, float cy, float radius,
                   float r, float g, float b, float a);
    void draw_sphere(const float* vp, float cx, float cy, float cz,
                     float radius, float r, float g, float b, float a);
    void upload_and_draw(const float* verts, int count, int mode);
};
