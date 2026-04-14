/// @file fpv_renderer.cpp
/// @brief OpenGL 3.2 core-profile FPV renderer implementation.
///
/// Renders a simple 3-D scene: ground grid, obstacle cylinders, waypoint poles,
/// and a sky gradient — all from the drone's camera perspective.

#ifdef __APPLE__
#  ifndef GL_SILENCE_DEPRECATION
#    define GL_SILENCE_DEPRECATION
#  endif
#  include <OpenGL/gl3.h>
#endif

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#include <GLFW/glfw3.h>
#pragma GCC diagnostic pop

#include "fpv_renderer.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

// ═════════════════════════════════════════════════════════════════════════════
//  Minimal math helpers (column-major 4x4 matrices)
// ═════════════════════════════════════════════════════════════════════════════
namespace {

using Mat4 = float[16];

void mat4_identity(Mat4 m) {
    std::memset(m, 0, 16 * sizeof(float));
    m[0] = m[5] = m[10] = m[15] = 1.f;
}

void mat4_multiply(Mat4 out, const Mat4 a, const Mat4 b) {
    Mat4 tmp;
    for (int c = 0; c < 4; ++c)
        for (int r = 0; r < 4; ++r) {
            float s = 0.f;
            for (int k = 0; k < 4; ++k)
                s += a[k * 4 + r] * b[c * 4 + k];
            tmp[c * 4 + r] = s;
        }
    std::memcpy(out, tmp, sizeof(Mat4));
}

void mat4_perspective(Mat4 m, float fov_rad, float aspect, float znear, float zfar) {
    std::memset(m, 0, 16 * sizeof(float));
    const float f = 1.f / std::tan(fov_rad * 0.5f);
    m[0]  = f / aspect;
    m[5]  = f;
    m[10] = (zfar + znear) / (znear - zfar);
    m[11] = -1.f;
    m[14] = (2.f * zfar * znear) / (znear - zfar);
}

void mat4_look_at(Mat4 m, float ex, float ey, float ez,
                  float cx, float cy, float cz,
                  float ux, float uy, float uz) {
    float fx = cx - ex, fy = cy - ey, fz = cz - ez;
    float fl = std::sqrt(fx*fx + fy*fy + fz*fz);
    if (fl > 1e-6f) { fx /= fl; fy /= fl; fz /= fl; }

    // side = forward x up
    float sx = fy*uz - fz*uy;
    float sy = fz*ux - fx*uz;
    float sz = fx*uy - fy*ux;
    float sl = std::sqrt(sx*sx + sy*sy + sz*sz);
    if (sl > 1e-6f) { sx /= sl; sy /= sl; sz /= sl; }

    // recomputed up = side x forward
    float ux2 = sy*fz - sz*fy;
    float uy2 = sz*fx - sx*fz;
    float uz2 = sx*fy - sy*fx;

    mat4_identity(m);
    m[0] = sx;  m[4] = sy;  m[8]  = sz;
    m[1] = ux2; m[5] = uy2; m[9]  = uz2;
    m[2] = -fx; m[6] = -fy; m[10] = -fz;
    m[12] = -(sx*ex + sy*ey + sz*ez);
    m[13] = -(ux2*ex + uy2*ey + uz2*ez);
    m[14] = (fx*ex + fy*ey + fz*ez);
}

// ─── Shader helpers ─────────────────────────────────────────────────────────

static const char* kVertSrc = R"(
#version 150 core
in vec3 aPos;
uniform mat4 uMVP;
void main() {
    gl_Position = uMVP * vec4(aPos, 1.0);
}
)";

static const char* kFragSrc = R"(
#version 150 core
uniform vec4 uColor;
out vec4 FragColor;
void main() {
    FragColor = uColor;
}
)";

GLuint compile_shader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512];
        glGetShaderInfoLog(s, 512, nullptr, log);
        std::fprintf(stderr, "[fpv] shader error: %s\n", log);
    }
    return s;
}

GLuint create_program(const char* vert, const char* frag) {
    GLuint vs = compile_shader(GL_VERTEX_SHADER, vert);
    GLuint fs = compile_shader(GL_FRAGMENT_SHADER, frag);
    GLuint prog = glCreateProgram();
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    glLinkProgram(prog);
    glDeleteShader(vs);
    glDeleteShader(fs);
    return prog;
}

} // anonymous namespace

// ═════════════════════════════════════════════════════════════════════════════
//  FpvRenderer
// ═════════════════════════════════════════════════════════════════════════════

FpvRenderer::FpvRenderer()  = default;

FpvRenderer::~FpvRenderer() {
    if (fbo_)       glDeleteFramebuffers(1, &fbo_);
    if (color_tex_) glDeleteTextures(1, &color_tex_);
    if (depth_rbo_) glDeleteRenderbuffers(1, &depth_rbo_);
    if (vao_)       glDeleteVertexArrays(1, &vao_);
    if (vbo_)       glDeleteBuffers(1, &vbo_);
    if (shader_)    glDeleteProgram(shader_);
}

bool FpvRenderer::init(int width, int height) {
    width_  = width;
    height_ = height;

    shader_ = create_program(kVertSrc, kFragSrc);
    u_mvp_   = glGetUniformLocation(shader_, "uMVP");
    u_color_ = glGetUniformLocation(shader_, "uColor");

    glGenVertexArrays(1, &vao_);
    glGenBuffers(1, &vbo_);

    glBindVertexArray(vao_);
    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    GLint loc = glGetAttribLocation(shader_, "aPos");
    glEnableVertexAttribArray((GLuint)loc);
    glVertexAttribPointer((GLuint)loc, 3, GL_FLOAT, GL_FALSE, 0, nullptr);
    glBindVertexArray(0);

    create_fbo();
    inited_ = true;
    return true;
}

void FpvRenderer::create_fbo() {
    if (fbo_) {
        glDeleteFramebuffers(1, &fbo_);
        glDeleteTextures(1, &color_tex_);
        glDeleteRenderbuffers(1, &depth_rbo_);
    }

    glGenFramebuffers(1, &fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);

    glGenTextures(1, &color_tex_);
    glBindTexture(GL_TEXTURE_2D, color_tex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width_, height_, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                           GL_TEXTURE_2D, color_tex_, 0);

    glGenRenderbuffers(1, &depth_rbo_);
    glBindRenderbuffer(GL_RENDERBUFFER, depth_rbo_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, width_, height_);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                              GL_RENDERBUFFER, depth_rbo_);

    glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void FpvRenderer::resize(int width, int height) {
    if (width == width_ && height == height_) return;
    width_  = width;
    height_ = height;
    if (inited_) create_fbo();
}

// ─── Drawing helpers ────────────────────────────────────────────────────────

void FpvRenderer::upload_and_draw(const float* verts, int count, int mode) {
    glBindVertexArray(vao_);
    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    glBufferData(GL_ARRAY_BUFFER, count * 3 * (GLsizeiptr)sizeof(float),
                 verts, GL_STREAM_DRAW);
    glDrawArrays((GLenum)mode, 0, count);
    glBindVertexArray(0);
}

void FpvRenderer::draw_ground(const float* vp) {
    glUseProgram(shader_);
    glUniformMatrix4fv(u_mvp_, 1, GL_FALSE, vp);

    // Solid ground quad
    {
        const float s = 200.f;
        const float ground[] = {
            -s, -s, 0.f,   s, -s, 0.f,   s,  s, 0.f,
            -s, -s, 0.f,   s,  s, 0.f,  -s,  s, 0.f,
        };
        glUniform4f(u_color_, 0.08f, 0.12f, 0.08f, 1.f);
        upload_and_draw(ground, 6, GL_TRIANGLES);
    }

    // Grid lines
    {
        std::vector<float> lines;
        const float s = 200.f;
        const float step = 10.f;
        for (float v = -s; v <= s; v += step) {
            lines.insert(lines.end(), {v, -s, 0.01f, v,  s, 0.01f});
            lines.insert(lines.end(), {-s, v, 0.01f,  s, v, 0.01f});
        }
        glUniform4f(u_color_, 0.15f, 0.22f, 0.15f, 1.f);
        upload_and_draw(lines.data(), (int)(lines.size() / 3), GL_LINES);
    }
}

void FpvRenderer::draw_cylinder(const float* vp, float cx, float cy,
                                 float radius, float h,
                                 float r, float g, float b, float a) {
    glUseProgram(shader_);
    glUniformMatrix4fv(u_mvp_, 1, GL_FALSE, vp);

    constexpr int segs = 24;
    std::vector<float> verts;
    verts.reserve(segs * 6 * 3);

    for (int i = 0; i < segs; ++i) {
        float a0 = (float)i       / (float)segs * 6.2831853f;
        float a1 = (float)(i + 1) / (float)segs * 6.2831853f;
        float x0 = cx + radius * std::cos(a0);
        float y0 = cy + radius * std::sin(a0);
        float x1 = cx + radius * std::cos(a1);
        float y1 = cy + radius * std::sin(a1);

        // Two triangles per side segment
        verts.insert(verts.end(), {x0, y0, 0.f,  x1, y1, 0.f,  x1, y1, h});
        verts.insert(verts.end(), {x0, y0, 0.f,  x1, y1, h,    x0, y0, h});
    }

    glUniform4f(u_color_, r, g, b, a);
    upload_and_draw(verts.data(), (int)(verts.size() / 3), GL_TRIANGLES);

    // Top cap
    std::vector<float> cap;
    for (int i = 0; i < segs; ++i) {
        float a0 = (float)i       / (float)segs * 6.2831853f;
        float a1 = (float)(i + 1) / (float)segs * 6.2831853f;
        cap.insert(cap.end(), {cx, cy, h,
                               cx + radius * std::cos(a0), cy + radius * std::sin(a0), h,
                               cx + radius * std::cos(a1), cy + radius * std::sin(a1), h});
    }
    glUniform4f(u_color_, r * 0.7f, g * 0.7f, b * 0.7f, a);
    upload_and_draw(cap.data(), (int)(cap.size() / 3), GL_TRIANGLES);
}

void FpvRenderer::draw_pole(const float* vp, float cx, float cy, float h,
                             float r, float g, float b) {
    // Thin cylinder as a waypoint beacon
    draw_cylinder(vp, cx, cy, 0.4f, h, r, g, b, 1.f);

    // Small sphere-ish top marker (octagonal pyramid)
    glUseProgram(shader_);
    glUniformMatrix4fv(u_mvp_, 1, GL_FALSE, vp);

    constexpr int segs = 8;
    const float mr = 1.2f;
    std::vector<float> verts;
    for (int i = 0; i < segs; ++i) {
        float a0 = (float)i       / (float)segs * 6.2831853f;
        float a1 = (float)(i + 1) / (float)segs * 6.2831853f;
        verts.insert(verts.end(), {
            cx, cy, h + mr,
            cx + mr * std::cos(a0), cy + mr * std::sin(a0), h,
            cx + mr * std::cos(a1), cy + mr * std::sin(a1), h
        });
    }
    glUniform4f(u_color_, r, g, b, 1.f);
    upload_and_draw(verts.data(), (int)(verts.size() / 3), GL_TRIANGLES);
}

void FpvRenderer::draw_ring(const float* vp, float cx, float cy, float radius,
                             float r, float g, float b, float a) {
    glUseProgram(shader_);
    glUniformMatrix4fv(u_mvp_, 1, GL_FALSE, vp);

    constexpr int segs = 48;
    std::vector<float> verts;
    for (int i = 0; i < segs; ++i) {
        float a0 = (float)i       / (float)segs * 6.2831853f;
        float a1 = (float)(i + 1) / (float)segs * 6.2831853f;
        verts.insert(verts.end(), {
            cx + radius * std::cos(a0), cy + radius * std::sin(a0), 0.02f,
            cx + radius * std::cos(a1), cy + radius * std::sin(a1), 0.02f
        });
    }
    glUniform4f(u_color_, r, g, b, a);
    upload_and_draw(verts.data(), (int)(verts.size() / 3), GL_LINES);
}

// ─── Main render ────────────────────────────────────────────────────────────

void FpvRenderer::render(const drone::Vec3& cam_pos,
                          const drone::Vec3& cam_vel,
                          const drone::Vec3& target,
                          const std::vector<nav::Waypoint>& waypoints,
                          const std::vector<obstacle::Obstacle>& obstacles,
                          std::size_t current_wp) {
    if (!inited_) return;

    // ── Smooth camera position (interpolate toward telemetry) ────────────
    const float pos_smooth = 0.18f;
    const float tgt_x = (float)cam_pos.x;
    const float tgt_y = (float)cam_pos.y;
    const float tgt_z = (float)cam_pos.z;
    if (!has_prev_pos_) {
        smooth_x_ = tgt_x; smooth_y_ = tgt_y; smooth_z_ = tgt_z;
        has_prev_pos_ = true;
    } else {
        smooth_x_ += (tgt_x - smooth_x_) * pos_smooth;
        smooth_y_ += (tgt_y - smooth_y_) * pos_smooth;
        smooth_z_ += (tgt_z - smooth_z_) * pos_smooth;
    }

    // ── Compute camera look direction (smoothed) ────────────────────────
    float dir_x = (float)(target.x - cam_pos.x);
    float dir_y = (float)(target.y - cam_pos.y);
    float spd = std::sqrt((float)(cam_vel.x * cam_vel.x + cam_vel.y * cam_vel.y));
    if (spd > 0.5f) {
        dir_x = (float)cam_vel.x;
        dir_y = (float)cam_vel.y;
    }
    float dl = std::sqrt(dir_x * dir_x + dir_y * dir_y);
    if (dl > 1e-4f) { dir_x /= dl; dir_y /= dl; }
    else { dir_x = look_x_; dir_y = look_y_; }

    // Smooth the look direction to avoid jitter
    const float look_smooth = 0.18f;
    look_x_ += (dir_x - look_x_) * look_smooth;
    look_y_ += (dir_y - look_y_) * look_smooth;
    float ll = std::sqrt(look_x_ * look_x_ + look_y_ * look_y_);
    if (ll > 1e-4f) { look_x_ /= ll; look_y_ /= ll; }

    // ── Build view-projection matrix ────────────────────────────────────
    Mat4 proj, view, vp;
    float aspect = (float)width_ / (float)height_;
    mat4_perspective(proj, 1.2f, aspect, 0.5f, 500.f);  // ~70 deg FOV

    float eye_x, eye_y, eye_z;
    float look_at_x, look_at_y, look_at_z;

    if (camera_mode_ == CameraMode::kThirdPerson) {
        // Chase camera: behind and above the drone, looking at the drone
        const float chase_dist = 15.f;
        const float chase_up   =  8.f;
        eye_x = smooth_x_ - look_x_ * chase_dist;
        eye_y = smooth_y_ - look_y_ * chase_dist;
        eye_z = smooth_z_ + chase_up;
        look_at_x = smooth_x_;
        look_at_y = smooth_y_;
        look_at_z = smooth_z_;
    } else {
        // First-person: at the drone, looking forward
        eye_x = smooth_x_;
        eye_y = smooth_y_;
        eye_z = smooth_z_;
        // Tilt camera slightly downward (-2m from drone altitude look point)
        look_at_x = smooth_x_ + look_x_ * 50.f;
        look_at_y = smooth_y_ + look_y_ * 50.f;
        look_at_z = smooth_z_ - 2.f;
    }

    mat4_look_at(view,
                 eye_x, eye_y, eye_z,
                 look_at_x, look_at_y, look_at_z,
                 0.f, 0.f, 1.f);

    mat4_multiply(vp, proj, view);

    // ── Render to FBO ────────────────────────────────────────────���──────
    GLint prev_fbo = 0;
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prev_fbo);
    GLint prev_viewport[4];
    glGetIntegerv(GL_VIEWPORT, prev_viewport);

    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glViewport(0, 0, width_, height_);

    // Sky gradient (clear to dark blue at top)
    glClearColor(0.12f, 0.18f, 0.30f, 1.f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    // Sky quad (large quad behind everything for gradient effect)
    // Skip for simplicity — the clear color serves as sky.

    // Ground
    draw_ground(vp);

    // Obstacles
    for (const auto& obs : obstacles) {
        // Physical obstacle (red cylinder, tall)
        draw_cylinder(vp, (float)obs.center.x, (float)obs.center.y,
                      (float)obs.radius, 30.f,
                      0.7f, 0.15f, 0.1f, 0.9f);

        // Avoidance ring on ground
        draw_ring(vp, (float)obs.center.x, (float)obs.center.y,
                  (float)obs.avoidance_radius(),
                  1.f, 0.4f, 0.2f, 0.6f);
    }

    // Waypoint poles
    for (std::size_t i = 0; i < waypoints.size(); ++i) {
        const auto& wp = waypoints[i];
        const bool is_current = (i == current_wp);
        const bool is_past    = (i <  current_wp);

        float r, g, b;
        if (is_current)    { r = 1.0f; g = 0.85f; b = 0.0f; }
        else if (is_past)  { r = 0.3f; g = 0.7f;  b = 0.3f; }
        else               { r = 0.3f; g = 0.5f;  b = 0.9f; }

        draw_pole(vp, (float)wp.position.x, (float)wp.position.y,
                  (float)wp.position.z, r, g, b);
    }

    glDisable(GL_BLEND);
    glDisable(GL_DEPTH_TEST);

    // ── Restore previous state ──────────────────────────────────────────
    glBindFramebuffer(GL_FRAMEBUFFER, (GLuint)prev_fbo);
    glViewport(prev_viewport[0], prev_viewport[1],
               prev_viewport[2], prev_viewport[3]);
}
