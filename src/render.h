// render.h — dependency-free software rasterizer. PPM output.
// The renderer is deliberately trivial: it exists to verify the research, not be it.
#pragma once
#include "math.h"
#include "mesh.h"
#include <vector>
#include <cstdio>
#include <cstring>

namespace rz {

struct Color { float r, g, b; };

struct Framebuffer {
    int w, h;
    std::vector<uint8_t> rgb;
    std::vector<float> depth;

    Framebuffer(int w, int h) : w(w), h(h), rgb(w * h * 3), depth(w * h, 1e9f) {}

    void clear(uint8_t r, uint8_t g, uint8_t b) {
        for (int i = 0; i < w * h; i++) {
            rgb[i * 3] = r; rgb[i * 3 + 1] = g; rgb[i * 3 + 2] = b;
            depth[i] = 1e9f;
        }
    }

    void savePPM(const char* path) const {
        FILE* f = fopen(path, "wb");
        fprintf(f, "P6\n%d %d\n255\n", w, h);
        fwrite(rgb.data(), 1, rgb.size(), f);
        fclose(f);
    }
};

struct Camera {
    Vec3 pos{0, 1.2f, 3.0f};
    Vec3 target{0, 0.9f, 0};
    Vec3 up{0, 1, 0};
    float fovY = rad(45.0f);
    float aspect = 4.0f / 3.0f;
    // orbit helper
    static Camera orbit(const Vec3& center, float dist, float azimuthDeg, float elevDeg, float aspect) {
        Camera c;
        float az = rad(azimuthDeg), el = rad(elevDeg);
        c.pos = center + Vec3{std::sin(az) * std::cos(el), std::sin(el), std::cos(az) * std::cos(el)} * dist;
        c.target = center;
        c.aspect = aspect;
        return c;
    }
};

struct Renderer {
    Framebuffer& fb;
    Camera cam;
    // view basis
    Vec3 fwd, right, upv;
    float tanHalf;

    Renderer(Framebuffer& fb, const Camera& c) : fb(fb), cam(c) {
        fwd = (c.target - c.pos).normalized();
        right = fwd.cross(c.up).normalized();
        upv = right.cross(fwd).normalized();
        tanHalf = std::tan(c.fovY * 0.5f);
    }

    // project world point to screen; returns false if behind camera
    bool project(const Vec3& p, float& sx, float& sy, float& sz) const {
        Vec3 d = p - cam.pos;
        float z = d.dot(fwd);
        if (z < 0.02f) return false;
        float x = d.dot(right) / (z * tanHalf * cam.aspect);
        float y = d.dot(upv) / (z * tanHalf);
        sx = (x * 0.5f + 0.5f) * fb.w;
        sy = (0.5f - y * 0.5f) * fb.h;
        sz = z;
        return true;
    }

    void drawTriangle(const Vec3& a, const Vec3& b, const Vec3& c,
                      const Vec3& na, const Vec3& nb, const Vec3& nc, const Color& col) {
        float x0, y0, z0, x1, y1, z1, x2, y2, z2;
        if (!project(a, x0, y0, z0) || !project(b, x1, y1, z1) || !project(c, x2, y2, z2)) return;

        float minX = std::max(0.0f, std::floor(std::min({x0, x1, x2})));
        float maxX = std::min((float)fb.w - 1, std::ceil(std::max({x0, x1, x2})));
        float minY = std::max(0.0f, std::floor(std::min({y0, y1, y2})));
        float maxY = std::min((float)fb.h - 1, std::ceil(std::max({y0, y1, y2})));

        float denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
        if (std::abs(denom) < 1e-8f) return;

        // lighting
        Vec3 lightDir = Vec3{-0.5f, 1.0f, 0.6f}.normalized();
        Vec3 fillDir = Vec3{0.7f, 0.2f, -0.5f}.normalized();

        for (float py = minY; py <= maxY; py++) {
            for (float px = minX; px <= maxX; px++) {
                float w0 = ((y1 - y2) * (px - x2) + (x2 - x1) * (py - y2)) / denom;
                float w1 = ((y2 - y0) * (px - x2) + (x0 - x2) * (py - y2)) / denom;
                float w2 = 1 - w0 - w1;
                if (w0 < -0.001f || w1 < -0.001f || w2 < -0.001f) continue;
                float z = w0 * z0 + w1 * z1 + w2 * z2;
                int idx = (int)py * fb.w + (int)px;
                if (z >= fb.depth[idx]) continue;
                fb.depth[idx] = z;

                Vec3 n = (na * w0 + nb * w1 + nc * w2).normalized();
                float diff = std::max(0.0f, n.dot(lightDir));
                float fill = std::max(0.0f, n.dot(fillDir)) * 0.30f;
                float ambient = 0.26f;
                float rim = std::pow(std::max(0.0f, 1.0f - n.dot(-fwd)), 3.0f) * 0.12f;
                float lum = std::min(1.0f, ambient + diff * 0.62f + fill + rim);

                fb.rgb[idx * 3] = (uint8_t)(std::min(1.0f, col.r * lum) * 255);
                fb.rgb[idx * 3 + 1] = (uint8_t)(std::min(1.0f, col.g * lum) * 255);
                fb.rgb[idx * 3 + 2] = (uint8_t)(std::min(1.0f, col.b * lum) * 255);
            }
        }
    }

    void drawMesh(const Mesh& m, const Color& col) {
        for (size_t t = 0; t + 2 < m.tris.size(); t += 3) {
            uint32_t a = m.tris[t], b = m.tris[t + 1], c = m.tris[t + 2];
            drawTriangle(m.verts[a], m.verts[b], m.verts[c],
                         m.normals[a], m.normals[b], m.normals[c], col);
        }
        for (size_t q = 0; q + 3 < m.quads.size(); q += 4) {
            uint32_t a = m.quads[q], b = m.quads[q + 1], c = m.quads[q + 2], d = m.quads[q + 3];
            drawTriangle(m.verts[a], m.verts[b], m.verts[c],
                         m.normals[a], m.normals[b], m.normals[c], col);
            drawTriangle(m.verts[a], m.verts[c], m.verts[d],
                         m.normals[a], m.normals[c], m.normals[d], col);
        }
    }

    // simple wireframe for debug (bones) — draws a line as thin triangle strip approximation
    void drawLine(const Vec3& a, const Vec3& b, const Color& col, float thickness = 0.008f) {
        Vec3 dir = (b - a);
        float l = dir.len();
        if (l < 1e-6f) return;
        dir = dir / l;
        Vec3 perp = dir.cross(std::abs(dir.y) > 0.9f ? Vec3{1, 0, 0} : Vec3{0, 1, 0}).normalized() * thickness;
        Vec3 perp2 = dir.cross(perp).normalized() * thickness;
        Vec3 n{0, 1, 0};
        for (int i = 0; i < 4; i++) {
            float a0 = i * PI / 2, a1 = (i + 1) * PI / 2;
            Vec3 p0 = perp * std::cos(a0) + perp2 * std::sin(a0);
            Vec3 p1 = perp * std::cos(a1) + perp2 * std::sin(a1);
            drawTriangle(a + p0, a + p1, b + p1, n, n, n, col);
            drawTriangle(a + p0, b + p1, b + p0, n, n, n, col);
        }
    }

    void drawBoneChain(const Skeleton& sk, const std::vector<Transform>& world) {
        Color col{0.95f, 0.35f, 0.2f};
        for (size_t i = 0; i < sk.joints.size(); i++) {
            int p = sk.joints[i].parent;
            if (p < 0) continue;
            // skip end-effector leaf visuals for tiny bones? draw all
            drawLine(world[p].pos, world[i].pos, col, 0.006f);
        }
    }

    // flat ground plane grid centered at (cx, cz), snapped to grid so it doesn't swim
    void drawGround(float y = 0.0f, float half = 3.0f, int grid = 12, float cx = 0.0f, float cz = 0.0f) {
        Color base{0.16f, 0.17f, 0.19f};
        Color alt{0.20f, 0.21f, 0.23f};
        float step = half * 2 / grid;
        Vec3 n{0, 1, 0};
        float sx = std::floor(cx / step) * step;
        float sz = std::floor(cz / step) * step;
        for (int i = -grid / 2 - 1; i <= grid / 2; i++) {
            for (int j = -grid / 2 - 1; j <= grid / 2; j++) {
                float x0 = sx + i * step, x1 = x0 + step;
                float z0 = sz + j * step, z1 = z0 + step;
                Color c = ((i + j) % 2 == 0) ? base : alt;
                Vec3 a{x0, y, z0}, b{x1, y, z0}, cc{x1, y, z1}, d{x0, y, z1};
                drawTriangle(a, b, cc, n, n, n, c);
                drawTriangle(a, cc, d, n, n, n, c);
            }
        }
    }
};

} // namespace rz
