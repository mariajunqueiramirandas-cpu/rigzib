// math.h — vectors, matrices, quaternions. No dependencies beyond <cmath>/<cstdint>.
#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>

namespace rz {

constexpr float PI = 3.14159265358979323846f;
constexpr float TAU = 2.0f * PI;

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float lerpf(float a, float b, float t) { return a + (b - a) * t; }
inline float rad(float deg) { return deg * PI / 180.0f; }

struct Vec3 {
    float x = 0, y = 0, z = 0;
    Vec3() = default;
    Vec3(float x, float y, float z) : x(x), y(y), z(z) {}
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
    float dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    float len() const { return std::sqrt(x * x + y * y + z * z); }
    float len2() const { return x * x + y * y + z * z; }
    Vec3 normalized() const { float l = len(); return l > 1e-8f ? *this / l : Vec3{0, 0, 0}; }
    static Vec3 lerp(const Vec3& a, const Vec3& b, float t) { return a + (b - a) * t; }
};

struct Quat {
    float w = 1, x = 0, y = 0, z = 0;
    Quat() = default;
    Quat(float w, float x, float y, float z) : w(w), x(x), y(y), z(z) {}

    static Quat axisAngle(const Vec3& axis, float angleRad) {
        float h = angleRad * 0.5f, s = std::sin(h);
        Vec3 a = axis.normalized();
        return {std::cos(h), a.x * s, a.y * s, a.z * s};
    }
    static Quat identity() { return {}; }

    Quat operator*(const Quat& o) const {
        return {
            w * o.w - x * o.x - y * o.y - z * o.z,
            w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w,
        };
    }
    Vec3 rotate(const Vec3& v) const {
        Vec3 qv{x, y, z};
        Vec3 t = qv.cross(v) * 2.0f;
        return v + t * w + qv.cross(t);
    }
    Quat conjugate() const { return {w, -x, -y, -z}; }
    Quat normalized() const {
        float l = std::sqrt(w * w + x * x + y * y + z * z);
        return l > 1e-8f ? Quat{w / l, x / l, y / l, z / l} : Quat{};
    }
    // normalized linear interpolation, fine for small steps
    static Quat nlerp(const Quat& a, const Quat& b, float t) {
        float d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
        float s = d < 0 ? -1.0f : 1.0f;
        return Quat{
            lerpf(a.w, b.w * s, t), lerpf(a.x, b.x * s, t),
            lerpf(a.y, b.y * s, t), lerpf(a.z, b.z * s, t)
        }.normalized();
    }
    // rotation taking direction 'from' to direction 'to'
    static Quat fromTo(const Vec3& from, const Vec3& to) {
        Vec3 f = from.normalized(), t = to.normalized();
        float d = f.dot(t);
        if (d > 0.99999f) return identity();
        if (d < -0.99999f) {
            Vec3 axis = f.cross(Vec3{1, 0, 0});
            if (axis.len() < 1e-6f) axis = f.cross(Vec3{0, 1, 0});
            return axisAngle(axis.normalized(), PI);
        }
        Vec3 c = f.cross(t);
        return Quat{1 + d, c.x, c.y, c.z}.normalized();
    }
};

// rigid transform: rotation + translation (uniform scale folded into bone lengths)
struct Transform {
    Quat rot;
    Vec3 pos;
    static Transform identity() { return {}; }
    Vec3 apply(const Vec3& v) const { return rot.rotate(v) + pos; }
    Transform operator*(const Transform& o) const {
        return {rot * o.rot, rot.rotate(o.pos) + pos};
    }
    Transform inverse() const {
        Quat ir = rot.conjugate();
        return {ir, ir.rotate(-pos)};
    }
};

// cheap deterministic noise for animation perturbation
inline float hashNoise(int n) {
    uint32_t x = (uint32_t)n * 2654435761u;
    x ^= x >> 15; x *= 2246822519u; x ^= x >> 13;
    return (x & 0xFFFFFF) / float(0xFFFFFF) * 2.0f - 1.0f;
}
// smooth 1D value noise
inline float noise1(float t) {
    int i = (int)std::floor(t);
    float f = t - i;
    float u = f * f * (3 - 2 * f);
    return lerpf(hashNoise(i), hashNoise(i + 1), u);
}

} // namespace rz
