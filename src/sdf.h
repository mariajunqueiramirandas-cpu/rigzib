// sdf.h — continuous-surface body generation: anatomically shaped primitives
// smooth-blended into one signed distance field, polygonized by marching cubes.
// Skin weights are computed analytically from bone-segment distances — the
// field is a pure function of the skeleton, so weights are positional by
// construction (the coherence property falls out for free).
#pragma once
#include "skeleton.h"
#include "mesh.h"
#include <vector>
#include <cmath>

namespace rz {

// ---- smooth blending ----
inline float smin(float a, float b, float k) {
    if (k <= 0) return std::min(a, b);
    float h = clampf(0.5f + 0.5f * (b - a) / k, 0.0f, 1.0f);
    return lerpf(b, a, h) - k * h * (1.0f - h);
}

// distance to segment ab, plus the interpolation parameter along it
inline float segDist(const Vec3& p, const Vec3& a, const Vec3& b, float& t) {
    Vec3 ab = b - a;
    float len2 = ab.len2();
    t = len2 > 1e-9f ? clampf((p - a).dot(ab) / len2, 0.0f, 1.0f) : 0.0f;
    return (p - (a + ab * t)).len();
}

// a shaped primitive: capsule chain with radius profile and optional
// muscle-belly offset. radius(t) gives the radius along the segment.
struct Prim {
    Vec3 a, b;                  // bone segment endpoints (or shaped variant)
    float ra, rb;               // end radii
    float bulge = 0.0f;         // extra radius at mid, bellied
    float bulgeT = 0.5f;        // where the bulge peaks
    Vec3 bulgeDir{0, 0, 0};     // direction the belly is pushed off-axis (0 = round)
    float bulgeAmt = 0.0f;      // how far the belly center shifts
    float k = 0.03f;            // blend radius with the rest of the body

    float eval(const Vec3& p) const {
        Vec3 aa = a, bb = b;
        float t;
        float d = segDist(p, aa, bb, t);
        // belly center offset: shift the effective segment sideways near the bulge
        if (bulgeAmt > 0.0f) {
            float bt = std::exp(-std::pow((t - bulgeT) * 3.0f, 2.0f));
            Vec3 off = bulgeDir * (bulgeAmt * bt);
            // recompute against offset center
            Vec3 c = aa + (bb - aa) * t + off;
            Vec3 abn = (bb - aa);
            float len = abn.len();
            Vec3 axis = len > 1e-8f ? abn / len : Vec3{0, 1, 0};
            Vec3 radial = (p - c) - axis * (p - c).dot(axis);
            d = radial.len();
        }
        float r = lerpf(ra, rb, t);
        if (bulge > 0.0f) {
            float bt = std::exp(-std::pow((t - bulgeT) * 2.5f, 2.0f));
            r *= 1.0f + bulge * bt;
        }
        return d - r;
    }
};

// ellipsoid blob, for muscle masses and fatty tissue
struct Blob {
    Vec3 center;
    Vec3 axes;      // radii along x/y/z after rotation
    Quat rot;
    float k = 0.03f;

    float eval(const Vec3& p) const {
        Vec3 q = rot.conjugate().rotate(p - center);
        // approximate ellipsoid distance (good enough for blending)
        Vec3 s{q.x / axes.x, q.y / axes.y, q.z / axes.z};
        float d = s.len() - 1.0f;
        return d * std::min({axes.x, axes.y, axes.z});
    }
};

// the whole body field: primitives + blobs, smooth-min union
struct BodyField {
    std::vector<Prim> prims;
    std::vector<Blob> blobs;

    bool skipPrims = false, skipBlobs = false;
    float eval(const Vec3& p) const {
        float d = 1e9f;
        if (!skipPrims) for (const auto& pr : prims) d = smin(d, pr.eval(p), pr.k);
        if (!skipBlobs) for (const auto& b : blobs) d = smin(d, b.eval(p), b.k);
        return d;
    }

    // numeric gradient for normals
    Vec3 grad(const Vec3& p, float eps = 0.0015f) const {
        float dx = eval(p + Vec3{eps, 0, 0}) - eval(p - Vec3{eps, 0, 0});
        float dy = eval(p + Vec3{0, eps, 0}) - eval(p - Vec3{0, eps, 0});
        float dz = eval(p + Vec3{0, 0, eps}) - eval(p - Vec3{0, 0, eps});
        return Vec3{dx, dy, dz} / (2 * eps);
    }

    void bounds(Vec3& lo, Vec3& hi) const {
        lo = {1e9f, 1e9f, 1e9f}; hi = {-1e9f, -1e9f, -1e9f};
        auto expand = [&](const Vec3& c, float r) {
            lo.x = std::min(lo.x, c.x - r); lo.y = std::min(lo.y, c.y - r); lo.z = std::min(lo.z, c.z - r);
            hi.x = std::max(hi.x, c.x + r); hi.y = std::max(hi.y, c.y + r); hi.z = std::max(hi.z, c.z + r);
        };
        for (const auto& pr : prims) {
            float r = std::max(pr.ra, pr.rb) * 1.6f + pr.bulgeAmt + pr.k;
            expand(pr.a, r); expand(pr.b, r);
        }
        for (const auto& b : blobs) {
            float r = std::max({b.axes.x, b.axes.y, b.axes.z}) + b.k;
            expand(b.center, r);
        }
    }
};

// ---- anatomical body definition ----
// every primitive derives from the skeleton rest pose + proportions
inline BodyField buildBodyField(const Skeleton& sk, const Proportions& pr) {
    BodyField bf;
    const float H = pr.height;
    float bulk = pr.bulk;

    auto rp = [&](const char* n) { return restPosition(sk, sk.find(n)); };

    // ---- spine/torso core
    Vec3 pelvisP = rp("pelvis"), spine1P = rp("spine1"), chestP = rp("chest"), neckP = rp("neck");
    float torsoR = H * (0.085f + 0.030f * bulk);
    // pelvis-to-chest core capsule
    bf.prims.push_back({pelvisP + Vec3{0, H * 0.045f, 0}, chestP + Vec3{0, -H * 0.01f, 0},
                        torsoR * 0.88f, torsoR * 0.95f, 0.10f, 0.55f, {0, 0, 0}, 0.0f, H * 0.020f});
    // abdomen slightly narrower
    bf.prims.push_back({pelvisP + Vec3{0, H * 0.02f, 0}, spine1P, torsoR * 0.85f, torsoR * 0.72f, 0.05f, 0.5f, {0, 0, 0}, 0.0f, H * 0.016f});
    // chest mass (ribcage) — wider than deep
    {
        Vec3 c = chestP + Vec3{0, -H * 0.045f, H * 0.008f};
        bf.blobs.push_back({c, {H * (0.105f + 0.030f * bulk), H * 0.085f, H * (0.082f + 0.016f * bulk)}, Quat::identity(), H * 0.022f});
    }
    // buttocks — two masses behind the pelvis
    for (int side = 0; side < 2; side++) {
        float sx = side == 0 ? 1.0f : -1.0f;
        Vec3 c = pelvisP + Vec3{sx * H * 0.042f, -H * 0.022f, -H * (0.038f + 0.010f * bulk)};
        bf.blobs.push_back({c, {H * 0.052f, H * (0.050f + 0.010f * bulk), H * (0.032f + 0.008f * bulk)}, Quat::identity(), H * 0.012f});
    }
    // neck
    Vec3 headP = rp("head");
    bf.prims.push_back({neckP + Vec3{0, -H * 0.015f, 0}, neckP + Vec3{0, H * 0.065f, 0}, H * 0.022f, H * 0.019f, 0.0f, 0.5f, {0, 0, 0}, 0.0f, H * 0.009f});
    // head — ellipsoid cranium + slight jaw taper
    {
        Vec3 c = headP + Vec3{0, H * pr.headRatio * 0.30f, H * 0.004f};
        float hw = H * pr.headRatio * pr.headWidthScale;
        bf.blobs.push_back({c, {hw * 0.62f, H * pr.headRatio * 0.58f, hw * 0.68f}, Quat::identity(), H * 0.018f});
        // jaw/chin mass: smaller, lower, forward — reads as a face direction
        Vec3 cj = c + Vec3{0, -H * pr.headRatio * 0.28f, hw * 0.15f};
        bf.blobs.push_back({cj, {hw * 0.30f, H * pr.headRatio * 0.17f, hw * 0.30f}, Quat::identity(), H * 0.022f});

    }

    // nape mass: posterior neck-to-upper-back fill, smooths the whole junction
    {
        Vec3 c = neckP + Vec3{0, -H * 0.01f, -H * 0.030f};
        bf.blobs.push_back({c, {H * 0.055f, H * 0.065f, H * 0.038f}, Quat::identity(), H * 0.018f});
    }
    // trapezius slope: neck base -> shoulder line, fills the posterior neck junction
    for (int side = 0; side < 2; side++) {
        float sx = side == 0 ? 1.0f : -1.0f;
        Vec3 c = neckP + Vec3{sx * H * 0.055f, -H * 0.030f, -H * 0.010f};
        bf.blobs.push_back({c, {H * 0.075f, H * 0.026f, H * 0.038f}, Quat::identity(), H * 0.014f});
    }

    for (int side = 0; side < 2; side++) {
        const char* s = side == 0 ? "L" : "R";
        float sx = side == 0 ? 1.0f : -1.0f;
        Vec3 clav = rp((std::string("clavicle.") + s).c_str());
        Vec3 uarm = rp((std::string("upperarm.") + s).c_str());
        Vec3 farm = rp((std::string("forearm.") + s).c_str());
        Vec3 hand = rp((std::string("hand.") + s).c_str());
        Vec3 hend = rp((std::string("handend.") + s).c_str());
        Vec3 thigh = rp((std::string("thigh.") + s).c_str());
        Vec3 shin = rp((std::string("shin.") + s).c_str());
        Vec3 foot = rp((std::string("foot.") + s).c_str());
        Vec3 toe = rp((std::string("toe.") + s).c_str());

        // ---- shoulder deltoid mass
        {
            Vec3 c = uarm + Vec3{sx * H * 0.010f, 0.0f, H * 0.008f};
            bf.blobs.push_back({c, {H * (0.042f + 0.014f * bulk), H * (0.040f + 0.012f * bulk), H * (0.040f + 0.010f * bulk)}, Quat::identity(), H * 0.012f});
        }
        // armpit fill: blends shoulder root into ribcage
        {
            Vec3 c = uarm + Vec3{-sx * H * 0.010f, -H * 0.010f, 0};
            bf.blobs.push_back({c, {H * 0.040f, H * 0.036f, H * (0.045f + 0.010f * bulk)}, Quat::identity(), H * 0.018f});
        }
        // ---- upper arm: bicep belly in front, tricep behind
        float armR = H * (0.026f + 0.010f * bulk);
        bf.prims.push_back({uarm, farm, armR * 1.08f, armR * 0.84f, 0.22f, 0.45f, {0, 0, 0}, 0.0f, H * 0.012f});
        // bicep belly — offset toward front of arm. in T-pose arms along ±X, belly below-forward
        {
            Vec3 mid = (uarm + farm) * 0.5f + Vec3{0, -armR * 0.55f, armR * 0.35f};
            bf.blobs.push_back({mid, {armR * 0.85f, armR * 0.75f, armR * 0.7f}, Quat::identity(), H * 0.018f});
        }
        // ---- forearm: flexor mass near elbow tapering to wrist
        float faR = armR * 0.82f;
        bf.prims.push_back({farm, hand, faR, H * 0.016f, 0.28f, 0.30f, {0, 0, 0}, 0.0f, H * 0.012f});
        // ---- hand: flattened mass + thumb-ish hint
        {
            Vec3 dir = (hend - hand).normalized();
            Vec3 c = (hand + hend) * 0.5f;
            bf.blobs.push_back({c, {H * 0.026f, H * 0.042f, H * 0.015f}, Quat::fromTo({0, 1, 0}, dir), H * 0.009f});
        }

        // ---- thigh: quad mass in front, hamstring behind, strong taper to knee
        float thighR = H * (0.048f + 0.018f * bulk);
        bf.prims.push_back({thigh, shin, thighR * 0.92f, H * (0.026f + 0.008f * bulk), 0.15f, 0.45f, {0, 0, 0}, 0.0f, H * 0.008f});
        // quadriceps belly — in front of the thigh bone (+Z)
        {
            Vec3 q = thigh + (shin - thigh) * 0.42f + Vec3{0, 0, thighR * 0.55f};
            bf.blobs.push_back({q, {thighR * 0.72f, thighR * 1.05f, thighR * (0.55f + 0.10f * bulk)}, Quat::identity(), H * 0.022f});
        }

        // ---- calf: gastrocnemius behind shin, tapering to slim ankle
        float calfR = H * (0.030f + 0.010f * bulk);
        bf.prims.push_back({shin, foot, calfR * 0.8f, H * 0.017f, 0.0f, 0.5f, {0, 0, 0}, 0.0f, H * 0.012f});
        {
            Vec3 c = shin + (foot - shin) * 0.22f + Vec3{0, 0, -calfR * 0.55f};
            bf.blobs.push_back({c, {calfR * 0.62f, calfR * (1.1f + 0.2f * bulk), calfR * 0.60f}, Quat::identity(), H * 0.018f});
        }
        // ---- foot: heel + forward mass
        {
            Vec3 fwd = (toe - foot).normalized();
            // heel blob at ankle back-bottom
            Vec3 heel = foot + Vec3{0, -H * 0.018f, -H * 0.015f};
            bf.blobs.push_back({heel, {H * 0.024f, H * 0.019f, H * 0.028f}, Quat::identity(), H * 0.010f});
            // main foot mass forward
            Vec3 c = (foot + toe) * 0.5f + Vec3{0, -H * 0.014f, H * 0.008f};
            bf.blobs.push_back({c, {H * 0.027f, H * 0.014f, H * 0.052f}, Quat::fromTo({0, 0, 1}, fwd), H * 0.010f});
        }
    }

    return bf;
}

} // namespace rz
