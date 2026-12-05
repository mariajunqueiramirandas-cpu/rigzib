// meshgen.h — M2 baseline mesh generation: template lathe-built body parts
// with analytic skin weights. Zero assets; everything derives from Proportions.
#pragma once
#include "mesh.h"
#include "skeleton.h"
#include <functional>

namespace rz {

inline void computeNormals(Mesh& m) {
    m.normals.assign(m.verts.size(), Vec3{0, 0, 0});
    auto accum = [&](uint32_t a, uint32_t b, uint32_t c) {
        Vec3 n = (m.verts[b] - m.verts[a]).cross(m.verts[c] - m.verts[a]);
        m.normals[a] += n; m.normals[b] += n; m.normals[c] += n;
    };
    for (size_t t = 0; t + 2 < m.tris.size(); t += 3)
        accum(m.tris[t], m.tris[t + 1], m.tris[t + 2]);
    for (size_t q = 0; q + 3 < m.quads.size(); q += 4) {
        accum(m.quads[q], m.quads[q + 1], m.quads[q + 2]);
        accum(m.quads[q], m.quads[q + 2], m.quads[q + 3]);
    }
    for (auto& n : m.normals) n = n.normalized();
}

// Lathe builder: rings of elliptical cross-section stitched into a tube.
// Each ring: center, two perpendicular axis vectors scaled to radii.
struct LatheBuilder {
    SkinnedMesh& sm;
    int sides;
    std::vector<std::vector<int>> rings;

    LatheBuilder(SkinnedMesh& sm, int sides) : sm(sm), sides(sides) {}

    // returns ring index; boneA/boneB + wB control weighting of the whole ring
    int addRing(const Vec3& center, const Vec3& u, const Vec3& v,
                int boneA, float wA, int boneB, float wB) {
        std::vector<int> ring;
        for (int i = 0; i < sides; i++) {
            float a = (float)i / sides * TAU;
            Vec3 p = center + u * std::cos(a) + v * std::sin(a);
            int vi = (int)sm.mesh.verts.size();
            sm.mesh.verts.push_back(p);
            sm.mesh.normals.push_back({0, 0, 0});
            sm.skin.perVert.push_back({});
            if (wA > 0) sm.skin.add(vi, boneA, wA);
            if (wB > 0) sm.skin.add(vi, boneB, wB);
            ring.push_back(vi);
        }
        rings.push_back(ring);
        return (int)rings.size() - 1;
    }

    // stitch all consecutive rings with quads
    void stitch() {
        for (size_t r = 0; r + 1 < rings.size(); r++) {
            for (int i = 0; i < sides; i++) {
                int j = (i + 1) % sides;
                uint32_t a = rings[r][i], b = rings[r][j];
                uint32_t c = rings[r + 1][j], d = rings[r + 1][i];
                sm.mesh.quads.insert(sm.mesh.quads.end(), {a, b, c, d});
            }
        }
    }

    // cap the last (or first) ring with a pole vertex and triangle fan
    void cap(int ringIdx, const Vec3& poleOffset, int boneA, float wA, int boneB, float wB) {
        auto& ring = rings[ringIdx];
        Vec3 center{0, 0, 0};
        for (int vi : ring) center += sm.mesh.verts[vi];
        center = center / (float)ring.size();
        int pi = (int)sm.mesh.verts.size();
        sm.mesh.verts.push_back(center + poleOffset);
        sm.mesh.normals.push_back({0, 0, 0});
        sm.skin.perVert.push_back({});
        if (wA > 0) sm.skin.add(pi, boneA, wA);
        if (wB > 0) sm.skin.add(pi, boneB, wB);
        for (int i = 0; i < sides; i++) {
            int j = (i + 1) % sides;
            if (ringIdx == 0)
                sm.mesh.tris.insert(sm.mesh.tris.end(), {(uint32_t)pi, (uint32_t)ring[j], (uint32_t)ring[i]});
            else
                sm.mesh.tris.insert(sm.mesh.tris.end(), {(uint32_t)pi, (uint32_t)ring[i], (uint32_t)ring[j]});
        }
    }
};

// smooth weight ramp: 0 at edge0, 1 at edge1
inline float smoothstepf(float e0, float e1, float x) {
    float t = clampf((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3 - 2 * t);
}

// A bone-spanning tube: rings from joint A to joint B, extended slightly past
// both joints, with skin weights blending across the joints in blend zones.
// radiusProfile(t) gives radius scale along the tube, t in extended parameter space.
inline void addBoneTube(
    SkinnedMesh& sm, const Skeleton& sk,
    int jointA, int jointB,
    float radiusA, float radiusB,
    int boneForSegment, int parentBone,
    const Proportions& pr,
    const std::function<float(float)>& radiusProfile,
    int sides = 10, int rings = 8,
    float oval = 0.85f,         // depth/width ratio of cross-section
    float extendFrac = 0.18f,   // extension past each joint, fraction of bone length
    float blendFrac = 0.30f)    // weight blend zone half-width around joints
{
    Vec3 pA = restPosition(sk, jointA);
    Vec3 pB = restPosition(sk, jointB);
    Vec3 axis = pB - pA;
    float len = axis.len();
    Vec3 dir = axis / len;

    // tube cross-section frame: pick perpendiculars stable for the axis direction
    Vec3 ref = std::abs(dir.y) > 0.9f ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    Vec3 u = dir.cross(ref).normalized();
    Vec3 v = dir.cross(u).normalized();

    // extended range in units of bone length: [-extendFrac, 1 + extendFrac]
    float s0 = -extendFrac, s1 = 1.0f + extendFrac;

    LatheBuilder lb(sm, sides);
    for (int r = 0; r < rings; r++) {
        float t = (float)r / (rings - 1);
        float s = lerpf(s0, s1, t);          // position in bone-length units
        Vec3 center = pA + dir * (s * len);

        float rad = lerpf(radiusA, radiusB, clampf(s, 0.0f, 1.0f));
        if (radiusProfile) rad *= radiusProfile(clampf(s, 0.0f, 1.0f));

        // weight logic: within blend zone around joint A (s in [-blend, +blend])
        // weight transitions parentBone -> boneForSegment;
        // around joint B (s-1 in [-blend, +blend]) boneForSegment -> childEnd bone.
        float wSeg = 1.0f, wParent = 0.0f, wChild = 0.0f;
        int childBone = jointB;  // the joint at the end acts as next bone
        if (s < blendFrac) {
            float x = clampf((s + blendFrac) / (2 * blendFrac), 0.0f, 1.0f);
            float w = smoothstepf(0, 1, x);      // 0 at s=-blend, 1 at s=+blend
            // beyond the segment start, blend back toward the parent bone
            wSeg = w;
            wParent = (1.0f - w);
        }
        if (s > 1.0f - blendFrac) {
            float x = clampf((s - (1.0f - blendFrac)) / (2 * blendFrac), 0.0f, 1.0f);
            float w = smoothstepf(0, 1, x);
            wSeg = std::min(wSeg, 1.0f - w);
            wChild = w;
        }
        // normalize into up to 3 influences
        float total = wSeg + wParent + wChild;
        if (total < 1e-5f) { wSeg = 1; total = 1; }
        lb.addRing(center, u * rad, v * (rad * oval),
                   boneForSegment, wSeg / total,
                   wParent > wChild ? parentBone : childBone,
                   (wParent > wChild ? wParent : wChild) / total);
    }
    lb.stitch();
    lb.cap(0, -dir * (len * 0.02f), boneForSegment, 0.5f, parentBone, 0.5f);
    lb.cap((int)lb.rings.size() - 1, dir * (len * 0.02f), boneForSegment, 0.5f, jointB, 0.5f);
}

// spheroid lathe for head etc: center, radii, owned by one bone
inline void addSpheroid(SkinnedMesh& sm, const Vec3& center, float rx, float ry, float rz,
                        int bone, int sides = 12, int rings = 9) {
    LatheBuilder lb(sm, sides);
    for (int r = 0; r < rings; r++) {
        float phi = -PI / 2 + PI * (float)(r + 1) / (rings + 1);  // avoid poles
        float y = std::sin(phi) * ry;
        float rr = std::cos(phi);
        lb.addRing(center + Vec3{0, y, 0}, Vec3{rx * rr, 0, 0}, Vec3{0, 0, rz * rr}, bone, 1.0f, -1, 0);
    }
    lb.stitch();
    lb.cap(0, {0, -ry * 0.9f, 0}, bone, 1.0f, -1, 0);
    lb.cap((int)lb.rings.size() - 1, {0, ry * 0.15f, 0}, bone, 1.0f, -1, 0);
}

// the canonical baseline humanoid
inline SkinnedMesh generateBaselineHumanoid(const Skeleton& sk, const Proportions& pr) {
    SkinnedMesh sm;
    const float H = pr.height;
    float bulk = pr.bulk;

    auto prof = [](float mid, float bulge) {
        return [mid, bulge](float t) {
            return 1.0f + bulge * std::sin(t * PI);  // muscle bulge mid-segment
        };
    };

    // ---- torso: continuous lathe pelvis -> neck top, weighted across spine chain
    {
        int pelvis = sk.find("pelvis"), spine1 = sk.find("spine1"),
            chest = sk.find("chest"), neck = sk.find("neck");
        Vec3 pPelvis = restPosition(sk, pelvis);
        Vec3 pNeck = restPosition(sk, neck);
        float torsoLen = (pNeck - pPelvis).len();
        int sides = 14, rings = 16;
        LatheBuilder lb(sm, sides);
        float hipR = H * (0.075f + 0.045f * bulk);
        float chestR = H * (0.080f + 0.050f * bulk);
        for (int r = 0; r < rings; r++) {
            float t = (float)r / (rings - 1);
            float y = lerpf(pPelvis.y - torsoLen * 0.10f, pNeck.y + torsoLen * 0.08f, t);
            // radius profile: wide at hips, narrow waist, wide chest, narrow neck
            float ty = (y - (pPelvis.y - torsoLen * 0.25f)) / (torsoLen * 1.33f);
            float rad;
            float hipT = 0.25f, waistT = 0.5f, chestT = 0.8f;
            if (ty < waistT) rad = lerpf(hipR, hipR * 0.8f, smoothstepf(hipT, waistT, ty));
            if (ty < hipT) rad *= lerpf(0.72f, 1.0f, ty / hipT);  // rounded bottom
            else rad = lerpf(hipR * 0.8f, chestR, smoothstepf(waistT, chestT, ty));
            if (ty > chestT) rad = lerpf(rad, H * 0.03f, smoothstepf(chestT, 1.0f, ty));

            // weight: distribute across pelvis/spine1/chest/neck by height
            float spineLen = torsoLen;
            float rel = (y - pPelvis.y) / spineLen;   // 0 at pelvis, 1 at neck base
            int boneA = pelvis, boneB = spine1;
            float wB = 0;
            float s1t = 0.18f, cht = 0.62f, nkt = 1.0f; // rough fractions along torso
            if (rel < s1t) { boneA = pelvis; boneB = spine1; wB = smoothstepf(0.05f, s1t, rel); }
            else if (rel < cht) { boneA = spine1; boneB = chest; wB = smoothstepf(s1t + 0.1f, cht, rel); }
            else { boneA = chest; boneB = neck; wB = smoothstepf(cht + 0.08f, nkt + 0.1f, rel); }

            float ovalZ = 0.72f;  // torso wider than deep
            lb.addRing({0, y, 0}, {rad, 0, 0}, {0, 0, rad * ovalZ},
                       boneA, 1.0f - wB, boneB, wB);
        }
        lb.stitch();
        lb.cap(0, {0, -H * 0.01f, 0}, pelvis, 1.0f, -1, 0);
    }

    // ---- head
    {
        int neckJ = sk.find("neck"), headJ = sk.find("head");
        Vec3 pNeck = restPosition(sk, neckJ);
        float headH = H * pr.headRatio;
        Vec3 center = pNeck + Vec3{0, headH * 0.55f, 0};
        addSpheroid(sm, center, headH * pr.headWidthScale * 0.62f, headH * 0.62f,
                    headH * pr.headWidthScale * 0.66f, headJ);
        // neck cylinder
        Vec3 pHead = restPosition(sk, headJ);
        addBoneTube(sm, sk, neckJ, headJ, H * 0.028f, H * 0.026f,
                    neckJ, sk.find("chest"), pr, nullptr, 8, 4, 0.95f, 0.5f, 0.35f);
    }

    // ---- arms
    for (int side = 0; side < 2; side++) {
        const char* s = side == 0 ? "L" : "R";
        int clav = sk.find(std::string("clavicle.") + s);
        int uarm = sk.find(std::string("upperarm.") + s);
        int farm = sk.find(std::string("forearm.") + s);
        int hand = sk.find(std::string("hand.") + s);
        int hend = sk.find(std::string("handend.") + s);

        float rShoulder = H * (0.036f + 0.018f * bulk);
        float rElbow = H * (0.028f + 0.013f * bulk);
        float rWrist = H * (0.020f + 0.009f * bulk);

        addBoneTube(sm, sk, uarm, farm, rShoulder, rElbow, uarm, clav, pr,
                    prof(0.5f, 0.35f), 10, 8, 0.9f);
        addBoneTube(sm, sk, farm, hand, rElbow * 0.92f, rWrist, farm, uarm, pr,
                    prof(0.5f, 0.25f), 10, 8, 0.9f);
        // hand: squashed tube
        addBoneTube(sm, sk, hand, hend, rWrist * 1.1f, rWrist * 0.8f, hand, farm, pr,
                    nullptr, 8, 4, 0.45f, 0.1f, 0.4f);
    }

    // ---- legs
    for (int side = 0; side < 2; side++) {
        const char* s = side == 0 ? "L" : "R";
        int thigh = sk.find(std::string("thigh.") + s);
        int shin = sk.find(std::string("shin.") + s);
        int foot = sk.find(std::string("foot.") + s);
        int toe = sk.find(std::string("toe.") + s);

        float rHip = H * (0.058f + 0.030f * bulk);
        float rKnee = H * (0.034f + 0.015f * bulk);
        float rAnkle = H * (0.024f + 0.010f * bulk);

        addBoneTube(sm, sk, thigh, shin, rHip, rKnee, thigh, sk.find("pelvis"), pr,
                    prof(0.5f, 0.30f), 10, 9, 0.92f, 0.30f);
        addBoneTube(sm, sk, shin, foot, rKnee * 0.9f, rAnkle, shin, thigh, pr,
                    prof(0.45f, 0.28f), 10, 9, 0.9f);
        // foot: flattened tube pointing forward
        addBoneTube(sm, sk, foot, toe, rAnkle * 1.15f, rAnkle * 0.9f, foot, shin, pr,
                    nullptr, 8, 4, 0.5f, 0.15f, 0.4f);
    }

    computeNormals(sm.mesh);
    sm.skin.normalize();
    return sm;
}

} // namespace rz
