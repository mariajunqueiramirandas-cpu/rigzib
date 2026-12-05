// junctions.h — M5 research: volumetric weight coherence.
//
// Baseline meshing assigns skin weights per-ring, so in junction zones the two
// interpenetrating tubes carry DISAGREEING weight fields: under flexion the
// surfaces shear apart, opening gaps. Weight coherence recomputes weights in
// junction zones as an analytic function of rest POSITION — identical for all
// geometry in the zone regardless of which tube owns the vertex — so the whole
// volume deforms as one continuous material.
#pragma once
#include "meshgen.h"

namespace rz {

struct JunctionSpec {
    int joint;        // the joint whose rotation flexes (elbow, knee, upperarm, thigh)
    int parentBone;   // bone on the torso/proximal side
    float radius;     // junction zone radius in world units
};

// w in [0,1]: fraction of child bone. Symmetric ramp along both bone axes.
inline float coherentWeight(const Vec3& p, const Vec3& jointPos,
                            const Vec3& childDir, const Vec3& parentDir, float R) {
    float ac = (p - jointPos).dot(childDir);
    float ap = (p - jointPos).dot(parentDir);
    float w = 0.5f + (ac - ap) / (2.0f * R);
    w = clampf(w, 0.0f, 1.0f);
    return w * w * (3 - 2 * w);  // smoothstep-shaped
}


// merge two influence sets: out = a*(1-t) + b*t, matched per bone
inline SkinWeights::Influences mergeInfluences(const SkinWeights::Influences& a,
                                               const SkinWeights::Influences& b, float t) {
    SkinWeights::Influences out;
    auto addW = [&](int bone, float w) {
        if (bone < 0 || w <= 0) return;
        for (int i = 0; i < 4; i++) {
            if (out.bone[i] == bone) { out.weight[i] += w; return; }
        }
        for (int i = 0; i < 4; i++) {
            if (out.bone[i] < 0) { out.bone[i] = bone; out.weight[i] = w; return; }
        }
    };
    for (int i = 0; i < 4; i++) if (a.bone[i] >= 0) addW(a.bone[i], a.weight[i] * (1.0f - t));
    for (int i = 0; i < 4; i++) if (b.bone[i] >= 0) addW(b.bone[i], b.weight[i] * t);
    return out;
}

// recompute weights inside junction zones as a pure positional field.
// Two passes: gather claims from all zones against the ORIGINAL weights
// (so overlapping zones, e.g. both hips at the pelvis center, compose
// symmetrically), then write final influences once.
inline void applyWeightCoherence(SkinnedMesh& sm, const Skeleton& sk,
                                 const std::vector<JunctionSpec>& specs) {
    struct Zone {
        Vec3 pos, childDir, parentDir;
        int joint, parent;
        float R;
    };
    std::vector<Zone> zones;
    for (const auto& s : specs) {
        Zone z;
        z.pos = restPosition(sk, s.joint);
        int child = -1;
        for (size_t i = 0; i < sk.joints.size(); i++)
            if (sk.joints[i].parent == s.joint) { child = (int)i; break; }
        if (child < 0) continue;
        z.childDir = (restPosition(sk, child) - z.pos).normalized();
        z.parentDir = (restPosition(sk, s.parentBone) - z.pos).normalized();
        z.joint = s.joint;
        z.parent = s.parentBone;
        z.R = s.radius;
        zones.push_back(z);
    }

    // snapshot original weights — zone composition must not see its own rewrites
    std::vector<SkinWeights::Influences> orig = sm.skin.perVert;

    for (size_t v = 0; v < sm.mesh.verts.size(); v++) {
        Vec3 p = sm.mesh.verts[v];

        // gather claims: every zone this vertex falls inside, with enforcement
        // fading at the zone boundary so untouched neighbors stay continuous
        struct Claim { int zi; float wChild; float enforce; };
        std::vector<Claim> claims;
        const auto& inf = orig[v];
        for (size_t zi = 0; zi < zones.size(); zi++) {
            const Zone& z = zones[zi];
            float dist = (p - z.pos).len();
            if (dist > z.R * 1.3f) continue;
            // scope: only vertices already influenced by the junction's bone pair.
            // Pulling uninvolved surface (e.g. torso at the shoulder) into the
            // field spreads shear into it — benchmark-verified regression.
            bool relevant = false;
            for (int i = 0; i < 4; i++)
                if (inf.bone[i] == z.joint || inf.bone[i] == z.parent) relevant = true;
            if (!relevant) continue;
            float enforce = 1.0f - smoothstepf(z.R, z.R * 1.3f, dist);
            float wChild = coherentWeight(p, z.pos, z.childDir, z.parentDir, z.R);
            claims.push_back({(int)zi, wChild, enforce});
        }
        if (claims.empty()) continue;

        if (claims.size() == 1) {
            const Zone& z = zones[claims[0].zi];
            float wChild = claims[0].wChild;
            float enforce = claims[0].enforce;

            // blend positional child fraction with the original child fraction
            // near the boundary
            float origChild = 0;
            for (int i = 0; i < 4; i++) if (inf.bone[i] == z.joint) origChild += inf.weight[i];
            float childW = lerpf(origChild, wChild, enforce);
            float proximalW = 1.0f - childW;

            // distribute proximal weight across the original non-child bones
            // in proportion to their original weights; fall back to the parent
            // bone when the vertex had no proximal influences at all
            float origProxTotal = 0;
            for (int i = 0; i < 4; i++)
                if (inf.bone[i] >= 0 && inf.bone[i] != z.joint) origProxTotal += inf.weight[i];

            SkinWeights::Influences out;
            int slot = 0;
            if (childW > 1e-4f) { out.bone[slot] = z.joint; out.weight[slot] = childW; slot++; }
            if (origProxTotal > 1e-5f) {
                for (int i = 0; i < 4 && slot < 4; i++) {
                    if (inf.bone[i] < 0 || inf.bone[i] == z.joint) continue;
                    float share = proximalW * (inf.weight[i] / origProxTotal);
                    if (share > 1e-4f) { out.bone[slot] = inf.bone[i]; out.weight[slot] = share; slot++; }
                }
            } else if (proximalW > 1e-4f && slot < 4) {
                out.bone[slot] = z.parent; out.weight[slot] = proximalW; slot++;
            }
            sm.skin.perVert[v] = out;
        } else {
            // multi-zone compose (pelvis center claimed by both hips):
            // independent positional child fractions, symmetric by construction
            float childW[2] = {0, 0};
            int childBone[2] = {-1, -1};
            int parentBone = zones[claims[0].zi].parent;
            float w0 = claims[0].wChild, w1 = claims[1].wChild;
            childW[0] = w0 * (1.0f - w1);
            childW[1] = w1 * (1.0f - w0);
            float proximalW = (1.0f - w0) * (1.0f - w1);
            childBone[0] = zones[claims[0].zi].joint;
            childBone[1] = zones[claims[1].zi].joint;

            SkinWeights::Influences out;
            int slot = 0;
            for (int k = 0; k < 2 && slot < 4; k++)
                if (childW[k] > 1e-4f) { out.bone[slot] = childBone[k]; out.weight[slot] = childW[k]; slot++; }
            // proximal remainder to the shared parent chain, distributed by
            // original proportions of any non-child bones
            float origProxTotal = 0;
            for (int i = 0; i < 4; i++)
                if (inf.bone[i] >= 0 && inf.bone[i] != childBone[0] && inf.bone[i] != childBone[1])
                    origProxTotal += inf.weight[i];
            bool any = false;
            if (origProxTotal > 1e-5f) {
                for (int i = 0; i < 4 && slot < 4; i++) {
                    if (inf.bone[i] < 0 || inf.bone[i] == childBone[0] || inf.bone[i] == childBone[1]) continue;
                    float share = proximalW * (inf.weight[i] / origProxTotal);
                    if (share > 1e-4f) { out.bone[slot] = inf.bone[i]; out.weight[slot] = share; slot++; any = true; }
                }
            }
            if (!any && proximalW > 1e-4f && slot < 4) {
                out.bone[slot] = parentBone; out.weight[slot] = proximalW; slot++;
            }
            // respect zone boundary fades: blend the composed field toward the
            // original weights, or crossing out of one zone would snap the blend
            float enforce = std::min(claims[0].enforce, claims[1].enforce);
            sm.skin.perVert[v] = mergeInfluences(inf, out, enforce);
        }
    }
    sm.skin.normalize();
}

// default junction set for the biped
inline std::vector<JunctionSpec> bipedJunctions(const Skeleton& sk, const Proportions& pr) {
    const float H = pr.height;
    std::vector<JunctionSpec> out;
    for (const char* s : {"L", "R"}) {
        out.push_back({sk.find(std::string("upperarm.") + s), sk.find(std::string("clavicle.") + s), H * 0.09f});
        out.push_back({sk.find(std::string("thigh.") + s), sk.find("pelvis"), H * 0.10f});
    }
    return out;
}

} // namespace rz
