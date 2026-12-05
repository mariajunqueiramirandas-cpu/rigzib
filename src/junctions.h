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

// recompute weights inside every junction zone as a pure function of position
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
        // child bone = the joint's first child in the skeleton (limb direction)
        for (size_t i = 0; i < sk.joints.size(); i++)
            if (sk.joints[i].parent == s.joint) { child = (int)i; break; }
        if (child < 0) continue;
        z.childDir = (restPosition(sk, child) - z.pos).normalized();
        int par = s.parentBone;
        z.parentDir = (restPosition(sk, par) - z.pos).normalized();
        z.joint = s.joint;
        z.parent = par;
        z.R = s.radius;
        zones.push_back(z);
    }

    for (size_t v = 0; v < sm.mesh.verts.size(); v++) {
        for (const auto& z : zones) {
            Vec3 p = sm.mesh.verts[v];
            if ((p - z.pos).len() > z.R * 1.3f) continue;  // junction zone only
            // is this vertex influenced by the joint or its parent bone at all?
            auto& inf = sm.skin.perVert[v];
            bool relevant = false;
            for (int i = 0; i < 4; i++)
                if (inf.bone[i] == z.joint || inf.bone[i] == z.parent) relevant = true;
            if (!relevant) continue;

            float wChild = coherentWeight(p, z.pos, z.childDir, z.parentDir, z.R);
            float enforce = 1.0f;
            // existing child fraction
            float curChild = 0, curParent = 0, otherW = 0;
            int otherBone[4] = {-1, -1, -1, -1};
            float otherWt[4] = {0, 0, 0, 0};
            int nOther = 0;
            for (int i = 0; i < 4; i++) {
                if (inf.bone[i] == z.joint) curChild += inf.weight[i];
                else if (inf.bone[i] == z.parent) curParent += inf.weight[i];
                else if (inf.bone[i] >= 0) {
                    otherW += inf.weight[i];
                    if (nOther < 4) { otherBone[nOther] = inf.bone[i]; otherWt[nOther] = inf.weight[i]; nOther++; }
                }
            }
            float pairTotal = curChild + curParent;
            float wantChild = pairTotal * wChild;
            float wantParent = pairTotal * (1.0f - wChild);
            float newChild = lerpf(curChild, wantChild, enforce);
            float newParent = lerpf(curParent, wantParent, enforce);

            // rewrite influences
            inf = SkinWeights::Influences{};
            int slot = 0;
            if (newChild > 1e-4f) { inf.bone[slot] = z.joint; inf.weight[slot] = newChild; slot++; }
            if (newParent > 1e-4f) { inf.bone[slot] = z.parent; inf.weight[slot] = newParent; slot++; }
            for (int k = 0; k < nOther && slot < 4; k++, slot++) {
                inf.bone[slot] = otherBone[k];
                inf.weight[slot] = otherWt[k];
            }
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
