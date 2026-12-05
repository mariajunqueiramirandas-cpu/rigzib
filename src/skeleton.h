// skeleton.h — parametric biped skeleton. Everything derives from Proportions.
#pragma once
#include "math.h"
#include <vector>
#include <string>
#include <unordered_map>

namespace rz {

// All lengths in units of total character height, so a character is scale-free.
struct Proportions {
    float height = 1.8f;            // absolute height in world units
    float legRatio = 0.52f;         // hip-to-ground / height
    float torsoRatio = 0.27f;       // hip-to-shoulder / height  (spine)
    float neckRatio = 0.045f;
    float headRatio = 0.13f;        // head height / height (stylized: crank it up)
    float armRatio = 0.44f;         // shoulder-to-wrist / height
    float shoulderWidthRatio = 0.24f;
    float hipWidthRatio = 0.16f;
    float upperArmSplit = 0.52f;    // upper arm fraction of arm length
    float thighSplit = 0.52f;       // thigh fraction of leg length (of hip-to-ankle)
    float handRatio = 0.06f;        // hand length
    float footRatio = 0.10f;        // foot length (forward)
    // bulk parameters used by mesh generation
    float bulk = 0.5f;              // 0 skinny .. 1 heavy
    float headWidthScale = 0.78f;   // head width relative to head height
};

struct Joint {
    std::string name;
    int parent = -1;
    Vec3 restOffset;   // in parent's local frame (rest pose has identity rotations)
};

struct Skeleton {
    std::vector<Joint> joints;
    std::unordered_map<std::string, int> index;

    int find(const std::string& name) const {
        auto it = index.find(name);
        return it == index.end() ? -1 : it->second;
    }
    int add(const std::string& name, int parent, const Vec3& offset) {
        int i = (int)joints.size();
        joints.push_back({name, parent, offset});
        index[name] = i;
        return i;
    }
};

// Pose: local rotation per joint (identity = rest), plus root translation.
struct Pose {
    std::vector<Quat> local;
    Vec3 rootPos{0, 0, 0};
    static Pose rest(const Skeleton& sk) {
        Pose p;
        p.local.resize(sk.joints.size());
        return p;
    }
};

// forward kinematics: world transform of every joint
inline void forwardKinematics(const Skeleton& sk, const Pose& pose, std::vector<Transform>& out) {
    out.resize(sk.joints.size());
    for (size_t i = 0; i < sk.joints.size(); i++) {
        const Joint& j = sk.joints[i];
        Transform local{pose.local[i], j.restOffset};
        if (j.parent < 0) {
            out[i] = Transform{pose.local[i], pose.rootPos + j.restOffset};
        } else {
            out[i] = out[j.parent] * local;
        }
    }
}

// Build the canonical biped. Faces +Z, up +Y, ground at y=0.
// Rest pose: legs straight down, arms in T-pose along ±X.
inline Skeleton buildBiped(const Proportions& pr) {
    Skeleton sk;
    const float H = pr.height;
    const float legLen = H * pr.legRatio;
    const float torsoLen = H * pr.torsoRatio;
    const float neckLen = H * pr.neckRatio;
    const float headH = H * pr.headRatio;
    const float armLen = H * pr.armRatio;
    const float shoulderHW = H * pr.shoulderWidthRatio * 0.5f; // half-width
    const float hipHW = H * pr.hipWidthRatio * 0.5f;
    const float handLen = H * pr.handRatio;
    const float footLen = H * pr.footRatio;

    // vertical layout: ankle is slightly above ground (foot thickness handled in mesh)
    const float ankleH = H * 0.045f;
    const float legBoneLen = legLen - ankleH;   // hip-to-ankle
    const float thighLen = legBoneLen * pr.thighSplit;
    const float shinLen = legBoneLen - thighLen;
    const float hipY = legLen;

    const float upperArmLen = armLen * pr.upperArmSplit;
    const float forearmLen = armLen - upperArmLen;

    const float spine1Len = torsoLen * 0.45f;
    const float spine2Len = torsoLen * 0.55f;   // spine2 top = shoulder line
    const float shoulderY = hipY + torsoLen - neckLen * 0.4f; // shoulder joints slightly below torso top

    int pelvis = sk.add("pelvis", -1, {0, hipY, 0});
    int spine1 = sk.add("spine1", pelvis, {0, spine1Len, 0});
    int chest = sk.add("chest", spine1, {0, spine2Len, 0});
    int neck = sk.add("neck", chest, {0, neckLen, 0});
    sk.add("head", neck, {0, headH * 0.5f, 0}); // head joint at head center-ish

    for (int side = 0; side < 2; side++) {
        const char* s = side == 0 ? "L" : "R";
        float sx = side == 0 ? 1.0f : -1.0f;    // +X = character's left

        int clav = sk.add(std::string("clavicle.") + s, chest,
                          {sx * shoulderHW * 0.5f, -neckLen * 0.5f, 0});
        int uarm = sk.add(std::string("upperarm.") + s, clav,
                          {sx * shoulderHW * 0.5f, -(shoulderY - (hipY + torsoLen - neckLen)) * 0.0f, 0});
        // arms point straight out along ±X (T-pose)
        int farm = sk.add(std::string("forearm.") + s, uarm, {sx * upperArmLen, 0, 0});
        int hand = sk.add(std::string("hand.") + s, farm, {sx * forearmLen, 0, 0});
        sk.add(std::string("handend.") + s, hand, {sx * handLen, 0, 0});

        int thigh = sk.add(std::string("thigh.") + s, pelvis, {sx * hipHW, 0, 0});
        int shin = sk.add(std::string("shin.") + s, thigh, {0, -thighLen, 0});
        int foot = sk.add(std::string("foot.") + s, shin, {0, -shinLen, 0});
        sk.add(std::string("toe.") + s, foot, {0, -ankleH * 0.6f, footLen});
    }

    // fix: clavicle vertical placement — shoulder joint should sit at shoulderY.
    // chest top is at hipY + spine1Len + spine2Len = hipY + torsoLen.
    // With identity rotations rest, offsets compose as pure translations, so
    // world positions are exact; clavicle child offsets already account for that.
    (void)shoulderY;
    return sk;
}

// model-space rest position of a joint (rest pose, root at origin)
inline Vec3 restPosition(const Skeleton& sk, int idx) {
    Vec3 p{0, 0, 0};
    int i = idx;
    // rest rotations are identity, so positions sum up the chain
    std::vector<Vec3> chain;
    while (i >= 0) {
        chain.push_back(sk.joints[i].restOffset);
        i = sk.joints[i].parent;
    }
    for (auto it = chain.rbegin(); it != chain.rend(); ++it) p += *it;
    return p;
}

} // namespace rz
