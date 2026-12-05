// ik.h — CCD and FABRIK solvers operating directly on poses.
#pragma once
#include "skeleton.h"

namespace rz {

// rotate joint `j` (and thus its subtree) by world-space rotation qWorld,
// folding it into the joint's local rotation
inline void applyWorldRotation(const Skeleton& sk, Pose& pose, const std::vector<Transform>& world,
                               int j, const Quat& qWorld) {
    int parent = sk.joints[j].parent;
    Quat parentWorldRot = parent >= 0 ? world[parent].rot : Quat::identity();
    Quat inv = parentWorldRot.conjugate();
    Quat localDelta = inv * qWorld * parentWorldRot;
    pose.local[j] = (localDelta * pose.local[j]).normalized();
}

// CCD IK: rotate joints in chain (ordered root->end) so the end effector reaches target.
// endEffector is a joint index (typically the leaf after the last chain joint).
inline bool solveCCD(const Skeleton& sk, Pose& pose, const std::vector<int>& chain,
                     int endEffector, const Vec3& target, int iterations = 20, float tol = 0.001f) {
    std::vector<Transform> world;
    for (int iter = 0; iter < iterations; iter++) {
        forwardKinematics(sk, pose, world);
        Vec3 endPos = world[endEffector].pos;
        if ((target - endPos).len() < tol) return true;

        bool any = false;
        for (int c = (int)chain.size() - 1; c >= 0; c--) {
            int j = chain[c];
            Vec3 jointPos = world[j].pos;
            Vec3 toEnd = endPos - jointPos;
            Vec3 toTarget = target - jointPos;
            if (toEnd.len() < 1e-6f || toTarget.len() < 1e-6f) continue;
            float angle = std::acos(clampf(toEnd.normalized().dot(toTarget.normalized()), -1, 1));
            if (angle < 1e-4f) continue;
            // clamp per-iteration rotation for stability
            float maxStep = rad(30.0f);
            Quat delta = Quat::fromTo(toEnd, toTarget);
            if (angle > maxStep) delta = Quat::nlerp(Quat::identity(), delta, maxStep / angle);

            applyWorldRotation(sk, pose, world, j, delta);
            forwardKinematics(sk, pose, world);
            endPos = world[endEffector].pos;
            any = true;
        }
        if (!any) return false;
    }
    forwardKinematics(sk, pose, world);
    return (target - world[endEffector].pos).len() < tol * 4.0f;
}

// FABRIK: positions pass, then convert to rotations. chain root->end inclusive;
// endEffector position is the last joint's position itself (or leaf offset).
// Returns positions; caller converts. Here we implement full pose conversion.
inline bool solveFABRIK(const Skeleton& sk, Pose& pose, const std::vector<int>& chain,
                        const Vec3& target, int iterations = 12, float tol = 0.001f) {
    // gather rest bone lengths
    int n = (int)chain.size();
    std::vector<Transform> world;
    forwardKinematics(sk, pose, world);

    std::vector<Vec3> pos(n);
    std::vector<float> len(n - 1);
    for (int i = 0; i < n; i++) pos[i] = world[chain[i]].pos;
    for (int i = 0; i + 1 < n; i++) len[i] = (pos[i + 1] - pos[i]).len();

    Vec3 rootPos = pos[0];
    float totalLen = 0;
    for (float l : len) totalLen += l;

    if ((target - rootPos).len() >= totalLen) {
        // fully stretched toward target
        Vec3 dir = (target - rootPos).normalized();
        pos[0] = rootPos;
        for (int i = 1; i < n; i++) pos[i] = pos[i - 1] + dir * len[i - 1];
    } else {
        for (int iter = 0; iter < iterations; iter++) {
            // backward pass: end at target
            pos[n - 1] = target;
            for (int i = n - 2; i >= 0; i--) {
                Vec3 dir = (pos[i] - pos[i + 1]).normalized();
                pos[i] = pos[i + 1] + dir * len[i];
            }
            // forward pass: root at origin
            pos[0] = rootPos;
            for (int i = 1; i < n; i++) {
                Vec3 dir = (pos[i] - pos[i - 1]).normalized();
                pos[i] = pos[i - 1] + dir * len[i - 1];
            }
            if ((pos[n - 1] - target).len() < tol) break;
        }
    }

    // convert positions to rotations: for each chain joint, rotate so its child
    // direction matches the solved direction
    forwardKinematics(sk, pose, world);
    for (int i = 0; i + 1 < n; i++) {
        int j = chain[i];
        forwardKinematics(sk, pose, world);
        Vec3 curChild = world[chain[i + 1]].pos;
        Vec3 curDir = curChild - world[j].pos;
        Vec3 wantDir = pos[i + 1] - pos[i];
        if (curDir.len() < 1e-6f || wantDir.len() < 1e-6f) continue;
        Quat delta = Quat::fromTo(curDir, wantDir);
        applyWorldRotation(sk, pose, world, j, delta);
    }
    forwardKinematics(sk, pose, world);
    return (target - world[chain[n - 1]].pos).len() < tol * 4.0f;
}

} // namespace rz
