// rig.h — constraint layer: analytic two-bone IK with pole vectors,
// look-at, foot orientation. Composition order is the caller's choice.
#pragma once
#include "ik.h"

namespace rz {

// analytic two-bone IK: joints a-b-c (e.g. thigh-shin-foot), moves c toward
// target, bending the intermediate joint toward the pole position.
inline bool solveTwoBone(const Skeleton& sk, Pose& pose, int ja, int jb, int jc,
                         const Vec3& target, const Vec3& pole) {
    std::vector<Transform> world;
    forwardKinematics(sk, pose, world);

    Vec3 a = world[ja].pos;
    float lab = (world[jb].pos - a).len();
    float lbc = (world[jc].pos - world[jb].pos).len();
    float maxReach = lab + lbc - 1e-4f;
    float minReach = std::abs(lab - lbc) + 1e-4f;

    Vec3 at = target - a;
    float acLen = clampf(at.len(), minReach, maxReach);
    Vec3 atDir = at.normalized();
    if (at.len() < 1e-6f) return false;

    // step 1: rotate joint A so the chain points at the target
    forwardKinematics(sk, pose, world);
    Vec3 cNow = world[jc].pos;
    Quat q1 = Quat::fromTo(cNow - a, atDir * acLen);
    applyWorldRotation(sk, pose, world, ja, q1);

    // step 2: rotate joint A around the a->target axis to bring the middle
    // joint into the pole plane
    forwardKinematics(sk, pose, world);
    Vec3 b = world[jb].pos;
    Vec3 axis = atDir;
    Vec3 bPerp = (b - a) - axis * (b - a).dot(axis);
    Vec3 polePerp = (pole - a) - axis * (pole - a).dot(axis);
    if (bPerp.len() > 1e-5f && polePerp.len() > 1e-5f) {
        Quat q2 = Quat::fromTo(bPerp.normalized(), polePerp.normalized());
        applyWorldRotation(sk, pose, world, ja, q2);
    }

    // step 3: bend/straighten joint B so the end lands exactly.
    forwardKinematics(sk, pose, world);
    b = world[jb].pos;
    Vec3 c = world[jc].pos;
    a = world[ja].pos;
    // angle at B from law of cosines, opposite side ac
    float cosB = clampf((lab * lab + lbc * lbc - acLen * acLen) / (2 * lab * lbc), -1.0f, 1.0f);
    float wantAngle = std::acos(cosB);          // interior angle at B
    Vec3 ba = (a - b).normalized();
    Vec3 bc = (c - b).normalized();
    float curAngle = std::acos(clampf(ba.dot(bc), -1.0f, 1.0f));
    float diff = wantAngle - curAngle;
    if (std::abs(diff) > 1e-4f) {
        // hinge axis perpendicular to the leg plane. The correct rotation sign
        // depends on the current chain configuration, so test both and keep
        // whichever lands the end effector closer to the target.
        Vec3 hinge = (c - b).cross(b - a);
        if (hinge.len() < 1e-6f) hinge = (pole - b).cross(b - a);
        hinge = hinge.normalized();

        Pose posePlus = pose, poseMinus = pose;
        applyWorldRotation(sk, posePlus, world, jb, Quat::axisAngle(hinge, diff));
        applyWorldRotation(sk, poseMinus, world, jb, Quat::axisAngle(hinge, -diff));
        std::vector<Transform> wp, wm;
        forwardKinematics(sk, posePlus, wp);
        forwardKinematics(sk, poseMinus, wm);
        float dp = (wp[jc].pos - target).len();
        float dm = (wm[jc].pos - target).len();
        pose = dp <= dm ? posePlus : poseMinus;
    }

    forwardKinematics(sk, pose, world);
    return (world[jc].pos - target).len() < 0.01f;
}

// aim a joint's local direction at a world target (look-at).
// localForward is the bone's pointing direction in its own frame (rest).
inline void solveLookAt(const Skeleton& sk, Pose& pose, int joint, const Vec3& target,
                        const Vec3& localForward = {0, 1, 0}, float weight = 1.0f) {
    std::vector<Transform> world;
    forwardKinematics(sk, pose, world);
    Vec3 jointPos = world[joint].pos;
    Vec3 curFwd = world[joint].rot.rotate(localForward);
    Vec3 wantFwd = (target - jointPos).normalized();
    Quat delta = Quat::fromTo(curFwd, wantFwd);
    if (weight < 1.0f) delta = Quat::nlerp(Quat::identity(), delta, weight);
    applyWorldRotation(sk, pose, world, joint, delta);
}

// orient foot: flatten sole to ground while keeping the leg's forward direction.
// assumes foot rest orientation is flat on ground in rest pose.
inline void solveFootFlat(const Skeleton& sk, Pose& pose, int footJoint, float groundY = 0.0f) {
    std::vector<Transform> world;
    forwardKinematics(sk, pose, world);
    // current foot down direction vs world down: rotate to align
    Vec3 curDown = world[footJoint].rot.rotate(Vec3{0, -1, 0});
    Vec3 curFwd = world[footJoint].rot.rotate(Vec3{0, 0, 1});
    // build target orientation: forward = horizontal projection of curFwd, up = world up
    Vec3 fwdFlat = (curFwd - Vec3{0, curFwd.y, 0});
    if (fwdFlat.len() < 1e-5f) return;
    fwdFlat = fwdFlat.normalized();
    Vec3 wantDown{0, -1, 0};
    // first align down, then fix forward around Y — single approximate step:
    Quat delta = Quat::fromTo(curDown, wantDown);
    applyWorldRotation(sk, pose, world, footJoint, delta);
    (void)groundY;
}

// clamp the swing angle of a joint's local rotation (simple joint limit)
inline void clampSwing(Pose& pose, int joint, float maxAngleRad) {
    Quat q = pose.local[joint].normalized();
    float angle = 2.0f * std::acos(clampf(q.w, -1.0f, 1.0f));
    if (angle > maxAngleRad && angle < PI * 1.5f) {
        float scale = maxAngleRad / angle;
        pose.local[joint] = Quat::nlerp(Quat::identity(), q, scale);
    }
}

} // namespace rz
