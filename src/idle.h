// idle.h — M6: procedural idle and upper-body life. Layered like locomotion:
// breathing + weight shifts + look-at + reach, all perturbated.
#pragma once
#include "rig.h"

namespace rz {

struct IdleState {
    float time = 0;
    Vec3 lookTarget{0, 1.4f, 2.0f};
    float nextLookShift = 2.0f;
    float weightShiftPhase = 0;
};

// standing idle: breathing, weight shifts, sway, head look-at.
// Modifies pose in place; assumes feet stay planted (legs solved with IK to fixed plants).
inline void applyIdle(const Skeleton& sk, Pose& pose, IdleState& st, float dt,
                      float hipY, float hipHW, int seed = 0) {
    st.time += dt;
    float t = st.time;

    // ---- breathing: chest pitch + subtle scale-illusion via spine extension, period ~4s
    float breath = std::sin(t * TAU / 4.0f) * 0.5f + 0.5f;   // 0..1
    float breathNoise = noise1(t * 0.23f + seed * 3.1f) * 0.15f;
    int chest = sk.find("chest"), spine1 = sk.find("spine1");
    int neck = sk.find("neck"), head = sk.find("head");
    // inhale: chest expands forward/up slightly
    Quat chestPitch = Quat::axisAngle({1, 0, 0}, (breath - 0.5f) * 0.035f + breathNoise * 0.01f);
    pose.local[chest] = (chestPitch * pose.local[chest]).normalized();

    // ---- weight shift: slow lateral oscillation, hips move x, torso counter-leans
    float shiftPeriod = 6.0f + noise1(t * 0.11f + seed) * 2.0f;
    st.weightShiftPhase += dt / shiftPeriod;
    float shift = std::sin(st.weightShiftPhase * TAU) * 0.02f;
    float swayNoise = noise1(t * 0.4f + seed * 7.7f) * 0.008f;
    pose.rootPos.x = shift + swayNoise;
    // torso counter-roll so the head stays roughly over the support center
    Quat counterRoll = Quat::axisAngle({0, 0, 1}, -(shift + swayNoise) * 1.5f);
    pose.local[spine1] = (counterRoll * pose.local[spine1]).normalized();

    // small constant sway noise on top — the "never perfectly still" layer
    float swayX = noise1(t * 0.5f + 31.0f + seed) * 0.006f;
    float swayZ = noise1(t * 0.45f + 47.0f + seed) * 0.006f;
    pose.rootPos.x += swayX;
    pose.rootPos.z += swayZ;

    // legs: IK to fixed planted feet so the body sway reads as weight shifting
    int thighL = sk.find("thigh.L"), shinL = sk.find("shin.L"), footL = sk.find("foot.L");
    int thighR = sk.find("thigh.R"), shinR = sk.find("shin.R"), footR = sk.find("foot.R");
    Vec3 plantL{hipHW, hipY * 0.087f, 0}, plantR{-hipHW, hipY * 0.087f, 0};  // ankle at rest ankle height (ankleH/legLen ratio)
    solveTwoBone(sk, pose, thighL, shinL, footL, plantL, plantL + Vec3{0.3f, 0, 1.0f});
    solveTwoBone(sk, pose, thighR, shinR, footR, plantR, plantR + Vec3{-0.3f, 0, 1.0f});
    solveFootFlat(sk, pose, footL);
    solveFootFlat(sk, pose, footR);

    // ---- look-at: target wanders occasionally; head + neck share the rotation
    if (t > st.nextLookShift) {
        st.nextLookShift = t + 1.5f + noise1(t * 3.3f + seed) * 1.5f + 1.5f;
        float az = noise1(t * 1.9f + seed * 11.0f) * 0.9f;
        float el = noise1(t * 2.3f + seed * 13.0f) * 0.3f;
        st.lookTarget = {std::sin(az) * 2.0f, hipY * 0.9f + el, std::cos(az) * 2.0f + 1.0f};
    }
    solveLookAt(sk, pose, neck, st.lookTarget, {0, 0, 1}, 0.4f);
    solveLookAt(sk, pose, head, st.lookTarget, {0, 0, 1}, 0.5f);

    // ---- arms: relaxed at sides with micro-sway following breathing
    int uarmL = sk.find("upperarm.L"), uarmR = sk.find("upperarm.R");
    int farmL = sk.find("forearm.L"), farmR = sk.find("forearm.R");
    float armSwayL = noise1(t * 0.6f + 5.0f + seed) * 0.03f;
    float armSwayR = noise1(t * 0.6f + 15.0f + seed) * 0.03f;
    Quat downL = Quat::axisAngle({0, 0, 1}, rad(-72.0f) + armSwayL);
    Quat downR = Quat::axisAngle({0, 0, 1}, rad(72.0f) + armSwayR);
    // slight outward rotation so arms clear the torso
    Quat outL = Quat::axisAngle({0, 1, 0}, rad(-6.0f));
    Quat outR = Quat::axisAngle({0, 1, 0}, rad(6.0f));
    pose.local[uarmL] = (downL * outL).normalized();
    pose.local[uarmR] = (downR * outR).normalized();
    pose.local[farmL] = Quat::axisAngle({0, 1, 0}, rad(-12.0f));
    pose.local[farmR] = Quat::axisAngle({0, 1, 0}, rad(12.0f));
}

// reach for a moving target with one hand — constraint composition demo:
// arm IK after idle pose, so the reach reads as deliberate upper-body motion.
inline void applyReach(const Skeleton& sk, Pose& pose, const Vec3& target, bool leftArm) {
    int uarm = sk.find(leftArm ? "upperarm.L" : "upperarm.R");
    int farm = sk.find(leftArm ? "forearm.L" : "forearm.R");
    int hend = sk.find(leftArm ? "handend.L" : "handend.R");
    solveCCD(sk, pose, {uarm, farm}, hend, target, 24, 0.005f);
}

} // namespace rz
