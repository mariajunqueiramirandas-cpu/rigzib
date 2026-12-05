// anim.h — procedural locomotion: event-driven footstep state machine +
// layered motion (base gait, perturbation, IK correction, secondary motion).
#pragma once
#include "rig.h"

namespace rz {

struct GaitParams {
    float speed = 1.1f;          // m/s forward
    float strideLen = 0.62f;     // per-step distance
    float stepHeight = 0.10f;    // swing foot lift
    float swingTimeScale = 1.0f;
    float bobAmp = 0.028f;       // vertical pelvis oscillation
    float swayAmp = 0.030f;      // lateral weight shift
    float leanFwd = 0.06f;       // forward lean radians per (m/s)
    float armSwingAmp = 0.45f;   // radians
    float noiseAmp = 1.0f;       // master perturbation scale, 0 = robotic
    int noiseSeed = 7;
};

// per-leg step state
struct LegStep {
    Vec3 plant{0, 0, 0};       // world plant position while in stance
    Vec3 swingFrom{0, 0, 0};
    Vec3 swingTo{0, 0, 0};
    float swingT = 1.0f;       // 1 => stance
    bool stepping = false;
};

struct GaitState {
    Vec3 bodyPos{0, 0, 0};     // x/z of pelvis reference; forward is +Z
    float dist = 0;            // distance traveled
    LegStep left, right;
    bool initialized = false;
    float time = 0;
};

struct GaitResult {
    Vec3 footTargetL, footTargetR;
    Vec3 poleL, poleR;
    Vec3 pelvisPos;            // world position for root
    float pelvisDrop;          // vertical bob offset (negative = crouch)
    float lateralSway;         // x offset toward stance foot
    float torsoYaw;            // counter-rotation for spine
    float armSwingL, armSwingR; // radians forward/back
    float torsoPitch;
    float ankleH = 0.08f;      // ankle joint height above ground (from skeleton build)
    float legBoneLen = 0.85f;  // hip-to-ankle bone length, for crouch math
    float strideLen = 0.6f;
};

struct Gait {
    GaitParams params;
    GaitState state;

    // evaluate one timestep. hipHalfWidth: lateral foot spacing.
    GaitResult update(float dt, float hipHalfWidth, float ankleHeight, float legBoneLen = 0.85f) {
        GaitParams& gp = params;
        GaitState& st = state;
        st.time += dt;

        if (!st.initialized) {
            // staggered start: feet already offset, so the first step triggers early
            st.left.plant = {hipHalfWidth * 0.72f, 0, params.strideLen * 0.2f};
            st.right.plant = {-hipHalfWidth * 0.72f, 0, -params.strideLen * 0.2f};
            st.initialized = true;
        }

        st.bodyPos.z += gp.speed * dt;
        st.dist += gp.speed * dt;

        float swingDur = (gp.strideLen / gp.speed) * 0.5f * gp.swingTimeScale;

        // per-leg logic: trigger swing when the foot trails too far behind the body
        // and the other foot is in stance
        float footSpacing = hipHalfWidth * 0.72f;  // feet track nearer the centerline than hip width
        auto updateLeg = [&](LegStep& leg, LegStep& other, float sideSign, float phaseOffset) {
            bool otherStance = other.swingT >= 1.0f;
            if (leg.swingT >= 1.0f) {
                float trail = st.bodyPos.z - leg.plant.z;
                if (trail > gp.strideLen * 0.5f && otherStance) {
                    float noiseLen = noise1(st.time * 0.9f + phaseOffset * 7.3f) * 0.05f * gp.noiseAmp;
                    float noiseLat = noise1(st.time * 0.7f + phaseOffset * 13.7f) * 0.02f * gp.noiseAmp;
                    // begin swing; footfall lands ahead of the body on the step lattice
                    leg.swingFrom = leg.plant;
                    leg.swingTo = {sideSign * footSpacing + noiseLat, 0,
                                   st.bodyPos.z + gp.strideLen * 0.55f + noiseLen};
                    leg.swingT = 0.0f;
                    leg.stepping = true;
                }
            }
            if (leg.swingT < 1.0f) {
                float noiseT = 1.0f + noise1(st.time * 1.1f + phaseOffset * 3.1f) * 0.1f * gp.noiseAmp;
                leg.swingT += dt / (swingDur * noiseT);
                if (leg.swingT >= 1.0f) {
                    leg.swingT = 1.0f;
                    leg.plant = leg.swingTo;
                    leg.stepping = false;
                }
            }
        };
        updateLeg(st.left, st.right, 1.0f, 0.0f);
        updateLeg(st.right, st.left, -1.0f, 1.0f);

        // foot world targets
        auto footPos = [&](LegStep& leg, float phaseOffset) {
            if (leg.swingT >= 1.0f) return leg.plant;
            float t = leg.swingT;
            // ease horizontal, parabolic vertical lift
            float te = t * t * (3 - 2 * t);
            Vec3 p = Vec3::lerp(leg.swingFrom, leg.swingTo, te);
            float liftNoise = noise1(st.time * 1.3f + phaseOffset * 5.9f) * 0.02f * gp.noiseAmp;
            p.y = std::sin(t * PI) * (gp.stepHeight + liftNoise);
            return p;
        };

        GaitResult res;
        res.footTargetL = footPos(st.left, 0.0f);
        res.footTargetR = footPos(st.right, 1.0f);

        // pelvis vertical: lowest at double support, highest mid single-support.
        // use continuous phase approximation from distance
        float cyc = st.dist / gp.strideLen * PI;   // half-cycle per stride
        float bobNoise = noise1(st.time * 1.7f) * 0.008f * gp.noiseAmp;
        res.pelvisDrop = -gp.bobAmp * (0.5f - 0.5f * std::cos(2 * cyc)) + bobNoise;

        // lateral sway toward the stance foot
        float swayNoise = noise1(st.time * 0.8f + 3.0f) * 0.01f * gp.noiseAmp;
        res.lateralSway = -std::sin(cyc) * gp.swayAmp + swayNoise;

        // torso yaw counter-rotation: pelvis rotates with stepping, torso resists
        res.torsoYaw = std::sin(cyc) * 0.08f;
        res.torsoPitch = gp.leanFwd * gp.speed;

        // arm swing opposite to same-side leg. left leg forward when sin(cyc) > 0
        float armNoiseL = noise1(st.time * 1.2f + 9.0f) * 0.05f * gp.noiseAmp;
        float armNoiseR = noise1(st.time * 1.2f + 17.0f) * 0.05f * gp.noiseAmp;
        res.armSwingL = -std::sin(cyc) * gp.armSwingAmp + armNoiseL;
        res.armSwingR = std::sin(cyc) * gp.armSwingAmp + armNoiseR;

        // pelvis position: follows body z, sway in x
        res.pelvisPos = {st.bodyPos.x + res.lateralSway, 0, st.bodyPos.z};

        // knee poles: forward and slightly outward
        res.poleL = res.pelvisPos + Vec3{hipHalfWidth * 1.5f, 0, 1.0f};
        res.poleR = res.pelvisPos + Vec3{-hipHalfWidth * 1.5f, 0, 1.0f};
        res.ankleH = ankleHeight;
        res.legBoneLen = legBoneLen;
        res.strideLen = gp.strideLen;

        return res;
    }
};

// apply a gait frame to a biped pose. hipY is the rest pelvis height.
inline void applyGait(const Skeleton& sk, Pose& pose, const GaitResult& g, float restHipY) {
    // sustained crouch: with feet strideLen apart, the hip-to-ankle diagonal
    // exceeds the leg length unless the pelvis lowers. v = sqrt(L^2 - h^2).
    float halfStride = g.strideLen * 0.5f;
    float v = std::sqrt(std::max(g.legBoneLen * g.legBoneLen - halfStride * halfStride, 0.01f));
    float crouch = g.legBoneLen - v;   // how much below rest hip height the pelvis must sit
    pose.rootPos = {g.pelvisPos.x, g.pelvisDrop - crouch, g.pelvisPos.z};  // rootPos is a delta: rest pose already places the pelvis at hip height
    (void)restHipY;

    int thighL = sk.find("thigh.L"), shinL = sk.find("shin.L"), footL = sk.find("foot.L");
    int thighR = sk.find("thigh.R"), shinR = sk.find("shin.R"), footR = sk.find("foot.R");

    // legs first (they determine balance)
    solveTwoBone(sk, pose, thighL, shinL, footL, g.footTargetL + Vec3{0, g.ankleH, 0}, g.poleL);
    solveTwoBone(sk, pose, thighR, shinR, footR, g.footTargetR + Vec3{0, g.ankleH, 0}, g.poleR);
    solveFootFlat(sk, pose, footL);
    solveFootFlat(sk, pose, footR);

    // torso pitch lean + slight yaw counter-rotation on spine
    int spine1 = sk.find("spine1"), chest = sk.find("chest");
    Quat lean = Quat::axisAngle({1, 0, 0}, g.torsoPitch);
    Quat yaw = Quat::axisAngle({0, 1, 0}, g.torsoYaw);
    pose.local[spine1] = (lean * yaw * pose.local[spine1]).normalized();
    pose.local[chest] = (lean * pose.local[chest]).normalized();

    // arms swing in the sagittal plane (X axis rotation), opposite phases
    int uarmL = sk.find("upperarm.L"), uarmR = sk.find("upperarm.R");
    int farmL = sk.find("forearm.L"), farmR = sk.find("forearm.R");
    // rest arms point along ±X; rotating around Z brings them down, around the
    // shoulder's forward axis swings them. First bring arms down to a natural
    // carrying angle, then swing.
    Quat downL = Quat::axisAngle({0, 0, 1}, rad(-70.0f));
    Quat downR = Quat::axisAngle({0, 0, 1}, rad(70.0f));
    Quat swingL = Quat::axisAngle({0, 0, 1}, g.armSwingL * 0.6f);
    Quat swingR = Quat::axisAngle({0, 0, 1}, g.armSwingR * 0.6f);
    pose.local[uarmL] = (swingL * downL).normalized();
    pose.local[uarmR] = (swingR * downR).normalized();
    // slight constant elbow flexion + swing-following bend
    pose.local[farmL] = Quat::axisAngle({0, 1, 0}, rad(-14.0f) + std::max(0.0f, -g.armSwingL) * 0.4f);
    pose.local[farmR] = Quat::axisAngle({0, 1, 0}, rad(14.0f) - std::max(0.0f, -g.armSwingR) * 0.4f);
}

} // namespace rz
