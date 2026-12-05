// m3_ik_test — verify IK solving and LBS-vs-DQS skinning quality in extreme poses.
#include "../src/meshgen.h"
#include "../src/ik.h"
#include "../src/render.h"
#include <cstdio>
#include <sys/stat.h>

using namespace rz;

int main() {
    mkdir("out", 0755);
    Proportions pr;
    Skeleton sk = buildBiped(pr);
    SkinnedMesh sm = generateBaselineHumanoid(sk, pr);

    // pose: left hand reaches forward-down target, right knee bent deep, slight crouch
    Pose pose = Pose::rest(sk);
    pose.rootPos = {0, -0.15f, 0};  // crouch

    int uarmL = sk.find("upperarm.L"), farmL = sk.find("forearm.L"), handL = sk.find("handend.L");
    int thighR = sk.find("thigh.R"), shinR = sk.find("shin.R"), footR = sk.find("foot.R");

    bool okArm = solveCCD(sk, pose, {uarmL, farmL}, handL, {0.35f, 0.9f, 0.55f});
    bool okLeg = solveFABRIK(sk, pose, {thighR, shinR, footR}, {-0.15f, 0.35f, 0.4f});
    printf("arm reach: %s, leg reach: %s\n", okArm ? "ok" : "FAIL", okLeg ? "ok" : "FAIL");

    SkinContext ctx = makeSkinContext(sk, pose);

    Framebuffer fb(640, 640);
    // front view LBS vs DQS side by side rendered separately
    for (int mode = 0; mode < 2; mode++) {
        fb.clear(24, 26, 30);
        Camera cam = Camera::orbit({0, pr.height * 0.45f, 0}, pr.height * 1.8f, 25.0f, 6.0f, 1.0f);
        Renderer r(fb, cam);
        r.drawGround();
        Mesh posed;
        if (mode == 0) skinLBS(sm, ctx, posed); else skinDQS(sm, ctx, posed);
        computeNormals(posed);
        r.drawMesh(posed, {0.82f, 0.65f, 0.5f});
        r.drawBoneChain(sk, ctx.world);
        fb.savePPM(mode == 0 ? "out/m3_lbs.ppm" : "out/m3_dqs.ppm");
    }

    // closeup of the bent knee (DQS)
    {
        fb.clear(24, 26, 30);
        std::vector<Transform> world;
        forwardKinematics(sk, pose, world);
        Vec3 knee = world[shinR].pos;
        Camera cam = Camera::orbit(knee, 0.55f, 40.0f, 4.0f, 1.0f);
        Renderer r(fb, cam);
        Mesh posed;
        skinDQS(sm, ctx, posed);
        computeNormals(posed);
        r.drawMesh(posed, {0.82f, 0.65f, 0.5f});
        fb.savePPM("out/m3_knee_closeup.ppm");
    }
    // closeup elbow LBS vs DQS
    for (int mode = 0; mode < 2; mode++) {
        fb.clear(24, 26, 30);
        std::vector<Transform> world;
        forwardKinematics(sk, pose, world);
        Vec3 elbow = world[farmL].pos;
        Camera cam = Camera::orbit(elbow, 0.5f, -30.0f, 10.0f, 1.0f);
        Renderer r(fb, cam);
        Mesh posed;
        if (mode == 0) skinLBS(sm, ctx, posed); else skinDQS(sm, ctx, posed);
        computeNormals(posed);
        r.drawMesh(posed, {0.82f, 0.65f, 0.5f});
        char p[64]; snprintf(p, sizeof p, "out/m3_elbow_%s.ppm", mode == 0 ? "lbs" : "dqs");
        fb.savePPM(p);
    }
    printf("M3 frames written\n");
    return 0;
}
