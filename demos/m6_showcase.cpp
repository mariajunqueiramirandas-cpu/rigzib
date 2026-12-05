// m6_showcase — final verification: one continuous video with turntable,
// walking (follow + side cameras), and idle/reach segments.
#include "../src/meshgen.h"
#include "../src/junctions.h"
#include "../src/anim.h"
#include "../src/idle.h"
#include "../src/render.h"
#include <cstdio>
#include <sys/stat.h>

using namespace rz;

static int g_frame = 0;
static void emit(Framebuffer& fb) {
    char path[256];
    snprintf(path, sizeof(path), "out/show/f%05d.ppm", g_frame++);
    fb.savePPM(path);
}

int main() {
    mkdir("out", 0755);
    mkdir("out/show", 0755);
    Framebuffer fb(640, 640);

    // ---------- segment 1: turntable of three proportion variants (coherent mesh)
    Proportions variants[3];
    variants[0] = Proportions{};
    variants[1] = Proportions{};
    variants[1].bulk = 0.9f; variants[1].headRatio = 0.20f; variants[1].shoulderWidthRatio = 0.30f;
    variants[2] = Proportions{};
    variants[2].bulk = 0.1f; variants[2].legRatio = 0.56f; variants[2].armRatio = 0.50f; variants[2].headRatio = 0.10f;

    for (int vi = 0; vi < 3; vi++) {
        Skeleton sk = buildBiped(variants[vi]);
        SkinnedMesh sm = generateBaselineHumanoid(sk, variants[vi]);
        applyWeightCoherence(sm, sk, bipedJunctions(sk, variants[vi]));
        Pose rest = Pose::rest(sk);
        SkinContext ctx = makeSkinContext(sk, rest);
        Mesh posed;
        skinDQS(sm, ctx, posed);
        computeNormals(posed);
        for (int f = 0; f < 40; f++) {
            float az = f * 9.0f;
            fb.clear(24, 26, 30);
            Camera cam = Camera::orbit({0, variants[vi].height * 0.5f, 0}, variants[vi].height * 2.0f, az, 6.0f, 1.0f);
            Renderer r(fb, cam);
            r.drawGround(0, 2.5f, 12);
            r.drawMesh(posed, {0.82f, 0.65f, 0.5f});
            emit(fb);
        }
    }
    printf("segment 1 done at frame %d\n", g_frame);

    // ---------- segment 2: walking
    {
        Proportions pr;
        Skeleton sk = buildBiped(pr);
        SkinnedMesh sm = generateBaselineHumanoid(sk, pr);
        applyWeightCoherence(sm, sk, bipedJunctions(sk, pr));
        float hipY = pr.height * pr.legRatio;
        float hipHW = pr.height * pr.hipWidthRatio * 0.5f;

        Gait gait;
        gait.params.speed = 1.15f;
        Pose pose = Pose::rest(sk);
        float dt = 1.0f / 30.0f;

        // follow camera
        for (int f = 0; f < 105; f++) {
            pose = Pose::rest(sk);
            GaitResult g = gait.update(dt, hipHW, pr.height * 0.045f, hipY - pr.height * 0.045f);
            applyGait(sk, pose, g, hipY);
            SkinContext ctx = makeSkinContext(sk, pose);
            Mesh posed;
            skinDQS(sm, ctx, posed);
            computeNormals(posed);
            fb.clear(24, 26, 30);
            Vec3 focus{0, hipY * 0.8f, g.pelvisPos.z + 0.4f};
            Camera cam = Camera::orbit(focus, pr.height * 1.7f, 40.0f, 7.0f, 1.0f);
            Renderer r(fb, cam);
            r.drawGround(0, 2.5f, 12, 0, g.pelvisPos.z);
            r.drawMesh(posed, {0.82f, 0.65f, 0.5f});
            emit(fb);
        }
        // reset gait, side camera (fixed) — walking past the camera
        gait = Gait();
        gait.params.speed = 1.15f;
        gait.params.noiseSeed = 3;
        for (int f = 0; f < 105; f++) {
            pose = Pose::rest(sk);
            GaitResult g = gait.update(dt, hipHW, pr.height * 0.045f, hipY - pr.height * 0.045f);
            applyGait(sk, pose, g, hipY);
            SkinContext ctx = makeSkinContext(sk, pose);
            Mesh posed;
            skinDQS(sm, ctx, posed);
            computeNormals(posed);
            fb.clear(24, 26, 30);
            // camera tracks in z but stays perpendicular: pure side view
            Vec3 focus{0, hipY * 0.8f, g.pelvisPos.z};
            Camera cam;
            cam.pos = focus + Vec3{pr.height * 1.7f, 0.1f, 0};
            cam.target = focus;
            cam.aspect = 1.0f;
            Renderer r(fb, cam);
            r.drawGround(0, 2.5f, 12, 0, g.pelvisPos.z);
            r.drawMesh(posed, {0.82f, 0.65f, 0.5f});
            emit(fb);
        }
    }
    printf("segment 2 done at frame %d\n", g_frame);

    // ---------- segment 3: idle + reach
    {
        Proportions pr;
        Skeleton sk = buildBiped(pr);
        SkinnedMesh sm = generateBaselineHumanoid(sk, pr);
        applyWeightCoherence(sm, sk, bipedJunctions(sk, pr));
        float hipY = pr.height * pr.legRatio;
        float hipHW = pr.height * pr.hipWidthRatio * 0.5f;

        IdleState idle;
        float dt = 1.0f / 30.0f;
        Pose pose;
        for (int f = 0; f < 150; f++) {
            pose = Pose::rest(sk);
            pose.rootPos = {0, 0, 0};
            applyIdle(sk, pose, idle, dt, hipY, hipHW);
            // reach for a slowly moving target with the right hand for a while
            if (f > 50 && f < 115) {
                float rt = (f - 50) / 65.0f;
                Vec3 target{std::sin(rt * PI * 1.5f) * 0.45f,
                            hipY * (0.9f + 0.35f * std::sin(rt * PI)),
                            0.55f + 0.15f * std::cos(rt * PI * 2.0f)};
                applyReach(sk, pose, target, false);
            }
            SkinContext ctx = makeSkinContext(sk, pose);
            Mesh posed;
            skinDQS(sm, ctx, posed);
            computeNormals(posed);
            fb.clear(24, 26, 30);
            Camera cam = Camera::orbit({0, hipY * 0.75f, 0}, pr.height * 1.5f, 20.0f, 4.0f, 1.0f);
            Renderer r(fb, cam);
            r.drawGround(0, 2.5f, 12);
            r.drawMesh(posed, {0.82f, 0.65f, 0.5f});
            emit(fb);
        }
    }
    printf("segment 3 done at frame %d\ntotal frames %d\n", g_frame, g_frame);
    return 0;
}
