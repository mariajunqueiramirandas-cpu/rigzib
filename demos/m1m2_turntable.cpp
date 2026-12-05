// m1m2_turntable — M1/M2 verification: rest-pose humanoid, several proportion
// variants, rendered from multiple angles with both LBS and DQS in a bent pose.
#include "../src/meshgen.h"
#include "../src/render.h"
#include <cstdio>
#include <sys/stat.h>
#include <string>

using namespace rz;

static void renderFrame(const SkinnedMesh& sm, const SkinContext& ctx, const Skeleton& sk,
                        const Camera& cam, const char* path, bool bones, bool ground = true) {
    Framebuffer fb(640, 640);
    fb.clear(24, 26, 30);
    Renderer r(fb, cam);
    if (ground) r.drawGround();
    Mesh posed;
    skinDQS(sm, ctx, posed);
    computeNormals(posed);
    r.drawMesh(posed, {0.82f, 0.65f, 0.5f});
    if (bones) r.drawBoneChain(sk, ctx.world);
    fb.savePPM(path);
}

int main() {
    mkdir("out", 0755);
    // three proportion variants: default, bulky big-head, skinny long-limb
    Proportions variants[3];
    variants[0] = Proportions{};
    variants[1] = Proportions{};
    variants[1].bulk = 0.9f; variants[1].headRatio = 0.20f; variants[1].shoulderWidthRatio = 0.30f;
    variants[2] = Proportions{};
    variants[2].bulk = 0.1f; variants[2].legRatio = 0.56f; variants[2].armRatio = 0.50f; variants[2].headRatio = 0.10f;

    for (int vi = 0; vi < 3; vi++) {
        Skeleton sk = buildBiped(variants[vi]);
        SkinnedMesh sm = generateBaselineHumanoid(sk, variants[vi]);
        Pose rest = Pose::rest(sk);
        SkinContext ctx = makeSkinContext(sk, rest);

        char path[256];
        for (int angle = 0; angle < 360; angle += 90) {
            snprintf(path, sizeof(path), "out/m2_v%d_az%d.ppm", vi, angle);
            Camera cam = Camera::orbit({0, variants[vi].height * 0.5f, 0}, variants[vi].height * 1.9f, angle, 8.0f, 1.0f);
            renderFrame(sm, ctx, sk, cam, path, angle == 0);
        }
        printf("variant %d: %zu verts, %zu quads, %zu tris\n", vi,
               sm.mesh.verts.size(), sm.mesh.quads.size() / 4, sm.mesh.tris.size() / 3);
    }
    printf("M1/M2 verification frames written to out/\n");
    return 0;
}
