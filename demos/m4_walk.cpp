// m4_walk — procedural locomotion verification: character walks forward,
// frames rendered from a follow camera + a fixed side camera.
#include "../src/meshgen.h"
#include "../src/anim.h"
#include "../src/render.h"
#include <cstdio>
#include <sys/stat.h>

using namespace rz;

int main() {
    mkdir("out", 0755);
    mkdir("out/walk", 0755);
    Proportions pr;
    Skeleton sk = buildBiped(pr);
    SkinnedMesh sm = generateBaselineHumanoid(sk, pr);

    float hipY = pr.height * pr.legRatio;
    float hipHW = pr.height * pr.hipWidthRatio * 0.5f;

    Gait gait;
    gait.params.speed = 1.15f;
    gait.params.strideLen = 0.62f;

    Pose pose = Pose::rest(sk);
    float dt = 1.0f / 30.0f;
    int frames = 120;   // 4 seconds

    Framebuffer fb(640, 640);
    for (int f = 0; f < frames; f++) {
        // reset pose each frame (gait application is not incremental-safe for arms/spine)
        pose = Pose::rest(sk);
        GaitResult g = gait.update(dt, hipHW, pr.height * 0.045f, hipY - pr.height * 0.045f);
        applyGait(sk, pose, g, hipY);

        SkinContext ctx = makeSkinContext(sk, pose);
        Mesh posed;
        skinDQS(sm, ctx, posed);
        computeNormals(posed);

        fb.clear(24, 26, 30);
        Vec3 focus{g.pelvisPos.x * 0.3f, hipY * 0.85f, g.pelvisPos.z};
        Camera cam = Camera::orbit(focus, pr.height * 1.6f, 55.0f, 6.0f, 1.0f);
        Renderer r(fb, cam);
        r.drawGround(0.0f, 2.5f, 12, 0.0f, g.pelvisPos.z);
        r.drawMesh(posed, {0.82f, 0.65f, 0.5f});
        char path[256];
        snprintf(path, sizeof(path), "out/walk/f%04d.ppm", f);
        fb.savePPM(path);
    }
    printf("walk frames done\n");
    return 0;
}
