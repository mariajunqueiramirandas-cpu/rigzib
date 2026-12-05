// sdf_view — render the SDF-generated humanoid from multiple angles for sculpt iteration.
#include "../src/mcubes.h"
#include "../src/render.h"
#include <cstdio>
#include <cstring>
#include <sys/stat.h>

using namespace rz;

int main(int argc, char** argv) {
    mkdir("out", 0755);
    mkdir("out/sdf", 0755);
    Proportions pr;
    float cell = argc > 1 ? (float)atof(argv[1]) : 0.008f;
    if (!(cell > 0.001f) || !(cell < 0.1f)) { fprintf(stderr, "cell size must be in (0.001, 0.1)\n"); return 1; }
    Skeleton sk = buildBiped(pr);

    BodyField field = buildBodyField(sk, pr);
    if (argc > 2 && argv[2][0] == 'p') field.skipPrims = true;
    if (argc > 2 && argv[2][0] == 'b') field.skipBlobs = true;
    SkinnedMesh sm;
    polygonizeField(field, cell, sm.mesh);
    printf("mesh: %zu verts, %zu tris\n", sm.mesh.verts.size(), sm.mesh.tris.size() / 3);


    Framebuffer fb(700, 700);
    struct { int az; const char* name; } views[] = {
        {0, "front"}, {45, "threequarter"}, {90, "side"}, {135, "backthreequarter"}, {180, "back"}
    };
    for (auto& v : views) {
        fb.clear(24, 26, 30);
        Camera cam = Camera::orbit({0, pr.height * 0.52f, 0}, pr.height * 1.75f, (float)v.az, 5.0f, 1.0f);
        Renderer r(fb, cam);
        r.drawGround(0, 2.0f, 10);
        r.drawMesh(sm.mesh, {0.82f, 0.65f, 0.5f});
        char path[256];
        snprintf(path, sizeof(path), "out/sdf/%s.ppm", v.name);
        fb.savePPM(path);
    }
    // closeups: head+torso and legs
    fb.clear(24, 26, 30);
    {
        Camera cam = Camera::orbit({0, pr.height * 0.82f, 0}, pr.height * 0.55f, 30.0f, 2.0f, 1.0f);
        Renderer r(fb, cam);
        r.drawMesh(sm.mesh, {0.82f, 0.65f, 0.5f});
        fb.savePPM("out/sdf/closeup_head.ppm");
    }
    fb.clear(24, 26, 30);
    {
        Camera cam = Camera::orbit({0, pr.height * 0.28f, 0}, pr.height * 0.55f, 20.0f, 2.0f, 1.0f);
        Renderer r(fb, cam);
        r.drawMesh(sm.mesh, {0.82f, 0.65f, 0.5f});
        fb.savePPM("out/sdf/closeup_legs.ppm");
    }
    printf("sdf views written\n");
    return 0;
}
