// m5_bench — quantitative junction quality benchmark: baseline vs weight-coherent.
//
// Metric 1 — divergence: for vertex pairs (across the two intersecting parts)
// that are closer than eps at REST, measure their separation when POSED.
// Coherent weight fields keep the whole junction volume moving as one material.
// Metric 2 — volume ratio: oriented-surface volume posed / at rest.
#include "../src/meshgen.h"
#include "../src/junctions.h"
#include "../src/ik.h"
#include "../src/render.h"
#include <cstdio>
#include <sys/stat.h>

using namespace rz;

static double meshVolume(const Mesh& m) {
    double vol = 0;
    auto tri = [&](uint32_t a, uint32_t b, uint32_t c) {
        vol += m.verts[a].dot(m.verts[b].cross(m.verts[c])) / 6.0;
    };
    for (size_t t = 0; t + 2 < m.tris.size(); t += 3) tri(m.tris[t], m.tris[t + 1], m.tris[t + 2]);
    for (size_t q = 0; q + 3 < m.quads.size(); q += 4) {
        tri(m.quads[q], m.quads[q + 1], m.quads[q + 2]);
        tri(m.quads[q], m.quads[q + 2], m.quads[q + 3]);
    }
    return vol;
}

// collect close cross-part vertex pairs at rest, report posed divergence stats
struct Divergence {
    double mean = 0, max = 0;
    int pairs = 0;
};

static Divergence measureDivergence(const SkinnedMesh& sm, const Mesh& posed,
                                    const Vec3& center, float zoneR, float pairEps,
                                    const SkinWeights* selSkin = nullptr) {
    // rest vertices in zone, split by dominant bone (proxy for "which part")
    std::vector<int> inZone;
    for (size_t v = 0; v < sm.mesh.verts.size(); v++)
        if ((sm.mesh.verts[v] - center).len() < zoneR) inZone.push_back((int)v);

    Divergence d;
    double sum = 0;
    for (size_t i = 0; i < inZone.size(); i++) {
        for (size_t j = i + 1; j < inZone.size(); j++) {
            int a = inZone[i], b = inZone[j];
            // cross-part pairs only: dominant bone differs
            const auto& sel = selSkin ? *selSkin : sm.skin;
            auto domB = [&](int v) {
                int best = -1; float bw = 0;
                for (int k = 0; k < 4; k++)
                    if (sel.perVert[v].weight[k] > bw) { bw = sel.perVert[v].weight[k]; best = sel.perVert[v].bone[k]; }
                return best;
            };
            if (domB(a) == domB(b)) continue;
            float restDist = (sm.mesh.verts[a] - sm.mesh.verts[b]).len();
            if (restDist > pairEps) continue;
            float posedDist = (posed.verts[a] - posed.verts[b]).len();
            double sep = std::fabs((double)posedDist - restDist);
            sum += sep;
            if (sep > d.max) d.max = sep;
            d.pairs++;
        }
    }
    d.mean = d.pairs ? sum / d.pairs : 0;
    return d;
}

struct Battery {
    const char* name;
    int joint;
    Vec3 axis;
    float side;   // +1/-1 axis sign
};

int main() {
    mkdir("out", 0755);
    mkdir("out/m5", 0755);
    Proportions pr;
    Skeleton sk = buildBiped(pr);

    SkinnedMesh baseline = generateBaselineHumanoid(sk, pr);
    SkinnedMesh coherent = generateBaselineHumanoid(sk, pr);
    applyWeightCoherence(coherent, sk, bipedJunctions(sk, pr));

    printf("%-22s %8s %10s %10s %10s | %10s %10s\n", "pose", "angle",
           "baseMean", "baseMax", "baseVol", "cohMean", "cohMax");

    struct Case { const char* jointName; Vec3 axis; const char* bone; float zoneRscale; };
    Case cases[] = {
        {"elbow.L", {0, 0, 1}, "forearm.L", 0.07f},
        {"knee.L", {1, 0, 0}, "shin.L", 0.08f},
        {"shoulder.L", {0, 0, 1}, "upperarm.L", 0.10f},
        {"hip.L", {1, 0, 0}, "thigh.L", 0.10f},
    };
    float angles[] = {0, 45, 90, 120};

    double accBase = 0, accCoh = 0; int accN = 0;

    for (auto& c : cases) {
        int bone = sk.find(c.bone);
        Vec3 jointPos = restPosition(sk, bone);
        float zoneR = pr.height * c.zoneRscale;
        for (float ang : angles) {
            Pose pose = Pose::rest(sk);
            pose.local[bone] = Quat::axisAngle(c.axis, rad(ang));
            SkinContext ctx = makeSkinContext(sk, pose);

            Mesh pb, pc;
            skinDQS(baseline, ctx, pb);
            skinDQS(coherent, ctx, pc);

            Divergence db = measureDivergence(baseline, pb, jointPos, zoneR, 0.05f);
            Divergence dc = measureDivergence(coherent, pc, jointPos, zoneR, 0.05f, &baseline.skin);
            double vb = meshVolume(pb), vc = meshVolume(pc);

            printf("%-22s %8.0f %10.4f %10.4f %10.4f | %10.4f %10.4f  (pairs %d/%d)\n",
                   c.jointName, ang, db.mean * 1000, db.max * 1000, vb, dc.mean * 1000, dc.max * 1000, db.pairs, dc.pairs);
            if (ang > 0) { accBase += db.max; accCoh += dc.max; accN++; }

            // renders at 90 degrees for visual comparison
            if ((int)ang == 90) {
                for (int variant = 0; variant < 2; variant++) {
                    Framebuffer fb(560, 560);
                    fb.clear(24, 26, 30);
                    Camera cam = Camera::orbit(jointPos, 0.5f, 35.0f, 8.0f, 1.0f);
                    Renderer r(fb, cam);
                    Mesh& posed = variant == 0 ? pb : pc;
                    computeNormals(posed);
                    r.drawMesh(posed, {0.82f, 0.65f, 0.5f});
                    char path[256];
                    snprintf(path, sizeof(path), "out/m5/%s_%s.ppm", c.jointName, variant == 0 ? "base" : "coherent");
                    fb.savePPM(path);
                }
            }
        }
    }
    printf("\naggregate max-divergence mean: baseline %.4f mm, coherent %.4f mm (x%.2f improvement)\n",
           accBase / accN * 1000, accCoh / accN * 1000, accBase / std::max(1e-9, accCoh));
    return 0;
}
