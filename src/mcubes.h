// mcubes.h — marching tetrahedra polygonization of a BodyField,
// with analytic normals from the field gradient and positional skin weights.
#pragma once
#include "sdf.h"
#include <unordered_map>

namespace rz {

struct MCResult {
    Mesh mesh;
};

// split cubes into 6 tetrahedra, alternating parity to reduce directional bias
inline void polygonizeField(const BodyField& field, float cellSize, Mesh& out,
                            float iso = 0.0f, float pad = 0.03f) {
    Vec3 lo, hi;
    field.bounds(lo, hi);
    lo = lo - Vec3{pad, pad, pad};
    hi = hi + Vec3{pad, pad, pad};
    int nx = std::max(8, (int)std::ceil((hi.x - lo.x) / cellSize) + 1);
    int ny = std::max(8, (int)std::ceil((hi.y - lo.y) / cellSize) + 1);
    int nz = std::max(8, (int)std::ceil((hi.z - lo.z) / cellSize) + 1);

    // field values at grid points
    auto gidx = [&](int x, int y, int z) { return (size_t)(z * ny + y) * nx + x; };
    std::vector<float> gv((size_t)nx * ny * nz);
    std::vector<Vec3> gp((size_t)nx * ny * nz);
    #pragma omp parallel for collapse(2) schedule(static)
    for (int z = 0; z < nz; z++)
        for (int y = 0; y < ny; y++)
            for (int x = 0; x < nx; x++) {
                Vec3 p{lo.x + x * cellSize, lo.y + y * cellSize, lo.z + z * cellSize};
                gp[gidx(x, y, z)] = p;
                gv[gidx(x, y, z)] = field.eval(p);
            }

    // vertex dedupe along grid edges: key = min corner index * 16 + edge id within cube lattice
    // simpler: hash by quantized position of the edge endpoints pair
    std::unordered_map<uint64_t, uint32_t> vertCache;
    auto interpVert = [&](int x0, int y0, int z0, int x1, int y1, int z1) -> uint32_t {
        uint64_t ia = (uint64_t)gidx(x0, y0, z0), ib = (uint64_t)gidx(x1, y1, z1);
        uint64_t key = ia < ib ? (ia << 32) | ib : (ib << 32) | ia;
        auto it = vertCache.find(key);
        if (it != vertCache.end()) return it->second;
        size_t i0 = gidx(x0, y0, z0), i1 = gidx(x1, y1, z1);
        float f0 = gv[i0], f1 = gv[i1];
        float t = std::abs(f1 - f0) > 1e-9f ? clampf((iso - f0) / (f1 - f0), 0.0f, 1.0f) : 0.5f;
        Vec3 p = Vec3::lerp(gp[i0], gp[i1], t);
        Vec3 n = field.grad(p).normalized();
        uint32_t vi = (uint32_t)out.verts.size();
        out.verts.push_back(p);
        out.normals.push_back(n);
        vertCache[key] = vi;
        return vi;
    };

    // tetrahedron polygonization inside a cube corner configuration
    // cube corners indexed 0-7: (x,y,z) binary offsets
    static const int corner[8][3] = {
        {0,0,0},{1,0,0},{1,1,0},{0,1,0},{0,0,1},{1,0,1},{1,1,1},{0,1,1}
    };
    // 6 tetrahedra decomposing the cube (body diagonal 0-6)
    static const int tets[6][4] = {
        {0, 5, 1, 6}, {0, 1, 2, 6}, {0, 2, 3, 6},
        {0, 3, 7, 6}, {0, 7, 4, 6}, {0, 4, 5, 6}
    };

    out.tris.clear();
    out.quads.clear();
    out.verts.clear();
    out.normals.clear();

    for (int z = 0; z + 1 < nz; z++)
        for (int y = 0; y + 1 < ny; y++)
            for (int x = 0; x + 1 < nx; x++) {
                // gather corner values
                float cv[8];
                bool anyIn = false, anyOut = false;
                for (int c = 0; c < 8; c++) {
                    cv[c] = gv[gidx(x + corner[c][0], y + corner[c][1], z + corner[c][2])];
                    if (cv[c] < iso) anyIn = true; else anyOut = true;
                }
                if (!anyIn || !anyOut) continue;

                for (const auto& tet : tets) {
                    // tet corners: positions in cube corner indices
                    int inside[4], outside[4];
                    int ni = 0, no = 0;
                    int ci[4];
                    for (int k = 0; k < 4; k++) {
                        ci[k] = x + corner[tet[k]][0] + ((y + corner[tet[k]][1]) << 8) + ((z + corner[tet[k]][2]) << 16);
                        if (cv[tet[k]] < iso) inside[ni++] = k; else outside[no++] = k;
                    }
                    if (ni == 0 || ni == 4) continue;

                    auto cvert = [&](int a, int b) -> uint32_t {
                        // edge between tet corners a,b (cube corner indices tet[a],tet[b])
                        int ca = tet[a], cb = tet[b];
                        return interpVert(x + corner[ca][0], y + corner[ca][1], z + corner[ca][2],
                                          x + corner[cb][0], y + corner[cb][1], z + corner[cb][2]);
                    };

                    if (ni == 1) {
                        uint32_t v0 = cvert(inside[0], outside[0]);
                        uint32_t v1 = cvert(inside[0], outside[1]);
                        uint32_t v2 = cvert(inside[0], outside[2]);
                        out.tris.insert(out.tris.end(), {v0, v2, v1});
                    } else if (ni == 3) {
                        uint32_t v0 = cvert(inside[0], outside[0]);
                        uint32_t v1 = cvert(inside[1], outside[0]);
                        uint32_t v2 = cvert(inside[2], outside[0]);
                        out.tris.insert(out.tris.end(), {v0, v1, v2});
                    } else {
                        // 2 inside, 2 outside: quad (two tris)
                        uint32_t v00 = cvert(inside[0], outside[0]);
                        uint32_t v01 = cvert(inside[0], outside[1]);
                        uint32_t v10 = cvert(inside[1], outside[0]);
                        uint32_t v11 = cvert(inside[1], outside[1]);
                        out.tris.insert(out.tris.end(), {v00, v10, v11});
                        out.tris.insert(out.tris.end(), {v00, v11, v01});
                    }
                }
            }

    // winding repair: flip any triangle whose geometric normal opposes the
    // field gradient at its centroid (the gradient always points outward)
    for (size_t t = 0; t < out.tris.size(); t += 3) {
        const Vec3& a = out.verts[out.tris[t]];
        const Vec3& b = out.verts[out.tris[t + 1]];
        const Vec3& c = out.verts[out.tris[t + 2]];
        Vec3 gn = (b - a).cross(c - a);
        Vec3 fg = out.normals[out.tris[t]] + out.normals[out.tris[t + 1]] + out.normals[out.tris[t + 2]];
        if (gn.dot(fg) < 0.0f) std::swap(out.tris[t + 1], out.tris[t + 2]);
    }
}

// positional skin weights: inverse-power falloff over bone-segment distance,
// exactly the coherence property — the field is positional by construction.
inline void computePositionalWeights(SkinnedMesh& sm, const Skeleton& sk) {
    // bone segments: joint -> first child (or own offset direction for terminal)
    struct Seg { int bone; Vec3 a, b; };
    std::vector<Seg> segs;
    for (size_t i = 0; i < sk.joints.size(); i++) {
        int child = -1;
        for (size_t c = 0; c < sk.joints.size(); c++)
            if (sk.joints[c].parent == (int)i) { child = (int)c; break; }
        Vec3 jp = restPosition(sk, (int)i);
        if (child < 0) {
            // terminal joint (head, toe, hand): extend a short pseudo-segment along
            // the parent bone direction so flesh past the joint is owned by it
            int par = sk.joints[i].parent;
            if (par < 0) continue;
            Vec3 pp = restPosition(sk, par);
            Vec3 dir = (jp - pp);
            float L = dir.len();
            if (L < 1e-6f) continue;
            segs.push_back({(int)i, jp, jp + dir * 0.6f});
            continue;
        }
        segs.push_back({(int)i, jp, restPosition(sk, child)});
    }
    // merge chains with multiple children: only first child counts — acceptable
    // for the biped since branching joints (clavicle children) are covered by their own segs

    sm.skin.perVert.assign(sm.mesh.verts.size(), {});
    for (size_t v = 0; v < sm.mesh.verts.size(); v++) {
        Vec3 p = sm.mesh.verts[v];
        // inverse-power accumulation
        float bestW[4] = {0, 0, 0, 0};
        int bestB[4] = {-1, -1, -1, -1};
        for (const auto& s : segs) {
            float t;
            float d = segDist(p, s.a, s.b, t);
            // interior offset: vertices inside the body are nearer the bone —
            // sharpen ownership so limb cores are rigid, surfaces blend
            float w = 1.0f / (d * d * d + 1e-6f);
            for (int k = 0; k < 4; k++) {
                if (w > bestW[k]) {
                    for (int m = 3; m > k; m--) { bestW[m] = bestW[m - 1]; bestB[m] = bestB[m - 1]; }
                    bestW[k] = w; bestB[k] = s.bone;
                    break;
                }
            }
        }
        // drop weak influences, keep top 2-3 dominant ones
        float total = 0;
        for (int k = 0; k < 4; k++) {
            if (bestW[k] < bestW[0] * 0.06f) { bestW[k] = 0; }
            total += bestW[k];
        }
        for (int k = 0; k < 4; k++) {
            if (bestW[k] > 0 && bestB[k] >= 0) {
                sm.skin.perVert[v].bone[k] = bestB[k];
                sm.skin.perVert[v].weight[k] = bestW[k] / total;
            }
        }
    }
    sm.skin.normalize();
}

// full pipeline: skeleton -> field -> mesh -> weights
inline SkinnedMesh generateSDFHumanoid(const Skeleton& sk, const Proportions& pr, float cellSize = 0.008f) {
    BodyField field = buildBodyField(sk, pr);
    SkinnedMesh sm;
    polygonizeField(field, cellSize, sm.mesh);
    computePositionalWeights(sm, sk);
    return sm;
}

} // namespace rz
