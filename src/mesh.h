// mesh.h — skinned mesh structures, linear blend + dual quaternion skinning.
#pragma once
#include "math.h"
#include "skeleton.h"
#include <vector>

namespace rz {

struct Mesh {
    std::vector<Vec3> verts;
    std::vector<Vec3> normals;
    std::vector<uint32_t> tris;   // triplets
    std::vector<uint32_t> quads;  // quadruplets (rendered as two tris, kept for topology inspection)
};

// up to 4 influences per vertex
struct SkinWeights {
    struct Influences {
        int bone[4] = {-1, -1, -1, -1};
        float weight[4] = {0, 0, 0, 0};
    };
    std::vector<Influences> perVert;

    void add(int vert, int bone, float w) {
        auto& inf = perVert[vert];
        for (int i = 0; i < 4; i++) {
            if (inf.bone[i] < 0) { inf.bone[i] = bone; inf.weight[i] = w; return; }
        }
        // replace smallest if larger
        int smallest = 0;
        for (int i = 1; i < 4; i++) if (inf.weight[i] < inf.weight[smallest]) smallest = i;
        if (w > inf.weight[smallest]) { inf.bone[smallest] = bone; inf.weight[smallest] = w; }
    }
    void normalize() {
        for (auto& inf : perVert) {
            float sum = 0;
            for (int i = 0; i < 4; i++) sum += inf.weight[i];
            if (sum > 1e-8f) for (int i = 0; i < 4; i++) inf.weight[i] /= sum;
            else { inf.bone[0] = 0; inf.weight[0] = 1.0f; }
        }
    }
};

struct SkinnedMesh {
    Mesh mesh;
    SkinWeights skin;
};

// ---- skinning ----

struct Mat4 {
    float m[16]; // column-major
    static Mat4 identity() {
        Mat4 r{};
        r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1;
        return r;
    }
};

inline Mat4 matFromTransform(const Transform& t) {
    Mat4 r = Mat4::identity();
    float x = t.rot.x, y = t.rot.y, z = t.rot.z, w = t.rot.w;
    float xx = x * x, yy = y * y, zz = z * z;
    float xy = x * y, xz = x * z, yz = y * z;
    float wx = w * x, wy = w * y, wz = w * z;
    r.m[0] = 1 - 2 * (yy + zz); r.m[4] = 2 * (xy - wz);     r.m[8] = 2 * (xz + wy);
    r.m[1] = 2 * (xy + wz);     r.m[5] = 1 - 2 * (xx + zz); r.m[9] = 2 * (yz - wx);
    r.m[2] = 2 * (xz - wy);     r.m[6] = 2 * (yz + wx);     r.m[10] = 1 - 2 * (xx + yy);
    r.m[12] = t.pos.x; r.m[13] = t.pos.y; r.m[14] = t.pos.z;
    return r;
}

inline Vec3 matMulPoint(const Mat4& m, const Vec3& v) {
    return {
        m.m[0] * v.x + m.m[4] * v.y + m.m[8] * v.z + m.m[12],
        m.m[1] * v.x + m.m[5] * v.y + m.m[9] * v.z + m.m[13],
        m.m[2] * v.x + m.m[6] * v.y + m.m[10] * v.z + m.m[14],
    };
}
inline Vec3 matMulDir(const Mat4& m, const Vec3& v) {
    return {
        m.m[0] * v.x + m.m[4] * v.y + m.m[8] * v.z,
        m.m[1] * v.x + m.m[5] * v.y + m.m[9] * v.z,
        m.m[2] * v.x + m.m[6] * v.y + m.m[10] * v.z,
    };
}

// skinning context: per-joint world transform, plus inverse rest transforms
struct SkinContext {
    std::vector<Transform> world;        // posed world transforms
    std::vector<Transform> invRest;      // inverse rest world transforms
    std::vector<Mat4> mats;              // world * invRest as matrices
};

inline SkinContext makeSkinContext(const Skeleton& sk, const Pose& pose) {
    SkinContext ctx;
    forwardKinematics(sk, pose, ctx.world);
    Pose rest = Pose::rest(sk);
    std::vector<Transform> restWorld;
    forwardKinematics(sk, rest, restWorld);
    ctx.invRest.resize(sk.joints.size());
    ctx.mats.resize(sk.joints.size());
    for (size_t i = 0; i < sk.joints.size(); i++) {
        ctx.invRest[i] = restWorld[i].inverse();
        ctx.mats[i] = matFromTransform(ctx.world[i] * ctx.invRest[i]);
    }
    return ctx;
}

// linear blend skinning — fast, classic candy-wrapper artifacts
inline void skinLBS(const SkinnedMesh& sm, const SkinContext& ctx, Mesh& out) {
    out = sm.mesh;
    for (size_t v = 0; v < out.verts.size(); v++) {
        const auto& inf = sm.skin.perVert[v];
        Vec3 acc{0, 0, 0}, nacc{0, 0, 0};
        for (int i = 0; i < 4; i++) {
            if (inf.bone[i] < 0 || inf.weight[i] <= 0) continue;
            acc += matMulPoint(ctx.mats[inf.bone[i]], sm.mesh.verts[v]) * inf.weight[i];
            nacc += matMulDir(ctx.mats[inf.bone[i]], sm.mesh.normals[v]) * inf.weight[i];
        }
        out.verts[v] = acc;
        out.normals[v] = nacc.normalized();
    }
}

// dual quaternion skinning — no volume collapse at joints
struct DualQuat {
    Quat real, dual;
};

inline DualQuat dualQuatFromTransform(const Transform& t) {
    DualQuat dq;
    dq.real = t.rot.normalized();
    Quat p{0, t.pos.x, t.pos.y, t.pos.z};
    Quat d = p * dq.real;
    dq.dual = {d.w * 0.5f, d.x * 0.5f, d.y * 0.5f, d.z * 0.5f};
    return dq;
}

inline void skinDQS(const SkinnedMesh& sm, const SkinContext& ctx, Mesh& out) {
    out = sm.mesh;
    // precompute per-joint dual quats for world*invRest
    std::vector<DualQuat> dqs(ctx.world.size());
    for (size_t i = 0; i < ctx.world.size(); i++)
        dqs[i] = dualQuatFromTransform(ctx.world[i] * ctx.invRest[i]);

    for (size_t v = 0; v < out.verts.size(); v++) {
        const auto& inf = sm.skin.perVert[v];
        // blend dual quats (antipodality fix against first influence)
        Quat br{0, 0, 0, 0}, bd{0, 0, 0, 0};
        bool firstSet = false;
        Quat ref;
        for (int i = 0; i < 4; i++) {
            if (inf.bone[i] < 0 || inf.weight[i] <= 0) continue;
            DualQuat dq = dqs[inf.bone[i]];
            if (!firstSet) { ref = dq.real; firstSet = true; }
            float dot = ref.w * dq.real.w + ref.x * dq.real.x + ref.y * dq.real.y + ref.z * dq.real.z;
            float s = dot < 0 ? -1.0f : 1.0f;
            float w = inf.weight[i] * s;
            br.w += dq.real.w * w; br.x += dq.real.x * w; br.y += dq.real.y * w; br.z += dq.real.z * w;
            bd.w += dq.dual.w * w; bd.x += dq.dual.x * w; bd.y += dq.dual.y * w; bd.z += dq.dual.z * w;
        }
        float len = std::sqrt(br.w * br.w + br.x * br.x + br.y * br.y + br.z * br.z);
        if (len < 1e-8f) continue;
        float il = 1.0f / len;
        br.w *= il; br.x *= il; br.y *= il; br.z *= il;
        bd.w *= il; bd.x *= il; bd.y *= il; bd.z *= il;
        // extract translation: t = 2 * bd * conj(br)
        Quat bc = br.conjugate();
        Quat tq = bd * bc;
        Vec3 trans{2 * tq.x, 2 * tq.y, 2 * tq.z};
        out.verts[v] = br.rotate(sm.mesh.verts[v]) + trans;
        out.normals[v] = br.rotate(sm.mesh.normals[v]).normalized();
    }
}

} // namespace rz
