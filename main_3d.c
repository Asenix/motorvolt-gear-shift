/* 3D kart racer for Nintendo 3DS (devkitPro, libctru + citro3d).
   Every object is a real 3D mesh built in code: kart, wheels, driver,
   track, curbs, trees, start arch. Characters are intentionally blocky. */
#include <3ds.h>
#include <citro3d.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

extern const u8 vshader_shbin[];
extern const u32 vshader_shbin_size;

#define PI 3.14159265f
#define RX 90.0f /* track radius x (meters) */
#define RZ 60.0f /* track radius z */
#define LAPS 3
#define DISPLAY_TRANSFER_FLAGS \
    (GX_TRANSFER_FLIP_VERT(0) | GX_TRANSFER_OUT_TILED(0) | GX_TRANSFER_RAW_COPY(0) | \
     GX_TRANSFER_IN_FORMAT(GX_TRANSFER_FMT_RGBA8) | GX_TRANSFER_OUT_FORMAT(GX_TRANSFER_FMT_RGB8) | \
     GX_TRANSFER_SCALING(GX_TRANSFER_SCALE_NO))

/* ---------- tiny math + mesh builder ---------- */
typedef struct { float p[3], n[3], c[3]; } Vtx;
typedef struct { Vtx *v; int n, cap; C3D_BufInfo bi; } Mesh;
typedef struct { float x, y, z; } V3;
typedef struct { float r, g, b; } Col;

static V3 P(float x, float y, float z) { V3 a = {x, y, z}; return a; }
static V3 sub(V3 a, V3 b) { return P(a.x - b.x, a.y - b.y, a.z - b.z); }
static V3 mul(V3 a, float s) { return P(a.x * s, a.y * s, a.z * s); }
static V3 add(V3 a, V3 b) { return P(a.x + b.x, a.y + b.y, a.z + b.z); }
static V3 cross(V3 a, V3 b) { return P(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static V3 norm(V3 a) {
    float l = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
    return l > 1e-6f ? mul(a, 1.0f / l) : P(0, 1, 0);
}

static Mesh *M;

static void tri(V3 a, V3 b, V3 c, Col k) {
    if (M->n + 3 > M->cap) return;
    V3 n = norm(cross(sub(b, a), sub(c, a)));
    V3 q[3] = {a, b, c};
    for (int i = 0; i < 3; i++) {
        Vtx *o = &M->v[M->n++];
        o->p[0] = q[i].x; o->p[1] = q[i].y; o->p[2] = q[i].z;
        o->n[0] = n.x; o->n[1] = n.y; o->n[2] = n.z;
        o->c[0] = k.r; o->c[1] = k.g; o->c[2] = k.b;
    }
}
static void quad(V3 a, V3 b, V3 c, V3 d, Col k) { tri(a, b, c, k); tri(a, c, d, k); }

/* p[0..3] = one loop, p[4..7] = matching loop on the other side */
static void hex(V3 *p, Col k) {
    quad(p[0], p[1], p[2], p[3], k);
    quad(p[7], p[6], p[5], p[4], k);
    for (int i = 0; i < 4; i++) quad(p[i], p[(i + 1) % 4], p[4 + (i + 1) % 4], p[4 + i], k);
}
static void box(float cx, float cy, float cz, float hx, float hy, float hz, Col k) {
    V3 p[8] = {P(cx - hx, cy - hy, cz - hz), P(cx + hx, cy - hy, cz - hz), P(cx + hx, cy - hy, cz + hz), P(cx - hx, cy - hy, cz + hz),
               P(cx - hx, cy + hy, cz - hz), P(cx + hx, cy + hy, cz - hz), P(cx + hx, cy + hy, cz + hz), P(cx - hx, cy + hy, cz + hz)};
    hex(p, k);
}
static void beam(V3 a, V3 b, float t, Col k) {
    V3 d = norm(sub(b, a));
    V3 up = fabsf(d.y) > 0.95f ? P(1, 0, 0) : P(0, 1, 0);
    V3 u = mul(norm(cross(d, up)), t), w = mul(norm(cross(u, d)), t);
    V3 p[8] = {sub(sub(a, u), w), sub(add(a, u), w), add(add(a, u), w), add(sub(a, u), w),
               sub(sub(b, u), w), sub(add(b, u), w), add(add(b, u), w), add(sub(b, u), w)};
    hex(p, k);
}
static void cyl(float cx, float cy, float cz, float r, float hw, int seg, Col k) { /* axis = z */
    for (int i = 0; i < seg; i++) {
        float a0 = 2 * PI * i / seg, a1 = 2 * PI * (i + 1) / seg;
        V3 p0 = P(cx + r * cosf(a0), cy + r * sinf(a0), cz - hw), p1 = P(cx + r * cosf(a1), cy + r * sinf(a1), cz - hw);
        V3 p2 = P(p1.x, p1.y, cz + hw), p3 = P(p0.x, p0.y, cz + hw);
        quad(p0, p1, p2, p3, k);
        tri(P(cx, cy, cz - hw), p1, p0, k);
        tri(P(cx, cy, cz + hw), p3, p2, k);
    }
}
static void mesh_init(Mesh *m, int cap) { m->v = linearAlloc(cap * sizeof(Vtx)); m->cap = cap; m->n = 0; }
static void mesh_done(Mesh *m) {
    GSPGPU_FlushDataCache(m->v, m->n * sizeof(Vtx));
    BufInfo_Init(&m->bi);
    BufInfo_Add(&m->bi, m->v, sizeof(Vtx), 3, 0x210);
}

/* ---------- colours ---------- */
static const Col GM = {0.42f, 0.44f, 0.48f}, GM2 = {0.62f, 0.64f, 0.68f}, DK = {0.09f, 0.09f, 0.10f},
                 BK = {0.03f, 0.03f, 0.035f}, RED = {0.95f, 0.1f, 0.1f}, AMB = {1.0f, 0.65f, 0.1f},
                 SKIN = {0.95f, 0.75f, 0.55f}, GREEN_ACC = {0.5f, 0.9f, 0.1f}, BLUE_ACC = {0.2f, 0.5f, 1.0f},
                 ASPH = {0.22f, 0.22f, 0.24f}, ASPH2 = {0.26f, 0.26f, 0.28f}, WHITE = {0.95f, 0.95f, 0.95f},
                 GRASS = {0.20f, 0.55f, 0.22f}, TRUNK = {0.40f, 0.26f, 0.12f}, LEAF = {0.12f, 0.45f, 0.15f},
                 LEAF2 = {0.18f, 0.55f, 0.2f}, SHIRT_R = {0.9f, 0.2f, 0.2f}, SHIRT_B = {0.95f, 0.85f, 0.2f},
                 PANTS = {0.15f, 0.2f, 0.45f};

/* ---------- the go-kart (forward = +x, up = +y, right = +z) ---------- */
static void buildKart(Mesh *m, Col ac, Col shirt) {
    M = m;
    box(0.05f, 0.16f, 0, 0.85f, 0.03f, 0.30f, DK); /* chassis floor */
    for (int s = -1; s <= 1; s += 2) {
        float z = (float)s;
        beam(P(-0.85f, 0.2f, 0.3f * z), P(0.85f, 0.2f, 0.3f * z), 0.025f, BK); /* frame rails */
        box(-0.5f, 0.28f, 0.40f * z, 0.32f, 0.12f, 0.10f, GM);                  /* side pods */
        box(-0.5f, 0.20f, 0.505f * z, 0.22f, 0.012f, 0.006f, ac);               /* accent strip */
        box(-0.2f, 0.22f, 0.505f * z, 0.04f, 0.012f, 0.006f, AMB);              /* amber marker */
        beam(P(-0.85f, 0.6f, 0.22f * z), P(-0.9f, 0.9f, 0.3f * z), 0.02f, BK);  /* wing uprights */
        beam(P(-0.8f, 0.3f, 0.30f * z), P(-0.98f, 0.22f, 0.36f * z), 0.02f, BK); /* tube bar sides */
        box(-0.92f, 0.93f, 0.63f * z, 0.14f, 0.07f, 0.01f, BK);                 /* wing end plates */
        box(0.97f, 0.17f, 0.52f * z, 0.04f, 0.012f, 0.012f, ac);                /* bumper accents */
        box(0.62f, 0.22f, 0.10f * z, 0.05f, 0.02f, 0.07f, GM2);                 /* pedals */
        /* legs */
        beam(P(-0.36f, 0.42f, 0.07f * z), P(0.10f, 0.35f, 0.08f * z), 0.045f, PANTS);
        beam(P(0.10f, 0.35f, 0.08f * z), P(0.55f, 0.26f, 0.10f * z), 0.04f, PANTS);
        box(0.6f, 0.25f, 0.10f * z, 0.05f, 0.03f, 0.04f, BK);
        /* arms to the steering wheel */
        beam(P(-0.43f, 0.66f, 0.17f * z), P(0.10f, 0.90f, 0.15f * z), 0.03f, shirt);
    }
    beam(P(-0.98f, 0.22f, -0.36f), P(-0.98f, 0.22f, 0.36f), 0.02f, BK); /* rear tube bar */

    /* gunmetal rear shell behind the seat */
    V3 shell[8] = {P(-0.95f, 0.22f, -0.28f), P(-0.95f, 0.22f, 0.28f), P(-0.55f, 0.22f, 0.30f), P(-0.55f, 0.22f, -0.30f),
                   P(-0.92f, 0.75f, -0.22f), P(-0.92f, 0.75f, 0.22f), P(-0.62f, 0.75f, 0.24f), P(-0.62f, 0.75f, -0.24f)};
    hex(shell, GM);
    box(-0.97f, 0.60f, 0, 0.015f, 0.03f, 0.06f, RED); /* tail light */

    /* wing plate */
    V3 wing[8] = {P(-1.05f, 0.90f, -0.62f), P(-1.05f, 0.90f, 0.62f), P(-0.78f, 0.90f, 0.62f), P(-0.78f, 0.90f, -0.62f),
                  P(-1.05f, 0.98f, -0.62f), P(-1.05f, 0.98f, 0.62f), P(-0.78f, 0.94f, 0.62f), P(-0.78f, 0.94f, -0.62f)};
    hex(wing, BK);
    box(-0.92f, 0.975f, 0, 0.10f, 0.006f, 0.14f, ac);

    /* seat */
    box(-0.45f, 0.30f, 0, 0.20f, 0.035f, 0.20f, DK);
    box(-0.45f, 0.338f, 0, 0.17f, 0.005f, 0.03f, ac);
    V3 back[8] = {P(-0.62f, 0.32f, -0.20f), P(-0.62f, 0.32f, 0.20f), P(-0.55f, 0.32f, 0.20f), P(-0.55f, 0.32f, -0.20f),
                  P(-0.72f, 0.78f, -0.22f), P(-0.72f, 0.78f, 0.22f), P(-0.65f, 0.78f, 0.22f), P(-0.65f, 0.78f, -0.22f)};
    hex(back, DK);

    /* nose spine rising to the steering wheel + wide front bumper */
    V3 spine[8] = {P(0.90f, 0.20f, -0.18f), P(0.90f, 0.20f, 0.18f), P(0.35f, 0.50f, 0.09f), P(0.35f, 0.50f, -0.09f),
                   P(0.90f, 0.32f, -0.16f), P(0.90f, 0.32f, 0.16f), P(0.38f, 0.68f, 0.07f), P(0.38f, 0.68f, -0.07f)};
    hex(spine, GM);
    box(0.93f, 0.30f, 0, 0.02f, 0.02f, 0.02f, ac);
    V3 bump[8] = {P(0.82f, 0.12f, -0.50f), P(0.82f, 0.12f, 0.50f), P(1.05f, 0.12f, 0.62f), P(1.05f, 0.12f, -0.62f),
                  P(0.84f, 0.26f, -0.46f), P(0.84f, 0.26f, 0.46f), P(1.02f, 0.20f, 0.58f), P(1.02f, 0.20f, -0.58f)};
    hex(bump, GM);

    /* steering column + squarish ring with accent stripe */
    beam(P(0.38f, 0.64f, 0), P(0.10f, 0.88f, 0), 0.02f, BK);
    V3 prev = P(0, 0, 0);
    for (int i = 0; i <= 12; i++) {
        float a = 2 * PI * i / 12, al = 0.09f * sinf(a);
        V3 q = P(0.10f - al * 0.3f, 0.90f + al * 0.95f, 0.15f * cosf(a));
        if (i) beam(prev, q, 0.018f, BK);
        prev = q;
    }
    box(0.073f, 0.986f, 0, 0.012f, 0.012f, 0.03f, ac);

    /* blocky driver */
    box(-0.38f, 0.40f, 0, 0.12f, 0.07f, 0.15f, PANTS);
    box(-0.45f, 0.58f, 0, 0.09f, 0.14f, 0.14f, shirt);
    box(-0.43f, 0.82f, 0, 0.10f, 0.10f, 0.10f, SKIN);
    box(-0.44f, 0.86f, 0, 0.115f, 0.075f, 0.115f, ac);
    box(-0.325f, 0.83f, 0, 0.01f, 0.03f, 0.09f, DK);
    mesh_done(m);
}

static void buildWheel(Mesh *m, float r, float hw) {
    M = m;
    cyl(0, 0, 0, r, hw, 16, BK);
    cyl(0, 0, 0, r * 0.62f, hw * 1.03f, 12, GM2);
    cyl(0, 0, 0, r * 0.18f, hw * 1.08f, 8, DK);
    box(0, 0, 0, r * 0.58f, 0.025f, hw * 1.10f, DK); /* spoke bar so you can see it spin */
    mesh_done(m);
}

/* ---------- track + scenery ---------- */
static unsigned seed = 12345;
static float rnd(void) { seed = seed * 1103515245u + 12345u; return ((seed >> 16) & 0x7fff) / 32768.0f; }
static V3 ell(float s, float t, float y) { return P(RX * s * cosf(t), y, RZ * s * sinf(t)); }

static void buildWorld(Mesh *m) {
    M = m;
    quad(P(-1600, 0, -1600), P(-1600, 0, 1600), P(1600, 0, 1600), P(1600, 0, -1600), GRASS);
    const int N = 128;
    for (int i = 0; i < N; i++) {
        float t0 = 2 * PI * i / N, t1 = 2 * PI * (i + 1) / N;
        quad(ell(0.88f, t0, 0.04f), ell(1.12f, t0, 0.04f), ell(1.12f, t1, 0.04f), ell(0.88f, t1, 0.04f), (i & 1) ? ASPH : ASPH2);
        Col cb = ((i / 2) & 1) ? RED : WHITE;
        quad(ell(0.84f, t0, 0.05f), ell(0.88f, t0, 0.05f), ell(0.88f, t1, 0.05f), ell(0.84f, t1, 0.05f), cb);
        quad(ell(1.12f, t0, 0.05f), ell(1.16f, t0, 0.05f), ell(1.16f, t1, 0.05f), ell(1.12f, t1, 0.05f), cb);
        if ((i & 3) < 2) quad(ell(0.995f, t0, 0.05f), ell(1.005f, t0, 0.05f), ell(1.005f, t1, 0.05f), ell(0.995f, t1, 0.05f), WHITE);
    }
    /* barriers: outer at 1.22, inner at 0.78 (these are the collision limits) */
    for (int i = 0; i < N; i++) {
        float t0 = 2 * PI * i / N, t1 = 2 * PI * (i + 1) / N;
        Col wc = ((i / 3) & 1) ? RED : WHITE;
        V3 a0 = ell(1.22f, t0, 0), a1 = ell(1.22f, t1, 0), b0 = ell(0.78f, t0, 0), b1 = ell(0.78f, t1, 0);
        quad(a0, a1, P(a1.x, 0.8f, a1.z), P(a0.x, 0.8f, a0.z), wc);
        quad(b0, b1, P(b1.x, 0.8f, b1.z), P(b0.x, 0.8f, b0.z), wc);
        quad(P(a0.x, 0.8f, a0.z), P(a1.x, 0.8f, a1.z), ell(1.235f, t1, 0.8f), ell(1.235f, t0, 0.8f), DK);
        quad(P(b0.x, 0.8f, b0.z), P(b1.x, 0.8f, b1.z), ell(0.765f, t1, 0.8f), ell(0.765f, t0, 0.8f), DK);
    }
    /* checkered start line */
    float x0 = RX * 0.88f, x1 = RX * 1.12f, dx = (x1 - x0) / 14;
    for (int c = 0; c < 14; c++)
        for (int r = 0; r < 2; r++) {
            float xa = x0 + dx * c, za = -1.4f + r * 1.4f;
            quad(P(xa, 0.07f, za), P(xa + dx, 0.07f, za), P(xa + dx, 0.07f, za + 1.4f), P(xa, 0.07f, za + 1.4f), ((c + r) & 1) ? BK : WHITE);
        }
    /* start arch */
    box(RX * 1.19f, 3.5f, 0, 0.5f, 3.5f, 0.5f, DK);
    box(RX * 0.81f, 3.5f, 0, 0.5f, 3.5f, 0.5f, DK);
    box(RX, 7.2f, 0, RX * 0.19f + 0.5f, 0.7f, 0.4f, RED);
    box(RX, 7.95f, 0, RX * 0.19f, 0.08f, 0.45f, WHITE);
    /* blocky trees */
    for (int k = 0; k < 70; k++) {
        float t = 2 * PI * k / 70 + rnd() * 0.05f;
        float s = (k & 1) ? 1.26f + rnd() * 0.5f : 0.45f + rnd() * 0.3f;
        V3 q = ell(s, t, 0);
        float sc = 0.8f + rnd() * 0.5f;
        box(q.x, 1.2f * sc, q.z, 0.3f * sc, 1.2f * sc, 0.3f * sc, TRUNK);
        box(q.x, 3.2f * sc, q.z, 1.4f * sc, 0.9f * sc, 1.4f * sc, LEAF);
        box(q.x, 4.4f * sc, q.z, 0.9f * sc, 0.5f * sc, 0.9f * sc, LEAF2);
    }
    mesh_done(m);
}

/* ---------- rendering ---------- */
static C3D_Mtx proj, view;
static int uLoc_proj, uLoc_mv;

static void drawMesh(Mesh *m, C3D_Mtx *model) {
    C3D_Mtx mv;
    Mtx_Multiply(&mv, &view, model);
    C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, uLoc_mv, &mv);
    C3D_SetBufInfo(&m->bi);
    C3D_DrawArrays(GPU_TRIANGLES, 0, m->n);
}

static void drawKart(Mesh *body, Mesh *wF, Mesh *wR, float x, float y, float z, float yaw, float roll, float steer, float spin) {
    C3D_Mtx k, w;
    Mtx_Identity(&k);
    Mtx_Translate(&k, x, y, z, true);
    Mtx_RotateY(&k, -yaw, true);
    Mtx_RotateX(&k, roll, true); /* lean into the turn */
    drawMesh(body, &k);
    for (int s = -1; s <= 1; s += 2) {
        w = k; /* rear */
        Mtx_Translate(&w, -0.55f, 0.30f, 0.62f * s, true);
        Mtx_RotateZ(&w, -spin, true);
        drawMesh(wR, &w);
        w = k; /* front (steers) */
        Mtx_Translate(&w, 0.55f, 0.24f, 0.55f * s, true);
        Mtx_RotateY(&w, -steer * 0.5f, true);
        Mtx_RotateZ(&w, -spin * 1.2f, true);
        drawMesh(wF, &w);
    }
}

static float adiff(float to, float from) {
    float d = to - from;
    while (d > PI) d -= 2 * PI;
    while (d < -PI) d += 2 * PI;
    return d;
}

static float trackDist(float x, float z) { return sqrtf((x / RX) * (x / RX) + (z / RZ) * (z / RZ)); }

/* ---------- particles (sparks, smoke, boost flames) ---------- */
typedef struct { float p[3], v[3], life, max, s0, s1; Col c; int smoke; } Part;
#define MAXP 96
static Part parts[MAXP];
static const Col SPARK_BLUE = {0.2f, 0.55f, 1.0f}, SPARK_ORANGE = {1.0f, 0.55f, 0.1f}, SPARK_PINK = {1.0f, 0.3f, 0.95f},
                 SMOKE = {0.75f, 0.75f, 0.78f}, FLAME_Y = {1.0f, 0.85f, 0.25f};

static void emit(V3 p, V3 v, float life, float s0, float s1, Col c, int smoke) {
    for (int i = 0; i < MAXP; i++)
        if (parts[i].life <= 0) {
            Part *q = &parts[i];
            q->p[0] = p.x; q->p[1] = p.y; q->p[2] = p.z;
            q->v[0] = v.x; q->v[1] = v.y; q->v[2] = v.z;
            q->life = q->max = life; q->s0 = s0; q->s1 = s1; q->c = c; q->smoke = smoke;
            return;
        }
}
static void updateParts(void) {
    for (int i = 0; i < MAXP; i++) {
        Part *q = &parts[i];
        if (q->life <= 0) continue;
        q->p[0] += q->v[0]; q->p[1] += q->v[1]; q->p[2] += q->v[2];
        if (q->smoke) { q->v[0] *= 0.95f; q->v[2] *= 0.95f; }
        else q->v[1] -= 0.012f;
        if (q->p[1] < 0.05f) { q->p[1] = 0.05f; q->v[1] = 0; }
        q->life -= 1;
    }
}
static void vtx(V3 p, V3 n, Col k) {
    if (M->n >= M->cap) return;
    Vtx *o = &M->v[M->n++];
    o->p[0] = p.x; o->p[1] = p.y; o->p[2] = p.z;
    o->n[0] = n.x; o->n[1] = n.y; o->n[2] = n.z;
    o->c[0] = k.r; o->c[1] = k.g; o->c[2] = k.b;
}
/* camera-facing quad; normal chosen by the caller so it is fully lit */
static void bquad(V3 c, V3 R, V3 U, float s, Col k, V3 n) {
    V3 a = sub(sub(c, mul(R, s)), mul(U, s)), b = sub(add(c, mul(R, s)), mul(U, s));
    V3 d = add(add(c, mul(R, s)), mul(U, s)), e = add(sub(c, mul(R, s)), mul(U, s));
    vtx(a, n, k); vtx(b, n, k); vtx(d, n, k);
    vtx(a, n, k); vtx(d, n, k); vtx(e, n, k);
}
static V3 wheelPos(float x, float y, float z, float yaw, float lx, float ly, float lz) {
    float c = cosf(yaw), s = sinf(yaw);
    return P(x + c * lx - s * lz, y + ly, z + s * lx + c * lz);
}

/* ---------- sound (original synthesized effects; silent if DSP firmware is missing) ---------- */
#define SR 22050
static s16 *sfxBuf[5];
static int sfxLen[5], audioOK;
static ndspWaveBuf sfxWb[5];

static void audioInit(void) {
    audioOK = 0;
    if (R_FAILED(ndspInit())) return;
    ndspSetOutputMode(NDSP_OUTPUT_STEREO);
    sfxLen[0] = SR; sfxLen[1] = sfxLen[2] = sfxLen[3] = SR / 5; sfxLen[4] = SR * 7 / 10;
    for (int ch = 0; ch < 5; ch++) {
        sfxBuf[ch] = linearAlloc(sfxLen[ch] * sizeof(s16));
        if (!sfxBuf[ch]) return;
        ndspChnReset(ch);
        ndspChnSetInterp(ch, NDSP_INTERP_LINEAR);
        ndspChnSetRate(ch, SR);
        ndspChnSetFormat(ch, NDSP_FORMAT_MONO_PCM16);
        float mix[12] = {0};
        mix[0] = mix[1] = 0.6f;
        ndspChnSetMix(ch, mix);
    }
    float lp = 0;
    for (int i = 0; i < SR; i++) { /* tire squeal-ish loop: filtered noise + low hum */
        float t = (float)i / SR;
        lp += 0.2f * ((rnd() * 2 - 1) - lp);
        sfxBuf[0][i] = (s16)((lp * 0.8f + 0.18f * sinf(2 * PI * 110 * t) + 0.06f * sinf(2 * PI * 330 * t)) * 7000);
    }
    float fr[3] = {880, 1175, 1568}; /* level-up pings: blue, orange, pink */
    for (int l = 0; l < 3; l++)
        for (int i = 0; i < sfxLen[l + 1]; i++) {
            float t = (float)i / SR, e = expf(-t * 16);
            sfxBuf[l + 1][i] = (s16)((sinf(2 * PI * fr[l] * t) + 0.4f * sinf(4 * PI * fr[l] * t)) * e * 9000);
        }
    lp = 0;
    for (int i = 0; i < sfxLen[4]; i++) { /* boost whoosh */
        float t = (float)i / SR, u = t / 0.7f, e = sinf(PI * u);
        lp += (0.05f + 0.45f * u) * ((rnd() * 2 - 1) - lp);
        sfxBuf[4][i] = (s16)((lp * 1.6f + 0.2f * sinf(2 * PI * (180 + 700 * u) * t)) * e * 9000);
    }
    for (int ch = 0; ch < 5; ch++) DSP_FlushDataCache(sfxBuf[ch], sfxLen[ch] * sizeof(s16));
    memset(&sfxWb[0], 0, sizeof(ndspWaveBuf));
    sfxWb[0].data_vaddr = sfxBuf[0]; sfxWb[0].nsamples = sfxLen[0]; sfxWb[0].looping = true;
    ndspChnWaveBufAdd(0, &sfxWb[0]);
    ndspChnSetPaused(0, true);
    audioOK = 1;
}
static void playSfx(int ch) { /* 1..3 level pings, 4 boost */
    if (!audioOK) return;
    ndspChnWaveBufClear(ch);
    memset(&sfxWb[ch], 0, sizeof(ndspWaveBuf));
    sfxWb[ch].data_vaddr = sfxBuf[ch]; sfxWb[ch].nsamples = sfxLen[ch];
    ndspChnWaveBufAdd(ch, &sfxWb[ch]);
}

/* drift charge levels: blue / orange / pink */
static const float LV_T[4] = {0, 45, 110, 200};   /* frames of charge needed */
static const int LV_F[4] = {0, 36, 66, 100};       /* boost length in frames */
static const float LV_S[4] = {0, 1.0f, 1.12f, 1.25f}; /* boost speed */

int main(void) {
    gfxInitDefault();
    C3D_Init(C3D_DEFAULT_CMDBUF_SIZE);
    consoleInit(GFX_BOTTOM, NULL);

    C3D_RenderTarget *top = C3D_RenderTargetCreate(240, 400, GPU_RB_RGBA8, GPU_RB_DEPTH24_STENCIL8);
    C3D_RenderTargetSetOutput(top, GFX_TOP, GFX_LEFT, DISPLAY_TRANSFER_FLAGS);

    DVLB_s *dvlb = DVLB_ParseFile((u32 *)vshader_shbin, vshader_shbin_size);
    shaderProgram_s prog;
    shaderProgramInit(&prog);
    shaderProgramSetVsh(&prog, &dvlb->DVLE[0]);
    C3D_BindProgram(&prog);
    uLoc_proj = shaderInstanceGetUniformLocation(prog.vertexShader, "projection");
    uLoc_mv = shaderInstanceGetUniformLocation(prog.vertexShader, "modelView");

    C3D_AttrInfo *ai = C3D_GetAttrInfo();
    AttrInfo_Init(ai);
    AttrInfo_AddLoader(ai, 0, GPU_FLOAT, 3);
    AttrInfo_AddLoader(ai, 1, GPU_FLOAT, 3);
    AttrInfo_AddLoader(ai, 2, GPU_FLOAT, 3);

    C3D_TexEnv *env = C3D_GetTexEnv(0);
    C3D_TexEnvInit(env);
    C3D_TexEnvSrc(env, C3D_Both, GPU_PRIMARY_COLOR, 0, 0);
    C3D_TexEnvFunc(env, C3D_Both, GPU_REPLACE);
    C3D_CullFace(GPU_CULL_NONE);

    Mesh world, kartP, kartR, wheelF, wheelR, dyn[2];
    mesh_init(&world, 20000);
    mesh_init(&kartP, 9000);
    mesh_init(&kartR, 9000);
    mesh_init(&wheelF, 800);
    mesh_init(&wheelR, 800);
    mesh_init(&dyn[0], MAXP * 6);
    mesh_init(&dyn[1], MAXP * 6);
    audioInit();
    buildWorld(&world);
    buildKart(&kartP, GREEN_ACC, SHIRT_R);
    buildKart(&kartR, BLUE_ACC, SHIRT_B);
    buildWheel(&wheelF, 0.24f, 0.09f);
    buildWheel(&wheelR, 0.30f, 0.11f);

    Mtx_PerspTilt(&proj, C3D_AngleFromDegrees(60.0f), C3D_AspectRatioTop, 0.3f, 1600.0f, false);

    float x, z, h, vh, camH, visYaw, roll, speed, progress, lastA, rivalA, spin, rspin;
    float ky, vy, fov, lastRoadA, shake, charge, boostSpeed, pull, boostK, ax, ay, az;
    int boostFrames, frames, result, driftDir, offFrames, level, prevDrift, cur = 0;
    V3 camUp;

restart:
    x = RX * 0.96f; z = 0; h = vh = camH = visYaw = PI / 2; speed = 0; progress = 0; lastA = lastRoadA = 0;
    rivalA = 0; spin = rspin = 0; ky = vy = shake = roll = charge = boostSpeed = pull = boostK = 0; fov = 58.0f;
    boostFrames = frames = result = driftDir = offFrames = level = prevDrift = 0;
    ax = x; ay = 0; az = z; camUp = P(0, 1, 0);
    for (int i = 0; i < MAXP; i++) parts[i].life = 0;
    consoleClear();

    while (aptMainLoop()) {
        hidScanInput();
        u32 down = hidKeysDown(), held = hidKeysHeld();
        circlePosition pad;
        hidCircleRead(&pad);
        if (down & KEY_START) break;
        if (down & KEY_SELECT) goto restart;

        float steer = pad.dx / 156.0f;
        if (steer > 1) steer = 1;
        if (steer < -1) steer = -1;
        if (fabsf(steer) < 0.15f) steer = 0;

        /* hop (L) + gravity */
        if ((down & KEY_L) && ky <= 0.001f) vy = 0.17f;
        vy -= 0.011f;
        ky += vy;
        if (ky <= 0) { ky = 0; vy = 0; }
        int grounded = ky <= 0.001f;

        /* ---- drift: start with R + steering, charge, release for a boost ---- */
        int newLevel = level, released = 0;
        if (!driftDir) {
            if ((held & KEY_R) && steer != 0 && speed > 0.3f && grounded) {
                driftDir = steer > 0 ? 1 : -1;
                charge = 0; level = newLevel = 0;
                vy = 0.09f; /* small hop into the drift */
            }
        } else if (!(held & KEY_R) || speed < 0.25f) {
            if (level > 0) { boostFrames = LV_F[level]; boostSpeed = LV_S[level]; playSfx(4); }
            driftDir = 0; charge = 0; level = newLevel = 0;
            h = vh; /* straighten out along the travel direction; the model eases there */
            released = 1;
        }
        if (driftDir) {
            charge += (steer * driftDir > 0.3f) ? 1.4f : 1.0f; /* steering into the turn charges faster */
            newLevel = charge >= LV_T[3] ? 3 : charge >= LV_T[2] ? 2 : charge >= LV_T[1] ? 1 : 0;
        }

        /* ---- speed ---- */
        if (held & KEY_A) speed += 0.012f;
        if (held & KEY_B) speed -= 0.02f;
        speed *= 0.985f;
        if (boostFrames > 0) { boostFrames--; speed += (boostSpeed - speed) * 0.3f; }
        if (speed < -0.15f) speed = -0.15f;

        /* ---- steering ---- */
        float f = fmaxf(-1.0f, fminf(speed / 0.25f, 1.0f));
        if (driftDir) {
            /* the travel direction follows a controlled arc; steering tightens or widens it */
            vh += driftDir * 0.03f * (1.0f + 0.5f * steer * driftDir) * f;
            /* the kart points into the turn, steering adjusts the angle */
            h += adiff(vh + driftDir * (0.52f + 0.18f * steer * driftDir), h) * 0.25f;
        } else {
            h += steer * 0.03f * f;
            if (speed <= 0.02f) vh = h;
            else vh += adiff(h, vh) * (grounded ? 0.35f : 0.05f);
        }
        visYaw += adiff(h, visYaw) * 0.3f;
        float rollT = driftDir ? driftDir * 0.13f : steer * 0.05f * fminf(fabsf(speed) / 0.8f, 1.0f);
        roll += (rollT - roll) * 0.15f;

        x += cosf(vh) * speed;
        z += sinf(vh) * speed;
        spin += speed / 0.3f;

        /* barrier collision: push back inside and bounce */
        float d = trackDist(x, z);
        if ((d > 1.22f || d < 0.78f) && d > 0.0001f) {
            float lim = d > 1.0f ? 1.22f : 0.78f;
            x *= lim / d;
            z *= lim / d;
            float nx = x / (RX * RX), nz = z / (RZ * RZ);
            float nl = sqrtf(nx * nx + nz * nz);
            nx /= nl; nz /= nl;
            if (lim < 1.0f) { nx = -nx; nz = -nz; }
            if (speed > 0) {
                float vx = cosf(vh) * speed, vz = sinf(vh) * speed;
                float into = vx * nx + vz * nz;
                if (into > 0) {
                    vx -= 1.5f * into * nx;
                    vz -= 1.5f * into * nz;
                    speed = sqrtf(vx * vx + vz * vz) * 0.8f;
                    vh = atan2f(vz, vx);
                    if (into > 0.2f) shake = 0.3f;
                }
            } else speed *= 0.5f;
            d = trackDist(x, z);
        }
        if ((d < 0.84f || d > 1.16f) && speed > 0.3f) speed *= 0.95f;

        /* rival position (bumping + drawing) */
        float rx = RX * 1.04f * cosf(rivalA), rz = RZ * 1.04f * sinf(rivalA);
        float bx = x - rx, bz = z - rz, bd = sqrtf(bx * bx + bz * bz);
        if (bd < 1.8f && bd > 0.001f) {
            x += bx / bd * (1.8f - bd) * 0.6f;
            z += bz / bd * (1.8f - bd) * 0.6f;
            speed *= 0.93f;
            shake = 0.15f;
        }

        /* track progress, safe spot, respawn */
        d = trackDist(x, z);
        float a = atan2f(z / RZ, x / RX);
        if (d > 0.88f && d < 1.12f) lastRoadA = a;
        offFrames = (d < 0.84f || d > 1.16f) ? offFrames + 1 : 0;
        if ((down & KEY_Y) || offFrames > 300) {
            x = RX * cosf(lastRoadA);
            z = RZ * sinf(lastRoadA);
            h = vh = camH = visYaw = atan2f(RZ * cosf(lastRoadA), -RX * sinf(lastRoadA));
            speed = 0; boostFrames = driftDir = offFrames = 0; charge = 0; level = newLevel = 0;
            ky = vy = roll = 0;
            ax = x; az = z; ay = 0;
            a = lastA = lastRoadA;
            d = 1.0f;
        }
        float da = adiff(a, lastA);
        lastA = a;
        if (d > 0.7f && d < 1.3f) progress += da;

        if (!result) {
            frames++;
            rivalA += 0.0085f;
            rspin += 0.65f / 0.3f;
            if (progress >= LAPS * 2 * PI) result = 1;
            else if (rivalA >= LAPS * 2 * PI) result = 2;
        }

        /* ---- effects: sparks, smoke, boost flames, sounds ---- */
        float cy = cosf(visYaw), sy = sinf(visYaw);
        if (newLevel > level) {
            playSfx(newLevel);
            Col bc = newLevel == 1 ? SPARK_BLUE : newLevel == 2 ? SPARK_ORANGE : SPARK_PINK;
            for (int sd = -1; sd <= 1; sd += 2)
                for (int k = 0; k < 6; k++)
                    emit(wheelPos(x, ky + 0.15f, z, visYaw, -0.55f, 0, 0.62f * sd),
                         P(-sy * sd * (0.05f + 0.12f * rnd()) - cy * 0.05f * rnd(), 0.10f + 0.12f * rnd(),
                           cy * sd * (0.05f + 0.12f * rnd()) - sy * 0.05f * rnd()), 22, 0.14f, 0, bc, 0);
        }
        level = newLevel;
        if (driftDir && grounded) {
            Col sc = level == 1 ? SPARK_BLUE : level == 2 ? SPARK_ORANGE : SPARK_PINK;
            for (int sd = -1; sd <= 1; sd += 2) {
                V3 wp = wheelPos(x, 0.12f, z, visYaw, -0.55f, 0, 0.62f * sd);
                if (level > 0)
                    for (int k = 0; k < 2; k++)
                        emit(wp, P(-sy * sd * (0.03f + 0.07f * rnd()) - cy * 0.05f * rnd(), 0.06f + 0.08f * rnd(),
                                   cy * sd * (0.03f + 0.07f * rnd()) - sy * 0.05f * rnd()), 12 + 8 * rnd(), 0.09f, 0, sc, 0);
                if (!(frames & 1)) emit(wp, P(-sy * sd * 0.02f, 0.02f + 0.02f * rnd(), cy * sd * 0.02f), 30, 0.12f, 0.40f, SMOKE, 1);
            }
        }
        if (boostFrames > 0)
            emit(wheelPos(x, ky + 0.35f, z, visYaw, -1.05f, 0, 0), P(-cy * 0.12f, 0.01f, -sy * 0.12f), 9, 0.17f, 0,
                 (frames & 1) ? FLAME_Y : SPARK_ORANGE, 0);
        updateParts();
        int driftSnd = driftDir && grounded;
        if (audioOK && driftSnd != prevDrift) ndspChnSetPaused(0, !driftSnd);
        prevDrift = driftSnd;
        (void)released;

        /* ---- chase camera (Mario Kart style framing) ----
           behind and above the kart, looking ahead so the kart sits low-middle on screen */
        float camTarget = driftDir ? vh + driftDir * 0.20f : h + 0.5f * adiff(vh, h);
        camH += adiff(camTarget, camH) * 0.2f;
        ax += (x - ax) * 0.28f;
        az += (z - az) * 0.28f;
        ay += (ky * 0.5f - ay) * 0.12f; /* jumps: follow half way, settle smoothly on landing */
        float pullT = ((held & KEY_A) && speed < 0.7f ? 0.25f : 0.0f) - ((held & KEY_B) && speed > 0.1f ? 0.35f : 0.0f);
        pull += (pullT - pull) * 0.08f;
        boostK += ((boostFrames > 0 ? (boostSpeed - 0.8f) / 0.45f : 0.0f) - boostK) * 0.12f;
        camUp = norm(add(mul(camUp, 0.9f), mul(P(0, 1, 0), 0.1f))); /* will follow the surface normal for wall riding */
        float bdist = 3.8f + fabsf(speed) * 0.5f + pull;
        if (bdist < 3.6f) bdist = 3.6f;
        V3 A = P(ax, ay, az), F0 = P(cosf(camH), 0, sinf(camH));
        V3 eye = add(sub(A, mul(F0, bdist)), mul(camUp, 2.0f));
        V3 at = add(add(A, mul(F0, 5.0f)), mul(camUp, 0.8f));
        /* keep the camera out of the barriers, scenery and ground */
        float de = trackDist(eye.x, eye.z);
        if (de > 1.2f) { eye.x *= 1.2f / de; eye.z *= 1.2f / de; }
        else if (de < 0.8f && de > 0.0001f) { eye.x *= 0.8f / de; eye.z *= 0.8f / de; }
        float dk = sqrtf((eye.x - x) * (eye.x - x) + (eye.z - z) * (eye.z - z));
        if (dk < 2.8f) eye.y += (2.8f - dk) * 0.6f;
        if (eye.y < 0.8f) eye.y = 0.8f;
        shake *= 0.85f;
        eye.y += sinf(frames * 3.0f) * shake * 0.4f;
        Mtx_LookAt(&view, FVec3_New(eye.x, eye.y, eye.z), FVec3_New(at.x, at.y, at.z), FVec3_New(camUp.x, camUp.y, camUp.z), false);
        fov += ((58.0f + 7.0f * boostK + (driftDir ? 2.0f : 0.0f)) - fov) * 0.1f;
        Mtx_PerspTilt(&proj, C3D_AngleFromDegrees(fov), C3D_AspectRatioTop, 0.3f, 1600.0f, false);

        /* billboard basis for particles */
        V3 Fc = norm(sub(at, eye)), Rc = norm(cross(Fc, camUp)), Uc = cross(Rc, Fc);
        V3 pn = add(add(mul(Rc, 0.36f), mul(Uc, 0.72f)), mul(Fc, -0.60f));
        M = &dyn[cur];
        M->n = 0;
        for (int i = 0; i < MAXP; i++) {
            Part *q = &parts[i];
            if (q->life <= 0) continue;
            float t = q->life / q->max;
            float sz = q->smoke ? q->s0 + (q->s1 - q->s0) * (1 - t) : q->s0 * t;
            Col pc = q->c;
            if (q->smoke) { float k = 0.5f + 0.5f * t; pc.r *= k; pc.g *= k; pc.b *= k; }
            bquad(P(q->p[0], q->p[1], q->p[2]), Rc, Uc, sz, pc, pn);
        }
        if (M->n > 0) mesh_done(M);

        C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
        C3D_RenderTargetClear(top, C3D_CLEAR_ALL, 0x6EB4FFFF, 0);
        C3D_FrameDrawOn(top);
        C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, uLoc_proj, &proj);

        C3D_Mtx id;
        Mtx_Identity(&id);
        drawMesh(&world, &id);

        float rh = atan2f(RZ * cosf(rivalA), -RX * sinf(rivalA));
        drawKart(&kartR, &wheelF, &wheelR, rx, 0, rz, rh, 0, 0, rspin);
        drawKart(&kartP, &wheelF, &wheelR, x, ky, z, visYaw, roll, steer, spin);
        if (M->n > 0) drawMesh(M, &id);
        cur ^= 1;
        C3D_FrameEnd(0);

        int lap = (int)(progress / (2 * PI)) + 1;
        if (lap < 1) lap = 1;
        if (lap > LAPS) lap = LAPS;
        printf("\x1b[1;2HMOTORVOLT: GEAR SHIFT");
        printf("\x1b[2;2HLap %d/%d   ", lap, LAPS);
        printf("\x1b[4;2HTime %.1f s   ", frames / 60.0f);
        printf("\x1b[6;2HSpeed %3d km/h   ", (int)(fabsf(speed) * 216));
        printf("\x1b[8;2H%s", !driftDir ? "                        " : level == 3 ? "DRIFT  PINK  (max)     " : level == 2 ? "DRIFT  ORANGE          " : level == 1 ? "DRIFT  BLUE            " : "DRIFT  charging...     ");
        printf("\x1b[10;2H%s", result == 1 ? "YOU WIN!" : result == 2 ? "YOU LOSE!" : "");
        printf("\x1b[24;2HA gas B brake L hop R drift");
        printf("\x1b[26;2HY respawn SEL restart START quit");
    }

    if (audioOK) ndspExit();
    C3D_Fini();
    gfxExit();
    return 0;
}
