/* 3D kart racer for Nintendo 3DS (devkitPro, libctru + citro3d).
   Every object is a real 3D mesh built in code: kart, wheels, driver,
   track, curbs, trees, start arch. Characters are intentionally blocky. */
#include <3ds.h>
#include <citro3d.h>
#include <math.h>
#include <stdio.h>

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

static void drawKart(Mesh *body, Mesh *wF, Mesh *wR, float x, float z, float yaw, float steer, float spin) {
    C3D_Mtx k, w;
    Mtx_Identity(&k);
    Mtx_Translate(&k, x, 0, z, true);
    Mtx_RotateY(&k, -yaw, true);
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

static float trackDist(float x, float z) { return sqrtf((x / RX) * (x / RX) + (z / RZ) * (z / RZ)); }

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

    Mesh world, kartP, kartR, wheelF, wheelR;
    mesh_init(&world, 20000);
    mesh_init(&kartP, 9000);
    mesh_init(&kartR, 9000);
    mesh_init(&wheelF, 800);
    mesh_init(&wheelR, 800);
    buildWorld(&world);
    buildKart(&kartP, GREEN_ACC, SHIRT_R);
    buildKart(&kartR, BLUE_ACC, SHIRT_B);
    buildWheel(&wheelF, 0.24f, 0.09f);
    buildWheel(&wheelR, 0.30f, 0.11f);

    Mtx_PerspTilt(&proj, C3D_AngleFromDegrees(60.0f), C3D_AspectRatioTop, 0.3f, 1600.0f, false);

    float x, z, h, speed, progress, lastA, rivalA, spin, rspin;
    int charge, boost, frames, result;

restart:
    x = RX * 0.96f; z = 0; h = PI / 2; speed = 0; progress = 0; lastA = 0;
    rivalA = 0; spin = rspin = 0; charge = boost = frames = result = 0;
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

        int drifting = (held & KEY_R) && steer != 0 && speed > 0.3f;
        if (drifting) charge++;
        else {
            if (charge > 45 && !(held & KEY_R)) boost = 60;
            if (!(held & KEY_R)) charge = 0;
        }

        if (held & KEY_A) speed += 0.012f;
        if (held & KEY_B) speed -= 0.02f;
        speed *= 0.985f;
        if (boost > 0) { boost--; speed = 1.2f; }
        float d = trackDist(x, z);
        if ((d < 0.84f || d > 1.16f) && speed > 0.3f) speed *= 0.95f;
        if (speed < -0.15f) speed = -0.15f;

        h += steer * (drifting ? 0.045f : 0.03f) * fminf(speed / 0.25f, 1.0f);
        x += cosf(h) * speed;
        z += sinf(h) * speed;
        spin += speed / 0.3f;

        float a = atan2f(z / RZ, x / RX), da = a - lastA;
        if (da > PI) da -= 2 * PI;
        if (da < -PI) da += 2 * PI;
        lastA = a;
        d = trackDist(x, z);
        if (d > 0.7f && d < 1.3f) progress += da;

        if (!result) {
            frames++;
            rivalA += 0.0085f;
            rspin += 0.65f / 0.3f;
            if (progress >= LAPS * 2 * PI) result = 1;
            else if (rivalA >= LAPS * 2 * PI) result = 2;
        }

        /* camera */
        Mtx_LookAt(&view, FVec3_New(x - cosf(h) * 7.0f, 3.2f, z - sinf(h) * 7.0f),
                   FVec3_New(x + cosf(h) * 6.0f, 1.0f, z + sinf(h) * 6.0f), FVec3_New(0, 1, 0), false);

        C3D_FrameBegin(C3D_FRAME_SYNCDRAW);
        C3D_RenderTargetClear(top, C3D_CLEAR_ALL, 0x6EB4FFFF, 0);
        C3D_FrameDrawOn(top);
        C3D_FVUnifMtx4x4(GPU_VERTEX_SHADER, uLoc_proj, &proj);

        C3D_Mtx id;
        Mtx_Identity(&id);
        drawMesh(&world, &id);

        float rx = RX * 1.04f * cosf(rivalA), rz = RZ * 1.04f * sinf(rivalA);
        float rh = atan2f(RZ * cosf(rivalA), -RX * sinf(rivalA));
        drawKart(&kartR, &wheelF, &wheelR, rx, rz, rh, 0, rspin);
        drawKart(&kartP, &wheelF, &wheelR, x, z, h + (drifting ? steer * 0.35f : 0), steer, spin);
        C3D_FrameEnd(0);

        int lap = (int)(progress / (2 * PI)) + 1;
        if (lap < 1) lap = 1;
        if (lap > LAPS) lap = LAPS;
        printf("\x1b[1;2HMOTORVOLT: GEAR SHIFT");
        printf("\x1b[2;2HLap %d/%d   ", lap, LAPS);
        printf("\x1b[4;2HTime %.1f s   ", frames / 60.0f);
        printf("\x1b[6;2HSpeed %3d km/h   ", (int)(fabsf(speed) * 216));
        printf("\x1b[8;2H%s", charge > 45 ? "BOOST READY - release R" : "                       ");
        printf("\x1b[10;2H%s", result == 1 ? "YOU WIN!" : result == 2 ? "YOU LOSE!" : "");
        printf("\x1b[24;2HA gas  B brake  R drift");
        printf("\x1b[26;2HSELECT restart  START quit");
    }

    C3D_Fini();
    gfxExit();
    return 0;
}
