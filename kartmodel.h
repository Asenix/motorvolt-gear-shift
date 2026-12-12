/* kartmodel.h - detailed electric go-kart model for MOTORVOLT: GEAR SHIFT.
   Proportions are taken from the reference photos (side, top, rear and 3/4 views).
   Surfaces are lofted cross-sections with smooth per-vertex normals, frame members
   are swept tubes, and wheels are revolved profiles. Forward = +x, up = +y, right = +z.
   Requires (from main): V3, Col, Mesh, M, P/add/sub/mul/cross/norm, tri, quad, hex, box,
   beam, cyl, mesh_done, PI, and the colour constants. */

static int gHi = 1; /* 1 = full detail (player), 0 = reduced detail (rival) */
#define NS(hi, lo) (gHi ? (hi) : (lo))

/* chibi proportions (concept art): short, wide, big chunky wheels */
#define RSH (-0.05f) /* rear group moves back */
#define FSH 0.08f    /* front group moves forward */
#define RW_X (-0.47f)
#define RW_R 0.27f
#define RW_Y 0.27f
#define RW_Z 0.55f
#define RW_HW 0.105f
#define FW_X 0.42f
#define FW_R 0.23f
#define FW_Y 0.23f
#define FW_Z 0.55f
#define FW_HW 0.095f
#define KREAR (-0.95f)

static const Col KCH = {0.15f, 0.13f, 0.13f}, KGM = {0.30f, 0.28f, 0.29f}, KGM2 = {0.42f, 0.40f, 0.41f}, KSIL = {0.74f, 0.72f, 0.72f},
                 KBLK = {0.05f, 0.05f, 0.055f}, KTIRE = {0.11f, 0.11f, 0.12f}, KDARK = {0.08f, 0.08f, 0.09f},
                 KWHITE = {0.95f, 0.95f, 0.95f}, KSKIN = {0.97f, 0.80f, 0.62f}, KEYE = {0.07f, 0.06f, 0.06f},
                 KHAIR_P = {0.17f, 0.12f, 0.11f}, KHAIR_R = {0.55f, 0.34f, 0.14f};

static Col lerpc(Col a, Col b, float t) { Col c = {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t}; return c; }

static void vn(V3 p, V3 n, Col k) {
    if (M->n >= M->cap) return;
    Vtx *o = &M->v[M->n++];
    o->p[0] = p.x; o->p[1] = p.y; o->p[2] = p.z;
    o->n[0] = n.x; o->n[1] = n.y; o->n[2] = n.z;
    o->c[0] = k.r; o->c[1] = k.g; o->c[2] = k.b;
}

#define GM_MAX 1100
/* Smooth surface from a grid of points: nu rows (along the length) x nv points per row.
   closedV: each row is a closed ring. closedU: the last row repeats the first. */
static void gridMesh(const V3 *p, int nu, int nv, int closedV, int closedU, Col k0, Col k1, int capA, int capB) {
    static V3 nrm[GM_MAX];
    if (nu * nv > GM_MAX) return;
    for (int i = 0; i < nu; i++)
        for (int j = 0; j < nv; j++) {
            int i0, i1, jm, jp;
            if (closedU) { i0 = i > 0 ? i - 1 : nu - 2; i1 = i < nu - 1 ? i + 1 : 1; }
            else { i0 = i > 0 ? i - 1 : 0; i1 = i < nu - 1 ? i + 1 : nu - 1; }
            if (closedV) { jm = (j + nv - 1) % nv; jp = (j + 1) % nv; }
            else { jm = j > 0 ? j - 1 : 0; jp = j < nv - 1 ? j + 1 : nv - 1; }
            nrm[i * nv + j] = norm(cross(sub(p[i1 * nv + j], p[i0 * nv + j]), sub(p[i * nv + jp], p[i * nv + jm])));
        }
    int jmax = closedV ? nv : nv - 1;
    for (int i = 0; i < nu - 1; i++) {
        Col ca = lerpc(k0, k1, (float)i / (nu - 1)), cb = lerpc(k0, k1, (float)(i + 1) / (nu - 1));
        for (int j = 0; j < jmax; j++) {
            int j2 = (j + 1) % nv;
            int a = i * nv + j, b = (i + 1) * nv + j, c = (i + 1) * nv + j2, d = i * nv + j2;
            vn(p[a], nrm[a], ca); vn(p[b], nrm[b], cb); vn(p[c], nrm[c], cb);
            vn(p[a], nrm[a], ca); vn(p[c], nrm[c], cb); vn(p[d], nrm[d], ca);
        }
    }
    if (closedV) {
        for (int e = 0; e < 2; e++) {
            if (!(e ? capB : capA)) continue;
            int row = e ? nu - 1 : 0;
            V3 cen = P(0, 0, 0);
            for (int j = 0; j < nv; j++) cen = add(cen, p[row * nv + j]);
            cen = mul(cen, 1.0f / nv);
            for (int j = 0; j < nv; j++) {
                V3 a = p[row * nv + j], b = p[row * nv + (j + 1) % nv];
                if (e) tri(cen, b, a, k1); else tri(cen, a, b, k0);
            }
        }
    }
}

static void ringSE(V3 *out, int n, V3 c, V3 ax, V3 ay, float hw, float hh, float ex) {
    for (int i = 0; i < n; i++) {
        float a = 2 * PI * i / n, cs = cosf(a), sn = sinf(a);
        float x = copysignf(powf(fabsf(cs), 2.0f / ex), cs), y = copysignf(powf(fabsf(sn), 2.0f / ex), sn);
        out[i] = add(c, add(mul(ax, x * hw), mul(ay, y * hh)));
    }
}

/* loft rounded cross-sections (superellipses) along a path that runs mostly along x */
static void loftPath(const V3 *c, const float *hw, const float *hh, const float *ex, int ns, int nr, Col k0, Col k1, int caps) {
    static V3 pts[GM_MAX];
    if (ns * nr > GM_MAX) return;
    for (int i = 0; i < ns; i++) {
        V3 t = norm(sub(c[i + 1 < ns ? i + 1 : i], c[i > 0 ? i - 1 : i]));
        V3 lat = norm(cross(t, P(0, 1, 0)));
        V3 up = cross(lat, t);
        ringSE(&pts[i * nr], nr, c[i], lat, up, hw[i], hh[i], ex[i]);
    }
    gridMesh(pts, ns, nr, 1, 0, k0, k1, caps, caps);
}

/* tube swept along a polyline; ref must not be parallel to the path */
static void tubePath(const V3 *p, int n, int closed, float r, int sides, V3 ref, Col k) {
    static V3 pts[GM_MAX];
    int nu = closed ? n + 1 : n;
    if (nu * sides > GM_MAX) return;
    for (int i = 0; i < nu; i++) {
        int ii = i % n;
        V3 t;
        if (closed) t = sub(p[(ii + 1) % n], p[(ii + n - 1) % n]);
        else t = sub(p[ii + 1 < n ? ii + 1 : ii], p[ii > 0 ? ii - 1 : ii]);
        t = norm(t);
        V3 N = norm(cross(t, ref)), B = cross(t, N);
        for (int s = 0; s < sides; s++) {
            float a = 2 * PI * s / sides;
            pts[i * sides + s] = add(p[ii], add(mul(N, r * cosf(a)), mul(B, r * sinf(a))));
        }
    }
    gridMesh(pts, nu, sides, 1, closed, k, k, !closed, !closed);
}
static void tube2(V3 a, V3 b, float r, int sides, Col k) {
    V3 d = norm(sub(b, a));
    V3 ref = fabsf(d.y) > 0.9f ? P(1, 0, 0) : P(0, 1, 0);
    V3 pp[2] = {a, b};
    tubePath(pp, 2, 0, r, sides, ref, k);
}

/* surface of revolution about the z axis (profile = radius, z) */
static void revolve(const float *pr, const float *pz, int np, int nseg, Col k, float tintAlt) {
    static V3 pts[GM_MAX];
    if ((nseg + 1) * np > GM_MAX) return;
    for (int i = 0; i <= nseg; i++) {
        float a = 2 * PI * (i % nseg) / nseg, c = cosf(a), s = sinf(a);
        for (int j = 0; j < np; j++) pts[i * np + j] = P(pr[j] * c, pr[j] * s, pz[j]);
    }
    (void)tintAlt;
    gridMesh(pts, nseg + 1, np, 0, 1, k, k, 0, 0);
}
static void disc(float r0, float r1, float z, int nseg, Col k) { /* flat annulus facing +-z */
    for (int i = 0; i < nseg; i++) {
        float a0 = 2 * PI * i / nseg, a1 = 2 * PI * (i + 1) / nseg;
        quad(P(r0 * cosf(a0), r0 * sinf(a0), z), P(r1 * cosf(a0), r1 * sinf(a0), z),
             P(r1 * cosf(a1), r1 * sinf(a1), z), P(r0 * cosf(a1), r0 * sinf(a1), z), k);
    }
}

/* ---------- helpers for the chibi head ---------- */
static float sp(float v, float e) { return copysignf(powf(fabsf(v), e), v); }
static V3 sePt(V3 C, float rx, float ry, float rz, float e, float th, float ph) {
    return P(C.x + rx * sp(cosf(th), e) * sp(cosf(ph), e), C.y + ry * sp(sinf(th), e), C.z + rz * sp(cosf(th), e) * sp(sinf(ph), e));
}
static void superEllipsoid(V3 C, float rx, float ry, float rz, float e, int nu, int nv, Col k) {
    static V3 pts[GM_MAX];
    if (nu * nv > GM_MAX) return;
    for (int i = 0; i < nu; i++)
        for (int j = 0; j < nv; j++) pts[i * nv + j] = sePt(C, rx, ry, rz, e, -PI / 2 + PI * i / (nu - 1), 2 * PI * j / nv);
    gridMesh(pts, nu, nv, 1, 0, k, k, 0, 0);
}
/* hair cap: covers the top and back of the head, stops above the eyes at the front */
static void hairCap(V3 C, float rx, float ry, float rz, float e, int nu, int nv, Col k) {
    static V3 pts[GM_MAX];
    if (nu * nv > GM_MAX) return;
    for (int j = 0; j < nv; j++) {
        float ph = 2 * PI * j / nv, cf = cosf(ph);
        float thmin = (cf >= 0 ? -20.0f + 46.0f * cf : -20.0f + 25.0f * cf) * PI / 180.0f;
        for (int i = 0; i < nu; i++) {
            float t = (float)i / (nu - 1);
            pts[i * nv + j] = sePt(C, rx, ry, rz, e, thmin + (PI / 2 - thmin) * t, ph);
        }
    }
    gridMesh(pts, nu, nv, 1, 0, k, k, 0, 0);
}
static void spike(V3 base, V3 dir, float len, float rad, Col k) {
    V3 t = norm(dir), a = norm(cross(t, fabsf(t.y) > 0.9f ? P(1, 0, 0) : P(0, 1, 0))), b = cross(t, a);
    V3 tip = add(base, mul(t, len));
    const int n = 5;
    for (int i = 0; i < n; i++) {
        float a0 = 2 * PI * i / n, a1 = 2 * PI * (i + 1) / n;
        V3 p0 = add(base, add(mul(a, rad * cosf(a0)), mul(b, rad * sinf(a0))));
        V3 p1 = add(base, add(mul(a, rad * cosf(a1)), mul(b, rad * sinf(a1))));
        tri(tip, p0, p1, k);
    }
}
/* point on the front of the head at local (y, z) */
static V3 facePt(V3 C, float rx, float ry, float rz, float e, float y, float z, float lift) {
    float n = 2.0f / e, v = 1.0f - powf(fabsf(y / ry), n) - powf(fabsf(z / rz), n);
    if (v < 0.001f) v = 0.001f;
    return P(C.x + rx * powf(v, 1.0f / n) + lift, C.y + y, C.z + z);
}

/* ---------- wheels: chunky rounded tires with a dished face ---------- */
static void buildWheel(Mesh *m, float R, float hw, int rear) {
    M = m;
    int seg = NS(28, 14);
    if (gHi) {
        static const float fr[12] = {0.62f, 0.74f, 0.88f, 0.97f, 0.995f, 1.0f, 1.0f, 0.995f, 0.97f, 0.88f, 0.74f, 0.62f};
        static const float fz[12] = {-0.86f, -0.98f, -1.0f, -0.92f, -0.66f, -0.34f, 0.34f, 0.66f, 0.92f, 1.0f, 0.98f, 0.86f};
        float pr[12], pz[12];
        for (int i = 0; i < 12; i++) { pr[i] = fr[i] * R; pz[i] = fz[i] * hw; }
        revolve(pr, pz, 12, seg, KTIRE, 0);
    } else {
        static const float fr[6] = {0.64f, 0.88f, 1.0f, 1.0f, 0.88f, 0.64f};
        static const float fz[6] = {-0.88f, -1.0f, -0.55f, 0.55f, 1.0f, 0.88f};
        float pr[6], pz[6];
        for (int i = 0; i < 6; i++) { pr[i] = fr[i] * R; pz[i] = fz[i] * hw; }
        revolve(pr, pz, 6, seg, KTIRE, 0);
    }
    for (int side = -1; side <= 1; side += 2) {
        float zf = side * hw * 0.90f;
        disc(0.02f * R, 0.64f * R, zf, seg, (Col){0.19f, 0.19f, 0.21f});
        disc(0.02f * R, 0.34f * R, zf + side * 0.002f, seg, KDARK);
        if (gHi) disc(0.34f * R, 0.40f * R, zf + side * 0.002f, seg, KBLK);
        (void)rear;
    }
    cyl(0, 0, 0, 0.10f * R, hw * 1.02f, NS(10, 6), (Col){0.45f, 0.44f, 0.46f}); /* hub nut */
    mesh_done(m);
}

/* stretch the kart: rear part shifts back, front part shifts forward, the middle blends */
static float kx(float x) {
    if (x <= -0.15f) return x + RSH;
    if (x >= 0.35f) return x + FSH;
    return x + RSH + (FSH - RSH) * (x + 0.15f) / 0.50f;
}
static void remapX(int a, int b) {
    for (int i = a; i < b; i++) M->v[i].p[0] = kx(M->v[i].p[0]);
}
static void shiftX(int a, int b, float dx) {
    for (int i = a; i < b; i++) M->v[i].p[0] += dx;
}

/* ---------- the chibi kart + chibi racer ---------- */
static void buildKart(Mesh *m, Col ac, Col hair) {
    M = m;
    const int nr = NS(16, 10), sd = NS(8, 5);
    const Col suit = {0.07f, 0.07f, 0.08f};
    const int v0 = M->n;

    /* floor + rails */
    loftPath((V3[]){P(-0.60f, 0.12f, 0), P(0.10f, 0.12f, 0), P(0.78f, 0.13f, 0)}, (float[]){0.30f, 0.30f, 0.26f},
             (float[]){0.012f, 0.012f, 0.012f}, (float[]){4, 4, 4}, 3, 8, KDARK, KDARK, 1);
    for (int s = -1; s <= 1; s += 2) tube2(P(-0.55f, 0.15f, 0.27f * s), P(0.60f, 0.15f, 0.27f * s), 0.02f, sd, KBLK);

    /* rear shell + rear panel + lime fender stripes */
    loftPath((V3[]){P(-0.80f, 0.38f, 0), P(-0.76f, 0.40f, 0), P(-0.55f, 0.42f, 0), P(-0.30f, 0.40f, 0)},
             (float[]){0.20f, 0.27f, 0.30f, 0.28f}, (float[]){0.17f, 0.22f, 0.25f, 0.22f}, (float[]){2.6f, 2.7f, 2.8f, 2.8f}, 4, nr, KCH, KCH, 1);
    box(-0.805f, 0.36f, 0, 0.008f, 0.12f, 0.12f, KBLK);
    box(-0.795f, 0.60f, 0, 0.008f, 0.018f, 0.05f, (Col){0.85f, 0.08f, 0.08f});
    for (int s = -1; s <= 1; s += 2) {
        float z = 0.304f * s;
        quad(P(-0.60f, 0.30f, z), P(-0.52f, 0.30f, z), P(-0.48f, 0.50f, z), P(-0.56f, 0.50f, z), ac);
    }

    /* seat: cushion, tall dark back, gray side panels */
    loftPath((V3[]){P(-0.40f, 0.31f, 0), P(-0.20f, 0.31f, 0), P(-0.02f, 0.30f, 0)}, (float[]){0.19f, 0.19f, 0.16f},
             (float[]){0.035f, 0.035f, 0.03f}, (float[]){3, 3, 3}, 3, nr, KBLK, KBLK, 1);
    loftPath((V3[]){P(-0.34f, 0.32f, 0), P(-0.44f, 0.50f, 0), P(-0.52f, 0.66f, 0), P(-0.56f, 0.74f, 0)}, (float[]){0.20f, 0.21f, 0.21f, 0.19f},
             (float[]){0.06f, 0.06f, 0.055f, 0.05f}, (float[]){3.2f, 3.2f, 3.2f, 3.2f}, 4, nr, KBLK, KCH, 1);
    for (int s = -1; s <= 1; s += 2) box(-0.40f, 0.46f, 0.215f * s, 0.05f, 0.15f, 0.02f, KGM);

    /* big rear wing: wide chunky plate with lime end bars, thick struts, end plates */
    {
        const int ns = NS(9, 5), nv = NS(10, 6);
        static V3 w[100];
        for (int i = 0; i < ns; i++) {
            float zz = -0.56f + 1.12f * i / (ns - 1), u = fabsf(zz) / 0.56f;
            float le_y = 0.80f + 0.04f * powf(u, 1.6f), chord = 0.30f - 0.03f * u;
            for (int j = 0; j < nv; j++) {
                float a = 2 * PI * j / nv, al = 0.5f * (1 - cosf(a)), th = 0.5f * 0.05f * sinf(a) * (1 - 0.3f * al);
                w[i * nv + j] = P(-0.58f - 0.98f * chord * al + 0.20f * th, le_y + 0.20f * chord * al + 0.98f * th, zz);
            }
        }
        gridMesh(w, ns, nv, 1, 0, KBLK, KBLK, 1, 1);
        for (int s = -1; s <= 1; s += 2) {
            float z0 = 0.34f * s, z1 = 0.54f * s, c0 = 0.30f - 0.03f * (0.34f / 0.56f), c1 = 0.30f - 0.03f * (0.54f / 0.56f);
            float y0 = 0.80f + 0.04f * powf(0.34f / 0.56f, 1.6f), y1 = 0.80f + 0.04f * powf(0.54f / 0.56f, 1.6f), up = 0.026f;
            #define LP(c, y, al) P(-0.58f - 0.98f * (c) * (al) + 0.20f * up, (y) + 0.20f * (c) * (al) + 0.98f * up, 0)
            V3 a = LP(c0, y0, 0.18f), b = LP(c0, y0, 0.88f), c = LP(c1, y1, 0.74f), d = LP(c1, y1, 0.06f);
            a.z = b.z = z0; c.z = d.z = z1;
            quad(a, b, c, d, ac);
            float zz = 0.575f * s;
            quad(P(-0.54f, 0.72f, zz), P(-0.90f, 0.76f, zz), P(-0.90f, 0.90f + 0.0f, zz), P(-0.54f, 0.90f, zz), KCH);
            beam(P(-0.60f, 0.62f, 0.17f * s), P(-0.68f, 0.78f, 0.24f * s), 0.032f, KGM);
        }
    }

    /* side pods: angular gray blocks with a slanted lime bar */
    for (int s = -1; s <= 1; s += 2) {
        V3 pd[8] = {P(-0.34f, 0.12f, 0.29f * s), P(-0.34f, 0.12f, 0.44f * s), P(0.30f, 0.12f, 0.44f * s), P(0.30f, 0.12f, 0.29f * s),
                    P(-0.30f, 0.30f, 0.31f * s), P(-0.30f, 0.30f, 0.43f * s), P(0.14f, 0.26f, 0.43f * s), P(0.14f, 0.26f, 0.31f * s)};
        hex(pd, KGM2);
        float z = 0.444f * s;
        quad(P(-0.02f, 0.15f, z), P(0.06f, 0.15f, z), P(0.10f, 0.27f, z), P(0.02f, 0.27f, z), ac);
    }

    /* wide black bumper wing with lime slanted bars */
    {
        const int ns = 13;
        static V3 b[13 * 8];
        static const float fx[8] = {0.00f, 0.00f, 0.15f, 0.80f, 1.00f, 1.00f, 0.92f, 0.40f};
        static const float fy[8] = {0.100f, 0.200f, 0.235f, 0.235f, 0.190f, 0.140f, 0.105f, 0.100f};
        for (int i = 0; i < ns; i++) {
            float zz = -0.66f + 1.32f * i / (ns - 1), u = fabsf(zz) / 0.66f, bow = 1 - u * u;
            float lex = 0.74f + 0.16f * bow, dep = 0.14f + 0.18f * bow, rear = lex - dep;
            for (int j = 0; j < 8; j++) b[i * 8 + j] = P(rear + fx[j] * dep, fy[j] + ((j == 2 || j == 3) ? 0.02f * bow : 0), zz);
        }
        gridMesh(b, ns, 8, 1, 0, KBLK, KBLK, 1, 1);
        for (int s = -1; s <= 1; s += 2) {
            float y0 = 0.235f + 0.02f * (1 - 0.39f * 0.39f) + 0.004f, y1 = 0.235f + 0.02f * (1 - 0.76f * 0.76f) + 0.004f;
            quad(P(0.72f, y0, 0.26f * s), P(0.80f, y0, 0.26f * s), P(0.74f, y1, 0.50f * s), P(0.66f, y1, 0.50f * s), ac);
        }
        for (int k = 0; k < 3; k++) box(0.70f + 0.045f * k, 0.262f, 0, 0.012f, 0.004f, 0.10f, KGM);
    }

    /* silver spine slab with dark rim, rising to the steering wheel */
    loftPath((V3[]){P(0.72f, 0.235f, 0), P(0.60f, 0.295f, 0), P(0.42f, 0.385f, 0), P(0.24f, 0.49f, 0), P(0.06f, 0.585f, 0)},
             (float[]){0.16f, 0.15f, 0.13f, 0.12f, 0.11f}, (float[]){0.030f, 0.030f, 0.030f, 0.030f, 0.030f}, (float[]){4, 4, 4, 4, 4}, 5, 8, KGM, KGM, 1);
    loftPath((V3[]){P(0.72f, 0.262f, 0), P(0.60f, 0.322f, 0), P(0.42f, 0.412f, 0), P(0.24f, 0.517f, 0), P(0.06f, 0.612f, 0)},
             (float[]){0.135f, 0.125f, 0.105f, 0.095f, 0.085f}, (float[]){0.026f, 0.026f, 0.026f, 0.026f, 0.026f}, (float[]){4.5f, 4.5f, 4.5f, 4.5f, 4.5f}, 5, 8,
             KSIL, (Col){0.55f, 0.53f, 0.53f}, 1);

    /* steering wheel */
    {
        const int n = NS(24, 14);
        V3 C = P(-0.02f, 0.69f, 0), lat = P(0, 0, 1), U = norm(P(0.45f, 0.89f, 0));
        V3 ring[32];
        for (int i = 0; i < n; i++) {
            float a = 2 * PI * i / n, cs = cosf(a), sn = sinf(a);
            ring[i] = add(C, add(mul(lat, 0.125f * sp(cs, 0.62f)), mul(U, 0.085f * sp(sn, 0.62f))));
        }
        tubePath(ring, n, 1, 0.022f, sd, norm(cross(lat, U)), KBLK);
        box(C.x, C.y, 0, 0.015f, 0.02f, 0.04f, KGM);
    }

    remapX(v0, M->n);

    /* ---- the racer: chibi proportions, big head ---- */
    const V3 HC = P(-0.20f, 0.82f, 0);
    const float hrx = 0.165f, hry = 0.16f, hrz = 0.175f, he = 0.88f;
    /* black racing suit with lime stripes */
    box(-0.16f, 0.36f, 0, 0.10f, 0.05f, 0.13f, suit);
    box(-0.26f, 0.50f, 0, 0.09f, 0.13f, 0.12f, suit);
    box(-0.20f, 0.645f, 0, 0.04f, 0.025f, 0.05f, KSKIN); /* neck */
    box(-0.26f, 0.50f, 0.122f, 0.07f, 0.10f, 0.004f, ac);
    box(-0.26f, 0.50f, -0.122f, 0.07f, 0.10f, 0.004f, ac);
    box(-0.169f, 0.55f, 0, 0.004f, 0.06f, 0.05f, KGM); /* chest collar plate */
    const int d0 = M->n; /* body parts above are shifted back with the seat */
    /* head */
    superEllipsoid(HC, hrx, hry, hrz, he, NS(12, 8), NS(18, 10), KSKIN);
    for (int s = -1; s <= 1; s += 2) box(HC.x - 0.01f, HC.y - 0.02f, HC.z + (hrz + 0.004f) * s, 0.03f, 0.035f, 0.012f, KSKIN); /* ears */
    if (gHi) {
        /* big dark eyes with highlights, angry brows, small mouth */
        for (int s = -1; s <= 1; s += 2) {
            float ez = 0.075f * s, ey = -0.02f, erz = 0.040f, ery = 0.052f;
            V3 cen = facePt(HC, hrx, hry, hrz, he, ey, ez, 0.003f);
            for (int i = 0; i < 12; i++) {
                float a0 = 2 * PI * i / 12, a1 = 2 * PI * (i + 1) / 12;
                tri(cen, facePt(HC, hrx, hry, hrz, he, ey + ery * sinf(a0), ez + erz * cosf(a0), 0.003f),
                    facePt(HC, hrx, hry, hrz, he, ey + ery * sinf(a1), ez + erz * cosf(a1), 0.003f), KEYE);
            }
            V3 h0 = facePt(HC, hrx, hry, hrz, he, ey + 0.02f, ez - 0.012f * s, 0.006f), h1 = facePt(HC, hrx, hry, hrz, he, ey + 0.02f, ez + 0.004f * s, 0.006f);
            V3 h2 = facePt(HC, hrx, hry, hrz, he, ey + 0.038f, ez + 0.004f * s, 0.006f), h3 = facePt(HC, hrx, hry, hrz, he, ey + 0.038f, ez - 0.012f * s, 0.006f);
            quad(h0, h1, h2, h3, KWHITE);
            V3 b0 = facePt(HC, hrx, hry, hrz, he, ey + 0.075f, 0.115f * s, 0.004f), b1 = facePt(HC, hrx, hry, hrz, he, ey + 0.092f, 0.115f * s, 0.004f);
            V3 b2 = facePt(HC, hrx, hry, hrz, he, ey + 0.058f, 0.020f * s, 0.004f), b3 = facePt(HC, hrx, hry, hrz, he, ey + 0.040f, 0.020f * s, 0.004f);
            quad(b0, b1, b2, b3, KEYE);
        }
        quad(facePt(HC, hrx, hry, hrz, he, -0.085f, -0.022f, 0.004f), facePt(HC, hrx, hry, hrz, he, -0.085f, 0.022f, 0.004f),
             facePt(HC, hrx, hry, hrz, he, -0.095f, 0.022f, 0.004f), facePt(HC, hrx, hry, hrz, he, -0.095f, -0.022f, 0.004f), (Col){0.55f, 0.30f, 0.25f});
    }
    /* messy spiky hair */
    {
        V3 HH = P(HC.x - 0.012f, HC.y + 0.022f, HC.z);
        float hx = hrx * 1.08f, hy = hry * 1.08f, hz = hrz * 1.08f;
        hairCap(HH, hx, hy, hz, he, NS(10, 6), NS(18, 10), hair);
        int step = gHi ? 1 : 2;
        for (int k = -2; k <= 2; k += step) { /* bangs over the forehead */
            float ph = k * 28.0f * PI / 180.0f;
            V3 base = sePt(HH, hx, hy, hz, he, 28.0f * PI / 180.0f, ph);
            spike(base, P(0.55f, -0.65f, sinf(ph) * 0.8f), 0.11f, 0.055f, hair);
        }
        for (int k = 0; k < 6; k += step) { /* top tufts */
            float ph = k * 60.0f * PI / 180.0f;
            V3 base = sePt(HH, hx, hy, hz, he, 62.0f * PI / 180.0f, ph);
            spike(base, P(cosf(ph) * 0.55f, 0.85f, sinf(ph) * 0.55f), 0.10f + 0.02f * (k & 1), 0.06f, hair);
        }
        for (int k = 0; k < 6; k += step) { /* back and side tufts */
            float ph = (95.0f + k * 34.0f) * PI / 180.0f;
            V3 base = sePt(HH, hx, hy, hz, he, 14.0f * PI / 180.0f, ph);
            spike(base, P(cosf(ph), -0.25f, sinf(ph)), 0.10f, 0.055f, hair);
        }
    }
    shiftX(d0 - 0, M->n, RSH);
    for (int s = -1; s <= 1; s += 2) {
        beam(P(-0.24f + RSH, 0.585f, 0.13f * s), P(kx(-0.03f), 0.685f, 0.12f * s), 0.036f, suit);
        beam(P(-0.22f + RSH, 0.615f, 0.13f * s), P(kx(-0.08f), 0.675f, 0.125f * s), 0.020f, ac);
        box(kx(-0.02f), 0.685f, 0.12f * s, 0.045f, 0.04f, 0.04f, KWHITE); /* white gloves */
        beam(P(-0.16f + RSH, 0.38f, 0.09f * s), P(kx(0.06f), 0.44f, 0.19f * s), 0.05f, suit);
        beam(P(-0.12f + RSH, 0.425f, 0.11f * s), P(kx(0.04f), 0.465f, 0.185f * s), 0.016f, ac);
        beam(P(kx(0.06f), 0.44f, 0.19f * s), P(kx(0.28f), 0.32f, 0.20f * s), 0.045f, suit);
        box(kx(0.27f), 0.36f, 0.20f * s, 0.035f, 0.03f, 0.04f, KWHITE); /* sock */
        box(kx(0.31f), 0.28f, 0.20f * s, 0.065f, 0.04f, 0.05f, KBLK);   /* boot */
    }
    mesh_done(m);
}
