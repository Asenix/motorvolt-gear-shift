/* tracks.h - spline-based elevated tracks for MOTORVOLT: GEAR SHIFT.
   Track 2 "Timber Heights": an original figure-eight with an overpass, built on stilts
   above a mushroom forest. The track is described by control points; the code resamples
   them into evenly spaced samples (position, tangent, right vector) used for the mesh,
   for physics (road height, lateral offset, falling off) and for lap progress.
   Needs (from main/kartmodel): Mesh, M, P/add/sub/mul, quad, box, beam, tube2, superEllipsoid,
   mesh_init, mesh_done, rnd, colours. */

#define NTMAX 420       /* most samples any track can have */
#define NCH 10          /* mesh chunks (distance culled) */
#define TK_HW 7.5f      /* half road width */
#define TK_CTL 36       /* control points */
static int nt = 220, tkStart = 12; /* samples around the loop, start-line sample (set per track) */
#define NT nt
#define TK_START tkStart
/* sample flags */
#define F_TUN 1   /* enclosed: walls are always solid, camera stays inside */
#define F_ARCH 2  /* draw a tunnel arch around this part */
#define F_DROP 4  /* free fall happens here: air drag, landing thrust, drop camera */
#define F_GAP 8   /* the road ends here: the next sample is far below (the long fall) */
#define F_WALL 16 /* solid walls whatever the height (no hopping over, no falling off) */
#define F_UNDER 32 /* underground: the terrain forms a mound over it */

typedef struct { float x, y, z, tx, tz, rx, rz, hw; unsigned char flag; } TS;
typedef struct { int i; float a, l, yr; int on; } TInfo;

static TS ts[NTMAX];
static int tkPads[8] = {36, 92, 150, 200}, tkNPads = 4; /* boost pads (sample index of the first chevron) */
static Col tkPadA = {0.95f, 0.50f, 0.10f}, tkPadB = {1.0f, 0.86f, 0.22f};
static float tkLen, tkSeg;
static Mesh tkChunk[NCH], tkScene, tkForest[12], tkMill, tkWheel;
static float tkMillX, tkMillY, tkMillZ, tkMillH; /* waterwheel position + heading (it spins in main) */
static float mpx, mpz, mtx_, mtz_;
static float tkFx[12], tkFz[12];
static float tkCx[NCH], tkCz[NCH], tkCr[NCH];

static const Col TK_ASPH = {0.30f, 0.29f, 0.32f}, TK_ASPH2 = {0.33f, 0.31f, 0.34f}, TK_LINE = {0.88f, 0.86f, 0.80f},
                 TK_SIDE = {0.40f, 0.26f, 0.15f}, TK_FENCE = {0.52f, 0.34f, 0.19f}, TK_FENCE_D = {0.34f, 0.22f, 0.12f},
                 TK_PINE1 = {0.09f, 0.28f, 0.15f}, TK_PINE2 = {0.13f, 0.35f, 0.18f}, TK_PINE3 = {0.17f, 0.42f, 0.21f},
                 TK_GRASS = {0.17f, 0.36f, 0.18f}, TK_WATER = {0.30f, 0.52f, 0.62f}, TK_ROCK = {0.42f, 0.40f, 0.43f},
                 TK_RED = {0.80f, 0.16f, 0.14f}, TK_CREAM = {0.90f, 0.85f, 0.75f}, TK_LAMP = {1.0f, 0.82f, 0.38f},
                 TK_ROOF = {0.50f, 0.20f, 0.14f};

/* ---------- spline ---------- */
static void crPoint(const V3 *p, int n, int i, float t, V3 *o) {
    V3 p0 = p[(i + n - 1) % n], p1 = p[i], p2 = p[(i + 1) % n], p3 = p[(i + 2) % n];
    float t2 = t * t, t3 = t2 * t;
    o->x = 0.5f * ((2 * p1.x) + (-p0.x + p2.x) * t + (2 * p0.x - 5 * p1.x + 4 * p2.x - p3.x) * t2 + (-p0.x + 3 * p1.x - 3 * p2.x + p3.x) * t3);
    o->y = 0.5f * ((2 * p1.y) + (-p0.y + p2.y) * t + (2 * p0.y - 5 * p1.y + 4 * p2.y - p3.y) * t2 + (-p0.y + 3 * p1.y - 3 * p2.y + p3.y) * t3);
    o->z = 0.5f * ((2 * p1.z) + (-p0.z + p2.z) * t + (2 * p0.z - 5 * p1.z + 4 * p2.z - p3.z) * t2 + (-p0.z + 3 * p1.z - 3 * p2.z + p3.z) * t3);
}

static void tkBuildSpline(void) {
    enum { SUB = 24, NF = TK_CTL * SUB };
    nt = 220; tkStart = 12;
    tkPads[0] = 36; tkPads[1] = 92; tkPads[2] = 150; tkPads[3] = 200; tkNPads = 4;
    tkPadA = (Col){0.95f, 0.50f, 0.10f}; tkPadB = (Col){1.0f, 0.86f, 0.22f};
    static V3 fine[NF + 1];
    static float cum[NF + 1];
    V3 c[TK_CTL];
    /* figure-eight: x/z lemniscate-like loop, height rises over the crossing so the loop passes over itself */
    for (int k = 0; k < TK_CTL; k++) {
        float t = 2 * PI * k / TK_CTL;
        c[k] = P(160 * sinf(t), 8 - 5 * cosf(t) + 1.2f * sinf(3 * t), 80 * sinf(2 * t));
    }
    for (int k = 0; k < TK_CTL; k++)
        for (int j = 0; j < SUB; j++) crPoint(c, TK_CTL, k, (float)j / SUB, &fine[k * SUB + j]);
    fine[NF] = fine[0];
    cum[0] = 0;
    for (int i = 0; i < NF; i++) {
        float dx = fine[i + 1].x - fine[i].x, dz = fine[i + 1].z - fine[i].z;
        cum[i + 1] = cum[i] + sqrtf(dx * dx + dz * dz);
    }
    tkLen = cum[NF];
    tkSeg = tkLen / NT;
    int j = 0;
    for (int k = 0; k < NT; k++) {
        float s = k * tkSeg;
        while (j < NF - 1 && cum[j + 1] < s) j++;
        float f = (s - cum[j]) / (cum[j + 1] - cum[j] + 1e-6f);
        ts[k].x = fine[j].x + (fine[j + 1].x - fine[j].x) * f;
        ts[k].y = fine[j].y + (fine[j + 1].y - fine[j].y) * f;
        ts[k].z = fine[j].z + (fine[j + 1].z - fine[j].z) * f;
    }
    for (int k = 0; k < NT; k++) {
        int nx = (k + 1) % NT, pv = (k + NT - 1) % NT;
        float tx = ts[nx].x - ts[pv].x, tz = ts[nx].z - ts[pv].z, l = sqrtf(tx * tx + tz * tz);
        ts[k].tx = tx / l; ts[k].tz = tz / l;
        ts[k].rx = -ts[k].tz; ts[k].rz = ts[k].tx; /* right-hand side, matches the kart's heading convention */
        ts[k].hw = TK_HW; ts[k].flag = 0;
    }
}

static float tkHeading(int i) { return atan2f(ts[((i % NT) + NT) % NT].tz, ts[((i % NT) + NT) % NT].tx); }

/* where is (x,y,z) relative to the road? uses a window around the last known sample so the
   two levels of the overpass never get mixed up */
static void tkLocate(float x, float y, float z, int hint, TInfo *o) {
    int best = hint;
    float bd = 1e30f;
    for (int k = -25; k <= 25; k++) {
        int i = ((hint + k) % NT + NT) % NT;
        float dx = x - ts[i].x, dz = z - ts[i].z, dy = y - ts[i].y;
        float d = dx * dx + dz * dz + 0.5f * dy * dy;
        if (ts[i].y > y + 1.5f) d += 600.0f; /* road above the kart (an overpass, a ceiling) is not the ground */
        if (d < bd) { bd = d; best = i; }
    }
    TS *s = &ts[best];
    float dx = x - s->x, dz = z - s->z, a = dx * s->tx + dz * s->tz, l = dx * s->rx + dz * s->rz, yr;
    int solid = 1;
    if (a >= 0) {
        TS *n = &ts[(best + 1) % NT];
        if (s->flag & F_GAP) { yr = s->y; if (a > 0.3f) solid = 0; } /* the road ends at the edge of the drop */
        else { float f = a / tkSeg; if (f > 1) f = 1; yr = s->y + (n->y - s->y) * f; }
    } else {
        TS *p = &ts[(best + NT - 1) % NT];
        if (p->flag & F_GAP) yr = s->y; /* the landing floor reaches back under the drop */
        else { float f = 1 + a / tkSeg; if (f < 0) f = 0; yr = p->y + (s->y - p->y) * f; }
    }
    o->i = best; o->a = a; o->l = l; o->yr = yr;
    o->on = solid && fabsf(l) <= s->hw + 0.8f;
}

/* point on the road at distance s along the loop, lat metres to the right */
static void tkAt(float s, float lat, float *x, float *y, float *z, float *h) {
    s = fmodf(s, tkLen); if (s < 0) s += tkLen;
    int i = (int)(s / tkSeg) % NT, n = (i + 1) % NT;
    float f = s / tkSeg - (int)(s / tkSeg);
    float px = ts[i].x + (ts[n].x - ts[i].x) * f, pz = ts[i].z + (ts[n].z - ts[i].z) * f;
    float tx = ts[i].tx + (ts[n].tx - ts[i].tx) * f, tz = ts[i].tz + (ts[n].tz - ts[i].tz) * f;
    *x = px - tz * lat; *z = pz + tx * lat;
    *y = ts[i].y + (ts[n].y - ts[i].y) * f;
    *h = atan2f(tz, tx);
}

/* ---------- meshes ---------- */
static V3 tkE(int i, float l, float yo) {
    TS *s = &ts[((i % NT) + NT) % NT];
    return P(s->x + s->rx * l, s->y + yo, s->z + s->rz * l);
}
static void cone(V3 base, float r, float h, int n, Col k) {
    V3 tip = P(base.x, base.y + h, base.z);
    for (int i = 0; i < n; i++) {
        float a0 = 2 * PI * i / n, a1 = 2 * PI * (i + 1) / n;
        tri(tip, P(base.x + r * cosf(a0), base.y, base.z + r * sinf(a0)), P(base.x + r * cosf(a1), base.y, base.z + r * sinf(a1)), k);
    }
}
static void pine(float x, float y0, float z, float s) {
    quad(P(x - 0.3f * s, y0, z), P(x + 0.3f * s, y0, z), P(x + 0.3f * s, y0 + 2.2f * s, z), P(x - 0.3f * s, y0 + 2.2f * s, z), TRUNK);
    quad(P(x, y0, z - 0.3f * s), P(x, y0, z + 0.3f * s), P(x, y0 + 2.2f * s, z + 0.3f * s), P(x, y0 + 2.2f * s, z - 0.3f * s), TRUNK);
    cone(P(x, y0 + 1.6f * s, z), 3.6f * s, 5.0f * s, 6, TK_PINE1);
    cone(P(x, y0 + 4.2f * s, z), 2.8f * s, 4.6f * s, 6, TK_PINE2);
    cone(P(x, y0 + 6.6f * s, z), 1.9f * s, 4.0f * s, 6, TK_PINE3);
}
static void mushroom(float x, float z, float h, float r) {
    tube2(P(x, 0, z), P(x, h, z), r * 0.18f, 6, TK_CREAM);
    V3 C = P(x, h + r * 0.2f, z);
    superEllipsoid(C, r, r * 0.55f, r, 0.8f, 6, 9, TK_RED);
    for (int k = 0; k < 6; k++) { /* white spots */
        float ph = 2 * PI * k / 6 + 0.4f, th = (k & 1) ? 0.9f : 0.55f;
        V3 q = P(C.x + r * 0.9f * cosf(th) * cosf(ph), C.y + r * 0.55f * sinf(th) * 0.95f, C.z + r * 0.9f * cosf(th) * sinf(ph));
        box(q.x, q.y, q.z, r * 0.11f, r * 0.05f, r * 0.11f, WHITE);
    }
}
/* red/white chevron sign facing "face" (unit vector in the xz plane) */
static void chevron(V3 p, V3 face) {
    V3 r = P(-face.z, 0, face.x), up = P(0, 1, 0), c = P(p.x, p.y + 1.9f, p.z);
    box(p.x, p.y + 0.8f, p.z, 0.08f, 0.8f, 0.08f, DK);
    V3 f = mul(face, 0.03f);
    quad(add(sub(sub(c, mul(r, 1.4f)), mul(up, 0.55f)), f), add(sub(add(c, mul(r, 1.4f)), mul(up, 0.55f)), f),
         add(add(add(c, mul(r, 1.4f)), mul(up, 0.55f)), f), add(add(sub(c, mul(r, 1.4f)), mul(up, 0.55f)), f), WHITE);
    for (int k = 0; k < 4; k++) {
        float a = -1.4f + 0.7f * k;
        V3 p0 = add(add(c, mul(r, a)), add(mul(up, -0.55f), mul(face, 0.05f))), p1 = add(p0, mul(r, 0.32f));
        V3 p3 = add(p0, add(mul(r, 0.30f), mul(up, 1.1f))), p2 = add(p3, mul(r, 0.32f));
        quad(p0, p1, p2, p3, TK_RED);
    }
}

static const Col TK_LIME = {0.64f, 0.95f, 0.10f}, TK_NAVY = {0.10f, 0.12f, 0.32f}, TK_HAY = {0.86f, 0.70f, 0.30f},
                 TK_PLANK = {0.50f, 0.34f, 0.20f}, TK_PAD = {0.95f, 0.50f, 0.10f}, TK_PADY = {1.0f, 0.86f, 0.22f};

static int tkPadHit(const TInfo *t) {
    for (int k = 0; k < tkNPads; k++)
        if (t->i >= tkPads[k] && t->i <= tkPads[k] + 2 && fabsf(t->l) < 2.8f) return 1;
    return 0;
}
static int iabs(int v) { return v < 0 ? -v : v; }
static int tkTip(int i) { return iabs(i - NT / 4) <= 14 || iabs(i - NT * 3 / 4) <= 14; } /* the two big bends */
/* point at fractional sample index fi, lateral offset l, height yo */
static V3 tkF(float fi, float l, float yo) {
    int i = (int)floorf(fi);
    float f = fi - i;
    V3 a = tkE(i, l, yo), b = tkE(i + 1, l, yo);
    return add(a, mul(sub(b, a), f));
}

static void tkBuildChunkTimber(int c) {
    const int CH = NT / NCH, i0 = c * CH, i1 = i0 + CH;
    M = &tkChunk[c];
    for (int i = i0; i < i1; i++) {
        /* asphalt, white edge lines, dashed centre line */
        quad(tkE(i, -TK_HW, 0), tkE(i, TK_HW, 0), tkE(i + 1, TK_HW, 0), tkE(i + 1, -TK_HW, 0), (i & 1) ? TK_ASPH : TK_ASPH2);
        if ((i & 1) == 0) quad(tkE(i, -0.13f, 0.02f), tkE(i, 0.13f, 0.02f), tkE(i + 1, 0.13f, 0.02f), tkE(i + 1, -0.13f, 0.02f), TK_LINE);
        V3 rr = P(ts[i % NT].rx, 0, ts[i % NT].rz);
        int outer = (ts[i % NT].x > 0) ? (ts[i % NT].rx > 0 ? 1 : -1) : (ts[i % NT].rx < 0 ? 1 : -1); /* side facing away from the bend */
        for (int sd = -1; sd <= 1; sd += 2) {
            float a = (TK_HW - 0.55f) * sd, b = (TK_HW - 0.35f) * sd;
            quad(tkE(i, a, 0.02f), tkE(i, b, 0.02f), tkE(i + 1, b, 0.02f), tkE(i + 1, a, 0.02f), TK_LINE);
            /* fence: two rails + posts, bunting, and a wooden ledge outside it where the decorations stand */
            float e = (TK_HW + 0.25f) * sd, e2 = (TK_HW + 2.6f) * sd;
            quad(tkE(i, e, 0.36f), tkE(i + 1, e, 0.36f), tkE(i + 1, e, 0.50f), tkE(i, e, 0.50f), TK_FENCE);
            quad(tkE(i, e, 0.78f), tkE(i + 1, e, 0.78f), tkE(i + 1, e, 0.92f), tkE(i, e, 0.92f), TK_FENCE);
            quad(tkE(i, e, 0), tkE(i + 1, e, 0), tkE(i + 1, e2, -0.04f), tkE(i, e2, -0.04f), (i & 1) ? TK_PLANK : TK_FENCE); /* ledge top */
            quad(tkE(i, e2, -0.04f), tkE(i + 1, e2, -0.04f), tkE(i + 1, e2, -0.95f), tkE(i, e2, -0.95f), TK_SIDE);
            if ((i % 4) == 0) { V3 p = tkE(i, e, 0.52f); box(p.x, p.y, p.z, 0.1f, 0.52f, 0.1f, TK_FENCE_D); }
            if ((i % 3) == 0) { /* bunting pennants in the team colours */
                V3 A = tkE(i, e + 0.03f * sd, 0.93f), B = tkE(i + 1, e + 0.03f * sd, 0.93f), Cc = mul(add(A, B), 0.5f);
                Cc.y -= 0.5f;
                int k = (i / 3) % 3;
                tri(A, B, Cc, k == 0 ? TK_LIME : k == 1 ? TK_RED : WHITE);
            }
            if ((i % 8) == (sd > 0 ? 1 : 5)) { /* lamp post on the ledge */
                V3 p = tkE(i, (TK_HW + 0.9f) * sd, 1.1f);
                box(p.x, p.y, p.z, 0.05f, 1.1f, 0.05f, DK);
                box(p.x, p.y + 1.25f, p.z, 0.17f, 0.22f, 0.17f, TK_LAMP);
            }
            if ((i % 8) == (sd > 0 ? 3 : 7)) { /* flower planter */
                V3 pa = tkE(i, (TK_HW + 1.7f) * sd, 0.25f), pb = add(pa, mul(sub(tkE(i + 1, (TK_HW + 1.7f) * sd, 0.25f), pa), 0.4f));
                beam(pa, pb, 0.28f, TK_FENCE_D);
                int k = (i / 8 + (sd > 0)) % 3;
                Col fc = k == 0 ? (Col){0.90f, 0.25f, 0.55f} : k == 1 ? (Col){0.98f, 0.80f, 0.20f} : (Col){0.60f, 0.35f, 0.85f};
                V3 u = P(0, 0.31f, 0), w = mul(rr, 0.22f);
                quad(add(sub(pa, w), u), add(add(pa, w), u), add(add(pb, w), u), add(sub(pb, w), u), fc);
            }
            if ((i % 22) == (sd > 0 ? 11 : 0)) { /* tall banner with a lime slash, facing oncoming karts */
                float eb = (TK_HW + 2.3f) * sd;
                V3 p = tkE(i, eb, 0);
                box(p.x, p.y + 2.4f, p.z, 0.06f, 2.4f, 0.06f, DK);
                quad(tkE(i, eb - sd * 0.05f, 4.6f), tkE(i, eb - sd * 1.5f, 4.6f), tkE(i, eb - sd * 1.5f, 2.4f), tkE(i, eb - sd * 0.05f, 2.4f), TK_NAVY);
                quad(tkE(i, eb - sd * 0.55f, 4.2f), tkE(i, eb - sd * 0.95f, 4.2f), tkE(i, eb - sd * 0.80f, 2.7f), tkE(i, eb - sd * 0.40f, 2.7f), TK_LIME);
            }
            if ((i % 30) == (sd > 0 ? 20 : 5)) { /* billboard standing on the ledge */
                float lb = (TK_HW + 2.1f) * sd;
                V3 pa = tkE(i, lb, 1.9f), pb = add(pa, mul(sub(tkE(i + 1, lb, 1.9f), pa), 0.6f));
                V3 up = P(0, 1.3f, 0), in = P(-ts[i % NT].rx * sd * 0.06f, 0, -ts[i % NT].rz * sd * 0.06f);
                int k = (i / 30 + (sd > 0)) % 3;
                Col base = k == 0 ? TK_NAVY : k == 1 ? TK_RED : TK_PADY, stripe = k == 0 ? TK_LIME : k == 1 ? WHITE : (Col){0.08f, 0.08f, 0.10f};
                quad(add(pa, in), add(pb, in), add(add(pb, up), in), add(add(pa, up), in), base);
                V3 d = sub(pb, pa), in2 = mul(in, 1.5f);
                quad(add(add(pa, mul(d, 0.25f)), in2), add(add(pa, mul(d, 0.5f)), in2), add(add(add(pa, mul(d, 0.75f)), up), in2), add(add(add(pa, mul(d, 0.5f)), up), in2), stripe);
                box(pa.x, pa.y - 0.95f, pa.z, 0.07f, 0.95f, 0.07f, DK);
                box(pb.x, pb.y - 0.95f, pb.z, 0.07f, 0.95f, 0.07f, DK);
            }
            if (tkTip(i) && sd == outer) { /* tyre stacks and hay bales on the outside of the big bends */
                if ((i % 8) == 0) {
                    V3 p = tkE(i, (TK_HW + 1.5f) * sd, 0);
                    for (int t = 0; t < 3; t++) tube2(P(p.x, p.y + 0.02f + 0.34f * t, p.z), P(p.x, p.y + 0.34f * (t + 1), p.z), 0.45f, 6, KBLK);
                    tube2(P(p.x, p.y + 0.5f, p.z), P(p.x, p.y + 0.56f, p.z), 0.47f, 6, WHITE);
                }
                if ((i % 8) == 4) { V3 p = tkE(i, (TK_HW + 1.7f) * sd, 0.45f); box(p.x, p.y, p.z, 0.65f, 0.45f, 0.65f, TK_HAY); }
            }
        }
        /* boost pads: orange chevrons pointing along the track */
        for (int k = 0; k < tkNPads; k++)
            if (i == tkPads[k]) {
                quad(tkF(i + 0.15f, -2.9f, 0.012f), tkF(i + 0.15f, 2.9f, 0.012f), tkF(i + 3.1f, 2.9f, 0.012f), tkF(i + 3.1f, -2.9f, 0.012f), (Col){0.20f, 0.12f, 0.08f});
                for (int q = 0; q < 3; q++) {
                    float f0 = 0.4f + q * 0.9f;
                    Col pc = (q & 1) ? tkPadB : tkPadA;
                    quad(tkF(i + f0, -2.5f, 0.03f), tkF(i + f0 + 0.45f, -2.5f, 0.03f), tkF(i + f0 + 0.95f, 0, 0.03f), tkF(i + f0 + 0.5f, 0, 0.03f), pc);
                    quad(tkF(i + f0, 2.5f, 0.03f), tkF(i + f0 + 0.45f, 2.5f, 0.03f), tkF(i + f0 + 0.95f, 0, 0.03f), tkF(i + f0 + 0.5f, 0, 0.03f), pc);
                }
            }
        /* timber trestles under the high parts, skipped where another level of the road is close by */
        if ((i % 8) == 4 && ts[i].y > 2.5f) {
            int ok = 1;
            for (int k = 0; k < NT && ok; k++) {
                float dx = ts[k].x - ts[i].x, dz = ts[k].z - ts[i].z;
                if (dx * dx + dz * dz < 14 * 14 && fabsf(ts[k].y - ts[i].y) > 4) ok = 0;
            }
            if (ok) {
                V3 pl = tkE(i, -(TK_HW - 1.2f), 0), pr = tkE(i, TK_HW - 1.2f, 0);
                float top = ts[i].y - 0.9f;
                box(pl.x, top / 2, pl.z, 0.35f, top / 2, 0.35f, TK_SIDE);
                box(pr.x, top / 2, pr.z, 0.35f, top / 2, 0.35f, TK_SIDE);
                beam(tkE(i, -(TK_HW - 1.2f), -1.2f), tkE(i, TK_HW - 1.2f, -1.2f), 0.18f, TK_FENCE_D);
                beam(P(pl.x, top, pl.z), P(pr.x, top * 0.4f, pr.z), 0.12f, TK_FENCE_D);
                beam(P(pr.x, top, pr.z), P(pl.x, top * 0.4f, pl.z), 0.12f, TK_FENCE_D);
                beam(P(pl.x, top * 0.4f, pl.z), P(pr.x, top * 0.4f, pr.z), 0.14f, TK_FENCE_D);
            }
        }
    }
    if (TK_START >= i0 && TK_START < i1) { /* checkered start line + wooden gantry with a banner */
        for (int cc = 0; cc < 12; cc++)
            for (int r = 0; r < 2; r++) {
                float l0 = -TK_HW + cc * (2 * TK_HW / 12), l1 = l0 + 2 * TK_HW / 12, f0 = r * 0.5f, f1 = f0 + 0.5f;
                V3 a = tkE(TK_START, l0, 0.03f), b = tkE(TK_START, l1, 0.03f), cn = tkE(TK_START + 1, l1, 0.03f), d = tkE(TK_START + 1, l0, 0.03f);
                V3 a0 = add(a, mul(sub(d, a), f0)), b0 = add(b, mul(sub(cn, b), f0)), a1 = add(a, mul(sub(d, a), f1)), b1 = add(b, mul(sub(cn, b), f1));
                quad(a0, b0, b1, a1, ((cc + r) & 1) ? BK : WHITE);
            }
        V3 p0 = tkE(TK_START, -(TK_HW + 1.0f), 0), p1 = tkE(TK_START, TK_HW + 1.0f, 0);
        box(p0.x, p0.y + 3.5f, p0.z, 0.4f, 3.5f, 0.4f, TK_RED);
        box(p1.x, p1.y + 3.5f, p1.z, 0.4f, 3.5f, 0.4f, TK_RED);
        beam(P(p0.x, p0.y + 6.4f, p0.z), P(p1.x, p1.y + 6.4f, p1.z), 0.45f, TK_FENCE_D);
        beam(P(p0.x, p0.y + 7.2f, p0.z), P(p1.x, p1.y + 7.2f, p1.z), 0.65f, (Col){0.14f, 0.12f, 0.12f}); /* banner */
        beam(P(p0.x, p0.y + 7.2f, p0.z), P(p0.x + (p1.x - p0.x) * 0.1f, p0.y + 7.2f, p0.z + (p1.z - p0.z) * 0.1f), 0.68f, WHITE);
        beam(P(p1.x, p1.y + 7.2f, p1.z), P(p1.x + (p0.x - p1.x) * 0.1f, p1.y + 7.2f, p1.z + (p0.z - p1.z) * 0.1f), 0.68f, WHITE);
    }
    float cx = 0, cz = 0;
    for (int i = i0; i < i1; i++) { cx += ts[i].x; cz += ts[i].z; }
    cx /= CH; cz /= CH;
    float r = 0;
    for (int i = i0; i < i1; i++) { float dx = ts[i].x - cx, dz = ts[i].z - cz, d = sqrtf(dx * dx + dz * dz); if (d > r) r = d; }
    tkCx[c] = cx; tkCz[c] = cz; tkCr[c] = r + 15;
    mesh_done(M);
}

static float riverZ(float x) { return 20.0f * sinf(x / 70.0f); }

/* local frame of the mill: u along the road, v to the road's right, y up */
static V3 mp(float u, float v, float y) { return P(mpx + mtx_ * u - mtz_ * v, y, mpz + mtz_ * u + mtx_ * v); }
static void pool(V3 c, float ru, float rv, int n, Col k) { /* flat water disc in the mill frame (c is a world point) */
    for (int i = 0; i < n; i++) {
        float a0 = 2 * PI * i / n, a1 = 2 * PI * (i + 1) / n;
        V3 p0 = mp(0, 0, 0), p1 = mp(0, 0, 0);
        (void)p0; (void)p1;
        tri(c, mp(ru * cosf(a0), rv * sinf(a0), 0.12f), mp(ru * cosf(a1), rv * sinf(a1), 0.12f), k);
    }
}

/* Waterwheel mill beside the low part of the road, with its own little waterfall + flume feeding the wheel,
   and a tall cliff waterfall beside the east bend. */
static void tkBuildMill(void) {
    const Col WATER_L = {0.74f, 0.86f, 0.95f}, FOAM = {0.94f, 0.97f, 1.0f};
    int i = 20;
    float lat = -(TK_HW + 16.0f);
    mpx = ts[i].x + ts[i].rx * lat; mpz = ts[i].z + ts[i].rz * lat; mtx_ = ts[i].tx; mtz_ = ts[i].tz;
    tkMillX = mpx; tkMillZ = mpz; tkMillY = 3.6f; tkMillH = atan2f(mtz_, mtx_);
    M = &tkMill;
    /* pond, house, roof, chimney, door and lit windows */
    pool(mp(1, 1, 0.12f), 9.5f, 8.5f, 16, TK_WATER);
    V3 wall[8] = {mp(-5, -9, 0), mp(5, -9, 0), mp(5, -2, 0), mp(-5, -2, 0), mp(-5, -9, 5.2f), mp(5, -9, 5.2f), mp(5, -2, 5.2f), mp(-5, -2, 5.2f)};
    hex(wall, (Col){0.46f, 0.30f, 0.17f});
    V3 roof[8] = {mp(-5.9f, -9.9f, 5.1f), mp(5.9f, -9.9f, 5.1f), mp(5.9f, -1.1f, 5.1f), mp(-5.9f, -1.1f, 5.1f),
                  mp(-5.9f, -5.5f, 8.6f), mp(5.9f, -5.5f, 8.6f), mp(5.9f, -5.5f, 8.6f), mp(-5.9f, -5.5f, 8.6f)};
    hex(roof, TK_ROOF);
    V3 chim[8] = {mp(2.5f, -7, 6), mp(3.7f, -7, 6), mp(3.7f, -5.8f, 6), mp(2.5f, -5.8f, 6), mp(2.5f, -7, 10), mp(3.7f, -7, 10), mp(3.7f, -5.8f, 10), mp(2.5f, -5.8f, 10)};
    hex(chim, TK_ROCK);
    quad(mp(-1.6f, -1.95f, 0), mp(-0.2f, -1.95f, 0), mp(-0.2f, -1.95f, 2.7f), mp(-1.6f, -1.95f, 2.7f), (Col){0.20f, 0.12f, 0.07f});
    quad(mp(1.5f, -1.95f, 2.2f), mp(3.3f, -1.95f, 2.2f), mp(3.3f, -1.95f, 3.7f), mp(1.5f, -1.95f, 3.7f), TK_LAMP);
    /* wheel supports and the splash pool under the wheel */
    for (int sd = -1; sd <= 1; sd += 2) beam(mp(0, 0.95f * sd, 0), mp(0, 0.95f * sd, 3.6f), 0.2f, TK_FENCE_D);
    quad(mp(-3.4f, -1.2f, 0.16f), mp(-3.4f, 1.2f, 0.16f), mp(0.6f, 1.2f, 0.16f), mp(0.6f, -1.2f, 0.16f), FOAM);
    /* rock outcrop ahead of the wheel with a waterfall, feeding a wooden flume onto the wheel */
    V3 rk[8] = {mp(10, -7, 0), mp(24, -7, 0), mp(24, 8, 0), mp(10, 8, 0), mp(12.5f, -4, 10), mp(21, -4, 10), mp(21, 5, 10), mp(12.5f, 5, 10)};
    hex(rk, TK_ROCK);
    quad(mp(12.5f, -4, 10.02f), mp(21, -4, 10.02f), mp(21, 5, 10.02f), mp(12.5f, 5, 10.02f), (Col){0.20f, 0.42f, 0.20f});
    quad(mp(12.45f, -1.6f, 9.8f), mp(12.45f, 1.6f, 9.8f), mp(9.7f, 1.9f, 0.14f), mp(9.7f, -1.9f, 0.14f), WATER_L); /* the waterfall */
    quad(mp(9.9f, -2.4f, 0.17f), mp(9.9f, 2.4f, 0.17f), mp(7.3f, 2.4f, 0.17f), mp(7.3f, -2.4f, 0.17f), FOAM);
    beam(mp(12.5f, 0, 8.8f), mp(1.2f, 0, 7.4f), 0.35f, TK_FENCE_D);
    quad(mp(12.5f, -0.5f, 9.22f), mp(12.5f, 0.5f, 9.22f), mp(1.2f, 0.5f, 7.82f), mp(1.2f, -0.5f, 7.82f), WATER_L);
    quad(mp(1.2f, -0.5f, 7.8f), mp(1.2f, 0.5f, 7.8f), mp(0.8f, 0.5f, 6.9f), mp(0.8f, -0.5f, 6.9f), FOAM); /* water dropping onto the wheel */
    for (int k = 0; k < 3; k++) {
        float u = 9.0f - 3.5f * k, y = 8.8f + (7.4f - 8.8f) * (12.5f - u) / 11.3f - 0.3f;
        beam(mp(u, -0.4f, 0), mp(u, -0.4f, y), 0.15f, TK_FENCE_D);
        beam(mp(u, 0.4f, 0), mp(u, 0.4f, y), 0.15f, TK_FENCE_D);
    }
    /* big cliff waterfall right beside the east bend of the road */
    {
        V3 cl[8] = {P(184, 0, -14), P(205, 0, -14), P(205, 0, 14), P(184, 0, 14), P(188.5f, 24, -9), P(200, 24, -9), P(200, 24, 9), P(188.5f, 24, 9)};
        hex(cl, TK_ROCK);
        quad(P(188.5f, 24.02f, -9), P(200, 24.02f, -9), P(200, 24.02f, 9), P(188.5f, 24.02f, 9), (Col){0.20f, 0.42f, 0.20f});
        quad(P(188.3f, 23.6f, -2.2f), P(188.3f, 23.6f, 2.2f), P(183.2f, 0.14f, 2.8f), P(183.2f, 0.14f, -2.8f), WATER_L);
        quad(P(183.4f, 0.17f, -4.5f), P(183.4f, 0.17f, 4.5f), P(179.0f, 0.17f, 4.5f), P(179.0f, 0.17f, -4.5f), FOAM);
        for (int k = 0; k < 16; k++) {
            float a0 = 2 * PI * k / 16, a1 = 2 * PI * (k + 1) / 16;
            tri(P(177, 0.12f, 0), P(177 + 9 * cosf(a0), 0.12f, 8 * sinf(a0)), P(177 + 9 * cosf(a1), 0.12f, 8 * sinf(a1)), TK_WATER);
        }
    }
    mesh_done(M);

    /* the wheel itself: built around the origin, axle along z, spun by main() */
    M = &tkWheel;
    const float R = 3.2f, hw = 0.7f;
    for (int sd = -1; sd <= 1; sd += 2) {
        disc(R - 0.3f, R, sd * hw, 20, TK_FENCE_D);
        disc(0.0f, 0.5f, sd * hw, 8, TK_FENCE_D);
        for (int k = 0; k < 8; k++) {
            float a = 2 * PI * k / 8;
            beam(P(0, 0, sd * hw * 0.9f), P((R - 0.15f) * cosf(a), (R - 0.15f) * sinf(a), sd * hw * 0.9f), 0.1f, TK_FENCE);
        }
    }
    for (int k = 0; k < 12; k++) { /* paddles */
        float a = 2 * PI * k / 12;
        V3 p0 = P((R - 0.8f) * cosf(a), (R - 0.8f) * sinf(a), -hw), p1 = P((R - 0.8f) * cosf(a), (R - 0.8f) * sinf(a), hw);
        V3 p2 = P((R + 0.1f) * cosf(a + 0.15f), (R + 0.1f) * sinf(a + 0.15f), hw), p3 = P((R + 0.1f) * cosf(a + 0.15f), (R + 0.1f) * sinf(a + 0.15f), -hw);
        quad(p0, p1, p2, p3, TK_FENCE);
    }
    cyl(0, 0, 0, 0.3f, hw + 0.9f, 8, DK);
    mesh_done(M);
}

static void tkBuildSceneTimber(void) {
    tkBuildMill();
    M = &tkScene;
    for (int gx = 0; gx < 8; gx++)
        for (int gz = 0; gz < 8; gz++) {
            float x0 = -1600 + gx * 400, z0 = -1600 + gz * 400;
            quad(P(x0, 0, z0), P(x0, 0, z0 + 400), P(x0 + 400, 0, z0 + 400), P(x0 + 400, 0, z0), TK_GRASS);
        }
    /* river winding under the road */
    for (float x = -400; x < 400; x += 12)
        quad(P(x, 0.08f, riverZ(x) - 6), P(x, 0.08f, riverZ(x) + 6), P(x + 12, 0.08f, riverZ(x + 12) + 6), P(x + 12, 0.08f, riverZ(x + 12) - 6), TK_WATER);
    /* distant snowy mountains all around */
    for (int k = 0; k < 14; k++) {
        float ang = 2 * PI * k / 14 + rnd() * 0.2f, dist = 640 + rnd() * 120, h = 95 + rnd() * 100, r = 150 + rnd() * 80;
        V3 b = P(cosf(ang) * dist, 0, sinf(ang) * dist);
        cone(b, r, h, 8, (Col){0.40f, 0.36f, 0.50f});
        cone(P(b.x, h * 0.62f, b.z), r * 0.38f * 1.02f, h * 0.38f, 8, (Col){0.95f, 0.92f, 0.97f});
    }
    /* rocky plateau with a wooden lookout tower and a waterfall */
    {
        V3 T = P(40, 0, -255);
        V3 pl[8] = {P(T.x - 20, 0, T.z - 16), P(T.x + 20, 0, T.z - 16), P(T.x + 20, 0, T.z + 16), P(T.x - 20, 0, T.z + 16),
                    P(T.x - 13, 16, T.z - 10), P(T.x + 13, 16, T.z - 10), P(T.x + 12, 16, T.z + 10), P(T.x - 12, 16, T.z + 10)};
        hex(pl, TK_ROCK);
        quad(P(T.x + 3, 15.5f, T.z + 10.4f), P(T.x + 8, 15.5f, T.z + 10.4f), P(T.x + 9.5f, 0.1f, T.z + 18), P(T.x + 4.5f, 0.1f, T.z + 18), (Col){0.78f, 0.88f, 0.96f});
        for (int sx = -1; sx <= 1; sx += 2)
            for (int sz = -1; sz <= 1; sz += 2) beam(P(T.x + 3.2f * sx, 16, T.z + 3.2f * sz), P(T.x + 1.9f * sx, 36, T.z + 1.9f * sz), 0.28f, TK_SIDE);
        beam(P(T.x - 2.6f, 24, T.z - 2.6f), P(T.x + 2.6f, 24, T.z + 2.6f), 0.14f, TK_FENCE_D);
        beam(P(T.x + 2.6f, 24, T.z - 2.6f), P(T.x - 2.6f, 24, T.z + 2.6f), 0.14f, TK_FENCE_D);
        box(T.x, 36.4f, T.z, 3.0f, 0.4f, 3.0f, TK_FENCE);
        box(T.x, 38.2f, T.z, 2.2f, 1.4f, 2.2f, TK_FENCE_D);
        cone(P(T.x, 39.4f, T.z), 3.8f, 3.6f, 4, TK_ROOF);
    }
    /* log cabin */
    {
        V3 C = P(-235, 0, 150);
        box(C.x, 2.6f, C.z, 6.5f, 2.6f, 5.0f, (Col){0.45f, 0.29f, 0.16f});
        V3 rf[8] = {P(C.x - 7.5f, 5.2f, C.z - 6), P(C.x + 7.5f, 5.2f, C.z - 6), P(C.x + 7.5f, 5.2f, C.z + 6), P(C.x - 7.5f, 5.2f, C.z + 6),
                    P(C.x - 7.5f, 8.8f, C.z), P(C.x + 7.5f, 8.8f, C.z), P(C.x + 7.5f, 8.8f, C.z), P(C.x - 7.5f, 8.8f, C.z)};
        hex(rf, TK_ROOF);
        box(C.x + 4.5f, 9.5f, C.z - 2.5f, 0.8f, 1.6f, 0.8f, TK_ROCK);
        box(C.x, 2.4f, C.z + 5.05f, 1.0f, 1.0f, 0.05f, TK_LAMP);
        box(C.x + 3.5f, 2.4f, C.z + 5.05f, 0.9f, 0.9f, 0.05f, TK_LAMP);
    }
    /* forest: pines hug the road (their crowns reach up beside the deck, or sit under it),
       plus a few mushrooms and boulders further out */
    float px[260], pz[260];
    int placed = 0, pines = 0, mush = 0, rocks = 0;
    for (int tries = 0; tries < 6000 && placed < 230; tries++) {
        float x, z;
        int nearRoad = rnd() < 0.75f;
        if (nearRoad) { /* pick a spot beside a random bit of road */
            int k = (int)(rnd() * NT) % NT;
            float lat = (rnd() < 0.5f ? -1.0f : 1.0f) * (TK_HW + 3.2f + rnd() * 24.0f);
            x = ts[k].x + ts[k].rx * lat; z = ts[k].z + ts[k].rz * lat;
        } else { x = (rnd() * 2 - 1) * 380; z = (rnd() * 2 - 1) * 280; }
        if (fabsf(z - riverZ(x)) < 11) continue;
        { /* keep clear of the mill and the east cliff */
            float mdx = x - (mpx + mtx_ * 8), mdz = z - (mpz + mtz_ * 8), cdx = x - 192, cdz = z;
            if (mdx * mdx + mdz * mdz < 26 * 26 || cdx * cdx + cdz * cdz < 24 * 24) continue;
        }
        float s = 0.9f + rnd() * 0.9f, top = 10.6f * s;
        int ok = 1;
        for (int k = 0; k < NT && ok; k++) {
            float dx = ts[k].x - x, dz = ts[k].z - z, d = sqrtf(dx * dx + dz * dz), yd = ts[k].y;
            if (d > 45) continue;
            if (top < yd - 1.5f) { /* crown stays below the deck: allowed, even underneath */
                if ((k % 8) == 4) { /* but keep clear of the trestle posts */
                    V3 pl = tkE(k, -(TK_HW - 1.2f), 0), pr = tkE(k, TK_HW - 1.2f, 0);
                    float d1 = sqrtf((pl.x - x) * (pl.x - x) + (pl.z - z) * (pl.z - z)), d2 = sqrtf((pr.x - x) * (pr.x - x) + (pr.z - z) * (pr.z - z));
                    if (d1 < 5.0f * s || d2 < 5.0f * s) ok = 0;
                }
                continue;
            }
            float r = yd < 1.6f * s ? 0.4f * s : fmaxf(0.5f * s, 3.6f * s * (1.0f - (yd - 1.6f * s) / (9.0f * s)));
            if (d < TK_HW + 3.0f + r) ok = 0;
        }
        for (int k = 0; k < placed && ok; k++) {
            float dx = px[k] - x, dz = pz[k] - z;
            if (dx * dx + dz * dz < 6.5f * 6.5f) ok = 0;
        }
        if (!ok) continue;
        px[placed] = x; pz[placed] = z; placed++;
        float t = rnd();
        if (t < 0.90f && pines < 170) {
            int cx = (int)((x + 400) / 200), cz = (int)((z + 280) / 187);
            cx = cx < 0 ? 0 : cx > 3 ? 3 : cx;
            cz = cz < 0 ? 0 : cz > 2 ? 2 : cz;
            M = &tkForest[cz * 4 + cx];
            pine(x, 0, z, s);
            M = &tkScene;
            pines++;
        } else if (t < 0.96f && mush < 8) { mushroom(x, z, 3 + rnd() * 2, 3.5f + rnd() * 1.5f); mush++; }
        else if (rocks < 10) {
            superEllipsoid(P(x, 1.2f, z), 3.0f + rnd() * 2, 2.0f + rnd(), 3.0f + rnd() * 2, 0.75f, 5, 8, TK_ROCK);
            rocks++;
        }
    }
    /* chevron signs on the outside of the two big bends */
    for (int side = 0; side < 2; side++) {
        int i = side ? NT * 3 / 4 : NT / 4;
        float want = side ? -1.0f : 1.0f;
        float lat = (ts[i].rx * want > 0) ? (TK_HW + 4.0f) : -(TK_HW + 4.0f);
        V3 p = tkE(i, lat, 0);
        V3 toTrack = norm(P(ts[i].x - p.x, 0, ts[i].z - p.z));
        chevron(P(p.x, p.y, p.z), toTrack);
        V3 p2 = tkE(i + 6, lat, 0);
        chevron(P(p2.x, p2.y, p2.z), norm(P(ts[i + 6].x - p2.x, 0, ts[i + 6].z - p2.z)));
    }
    /* hot air balloons */
    for (int k = 0; k < 2; k++) {
        V3 b = k ? P(-110, 95, -190) : P(230, 120, 180);
        superEllipsoid(b, 9, 11, 9, 0.85f, 6, 10, k ? TK_RED : (Col){0.95f, 0.65f, 0.15f});
        box(b.x, b.y - 15, b.z, 1.2f, 0.8f, 1.2f, TK_FENCE_D);
    }
    mesh_done(M);
}

/* sunset sky dome: warm orange at the horizon, pink, then blue-violet; a glow around the sun.
   Drawn unlit and centred on the camera, so the lower band doubles as distance haze. */
static float adiffSky(float to, float from) {
    float d = to - from;
    while (d > PI) d -= 2 * PI;
    while (d < -PI) d += 2 * PI;
    return d;
}
static Mesh tkSky;
static Col skyCol(float el, float az) {
    float t = el <= 0 ? 0 : sqrtf(el / (PI / 2));
    Col hz = {1.0f, 0.70f, 0.50f}, mid = {0.93f, 0.52f, 0.62f}, top = {0.30f, 0.38f, 0.72f}, c;
    if (el < 0) c = (Col){0.86f, 0.62f, 0.60f};
    else if (t < 0.45f) c = lerpc(hz, mid, t / 0.45f);
    else c = lerpc(mid, top, (t - 0.45f) / 0.55f);
    float sunAz = 0.7f, da = adiffSky(az, sunAz), de = el - 0.12f, g = expf(-(da * da + de * de * 2.0f) / 0.18f);
    c.r += (1.0f - c.r) * g * 0.8f; c.g += (0.88f - c.g) * g * 0.8f; c.b += (0.55f - c.b) * g * 0.6f;
    return c;
}
static void tkBuildSky(void) {
    const int nu = 11, nv = 28;
    const float R = 1000.0f;
    mesh_init(&tkSky, (nu - 1) * nv * 6);
    M = &tkSky;
    for (int i = 0; i < nu - 1; i++)
        for (int j = 0; j < nv; j++) {
            float e0 = -0.20f + (PI / 2 + 0.20f) * i / (nu - 1), e1 = -0.20f + (PI / 2 + 0.20f) * (i + 1) / (nu - 1);
            float a0 = 2 * PI * j / nv, a1 = 2 * PI * (j + 1) / nv;
            V3 p00 = P(R * cosf(e0) * cosf(a0), R * sinf(e0), R * cosf(e0) * sinf(a0)), p01 = P(R * cosf(e0) * cosf(a1), R * sinf(e0), R * cosf(e0) * sinf(a1));
            V3 p10 = P(R * cosf(e1) * cosf(a0), R * sinf(e1), R * cosf(e1) * sinf(a0)), p11 = P(R * cosf(e1) * cosf(a1), R * sinf(e1), R * cosf(e1) * sinf(a1));
            Col c00 = skyCol(e0, a0), c01 = skyCol(e0, a1), c10 = skyCol(e1, a0), c11 = skyCol(e1, a1);
            V3 n = P(0, 1, 0);
            vn(p00, n, c00); vn(p10, n, c10); vn(p11, n, c11);
            vn(p00, n, c00); vn(p11, n, c11); vn(p01, n, c01);
        }
    mesh_done(M);
}

/* allocate every mesh once; tracks are built into them when a race starts */
static void tkAlloc(void) {
    for (int c = 0; c < NCH; c++) mesh_init(&tkChunk[c], 7000);
    mesh_init(&tkScene, 34000);
    mesh_init(&tkMill, 6000);
    mesh_init(&tkWheel, 3000);
    for (int c = 0; c < 12; c++) mesh_init(&tkForest[c], 9000);
    tkBuildSky();
}
static void tkReset(void) {
    for (int c = 0; c < NCH; c++) tkChunk[c].n = 0;
    tkScene.n = tkMill.n = tkWheel.n = 0;
    for (int c = 0; c < 12; c++) { tkForest[c].n = 0; tkFx[c] = -300.0f + 200.0f * (c % 4); tkFz[c] = -187.0f + 187.0f * (c / 4); }
}
static void tkLoadTimber(void) {
    tkBuildSpline();
    tkReset();
    for (int c = 0; c < NCH; c++) tkBuildChunkTimber(c);
    tkBuildSceneTimber();
    for (int c = 0; c < 12; c++) { M = &tkForest[c]; mesh_done(M); }
}
