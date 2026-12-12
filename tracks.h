/* tracks.h - spline-based elevated tracks for MOTORVOLT: GEAR SHIFT.
   Track 2 "Timber Heights": an original figure-eight with an overpass, built on stilts
   above a mushroom forest. The track is described by control points; the code resamples
   them into evenly spaced samples (position, tangent, right vector) used for the mesh,
   for physics (road height, lateral offset, falling off) and for lap progress.
   Needs (from main/kartmodel): Mesh, M, P/add/sub/mul, quad, box, beam, tube2, superEllipsoid,
   mesh_init, mesh_done, rnd, colours. */

#define NT 220          /* samples around the loop */
#define NCH 10          /* mesh chunks (distance culled) */
#define TK_HW 7.5f      /* half road width */
#define TK_CTL 36       /* control points */
#define TK_START 12     /* sample index of the start line */

typedef struct { float x, y, z, tx, tz, rx, rz; } TS;
typedef struct { int i; float a, l, yr; int on; } TInfo;

static TS ts[NT];
static float tkLen, tkSeg;
static Mesh tkChunk[NCH], tkScene;
static float tkCx[NCH], tkCz[NCH], tkCr[NCH];

static const Col TK_WOOD[5] = {{0.80f, 0.47f, 0.30f}, {0.74f, 0.40f, 0.26f}, {0.86f, 0.58f, 0.36f}, {0.78f, 0.66f, 0.34f}, {0.70f, 0.36f, 0.24f}},
                 TK_ASPH = {0.22f, 0.21f, 0.23f}, TK_SIDE = {0.45f, 0.30f, 0.18f}, TK_STEEL = {0.55f, 0.56f, 0.60f},
                 TK_TEAL = {0.12f, 0.42f, 0.42f}, TK_GREEN = {0.22f, 0.55f, 0.25f}, TK_CREAM = {0.85f, 0.80f, 0.60f},
                 TK_OLIVE = {0.75f, 0.65f, 0.25f}, TK_ORANGE = {0.85f, 0.45f, 0.22f};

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
        if (d < bd) { bd = d; best = i; }
    }
    TS *s = &ts[best];
    float dx = x - s->x, dz = z - s->z, a = dx * s->tx + dz * s->tz, l = dx * s->rx + dz * s->rz, yr;
    if (a >= 0) {
        TS *n = &ts[(best + 1) % NT];
        float f = a / tkSeg; if (f > 1) f = 1;
        yr = s->y + (n->y - s->y) * f;
    } else {
        TS *p = &ts[(best + NT - 1) % NT];
        float f = 1 + a / tkSeg; if (f < 0) f = 0;
        yr = p->y + (s->y - p->y) * f;
    }
    o->i = best; o->a = a; o->l = l; o->yr = yr;
    o->on = fabsf(l) <= TK_HW + 0.8f;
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
static Col tkTile(int i, int lane) {
    unsigned h = (unsigned)(i / 3) * 2654435761u + (unsigned)lane * 40503u + 977u;
    h ^= h >> 13; h *= 2246822519u; h ^= h >> 16;
    unsigned p = h % 9;
    return p == 0 ? TK_ASPH : TK_WOOD[p % 5];
}

static void tkBuildChunk(int c) {
    const int CH = NT / NCH, i0 = c * CH, i1 = i0 + CH;
    M = &tkChunk[c];
    for (int i = i0; i < i1; i++) {
        for (int lane = 0; lane < 4; lane++) {
            float l0 = -TK_HW + lane * (TK_HW / 2), l1 = l0 + TK_HW / 2;
            quad(tkE(i, l0, 0), tkE(i, l1, 0), tkE(i + 1, l1, 0), tkE(i + 1, l0, 0), tkTile(i, lane));
        }
        Col cb = ((i / 2) & 1) ? RED : WHITE;
        for (int sd = -1; sd <= 1; sd += 2) {
            float a = TK_HW * sd, b = (TK_HW + 0.8f) * sd;
            quad(tkE(i, a, 0.14f), tkE(i, b, 0.14f), tkE(i + 1, b, 0.14f), tkE(i + 1, a, 0.14f), cb);
            quad(tkE(i, b, 0.14f), tkE(i + 1, b, 0.14f), tkE(i + 1, b, -0.9f), tkE(i, b, -0.9f), TK_SIDE);
            quad(tkE(i, a, 0), tkE(i + 1, a, 0), tkE(i + 1, a, 0.14f), tkE(i, a, 0.14f), cb);
            if ((i % 6) == 0) { /* red guard posts */
                V3 p = tkE(i, (TK_HW + 1.3f) * sd, 0.55f);
                box(p.x, p.y, p.z, 0.3f, 0.5f, 0.3f, RED);
                box(p.x, p.y + 0.55f, p.z, 0.34f, 0.06f, 0.34f, WHITE);
            }
        }
        /* wooden stilts under the high parts, skipped where another level of the road is close by */
        if ((i % 10) == 5 && ts[i].y > 2.5f) {
            int ok = 1;
            for (int k = 0; k < NT && ok; k++) {
                float dx = ts[k].x - ts[i].x, dz = ts[k].z - ts[i].z;
                if (dx * dx + dz * dz < 14 * 14 && fabsf(ts[k].y - ts[i].y) > 4) ok = 0;
            }
            if (ok) {
                V3 pl = tkE(i, -(TK_HW - 1.2f), 0), pr = tkE(i, TK_HW - 1.2f, 0);
                float top = ts[i].y - 0.9f;
                box(pl.x, top / 2, pl.z, 0.3f, top / 2, 0.3f, TK_SIDE);
                box(pr.x, top / 2, pr.z, 0.3f, top / 2, 0.3f, TK_SIDE);
                beam(tkE(i, -(TK_HW - 1.2f), -1.2f), tkE(i, TK_HW - 1.2f, -1.2f), 0.12f, TK_SIDE);
                beam(P(pl.x, top, pl.z), P(pr.x, top * 0.4f, pr.z), 0.07f, TK_STEEL);
                beam(P(pr.x, top, pr.z), P(pl.x, top * 0.4f, pl.z), 0.07f, TK_STEEL);
            }
        }
    }
    if (TK_START >= i0 && TK_START < i1) { /* checkered start line + gantry */
        for (int cc = 0; cc < 12; cc++)
            for (int r = 0; r < 2; r++) {
                float l0 = -TK_HW + cc * (2 * TK_HW / 12), l1 = l0 + 2 * TK_HW / 12;
                float f0 = r * 0.5f, f1 = f0 + 0.5f;
                V3 a = tkE(TK_START, l0, 0.03f), b = tkE(TK_START, l1, 0.03f), cn = tkE(TK_START + 1, l1, 0.03f), d = tkE(TK_START + 1, l0, 0.03f);
                V3 a0 = add(a, mul(sub(d, a), f0)), b0 = add(b, mul(sub(cn, b), f0)), a1 = add(a, mul(sub(d, a), f1)), b1 = add(b, mul(sub(cn, b), f1));
                quad(a0, b0, b1, a1, ((cc + r) & 1) ? BK : WHITE);
            }
        V3 p0 = tkE(TK_START, -(TK_HW + 1.2f), 0), p1 = tkE(TK_START, TK_HW + 1.2f, 0);
        box(p0.x, p0.y + 3.5f, p0.z, 0.4f, 3.5f, 0.4f, DK);
        box(p1.x, p1.y + 3.5f, p1.z, 0.4f, 3.5f, 0.4f, DK);
        beam(P(p0.x, p0.y + 7.2f, p0.z), P(p1.x, p1.y + 7.2f, p1.z), 0.55f, RED);
        beam(P(p0.x, p0.y + 7.9f, p0.z), P(p1.x, p1.y + 7.9f, p1.z), 0.12f, WHITE);
    }
    float cx = 0, cz = 0;
    for (int i = i0; i < i1; i++) { cx += ts[i].x; cz += ts[i].z; }
    cx /= CH; cz /= CH;
    float r = 0;
    for (int i = i0; i < i1; i++) { float dx = ts[i].x - cx, dz = ts[i].z - cz, d = sqrtf(dx * dx + dz * dz); if (d > r) r = d; }
    tkCx[c] = cx; tkCz[c] = cz; tkCr[c] = r + 15;
    mesh_done(M);
}

static void tkBuildScene(void) {
    M = &tkScene;
    quad(P(-1600, 0, -1600), P(-1600, 0, 1600), P(1600, 0, 1600), P(1600, 0, -1600), GRASS);
    float px[40], pz[40];
    int placed = 0;
    for (int tries = 0; tries < 400 && placed < 24; tries++) {
        float x = (rnd() * 2 - 1) * 320, z = (rnd() * 2 - 1) * 230;
        int ok = 1;
        for (int k = 0; k < NT && ok; k++) {
            float dx = ts[k].x - x, dz = ts[k].z - z;
            if (dx * dx + dz * dz < 26 * 26) ok = 0;
        }
        for (int k = 0; k < placed && ok; k++) {
            float dx = px[k] - x, dz = pz[k] - z;
            if (dx * dx + dz * dz < 16 * 16) ok = 0;
        }
        if (!ok) continue;
        px[placed] = x; pz[placed] = z; placed++;
        float t = rnd();
        if (t < 0.65f) { /* big blobby tree */
            float h = 10 + rnd() * 8, rc = 6 + rnd() * 3;
            tube2(P(x, 0, z), P(x, h, z), 1.1f, 6, TRUNK);
            superEllipsoid(P(x, h + rc * 0.5f, z), rc, rc * 1.25f, rc, 0.8f, 6, 9, rnd() < 0.6f ? TK_TEAL : TK_GREEN);
        } else { /* mushroom */
            float h = 3 + rnd() * 3;
            tube2(P(x, 0, z), P(x, h, z), 0.8f, 6, TK_CREAM);
            superEllipsoid(P(x, h + 0.9f, z), 4.5f, 2.2f, 4.5f, 0.8f, 6, 9, rnd() < 0.5f ? TK_OLIVE : TK_ORANGE);
        }
    }
    mesh_done(M);
}

static void tkInit(void) {
    tkBuildSpline();
    for (int c = 0; c < NCH; c++) { mesh_init(&tkChunk[c], 4500); tkBuildChunk(c); }
    mesh_init(&tkScene, 14000);
    tkBuildScene();
}
