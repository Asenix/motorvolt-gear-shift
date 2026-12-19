/* drain.h - track 3: STORM DRAIN CIRCUIT.
   The racers are already tiny, so the world is built giant: a concrete storm-drain box on a hilltop,
   a huge manhole cover, traffic cones as tall as houses, blades of grass like trees.
   Lap: start in front of the drain gate -> drive into the gate -> drop off the ledge into a long fall
   down the shaft -> land in the sewer -> serpentine sewer circuit -> corrugated exit pipe ->
   meadow loop that climbs the hill back to the gate.
   Built on the same sample system as Timber Heights (see tracks.h); the road is two pieces joined by a
   vertical gap (F_GAP) where the long fall happens. */

static const Col D_CONC = {0.62f, 0.62f, 0.60f}, D_CONC_D = {0.34f, 0.34f, 0.34f}, D_BRICK = {0.34f, 0.31f, 0.28f},
                 D_BRICK2 = {0.30f, 0.27f, 0.24f}, D_RIB = {0.20f, 0.18f, 0.17f}, D_FLOOR = {0.30f, 0.30f, 0.32f},
                 D_WATER = {0.12f, 0.30f, 0.30f}, D_RIPPLE = {0.35f, 0.58f, 0.58f}, D_PIPE_A = {0.50f, 0.52f, 0.54f},
                 D_PIPE_B = {0.30f, 0.32f, 0.34f}, D_COPPER = {0.62f, 0.36f, 0.20f}, D_ORANGE = {0.95f, 0.45f, 0.08f},
                 D_RUST = {0.45f, 0.22f, 0.15f}, D_HAZ = {0.95f, 0.78f, 0.12f}, D_GRASS = {0.30f, 0.44f, 0.19f},
                 D_BLADE = {0.24f, 0.52f, 0.20f};
static const Col D_FOAM = {0.88f, 0.96f, 1.0f}, D_SPLASH = {0.45f, 0.72f, 0.92f}, D_POOL = {0.14f, 0.36f, 0.44f};
static int dN1, dMouth; /* first sample of the sewer piece, sample where the exit pipe ends */

/* open Catmull-Rom through c[0..n-1], resampled every ~d metres (xz arc length); returns the sample count */
static int dSamplePiece(const V3 *c, int n, float d, TS *out, int maxOut, int dropLast, float *lenOut) {
    static V3 q[90], fine[90 * 24 + 2];
    static float cum[90 * 24 + 2];
    q[0] = c[0];
    for (int i = 0; i < n; i++) q[i + 1] = c[i];
    q[n + 1] = c[n - 1];
    int nf = 0;
    for (int i = 1; i <= n - 1; i++)
        for (int j = 0; j < 24; j++) crPoint(q, n + 2, i, (float)j / 24, &fine[nf++]);
    fine[nf++] = c[n - 1];
    cum[0] = 0;
    for (int i = 0; i + 1 < nf; i++) {
        float dx = fine[i + 1].x - fine[i].x, dz = fine[i + 1].z - fine[i].z;
        cum[i + 1] = cum[i] + sqrtf(dx * dx + dz * dz);
    }
    float L = cum[nf - 1];
    *lenOut = L;
    int ns = (int)(L / d) + 1;
    float dd = L / (ns - 1);
    int cnt = ns - dropLast, j = 0;
    if (cnt > maxOut) cnt = maxOut;
    for (int k = 0; k < cnt; k++) {
        float s = k * dd;
        while (j < nf - 2 && cum[j + 1] < s) j++;
        float f = (s - cum[j]) / (cum[j + 1] - cum[j] + 1e-6f);
        out[k].x = fine[j].x + (fine[j + 1].x - fine[j].x) * f;
        out[k].y = fine[j].y + (fine[j + 1].y - fine[j].y) * f;
        out[k].z = fine[j].z + (fine[j + 1].z - fine[j].z) * f;
    }
    return cnt;
}

static void dBuildSamples(void) {
    V3 p1[6] = {P(-130, 30, 0), P(-100, 30, -6), P(-72, 30, 5), P(-44, 30, 0), P(0, 30, 0), P(28, 30, 0)};
    static const float route2[][3] = {{28.0f, 2.0f, 0.0f}, {58.0f, 2.0f, 4.0f}, {90.0f, 3.5f, -5.0f}, {122.0f, 5.0f, 4.0f}, {146.0f, 5.6f, 0.0f}, {168.0f, 5.8f, 0.0f}, {180.6f, 5.6f, -2.5f}, {191.3f, 5.5f, -9.7f}, {198.5f, 5.3f, -20.4f}, {201.0f, 5.2f, -33.0f}, {198.5f, 5.0f, -45.6f}, {191.3f, 4.9f, -56.3f}, {180.6f, 4.8f, -63.5f}, {168.0f, 4.6f, -66.0f}, {140.0f, 4.2f, -66.0f}, {114.0f, 3.4f, -61.0f}, {90.0f, 2.6f, -70.0f}, {62.0f, 2.4f, -66.0f}, {49.0f, 2.5f, -68.6f}, {38.0f, 2.7f, -76.0f}, {30.6f, 2.9f, -87.0f}, {28.0f, 3.0f, -100.0f}, {30.6f, 3.1f, -113.0f}, {38.0f, 3.3f, -124.0f}, {49.0f, 3.5f, -131.4f}, {62.0f, 3.6f, -134.0f}, {96.0f, 4.4f, -138.0f}, {130.0f, 5.4f, -130.0f}, {160.0f, 6.4f, -140.0f}, {190.0f, 6.8f, -131.0f}, {220.0f, 6.2f, -137.0f}, {244.0f, 5.2f, -126.0f}, {258.0f, 4.6f, -118.0f}, {296.0f, 4.8f, -116.0f}, {332.0f, 5.4f, -132.0f}, {350.0f, 6.8f, -170.0f}, {332.0f, 8.8f, -206.0f}, {296.0f, 10.5f, -226.0f}, {262.0f, 12.0f, -232.0f}, {228.0f, 13.2f, -248.0f}, {190.0f, 14.6f, -262.0f}, {140.0f, 15.6f, -262.0f}, {100.0f, 15.0f, -254.0f}, {60.0f, 17.0f, -250.0f}, {20.0f, 18.6f, -238.0f}, {-20.0f, 20.4f, -216.0f}, {-56.0f, 22.0f, -222.0f}, {-94.0f, 23.8f, -202.0f}, {-130.0f, 25.6f, -172.0f}, {-152.0f, 26.8f, -132.0f}, {-148.0f, 27.6f, -96.0f}, {-166.0f, 28.6f, -62.0f}, {-178.0f, 29.2f, -34.0f}, {-170.0f, 29.6f, -14.0f}, {-154.0f, 29.9f, -3.0f}, {-136.0f, 30.0f, 0.0f}, {-130.0f, 30.0f, 0.0f}};
    V3 p2[64];
    int n = 0;
    for (unsigned k = 0; k < sizeof(route2) / sizeof(route2[0]); k++) p2[n++] = P(route2[k][0], route2[k][1], route2[k][2]);

    float L1, L2;
    int n1 = dSamplePiece(p1, 6, 4.4f, ts, 60, 0, &L1);
    int n2 = dSamplePiece(p2, n, 4.4f, ts + n1, NTMAX - n1, 1, &L2); /* last sample = start of piece 1 */
    nt = n1 + n2;
    dN1 = n1;
    tkSeg = (L1 + L2) / nt;
    tkLen = tkSeg * nt;
    for (int k = 0; k < nt; k++) {
        int nx = (k + 1) % nt, pv = (k + nt - 1) % nt;
        float tx = ts[nx].x - ts[pv].x, tz = ts[nx].z - ts[pv].z, l = sqrtf(tx * tx + tz * tz);
        if (l < 0.01f) { tx = 1; tz = 0; l = 1; }
        ts[k].tx = tx / l; ts[k].tz = tz / l;
        ts[k].rx = -ts[k].tz; ts[k].rz = ts[k].tx;
        ts[k].hw = 8; ts[k].flag = F_WALL;
    }
    /* piece 1: apron, gate tunnel, platform over the shaft */
    for (int k = 0; k < n1; k++) {
        float x = ts[k].x;
        if (x >= -6 && x < 20) { ts[k].hw = 9; ts[k].flag = F_WALL | F_TUN | F_ARCH; }
        else if (x >= 20) { ts[k].hw = 9.5f; ts[k].flag = F_WALL | F_TUN; }
        if (k >= n1 - 3) ts[k].flag |= F_DROP;
    }
    ts[n1 - 1].flag |= F_GAP;
    /* piece 2: shaft floor, sewer, exit pipe, meadow */
    float bd = 1e9f;
    dMouth = n1 + 4;
    for (int k = n1 + 4; k < nt; k++) { float dx = ts[k].x - 258, dz = ts[k].z + 118, d = dx * dx + dz * dz; if (d < bd) { bd = d; dMouth = k; } }
    for (int k = n1; k < nt; k++) {
        if (k < n1 + 4) { ts[k].hw = 9.5f; ts[k].flag = F_WALL | F_TUN | F_DROP | F_UNDER; }
        else if (k <= dMouth - 17) { ts[k].hw = 8; ts[k].flag = F_WALL | F_TUN | F_ARCH | F_UNDER; }
        else if (k <= dMouth) { ts[k].hw = 5.5f; ts[k].flag = F_WALL | F_TUN | F_ARCH | F_UNDER; }
    }
    /* start line on the apron, boost pads: blue chevrons in the sewer, one on the meadow */
    float bx = 1e9f;
    tkStart = 14;
    for (int k = 0; k < n1; k++) { float d = fabsf(ts[k].x + 36); if (d < bx) { bx = d; tkStart = k; } }
    tkPads[0] = n1 + 30; tkPads[1] = n1 + 78; tkPads[2] = n1 + 126; tkPads[3] = dMouth + 70; tkNPads = 4;
    tkPadA = (Col){0.15f, 0.65f, 1.0f}; tkPadB = (Col){0.75f, 0.95f, 1.0f};
}

/* terrain height: embankments under the surface road, earth mounds over the buried sewer */
static float dTerrain(float x, float z) {
    float hs = 0, hm = 0, roadY = -1e9f, roadD = 1e9f, roadHw = 8;
    for (int i = 0; i < nt; i++) {
        float dx = x - ts[i].x, dz = z - ts[i].z, d2 = dx * dx + dz * dz;
        if (d2 > 70 * 70) continue;
        float d = sqrtf(d2);
        if (ts[i].flag & F_UNDER) { /* earth mound over the buried sewer */
            float v = ts[i].y + 3 + ts[i].hw + 4 - 0.45f * fmaxf(0, d - (ts[i].hw + 9));
            if (v > hm) hm = v;
        } else { /* embankment under the surface road: always BELOW the road so it never blocks the view */
            float v = ts[i].y - 0.7f - 0.5f * fmaxf(0, d - (ts[i].hw + 3.5f));
            if (v > hs) hs = v;
            if (!(ts[i].flag & F_GAP) && d < roadD) { roadD = d; roadY = ts[i].y - 0.7f; roadHw = ts[i].hw; }
        }
    }
    if (roadD < 36.0f) hm = 0; /* near the surface road the buried pipe sticks out of the hillside */
    float h = fmaxf(hs, hm);
    if (roadD < roadHw + 2.0f && roadY < h) h = roadY;
    return h < 0 ? 0 : h;
}

static void dArchRing(int i, float hw, float h0, V3 *o) {
    o[0] = tkE(i, -hw, 0); o[1] = tkE(i, -hw, h0);
    for (int j = 0; j < 8; j++) { float t = PI - (j + 1) * PI / 9; o[2 + j] = tkE(i, hw * cosf(t), h0 + hw * sinf(t)); }
    o[10] = tkE(i, hw, h0); o[11] = tkE(i, hw, 0);
}

static void slabBox(float f0, float f1, float l0, float l1, float y0, float y1, Col k) {
    V3 p[8] = {tkF(f0, l0, y0), tkF(f0, l1, y0), tkF(f1, l1, y0), tkF(f1, l0, y0), tkF(f0, l0, y1), tkF(f0, l1, y1), tkF(f1, l1, y1), tkF(f1, l0, y1)};
    hex(p, k);
}
/* dark round opening in a tunnel wall, with a concrete rim */
static void wallMouth(int i, float lw, float yc, float r, int sd) {
    V3 tg = P(ts[i % nt].tx, 0, ts[i % nt].tz), cen = tkE(i, lw, yc), in = P(-ts[i % nt].rx * sd * 0.04f, 0, -ts[i % nt].rz * sd * 0.04f);
    for (int k = 0; k < 10; k++) {
        float a0 = 2 * PI * k / 10, a1 = 2 * PI * (k + 1) / 10;
        V3 o0 = add(mul(tg, r * cosf(a0)), P(0, r * sinf(a0), 0)), o1 = add(mul(tg, r * cosf(a1)), P(0, r * sinf(a1), 0));
        V3 q0 = add(mul(tg, (r + 0.5f) * cosf(a0)), P(0, (r + 0.5f) * sinf(a0), 0)), q1 = add(mul(tg, (r + 0.5f) * cosf(a1)), P(0, (r + 0.5f) * sinf(a1), 0));
        tri(add(cen, in), add(add(cen, o0), in), add(add(cen, o1), in), (Col){0.03f, 0.03f, 0.04f});
        quad(add(add(cen, o0), in), add(add(cen, q0), in), add(add(cen, q1), in), add(add(cen, o1), in), (Col){0.42f, 0.42f, 0.40f});
    }
}

static void tkBuildChunkDrain(int c) {
    const int CH = (nt + NCH - 1) / NCH, i0 = c * CH, i1 = (i0 + CH < nt) ? i0 + CH : nt;
    M = &tkChunk[c];
    for (int i = i0; i < i1; i++) {
        unsigned f = ts[i].flag;
        float hw = ts[i].hw;
        if (f & F_GAP) continue; /* no road between here and the landing floor */
        if (f & F_ARCH) { /* tunnel: floor with a stream, brick arch, ribs, pipes, lamps */
            const float wl = hw > 6.5f ? 5.0f : 3.0f; /* width of the stream along the left wall */
            quad(tkE(i, -hw + wl, 0), tkE(i, hw, 0), tkE(i + 1, hw, 0), tkE(i + 1, -hw + wl, 0), (i & 1) ? D_FLOOR : (Col){0.33f, 0.33f, 0.35f});
            quad(tkE(i, -hw, 0.07f), tkE(i, -hw + wl, 0.07f), tkE(i + 1, -hw + wl, 0.07f), tkE(i + 1, -hw, 0.07f), D_WATER);
            quad(tkE(i, -hw + wl, 0.10f), tkE(i, -hw + wl + 0.35f, 0.10f), tkE(i + 1, -hw + wl + 0.35f, 0.10f), tkE(i + 1, -hw + wl, 0.10f), D_RIPPLE); /* wet edge */
            for (int rp = 0; rp < 2; rp++) { /* ripples that drift across segments */
                float lo = -hw + 0.6f + rp * 2.2f + ((i + rp) % 3) * 0.25f;
                if (((i + rp * 2) & 1) == 0) quad(tkE(i + 0.2f, lo, 0.13f), tkE(i + 0.2f, lo + 0.7f, 0.13f), tkE(i + 0.8f, lo + 0.7f, 0.13f), tkE(i + 0.8f, lo, 0.13f), D_RIPPLE);
            }
            if (hw > 6.5f && (i % 14) == 5) { /* storm-drain outfall: a round pipe in the wall pouring into the stream */
                int sd = ((i / 14) & 1) ? 1 : -1;
                float lw = sd * (hw - 0.05f);
                V3 tg = P(ts[i % nt].tx, 0, ts[i % nt].tz), cen = tkE(i, lw, 5.6f);
                for (int k = 0; k < 8; k++) {
                    float a0 = 2 * PI * k / 8, a1 = 2 * PI * (k + 1) / 8;
                    V3 p0 = add(cen, add(mul(tg, 1.0f * cosf(a0)), P(0, 1.0f * sinf(a0), 0))), p1 = add(cen, add(mul(tg, 1.0f * cosf(a1)), P(0, 1.0f * sinf(a1), 0)));
                    tri(cen, p0, p1, (Col){0.04f, 0.04f, 0.05f});
                }
                V3 f0 = tkE(i, lw - sd * 0.1f, 4.6f), f1 = add(f0, mul(tg, 1.5f));
                quad(f0, f1, add(f1, P(sd * -0.5f * ts[i % nt].rx, -4.6f, sd * -0.5f * ts[i % nt].rz)), add(f0, P(sd * -0.5f * ts[i % nt].rx, -4.6f, sd * -0.5f * ts[i % nt].rz)), D_FOAM);
                quad(tkE(i, lw - sd * 0.5f, 0.05f), tkE(i, lw - sd * 2.2f, 0.05f), add(tkE(i, lw - sd * 2.2f, 0.05f), mul(tg, 1.5f)), add(tkE(i, lw - sd * 0.5f, 0.05f), mul(tg, 1.5f)), D_FOAM);
            }
            const float h0 = hw > 6.5f ? 3.0f : 0.8f;
            V3 r0[12], r1[12];
            dArchRing(i, hw, h0, r0);
            dArchRing(i + 1, hw, h0, r1);
            int pipe = hw < 6.5f;
            for (int j = 0; j < 11; j++) { /* all eleven wall/arch strips, floor edge to floor edge */
                if (pipe) { /* corrugated: alternating ring halves */
                    V3 m0 = mul(add(r0[j], r1[j]), 0.5f), m1 = mul(add(r0[j + 1], r1[j + 1]), 0.5f);
                    quad(r0[j], r0[j + 1], m1, m0, (i & 1) ? D_PIPE_A : D_PIPE_B);
                    quad(m0, m1, r1[j + 1], r1[j], (i & 1) ? D_PIPE_B : D_PIPE_A);
                } else {
                    int gate = ts[i].x < 21 && ts[i].y > 20; /* the pipe inside the concrete slab */
                    Col k = gate ? (((i % 4) == 0) ? (Col){0.38f, 0.38f, 0.37f} : ((i & 1) ? (Col){0.58f, 0.58f, 0.56f} : (Col){0.52f, 0.52f, 0.50f}))
                                 : (((i % 4) == 0) ? D_RIB : ((i & 1) ? D_BRICK : D_BRICK2));
                    quad(r0[j], r0[j + 1], r1[j + 1], r1[j], k);
                }
            }
            if (!pipe) {
                if ((i % 17) == 9) wallMouth(i, ((i / 17) & 1 ? 1 : -1) * (hw - 0.08f), 3.0f, 2.4f, ((i / 17) & 1 ? 1 : -1)); /* side tunnel */
                if ((i % 9) == 3) { /* floor grate with bars */
                    quad(tkE(i + 0.2f, 1.0f, 0.10f), tkE(i + 0.2f, 3.6f, 0.10f), tkE(i + 0.8f, 3.6f, 0.10f), tkE(i + 0.8f, 1.0f, 0.10f), (Col){0.04f, 0.04f, 0.05f});
                    for (int bar = 0; bar < 4; bar++) quad(tkE(i + 0.2f, 1.2f + bar * 0.65f, 0.13f), tkE(i + 0.2f, 1.45f + bar * 0.65f, 0.13f), tkE(i + 0.8f, 1.45f + bar * 0.65f, 0.13f), tkE(i + 0.8f, 1.2f + bar * 0.65f, 0.13f), (Col){0.34f, 0.34f, 0.36f});
                }
                if ((i % 11) == 2) { /* a bold paint slash on the right wall */
                    Col pc = ((i / 11) & 1) ? (Col){0.64f, 0.95f, 0.10f} : D_ORANGE;
                    quad(tkE(i, hw - 0.05f, 0.5f), tkE(i + 0.5f, hw - 0.05f, 0.5f), tkE(i + 1.0f, hw - 0.05f, 2.7f), tkE(i + 0.5f, hw - 0.05f, 2.7f), pc);
                }
                if ((i % 2) == 0) {
                    beam(tkE(i, -(hw - 0.5f), 4.0f), tkE(i + 2, -(hw - 0.5f), 4.0f), 0.40f, D_PIPE_A);
                    beam(tkE(i, hw - 0.5f, 4.6f), tkE(i + 2, hw - 0.5f, 4.6f), 0.28f, D_COPPER);
                }
                if ((i % 3) == 0) { V3 p = tkE(i, (i & 1 ? 1 : -1) * (hw - 0.5f), 6.5f); box(p.x, p.y, p.z, 0.22f, 0.3f, 0.22f, TK_LAMP); }
            }
        } else if (f & F_TUN) { /* shaft floor / platform */
            quad(tkE(i, -hw, 0), tkE(i, hw, 0), tkE(i + 1, hw, 0), tkE(i + 1, -hw, 0), D_CONC);
        } else { /* surface road with orange/white barriers */
            quad(tkE(i, -hw, 0), tkE(i, hw, 0), tkE(i + 1, hw, 0), tkE(i + 1, -hw, 0), (i & 1) ? TK_ASPH : TK_ASPH2);
            if ((i & 1) == 0) quad(tkE(i, -0.13f, 0.07f), tkE(i, 0.13f, 0.07f), tkE(i + 1, 0.13f, 0.07f), tkE(i + 1, -0.13f, 0.07f), TK_LINE);
            if (i > dMouth && i <= dMouth + 26) quad(tkE(i, -hw + 0.4f, 0.10f), tkE(i, -hw + 3.4f, 0.10f), tkE(i + 1, -hw + 3.4f, 0.10f), tkE(i + 1, -hw + 0.4f, 0.10f), D_WATER); /* stream runs out of the pipe */
            for (int sd = -1; sd <= 1; sd += 2) {
                float a = (hw - 0.55f) * sd, b = (hw - 0.35f) * sd, e = (hw + 0.3f) * sd;
                quad(tkE(i, a, 0.07f), tkE(i, b, 0.07f), tkE(i + 1, b, 0.07f), tkE(i + 1, a, 0.07f), TK_LINE);
                quad(tkE(i, e, 0.2f), tkE(i + 1, e, 0.2f), tkE(i + 1, e, 1.3f), tkE(i, e, 1.3f), ((i / 2) & 1) ? D_ORANGE : WHITE);
                quad(tkE(i, e, 1.3f), tkE(i + 1, e, 1.3f), tkE(i + 1, e + 0.3f * sd, 1.3f), tkE(i, e + 0.3f * sd, 1.3f), DK);
                if ((i % 4) == 0) { V3 p = tkE(i, e, 0.7f); box(p.x, p.y, p.z, 0.12f, 0.7f, 0.12f, DK); }
            }
        }
        if (i == dMouth) { /* concrete headwall frame where the pipe comes out of the hillside */
            float hwm = ts[i].hw;
            slabBox(i + 1.0f, i + 2.4f, hwm + 0.4f, hwm + 5.0f, 0, 12, D_CONC);
            slabBox(i + 1.0f, i + 2.4f, -hwm - 5.0f, -hwm - 0.4f, 0, 12, D_CONC);
            slabBox(i + 1.0f, i + 2.4f, -hwm - 5.0f, hwm + 5.0f, 7.4f, 12, D_CONC);
            slabBox(i + 0.9f, i + 1.0f, -hwm - 5.0f, hwm + 5.0f, 11.6f, 12.4f, D_CONC_D); /* weathered cap */
        }
        /* boost pads (blue chevrons) */
        for (int k = 0; k < tkNPads; k++)
            if (i == tkPads[k]) {
                quad(tkF(i + 0.15f, -2.9f, 0.07f), tkF(i + 0.15f, 2.9f, 0.07f), tkF(i + 3.1f, 2.9f, 0.07f), tkF(i + 3.1f, -2.9f, 0.07f), (Col){0.06f, 0.10f, 0.16f});
                for (int q = 0; q < 3; q++) {
                    float f0 = 0.4f + q * 0.9f;
                    Col pc = (q & 1) ? tkPadB : tkPadA;
                    quad(tkF(i + f0, -2.5f, 0.12f), tkF(i + f0 + 0.45f, -2.5f, 0.12f), tkF(i + f0 + 0.95f, 0, 0.12f), tkF(i + f0 + 0.5f, 0, 0.12f), pc);
                    quad(tkF(i + f0, 2.5f, 0.12f), tkF(i + f0 + 0.45f, 2.5f, 0.12f), tkF(i + f0 + 0.95f, 0, 0.12f), tkF(i + f0 + 0.5f, 0, 0.12f), pc);
                }
            }
    }
    if (tkStart >= i0 && tkStart < i1) { /* checkered start/finish line and banner gantry */
        for (int cc = 0; cc < 12; cc++)
            for (int r = 0; r < 2; r++) {
                float hw = ts[tkStart].hw, l0 = -hw + cc * (2 * hw / 12), l1 = l0 + 2 * hw / 12, f0 = r * 0.5f, f1 = f0 + 0.5f;
                V3 a = tkE(tkStart, l0, 0.10f), b = tkE(tkStart, l1, 0.10f), cn = tkE(tkStart + 1, l1, 0.10f), d = tkE(tkStart + 1, l0, 0.10f);
                V3 a0 = add(a, mul(sub(d, a), f0)), b0 = add(b, mul(sub(cn, b), f0)), a1 = add(a, mul(sub(d, a), f1)), b1 = add(b, mul(sub(cn, b), f1));
                quad(a0, b0, b1, a1, ((cc + r) & 1) ? BK : WHITE);
            }
        float hw = ts[tkStart].hw + 1.0f;
        V3 p0 = tkE(tkStart, -hw, 0), p1 = tkE(tkStart, hw, 0);
        box(p0.x, p0.y + 3.5f, p0.z, 0.35f, 3.5f, 0.35f, DK);
        box(p1.x, p1.y + 3.5f, p1.z, 0.35f, 3.5f, 0.35f, DK);
        beam(P(p0.x, p0.y + 7.0f, p0.z), P(p1.x, p1.y + 7.0f, p1.z), 0.8f, (Col){0.08f, 0.08f, 0.09f}); /* banner */
        for (int k = 0; k < 4; k++) { /* checkered ends */
            float t0 = k * 0.05f, t1 = t0 + 0.05f;
            V3 a = add(p0, mul(sub(p1, p0), t0)), b = add(p0, mul(sub(p1, p0), t1));
            V3 a2 = add(p1, mul(sub(p0, p1), t0)), b2 = add(p1, mul(sub(p0, p1), t1));
            box((a.x + b.x) / 2, p0.y + 7.0f + ((k & 1) ? 0.45f : -0.45f), (a.z + b.z) / 2, 0.45f, 0.4f, 0.45f, (k & 1) ? WHITE : BK);
            box((a2.x + b2.x) / 2, p1.y + 7.0f + ((k & 1) ? -0.45f : 0.45f), (a2.z + b2.z) / 2, 0.45f, 0.4f, 0.45f, (k & 1) ? BK : WHITE);
        }
    }
    float cx = 0, cz = 0;
    for (int i = i0; i < i1; i++) { cx += ts[i].x; cz += ts[i].z; }
    cx /= (i1 - i0); cz /= (i1 - i0);
    float r = 0;
    for (int i = i0; i < i1; i++) { float dx = ts[i].x - cx, dz = ts[i].z - cz, d = sqrtf(dx * dx + dz * dz); if (d > r) r = d; }
    tkCx[c] = cx; tkCz[c] = cz; tkCr[c] = r + 20;
    mesh_done(M);
}

static void discY(float cx, float cz, float y, float r0, float r1, int n, Col k) { /* flat ring facing up */
    for (int i = 0; i < n; i++) {
        float a0 = 2 * PI * i / n, a1 = 2 * PI * (i + 1) / n;
        quad(P(cx + r0 * cosf(a0), y, cz + r0 * sinf(a0)), P(cx + r1 * cosf(a0), y, cz + r1 * sinf(a0)),
             P(cx + r1 * cosf(a1), y, cz + r1 * sinf(a1)), P(cx + r0 * cosf(a1), y, cz + r0 * sinf(a1)), k);
    }
}

static void tkBuildSceneDrain(void) {
    M = &tkScene;
    for (int gx = 0; gx < 8; gx++)
        for (int gz = 0; gz < 8; gz++) {
            float x0 = -1600 + gx * 400, z0 = -1600 + gz * 400;
            quad(P(x0, -0.3f, z0), P(x0, -0.3f, z0 + 400), P(x0 + 400, -0.3f, z0 + 400), P(x0 + 400, -0.3f, z0), D_GRASS);
        }
    /* terrain, with a hole where the shaft is */
    {
        const float X0 = -270, Z0 = -300, S = 15;
        const int NX = 41, NZ = 25;
        static float hgt[41 * 25];
        for (int j = 0; j < NZ; j++) for (int i = 0; i < NX; i++) hgt[j * NX + i] = dTerrain(X0 + i * S, Z0 + j * S);
        for (int j = 0; j < NZ - 1; j++)
            for (int i = 0; i < NX - 1; i++) {
                float cx = X0 + (i + 0.5f) * S, cz = Z0 + (j + 0.5f) * S;
                if (cx > 14 && cx < 50 && cz > -15 && cz < 15) continue; /* the shaft */
                float h00 = hgt[j * NX + i], h10 = hgt[j * NX + i + 1], h11 = hgt[(j + 1) * NX + i + 1], h01 = hgt[(j + 1) * NX + i];
                float hm = (h00 + h10 + h11 + h01) * 0.25f, slope = fmaxf(fmaxf(fabsf(h00 - h11), fabsf(h10 - h01)), 0.0f);
                unsigned hs = (unsigned)(i * 73856093u ^ j * 19349663u); hs ^= hs >> 13;
                float nv = ((hs & 255) / 255.0f - 0.5f) * 0.07f;
                Col k = {D_GRASS.r + nv + hm * 0.004f, D_GRASS.g + nv - slope * 0.004f, D_GRASS.b + nv * 0.5f};
                if (slope > 12) k = (Col){0.36f, 0.32f, 0.26f}; /* steep earth banks */
                quad(P(X0 + i * S, h00, Z0 + j * S), P(X0 + (i + 1) * S, h10, Z0 + j * S), P(X0 + (i + 1) * S, h11, Z0 + (j + 1) * S), P(X0 + i * S, h01, Z0 + (j + 1) * S), k);
            }
    }
    /* the concrete storm-drain slab on the hilltop (like the real one): a thick roof slab that overhangs two stubby
       legs, a wide opening with vertical rebar hanging across it, a round pipe going in, and a rusty manhole cover on top */
    {
        const float bx0 = -6, bx1 = 46, bz = 22, yb = 28, ys = 44, yt = 52, gz = 9.5f;
        box(20, (ys + yt) / 2, 0, 29, (yt - ys) / 2, 25, D_CONC);                                         /* the overhanging slab */
        quad(P(bx0, yb, -bz), P(bx0, yb, -gz), P(bx0, ys, -gz), P(bx0, ys, -bz), D_CONC);                 /* front leg, left */
        quad(P(bx0, yb, gz), P(bx0, yb, bz), P(bx0, ys, bz), P(bx0, ys, gz), D_CONC);                     /* front leg, right */
        quad(P(bx0, yb, -gz), P(bx0, yb, gz), P(bx0, 30, gz), P(bx0, 30, -gz), D_CONC_D);                 /* under the road */
        quad(P(bx1, yb, -bz), P(bx1, yb, bz), P(bx1, ys, bz), P(bx1, ys, -bz), D_CONC);                   /* back */
        quad(P(bx0, yb, -bz), P(bx1, yb, -bz), P(bx1, ys, -bz), P(bx0, ys, -bz), D_CONC);                 /* sides */
        quad(P(bx0, yb, bz), P(bx1, yb, bz), P(bx1, ys, bz), P(bx0, ys, bz), D_CONC);
        quad(P(bx0 - 0.1f, ys - 0.05f, -gz), P(bx0 - 0.1f, ys - 0.05f, gz), P(-9.0f, ys - 0.05f, gz), P(-9.0f, ys - 0.05f, -gz), D_CONC_D);
        for (int k = 0; k < 6; k++) /* weathering streaks down the front of the slab */
            quad(P(-9.05f, 47.0f + (k & 1) * 1.5f, -19 + k * 7.6f), P(-9.05f, 47.0f + (k & 1) * 1.5f, -18.2f + k * 7.6f), P(-9.05f, yt, -18.2f + k * 7.6f), P(-9.05f, yt, -19 + k * 7.6f), (Col){0.54f, 0.54f, 0.52f});
        for (int k = 0; k < 5; k++) /* vertical rebar rods hanging from the slab across the opening */
            tube2(P(bx0 - 0.4f, ys, -8.6f + k * 4.3f), P(bx0 - 0.4f, 37.5f, -8.6f + k * 4.3f), 0.2f, 5, D_RUST);
        tube2(P(bx0 - 0.4f, ys, 8.3f), P(bx0 - 1.8f, 36.0f, 7.6f), 0.2f, 5, D_RUST); /* one bent rod, like in the photos */
        for (int k = 0; k < 6; k++) /* dirt scuffed bare in front of the opening */
            quad(P(-16 - k * 1.5f, 29.55f, -12 + k * 4.0f), P(-8 - k * 0.5f, 29.55f, -12 + k * 4.0f), P(-8 - k * 0.5f, 29.55f, -9 + k * 4.0f), P(-16 - k * 1.5f, 29.55f, -9 + k * 4.0f), (Col){0.42f, 0.31f, 0.20f});
        discY(26, -4, yt + 0.05f, 0, 13, 24, (Col){0.42f, 0.22f, 0.16f});          /* manhole: iron frame, grooved cover with a plaque band */
        discY(26, -4, yt + 0.1f, 0, 11, 24, (Col){0.34f, 0.18f, 0.14f});
        for (int k = 0; k < 4; k++) discY(26, -4, yt + 0.15f, 2.3f + k * 2.2f, 3.1f + k * 2.2f, 24, (Col){0.26f, 0.14f, 0.11f});
        quad(P(22, yt + 0.2f, -7), P(30, yt + 0.2f, -7), P(30, yt + 0.2f, -1), P(22, yt + 0.2f, -1), (Col){0.22f, 0.12f, 0.10f}); /* raised plaque */
        /* shaft interior: dark concrete walls from the sewer floor to the roof, with a glow at each level */
        const float sx0 = 20, sx1 = 44, sz = 9.5f, yf = 2, yc = 44.2f;
        quad(P(sx0, yf, -sz), P(sx1, yf, -sz), P(sx1, yc - 0.2f, -sz), P(sx0, yc - 0.2f, -sz), D_CONC_D);
        quad(P(sx0, yf, sz), P(sx1, yf, sz), P(sx1, yc - 0.2f, sz), P(sx0, yc - 0.2f, sz), D_CONC_D);
        quad(P(sx0, yf, -sz), P(sx0, yf, sz), P(sx0, 30, sz), P(sx0, 30, -sz), D_CONC_D);             /* west wall below the gate tunnel */
        quad(P(sx0, 43, -sz), P(sx0, 43, sz), P(sx0, yc - 0.2f, sz), P(sx0, yc - 0.2f, -sz), D_CONC_D);
        quad(P(sx0, 30, -sz), P(sx0, 30, -9), P(sx0, 43, -9), P(sx0, 43, -sz), D_CONC_D);
        quad(P(sx0, 30, 9), P(sx0, 30, sz), P(sx0, 43, sz), P(sx0, 43, 9), D_CONC_D);
        quad(P(sx1, 13.5f, -sz), P(sx1, 13.5f, sz), P(sx1, yc - 0.2f, sz), P(sx1, yc - 0.2f, -sz), D_CONC_D); /* east wall above the sewer mouth */
        quad(P(sx1, yf, -sz), P(sx1, yf, -8), P(sx1, 13.5f, -8), P(sx1, 13.5f, -sz), D_CONC_D);
        quad(P(sx1, yf, 8), P(sx1, yf, sz), P(sx1, 13.5f, sz), P(sx1, 13.5f, 8), D_CONC_D);
        quad(P(sx0, yc - 0.25f, -sz), P(sx1, yc - 0.25f, -sz), P(sx1, yc - 0.25f, sz), P(sx0, yc - 0.25f, sz), (Col){0.18f, 0.18f, 0.19f}); /* ceiling */
        quad(P(24, yf + 0.12f, -9.4f), P(44, yf + 0.12f, -9.4f), P(44, yf + 0.12f, 9.4f), P(24, yf + 0.12f, 9.4f), D_POOL); /* pool on the shaft floor */
        for (int w = 0; w < 3; w++) { /* three waterfalls from drain pipes high in the north and south walls */
            float wx = 26 + w * 7.0f, wz = (w & 1) ? 9.42f : -9.42f, sg = (w & 1) ? -1.0f : 1.0f;
            for (int k = 0; k < 8; k++) { /* dark pipe mouth at the top */
                float a0 = 2 * PI * k / 8, a1 = 2 * PI * (k + 1) / 8;
                tri(P(wx, 39, wz), P(wx + 1.4f * cosf(a0), 39 + 1.4f * sinf(a0), wz), P(wx + 1.4f * cosf(a1), 39 + 1.4f * sinf(a1), wz), (Col){0.04f, 0.04f, 0.05f});
            }
            quad(P(wx - 1.3f, 38, wz - sg * 0.02f), P(wx + 1.3f, 38, wz - sg * 0.02f), P(wx + 1.9f, yf + 0.1f, wz - sg * 0.02f), P(wx - 1.9f, yf + 0.1f, wz - sg * 0.02f), D_FOAM);
            quad(P(wx - 3.2f, yf + 0.08f, wz - sg * 0.1f), P(wx + 3.2f, yf + 0.08f, wz - sg * 0.1f), P(wx + 3.2f, yf + 0.08f, wz - sg * 3.0f), P(wx - 3.2f, yf + 0.08f, wz - sg * 3.0f), D_FOAM);
        }
        for (int sdw = -1; sdw <= 1; sdw += 2) { /* yellow warning boards with black chevrons on the platform walls */
            float zw = sdw * 9.42f;
            quad(P(21.5f, 31.0f, zw), P(26.5f, 31.0f, zw), P(26.5f, 34.5f, zw), P(21.5f, 34.5f, zw), D_HAZ);
            for (int k = 0; k < 3; k++) quad(P(22.0f + k * 1.4f, 31.3f, zw - sdw * 0.03f), P(22.7f + k * 1.4f, 31.3f, zw - sdw * 0.03f), P(23.2f + k * 1.4f, 34.2f, zw - sdw * 0.03f), P(22.5f + k * 1.4f, 34.2f, zw - sdw * 0.03f), BK);
        }
        beam(P(21.6f, 3.0f, 9.3f), P(21.6f, 43.0f, 9.3f), 0.12f, D_PIPE_B); /* maintenance ladder */
        beam(P(23.6f, 3.0f, 9.3f), P(23.6f, 43.0f, 9.3f), 0.12f, D_PIPE_B);
        for (int k = 0; k < 25; k++) box(22.6f, 3.5f + k * 1.6f, 9.3f, 1.0f, 0.07f, 0.07f, D_PIPE_A);
        discY(26, -4, 43.9f, 0, 3.4f, 14, (Col){1.0f, 0.95f, 0.65f});       /* light leaking through the manhole */
        discY(26, -4, 2.17f, 0, 4.2f, 14, (Col){0.62f, 0.80f, 0.88f});      /* its glow on the pool */
        for (int k = 0; k < 6; k++) { /* wall lamps going down the shaft */
            float y = 6 + k * 6.5f;
            box(sx0 + 12, y, -sz + 0.25f, 0.5f, 0.35f, 0.25f, TK_LAMP);
            box(sx0 + 12, y + 3, sz - 0.25f, 0.5f, 0.35f, 0.25f, TK_LAMP);
        }
        for (int k = 0; k < 6; k++) /* hazard stripes at the lip of the drop and on the landing floor */
            quad(P(26.5f + (k & 1) * 0.0f, 30.10f, -9 + k * 3), P(28.4f, 30.10f, -9 + k * 3), P(28.4f, 30.10f, -7.5f + k * 3), P(26.5f, 30.10f, -7.5f + k * 3), (k & 1) ? D_HAZ : BK);
        for (int k = 0; k < 6; k++)
            quad(P(30, yf + 0.10f, -9 + k * 3), P(34, yf + 0.10f, -9 + k * 3), P(34, yf + 0.10f, -7.5f + k * 3), P(30, yf + 0.10f, -7.5f + k * 3), (k & 1) ? D_HAZ : BK);
    }
    /* giant props: cones as tall as houses, grass blades like trees, boulders */
    {
        int placed = 0;
        for (int i = 0; i < nt && placed < 28; i += 11) {
            if (ts[i].flag & (F_TUN | F_UNDER)) continue;
            int sd = (placed & 1) ? 1 : -1;
            V3 p = tkE(i, sd * (ts[i].hw + 4.0f), 0);
            float y0 = dTerrain(p.x, p.z);
            cone(P(p.x, y0, p.z), 2.1f, 6.5f, 8, D_ORANGE);
            quad(P(p.x - 0.9f, y0 + 3.0f, p.z), P(p.x + 0.9f, y0 + 3.0f, p.z), P(p.x + 0.6f, y0 + 4.1f, p.z), P(p.x - 0.6f, y0 + 4.1f, p.z), WHITE);
            placed++;
        }
        float seed = 7.0f;
        for (int t = 0; t < 60; t++) {
            seed = fmodf(seed * 12.9898f + t * 78.233f, 997.0f);
            int i = (int)(fabsf(seed) * 7.0f) % nt;
            if (ts[i].flag & (F_TUN | F_UNDER)) continue;
            float lat = ((t & 1) ? 1 : -1) * (ts[i].hw + 6.0f + fmodf(fabsf(seed) * 3.7f, 22.0f));
            V3 p = tkE(i, lat, 0);
            float y0 = dTerrain(p.x, p.z);
            for (int b = 0; b < 5; b++) {
                float ox = (b - 2) * 0.9f, oz = ((b * 37) % 5 - 2) * 0.8f, h = 3.5f + ((b * 53 + t * 11) % 40) / 10.0f;
                cone(P(p.x + ox, y0, p.z + oz), 0.55f, h, 5, (b & 1) ? D_BLADE : D_GRASS);
            }
        }
        for (int k = 0; k < 10; k++) { /* boulders, two guarding the pipe mouth */
            int i = k < 2 ? dMouth : (dN1 + 60 + k * 24) % nt;
            if (ts[i].flag & F_TUN && k >= 2) continue;
            float lat = ((k & 1) ? 1 : -1) * (ts[i].hw + 9.0f + k);
            V3 p = tkE(i, lat, 0);
            float y0 = dTerrain(p.x, p.z);
            superEllipsoid(P(p.x, y0 + 1.5f, p.z), 4.5f + k * 0.4f, 3.0f, 4.0f + k * 0.3f, 0.75f, 5, 8, TK_ROCK);
        }
    }
    mesh_done(M);
}

static void tkLoadDrain(void) {
    dBuildSamples();
    tkReset();
    for (int c = 0; c < NCH; c++) tkBuildChunkDrain(c);
    tkBuildSceneDrain();
    for (int c = 0; c < 12; c++) { M = &tkForest[c]; mesh_done(M); }
}

static void tkLoad(int id) {
    if (id == 1) tkLoadTimber();
    else if (id == 2) tkLoadDrain();
}
