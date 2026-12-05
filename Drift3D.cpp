// Drift3D.cpp - bozii drift-i 3D bo C++ va OpenGL (bе kitobxonahoi berunī)
// Kompil:
//   g++ -std=c++17 -O2 Drift3D.cpp -o Drift3D.exe -mwindows -static -lopengl32 -lglu32 -lgdi32 -lwinmm
//
// Idorakunī:
//   W / Up      - gaz
//   S / Down    - tormoz / aqib
//   A D / <- -> - rul
//   SPACE       - tormozi dastī (handbrake) -> drift
//   C           - ivazi kamera
//   V           - ivazi moshin (modelҳoi papkai models\)
//   R           - az nav
//   ESC         - baromadan

#define _WIN32_WINNT 0x0601
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <mmsystem.h>
#include <GL/gl.h>
#include <GL/glu.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <deque>
#include <string>
#include <algorithm>

// ---------------- Matematika ----------------
const float PI = 3.14159265f;
struct V2 { float x, z; };
static inline V2 operator+(V2 a, V2 b) { return {a.x + b.x, a.z + b.z}; }
static inline V2 operator-(V2 a, V2 b) { return {a.x - b.x, a.z - b.z}; }
static inline V2 operator*(V2 a, float s) { return {a.x * s, a.z * s}; }
static inline float dot(V2 a, V2 b) { return a.x * b.x + a.z * b.z; }
static inline float len(V2 a) { return std::sqrt(dot(a, a)); }
static inline V2 norm(V2 a) { float l = len(a); return l > 1e-6f ? a * (1.f / l) : V2{1, 0}; }
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float frand(float a, float b) { return a + (b - a) * (std::rand() / (float)RAND_MAX); }
static inline float wrapAng(float a) { while (a > PI) a -= 2 * PI; while (a < -PI) a += 2 * PI; return a; }

// ---------------- Holat ----------------
const float HALF = 8.f;        // nimi paҳnoii roҳ (metr)
const float CURB = 1.4f;       // paҳnoii kanora

struct Car { V2 pos, vel; float ang, steer, wheelSpin; };
struct Particle { float x, y, z, vx, vy, vz, life, maxLife, size, r, g, b; };
struct Skid { V2 a, b; };
struct Tree { V2 p; float s; };
struct Obstacle { V2 c; float ang, hx, hz; };   // qutti mone' (dar zamin)

// Mavzei zamin (berun az in moshin namеravad)
const float WORLD_MIN = -380.f, WORLD_MAX = 980.f;

static const float CAR_COLORS[][3] = {
    {0.85f, 0.12f, 0.10f}, {0.10f, 0.35f, 0.85f}, {0.95f, 0.75f, 0.05f},
    {0.10f, 0.70f, 0.35f}, {0.92f, 0.92f, 0.95f}, {0.12f, 0.12f, 0.14f}, {0.95f, 0.45f, 0.05f}};
const int NUM_COLORS = 7;
static int carColor = 0;
static bool vKeyWas = false;
static bool freeMode = true;     // Free Drift: dar har jo drift, holho namesuzand
static bool fKeyWas = false;
static float smokeAcc = 0;
static V2 sunDir = {0, 0};
static float sunDirY = 0;

static HWND g_hwnd;
static HDC g_hdc;
static HGLRC g_rc;
static int W = 1280, H = 720;
static bool running = true;

static std::vector<V2> track;
static float trMinX, trMinZ, trMaxX, trMaxZ;
static std::vector<Tree> trees;
static std::vector<Obstacle> obstacles;
static GLuint listGround, listTrack, listTrees, listScenery, listSky;
static GLuint fontBig, fontMid, fontSmall;
static HFONT hfBig, hfMid, hfSmall;

static Car car;
static float camYaw = 0;
static float camX, camY, camZ;
static int camMode = 0;
static bool cKeyWas = false;
static std::deque<Skid> skids;
static std::vector<Particle> smoke;
static V2 lastRL, lastRR;
static bool lastSkid = false;
static bool offTrack = false, braking = false;
static int nearIdx = 0;

static float driftPts = 0, driftTime = 0, driftEndTimer = 0;
static long long totalScore = 0, bestDrift = 0;
static int mult = 1;
static std::string msg;
static float msgTimer = 0, msgR = 1, msgG = 1, msgB = 1;

static int nextCp = 1;
static float lapTime = 0, bestLap = 0, lastLap = 0;
static int laps = 0;

// ---------------- Trassa ----------------
static void buildTrack() {
    const float S = 0.2f;
    std::vector<V2> c = {
        {400, 400},  {1600, 300}, {2400, 500},  {2750, 1000}, {2400, 1450},
        {1800, 1300},{1450, 1650},{1800, 2050}, {2600, 2100}, {2850, 2600},
        {2200, 2950},{1000, 2900},{450, 2500},  {750, 1900},  {300, 1300}};
    for (auto& p : c) p = p * S;
    int n = (int)c.size();
    const int SUB = 32;
    for (int i = 0; i < n; i++) {
        V2 p0 = c[(i - 1 + n) % n], p1 = c[i], p2 = c[(i + 1) % n], p3 = c[(i + 2) % n];
        for (int s = 0; s < SUB; s++) {
            float t = s / (float)SUB, t2 = t * t, t3 = t2 * t;
            auto cr = [&](float a, float b, float cc, float d) {
                return 0.5f * ((2 * b) + (-a + cc) * t + (2 * a - 5 * b + 4 * cc - d) * t2 +
                               (-a + 3 * b - 3 * cc + d) * t3);
            };
            track.push_back({cr(p0.x, p1.x, p2.x, p3.x), cr(p0.z, p1.z, p2.z, p3.z)});
        }
    }
    trMinX = trMinZ = 1e9f; trMaxX = trMaxZ = -1e9f;
    for (auto& p : track) {
        trMinX = std::min(trMinX, p.x); trMaxX = std::max(trMaxX, p.x);
        trMinZ = std::min(trMinZ, p.z); trMaxZ = std::max(trMaxZ, p.z);
    }
}

static float distToTrack(V2 p, int* idx = nullptr) {
    float best = 1e9f; int bi = 0;
    size_t n = track.size();
    for (size_t i = 0; i < n; i++) {
        V2 a = track[i], b = track[(i + 1) % n], ab = b - a;
        float t = clampf(dot(p - a, ab) / dot(ab, ab), 0.f, 1.f);
        float d = len(p - (a + ab * t));
        if (d < best) { best = d; bi = (int)i; }
    }
    if (idx) *idx = bi;
    return best;
}

static V2 trackNormal(int i) {
    int n = (int)track.size();
    V2 t = norm(track[(i + 1) % n] - track[(i - 1 + n) % n]);
    return {-t.z, t.x};
}

// ---------------- Geometriya ----------------
static void box(float cx, float cy, float cz, float hx, float hy, float hz) {
    float x0 = cx - hx, x1 = cx + hx, y0 = cy - hy, y1 = cy + hy, z0 = cz - hz, z1 = cz + hz;
    glBegin(GL_QUADS);
    glNormal3f(0, 1, 0);  glVertex3f(x0, y1, z0); glVertex3f(x0, y1, z1); glVertex3f(x1, y1, z1); glVertex3f(x1, y1, z0);
    glNormal3f(0, -1, 0); glVertex3f(x0, y0, z0); glVertex3f(x1, y0, z0); glVertex3f(x1, y0, z1); glVertex3f(x0, y0, z1);
    glNormal3f(1, 0, 0);  glVertex3f(x1, y0, z0); glVertex3f(x1, y1, z0); glVertex3f(x1, y1, z1); glVertex3f(x1, y0, z1);
    glNormal3f(-1, 0, 0); glVertex3f(x0, y0, z0); glVertex3f(x0, y0, z1); glVertex3f(x0, y1, z1); glVertex3f(x0, y1, z0);
    glNormal3f(0, 0, 1);  glVertex3f(x0, y0, z1); glVertex3f(x1, y0, z1); glVertex3f(x1, y1, z1); glVertex3f(x0, y1, z1);
    glNormal3f(0, 0, -1); glVertex3f(x0, y0, z0); glVertex3f(x0, y1, z0); glVertex3f(x1, y1, z0); glVertex3f(x1, y0, z0);
    glEnd();
}

// ---------------- Modelhoi 3D (OBJ, Kenney Car Kit, CC0) ----------------
#ifndef GL_BGR_EXT
#define GL_BGR_EXT 0x80E0
#endif

struct ModelPart { GLuint list; bool wheel, front; float cx, cy, cz; };
struct CarModel { std::string name; std::vector<ModelPart> parts; };
static std::vector<CarModel> carModels;
static int curModel = 0;
static GLuint carTex = 0;

static std::string exeDir() {
    char buf[MAX_PATH];
    DWORD n = GetModuleFileNameA(nullptr, buf, MAX_PATH);
    std::string s(buf, n);
    size_t p = s.find_last_of("\\/");
    return p == std::string::npos ? std::string() : s.substr(0, p + 1);
}

static bool loadTexture(const std::string& path) {
    HBITMAP hb = (HBITMAP)LoadImageA(nullptr, path.c_str(), IMAGE_BITMAP, 0, 0,
                                     LR_LOADFROMFILE | LR_CREATEDIBSECTION);
    if (!hb) return false;
    DIBSECTION ds;
    bool ok = GetObject(hb, sizeof ds, &ds) == sizeof ds && ds.dsBm.bmBitsPixel == 24 && ds.dsBm.bmBits;
    if (ok) {
        // DIB az poyon ba bolo ast - mesli OpenGL, pas UV-ro chappa kardan lozim nest
        glGenTextures(1, &carTex);
        glBindTexture(GL_TEXTURE_2D, carTex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, ds.dsBm.bmWidth, std::abs(ds.dsBm.bmHeight), 0,
                     GL_BGR_EXT, GL_UNSIGNED_BYTE, ds.dsBm.bmBits);
    }
    DeleteObject(hb);
    return ok;
}

// OBJ-ro mexonad. Modelҳoi Kenney ba +Z nigoh mekunand, chapashon +X.
// Moshini mo ba +X nigoh mekunad, rostash +Z: (x,y,z) -> (z, y, -x).
static bool loadCarModel(const std::string& path, const std::string& name) {
    FILE* fp = std::fopen(path.c_str(), "r");
    if (!fp) return false;
    struct P3 { float x, y, z; };
    struct UV { float u, v; };
    std::vector<P3> vs, ns;
    std::vector<UV> ts;
    struct Tri { int v[3], t[3], n[3]; };
    std::vector<std::string> gNames;
    std::vector<std::vector<Tri>> gTris;
    char line[512];
    while (std::fgets(line, sizeof line, fp)) {
        if (line[0] == 'v' && line[1] == ' ') { P3 p; std::sscanf(line + 2, "%f %f %f", &p.x, &p.y, &p.z); vs.push_back(p); }
        else if (line[0] == 'v' && line[1] == 'n') { P3 p; std::sscanf(line + 3, "%f %f %f", &p.x, &p.y, &p.z); ns.push_back(p); }
        else if (line[0] == 'v' && line[1] == 't') { UV t{0, 0}; std::sscanf(line + 3, "%f %f", &t.u, &t.v); ts.push_back(t); }
        else if ((line[0] == 'g' || line[0] == 'o') && line[1] == ' ') {
            char nm[256] = "";
            std::sscanf(line + 2, "%255s", nm);
            gNames.push_back(nm);
            gTris.emplace_back();
        } else if (line[0] == 'f' && line[1] == ' ') {
            if (gTris.empty()) { gNames.push_back("body"); gTris.emplace_back(); }
            int vi[16], ti[16], ni[16], cnt = 0;
            char* s = line + 2;
            while (*s && cnt < 16) {
                while (*s == ' ' || *s == '\t') s++;
                if (!*s || *s == '\n' || *s == '\r') break;
                int a = 0, b = 0, c = 0;
                a = (int)std::strtol(s, &s, 10);
                if (*s == '/') { s++; if (*s != '/') b = (int)std::strtol(s, &s, 10); if (*s == '/') { s++; c = (int)std::strtol(s, &s, 10); } }
                auto fix = [](int i, size_t n) { return i < 0 ? (int)n + i : i - 1; };
                vi[cnt] = fix(a, vs.size()); ti[cnt] = b ? fix(b, ts.size()) : -1; ni[cnt] = c ? fix(c, ns.size()) : -1;
                cnt++;
                while (*s && *s != ' ' && *s != '\t' && *s != '\n') s++;
            }
            for (int k = 1; k + 1 < cnt; k++) {
                Tri t;
                int idx[3] = {0, k, k + 1};
                for (int j = 0; j < 3; j++) { t.v[j] = vi[idx[j]]; t.t[j] = ti[idx[j]]; t.n[j] = ni[idx[j]]; }
                gTris.back().push_back(t);
            }
        }
    }
    std::fclose(fp);
    if (vs.empty()) return false;

    // Andoza: darozii moshin = 4.4 m
    float zmin = 1e9f, zmax = -1e9f;
    for (auto& p : vs) { zmin = std::min(zmin, p.z); zmax = std::max(zmax, p.z); }
    float sc = 4.4f / std::max(zmax - zmin, 0.1f);
    auto tp = [&](const P3& p) { return P3{p.z * sc, p.y * sc, -p.x * sc}; };

    CarModel m;
    m.name = name;
    for (size_t g = 0; g < gTris.size(); g++) {
        if (gTris[g].empty()) continue;
        ModelPart part;
        const std::string& gn = gNames[g];
        // "wheel-back" dar SUV charxi ehtiyotī ast, gardonda namešavad
        part.wheel = gn.rfind("wheel-front", 0) == 0 || gn.rfind("wheel-back-", 0) == 0;
        part.front = gn.rfind("wheel-front", 0) == 0;
        float mn[3] = {1e9f, 1e9f, 1e9f}, mx[3] = {-1e9f, -1e9f, -1e9f};
        for (auto& t : gTris[g])
            for (int j = 0; j < 3; j++) {
                P3 p = tp(vs[t.v[j]]);
                float a[3] = {p.x, p.y, p.z};
                for (int q = 0; q < 3; q++) { mn[q] = std::min(mn[q], a[q]); mx[q] = std::max(mx[q], a[q]); }
            }
        part.cx = (mn[0] + mx[0]) / 2; part.cy = (mn[1] + mx[1]) / 2; part.cz = (mn[2] + mx[2]) / 2;
        part.list = glGenLists(1);
        glNewList(part.list, GL_COMPILE);
        glBegin(GL_TRIANGLES);
        for (auto& t : gTris[g])
            for (int j = 0; j < 3; j++) {
                if (t.n[j] >= 0) { const P3& n = ns[t.n[j]]; glNormal3f(n.z, n.y, -n.x); }
                if (t.t[j] >= 0) glTexCoord2f(ts[t.t[j]].u, ts[t.t[j]].v);
                P3 p = tp(vs[t.v[j]]);
                if (part.wheel) { p.x -= part.cx; p.y -= part.cy; p.z -= part.cz; }   // charx dar markazi xud
                glVertex3f(p.x, p.y, p.z);
            }
        glEnd();
        glEndList();
        m.parts.push_back(part);
    }
    carModels.push_back(m);
    return true;
}

static void loadCarModels() {
    std::string dir = exeDir() + "models\\";
    if (!loadTexture(dir + "colormap.bmp")) return;
    const char* files[][2] = {{"race", "RACE"}, {"race-future", "RACE FUTURE"}, {"sedan-sports", "SEDAN SPORT"},
                              {"hatchback-sports", "HATCHBACK"}, {"police", "POLICE"}, {"taxi", "TAXI"},
                              {"suv", "SUV"}, {"sedan", "SEDAN"}};
    for (auto& f : files) loadCarModel(dir + f[0] + ".obj", f[1]);
}

static void buildLists() {
    // Zamin (alaf)
    listGround = glGenLists(1);
    glNewList(listGround, GL_COMPILE);
    glNormal3f(0, 1, 0);
    glBegin(GL_QUADS);
    // Zamin to kuҳho davom mekunad, to dar ufuq xolī naboshad
    const float T = 20.f, G0 = -900.f, G1 = 1500.f;
    std::srand(3);
    int nT = (int)((G1 - G0) / T);
    for (int iz = 0; iz < nT; iz++)
        for (int ix = 0; ix < nT; ix++) {
            float v = frand(-0.035f, 0.035f);
            float y = frand(-0.02f, 0.02f);
            glColor3f(0.30f + v + y, 0.57f + v, 0.22f + v * 0.5f);
            float x = G0 + ix * T, z = G0 + iz * T;
            glVertex3f(x, 0, z); glVertex3f(x, 0, z + T); glVertex3f(x + T, 0, z + T); glVertex3f(x + T, 0, z);
        }
    glEnd();
    glEndList();

    // Roҳ, kanoraho, xatti miyona, xatti start
    int n = (int)track.size();
    listTrack = glGenLists(1);
    glNewList(listTrack, GL_COMPILE);
    glNormal3f(0, 1, 0);
    glColor3f(0.30f, 0.30f, 0.33f);
    glBegin(GL_QUAD_STRIP);
    for (int i = 0; i <= n; i++) {
        int k = i % n; V2 p = track[k], nn = trackNormal(k);
        V2 a = p + nn * HALF, b = p - nn * HALF;
        glVertex3f(a.x, 0.02f, a.z); glVertex3f(b.x, 0.02f, b.z);
    }
    glEnd();
    glBegin(GL_QUADS);
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        V2 pi = track[i], pj = track[j], ni = trackNormal(i), nj = trackNormal(j);
        if ((i / 2) & 1) glColor3f(0.85f, 0.1f, 0.1f); else glColor3f(0.95f, 0.95f, 0.95f);
        for (int side = -1; side <= 1; side += 2) {
            V2 a0 = pi + ni * (side * HALF), a1 = pi + ni * (side * (HALF + CURB));
            V2 b0 = pj + nj * (side * HALF), b1 = pj + nj * (side * (HALF + CURB));
            glVertex3f(a0.x, 0.05f, a0.z); glVertex3f(a1.x, 0.05f, a1.z);
            glVertex3f(b1.x, 0.05f, b1.z); glVertex3f(b0.x, 0.05f, b0.z);
        }
        if ((i / 2) % 2 == 0) {
            glColor3f(0.9f, 0.9f, 0.9f);
            V2 a0 = pi + ni * 0.15f, a1 = pi - ni * 0.15f, b0 = pj + nj * 0.15f, b1 = pj - nj * 0.15f;
            glVertex3f(a0.x, 0.04f, a0.z); glVertex3f(a1.x, 0.04f, a1.z);
            glVertex3f(b1.x, 0.04f, b1.z); glVertex3f(b0.x, 0.04f, b0.z);
        }
    }
    // xatti start (šaxmatī)
    {
        V2 d = norm(track[1] - track[0]), nn = trackNormal(0);
        float s = HALF * 2 / 10.f;
        for (int i = 0; i < 10; i++)
            for (int j = 0; j < 2; j++) {
                if ((i + j) & 1) glColor3f(0.05f, 0.05f, 0.05f); else glColor3f(1, 1, 1);
                V2 c0 = track[0] + nn * (-HALF + s * i) + d * (s * (j - 1));
                V2 c1 = c0 + nn * s, c2 = c1 + d * s, c3 = c0 + d * s;
                glVertex3f(c0.x, 0.06f, c0.z); glVertex3f(c3.x, 0.06f, c3.z);
                glVertex3f(c2.x, 0.06f, c2.z); glVertex3f(c1.x, 0.06f, c1.z);
            }
    }
    glEnd();
    // Darvozai start
    {
        V2 nn = trackNormal(0);
        V2 l = track[0] + nn * (HALF + 2.5f), r = track[0] - nn * (HALF + 2.5f);
        glColor3f(0.2f, 0.2f, 0.25f);
        box(l.x, 5.5f, l.z, 0.35f, 5.5f, 0.35f);
        box(r.x, 5.5f, r.z, 0.35f, 5.5f, 0.35f);
        obstacles.push_back({l, 0, 0.3f, 0.3f});
        obstacles.push_back({r, 0, 0.3f, 0.3f});
        glPushMatrix();
        V2 m = track[0];
        glTranslatef(m.x, 11.2f, m.z);
        float a = std::atan2(nn.z, nn.x);
        glRotatef(-a * 180.f / PI, 0, 1, 0);
        glColor3f(0.9f, 0.15f, 0.1f);
        box(0, 0, 0, HALF + 2.8f, 0.6f, 0.25f);
        glPopMatrix();
    }
    glEndList();

    // Tribuna bo tamošobinon (nazdi start)
    std::srand(11);
    V2 standC;
    listScenery = glGenLists(1);
    glNewList(listScenery, GL_COMPILE);
    {
        int k = 14;
        V2 d = norm(track[k + 1] - track[k - 1]), nn = trackNormal(k);
        float ang = std::atan2(d.z, d.x);
        const int STEPS = 5;
        const float HX = 24.f, SD = 2.2f, SH = 1.0f;
        float nearD = HALF + CURB + 6.f;
        standC = track[k] - nn * (nearD + STEPS * SD / 2);
        obstacles.push_back({standC, ang, HX + 0.5f, STEPS * SD / 2 + 0.5f});
        glPushMatrix();
        glTranslatef(standC.x, 0, standC.z);
        glRotatef(-ang * 180.f / PI, 0, 1, 0);
        // dar koordinathoi maҳallī: +z = -nn (dur az roҳ)? tavassuti zarb mekunem
        float sgn = dot(nn * -1.f, V2{-std::sin(ang), std::cos(ang)}) > 0 ? 1.f : -1.f;
        for (int s = 0; s < STEPS; s++) {
            float z = sgn * (-STEPS * SD / 2 + SD * (s + 0.5f));
            float h = SH * (s + 1);
            glColor3f(0.62f, 0.64f, 0.68f);
            box(0, h / 2, z, HX, h / 2, SD / 2);
            for (float x = -HX + 0.8f; x < HX - 0.5f; x += 1.1f) {
                if (frand(0, 1) < 0.15f) continue;
                glColor3f(frand(0.2f, 1), frand(0.2f, 1), frand(0.2f, 1));
                box(x, h + 0.35f, z + frand(-0.3f, 0.3f), 0.25f, 0.35f, 0.2f);
                glColor3f(0.95f, 0.78f, 0.62f);
                box(x, h + 0.85f, z, 0.17f, 0.17f, 0.17f);
            }
        }
        // bom va sutunho
        float backZ = sgn * (STEPS * SD / 2), topY = SH * STEPS + 4.f;
        glColor3f(0.25f, 0.25f, 0.3f);
        for (float x = -HX; x <= HX + 0.1f; x += HX) box(x, topY / 2, backZ, 0.25f, topY / 2, 0.25f);
        glColor3f(0.15f, 0.35f, 0.75f);
        box(0, topY, 0, HX + 1, 0.15f, STEPS * SD / 2 + 1.2f);
        // reklamai sur'at
        glColor3f(0.95f, 0.85f, 0.1f);
        box(0, 1.0f, -sgn * (STEPS * SD / 2 + 1.0f), HX, 0.5f, 0.08f);
        glPopMatrix();
    }
    glEndList();

    // Kuҳho va abrho (be tuman kašida mešavand)
    V2 ctr = {(trMinX + trMaxX) / 2, (trMinZ + trMaxZ) / 2};
    listSky = glGenLists(1);
    glNewList(listSky, GL_COMPILE);
    glBegin(GL_TRIANGLES);
    const int PEAKS = 56;
    for (int layer = 0; layer < 2; layer++) {
        float R = layer == 0 ? 1150.f : 1000.f;
        for (int i = 0; i < PEAKS; i++) {
            float a = (i + frand(-0.3f, 0.3f) + layer * 0.5f) * 2 * PI / PEAKS;
            float w = 2 * PI * R / PEAKS * frand(1.0f, 1.8f);
            float hgt = layer == 0 ? frand(120, 260) : frand(60, 150);
            V2 c = ctr + V2{std::cos(a), std::sin(a)} * R;
            V2 t = {-std::sin(a), std::cos(a)};
            V2 L = c - t * w, Rr = c + t * w;
            float shade = layer == 0 ? 0.0f : -0.08f;
            glColor3f(0.50f + shade, 0.60f + shade, 0.70f + shade);
            glVertex3f(L.x, -5, L.z); glVertex3f(Rr.x, -5, Rr.z);
            glColor3f(0.70f + shade, 0.78f + shade, 0.86f + shade);
            glVertex3f(c.x, hgt, c.z);
            if (hgt > 190) {   // barf
                float f2 = 0.78f;
                V2 sl = c - t * (w * (1 - f2)), sr = c + t * (w * (1 - f2));
                glColor3f(0.97f, 0.98f, 1.f);
                glVertex3f(sl.x, hgt * f2, sl.z); glVertex3f(sr.x, hgt * f2, sr.z);
                glVertex3f(c.x, hgt + 0.5f, c.z);
            }
        }
    }
    glEnd();
    // Abrho
    glEnable(GL_LIGHTING);
    for (int i = 0; i < 34; i++) {
        V2 c = ctr + V2{frand(-950, 950), frand(-950, 950)};
        float y = frand(150, 230);
        int parts = 3 + std::rand() % 3;
        for (int j = 0; j < parts; j++) {
            float s = frand(14, 30);
            glColor3f(1, 1, 1);
            box(c.x + frand(-30, 30), y + frand(-4, 6), c.z + frand(-18, 18), s, s * 0.35f, s * 0.7f);
        }
    }
    glDisable(GL_LIGHTING);
    glEndList();

    // Daraxtho
    std::srand(7);
    while (trees.size() < 220) {
        V2 p = {frand(trMinX - 120, trMaxX + 120), frand(trMinZ - 120, trMaxZ + 120)};
        if (distToTrack(p) < HALF + 7) continue;
        if (len(p - standC) < 32) continue;
        trees.push_back({p, frand(0.8f, 1.5f)});
    }
    listTrees = glGenLists(1);
    glNewList(listTrees, GL_COMPILE);
    for (auto& t : trees) {
        glPushMatrix();
        glTranslatef(t.p.x, 0, t.p.z);
        glScalef(t.s, t.s, t.s);
        glColor3f(0.40f, 0.26f, 0.13f);
        box(0, 1.0f, 0, 0.25f, 1.0f, 0.25f);
        const int SEG = 8;
        for (int layer = 0; layer < 2; layer++) {
            float baseY = 1.5f + layer * 1.6f, topY = baseY + 3.2f - layer * 0.6f;
            float rad = 2.0f - layer * 0.5f;
            if (layer == 0) glColor3f(0.13f, 0.40f, 0.17f); else glColor3f(0.16f, 0.47f, 0.20f);
            glBegin(GL_TRIANGLES);
            for (int k = 0; k < SEG; k++) {
                float a0 = k * 2 * PI / SEG, a1 = (k + 1) * 2 * PI / SEG, am = (a0 + a1) / 2;
                glNormal3f(std::cos(am), 0.5f, std::sin(am));
                glVertex3f(0, topY, 0);
                glVertex3f(std::cos(a1) * rad, baseY, std::sin(a1) * rad);
                glVertex3f(std::cos(a0) * rad, baseY, std::sin(a0) * rad);
            }
            glEnd();
        }
        glPopMatrix();
    }
    glEndList();
}

// ---------------- Bozī ----------------
static void showMsg(const std::string& s, float r, float g, float b) {
    msg = s; msgR = r; msgG = g; msgB = b; msgTimer = 1.8f;
}

static void resetCar() {
    V2 d = track[1] - track[0];
    car.pos = track[0] - norm(d) * 6.f;
    car.ang = std::atan2(d.z, d.x);
    car.vel = {0, 0};
    car.steer = 0;
    car.wheelSpin = 0;
    camYaw = car.ang;
    camX = car.pos.x - std::cos(camYaw) * 8; camY = 3; camZ = car.pos.z - std::sin(camYaw) * 8;
    driftPts = driftTime = driftEndTimer = 0; mult = 1;
    lastSkid = false;
    skids.clear(); smoke.clear();
    nextCp = 1; lapTime = 0; laps = 0;
}

static void bankDrift() {
    long long p = (long long)driftPts;
    if (p > 0) {
        totalScore += p;
        if (p > bestDrift) bestDrift = p;
        showMsg("+" + std::to_string(p), 0.5f, 1.f, 0.5f);
    }
    driftPts = driftTime = 0; mult = 1;
}

static void loseDrift(const char* why) {
    if (driftPts > 1) showMsg(why, 1.f, 0.3f, 0.3f);
    driftPts = driftTime = 0; mult = 1;
}

static std::string fmtTime(float t) {
    char b[32];
    int m = (int)(t / 60);
    std::snprintf(b, sizeof b, "%d:%05.2f", m, t - m * 60);
    return b;
}

static void update(float dt) {
    bool focus = GetForegroundWindow() == g_hwnd;
    auto key = [&](int k) { return focus && (GetAsyncKeyState(k) & 0x8000) != 0; };
    bool gas = key('W') || key(VK_UP);
    bool brake = key('S') || key(VK_DOWN);
    bool left = key('A') || key(VK_LEFT);
    bool right = key('D') || key(VK_RIGHT);
    bool hb = key(VK_SPACE);
    if (key('R')) resetCar();
    if (key(VK_ESCAPE)) { DestroyWindow(g_hwnd); return; }
    bool cKey = key('C');
    if (cKey && !cKeyWas) camMode = (camMode + 1) % 3;
    cKeyWas = cKey;
    bool vKey = key('V');
    if (vKey && !vKeyWas) {
        if (!carModels.empty()) {
            curModel = (curModel + 1) % (int)carModels.size();
            showMsg(carModels[curModel].name, 1.f, 0.9f, 0.4f);
        } else {
            carColor = (carColor + 1) % NUM_COLORS;
        }
    }
    vKeyWas = vKey;
    bool fKey = key('F');
    if (fKey && !fKeyWas) {
        freeMode = !freeMode;
        showMsg(freeMode ? "FREE DRIFT" : "TRACK MODE", 0.6f, 0.85f, 1.f);
    }
    fKeyWas = fKey;

    float target = (right ? 1.f : 0.f) - (left ? 1.f : 0.f);
    car.steer += (target - car.steer) * std::min(1.f, 8.f * dt);

    V2 f = {std::cos(car.ang), std::sin(car.ang)};
    V2 r = {-f.z, f.x};
    float vf = dot(car.vel, f);
    float vr = dot(car.vel, r);
    float speed0 = len(car.vel);
    float slip0 = speed0 > 1 ? std::fabs(std::atan2(vr, std::fabs(vf))) : 0.f;

    offTrack = distToTrack(car.pos, &nearIdx) > HALF + CURB;
    // Dar rejai ozod alaf ҳamchun asfalt ast: moshin sust namešavad
    bool rough = offTrack && !freeMode;

    if (gas) vf += (rough ? 9.f : 17.f) * dt;
    braking = brake && vf > 1;
    if (brake) vf -= (vf > 1 ? 32.f : 10.f) * dt;
    if (vf < -12) vf = -12;
    vf -= vf * (rough ? 0.9f : 0.15f) * dt;
    vf -= vf * std::fabs(vf) * 0.0035f * dt;
    if (hb) vf -= vf * 0.7f * dt;

    // Chaspishi paҳluī: maҳdud -> lagzish (drift)
    float maxLat = hb ? 5.f : (rough ? 9.f : 22.f);
    if (gas && slip0 > 0.15f && !hb) maxLat *= 0.6f;   // gaz dar drift -> dumbal mелагzad
    float grip = hb ? 1.5f : (rough ? 3.f : 6.f);
    float want = vr * (1.f - std::exp(-grip * dt));
    float lim = maxLat * dt;
    vr -= clampf(want, -lim, lim);

    float speed = std::sqrt(vf * vf + vr * vr);
    float sf = clampf(speed / 8.f, 0.f, 1.f) * (vf >= 0 ? 1.f : -1.f);
    float turn = hb ? 2.6f : 1.9f;
    float hi = 1.f / (1.f + std::fabs(vf) / 60.f);
    car.ang += car.steer * turn * sf * hi * dt;

    car.vel = f * vf + r * vr;
    car.pos = car.pos + car.vel * dt;
    car.wheelSpin += vf * dt / 0.34f;

    // Bархӯрд bo daraxtho
    for (auto& t : trees) {
        V2 d = car.pos - t.p;
        float dist = len(d), minD = 1.9f;
        if (dist < minD && dist > 1e-4f) {
            V2 nrm = d * (1.f / dist);
            car.pos = t.p + nrm * minD;
            float vn = dot(car.vel, nrm);
            if (vn < 0) car.vel = car.vel - nrm * (vn * 1.4f);
            car.vel = car.vel * 0.5f;
            if (speed > 6) { loseDrift("CRASH!"); showMsg("CRASH!", 1.f, 0.3f, 0.3f); }
        }
    }

    // Barxūrd bo mone'ho (sutunhoi darvoza, tribuna)
    const float CR = 1.1f;   // radiusi moshin
    for (auto& o : obstacles) {
        V2 ax = {std::cos(o.ang), std::sin(o.ang)}, az = {-ax.z, ax.x};
        V2 d = car.pos - o.c;
        float lx = dot(d, ax), lz = dot(d, az);
        float px = o.hx + CR - std::fabs(lx), pz = o.hz + CR - std::fabs(lz);
        if (px > 0 && pz > 0) {
            V2 nrm = px < pz ? ax * (lx < 0 ? -1.f : 1.f) : az * (lz < 0 ? -1.f : 1.f);
            car.pos = car.pos + nrm * std::min(px, pz);
            float vn = dot(car.vel, nrm);
            if (vn < 0) car.vel = car.vel - nrm * (vn * 1.4f);
            car.vel = car.vel * 0.5f;
            if (speed > 6) { loseDrift("CRASH!"); showMsg("CRASH!", 1.f, 0.3f, 0.3f); }
        }
    }

    // Sarhaddi zamin
    const float LIM0 = WORLD_MIN + 10, LIM1 = WORLD_MAX - 10;
    if (car.pos.x < LIM0) { car.pos.x = LIM0; car.vel.x = std::max(car.vel.x, 0.f); }
    if (car.pos.x > LIM1) { car.pos.x = LIM1; car.vel.x = std::min(car.vel.x, 0.f); }
    if (car.pos.z < LIM0) { car.pos.z = LIM0; car.vel.z = std::max(car.vel.z, 0.f); }
    if (car.pos.z > LIM1) { car.pos.z = LIM1; car.vel.z = std::min(car.vel.z, 0.f); }

    // Drift
    float slip = speed > 1 ? std::fabs(std::atan2(vr, std::fabs(vf))) : 0.f;
    bool drifting = speed > 10 && slip > 0.25f && (freeMode || !offTrack) && vf > 0;
    if (drifting) {
        driftTime += dt; driftEndTimer = 0;
        mult = std::min(5, 1 + (int)(driftTime / 1.5f));
        driftPts += slip * speed * dt * 0.8f * mult;
    } else if (driftPts > 0) {
        driftEndTimer += dt;
        if (offTrack && !freeMode) loseDrift("DRIFT LOST!");
        else if (driftEndTimer > 0.7f) bankDrift();
    }

    // Davr (lap) va nuqtahoi nazoratī
    lapTime += dt;
    int n = (int)track.size();
    if (nextCp < 4) {
        int cpIdx = nextCp * n / 4;
        if (std::abs(nearIdx - cpIdx) < 6) nextCp++;
    } else if (nearIdx < 6 && !offTrack) {
        laps++;
        lastLap = lapTime;
        if (bestLap == 0 || lapTime < bestLap) bestLap = lapTime;
        showMsg("LAP " + fmtTime(lapTime), 0.5f, 0.8f, 1.f);
        lapTime = 0; nextCp = 1;
    }

    // Izi charx va dud
    f = {std::cos(car.ang), std::sin(car.ang)};
    r = {-f.z, f.x};
    bool skid = (slip > 0.2f && speed > 5) || (hb && speed > 3) || (brake && vf > 12);
    V2 rl = car.pos - f * 1.35f - r * 0.85f, rr = car.pos - f * 1.35f + r * 0.85f;
    if (skid && lastSkid && (freeMode || !offTrack)) {
        skids.push_back({lastRL, rl});
        skids.push_back({lastRR, rr});
        while (skids.size() > 6000) skids.pop_front();
    }
    lastRL = rl; lastRR = rr; lastSkid = skid;

    auto spawn = [&](V2 p, float cr, float cg, float cb) {
        Particle q;
        q.x = p.x + frand(-0.2f, 0.2f); q.y = 0.3f; q.z = p.z + frand(-0.2f, 0.2f);
        q.vx = -car.vel.x * 0.1f + frand(-1, 1);
        q.vy = frand(0.6f, 1.6f);
        q.vz = -car.vel.z * 0.1f + frand(-1, 1);
        q.maxLife = q.life = frand(0.9f, 1.8f);
        q.size = frand(0.4f, 0.7f);
        q.r = cr; q.g = cg; q.b = cb;
        smoke.push_back(q);
    };
    // Dud bo sur'ati doimī (50 dona dar soniya), vobasta ba FPS nest
    bool smokeOn = skid && !offTrack && speed > 4;
    bool dustOn = offTrack && speed > 5 && (skid || !freeMode);
    if (smokeOn || dustOn) {
        smokeAcc += dt * 50.f;
        while (smokeAcc >= 1.f && smoke.size() < 700) {
            smokeAcc -= 1.f;
            V2 p = frand(0, 1) < 0.5f ? rl : rr;
            if (smokeOn) spawn(p, 0.88f, 0.88f, 0.9f);
            else spawn(p, 0.55f, 0.45f, 0.3f);
        }
        smokeAcc = std::min(smokeAcc, 1.f);
    } else {
        smokeAcc = 0;
    }

    for (auto& p : smoke) {
        p.life -= dt;
        p.x += p.vx * dt; p.y += p.vy * dt; p.z += p.vz * dt;
        float k = 1.f - 1.2f * dt;
        p.vx *= k; p.vz *= k;
        p.size += 1.6f * dt;
    }
    smoke.erase(std::remove_if(smoke.begin(), smoke.end(),
                               [](const Particle& p) { return p.life <= 0; }),
                smoke.end());

    // Kamera az pushti moshin
    float camLag = camMode == 1 ? 6.f : 3.f;
    camYaw += wrapAng(car.ang - camYaw) * std::min(1.f, camLag * dt);
    float dist = camMode == 0 ? 8.f : (camMode == 1 ? 5.5f : 14.f);
    float ht = camMode == 0 ? 3.0f : (camMode == 1 ? 2.0f : 7.f);
    float tx = car.pos.x - std::cos(camYaw) * dist, tz = car.pos.z - std::sin(camYaw) * dist;
    float k = std::min(1.f, 10.f * dt);
    camX += (tx - camX) * k; camZ += (tz - camZ) * k; camY += (ht - camY) * k;

    if (msgTimer > 0) msgTimer -= dt;
}

// ---------------- Kašidan ----------------
static void drawWheel(float x, float z, float steerAng) {
    glPushMatrix();
    glTranslatef(x, 0.34f, z);
    glRotatef(-steerAng * 180.f / PI, 0, 1, 0);
    glRotatef(-car.wheelSpin * 180.f / PI, 0, 0, 1);
    const int SEG = 10;
    const float R = 0.34f, Wd = 0.14f;
    glBegin(GL_QUADS);
    for (int i = 0; i < SEG; i++) {
        float a0 = i * 2 * PI / SEG, a1 = (i + 1) * 2 * PI / SEG, am = (a0 + a1) / 2;
        if (i & 1) glColor3f(0.08f, 0.08f, 0.08f); else glColor3f(0.16f, 0.16f, 0.16f);
        glNormal3f(std::cos(am), std::sin(am), 0);
        glVertex3f(std::cos(a0) * R, std::sin(a0) * R, -Wd); glVertex3f(std::cos(a1) * R, std::sin(a1) * R, -Wd);
        glVertex3f(std::cos(a1) * R, std::sin(a1) * R, Wd);  glVertex3f(std::cos(a0) * R, std::sin(a0) * R, Wd);
    }
    glEnd();
    for (int side = -1; side <= 1; side += 2) {
        glNormal3f(0, 0, (float)side);
        glBegin(GL_TRIANGLES);
        for (int i = 0; i < SEG; i++) {
            float a0 = i * 2 * PI / SEG, a1 = (i + 1) * 2 * PI / SEG;
            if (i & 1) glColor3f(0.75f, 0.75f, 0.78f); else glColor3f(0.35f, 0.35f, 0.38f);
            glVertex3f(0, 0, side * Wd);
            glVertex3f(std::cos(a0) * R, std::sin(a0) * R, side * Wd);
            glVertex3f(std::cos(a1) * R, std::sin(a1) * R, side * Wd);
        }
        glEnd();
    }
    glPopMatrix();
}

static void drawCar() {
    // Soya
    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    glDepthMask(GL_FALSE);
    glColor4f(0, 0, 0, 0.35f);
    {
        V2 f = {std::cos(car.ang), std::sin(car.ang)}, r = {-f.z, f.x};
        V2 c = car.pos + V2{0.3f, 0.3f};
        V2 p[4] = {c + f * 2.4f - r * 1.1f, c + f * 2.4f + r * 1.1f, c - f * 2.4f + r * 1.1f, c - f * 2.4f - r * 1.1f};
        glBegin(GL_QUADS);
        for (auto& q : p) glVertex3f(q.x, 0.07f, q.z);
        glEnd();
    }
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_LIGHTING);

    // Modeli 3D (agar bor šuda bošad)
    if (!carModels.empty()) {
        const CarModel& cm = carModels[curModel];
        float spd = len(car.vel);
        float roll = car.steer * std::min(spd / 25.f, 1.f) * 4.f;
        glPushMatrix();
        glTranslatef(car.pos.x, 0, car.pos.z);
        glRotatef(-car.ang * 180.f / PI, 0, 1, 0);
        glEnable(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D, carTex);
        glColor3f(1, 1, 1);
        for (auto& p : cm.parts) {
            if (!p.wheel) continue;
            glPushMatrix();
            glTranslatef(p.cx, p.cy, p.cz);
            if (p.front) glRotatef(-car.steer * 0.5f * 180.f / PI, 0, 1, 0);
            glRotatef(-car.wheelSpin * 180.f / PI, 0, 0, 1);
            glCallList(p.list);
            glPopMatrix();
        }
        glRotatef(roll, 1, 0, 0);
        for (auto& p : cm.parts)
            if (!p.wheel) glCallList(p.list);
        glDisable(GL_TEXTURE_2D);
        // čiroғҳoi tormoz
        if (braking) {
            glDisable(GL_LIGHTING);
            glColor3f(1.f, 0.1f, 0.1f);
            box(-2.21f, 0.7f, 0.5f, 0.02f, 0.06f, 0.16f);
            box(-2.21f, 0.7f, -0.5f, 0.02f, 0.06f, 0.16f);
            glEnable(GL_LIGHTING);
        }
        glPopMatrix();
        return;
    }

    glPushMatrix();
    glTranslatef(car.pos.x, 0, car.pos.z);
    glRotatef(-car.ang * 180.f / PI, 0, 1, 0);

    float steerVis = car.steer * 0.5f;
    drawWheel(1.35f, -0.85f, steerVis);
    drawWheel(1.35f, 0.85f, steerVis);
    drawWheel(-1.35f, -0.85f, 0);
    drawWheel(-1.35f, 0.85f, 0);

    // Kač šudani kuzov dar gardiš
    float spd = len(car.vel);
    float roll = car.steer * std::min(spd / 25.f, 1.f) * 4.f;
    glRotatef(roll, 1, 0, 0);

    const float* cc = CAR_COLORS[carColor];
    float cr = cc[0], cg = cc[1], cb = cc[2];
    bool light = cr + cg + cb > 2.2f;          // moshini safed -> xatҳoi siyoҳ
    glColor3f(cr, cg, cb);
    box(-0.2f, 0.60f, 0, 2.0f, 0.27f, 0.95f);      // kuzov
    box(1.75f, 0.52f, 0, 0.45f, 0.19f, 0.93f);     // kapot (past)
    glColor3f(cr * 0.85f, cg * 0.85f, cb * 0.85f);
    box(1.2f, 0.66f, 0.97f, 0.42f, 0.18f, 0.04f);  // kanori charxi pešin
    box(1.2f, 0.66f, -0.97f, 0.42f, 0.18f, 0.04f);
    box(-1.35f, 0.66f, 0.97f, 0.42f, 0.18f, 0.04f);
    box(-1.35f, 0.66f, -0.97f, 0.42f, 0.18f, 0.04f);
    glColor3f(0.12f, 0.15f, 0.22f);
    box(-0.25f, 1.08f, 0, 0.9f, 0.23f, 0.8f);      // šiša
    glColor3f(cr * 0.9f, cg * 0.9f, cb * 0.9f);
    box(-0.35f, 1.33f, 0, 0.7f, 0.04f, 0.76f);     // bom
    box(-0.25f, 1.08f, 0.81f, 0.06f, 0.23f, 0.01f); // sutuni miyona
    box(-0.25f, 1.08f, -0.81f, 0.06f, 0.23f, 0.01f);
    // oinaҳoi paҳlū
    box(0.55f, 0.98f, 1.02f, 0.08f, 0.06f, 0.1f);
    box(0.55f, 0.98f, -1.02f, 0.08f, 0.06f, 0.1f);
    // bamperҳo va kanori poyon (siyoҳ)
    glColor3f(0.08f, 0.08f, 0.09f);
    box(2.22f, 0.38f, 0, 0.06f, 0.1f, 0.9f);
    box(-2.22f, 0.40f, 0, 0.06f, 0.12f, 0.9f);
    box(0, 0.36f, 0.96f, 1.9f, 0.05f, 0.03f);
    box(0, 0.36f, -0.96f, 1.9f, 0.05f, 0.03f);
    box(2.23f, 0.55f, 0, 0.02f, 0.06f, 0.35f);     // panjara
    // ichzo (exhaust)
    glColor3f(0.6f, 0.6f, 0.62f);
    box(-2.26f, 0.36f, 0.5f, 0.06f, 0.05f, 0.05f);
    box(-2.26f, 0.36f, 0.38f, 0.06f, 0.05f, 0.05f);
    // spoiler
    glColor3f(0.1f, 0.1f, 0.1f);
    box(-2.0f, 0.98f, 0.55f, 0.06f, 0.14f, 0.05f);
    box(-2.0f, 0.98f, -0.55f, 0.06f, 0.14f, 0.05f);
    glColor3f(cr, cg, cb);
    box(-2.05f, 1.14f, 0, 0.22f, 0.03f, 0.95f);
    // xatho
    if (light) glColor3f(0.1f, 0.1f, 0.12f); else glColor3f(0.95f, 0.95f, 0.95f);
    box(0.2f, 0.88f, 0.25f, 1.9f, 0.01f, 0.09f);
    box(0.2f, 0.88f, -0.25f, 1.9f, 0.01f, 0.09f);
    box(-0.35f, 1.375f, 0.25f, 0.7f, 0.01f, 0.09f);
    box(-0.35f, 1.375f, -0.25f, 0.7f, 0.01f, 0.09f);
    // raqam dar paҳlū
    glColor3f(0.97f, 0.97f, 0.97f);
    box(0.2f, 0.62f, 0.955f, 0.3f, 0.16f, 0.01f);
    box(0.2f, 0.62f, -0.955f, 0.3f, 0.16f, 0.01f);
    glColor3f(0.05f, 0.05f, 0.05f);
    box(0.2f, 0.62f, 0.96f, 0.05f, 0.12f, 0.01f);
    box(0.2f, 0.62f, -0.96f, 0.05f, 0.12f, 0.01f);

    glDisable(GL_LIGHTING);
    glColor3f(1.f, 0.95f, 0.7f);
    box(2.2f, 0.62f, 0.65f, 0.03f, 0.08f, 0.18f);
    box(2.2f, 0.62f, -0.65f, 0.03f, 0.08f, 0.18f);
    if (braking) glColor3f(1.f, 0.1f, 0.1f); else glColor3f(0.5f, 0.05f, 0.05f);
    box(-2.2f, 0.66f, 0.65f, 0.03f, 0.07f, 0.2f);
    box(-2.2f, 0.66f, -0.65f, 0.03f, 0.07f, 0.2f);
    glEnable(GL_LIGHTING);
    glPopMatrix();
}

static int textWidth(HFONT hf, const std::string& s) {
    HGDIOBJ old = SelectObject(g_hdc, hf);
    SIZE sz;
    GetTextExtentPoint32A(g_hdc, s.c_str(), (int)s.size(), &sz);
    SelectObject(g_hdc, old);
    return sz.cx;
}

static void drawText(GLuint base, HFONT hf, float x, float y, const std::string& s,
                     float r, float g, float b, bool center = false) {
    if (center) x -= textWidth(hf, s) / 2.f;
    glListBase(base - 32);
    glColor3f(0, 0, 0);
    glRasterPos2f(x + 2, y + 2);
    glCallLists((GLsizei)s.size(), GL_UNSIGNED_BYTE, s.c_str());
    glColor3f(r, g, b);
    glRasterPos2f(x, y);
    glCallLists((GLsizei)s.size(), GL_UNSIGNED_BYTE, s.c_str());
}

static void render() {
    glViewport(0, 0, W, H);
    glClearColor(0.78f, 0.88f, 0.97f, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // Osmoni gradient
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glDisable(GL_FOG);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, 1, 1, 0, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glBegin(GL_QUADS);
    glColor3f(0.22f, 0.45f, 0.85f); glVertex2f(0, 0); glVertex2f(1, 0);
    glColor3f(0.78f, 0.88f, 0.97f); glVertex2f(1, 0.6f); glVertex2f(0, 0.6f);
    glVertex2f(0, 0.6f); glVertex2f(1, 0.6f); glVertex2f(1, 1); glVertex2f(0, 1);
    glEnd();

    float spd = len(car.vel);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(60.f + std::min(spd * 0.35f, 18.f), (float)W / std::max(H, 1), 0.5f, 2200.f);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    V2 f = {std::cos(car.ang), std::sin(car.ang)};
    gluLookAt(camX, camY, camZ, car.pos.x + f.x * 2, 1.0f, car.pos.z + f.z * 2, 0, 1, 0);

    GLfloat lp[4] = {0.4f, 1.0f, 0.3f, 0};
    glLightfv(GL_LIGHT0, GL_POSITION, lp);

    // Oftob (dar osmon, pas az kuҳho)
    {
        GLfloat mv[16];
        glGetFloatv(GL_MODELVIEW_MATRIX, mv);
        float rx = mv[0], ry = mv[4], rz = mv[8], ux = mv[1], uy = mv[5], uz = mv[9];
        float sx = camX + sunDir.x * 1800, sy = camY + sunDirY * 1800, sz = camZ + sunDir.z * 1800;
        glEnable(GL_BLEND);
        for (int layer = 0; layer < 2; layer++) {
            float R = layer == 0 ? 260.f : 70.f;
            glBegin(GL_TRIANGLE_FAN);
            if (layer == 0) glColor4f(1, 0.95f, 0.75f, 0.45f); else glColor4f(1, 1, 0.92f, 1);
            glVertex3f(sx, sy, sz);
            if (layer == 0) glColor4f(1, 0.95f, 0.75f, 0); else glColor4f(1, 0.97f, 0.8f, 1);
            for (int i = 0; i <= 32; i++) {
                float a = std::cos(i * 2 * PI / 32) * R, b = std::sin(i * 2 * PI / 32) * R;
                glVertex3f(sx + rx * a + ux * b, sy + ry * a + uy * b, sz + rz * a + uz * b);
            }
            glEnd();
        }
        glDisable(GL_BLEND);
    }

    glEnable(GL_DEPTH_TEST);
    glCallList(listSky);           // kuҳho va abrho (be tuman)

    glEnable(GL_LIGHTING);
    glEnable(GL_FOG);

    glCallList(listGround);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(-1, -2);
    glCallList(listTrack);

    // Izi charxho
    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    glDepthMask(GL_FALSE);
    glPolygonOffset(-2, -4);
    glColor4f(0.05f, 0.05f, 0.06f, 0.55f);
    glBegin(GL_QUADS);
    for (auto& s : skids) {
        V2 d = s.b - s.a;
        float l = len(d);
        if (l < 1e-4f || l > 3.f) continue;
        V2 n = V2{-d.z, d.x} * (0.13f / l);
        V2 a0 = s.a + n, a1 = s.a - n, b0 = s.b + n, b1 = s.b - n;
        glVertex3f(a0.x, 0.08f, a0.z); glVertex3f(a1.x, 0.08f, a1.z);
        glVertex3f(b1.x, 0.08f, b1.z); glVertex3f(b0.x, 0.08f, b0.z);
    }
    glEnd();
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glDisable(GL_POLYGON_OFFSET_FILL);
    glEnable(GL_LIGHTING);

    glCallList(listTrees);
    glCallList(listScenery);
    drawCar();

    // Dud (billboard)
    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    glDepthMask(GL_FALSE);
    GLfloat m[16];
    glGetFloatv(GL_MODELVIEW_MATRIX, m);
    float rx = m[0], ry = m[4], rz = m[8], ux = m[1], uy = m[5], uz = m[9];
    const int SM = 12;
    float cs[SM + 1], sn[SM + 1];
    for (int i = 0; i <= SM; i++) { cs[i] = std::cos(i * 2 * PI / SM); sn[i] = std::sin(i * 2 * PI / SM); }
    for (auto& p : smoke) {
        float t = p.life / p.maxLife;
        float s = p.size;
        glBegin(GL_TRIANGLE_FAN);
        glColor4f(p.r, p.g, p.b, t * 0.35f);
        glVertex3f(p.x, p.y, p.z);
        glColor4f(p.r, p.g, p.b, 0.f);
        for (int i = 0; i <= SM; i++) {
            float a = cs[i] * s, b = sn[i] * s;
            glVertex3f(p.x + rx * a + ux * b, p.y + ry * a + uy * b, p.z + rz * a + uz * b);
        }
        glEnd();
    }
    glDepthMask(GL_TRUE);

    // ---------- HUD ----------
    glDisable(GL_FOG);
    glDisable(GL_DEPTH_TEST);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, W, H, 0, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    // Mini-xarita
    {
        float mw = 220, mh = 170, mx = W - mw - 20, my = 20;
        glColor4f(0, 0, 0, 0.45f);
        glBegin(GL_QUADS);
        glVertex2f(mx - 8, my - 8); glVertex2f(mx + mw + 8, my - 8);
        glVertex2f(mx + mw + 8, my + mh + 8); glVertex2f(mx - 8, my + mh + 8);
        glEnd();
        float sc = std::min(mw / (trMaxX - trMinX), mh / (trMaxZ - trMinZ));
        glLineWidth(4);
        glColor3f(0.8f, 0.8f, 0.85f);
        glBegin(GL_LINE_LOOP);
        for (auto& p : track) glVertex2f(mx + (p.x - trMinX) * sc, my + (p.z - trMinZ) * sc);
        glEnd();
        glLineWidth(1);
        glPointSize(10);
        glColor3f(1, 0.2f, 0.2f);
        glBegin(GL_POINTS);
        glVertex2f(clampf(mx + (car.pos.x - trMinX) * sc, mx - 4, mx + mw + 4),
                   clampf(my + (car.pos.z - trMinZ) * sc, my - 4, my + mh + 4));
        glEnd();
    }

    // Spidometr (pastu rost)
    {
        float cx = W - 130.f, cy = H - 110.f, R = 85;
        glColor4f(0, 0, 0, 0.45f);
        glBegin(GL_TRIANGLE_FAN);
        glVertex2f(cx, cy);
        for (int i = 0; i <= 40; i++) { float a = i * 2 * PI / 40; glVertex2f(cx + std::cos(a) * R, cy + std::sin(a) * R); }
        glEnd();
        float kmh = spd * 3.6f;
        float a0 = PI * 0.75f, a1 = PI * 2.25f;
        glLineWidth(6);
        glColor3f(0.35f, 0.35f, 0.4f);
        glBegin(GL_LINE_STRIP);
        for (int i = 0; i <= 40; i++) { float a = a0 + (a1 - a0) * i / 40; glVertex2f(cx + std::cos(a) * (R - 12), cy + std::sin(a) * (R - 12)); }
        glEnd();
        float frac = clampf(kmh / 200.f, 0, 1);
        glColor3f(1.f, 0.55f + 0.3f * (1 - frac), 0.1f);
        glBegin(GL_LINE_STRIP);
        for (int i = 0; i <= 40; i++) { float a = a0 + (a1 - a0) * frac * i / 40; glVertex2f(cx + std::cos(a) * (R - 12), cy + std::sin(a) * (R - 12)); }
        glEnd();
        glLineWidth(1);
        drawText(fontBig, hfBig, cx, cy + 14, std::to_string((int)kmh), 1, 1, 1, true);
        drawText(fontSmall, hfSmall, cx, cy + 40, "km/h", 0.8f, 0.8f, 0.8f, true);
    }

    glDisable(GL_BLEND);

    drawText(fontMid, hfMid, 24, 44, "SCORE: " + std::to_string(totalScore), 1, 1, 1);
    drawText(fontMid, hfMid, 24, 80, "BEST DRIFT: " + std::to_string(bestDrift), 1, 0.85f, 0.45f);
    drawText(fontMid, hfMid, 24, 116, "LAP " + std::to_string(laps + 1) + "   " + fmtTime(lapTime), 0.7f, 0.85f, 1);
    if (bestLap > 0)
        drawText(fontSmall, hfSmall, 24, 144, "Best lap: " + fmtTime(bestLap) + "   Last: " + fmtTime(lastLap), 0.8f, 0.9f, 1);

    drawText(fontSmall, hfSmall, 24, (float)H - 20,
             "W/S - gaz/tormoz   A/D - rul   SPACE - handbrake   C - kamera   V - moshin   F - rejim   R - az nav   ESC - baromadan",
             0.95f, 0.95f, 0.95f);

    if (driftPts > 0) {
        drawText(fontMid, hfMid, W / 2.f, 50, "DRIFT  x" + std::to_string(mult), 1, 0.7f, 0.15f, true);
        drawText(fontBig, hfBig, W / 2.f, 105, std::to_string((int)driftPts), 1, 0.9f, 0.3f, true);
    }
    if (msgTimer > 0) drawText(fontBig, hfBig, W / 2.f, 175, msg, msgR, msgG, msgB, true);
    if (offTrack && !freeMode) drawText(fontMid, hfMid, W / 2.f, H - 70.f, "OFF TRACK", 1, 0.35f, 0.35f, true);
    drawText(fontSmall, hfSmall, W - 240.f, 225.f,
             freeMode ? "Rejim: FREE DRIFT  (F)" : "Rejim: TRACK  (F)", 0.6f, 0.9f, 1.f);
}

// ---------------- Windows / OpenGL ----------------
static LRESULT CALLBACK WndProc(HWND hwnd, UINT m, WPARAM wp, LPARAM lp) {
    switch (m) {
    case WM_SIZE: W = LOWORD(lp); H = HIWORD(lp); return 0;
    case WM_ERASEBKGND: return 1;
    case WM_DESTROY: running = false; PostQuitMessage(0); return 0;
    }
    return DefWindowProc(hwnd, m, wp, lp);
}

static GLuint makeFont(HFONT& hf, int h, int weight) {
    hf = CreateFontA(h, 0, 0, 0, weight, 0, 0, 0, ANSI_CHARSET, OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS,
                     ANTIALIASED_QUALITY, DEFAULT_PITCH, "Segoe UI");
    GLuint base = glGenLists(96);
    HGDIOBJ old = SelectObject(g_hdc, hf);
    wglUseFontBitmapsA(g_hdc, 32, 96, base);
    SelectObject(g_hdc, old);
    return base;
}

int WINAPI WinMain(HINSTANCE hi, HINSTANCE, LPSTR, int show) {
    SetProcessDPIAware();
    timeBeginPeriod(1);

    WNDCLASSA wc = {};
    wc.style = CS_OWNDC;
    wc.lpfnWndProc = WndProc;
    wc.hInstance = hi;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.lpszClassName = "Drift3DWnd";
    RegisterClassA(&wc);

    // Tirazaro ba ekran (be taskbar) mеgunjonem va dar markaz memonem
    RECT work;
    SystemParametersInfoA(SPI_GETWORKAREA, 0, &work, 0);
    int workW = work.right - work.left, workH = work.bottom - work.top;
    RECT rc = {0, 0, W, H};
    AdjustWindowRect(&rc, WS_OVERLAPPEDWINDOW, FALSE);
    int frameW = (rc.right - rc.left) - W, frameH = (rc.bottom - rc.top) - H;
    if (W + frameW > workW || H + frameH > workH) {
        float s = std::min((workW - frameW) / (float)W, (workH - frameH) / (float)H);
        W = (int)(W * s); H = (int)(H * s);
    }
    int winW = W + frameW, winH = H + frameH;
    g_hwnd = CreateWindowA("Drift3DWnd", "Drift 3D - C++", WS_OVERLAPPEDWINDOW,
                           work.left + (workW - winW) / 2, work.top + (workH - winH) / 2,
                           winW, winH, nullptr, nullptr, hi, nullptr);
    g_hdc = GetDC(g_hwnd);

    PIXELFORMATDESCRIPTOR pfd = {};
    pfd.nSize = sizeof(pfd);
    pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA;
    pfd.cColorBits = 32;
    pfd.cDepthBits = 24;
    pfd.iLayerType = PFD_MAIN_PLANE;
    int pf = ChoosePixelFormat(g_hdc, &pfd);
    SetPixelFormat(g_hdc, pf, &pfd);
    g_rc = wglCreateContext(g_hdc);
    wglMakeCurrent(g_hdc, g_rc);

    typedef BOOL(WINAPI * SwapFn)(int);
    SwapFn swapInterval = (SwapFn)(void*)wglGetProcAddress("wglSwapIntervalEXT");
    bool vsync = swapInterval && swapInterval(1);

    // Holati OpenGL
    glEnable(GL_DEPTH_TEST);
    glShadeModel(GL_SMOOTH);
    {
        const float el = 16.f * PI / 180.f;
        sunDir = norm(V2{0.85f, -0.5f}) * std::cos(el);
        sunDirY = std::sin(el);
    }
    glEnable(GL_NORMALIZE);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    GLfloat amb[4] = {0.45f, 0.45f, 0.5f, 1}, dif[4] = {0.75f, 0.72f, 0.65f, 1};
    glLightfv(GL_LIGHT0, GL_AMBIENT, amb);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, dif);
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    GLfloat fogCol[4] = {0.78f, 0.88f, 0.97f, 1};
    glFogi(GL_FOG_MODE, GL_LINEAR);
    glFogfv(GL_FOG_COLOR, fogCol);
    glFogf(GL_FOG_START, 150.f);
    glFogf(GL_FOG_END, 560.f);
    glEnable(GL_LINE_SMOOTH);
    glEnable(GL_POINT_SMOOTH);

    fontBig = makeFont(hfBig, 52, FW_HEAVY);
    fontMid = makeFont(hfMid, 28, FW_BOLD);
    fontSmall = makeFont(hfSmall, 18, FW_NORMAL);

    buildTrack();
    buildLists();
    loadCarModels();
    resetCar();
    ShowWindow(g_hwnd, show);

    LARGE_INTEGER freq, prev, now;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&prev);

    MSG msgw;
    while (running) {
        while (PeekMessage(&msgw, nullptr, 0, 0, PM_REMOVE)) {
            if (msgw.message == WM_QUIT) running = false;
            TranslateMessage(&msgw);
            DispatchMessage(&msgw);
        }
        if (!running) break;

        QueryPerformanceCounter(&now);
        float dt = (float)(now.QuadPart - prev.QuadPart) / freq.QuadPart;
        prev = now;
        dt = std::min(dt, 1.f / 30.f);

        // Fizika bo qadamhoi xurd baroi ustuvorī
        int steps = std::max(1, (int)std::ceil(dt / (1.f / 120.f)));
        for (int i = 0; i < steps && running; i++) update(dt / steps);
        if (!running) break;
        if (W > 0 && H > 0) {
            render();
            SwapBuffers(g_hdc);
        }
        if (!vsync) Sleep(1);
    }

    wglMakeCurrent(nullptr, nullptr);
    wglDeleteContext(g_rc);
    timeEndPeriod(1);
    return 0;
}
