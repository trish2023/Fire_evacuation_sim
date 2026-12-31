// =============================================================================
// render3d.cpp  -  3D renderer (OpenGL fixed-function pipeline + GLU + GLUT).
//
// Frame structure:
//   1. projection + viewing transform for the selected camera
//   2. lights (directional "sun" + flickering positional fire light)
//   3. OPAQUE pass  (depth test + depth writes): static display list
//      (floor, walls, exit signs), fire, people, markers, paths
//   4. TRANSLUCENT pass: smoke boxes sorted back-to-front, blending ON,
//      depth writes OFF (depth TEST still on, so walls hide smoke)
//   5. 2D text overlay (orthographic, depth test off)
// =============================================================================
#include <GL/freeglut.h>

#include "render3d.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <unordered_map>
#include <vector>

const char* cameraName(CameraMode m) {
    switch (m) {
        case CameraMode::Top:         return "TOP (orthographic)";
        case CameraMode::Orbit:       return "ORBIT (perspective)";
        case CameraMode::FirstPerson: return "FIRST PERSON";
    }
    return "?";
}

namespace {

constexpr float PI      = 3.14159265f;
constexpr float WALL_H  = 1.8f;     // wall height (person is ~1.3 tall)
constexpr float EYE_H   = 1.15f;    // first-person eye height
constexpr float DEG     = 180.0f / PI;

struct Vec3 { float x, y, z; };

// -----------------------------------------------------------------------------
// CG CONCEPT: MATERIALS. With lighting on, glColor is ignored; the surface
// response is set with glMaterial: ambient, diffuse, specular (+ shininess)
// and emission (light the surface gives off itself - used for flames/signs).
// -----------------------------------------------------------------------------
void setMaterial(float r, float g, float b, float spec = 0.05f, float shininess = 8.0f) {
    const GLfloat amb[]  = {r * 0.8f, g * 0.8f, b * 0.8f, 1.0f};
    const GLfloat dif[]  = {r, g, b, 1.0f};
    const GLfloat spc[]  = {spec, spec, spec, 1.0f};
    const GLfloat none[] = {0.0f, 0.0f, 0.0f, 1.0f};
    glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, amb);
    glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, dif);
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, spc);
    glMaterialf(GL_FRONT_AND_BACK, GL_SHININESS, shininess);
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, none);
}

// Self-lit material: looks the same whatever the lights do.
void setEmissive(float r, float g, float b) {
    const GLfloat none[] = {0.0f, 0.0f, 0.0f, 1.0f};
    const GLfloat em[]   = {r, g, b, 1.0f};
    glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT, none);
    glMaterialfv(GL_FRONT_AND_BACK, GL_DIFFUSE, none);
    glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, none);
    glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, em);
}

// -----------------------------------------------------------------------------
// CG CONCEPT: DISPLAY LISTS for static geometry.
// The floor, walls and exit signs never change during a run, so they are
// compiled once into `staticScene`. A signature (hash) of the wall/exit layout
// is computed each frame; when the user edits the map the signature changes
// and the list is rebuilt. Fire spreading does NOT change the signature
// (fire is drawn dynamically), so no rebuilds happen during a run.
// -----------------------------------------------------------------------------
struct Lists {
    GLuint   unitCube = 0;      // glutSolidCube(1)
    GLuint   unitSphere = 0;    // glutSolidSphere(1)
    GLuint   staticScene = 0;   // floor + walls + exit signs
    bool     ready = false;
    uint64_t signature = 0;     // layout the static list was built from
    int      rebuilds = 0;
} gL;

uint64_t layoutSignature(const Grid& g) {
    uint64_t h = 1469598103934665603ull;                 // FNV-1a
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x) {
            CellType t = g.get(x, y);
            uint8_t v = (t == CellType::Wall) ? 1 : (t == CellType::Exit) ? 2 : 0;
            v = (uint8_t)(v | (g.room(x, y) << 2));      // Phase 5: room colours too
            h = (h ^ v) * 1099511628211ull;
        }
    return h;
}

// Outward direction of an exit = towards the nearest outer edge (as in 2D).
void exitOutward(const Grid& g, int x, int y, float& dx, float& dz) {
    int dL = x, dR = g.width() - 1 - x, dT = y, dB = g.height() - 1 - y;
    int m = std::min(std::min(dL, dR), std::min(dT, dB));
    dx = 0; dz = 0;
    if (m == dR) dx = 1; else if (m == dB) dz = 1; else if (m == dL) dx = -1; else dz = -1;
}

void buildStaticScene(const Grid& g) {
    glNewList(gL.staticScene, GL_COMPILE);

    // ---- Floor: one quad PER CELL (not one big quad). Fixed-function lighting
    // is computed per vertex, so a finely tessellated floor is needed for the
    // positional fire light to make a visible pool of light.
    for (int pass = 0; pass < 2; ++pass) {               // checkerboard tiles
        if (pass == 0) setMaterial(0.86f, 0.83f, 0.76f); else setMaterial(0.80f, 0.77f, 0.70f);
        glBegin(GL_QUADS);
        glNormal3f(0.0f, 1.0f, 0.0f);
        for (int y = 0; y < g.height(); ++y)
            for (int x = 0; x < g.width(); ++x) {
                CellType t = g.get(x, y);
                if (t == CellType::Wall || t == CellType::Exit) continue;
                if (g.room(x, y) != 0) continue;             // drawn below in its colour
                if (((x + y) & 1) != pass) continue;
                glVertex3f((float)x,     0.0f, (float)y);        // counter-clockwise
                glVertex3f((float)x,     0.0f, (float)y + 1);    // seen from above
                glVertex3f((float)x + 1, 0.0f, (float)y + 1);
                glVertex3f((float)x + 1, 0.0f, (float)y);
            }
        glEnd();
    }
    // Room-coloured floor tiles (Phase 5): material diffuse = room colour.
    for (int r = 1; r <= NUM_ROOM_COLOURS; ++r) {
        float rgb[3];
        roomColour(r, rgb);
        setMaterial(rgb[0] * 0.92f, rgb[1] * 0.92f, rgb[2] * 0.92f);
        glBegin(GL_QUADS);
        glNormal3f(0.0f, 1.0f, 0.0f);
        for (int y = 0; y < g.height(); ++y)
            for (int x = 0; x < g.width(); ++x) {
                CellType t = g.get(x, y);
                if (t == CellType::Wall || t == CellType::Exit || g.room(x, y) != r) continue;
                glVertex3f((float)x, 0.0f, (float)y);         glVertex3f((float)x, 0.0f, (float)y + 1);
                glVertex3f((float)x + 1, 0.0f, (float)y + 1); glVertex3f((float)x + 1, 0.0f, (float)y);
            }
        glEnd();
    }

    // Exit floor tiles: green.
    setMaterial(0.10f, 0.60f, 0.25f);
    glBegin(GL_QUADS);
    glNormal3f(0.0f, 1.0f, 0.0f);
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x)
            if (g.get(x, y) == CellType::Exit) {
                glVertex3f((float)x, 0.0f, (float)y);     glVertex3f((float)x, 0.0f, (float)y + 1);
                glVertex3f((float)x + 1, 0.0f, (float)y + 1); glVertex3f((float)x + 1, 0.0f, (float)y);
            }
    glEnd();

    // ---- Walls: CG CONCEPT - SCALED CUBES. A unit cube is translated to the
    // cell centre at half height and scaled to 1 x WALL_H x 1.
    setMaterial(0.55f, 0.56f, 0.60f, 0.25f, 24.0f);
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x)
            if (g.get(x, y) == CellType::Wall) {
                glPushMatrix();
                glTranslatef(x + 0.5f, WALL_H / 2.0f, y + 0.5f);
                glScalef(1.0f, WALL_H, 1.0f);
                glCallList(gL.unitCube);
                glPopMatrix();
            }

    // ---- Exit signs: glowing green box over each exit with a white arrow on
    // top pointing out of the building (emissive = visible even in smoke/dark).
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x) {
            if (g.get(x, y) != CellType::Exit) continue;
            float dx, dz;
            exitOutward(g, x, y, dx, dz);
            glPushMatrix();
            glTranslatef(x + 0.5f, WALL_H - 0.25f, y + 0.5f);
            setEmissive(0.05f, 0.65f, 0.25f);
            glPushMatrix();
            glScalef(0.8f, 0.3f, 0.8f);
            glCallList(gL.unitCube);
            glPopMatrix();
            // Rotate about Y so local +X points outward: R_y(t) maps +X to (cos t, 0, -sin t).
            glRotatef(std::atan2(-dz, dx) * DEG, 0.0f, 1.0f, 0.0f);
            setEmissive(1.0f, 1.0f, 1.0f);
            glNormal3f(0.0f, 1.0f, 0.0f);
            const float top = 0.152f;
            glBegin(GL_TRIANGLES);                       // arrow head
            glVertex3f(0.05f, top, -0.25f); glVertex3f(0.05f, top, 0.25f); glVertex3f(0.35f, top, 0.0f);
            glEnd();
            glBegin(GL_QUADS);                           // arrow shaft
            glVertex3f(-0.3f, top, -0.09f); glVertex3f(-0.3f, top, 0.09f);
            glVertex3f(0.05f, top, 0.09f);  glVertex3f(0.05f, top, -0.09f);
            glEnd();
            glPopMatrix();
        }

    glEndList();
    gL.rebuilds++;
}

void ensureLists(const Grid& g) {
    if (!gL.ready) {
        GLuint base = glGenLists(3);
        gL.unitCube = base;
        gL.unitSphere = base + 1;
        gL.staticScene = base + 2;
        glNewList(gL.unitCube, GL_COMPILE);   glutSolidCube(1.0);            glEndList();
        glNewList(gL.unitSphere, GL_COMPILE); glutSolidSphere(1.0, 16, 12);  glEndList();
        gL.ready = true;
        gL.signature = layoutSignature(g) + 1;          // force the first build
    }
    uint64_t sig = layoutSignature(g);
    if (sig != gL.signature) {                          // map changed -> rebuild
        buildStaticScene(g);
        gL.signature = sig;
    }
}

// -----------------------------------------------------------------------------
// People poses (renderer-side only: the simulation is not touched).
// -----------------------------------------------------------------------------
struct Pose {
    const Agent* a;
    float x, z;          // interpolated world position (cell centre = +0.5)
    float facingDeg;     // rotation about Y; 0 = facing +Z
    float swingDeg;      // limb swing angle for the walk cycle
};

std::unordered_map<int, float> gFacing;   // displayed facing per person id
float gLastTime = -1.0f;
int   gLastTick = -1;

float wrapAngle(float a) {               // -> (-180, 180]
    while (a > 180.0f) a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
}

std::vector<Pose> computePoses(const AgentSystem& agents, float alpha, float timeSec) {
    float dt = (gLastTime < 0.0f) ? 0.0f : std::min(0.1f, std::max(0.0f, timeSec - gLastTime));
    gLastTime = timeSec;
    if (agents.tick() < gLastTick) gFacing.clear();     // a new run started
    gLastTick = agents.tick();

    std::vector<Pose> poses;
    for (const Agent& a : agents.all()) {
        bool visible = a.state == AgentState::Idle || a.state == AgentState::Moving ||
                       a.state == AgentState::Trapped ||
                       (a.state == AgentState::Escaped && a.endTick == agents.tick() && alpha < 1.0f);
        if (!visible) continue;

        // CG CONCEPT: LINEAR INTERPOLATION between the previous and current cell.
        Pose p;
        p.a = &a;
        p.x = a.prevX + alpha * (a.cx - a.prevX) + 0.5f;
        p.z = a.prevY + alpha * (a.cy - a.prevY) + 0.5f;

        // Facing = direction of travel. Standing still: face the next path cell.
        int dx = a.cx - a.prevX, dz = a.cy - a.prevY;
        bool moved = (dx != 0 || dz != 0);
        if (!moved && a.pathIndex < a.path.size()) {
            dx = a.path[a.pathIndex].x - a.cx;
            dz = a.path[a.pathIndex].y - a.cy;
        }
        float& shown = gFacing.emplace(a.id, 0.0f).first->second;
        if (dx != 0 || dz != 0) {
            float target = std::atan2((float)dx, (float)dz) * DEG;   // R_y maps +Z to (sin, 0, cos)
            float diff = wrapAngle(target - shown);
            shown = wrapAngle(shown + diff * std::min(1.0f, dt * 12.0f));  // smooth turn
        }
        p.facingDeg = shown;

        // Walk cycle: one stride per cell step, alternating legs every tick.
        // sin(alpha*pi) is 0 at both ends of the step, so limbs never snap.
        p.swingDeg = (moved && alpha < 1.0f)
                         ? 32.0f * std::sin(alpha * PI) * ((agents.tick() & 1) ? 1.0f : -1.0f)
                         : 0.0f;
        poses.push_back(p);
    }
    return poses;
}

void stateColour(const Agent& a, float& r, float& g, float& b) {
    if (a.state == AgentState::Trapped)       { r = 0.85f; g = 0.10f; b = 0.10f; }
    else if (a.state == AgentState::Escaped)  { r = 0.20f; g = 0.85f; b = 0.35f; }
    else if (a.waiting)                       { r = 0.98f; g = 0.70f; b = 0.10f; }
    else                                      { r = 0.15f; g = 0.45f; b = 0.95f; }
}

// A box of size (sx, sy, sz) whose TOP-CENTRE is at the current origin, so a
// limb hangs down from its joint.
void hangingBox(float sx, float sy, float sz) {
    glPushMatrix();
    glTranslatef(0.0f, -sy / 2.0f, 0.0f);
    glScalef(sx, sy, sz);
    glCallList(gL.unitCube);
    glPopMatrix();
}

// -----------------------------------------------------------------------------
// CG CONCEPT: HIERARCHICAL MODELLING with the matrix stack.
//
//   person (translate to position, rotate to face direction of travel)
//    +-- hips (translate up to hip height)
//    |    +-- left leg  (rotate about hip joint)   +-- right leg
//    |    +-- torso (translate up)
//    |         +-- head
//    |         +-- left arm (rotate about shoulder) +-- right arm
//
// Each child is drawn between glPushMatrix / glPopMatrix, so it inherits the
// parent's transform but its own rotation does not affect its siblings.
// A limb rotates about its JOINT: translate to the joint, rotate, then draw
// the limb hanging below the joint (rotation about a pivot point).
// -----------------------------------------------------------------------------
void drawPerson(const Pose& p) {
    float r, g, b;
    stateColour(*p.a, r, g, b);
    const bool trapped = p.a->state == AgentState::Trapped;

    glPushMatrix();                                       // ---- person root
    glTranslatef(p.x, 0.0f, p.z);
    glRotatef(p.facingDeg, 0.0f, 1.0f, 0.0f);

    glPushMatrix();                                       // ---- hips
    glTranslatef(0.0f, 0.55f, 0.0f);

    setMaterial(0.18f, 0.20f, 0.28f);                     // trousers
    for (int side = -1; side <= 1; side += 2) {           // legs
        glPushMatrix();
        glTranslatef(side * 0.09f, 0.0f, 0.0f);           // hip joint
        glRotatef(side * p.swingDeg, 1.0f, 0.0f, 0.0f);   // swing about X
        hangingBox(0.13f, 0.55f, 0.15f);
        glPopMatrix();
    }

    glPushMatrix();                                       // ---- torso
    glTranslatef(0.0f, 0.25f, 0.0f);
    setMaterial(r, g, b, 0.15f, 16.0f);                   // shirt = status colour
    glPushMatrix();
    glScalef(0.36f, 0.5f, 0.2f);
    glCallList(gL.unitCube);
    glPopMatrix();

    for (int side = -1; side <= 1; side += 2) {           // arms
        glPushMatrix();
        glTranslatef(side * 0.235f, 0.22f, 0.0f);         // shoulder joint
        // Walking: arms swing opposite to the legs. Trapped: arms raised.
        float armAngle = trapped ? 160.0f : -side * p.swingDeg;
        glRotatef(armAngle, 1.0f, 0.0f, 0.0f);
        hangingBox(0.1f, 0.45f, 0.1f);
        glPopMatrix();
    }

    glPushMatrix();                                       // head
    glTranslatef(0.0f, 0.42f, 0.0f);
    setMaterial(0.95f, 0.78f, 0.62f, 0.1f, 10.0f);
    glPushMatrix();
    glScalef(0.14f, 0.15f, 0.14f);
    glCallList(gL.unitSphere);
    glPopMatrix();
    setMaterial(0.1f, 0.1f, 0.1f);                        // small "nose" shows facing (+Z)
    glTranslatef(0.0f, 0.0f, 0.13f);
    glScalef(0.05f, 0.05f, 0.05f);
    glCallList(gL.unitCube);
    glPopMatrix();

    glPopMatrix();                                        // ---- end torso
    glPopMatrix();                                        // ---- end hips
    glPopMatrix();                                        // ---- end person
}

// Lost: a plain flat dark "x" on the floor. No animation, no effects.
void drawLostMarker(const Agent& a) {
    setMaterial(0.12f, 0.12f, 0.12f);
    for (int k = 0; k < 2; ++k) {
        glPushMatrix();
        glTranslatef(a.cx + 0.5f, 0.03f, a.cy + 0.5f);
        glRotatef(k ? 45.0f : -45.0f, 0.0f, 1.0f, 0.0f);
        glScalef(0.8f, 0.04f, 0.12f);
        glCallList(gL.unitCube);
        glPopMatrix();
    }
}

// Selected person (followed in first person): a yellow cone above the head.
void drawSelectionMarker(const Pose& p, float t) {
    glPushMatrix();
    glTranslatef(p.x, 1.75f + 0.06f * std::sin(t * 4.0f), p.z);
    glRotatef(90.0f, 1.0f, 0.0f, 0.0f);                  // cone points along +Z -> down
    setEmissive(1.0f, 0.85f, 0.1f);
    glutSolidCone(0.15, 0.3, 10, 1);
    glPopMatrix();
}

// Small deterministic hash -> phase offsets so flames don't move in lock-step.
float cellPhase(int x, int y, int k) {
    uint32_t h = (uint32_t)(x * 73856093) ^ (uint32_t)(y * 19349663) ^ (uint32_t)(k * 83492791);
    return (h % 1000) / 1000.0f * 2.0f * PI;
}

// ANIMATED FLAMES: emissive cones whose height and tilt vary with time.
void drawFire(const Grid& g, float t) {
    static const float OFF[3][2] = {{0.30f, 0.32f}, {0.70f, 0.42f}, {0.48f, 0.72f}};
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x) {
            if (g.get(x, y) != CellType::Fire) continue;
            // Charred, glowing floor tile (slightly above the floor: no z-fighting).
            setEmissive(0.35f, 0.07f, 0.02f);
            glBegin(GL_QUADS);
            glNormal3f(0.0f, 1.0f, 0.0f);
            glVertex3f((float)x, 0.02f, (float)y);     glVertex3f((float)x, 0.02f, y + 1.0f);
            glVertex3f(x + 1.0f, 0.02f, y + 1.0f);     glVertex3f(x + 1.0f, 0.02f, (float)y);
            glEnd();
            for (int k = 0; k < 3; ++k) {
                float ph = cellPhase(x, y, k);
                float h  = 0.45f + 0.35f * (0.5f + 0.5f * std::sin(t * 9.0f + ph));
                float sway = 10.0f * std::sin(t * 5.0f + ph * 1.7f);
                glPushMatrix();
                glTranslatef(x + OFF[k][0], 0.02f, y + OFF[k][1]);
                glRotatef(sway, 0.0f, 0.0f, 1.0f);
                glRotatef(-90.0f, 1.0f, 0.0f, 0.0f);    // cone +Z axis -> world up
                setEmissive(1.0f, 0.40f, 0.05f);         // outer flame
                glutSolidCone(0.18, h, 8, 1);
                setEmissive(1.0f, 0.85f, 0.25f);         // inner, brighter core
                glutSolidCone(0.10, h * 0.6f, 8, 1);
                glPopMatrix();
            }
        }
}

void drawPaths3D(const AgentSystem& agents) {
    static const float PAL[8][3] = {
        {0.90f, 0.10f, 0.45f}, {0.10f, 0.55f, 0.90f}, {0.95f, 0.50f, 0.05f}, {0.45f, 0.20f, 0.80f},
        {0.05f, 0.65f, 0.55f}, {0.75f, 0.60f, 0.00f}, {0.85f, 0.25f, 0.15f}, {0.35f, 0.45f, 0.15f}};
    glDisable(GL_LIGHTING);
    glLineWidth(2.0f);
    for (const Agent& a : agents.all()) {
        if (a.state != AgentState::Moving || a.pathIndex >= a.path.size()) continue;
        glColor3fv(PAL[a.id % 8]);
        glBegin(GL_LINE_STRIP);
        glVertex3f(a.cx + 0.5f, 0.06f, a.cy + 0.5f);
        for (size_t k = a.pathIndex; k < a.path.size(); ++k)
            glVertex3f(a.path[k].x + 0.5f, 0.06f, a.path[k].y + 0.5f);
        glEnd();
    }
    glLineWidth(1.0f);
    glEnable(GL_LIGHTING);
}

// -----------------------------------------------------------------------------
// CG CONCEPT: TRANSPARENCY. Translucent objects are drawn AFTER all opaque
// ones, sorted far-to-near (painter's order) because blending is order
// dependent. Depth TEST stays on (a wall in front still hides smoke), but
// depth WRITES are off so one smoke box never hides another behind it.
// Back faces are culled so each box contributes one layer of colour.
// -----------------------------------------------------------------------------
void drawSmoke3D(const Grid& g, const Vec3& eye) {
    struct Item { float d2; int x, y; float s; };
    std::vector<Item> items;
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x) {
            CellType t = g.get(x, y);
            if (t == CellType::Wall || t == CellType::Fire) continue;
            float s = g.smoke(x, y);
            if (s < 0.03f) continue;
            float dx = x + 0.5f - eye.x, dy = WALL_H * 0.5f - eye.y, dz = y + 0.5f - eye.z;
            items.push_back({dx * dx + dy * dy + dz * dz, x, y, s});
        }
    std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.d2 > b.d2; });

    glDisable(GL_LIGHTING);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);                                // no depth writes
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    for (const Item& it : items) {
        glColor4f(0.32f, 0.32f, 0.36f, 0.45f * it.s);
        glPushMatrix();
        glTranslatef(it.x + 0.5f, WALL_H * 0.5f, it.y + 0.5f);
        glScalef(1.0f, WALL_H, 1.0f);
        glCallList(gL.unitCube);
        glPopMatrix();
    }
    glDisable(GL_CULL_FACE);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glEnable(GL_LIGHTING);
}

// -----------------------------------------------------------------------------
// Cameras. Returns the eye position (for smoke sorting / fire light choice).
// -----------------------------------------------------------------------------
Vec3 setupCamera(const Grid& g, const Camera3D& cam, const std::vector<Pose>& poses,
                 int w, int h) {
    const float aspect = (float)w / (float)std::max(1, h);
    const float cx = g.width() / 2.0f, cz = g.height() / 2.0f;

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();

    if (cam.mode == CameraMode::FirstPerson) {
        for (const Pose& p : poses) {
            if (p.a->id != cam.followId) continue;
            // CG CONCEPT: PERSPECTIVE projection with a wide field of view,
            // eye at head height, looking along the person's facing direction.
            gluPerspective(70.0, aspect, 0.05, 100.0);
            glMatrixMode(GL_MODELVIEW);
            glLoadIdentity();
            float f = p.facingDeg / DEG;
            Vec3 eye{p.x, EYE_H, p.z};
            gluLookAt(eye.x, eye.y, eye.z,
                      eye.x + std::sin(f), EYE_H - 0.12f, eye.z + std::cos(f),
                      0.0, 1.0, 0.0);
            return eye;
        }
        // Followed person not visible: fall through to the orbit camera.
    }

    if (cam.mode == CameraMode::Top) {
        // CG CONCEPT: ORTHOGRAPHIC projection - parallel rays, no foreshortening.
        // Extents keep the window's aspect ratio so cells stay square.
        float hw = g.width() / 2.0f + 1.0f, hh = g.height() / 2.0f + 1.0f;
        if (hw / hh > aspect) hh = hw / aspect; else hw = hh * aspect;
        glOrtho(-hw, hw, -hh, hh, 1.0, 100.0);
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        // Looking straight down: "up" on screen is world -Z (grid row 0 at top).
        gluLookAt(cx, 50.0, cz, cx, 0.0, cz, 0.0, 0.0, -1.0);
        return Vec3{cx, 50.0f, cz};
    }

    // ORBIT: the eye moves on a sphere around the building centre
    // (spherical -> Cartesian coordinates), zoom = sphere radius.
    gluPerspective(45.0, aspect, 0.1, 300.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    float yaw = cam.yaw / DEG, pitch = cam.pitch / DEG;
    Vec3 eye{cx + cam.dist * std::cos(pitch) * std::sin(yaw),
             cam.dist * std::sin(pitch),
             cz + cam.dist * std::cos(pitch) * std::cos(yaw)};
    gluLookAt(eye.x, eye.y, eye.z, cx, 0.0, cz, 0.0, 1.0, 0.0);
    return eye;
}

// -----------------------------------------------------------------------------
// CG CONCEPT: LIGHTING. Global ambient + GL_LIGHT0 directional (w = 0, like
// the sun: same direction everywhere) + GL_LIGHT1 positional (w = 1) orange
// light at a burning cell, with distance attenuation and a flickering
// intensity. Light positions are given AFTER the viewing transform, so they
// are fixed in the world, not to the camera.
// -----------------------------------------------------------------------------
void setupLights(const Grid& g, const Vec3& focus, float t) {
    const GLfloat globalAmb[] = {0.40f, 0.40f, 0.42f, 1.0f};
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, globalAmb);

    const GLfloat sunDir[] = {0.45f, 1.0f, 0.6f, 0.0f};      // w = 0: directional
    const GLfloat sunDif[] = {0.80f, 0.78f, 0.74f, 1.0f};
    const GLfloat sunSpc[] = {0.40f, 0.40f, 0.40f, 1.0f};
    const GLfloat black[]  = {0.0f, 0.0f, 0.0f, 1.0f};
    glEnable(GL_LIGHT0);
    glLightfv(GL_LIGHT0, GL_POSITION, sunDir);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, sunDif);
    glLightfv(GL_LIGHT0, GL_SPECULAR, sunSpc);
    glLightfv(GL_LIGHT0, GL_AMBIENT, black);

    // Fire light at the burning cell closest to what the camera looks at.
    int bx = -1, by = -1;
    float best = 1e30f;
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x)
            if (g.get(x, y) == CellType::Fire) {
                float d = (x + 0.5f - focus.x) * (x + 0.5f - focus.x) +
                          (y + 0.5f - focus.z) * (y + 0.5f - focus.z);
                if (d < best) { best = d; bx = x; by = y; }
            }
    if (bx < 0) { glDisable(GL_LIGHT1); return; }

    // Flicker: sum of two sines at unrelated frequencies looks irregular.
    float k = 1.3f + 0.25f * std::sin(t * 11.0f) + 0.15f * std::sin(t * 23.7f + 1.7f);
    const GLfloat firePos[] = {bx + 0.5f, 1.0f, by + 0.5f, 1.0f};   // w = 1: positional
    const GLfloat fireDif[] = {1.0f * k, 0.45f * k, 0.12f * k, 1.0f};
    glEnable(GL_LIGHT1);
    glLightfv(GL_LIGHT1, GL_POSITION, firePos);
    glLightfv(GL_LIGHT1, GL_DIFFUSE, fireDif);
    glLightfv(GL_LIGHT1, GL_SPECULAR, black);
    glLightfv(GL_LIGHT1, GL_AMBIENT, black);
    glLightf(GL_LIGHT1, GL_CONSTANT_ATTENUATION, 1.0f);    // 1 / (c + l*d + q*d^2)
    glLightf(GL_LIGHT1, GL_LINEAR_ATTENUATION, 0.12f);
    glLightf(GL_LIGHT1, GL_QUADRATIC_ATTENUATION, 0.03f);
}

// -----------------------------------------------------------------------------
// 2D text overlay on top of the 3D image (window-pixel orthographic projection).
// -----------------------------------------------------------------------------
void overlayText(float x, float y, const std::string& s, float r, float g, float b) {
    glColor3f(r, g, b);                    // colour BEFORE glRasterPos
    glRasterPos2f(x, y);
    for (char c : s) glutBitmapCharacter(GLUT_BITMAP_HELVETICA_12, c);
}

void drawOverlay(const AgentSystem& agents, const Grid& g, const Camera3D& cam,
                 const EditorState& ed, const SimDisplay& sim, int w, int h) {
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0.0, w, h, 0.0, -1.0, 1.0);     // pixel coordinates, y down
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    // Translucent panel behind the text.
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glColor4f(0.05f, 0.06f, 0.08f, 0.70f);
    glBegin(GL_QUADS);
    glVertex2f(0, 0); glVertex2f(0, 94); glVertex2f((float)w, 94); glVertex2f((float)w, 0);
    glEnd();
    glDisable(GL_BLEND);

    SimStats st = agents.stats();
    char buf[256];
    std::string follow;
    if (cam.mode == CameraMode::FirstPerson) follow = "   Following person #" + std::to_string(cam.followId);
    overlayText(10, 18, std::string("3D VIEW   Camera: ") + cameraName(cam.mode) + follow, 1.0f, 1.0f, 1.0f);

    std::snprintf(buf, sizeof buf,
                  "Mode: %s    Tick %d (%.1f s)    Escaped %d    Remaining %d    Moving %d (waiting %d)"
                  "    Trapped %d    Lost %d",
                  sim.mode, st.tick, st.tick / sim.ticksPerSecond, st.escaped, st.remaining,
                  st.moving, st.waiting, st.trapped, st.lost);
    overlayText(10, 36, buf, 0.93f, 0.93f, 0.93f);

    std::snprintf(buf, sizeof buf, "Fire cells %d    Spread %.1f%%/tick    Speed x%g    Smoke %s    Paths %s",
                  g.count(CellType::Fire), sim.fireSpread * 100.0f, sim.speed,
                  sim.showSmoke ? "on" : "off", sim.showPaths ? "on" : "off");
    overlayText(10, 54, buf, 0.93f, 0.93f, 0.93f);

    if (ed.statusIsError) overlayText(10, 72, ed.status, 1.0f, 0.42f, 0.38f);
    else                  overlayText(10, 72, ed.status, 0.50f, 0.90f, 0.55f);

    overlayText(10, 89, "[Tab] 2D view  [C] camera  [I] follow next person  Drag/arrows: orbit  "
                        "Wheel/PgUp/PgDn: zoom  [Home] reset view  [M] minimap  |  Sim keys as in 2D",
                0.62f, 0.66f, 0.74f);
    glEnable(GL_DEPTH_TEST);
}

} // namespace

// =============================================================================
// Public entry point
// =============================================================================
void drawScene3D(const Grid& g, const AgentSystem& agents, const View2D& window,
                 const Camera3D& cam, const EditorState& ed, const SimDisplay& sim,
                 float timeSec) {
    const int w = window.winW, h = window.winH;

    // Full-window viewport; clear colour AND depth buffers.
    glDisable(GL_SCISSOR_TEST);
    glViewport(0, 0, w, h);
    glClearColor(0.10f, 0.11f, 0.14f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // CG CONCEPT: DEPTH TESTING (z-buffer) - nearer fragments hide farther ones.
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glEnable(GL_LIGHTING);
    glShadeModel(GL_SMOOTH);
    // glScalef also scales normals; GL_NORMALIZE re-normalises them so the
    // lighting of scaled cubes (walls, limbs) stays correct.
    glEnable(GL_NORMALIZE);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);

    ensureLists(g);                                         // (re)build static geometry
    std::vector<Pose> poses = computePoses(agents, sim.alpha, timeSec);

    Vec3 eye = setupCamera(g, cam, poses, w, h);
    Vec3 focus = (cam.mode == CameraMode::FirstPerson) ? eye
                                                       : Vec3{g.width() / 2.0f, 0.0f, g.height() / 2.0f};
    setupLights(g, focus, timeSec);

    // ---- OPAQUE PASS -----------------------------------------------------------
    glCallList(gL.staticScene);
    drawFire(g, timeSec);
    for (const Agent& a : agents.all())
        if (a.state == AgentState::Lost) drawLostMarker(a);
    for (const Pose& p : poses) {
        bool isViewer = cam.mode == CameraMode::FirstPerson && p.a->id == cam.followId;
        if (isViewer) continue;                              // don't draw our own body
        drawPerson(p);
        if (p.a->id == cam.followId) drawSelectionMarker(p, timeSec);
    }
    if (sim.showPaths) drawPaths3D(agents);

    // ---- TRANSLUCENT PASS --------------------------------------------------------
    if (sim.showSmoke) drawSmoke3D(g, eye);

    // ---- OVERLAY -----------------------------------------------------------------
    drawOverlay(agents, g, cam, ed, sim, w, h);

    // Leave a neutral state for the 2D renderer.
    glDisable(GL_LIGHTING);
    glDisable(GL_LIGHT1);
    glDisable(GL_NORMALIZE);
    glDisable(GL_DEPTH_TEST);
}
