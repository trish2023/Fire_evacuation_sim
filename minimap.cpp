// =============================================================================
// minimap.cpp  -  see minimap.h.
// =============================================================================
#include <GL/freeglut.h>

#include "minimap.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {
const int PAD = 5;        // frame around the map area
const int LABEL_H = 16;   // text strip above it
}

// -----------------------------------------------------------------------------
// Pure view maths (no GL)
// -----------------------------------------------------------------------------
MinimapLayout minimapLayout(int winW, int winH, bool view3D) {
    MinimapLayout L;
    int innerW = std::min(300, std::max(160, (int)std::lround(winW * 0.24f)));
    int innerH = innerW * GRID_H / GRID_W;                // same aspect as the building
    L.w = innerW + 2 * PAD;
    L.h = innerH + 2 * PAD + LABEL_H;
    int top = view3D ? 102 : 8;                          // stay below the 3D text panel
    L.x = winW - L.w - 8;
    L.y = winH - top - L.h;                              // GL y is measured from the bottom
    L.inner = ClipRect{(float)PAD, (float)PAD, (float)(PAD + innerW), (float)(PAD + innerH)};
    return L;
}

// The WINDOW: a rectangle with the building's aspect ratio, size 1/zoom of it.
ClipRect minimapWindow(const MinimapState& m) {
    float hw = GRID_W / (2.0f * m.zoom), hh = GRID_H / (2.0f * m.zoom);
    return ClipRect{m.cx - hw, m.cy - hh, m.cx + hw, m.cy + hh};
}

// CG CONCEPT: WINDOW-TO-VIEWPORT TRANSFORMATION with our own 3x3 matrix
//   M = T(vxmin, vymax) * S(sx, -sy) * T(-wxmin, -wymin)
// (flipped in y: world rows grow DOWN, viewport pixels grow UP).
Mat3 minimapMatrix(const MinimapState& m, const MinimapLayout& L) {
    return windowToViewport(minimapWindow(m), L.inner.xmin, L.inner.ymin,
                            L.inner.xmax, L.inner.ymax, true);
}

bool minimapHit(const MinimapLayout& L, int winH, int mx, int my, float& lx, float& ly) {
    lx = mx + 0.5f - L.x;
    ly = (winH - my - 0.5f) - L.y;                       // flip GLUT's top-left origin
    return lx >= 0 && ly >= 0 && lx < L.w && ly < L.h;
}

void minimapZoomAt(MinimapState& m, const MinimapLayout& L, float lx, float ly, float factor) {
    // The INVERSE matrix maps the cursor pixel back to the world point under it.
    Mat3 inv;
    if (!minimapMatrix(m, L).inverse(inv)) return;
    Vec2 p = inv.apply({lx, ly});
    float nz = std::min(MINIMAP_MAX_ZOOM, std::max(MINIMAP_MIN_ZOOM, m.zoom * factor));
    // Window size scales by old/new zoom, so the offset (p - c) does too.
    float k = m.zoom / nz;
    m.cx = p.x - (p.x - m.cx) * k;
    m.cy = p.y - (p.y - m.cy) * k;
    m.zoom = nz;
    m.cx = std::min((float)GRID_W, std::max(0.0f, m.cx));
    m.cy = std::min((float)GRID_H, std::max(0.0f, m.cy));
}

void minimapPan(MinimapState& m, const MinimapLayout& L, int dxPx, int dyPx) {
    ClipRect w = minimapWindow(m);
    float cellsPerPx = (w.xmax - w.xmin) / (L.inner.xmax - L.inner.xmin);
    m.cx -= dxPx * cellsPerPx;               // drag right -> map follows the mouse
    m.cy -= dyPx * cellsPerPx;               // (mouse y and world y both grow down)
    m.cx = std::min((float)GRID_W, std::max(0.0f, m.cx));
    m.cy = std::min((float)GRID_H, std::max(0.0f, m.cy));
}

// -----------------------------------------------------------------------------
// Drawing
// -----------------------------------------------------------------------------
namespace {

struct Ctx {
    ClipRect win;     // world window (clip region)
    Mat3     M;       // world -> viewport pixels
};

// CG CONCEPT: SUTHERLAND-HODGMAN polygon clipping, then window-to-viewport.
// Clipping a convex polygon against a rectangle gives a convex polygon, so
// GL_POLYGON can draw the result directly.
void clippedPolygon(const Ctx& c, const std::vector<Vec2>& worldPoly) {
    std::vector<Vec2> out = clipPolygonSutherlandHodgman(worldPoly, c.win);
    if (out.size() < 3) return;                         // completely outside
    glBegin(GL_POLYGON);
    for (const Vec2& p : out) { Vec2 q = c.M.apply(p); glVertex2f(q.x, q.y); }
    glEnd();
}

void clippedRect(const Ctx& c, float x0, float y0, float x1, float y1) {
    clippedPolygon(c, {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}});
}

// CG CONCEPT: COHEN-SUTHERLAND line clipping, then window-to-viewport.
void clippedLine(const Ctx& c, float x0, float y0, float x1, float y1) {
    if (!clipLineCohenSutherland(x0, y0, x1, y1, c.win)) return;   // trivially/fully rejected
    Vec2 a = c.M.apply({x0, y0}), b = c.M.apply({x1, y1});
    glBegin(GL_LINES);
    glVertex2f(a.x, a.y);
    glVertex2f(b.x, b.y);
    glEnd();
}

void label(float x, float y, const std::string& s) {
    glRasterPos2f(x, y);
    for (char ch : s) glutBitmapCharacter(GLUT_BITMAP_HELVETICA_10, ch);
}

} // namespace

void drawMinimap(const Grid& g, const AgentSystem& agents, const MinimapState& m,
                 const MinimapLayout& L, const EditorState& ed, const SimDisplay& sim,
                 int highlightId) {
    // CG CONCEPT: a SECOND VIEWPORT in the same window. Everything below is
    // drawn in pixel coordinates local to this rectangle.
    glViewport(L.x, L.y, L.w, L.h);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0.0, L.w, 0.0, L.h, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);                 // clipping is done by OUR algorithms
    glDisable(GL_BLEND);
    glLineWidth(1.0f);

    // Frame and background (viewport-local, no clipping needed).
    glColor3f(0.05f, 0.06f, 0.08f);
    glBegin(GL_QUADS);
    glVertex2f(0, 0); glVertex2f((float)L.w, 0); glVertex2f((float)L.w, (float)L.h); glVertex2f(0, (float)L.h);
    glEnd();
    glColor3f(0.16f, 0.17f, 0.20f);             // "outside the building" colour
    glBegin(GL_QUADS);
    glVertex2f(L.inner.xmin, L.inner.ymin); glVertex2f(L.inner.xmax, L.inner.ymin);
    glVertex2f(L.inner.xmax, L.inner.ymax); glVertex2f(L.inner.xmin, L.inner.ymax);
    glEnd();

    Ctx c{minimapWindow(m), minimapMatrix(m, L)};

    // ---- Polygons (Sutherland-Hodgman) ------------------------------------------
    glColor3f(0.93f, 0.91f, 0.86f);
    clippedRect(c, 0, 0, (float)GRID_W, (float)GRID_H);      // the whole floor: ONE polygon

    float rgb[3];
    for (int y = 0; y < GRID_H; ++y)
        for (int x = 0; x < GRID_W; ++x) {
            int r = g.room(x, y);
            if (r == 0 || g.get(x, y) != CellType::Empty) continue;
            roomColour(r, rgb);
            glColor3f(rgb[0], rgb[1], rgb[2]);
            clippedRect(c, (float)x, (float)y, x + 1.0f, y + 1.0f);
        }

    if (sim.showHeatmap) {
        float scaleMax = heatmapScaleMax(agents);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        for (int y = 0; y < GRID_H; ++y)
            for (int x = 0; x < GRID_W; ++x) {
                int w = agents.waitTicksAt(x, y);
                if (w <= 0) continue;
                heatColour(w / scaleMax, rgb);
                glColor4f(rgb[0], rgb[1], rgb[2], 0.75f);
                clippedRect(c, (float)x, (float)y, x + 1.0f, y + 1.0f);
            }
        glDisable(GL_BLEND);
    }

    // Walls: one polygon per horizontal RUN of wall cells (fewer polygons).
    glColor3f(0.30f, 0.31f, 0.35f);
    for (int y = 0; y < GRID_H; ++y)
        for (int x = 0; x < GRID_W;) {
            if (g.get(x, y) != CellType::Wall) { ++x; continue; }
            int x1 = x;
            while (x1 + 1 < GRID_W && g.get(x1 + 1, y) == CellType::Wall) ++x1;
            clippedRect(c, (float)x, (float)y, x1 + 1.0f, y + 1.0f);
            x = x1 + 1;
        }
    for (int y = 0; y < GRID_H; ++y)
        for (int x = 0; x < GRID_W; ++x) {
            CellType t = g.get(x, y);
            if (t == CellType::Exit)      glColor3f(0.10f, 0.62f, 0.28f);
            else if (t == CellType::Fire) glColor3f(1.00f, 0.40f, 0.05f);
            else continue;
            clippedRect(c, (float)x, (float)y, x + 1.0f, y + 1.0f);
        }

    if (sim.showSmoke) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        for (int y = 0; y < GRID_H; ++y)
            for (int x = 0; x < GRID_W; ++x) {
                float s = g.smoke(x, y);
                if (s < 0.05f || g.get(x, y) == CellType::Wall || g.get(x, y) == CellType::Fire) continue;
                glColor4f(0.25f, 0.25f, 0.28f, 0.7f * s);
                clippedRect(c, (float)x, (float)y, x + 1.0f, y + 1.0f);
            }
        glDisable(GL_BLEND);
    }

    // ---- Lines (Cohen-Sutherland) ------------------------------------------------
    glColor3f(0.70f, 0.68f, 0.62f);
    for (int k = 0; k <= GRID_W; k += 5) clippedLine(c, (float)k, 0, (float)k, (float)GRID_H);
    for (int k = 0; k <= GRID_H; k += 5) clippedLine(c, 0, (float)k, (float)GRID_W, (float)k);

    if (sim.showPaths) {
        glColor3f(0.85f, 0.10f, 0.45f);
        for (const Agent& a : agents.all()) {
            if (a.state != AgentState::Moving || a.pathIndex >= a.path.size()) continue;
            float px = a.cx + 0.5f, py = a.cy + 0.5f;
            for (size_t k = a.pathIndex; k < a.path.size(); ++k) {
                float nx = a.path[k].x + 0.5f, ny = a.path[k].y + 0.5f;
                clippedLine(c, px, py, nx, ny);
                px = nx; py = ny;
            }
        }
    }

    if (!ed.selection.empty()) {                       // selected wall block
        const CellRect& s = ed.selection;
        float x0 = (float)s.x0, y0 = (float)s.y0, x1 = s.x1 + 1.0f, y1 = s.y1 + 1.0f;
        glColor3f(0.10f, 0.45f, 1.0f);
        clippedLine(c, x0, y0, x1, y0); clippedLine(c, x1, y0, x1, y1);
        clippedLine(c, x1, y1, x0, y1); clippedLine(c, x0, y1, x0, y0);
    }

    // People: small diamonds (polygons) at the interpolated position; lost = "x" (lines).
    const int tick = agents.tick();
    for (const Agent& a : agents.all()) {
        if (a.state == AgentState::Lost) {
            glColor3f(0.05f, 0.05f, 0.05f);
            clippedLine(c, a.cx + 0.15f, a.cy + 0.15f, a.cx + 0.85f, a.cy + 0.85f);
            clippedLine(c, a.cx + 0.15f, a.cy + 0.85f, a.cx + 0.85f, a.cy + 0.15f);
            continue;
        }
        if (a.state == AgentState::Escaped && !(a.endTick == tick && sim.alpha < 1.0f)) continue;
        float fx = a.prevX + sim.alpha * (a.cx - a.prevX) + 0.5f;
        float fy = a.prevY + sim.alpha * (a.cy - a.prevY) + 0.5f;
        float r = 0.45f;
        if (a.id == highlightId)                      { glColor3f(1.0f, 0.85f, 0.0f); r = 0.7f; }
        else if (a.state == AgentState::Trapped)      glColor3f(0.85f, 0.08f, 0.10f);
        else if (a.state == AgentState::Moving && a.waiting) glColor3f(0.98f, 0.70f, 0.10f);
        else                                          glColor3f(0.15f, 0.45f, 0.95f);
        clippedPolygon(c, {{fx, fy - r}, {fx + r, fy}, {fx, fy + r}, {fx - r, fy}});
    }

    // Border of the clip region (the viewport's inner rectangle).
    glColor3f(0.55f, 0.58f, 0.66f);
    glBegin(GL_LINE_LOOP);
    glVertex2f(L.inner.xmin, L.inner.ymin); glVertex2f(L.inner.xmax - 1, L.inner.ymin);
    glVertex2f(L.inner.xmax - 1, L.inner.ymax - 1); glVertex2f(L.inner.xmin, L.inner.ymax - 1);
    glEnd();

    char buf[96];
    std::snprintf(buf, sizeof buf, "MINIMAP x%.1f  wheel/drag/Home", m.zoom);
    glColor3f(0.85f, 0.87f, 0.92f);                    // colour BEFORE glRasterPos
    label((float)PAD, L.h - 12.0f, buf);
}
