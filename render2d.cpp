// =============================================================================
// render2d.cpp  -  Top-down 2D renderer (OpenGL fixed-function + GLUT text).
//
// Every shape is scan-converted by OUR algorithms in raster.cpp and the
// resulting pixels are plotted with GL_POINTS. OpenGL is used only to put
// those points on screen, apply transforms, and cache them in display lists.
// =============================================================================
#include <GL/freeglut.h>   // on Windows this also pulls in <windows.h> safely

#include "render2d.h"
#include "raster.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

const char* toolName(Tool t) {
    switch (t) {
        case Tool::Wall:   return "WALL";
        case Tool::Exit:   return "EXIT";
        case Tool::Person: return "PERSON";
        case Tool::Fire:   return "FIRE";
        case Tool::Eraser: return "ERASER";
        case Tool::Fill:   return "FILL ROOM";
        case Tool::Select: return "SELECT BLOCK";
    }
    return "?";
}

// ---------------------------------------------------------------------------
// Shared colour helpers
// ---------------------------------------------------------------------------
void roomColour(int room, float rgb[3]) {
    static const float PAL[8][3] = {
        {0.98f, 0.80f, 0.80f}, {0.80f, 0.90f, 0.99f}, {0.82f, 0.95f, 0.80f}, {0.99f, 0.93f, 0.74f},
        {0.90f, 0.82f, 0.98f}, {0.78f, 0.95f, 0.93f}, {0.99f, 0.86f, 0.72f}, {0.88f, 0.88f, 0.80f}};
    int i = (room - 1) % 8;
    if (i < 0) i = 0;
    rgb[0] = PAL[i][0]; rgb[1] = PAL[i][1]; rgb[2] = PAL[i][2];
}

void heatColour(float t, float rgb[3]) {
    static const float KEY[5][3] = {{0.0f, 0.2f, 1.0f},    // blue   (little waiting)
                                    {0.0f, 0.9f, 1.0f},    // cyan
                                    {0.1f, 0.9f, 0.1f},    // green
                                    {1.0f, 0.9f, 0.0f},    // yellow
                                    {1.0f, 0.0f, 0.0f}};   // red    (worst jam)
    t = std::min(1.0f, std::max(0.0f, t));
    float f = t * 4.0f;
    int   k = std::min(3, (int)f);
    float u = f - k;                                       // 0..1 inside segment k
    for (int c = 0; c < 3; ++c) rgb[c] = KEY[k][c] + u * (KEY[k + 1][c] - KEY[k][c]);   // lerp
}

float heatmapScaleMax(const AgentSystem& agents) {
    return (float)std::max(10, agents.maxWaitTicks());
}

namespace {

// ---------------------------------------------------------------------------
// Colour palette (RGB, 0..1)
// ---------------------------------------------------------------------------
struct Color { float r, g, b; };
const Color COL_LETTERBOX   {0.07f, 0.07f, 0.09f};
const Color COL_FLOOR       {0.93f, 0.91f, 0.86f};
const Color COL_GRIDLINE    {0.80f, 0.78f, 0.73f};
const Color COL_WALL        {0.34f, 0.35f, 0.38f};
const Color COL_WALL_EDGE   {0.22f, 0.23f, 0.25f};
const Color COL_EXIT        {0.10f, 0.62f, 0.28f};
const Color COL_EXIT_ARROW  {1.00f, 1.00f, 1.00f};
const Color COL_FIRE_BASE   {0.55f, 0.10f, 0.05f};
const Color COL_FLAME_OUTER {1.00f, 0.45f, 0.00f};
const Color COL_FLAME_INNER {1.00f, 0.88f, 0.20f};
const Color COL_PERSON      {0.15f, 0.45f, 0.95f};
const Color COL_PERSON_EDGE {0.03f, 0.12f, 0.35f};
const Color COL_WAITING     {0.98f, 0.70f, 0.10f};
const Color COL_TRAPPED     {0.85f, 0.08f, 0.10f};
const Color COL_ESCAPED     {0.20f, 0.85f, 0.35f};
const Color COL_LOST        {0.08f, 0.08f, 0.08f};   // plain near-black marker, no effects
const Color COL_SMOKE       {0.30f, 0.30f, 0.34f};
const Color COL_MODE_EDIT   {0.93f, 0.93f, 0.93f};
const Color COL_MODE_RUN    {0.45f, 0.95f, 0.50f};
const Color COL_MODE_PAUSE  {1.00f, 0.80f, 0.30f};
const Color COL_MODE_DONE   {0.45f, 0.80f, 1.00f};

// Path colours: one per person (id % 8), so overlapping paths stay readable.
const Color PATH_PALETTE[8] = {
    {0.90f, 0.10f, 0.45f}, {0.10f, 0.55f, 0.90f}, {0.95f, 0.50f, 0.05f}, {0.45f, 0.20f, 0.80f},
    {0.05f, 0.65f, 0.55f}, {0.75f, 0.60f, 0.00f}, {0.85f, 0.25f, 0.15f}, {0.35f, 0.45f, 0.15f}};
const Color COL_ERASER      {0.90f, 0.15f, 0.55f};
const Color COL_HUD_BG      {0.12f, 0.13f, 0.16f};
const Color COL_HUD_LINE    {0.30f, 0.32f, 0.38f};
const Color COL_TEXT        {0.93f, 0.93f, 0.93f};
const Color COL_TEXT_OK     {0.50f, 0.90f, 0.55f};
const Color COL_TEXT_ERR    {1.00f, 0.42f, 0.38f};
const Color COL_TEXT_HELP   {0.62f, 0.66f, 0.74f};

void setColor(const Color& c) { glColor3f(c.r, c.g, c.b); }

Color toolColor(Tool t) {
    switch (t) {
        case Tool::Wall:   return COL_WALL;
        case Tool::Exit:   return COL_EXIT;
        case Tool::Person: return COL_PERSON;
        case Tool::Fire:   return COL_FLAME_OUTER;
        case Tool::Eraser: return COL_ERASER;
        case Tool::Fill:   return {0.55f, 0.25f, 0.75f};
        case Tool::Select: return {0.10f, 0.45f, 1.00f};
    }
    return COL_TEXT;
}

// ---------------------------------------------------------------------------
// CG CONCEPT: point plotting.
// Each Pixel (integer) is drawn at its CENTRE (x+0.5, y+0.5) so that it lands
// exactly on one logical pixel under the orthographic projection.
// ---------------------------------------------------------------------------
void plotPixels(const PixelList& px) {
    glBegin(GL_POINTS);
    for (const Pixel& p : px) glVertex2f(p.x + 0.5f, p.y + 0.5f);
    glEnd();
}

// Polygon helper: axis-aligned rectangle as 4 corner vertices.
std::vector<Pixel> rectPoly(int x0, int y0, int x1, int y1) {
    return {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
}

// ---------------------------------------------------------------------------
// CG CONCEPT: DISPLAY LISTS.
// Each shape is rasterised ONCE in its own local coordinates and compiled into
// a display list stored by the driver. Every frame we only position it with a
// modelling transform (glTranslatef / glRotatef) and call glCallList. This is
// "instancing": 1200 wall cells reuse one wall list.
// ---------------------------------------------------------------------------
struct DisplayLists {
    // personDisc / personRing hold only geometry (no colour) so the same
    // list can be drawn in a different colour for each person state.
    GLuint wall = 0, exitBase = 0, exitArrow = 0, fire = 0, personDisc = 0,
           personRing = 0, gridLines = 0, hudBg = 0, cellSquare = 0, lostMarker = 0;
    bool   ready = false;
} gLists;

void buildDisplayLists() {
    GLuint base = glGenLists(10);
    gLists.wall      = base + 0;
    gLists.exitBase  = base + 1;
    gLists.exitArrow = base + 2;
    gLists.fire      = base + 3;
    gLists.personDisc = base + 4;
    gLists.personRing = base + 5;
    gLists.gridLines  = base + 6;
    gLists.hudBg      = base + 7;
    gLists.cellSquare = base + 8;
    gLists.lostMarker = base + 9;

    // CELL SQUARE: geometry only (colour/alpha set by the caller) - used for
    // the semi-transparent smoke overlay.
    {
        PixelList fill;
        scanlineFill(rectPoly(0, 0, CELL_PX, CELL_PX), fill);
        glNewList(gLists.cellSquare, GL_COMPILE);
        plotPixels(fill);
        glEndList();
    }
    // LOST MARKER: a plain "x" of two Bresenham lines, centred on the origin.
    // Deliberately simple: no fill, no animation, no colour effects.
    {
        PixelList x;
        bresenhamLine(-5, -5, 5, 5, x);
        bresenhamLine(-5, 5, 5, -5, x);
        bresenhamLine(-4, -5, 5, 4, x);       // second pixel row: 2 px thick
        bresenhamLine(-4, 5, 5, -4, x);
        glNewList(gLists.lostMarker, GL_COMPILE);
        setColor(COL_LOST); plotPixels(x);
        glEndList();
    }

    // WALL: scan-line filled square + Bresenham outline (local cell coords 0..16)
    {
        PixelList fill, edge;
        scanlineFill(rectPoly(0, 0, CELL_PX, CELL_PX), fill);
        rectOutline(0, 0, CELL_PX - 1, CELL_PX - 1, edge);
        glNewList(gLists.wall, GL_COMPILE);
        setColor(COL_WALL);      plotPixels(fill);
        setColor(COL_WALL_EDGE); plotPixels(edge);
        glEndList();
    }
    // EXIT background: green scan-line filled square
    {
        PixelList fill;
        scanlineFill(rectPoly(0, 0, CELL_PX, CELL_PX), fill);
        glNewList(gLists.exitBase, GL_COMPILE);
        setColor(COL_EXIT); plotPixels(fill);
        glEndList();
    }
    // EXIT arrow: CONCAVE 7-vertex polygon, centred on the origin, pointing +x.
    // It is rotated at draw time to point out of the building.
    {
        std::vector<Pixel> arrow = {{-6, -2}, {1, -2}, {1, -6}, {7, 0},
                                    {1, 6},   {1, 2},  {-6, 2}};
        PixelList fill;
        scanlineFill(arrow, fill);
        glNewList(gLists.exitArrow, GL_COMPILE);
        setColor(COL_EXIT_ARROW); plotPixels(fill);
        glEndList();
    }
    // FIRE: dark base + concave flame polygon (outer) + inner flame.
    // The outer flame has a notched crown -> tests the even-odd rule on a
    // concave polygon (scan lines cross 4 edges there).
    {
        PixelList base, outer, inner;
        scanlineFill(rectPoly(0, 0, CELL_PX, CELL_PX), base);
        std::vector<Pixel> flameOuter = {{8, 1}, {10, 6}, {13, 3}, {14, 11}, {11, 15},
                                         {5, 15}, {2, 11}, {3, 3}, {6, 6}};
        std::vector<Pixel> flameInner = {{8, 6}, {11, 11}, {10, 14}, {6, 14}, {5, 11}};
        scanlineFill(flameOuter, outer);
        scanlineFill(flameInner, inner);
        glNewList(gLists.fire, GL_COMPILE);
        setColor(COL_FIRE_BASE);   plotPixels(base);
        setColor(COL_FLAME_OUTER); plotPixels(outer);
        setColor(COL_FLAME_INNER); plotPixels(inner);
        glEndList();
    }
    // PERSON: midpoint filled disc + midpoint circle outline, centred on origin.
    // Geometry only: the caller sets the colour (it depends on the state).
    {
        PixelList disc, ring;
        midpointFilledCircle(0, 0, 5, disc);
        midpointCircle(0, 0, 5, ring);
        glNewList(gLists.personDisc, GL_COMPILE);
        plotPixels(disc);
        glEndList();
        glNewList(gLists.personRing, GL_COMPILE);
        plotPixels(ring);
        glEndList();
    }
    // GRID LINES: Bresenham lines on every cell boundary.
    {
        PixelList lines;
        for (int k = 0; k <= GRID_W; ++k) {
            int x = std::min(k * CELL_PX, GRID_PX_W - 1);
            bresenhamLine(x, 0, x, GRID_PX_H - 1, lines);
        }
        for (int k = 0; k <= GRID_H; ++k) {
            int y = std::min(k * CELL_PX, GRID_PX_H - 1);
            bresenhamLine(0, y, GRID_PX_W - 1, y, lines);
        }
        glNewList(gLists.gridLines, GL_COMPILE);
        setColor(COL_GRIDLINE); plotPixels(lines);
        glEndList();
    }
    // HUD background strip below the grid.
    {
        PixelList fill, sep;
        scanlineFill(rectPoly(0, GRID_PX_H, WORLD_W, WORLD_H), fill);
        bresenhamLine(0, GRID_PX_H, WORLD_W - 1, GRID_PX_H, sep);
        glNewList(gLists.hudBg, GL_COMPILE);
        setColor(COL_HUD_BG);   plotPixels(fill);
        setColor(COL_HUD_LINE); plotPixels(sep);
        glEndList();
    }
    gLists.ready = true;
}

// Angle (degrees) that makes the exit arrow point to the nearest outside wall.
// World y points DOWN, so +90 degrees turns +x towards screen-down.
float exitArrowAngle(const Grid& g, int x, int y) {
    int dLeft = x, dRight = g.width() - 1 - x, dTop = y, dBottom = g.height() - 1 - y;
    int m = std::min(std::min(dLeft, dRight), std::min(dTop, dBottom));
    if (m == dRight)  return 0.0f;
    if (m == dBottom) return 90.0f;
    if (m == dLeft)   return 180.0f;
    return 270.0f;                                   // top
}

// ---------------------------------------------------------------------------
// Drawing passes
// ---------------------------------------------------------------------------
void drawCells(const Grid& g) {
    for (int y = 0; y < g.height(); ++y) {
        for (int x = 0; x < g.width(); ++x) {
            CellType t = g.get(x, y);
            if (t == CellType::Empty) continue;      // floor = cleared background

            // CG CONCEPT: MODELLING TRANSFORM - translate the shape from its
            // local cell coordinates to its position in the world.
            // glPushMatrix/glPopMatrix save and restore the modelview matrix.
            glPushMatrix();
            glTranslatef((float)(x * CELL_PX), (float)(y * CELL_PX), 0.0f);
            switch (t) {
                case CellType::Wall: glCallList(gLists.wall); break;
                case CellType::Fire: glCallList(gLists.fire); break;
                case CellType::Exit:
                    glCallList(gLists.exitBase);
                    // CG CONCEPT: COMPOSITE TRANSFORM - translate to the cell
                    // centre, THEN rotate about it (rotation about a pivot).
                    glTranslatef(CELL_PX / 2.0f, CELL_PX / 2.0f, 0.0f);
                    glRotatef(exitArrowAngle(g, x, y), 0.0f, 0.0f, 1.0f);
                    glCallList(gLists.exitArrow);
                    break;
                default: break;
            }
            glPopMatrix();
        }
    }
}

// Draws one person (disc + outline) centred at world position (wx, wy).
void drawPersonAt(float wx, float wy, const Color& fill) {
    glPushMatrix();
    glTranslatef(wx, wy, 0.0f);
    setColor(fill);            glCallList(gLists.personDisc);
    setColor(COL_PERSON_EDGE); glCallList(gLists.personRing);
    glPopMatrix();
}

Color stateColor(const Agent& a) {
    switch (a.state) {
        case AgentState::Moving:  return a.waiting ? COL_WAITING : COL_PERSON;
        case AgentState::Trapped: return COL_TRAPPED;
        case AgentState::Escaped: return COL_ESCAPED;
        default:                  return COL_PERSON;
    }
}

// CG CONCEPT: ALPHA BLENDING. Smoke is drawn as a grey square per cell whose
// alpha = density. With glBlendFunc(SRC_ALPHA, ONE_MINUS_SRC_ALPHA) the result
// is  colour = alpha * smoke + (1 - alpha) * whatever was drawn before,
// so thin smoke tints the floor and dense smoke almost hides it.
void drawSmoke(const Grid& g) {
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    for (int y = 0; y < g.height(); ++y) {
        for (int x = 0; x < g.width(); ++x) {
            CellType t = g.get(x, y);
            if (t == CellType::Wall || t == CellType::Fire) continue;   // keep fire visible
            float s = g.smoke(x, y);
            if (s < 0.02f) continue;
            glColor4f(COL_SMOKE.r, COL_SMOKE.g, COL_SMOKE.b, 0.8f * s);
            glPushMatrix();
            glTranslatef((float)(x * CELL_PX), (float)(y * CELL_PX), 0.0f);
            glCallList(gLists.cellSquare);
            glPopMatrix();
        }
    }
    glDisable(GL_BLEND);
}

// Room colours: an opaque pastel square under every coloured floor cell.
void drawRooms(const Grid& g) {
    float rgb[3];
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x) {
            int r = g.room(x, y);
            if (r == 0 || g.get(x, y) != CellType::Empty) continue;
            roomColour(r, rgb);
            glColor3f(rgb[0], rgb[1], rgb[2]);
            glPushMatrix();
            glTranslatef((float)(x * CELL_PX), (float)(y * CELL_PX), 0.0f);
            glCallList(gLists.cellSquare);
            glPopMatrix();
        }
}

// CG CONCEPT: HEATMAP = scalar field -> colour map, blended over the floor.
// Value per cell = ticks people spent waiting there (congestion).
void drawHeatmap(const AgentSystem& agents) {
    float maxV = heatmapScaleMax(agents), rgb[3];
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    for (int y = 0; y < GRID_H; ++y)
        for (int x = 0; x < GRID_W; ++x) {
            int w = agents.waitTicksAt(x, y);
            if (w <= 0) continue;
            heatColour(w / maxV, rgb);
            glColor4f(rgb[0], rgb[1], rgb[2], 0.65f);
            glPushMatrix();
            glTranslatef((float)(x * CELL_PX), (float)(y * CELL_PX), 0.0f);
            glCallList(gLists.cellSquare);
            glPopMatrix();
        }
    glDisable(GL_BLEND);
}

// Legend: a gradient bar made of one Bresenham vertical line per pixel column.
void drawHeatLegend(int x, int y, int w, int h) {
    float rgb[3];
    for (int i = 0; i < w; ++i) {
        PixelList col;
        bresenhamLine(x + i, y, x + i, y + h - 1, col);
        heatColour(i / (float)(w - 1), rgb);
        glColor3f(rgb[0], rgb[1], rgb[2]);
        plotPixels(col);
    }
    PixelList frame;
    rectOutline(x - 1, y - 1, x + w, y + h, frame);
    setColor(COL_TEXT_HELP);
    plotPixels(frame);
}

// Selection: a DASHED rectangle - Bresenham outline, keeping only pixels whose
// position falls in the "on" half of a 4-pixel pattern.
void dashedRect(int x0, int y0, int x1, int y1, PixelList& out) {
    PixelList px;
    rectOutline(x0, y0, x1, y1, px);
    for (const Pixel& p : px)
        if (((p.x + p.y) / 4) % 2 == 0) out.push_back(p);
}

void drawSelection(const EditorState& ed) {
    if (ed.selection.empty()) return;
    const CellRect& s = ed.selection;
    int x0 = s.x0 * CELL_PX, y0 = s.y0 * CELL_PX;
    int x1 = (s.x1 + 1) * CELL_PX - 1, y1 = (s.y1 + 1) * CELL_PX - 1;
    PixelList on, off;
    rectOutline(x0, y0, x1, y1, off);
    rectOutline(x0 + 1, y0 + 1, x1 - 1, y1 - 1, off);
    dashedRect(x0, y0, x1, y1, on);
    dashedRect(x0 + 1, y0 + 1, x1 - 1, y1 - 1, on);
    setColor({1.0f, 1.0f, 1.0f}); plotPixels(off);       // white under the dashes
    setColor({0.10f, 0.45f, 1.0f}); plotPixels(on);       // "marching ants" look
}

void drawPeople(const AgentSystem& agents, float alpha) {
    const int tick = agents.tick();
    for (const Agent& a : agents.all()) {
        // Lost: a simple static marker at the cell, nothing else.
        if (a.state == AgentState::Lost) {
            glPushMatrix();
            glTranslatef(a.cx * CELL_PX + CELL_PX / 2.0f, a.cy * CELL_PX + CELL_PX / 2.0f, 0.0f);
            glCallList(gLists.lostMarker);
            glPopMatrix();
            continue;
        }
        // Escaped people vanish, except during the tick in which they step
        // onto the exit (so you can see them walk out).
        if (a.state == AgentState::Escaped && !(a.endTick == tick && alpha < 1.0f)) continue;

        // CG CONCEPT: LINEAR INTERPOLATION between two simulation states.
        // P(alpha) = P_prev + alpha * (P_cur - P_prev), alpha in [0,1].
        // The simulation moves in whole cells per tick; the screen shows the
        // in-between positions, so motion looks continuous at any frame rate.
        float fx = a.prevX + alpha * (a.cx - a.prevX) + 0.5f;   // +0.5 = cell centre
        float fy = a.prevY + alpha * (a.cy - a.prevY) + 0.5f;
        drawPersonAt(fx * CELL_PX, fy * CELL_PX, stateColor(a));
    }
}

// Planned paths: a polyline of Bresenham segments through the cell centres
// of the remaining path, with a midpoint-circle marker on the target exit.
void drawPaths(const AgentSystem& agents) {
    for (const Agent& a : agents.all()) {
        if (a.state != AgentState::Moving) continue;
        if (a.pathIndex >= a.path.size()) continue;
        PixelList px;
        int x0 = a.cx * CELL_PX + CELL_PX / 2, y0 = a.cy * CELL_PX + CELL_PX / 2;
        for (size_t k = a.pathIndex; k < a.path.size(); ++k) {
            int x1 = a.path[k].x * CELL_PX + CELL_PX / 2;
            int y1 = a.path[k].y * CELL_PX + CELL_PX / 2;
            bresenhamLine(x0, y0, x1, y1, px);
            x0 = x1; y0 = y1;
        }
        midpointCircle(x0, y0, 4, px);
        setColor(PATH_PALETTE[a.id % 8]);
        plotPixels(px);
    }
}

// Hover highlight: two nested Bresenham rectangles in the tool's colour.
void drawHover(const EditorState& ed) {
    if (ed.hoverX < 0 || ed.hoverY < 0) return;
    int x0 = ed.hoverX * CELL_PX, y0 = ed.hoverY * CELL_PX;
    PixelList px;
    rectOutline(x0, y0, x0 + CELL_PX - 1, y0 + CELL_PX - 1, px);
    rectOutline(x0 + 1, y0 + 1, x0 + CELL_PX - 2, y0 + CELL_PX - 2, px);
    setColor(toolColor(ed.tool));
    plotPixels(px);
}

// Bitmap text. NOTE: glColor must be set BEFORE glRasterPos, because the
// raster position latches the current colour. Returns the text width in
// screen pixels (bitmap fonts are not scaled by the projection).
int drawText(float x, float y, const std::string& s, const Color& c) {
    setColor(c);
    glRasterPos2f(x, y);
    for (char ch : s) glutBitmapCharacter(GLUT_BITMAP_HELVETICA_12, ch);
    return glutBitmapLength(GLUT_BITMAP_HELVETICA_12,
                            reinterpret_cast<const unsigned char*>(s.c_str()));
}

Color modeColor(const std::string& m) {
    if (m == "RUNNING")  return COL_MODE_RUN;
    if (m == "PAUSED")   return COL_MODE_PAUSE;
    if (m == "FINISHED") return COL_MODE_DONE;
    return COL_MODE_EDIT;
}

std::string speedText(float s) {
    char buf[16];
    if (s < 1.0f) std::snprintf(buf, sizeof buf, "x%.2g", s);
    else          std::snprintf(buf, sizeof buf, "x%d", (int)s);
    return buf;
}

// Small icon of the current tool, drawn at world position (x, y).
void drawToolIcon(Tool t, int x, int y, int iconRoom) {
    glPushMatrix();
    glTranslatef((float)x, (float)y, 0.0f);
    switch (t) {
        case Tool::Wall:  glCallList(gLists.wall); break;
        case Tool::Fire:  glCallList(gLists.fire); break;
        case Tool::Exit:
            glCallList(gLists.exitBase);
            glTranslatef(CELL_PX / 2.0f, CELL_PX / 2.0f, 0.0f);
            glCallList(gLists.exitArrow);
            break;
        case Tool::Person:
            drawPersonAt(CELL_PX / 2.0f, CELL_PX / 2.0f, COL_PERSON);
            break;
        case Tool::Fill: {                       // paint bucket: filled room colour + drop
            PixelList bg, drop, edge;
            scanlineFill(rectPoly(0, 0, CELL_PX, CELL_PX), bg);
            rectOutline(0, 0, CELL_PX - 1, CELL_PX - 1, edge);
            midpointFilledCircle(CELL_PX / 2, CELL_PX / 2, 4, drop);
            float rgb[3];
            roomColour(iconRoom > 0 ? iconRoom : 1, rgb);
            if (iconRoom == 0) setColor(COL_FLOOR); else glColor3f(rgb[0], rgb[1], rgb[2]);
            plotPixels(bg);
            setColor(toolColor(Tool::Fill)); plotPixels(drop); plotPixels(edge);
            break;
        }
        case Tool::Select: {                     // dashed box
            PixelList bg, d;
            scanlineFill(rectPoly(0, 0, CELL_PX, CELL_PX), bg);
            dashedRect(1, 1, CELL_PX - 2, CELL_PX - 2, d);
            setColor(COL_FLOOR); plotPixels(bg);
            setColor(toolColor(Tool::Select)); plotPixels(d);
            break;
        }
        case Tool::Eraser: {
            PixelList bg, cross;
            scanlineFill(rectPoly(0, 0, CELL_PX, CELL_PX), bg);
            bresenhamLine(2, 2, CELL_PX - 3, CELL_PX - 3, cross);   // octant test: "\"
            bresenhamLine(2, CELL_PX - 3, CELL_PX - 3, 2, cross);   // "/" drawn upwards
            setColor(COL_FLOOR);  plotPixels(bg);
            setColor(COL_ERASER); plotPixels(cross);
            break;
        }
    }
    glPopMatrix();
}

void drawHud(const Grid& g, const AgentSystem& agents, const View2D& v,
             const EditorState& ed, const SimDisplay& sim) {
    glCallList(gLists.hudBg);
    drawToolIcon(ed.tool, 8, GRID_PX_H + 4, ed.roomColour);

    // Line 1: editor / map information
    std::string toolInfo;
    if (ed.tool == Tool::Fill)
        toolInfo = ed.roomColour == 0 ? " (clear colour)" : " (colour " + std::to_string(ed.roomColour) + ")";
    if (ed.tool == Tool::Select && !ed.selection.empty())
        toolInfo = " (" + std::to_string(ed.selection.width()) + "x" +
                   std::to_string(ed.selection.height()) + ")";
    std::string line1 = std::string("Tool: ") + toolName(ed.tool) + toolInfo +
        "     Walls " + std::to_string(g.count(CellType::Wall)) +
        "   Exits " + std::to_string(g.count(CellType::Exit)) +
        "   Fire " + std::to_string(g.count(CellType::Fire)) +
        "   People " + std::to_string(agents.count()) +
        "     Grid " + (v.showGrid ? "on" : "off") +
        "     File: " + ed.mapFile +
        (sim.haveLayoutA ? "     Layout A stored" : "");
    drawText(32.0f, GRID_PX_H + 16.0f, line1, COL_TEXT);

    // Line 2: people statistics. The text position is in WORLD units but
    // the returned width is in SCREEN pixels, so convert with the scale.
    SimStats st = agents.stats();
    float scale = (float)v.vpW / WORLD_W;
    std::string mode = std::string("Mode: ") + sim.mode;
    int w = drawText(8.0f, GRID_PX_H + 33.0f, mode, modeColor(sim.mode));
    char buf[220];
    std::snprintf(buf, sizeof buf,
                  "     Tick %d (%.1f s)    Escaped %d    Remaining %d    Moving %d (waiting %d)"
                  "    Trapped %d    Lost %d",
                  st.tick, st.tick / sim.ticksPerSecond, st.escaped, st.remaining,
                  st.moving, st.waiting, st.trapped, st.lost);
    drawText(8.0f + w / scale, GRID_PX_H + 33.0f, buf, COL_TEXT);

    // Line 3: hazards and view settings
    int smoky = 0;
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x)
            if (g.smoke(x, y) >= 0.1f) ++smoky;
    std::snprintf(buf, sizeof buf,
                  "Fire cells %d    Spread %.1f%%/tick    Smoky cells %d    Speed %s"
                  "    Paths %s    Smoke view %s",
                  g.count(CellType::Fire), sim.fireSpread * 100.0f, smoky,
                  speedText(sim.speed).c_str(), sim.showPaths ? "on" : "off",
                  sim.showSmoke ? "on" : "off");
    drawText(8.0f, GRID_PX_H + 50.0f, buf, COL_TEXT);

    // Line 4: last status message
    drawText(8.0f, GRID_PX_H + 67.0f, ed.status,
             ed.statusIsError ? COL_TEXT_ERR : COL_TEXT_OK);

    // Lines 5-6: key help
    drawText(8.0f, GRID_PX_H + 84.0f,
             "EDIT: [W]all e[X]it [P]erson [F]ire [E]raser fill-room[B] selec[T] (1-7) | "
             "[S]ave [L]oad [N]ew [R] sample [G]rid | Right-click: menu | [Tab] 3D",
             COL_TEXT_HELP);
    drawText(8.0f, GRID_PX_H + 100.0f,
             "SIM: [Space] start/pause [.] step [Z] reset [+]/[-] speed '[' ']' fire spread "
             "[V] paths [K] smoke [H] heatmap [M] minimap | Esc quit",
             COL_TEXT_HELP);

    // Line 7: heatmap legend (when on) + block transform / compare keys
    float tx = 8.0f;
    if (sim.showHeatmap) {
        int w0 = drawText(tx, GRID_PX_H + 116.0f, "Waiting:", COL_TEXT);
        int bx = (int)(tx + w0 / scale + 4);
        drawHeatLegend(bx, GRID_PX_H + 107, 80, 10);
        char lg[48];
        std::snprintf(lg, sizeof lg, "0 .. %d+ ticks", (int)heatmapScaleMax(agents));
        int w1 = drawText(bx + 86.0f, GRID_PX_H + 116.0f, lg, COL_TEXT);
        tx = bx + 86.0f + w1 / scale + 14.0f;
    }
    drawText(tx, GRID_PX_H + 116.0f,
             sim.showHeatmap
                 ? "BLOCK: arrows [O] [Y] [J] [U] (Shift=reverse) | [A] store A  [D] compare"
                 : "BLOCK: arrows move [O] rotate [Y] mirror [J] shear [U] scale x2 (Shift = reverse) | "
                   "[A] store layout A  [D] compare A vs current",
             COL_TEXT_HELP);
}

// Results of the A/B comparison: translucent panel over the floor plan.
void drawComparePanel(const CompareResult& r) {
    const float x0 = 90, y0 = 110, x1 = GRID_PX_W - 90, y1 = 370;
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glColor4f(0.06f, 0.07f, 0.10f, 0.92f);
    glBegin(GL_QUADS);                       // panel background (alpha-blended quad)
    glVertex2f(x0, y0); glVertex2f(x1, y0); glVertex2f(x1, y1); glVertex2f(x0, y1);
    glEnd();
    glDisable(GL_BLEND);
    PixelList frame;
    rectOutline((int)x0, (int)y0, (int)x1 - 1, (int)y1 - 1, frame);
    setColor(COL_MODE_DONE); plotPixels(frame);

    char buf[160];
    float y = y0 + 24;
    std::snprintf(buf, sizeof buf, "LAYOUT COMPARISON  -  %d runs per layout (seeds differ per run, same for A and B)", r.runs);
    drawText(x0 + 14, y, buf, COL_MODE_DONE); y += 22;
    std::snprintf(buf, sizeof buf, "People: %d (same start cells in both)    Skipped people: %d    Skipped fire cells: %d",
                  r.people, r.skippedPeople, r.skippedFires);
    drawText(x0 + 14, y, buf, COL_TEXT); y += 26;
    drawText(x0 + 14, y, "Layout", COL_TEXT_HELP);
    drawText(x0 + 90, y, "Avg evac time", COL_TEXT_HELP);
    drawText(x0 + 200, y, "Avg escaped", COL_TEXT_HELP);
    drawText(x0 + 290, y, "Avg trapped", COL_TEXT_HELP);
    drawText(x0 + 380, y, "Avg lost", COL_TEXT_HELP);
    y += 20;
    for (const LayoutSummary* s : {&r.a, &r.b}) {
        drawText(x0 + 14, y, s->name == "A" ? "A (stored)" : "B (current)", COL_TEXT);
        std::snprintf(buf, sizeof buf, "%.1f s", s->avgEvacSec);   drawText(x0 + 90, y, buf, COL_TEXT);
        std::snprintf(buf, sizeof buf, "%.1f", s->avgEscaped);     drawText(x0 + 200, y, buf, COL_TEXT);
        std::snprintf(buf, sizeof buf, "%.1f", s->avgTrapped);     drawText(x0 + 290, y, buf, COL_TEXT);
        std::snprintf(buf, sizeof buf, "%.1f", s->avgLost);        drawText(x0 + 380, y, buf, COL_TEXT);
        y += 18;
    }
    y += 10;
    float d = r.b.avgEvacSec - r.a.avgEvacSec;
    std::snprintf(buf, sizeof buf, "B is %.1f s %s than A on average;  escaped %+.1f,  lost %+.1f",
                  std::fabs(d), d <= 0 ? "faster" : "slower",
                  r.b.avgEscaped - r.a.avgEscaped, r.b.avgLost - r.a.avgLost);
    drawText(x0 + 14, y, buf, COL_TEXT_OK); y += 20;
    if (r.a.timeouts + r.b.timeouts > 0) {
        std::snprintf(buf, sizeof buf, "Warning: %d run(s) hit the tick limit", r.a.timeouts + r.b.timeouts);
        drawText(x0 + 14, y, buf, COL_TEXT_ERR); y += 20;
    }
    drawText(x0 + 14, y1 - 14, "Per-run results exported to CSV.   Click anywhere to close.", COL_TEXT_HELP);
}

} // namespace

// ---------------------------------------------------------------------------
// Public: window <-> world mapping (pure arithmetic, no GL)
// ---------------------------------------------------------------------------
void reshape2D(View2D& v, int winW, int winH) {
    v.winW = std::max(1, winW);
    v.winH = std::max(1, winH);
    // Uniform scale = the smaller of the two ratios, so the world never stretches.
    float s = std::min((float)v.winW / WORLD_W, (float)v.winH / WORLD_H);
    v.vpW = std::max(1, (int)std::lround(WORLD_W * s));
    v.vpH = std::max(1, (int)std::lround(WORLD_H * s));
    v.vpX = (v.winW - v.vpW) / 2;    // centre horizontally (pillar-box bars)
    v.vpY = (v.winH - v.vpH) / 2;    // centre vertically   (letter-box bars)
}

bool windowToWorld(const View2D& v, int mx, int my, float& wx, float& wy) {
    // GLUT mouse y is measured from the TOP of the window, glViewport's vpY from
    // the BOTTOM. Top edge of the viewport in mouse coordinates:
    int vpTop = v.winH - (v.vpY + v.vpH);
    // Normalise to 0..1 inside the viewport (use the pixel centre: +0.5).
    float nx = (mx + 0.5f - v.vpX) / (float)v.vpW;
    float ny = (my + 0.5f - vpTop) / (float)v.vpH;
    if (nx < 0.0f || nx >= 1.0f || ny < 0.0f || ny >= 1.0f) return false;
    // Viewport -> world (inverse of the orthographic projection).
    // World y grows downward too, so no flip is needed here.
    wx = nx * WORLD_W;
    wy = ny * WORLD_H;
    return true;
}

bool windowToCell(const View2D& v, int mx, int my, int& cx, int& cy) {
    float wx, wy;
    if (!windowToWorld(v, mx, my, wx, wy)) return false;
    if (wy >= GRID_PX_H) return false;               // clicked on the HUD
    cx = std::min(GRID_W - 1, (int)(wx / CELL_PX));
    cy = std::min(GRID_H - 1, (int)(wy / CELL_PX));
    return true;
}

// ---------------------------------------------------------------------------
// Public: draw one frame
// ---------------------------------------------------------------------------
void drawScene2D(const Grid& g, const AgentSystem& agents,
                 const View2D& v, const EditorState& ed, const SimDisplay& sim) {
    if (!gLists.ready) buildDisplayLists();          // needs a live GL context

    // Fixed-function state for flat 2D drawing (later phases may change these).
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glDisable(GL_BLEND);
    glDisable(GL_POINT_SMOOTH);                      // square points = crisp pixels
    glDisable(GL_CULL_FACE);                         // (state the 3D view may change)
    glDepthMask(GL_TRUE);

    // 1) Clear the whole window to the letter-box colour.
    glViewport(0, 0, v.winW, v.winH);
    glDisable(GL_SCISSOR_TEST);
    glClearColor(COL_LETTERBOX.r, COL_LETTERBOX.g, COL_LETTERBOX.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    // 2) CG CONCEPT: VIEWPORT TRANSFORM - map normalised device coordinates to
    //    the aspect-correct sub-rectangle of the window.
    glViewport(v.vpX, v.vpY, v.vpW, v.vpH);

    //    CG CONCEPT: SCISSOR TEST - glClear ignores the viewport, so we clip the
    //    clear to the viewport rectangle to paint the floor colour only there.
    glEnable(GL_SCISSOR_TEST);
    glScissor(v.vpX, v.vpY, v.vpW, v.vpH);
    glClearColor(COL_FLOOR.r, COL_FLOOR.g, COL_FLOOR.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    glDisable(GL_SCISSOR_TEST);

    // 3) CG CONCEPT: ORTHOGRAPHIC PROJECTION. gluOrtho2D(left, right, bottom, top)
    //    with bottom = WORLD_H and top = 0 flips y, so world y grows downward.
    //    Because the viewport has the same aspect ratio as the world, one world
    //    unit is a square on screen at any window size.
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluOrtho2D(0.0, WORLD_W, WORLD_H, 0.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    // One logical pixel covers `scale` screen pixels; make each point that big
    // (rounded up) so scan-converted shapes have no gaps when the window grows.
    float scale = (float)v.vpW / WORLD_W;
    glPointSize(std::max(1.0f, std::ceil(scale)));

    drawRooms(g);                                    // room colours under everything
    if (v.showGrid) glCallList(gLists.gridLines);
    drawCells(g);
    if (sim.showSmoke) drawSmoke(g);
    if (sim.showPaths) drawPaths(agents);
    if (sim.showHeatmap) drawHeatmap(agents);
    drawPeople(agents, sim.alpha);
    drawSelection(ed);
    drawHover(ed);
    drawHud(g, agents, v, ed, sim);
    if (sim.compare) drawComparePanel(*sim.compare);
}
