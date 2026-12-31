// =============================================================================
// minimap.h  -  Overview map drawn in its OWN VIEWPORT (top-right corner).
// LAYER: RENDERING (drawMinimap) + pure view maths (everything else).
//
// Classic 2D viewing pipeline, done by hand:
//   world (cell units)  --clip to WINDOW-->  --window-to-viewport Mat3-->  pixels
//   * WINDOW   = the part of the building currently shown (pan = its centre,
//                zoom = 1 / its size), a ClipRect in cell units.
//   * VIEWPORT = the minimap's inner rectangle in pixels.
//   * Lines are clipped with Cohen-Sutherland, polygons with
//     Sutherland-Hodgman, BEFORE mapping, so nothing outside the window is
//     ever sent to OpenGL (no glScissor needed).
// =============================================================================
#pragma once

#include "agents.h"
#include "grid.h"
#include "raster.h"
#include "render2d.h"
#include "transform.h"

struct MinimapState {
    bool  visible2D = false;     // [M] toggles the flag of the CURRENT view
    bool  visible3D = true;
    float cx = GRID_W / 2.0f;    // window centre (cell units) = pan
    float cy = GRID_H / 2.0f;
    float zoom = 1.0f;           // 1 = whole building, up to 6
    bool  dragging = false;
    int   lastMx = 0, lastMy = 0;
    void  reset() { cx = GRID_W / 2.0f; cy = GRID_H / 2.0f; zoom = 1.0f; }
    bool  visible(bool view3D) const { return view3D ? visible3D : visible2D; }
};

// Where the minimap sits in the window (GL pixel coords, origin bottom-left).
struct MinimapLayout {
    int x = 0, y = 0, w = 1, h = 1;   // whole minimap viewport (frame + label)
    ClipRect inner;                   // map area, in viewport-local pixels
};

constexpr float MINIMAP_MIN_ZOOM = 1.0f;
constexpr float MINIMAP_MAX_ZOOM = 6.0f;

MinimapLayout minimapLayout(int winW, int winH, bool view3D);
ClipRect      minimapWindow(const MinimapState& m);                // world rect shown
Mat3          minimapMatrix(const MinimapState& m, const MinimapLayout& L);   // world -> local px

// GLUT mouse (origin top-left) -> viewport-local pixels; false if outside.
bool minimapHit(const MinimapLayout& L, int winH, int mx, int my, float& lx, float& ly);

// Zoom by `factor` keeping the world point under local pixel (lx, ly) fixed.
void minimapZoomAt(MinimapState& m, const MinimapLayout& L, float lx, float ly, float factor);
// Pan by a mouse drag of (dxPx, dyPx) screen pixels.
void minimapPan(MinimapState& m, const MinimapLayout& L, int dxPx, int dyPx);

// Draws the minimap into its own viewport. highlightId = followed person (-1 none).
void drawMinimap(const Grid& g, const AgentSystem& agents, const MinimapState& m,
                 const MinimapLayout& L, const EditorState& ed, const SimDisplay& sim,
                 int highlightId);
