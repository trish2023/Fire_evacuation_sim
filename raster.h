// =============================================================================
// raster.h  -  Classic scan-conversion algorithms, written by hand.
//
// These functions are PURE MATH: they compute which integer pixels belong to a
// primitive and append them to a PixelList. They make no OpenGL calls, so they
// can be unit-tested and explained independently. The renderer (render2d.cpp)
// plots the resulting pixels with glBegin(GL_POINTS).
// =============================================================================
#pragma once

#include <functional>
#include <vector>

struct Pixel {
    int x, y;
};
using PixelList = std::vector<Pixel>;

// Real-valued 2D point and axis-aligned clip window (used by the clippers).
struct Vec2 {
    float x, y;
};
struct ClipRect {
    float xmin, ymin, xmax, ymax;
};

// CG CONCEPT: Bresenham line drawing (integer-only, all 8 octants).
// Appends every pixel from (x0,y0) to (x1,y1), both endpoints included.
void bresenhamLine(int x0, int y0, int x1, int y1, PixelList& out);

// Rectangle outline made of 4 Bresenham lines (corners inclusive).
void rectOutline(int x0, int y0, int x1, int y1, PixelList& out);

// CG CONCEPT: Midpoint circle algorithm with 8-way symmetry (outline only).
void midpointCircle(int cx, int cy, int r, PixelList& out);

// Filled disc: the SAME midpoint decision variable, but each octant point
// defines a horizontal span instead of a single pixel.
void midpointFilledCircle(int cx, int cy, int r, PixelList& out);

// CG CONCEPT: Scan-line polygon fill (Edge Table + Active Edge Table,
// even-odd rule). Works for convex AND concave simple polygons.
// `vertices` are the polygon corners in order; the polygon covers the area
// whose pixel CENTRES (x+0.5, y+0.5) lie inside it, so the square
// (0,0)-(16,0)-(16,16)-(0,16) fills exactly 16x16 = 256 pixels.
void scanlineFill(const std::vector<Pixel>& vertices, PixelList& out);

// CG CONCEPT: Cohen-Sutherland line clipping. Clips the segment in place to
// the window; returns false if nothing of it is visible.
bool clipLineCohenSutherland(float& x0, float& y0, float& x1, float& y1, const ClipRect& w);

// CG CONCEPT: Sutherland-Hodgman polygon clipping against the 4 window edges
// in turn (left, right, bottom, top). Returns the clipped polygon (may be empty).
std::vector<Vec2> clipPolygonSutherlandHodgman(const std::vector<Vec2>& poly, const ClipRect& w);

// CG CONCEPT: scan-line (span) FLOOD FILL with an EXPLICIT STACK - no
// recursion, so a large region can never overflow the call stack.
// Fills the 4-connected region of cells (x in [0,w), y in [0,h)) that are
// `fillable`, starting at (sx, sy), calling `paint` once per cell.
// Returns the number of cells painted.
int floodFillSpans(int w, int h, int sx, int sy,
                   const std::function<bool(int, int)>& fillable,
                   const std::function<void(int, int)>& paint);
