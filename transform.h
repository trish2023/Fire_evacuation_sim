// =============================================================================
// transform.h  -  2D homogeneous 3x3 matrices (written by hand, no GL/GLM),
//                 window-to-viewport mapping, and wall-block transformation.
// LAYER: pure math / editing logic. No OpenGL here.
//
// Points are column vectors [x y 1]^T, so  p' = M * p  and a composite
// transform  M = A * B * C  applies C first, then B, then A.
// =============================================================================
#pragma once

#include <vector>
#include "grid.h"
#include "raster.h"   // Vec2, ClipRect

struct Mat3 {
    float m[3][3];

    static Mat3 identity();
    static Mat3 translate(float tx, float ty);
    static Mat3 scale(float sx, float sy);
    static Mat3 rotate(float degrees);       // + = from +x towards +y
    static Mat3 reflectX();                  // mirror left-right:  x -> -x
    static Mat3 reflectY();                  // mirror top-bottom:  y -> -y
    static Mat3 shearX(float k);             // x' = x + k*y
    static Mat3 shearY(float k);             // y' = y + k*x

    Mat3  operator*(const Mat3& b) const;
    Vec2  apply(const Vec2& p) const;
    float determinant() const;
    bool  inverse(Mat3& out) const;          // false if singular
};

// Builds  M = T(pivot) * core * T(-pivot): transform about a pivot point.
Mat3 aboutPivot(const Mat3& core, float px, float py);

// CG CONCEPT: WINDOW-TO-VIEWPORT MAPPING as one matrix.
//   x_v = vxmin + (x_w - wxmin) * sx,      sx = (vxmax - vxmin) / (wxmax - wxmin)
//   y_v = vymin + (y_w - wymin) * sy       (or flipped if flipY)
// i.e.  M = T(vxmin, vymin) * S(sx, sy) * T(-wxmin, -wymin).
// flipY maps the window's ymin to the viewport's TOP (world y grows down,
// viewport pixel y grows up).
Mat3 windowToViewport(const ClipRect& window, float vxmin, float vymin,
                      float vxmax, float vymax, bool flipY);

// ---- Wall-block transformation (editor) ----------------------------------------
struct CellRect {
    int x0 = 0, y0 = 0, x1 = -1, y1 = -1;    // inclusive; empty if x1 < x0
    bool empty() const { return x1 < x0 || y1 < y0; }
    int  width() const { return x1 - x0 + 1; }
    int  height() const { return y1 - y0 + 1; }
};

struct BlockResult {
    CellRect             newSelection;       // bounding box of the result (clipped to grid)
    int                  wallsBefore = 0;
    int                  wallsAfter = 0;
    bool                 clipped = false;    // part of the result fell outside the grid
    std::vector<CellPos> newWallCells;       // cells that became walls (to remove people)
};

// Pivots that keep cell centres on cell centres (see transform.cpp).
void blockCentre(const CellRect& r, float& cx, float& cy);
void rotationPivot(const CellRect& r, float& px, float& py);

// Moves the walls inside `sel` by the matrix M (in continuous cell
// coordinates: cell (i,j) covers [i,i+1) x [j,j+1)), using INVERSE MAPPING so
// that the result never has holes. Exits are never overwritten.
BlockResult transformWallBlock(Grid& g, const CellRect& sel, const Mat3& M);
