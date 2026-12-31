// =============================================================================
// transform.cpp  -  3x3 homogeneous matrices + wall-block transformation.
// No OpenGL here.
// =============================================================================
#include "transform.h"

#include <algorithm>
#include <cmath>

// ---------------------------------------------------------------------------
// CG CONCEPT: HOMOGENEOUS COORDINATES. A 2D point is [x y 1]. With the third
// coordinate, TRANSLATION becomes a matrix multiplication too, so translate,
// rotate, scale, reflect and shear can all be combined into ONE 3x3 matrix.
// ---------------------------------------------------------------------------
Mat3 Mat3::identity() {
    Mat3 r{};
    r.m[0][0] = r.m[1][1] = r.m[2][2] = 1.0f;
    return r;
}

Mat3 Mat3::translate(float tx, float ty) {       // | 1 0 tx |
    Mat3 r = identity();                         // | 0 1 ty |
    r.m[0][2] = tx;                              // | 0 0 1  |
    r.m[1][2] = ty;
    return r;
}

Mat3 Mat3::scale(float sx, float sy) {           // | sx 0  0 |
    Mat3 r = identity();                         // | 0  sy 0 |
    r.m[0][0] = sx;
    r.m[1][1] = sy;
    return r;
}

Mat3 Mat3::rotate(float degrees) {               // | cos -sin 0 |
    float a = degrees * 3.14159265358979f / 180.0f;   // | sin  cos 0 |
    float c = std::cos(a), s = std::sin(a);
    // Snap values like cos(90) = 6e-8 to exact 0 / +-1, so 90-degree
    // rotations map cell centres exactly onto cell centres.
    auto snap = [](float v) { float r = std::round(v); return std::fabs(v - r) < 1e-5f ? r : v; };
    c = snap(c); s = snap(s);
    Mat3 r = identity();
    r.m[0][0] = c;  r.m[0][1] = -s;
    r.m[1][0] = s;  r.m[1][1] = c;
    return r;
}

Mat3 Mat3::reflectX() { return scale(-1.0f, 1.0f); }   // mirror about the y axis
Mat3 Mat3::reflectY() { return scale(1.0f, -1.0f); }   // mirror about the x axis

Mat3 Mat3::shearX(float k) {                     // | 1 k 0 |
    Mat3 r = identity();
    r.m[0][1] = k;
    return r;
}

Mat3 Mat3::shearY(float k) {                     // | 1 0 0 |
    Mat3 r = identity();                         // | k 1 0 |
    r.m[1][0] = k;
    return r;
}

Mat3 Mat3::operator*(const Mat3& b) const {      // matrix product (composition)
    Mat3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) r.m[i][j] += m[i][k] * b.m[k][j];
    return r;
}

Vec2 Mat3::apply(const Vec2& p) const {          // [x' y' w'] = M [x y 1]
    float x = m[0][0] * p.x + m[0][1] * p.y + m[0][2];
    float y = m[1][0] * p.x + m[1][1] * p.y + m[1][2];
    float w = m[2][0] * p.x + m[2][1] * p.y + m[2][2];
    return {x / w, y / w};                       // w = 1 for affine transforms
}

float Mat3::determinant() const {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
           m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

bool Mat3::inverse(Mat3& out) const {            // adjugate / determinant
    float d = determinant();
    if (std::fabs(d) < 1e-9f) return false;
    float inv = 1.0f / d;
    out.m[0][0] =  (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv;
    out.m[0][1] = -(m[0][1] * m[2][2] - m[0][2] * m[2][1]) * inv;
    out.m[0][2] =  (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv;
    out.m[1][0] = -(m[1][0] * m[2][2] - m[1][2] * m[2][0]) * inv;
    out.m[1][1] =  (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv;
    out.m[1][2] = -(m[0][0] * m[1][2] - m[0][2] * m[1][0]) * inv;
    out.m[2][0] =  (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv;
    out.m[2][1] = -(m[0][0] * m[2][1] - m[0][1] * m[2][0]) * inv;
    out.m[2][2] =  (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv;
    return true;
}

// Rotation / scaling about an arbitrary point = translate the pivot to the
// origin, apply the transform, translate back:  T(p) * M * T(-p).
Mat3 aboutPivot(const Mat3& core, float px, float py) {
    return Mat3::translate(px, py) * core * Mat3::translate(-px, -py);
}

Mat3 windowToViewport(const ClipRect& w, float vxmin, float vymin,
                      float vxmax, float vymax, bool flipY) {
    float sx = (vxmax - vxmin) / (w.xmax - w.xmin);
    float sy = (vymax - vymin) / (w.ymax - w.ymin);
    if (!flipY)
        return Mat3::translate(vxmin, vymin) * Mat3::scale(sx, sy) * Mat3::translate(-w.xmin, -w.ymin);
    // Flipped: window ymin -> viewport ymax.
    return Mat3::translate(vxmin, vymax) * Mat3::scale(sx, -sy) * Mat3::translate(-w.xmin, -w.ymin);
}

// ---------------------------------------------------------------------------
// Pivots
// The block covers the continuous rectangle [x0, x1+1] x [y0, y1+1]. Its true
// centre is ((x0+x1+1)/2, (y0+y1+1)/2). Reflection about it maps cell centres
// (i+0.5) onto cell centres. A 90-degree rotation about pivot P maps centres
// to centres only if Px and Py are BOTH integers or BOTH half-integers, i.e.
// if width and height have the same parity; otherwise we move Py by half a
// cell so the rotation is still exact.
// ---------------------------------------------------------------------------
void blockCentre(const CellRect& r, float& cx, float& cy) {
    cx = (r.x0 + r.x1 + 1) * 0.5f;
    cy = (r.y0 + r.y1 + 1) * 0.5f;
}

void rotationPivot(const CellRect& r, float& px, float& py) {
    blockCentre(r, px, py);
    if ((r.width() % 2) != (r.height() % 2)) py -= 0.5f;
}

// ---------------------------------------------------------------------------
// CG CONCEPT: INVERSE (BACKWARD) MAPPING for raster transformation.
//
// Forward mapping (move every source cell to M*cell) leaves HOLES when the
// transform enlarges or shears, because some destination cells receive no
// source cell. Inverse mapping visits EVERY destination cell in the bounding
// box of the result and asks "where did you come from?":  q = M^-1 * centre.
// If q lies in a source wall cell, the destination becomes a wall.
// When shrinking (|det M| < 1) one sample per cell could skip thin walls, so
// we take 3x3 samples per destination cell and keep the wall if ANY hits.
// ---------------------------------------------------------------------------
BlockResult transformWallBlock(Grid& g, const CellRect& sel, const Mat3& M) {
    BlockResult res;
    res.newSelection = CellRect{};
    if (sel.empty()) return res;
    Mat3 inv;
    if (!M.inverse(inv)) return res;

    // 1. Copy the source walls and clear them from the grid.
    const int sw = sel.width(), sh = sel.height();
    std::vector<char> src(sw * sh, 0);
    for (int y = sel.y0; y <= sel.y1; ++y)
        for (int x = sel.x0; x <= sel.x1; ++x)
            if (g.get(x, y) == CellType::Wall) {
                src[(y - sel.y0) * sw + (x - sel.x0)] = 1;
                g.set(x, y, CellType::Empty);
                ++res.wallsBefore;
            }
    auto srcWall = [&](float qx, float qy) {
        int ix = (int)std::floor(qx), iy = (int)std::floor(qy);
        if (ix < sel.x0 || ix > sel.x1 || iy < sel.y0 || iy > sel.y1) return false;
        return src[(iy - sel.y0) * sw + (ix - sel.x0)] != 0;
    };

    // 2. Bounding box of the transformed block (transform its 4 corners).
    const Vec2 corners[4] = {{(float)sel.x0, (float)sel.y0}, {(float)sel.x1 + 1, (float)sel.y0},
                             {(float)sel.x1 + 1, (float)sel.y1 + 1}, {(float)sel.x0, (float)sel.y1 + 1}};
    float minx = 1e9f, miny = 1e9f, maxx = -1e9f, maxy = -1e9f;
    for (const Vec2& c : corners) {
        Vec2 p = M.apply(c);
        minx = std::min(minx, p.x); maxx = std::max(maxx, p.x);
        miny = std::min(miny, p.y); maxy = std::max(maxy, p.y);
    }
    const float eps = 1e-4f;
    CellRect dst;
    dst.x0 = (int)std::floor(minx + eps); dst.x1 = (int)std::ceil(maxx - eps) - 1;
    dst.y0 = (int)std::floor(miny + eps); dst.y1 = (int)std::ceil(maxy - eps) - 1;

    // Clip the destination box to the grid.
    CellRect clip = dst;
    clip.x0 = std::max(clip.x0, 0); clip.y0 = std::max(clip.y0, 0);
    clip.x1 = std::min(clip.x1, g.width() - 1); clip.y1 = std::min(clip.y1, g.height() - 1);
    res.clipped = (clip.x0 != dst.x0 || clip.y0 != dst.y0 || clip.x1 != dst.x1 || clip.y1 != dst.y1);

    // 3. Inverse mapping over every destination cell.
    const bool shrinking = std::fabs(M.determinant()) < 0.999f;
    static const float SUB[3] = {1.0f / 6.0f, 0.5f, 5.0f / 6.0f};
    for (int y = clip.y0; y <= clip.y1; ++y)
        for (int x = clip.x0; x <= clip.x1; ++x) {
            bool hit = false;
            if (!shrinking) {
                Vec2 q = inv.apply({x + 0.5f, y + 0.5f});          // centre sample
                hit = srcWall(q.x, q.y);
            } else {
                for (int a = 0; a < 3 && !hit; ++a)
                    for (int b = 0; b < 3 && !hit; ++b) {
                        Vec2 q = inv.apply({x + SUB[a], y + SUB[b]});
                        hit = srcWall(q.x, q.y);
                    }
            }
            if (hit && g.get(x, y) != CellType::Exit) {             // never overwrite exits
                g.set(x, y, CellType::Wall);
                res.newWallCells.push_back({x, y});
                ++res.wallsAfter;
            }
        }

    res.newSelection = clip.empty() ? CellRect{} : clip;
    return res;
}
