// =============================================================================
// raster.cpp  -  Hand-written scan-conversion algorithms (no OpenGL here).
// =============================================================================
#include "raster.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdlib>

// -----------------------------------------------------------------------------
// CG CONCEPT: BRESENHAM LINE ALGORITHM - all eight octants
//
// The basic algorithm works for 0 <= slope <= 1 (octant 1): x always steps by
// one and an integer decision variable p decides whether y also steps.
// To cover all 8 octants we use two ideas:
//   1. Step direction: sx, sy = +1 or -1 depending on the sign of dx, dy.
//      This mirrors octant 1 into octants 4, 5, 8 (and 2 into 3, 6, 7).
//   2. Driving axis: if |dy| > |dx| (steep line) swap the roles of x and y,
//      so y steps every iteration and p decides whether x steps.
// Only integer addition/subtraction is used: no floats, no division.
// -----------------------------------------------------------------------------
void bresenhamLine(int x0, int y0, int x1, int y1, PixelList& out) {
    const int dx = std::abs(x1 - x0);
    const int dy = std::abs(y1 - y0);
    const int sx = (x1 >= x0) ? 1 : -1;     // step direction along x
    const int sy = (y1 >= y0) ? 1 : -1;     // step direction along y

    if (dx >= dy) {
        // |slope| <= 1  -> octants 1, 4, 5, 8: X is the driving axis.
        int p = 2 * dy - dx;                // initial decision parameter
        int y = y0;
        int x = x0;
        for (int i = 0; i <= dx; ++i) {
            out.push_back({x, y});
            if (p >= 0) {                   // midpoint is below the line -> step y
                y += sy;
                p -= 2 * dx;
            }
            p += 2 * dy;
            x += sx;
        }
    } else {
        // |slope| > 1   -> octants 2, 3, 6, 7: Y is the driving axis.
        int p = 2 * dx - dy;
        int x = x0;
        int y = y0;
        for (int i = 0; i <= dy; ++i) {
            out.push_back({x, y});
            if (p >= 0) {                   // step x
                x += sx;
                p -= 2 * dy;
            }
            p += 2 * dx;
            y += sy;
        }
    }
}

void rectOutline(int x0, int y0, int x1, int y1, PixelList& out) {
    bresenhamLine(x0, y0, x1, y0, out);     // top
    bresenhamLine(x1, y0, x1, y1, out);     // right
    bresenhamLine(x1, y1, x0, y1, out);     // bottom (drawn right-to-left: octant test)
    bresenhamLine(x0, y1, x0, y0, out);     // left   (drawn bottom-to-top)
}

// -----------------------------------------------------------------------------
// CG CONCEPT: MIDPOINT CIRCLE ALGORITHM
//
// We compute only the second octant (from the top of the circle, x from 0 up to
// x == y) and use 8-way symmetry: (±x, ±y) and (±y, ±x) are all on the circle.
// Decision parameter p = f(x+1, y-1/2) where f(x,y) = x² + y² - r².
//   p < 0  : midpoint is inside the circle  -> keep y,  p += 2x + 1
//   p >= 0 : midpoint is outside the circle -> y--,     p += 2(x - y) + 1
// Initial value p0 = 5/4 - r, rounded to the integer 1 - r.
// -----------------------------------------------------------------------------
static void plot8(int cx, int cy, int x, int y, PixelList& out) {
    out.push_back({cx + x, cy + y});
    out.push_back({cx - x, cy + y});
    out.push_back({cx + x, cy - y});
    out.push_back({cx - x, cy - y});
    out.push_back({cx + y, cy + x});
    out.push_back({cx - y, cy + x});
    out.push_back({cx + y, cy - x});
    out.push_back({cx - y, cy - x});
}

void midpointCircle(int cx, int cy, int r, PixelList& out) {
    if (r <= 0) { out.push_back({cx, cy}); return; }
    int x = 0, y = r;
    int p = 1 - r;
    while (x <= y) {
        plot8(cx, cy, x, y, out);
        ++x;
        if (p < 0) {
            p += 2 * x + 1;
        } else {
            --y;
            p += 2 * (x - y) + 1;
        }
    }
}

// Same midpoint loop; each symmetric point pair gives a horizontal span.
// (This is scan-line filling a circle: one span per scan line.)
static void hspan(int xa, int xb, int y, PixelList& out) {
    for (int x = xa; x <= xb; ++x) out.push_back({x, y});
}

void midpointFilledCircle(int cx, int cy, int r, PixelList& out) {
    if (r <= 0) { out.push_back({cx, cy}); return; }
    int x = 0, y = r;
    int p = 1 - r;
    while (x <= y) {
        hspan(cx - x, cx + x, cy + y, out);
        hspan(cx - x, cx + x, cy - y, out);
        hspan(cx - y, cx + y, cy + x, out);
        hspan(cx - y, cx + y, cy - x, out);
        ++x;
        if (p < 0) {
            p += 2 * x + 1;
        } else {
            --y;
            p += 2 * (x - y) + 1;
        }
    }
}

// -----------------------------------------------------------------------------
// CG CONCEPT: SCAN-LINE POLYGON FILL (ET / AET, even-odd rule)
//
// 1. EDGE TABLE (ET): every non-horizontal edge is stored in the bucket of its
//    lower y. Each entry holds: yMax (scan line where it stops), the x where it
//    crosses the first scan line, and 1/slope (dx per scan line).
// 2. For each scan line y (sampled at pixel centre y + 0.5):
//      a. move edges starting at y from the ET into the ACTIVE EDGE TABLE (AET)
//      b. drop edges whose yMax <= y (top-inclusive, bottom-exclusive rule,
//         so shared vertices are never counted twice)
//      c. sort the AET by x
//      d. fill between pairs of intersections: (x0,x1), (x2,x3), ...  (even-odd)
//      e. x += 1/slope for every active edge (incremental, no re-intersection)
// Horizontal edges are skipped: their end points are covered by neighbours.
// -----------------------------------------------------------------------------
void scanlineFill(const std::vector<Pixel>& v, PixelList& out) {
    const int n = (int)v.size();
    if (n < 3) return;

    int yMin = INT_MAX, yMax = INT_MIN;
    for (const Pixel& p : v) { yMin = std::min(yMin, p.y); yMax = std::max(yMax, p.y); }
    if (yMin == yMax) return;                 // degenerate (flat) polygon

    struct Edge {
        int   yMax;                           // first scan line NOT covered by this edge
        float x;                              // x intersection on the current scan line
        float invSlope;                       // dx/dy
    };

    // ---- Build the edge table -------------------------------------------------
    std::vector<std::vector<Edge>> ET(yMax - yMin + 1);
    for (int i = 0; i < n; ++i) {
        Pixel a = v[i];
        Pixel b = v[(i + 1) % n];
        if (a.y == b.y) continue;             // skip horizontal edges
        if (a.y > b.y) std::swap(a, b);       // a = lower end
        Edge e;
        e.yMax     = b.y;
        e.invSlope = float(b.x - a.x) / float(b.y - a.y);
        e.x        = a.x + e.invSlope * 0.5f; // intersection at y = a.y + 0.5
        ET[a.y - yMin].push_back(e);
    }

    // ---- Walk the scan lines --------------------------------------------------
    std::vector<Edge> AET;
    for (int y = yMin; y < yMax; ++y) {
        for (const Edge& e : ET[y - yMin]) AET.push_back(e);                  // (a)

        AET.erase(std::remove_if(AET.begin(), AET.end(),                      // (b)
                                 [y](const Edge& e) { return e.yMax <= y; }),
                  AET.end());

        std::sort(AET.begin(), AET.end(),                                     // (c)
                  [](const Edge& l, const Edge& r) { return l.x < r.x; });

        for (size_t k = 0; k + 1 < AET.size(); k += 2) {                      // (d)
            // Pixel centre x+0.5 must satisfy  xa <= x+0.5 < xb
            int xs = (int)std::ceil(AET[k].x - 0.5f);
            int xe = (int)std::ceil(AET[k + 1].x - 0.5f) - 1;
            for (int x = xs; x <= xe; ++x) out.push_back({x, y});
        }

        for (Edge& e : AET) e.x += e.invSlope;                                // (e)
    }
}

// -----------------------------------------------------------------------------
// CG CONCEPT: COHEN-SUTHERLAND LINE CLIPPING
//
// Each end point gets a 4-bit OUTCODE: LEFT | RIGHT | BOTTOM | TOP, set when
// the point lies outside that edge of the window.
//   * (code0 | code1) == 0  -> both inside: trivially ACCEPT
//   * (code0 & code1) != 0  -> both outside the same edge: trivially REJECT
//   * otherwise pick an outside end point, move it to the intersection with
//     one edge it is outside of, recompute its outcode and repeat.
// -----------------------------------------------------------------------------
namespace {
enum : int { CS_INSIDE = 0, CS_LEFT = 1, CS_RIGHT = 2, CS_BOTTOM = 4, CS_TOP = 8 };

int outCode(float x, float y, const ClipRect& w) {
    int c = CS_INSIDE;
    if (x < w.xmin) c |= CS_LEFT;   else if (x > w.xmax) c |= CS_RIGHT;
    if (y < w.ymin) c |= CS_BOTTOM; else if (y > w.ymax) c |= CS_TOP;
    return c;
}
} // namespace

bool clipLineCohenSutherland(float& x0, float& y0, float& x1, float& y1, const ClipRect& w) {
    int c0 = outCode(x0, y0, w), c1 = outCode(x1, y1, w);
    for (int guard = 0; guard < 8; ++guard) {          // at most 4 edges per end point
        if ((c0 | c1) == 0) return true;               // trivial accept
        if ((c0 & c1) != 0) return false;              // trivial reject
        int c = c0 ? c0 : c1;                          // an end point that is outside
        float x = 0, y = 0;
        if (c & CS_TOP)         { x = x0 + (x1 - x0) * (w.ymax - y0) / (y1 - y0); y = w.ymax; }
        else if (c & CS_BOTTOM) { x = x0 + (x1 - x0) * (w.ymin - y0) / (y1 - y0); y = w.ymin; }
        else if (c & CS_RIGHT)  { y = y0 + (y1 - y0) * (w.xmax - x0) / (x1 - x0); x = w.xmax; }
        else                    { y = y0 + (y1 - y0) * (w.xmin - x0) / (x1 - x0); x = w.xmin; }
        if (c == c0) { x0 = x; y0 = y; c0 = outCode(x0, y0, w); }
        else         { x1 = x; y1 = y; c1 = outCode(x1, y1, w); }
    }
    return (c0 | c1) == 0;
}

// -----------------------------------------------------------------------------
// CG CONCEPT: SUTHERLAND-HODGMAN POLYGON CLIPPING
//
// The polygon is clipped against one window edge at a time. For every polygon
// edge S -> E (S = previous vertex, E = current vertex):
//   S in,  E in  : output E
//   S in,  E out : output the intersection I
//   S out, E in  : output I, then E
//   S out, E out : output nothing
// The output of one edge is the input of the next. Convex windows only.
// -----------------------------------------------------------------------------
namespace {
// edge: 0 = left (x >= xmin), 1 = right (x <= xmax), 2 = bottom (y >= ymin), 3 = top (y <= ymax)
bool shInside(const Vec2& p, int edge, const ClipRect& w) {
    switch (edge) {
        case 0:  return p.x >= w.xmin;
        case 1:  return p.x <= w.xmax;
        case 2:  return p.y >= w.ymin;
        default: return p.y <= w.ymax;
    }
}

Vec2 shIntersect(const Vec2& s, const Vec2& e, int edge, const ClipRect& w) {
    Vec2 r;
    if (edge <= 1) {                                   // vertical clip edge
        float x = (edge == 0) ? w.xmin : w.xmax;
        float t = (x - s.x) / (e.x - s.x);
        r.x = x; r.y = s.y + t * (e.y - s.y);
    } else {                                           // horizontal clip edge
        float y = (edge == 2) ? w.ymin : w.ymax;
        float t = (y - s.y) / (e.y - s.y);
        r.x = s.x + t * (e.x - s.x); r.y = y;
    }
    return r;
}
} // namespace

std::vector<Vec2> clipPolygonSutherlandHodgman(const std::vector<Vec2>& poly, const ClipRect& w) {
    std::vector<Vec2> out = poly;
    for (int edge = 0; edge < 4 && !out.empty(); ++edge) {
        std::vector<Vec2> in = out;
        out.clear();
        Vec2 s = in.back();                            // previous vertex (wraps around)
        for (const Vec2& e : in) {
            bool sIn = shInside(s, edge, w), eIn = shInside(e, edge, w);
            if (eIn) {
                if (!sIn) out.push_back(shIntersect(s, e, edge, w));
                out.push_back(e);
            } else if (sIn) {
                out.push_back(shIntersect(s, e, edge, w));
            }
            s = e;
        }
    }
    return out;
}

// -----------------------------------------------------------------------------
// CG CONCEPT: SCAN-LINE FLOOD FILL (non-recursive)
//
// Recursive 4-way flood fill uses one stack frame per cell and can overflow
// on big regions. Instead:
//   1. pop a seed; extend LEFT and RIGHT to the whole horizontal span
//   2. fill the span
//   3. scan the rows above and below the span and push ONE seed for each run
//      of fillable cells found there
// The stack is a std::vector on the heap and holds one entry per span.
// -----------------------------------------------------------------------------
int floodFillSpans(int w, int h, int sx, int sy,
                   const std::function<bool(int, int)>& fillable,
                   const std::function<void(int, int)>& paint) {
    if (sx < 0 || sy < 0 || sx >= w || sy >= h || !fillable(sx, sy)) return 0;
    std::vector<char> done(w * h, 0);
    auto ok = [&](int x, int y) {
        return x >= 0 && y >= 0 && x < w && y < h && !done[y * w + x] && fillable(x, y);
    };

    std::vector<Pixel> stack;                          // explicit stack (heap memory)
    stack.push_back({sx, sy});
    int count = 0;
    while (!stack.empty()) {
        Pixel p = stack.back();
        stack.pop_back();
        if (!ok(p.x, p.y)) continue;

        int xl = p.x, xr = p.x;                        // 1. extend the span
        while (ok(xl - 1, p.y)) --xl;
        while (ok(xr + 1, p.y)) ++xr;

        for (int x = xl; x <= xr; ++x) {               // 2. fill it
            done[p.y * w + x] = 1;
            paint(x, p.y);
            ++count;
        }

        for (int ny = p.y - 1; ny <= p.y + 1; ny += 2) {   // 3. seeds above / below
            bool inRun = false;
            for (int x = xl; x <= xr; ++x) {
                if (ok(x, ny)) {
                    if (!inRun) { stack.push_back({x, ny}); inRun = true; }
                } else {
                    inRun = false;
                }
            }
        }
    }
    return count;
}
