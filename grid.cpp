// =============================================================================
// grid.cpp  -  Building floor plan + map file I/O
// LAYER: SIMULATION. No OpenGL here (Rule 1).
// =============================================================================
#include "grid.h"

#include <fstream>
#include <sstream>

// ----------------------------------------------------------------------------
// Grid basics
// ----------------------------------------------------------------------------
Grid::Grid() : w(GRID_W), h(GRID_H), cells(GRID_W * GRID_H) {}

bool Grid::inBounds(int x, int y) const {
    return x >= 0 && y >= 0 && x < w && y < h;
}

CellType Grid::get(int x, int y) const {
    if (!inBounds(x, y)) return CellType::Wall;
    return cells[y * w + x].type;
}

void Grid::set(int x, int y, CellType t) {
    if (inBounds(x, y)) cells[y * w + x].type = t;
}

float Grid::smoke(int x, int y) const {
    return inBounds(x, y) ? cells[y * w + x].smoke : 0.0f;
}

void Grid::setSmoke(int x, int y, float s) {
    if (inBounds(x, y)) cells[y * w + x].smoke = s < 0.0f ? 0.0f : (s > 1.0f ? 1.0f : s);
}

void Grid::clearSmoke() {
    for (Cell& c : cells) c.smoke = 0.0f;
}

bool Grid::nearFire(int x, int y) const {
    // Out-of-bounds get() returns Wall, so edges are safe.
    return get(x + 1, y) == CellType::Fire || get(x - 1, y) == CellType::Fire ||
           get(x, y + 1) == CellType::Fire || get(x, y - 1) == CellType::Fire;
}

int Grid::room(int x, int y) const {
    return inBounds(x, y) ? cells[y * w + x].room : 0;
}

void Grid::setRoom(int x, int y, int colour) {
    if (colour < 0 || colour > NUM_ROOM_COLOURS) colour = 0;
    if (inBounds(x, y)) cells[y * w + x].room = (std::uint8_t)colour;
}

void Grid::clearRooms() {
    for (Cell& c : cells) c.room = 0;
}

// Looks along direction (dx,dy) on both sides of (x,y) for the wall that
// bounds the gap. Each bounding wall must be followed by another wall cell
// (so it is part of a wall LINE, not the side wall of a corridor), and the
// cells across the gap (perpendicular) must be open (it is a passage).
static int wallDistance(const Grid& g, int x, int y, int dx, int dy) {
    for (int k = 1; k <= 2; ++k) {
        int nx = x + k * dx, ny = y + k * dy;
        if (!g.inBounds(nx, ny)) return 0;
        CellType t = g.get(nx, ny);
        if (t == CellType::Wall)
            return (g.get(nx + dx, ny + dy) == CellType::Wall) ? k : 0;
        if (t != CellType::Empty && t != CellType::Fire) return 0;
    }
    return 0;
}

bool Grid::isDoorway(int x, int y) const {
    CellType t = get(x, y);
    if (t != CellType::Empty && t != CellType::Fire) return false;
    for (int axis = 0; axis < 2; ++axis) {
        int dx = axis == 0 ? 1 : 0, dy = axis == 0 ? 0 : 1;      // along the wall line
        int a = wallDistance(*this, x, y, -dx, -dy);
        int b = wallDistance(*this, x, y, dx, dy);
        if (a == 0 || b == 0) continue;
        int gapWidth = a + b - 1;
        if (gapWidth > 2) continue;
        // Across the wall line both sides must be open.
        if (get(x + dy, y + dx) == CellType::Wall || get(x - dy, y - dx) == CellType::Wall) continue;
        return true;
    }
    return false;
}

void Grid::clear() {
    for (Cell& c : cells) c = Cell{};
}

void Grid::addBorderWalls() {
    for (int x = 0; x < w; ++x) { set(x, 0, CellType::Wall); set(x, h - 1, CellType::Wall); }
    for (int y = 0; y < h; ++y) { set(0, y, CellType::Wall); set(w - 1, y, CellType::Wall); }
}

int Grid::count(CellType t) const {
    int n = 0;
    for (const Cell& c : cells) if (c.type == t) ++n;
    return n;
}

// ----------------------------------------------------------------------------
// Symbol conversion
// ----------------------------------------------------------------------------
static char cellToChar(CellType t) {
    switch (t) {
        case CellType::Wall: return '#';
        case CellType::Exit: return 'E';
        case CellType::Fire: return 'F';
        default:             return '.';
    }
}

// Returns false for unknown symbols. 'P' is handled separately by the parser.
static bool charToCell(char c, CellType& out) {
    switch (c) {
        case '.': out = CellType::Empty; return true;
        case '#': out = CellType::Wall;  return true;
        case 'E': out = CellType::Exit;  return true;
        case 'F': out = CellType::Fire;  return true;
        default:  return false;
    }
}

// Remove trailing spaces, tabs and '\r' (files edited in Notepad have CRLF).
static std::string rtrim(const std::string& s) {
    size_t end = s.find_last_not_of(" \t\r\n");
    return (end == std::string::npos) ? std::string() : s.substr(0, end + 1);
}

static std::string ltrim(const std::string& s) {
    size_t b = s.find_first_not_of(" \t");
    return (b == std::string::npos) ? std::string() : s.substr(b);
}

static bool isSkippable(const std::string& trimmed) {
    return trimmed.empty() || trimmed.rfind("//", 0) == 0;   // blank or comment
}

// ----------------------------------------------------------------------------
// Parser: strict, line-numbered errors, atomic output
// ----------------------------------------------------------------------------
bool parseMap(const std::vector<std::string>& lines, Grid& gOut,
              std::vector<CellPos>& peopleOut, std::string& err) {
    size_t i = 0;                         // index into lines (line number = i+1)
    auto lineNo = [&](size_t idx) { return std::to_string(idx + 1); };

    // Advance to the next line that is not blank / comment. Returns false at EOF.
    auto nextMeaningful = [&]() -> bool {
        while (i < lines.size() && isSkippable(ltrim(rtrim(lines[i])))) ++i;
        return i < lines.size();
    };

    if (lines.empty()) { err = "file is empty"; return false; }

    // ---- Header --------------------------------------------------------------
    if (!nextMeaningful()) { err = "file contains no map data (only blank lines/comments)"; return false; }
    {
        std::istringstream ss(ltrim(rtrim(lines[i])));
        std::string magic; int version = 0;
        ss >> magic >> version;
        if (magic != "EVACMAP") {
            err = "line " + lineNo(i) + ": expected header 'EVACMAP 1' - this is not an evacuation map file";
            return false;
        }
        if (version != 1) {
            err = "line " + lineNo(i) + ": unsupported map version (expected 'EVACMAP 1')";
            return false;
        }
        ++i;
    }

    // ---- SIZE ------------------------------------------------------------------
    if (!nextMeaningful()) { err = "unexpected end of file: missing 'SIZE 40 30' line"; return false; }
    {
        std::istringstream ss(ltrim(rtrim(lines[i])));
        std::string kw; int mw = -1, mh = -1;
        ss >> kw >> mw >> mh;
        if (kw != "SIZE" || ss.fail()) {
            err = "line " + lineNo(i) + ": expected 'SIZE <width> <height>'";
            return false;
        }
        if (mw != GRID_W || mh != GRID_H) {
            err = "line " + lineNo(i) + ": map is " + std::to_string(mw) + "x" + std::to_string(mh) +
                  " but this program supports only " + std::to_string(GRID_W) + "x" + std::to_string(GRID_H);
            return false;
        }
        ++i;
    }

    // ---- GRID keyword ----------------------------------------------------------
    if (!nextMeaningful()) { err = "unexpected end of file: missing 'GRID' line"; return false; }
    if (ltrim(rtrim(lines[i])) != "GRID") {
        err = "line " + lineNo(i) + ": expected 'GRID'";
        return false;
    }
    ++i;

    // ---- Exactly GRID_H rows of exactly GRID_W symbols (no comments inside) ----
    Grid g;                                   // temporary: only copied out on success
    std::vector<CellPos> people;
    for (int row = 0; row < GRID_H; ++row, ++i) {
        if (i >= lines.size()) {
            err = "unexpected end of file: grid has only " + std::to_string(row) +
                  " rows, expected " + std::to_string(GRID_H);
            return false;
        }
        const std::string r = rtrim(lines[i]);
        if (r == "END") {
            err = "line " + lineNo(i) + ": 'END' found after only " + std::to_string(row) +
                  " grid rows, expected " + std::to_string(GRID_H);
            return false;
        }
        if ((int)r.size() != GRID_W) {
            err = "line " + lineNo(i) + " (grid row " + std::to_string(row) + "): expected " +
                  std::to_string(GRID_W) + " symbols, found " + std::to_string(r.size());
            return false;
        }
        for (int col = 0; col < GRID_W; ++col) {
            char c = r[col];
            if (c == 'P') {                    // person on empty floor
                g.set(col, row, CellType::Empty);
                people.push_back({col, row});
                continue;
            }
            CellType t;
            if (!charToCell(c, t)) {
                err = "line " + lineNo(i) + ", column " + std::to_string(col + 1) +
                      ": unknown symbol '" + std::string(1, c) +
                      "' (valid: . # E F P)";
                return false;
            }
            g.set(col, row, t);
        }
    }

    // ---- Optional ROOMS section (Phase 5) ------------------------------------------
    if (!nextMeaningful()) { err = "unexpected end of file: missing 'END' after the grid"; return false; }
    if (ltrim(rtrim(lines[i])) == "ROOMS") {
        ++i;
        for (int row = 0; row < GRID_H; ++row, ++i) {
            if (i >= lines.size()) {
                err = "unexpected end of file: ROOMS has only " + std::to_string(row) +
                      " rows, expected " + std::to_string(GRID_H);
                return false;
            }
            const std::string r = rtrim(lines[i]);
            if ((int)r.size() != GRID_W) {
                err = "line " + lineNo(i) + " (ROOMS row " + std::to_string(row) + "): expected " +
                      std::to_string(GRID_W) + " symbols, found " + std::to_string(r.size());
                return false;
            }
            for (int col = 0; col < GRID_W; ++col) {
                char c = r[col];
                if (c == '.') continue;
                if (c < '1' || c > (char)('0' + NUM_ROOM_COLOURS)) {
                    err = "line " + lineNo(i) + ", column " + std::to_string(col + 1) +
                          ": unknown room symbol '" + std::string(1, c) + "' (valid: . or 1-8)";
                    return false;
                }
                g.setRoom(col, row, c - '0');
            }
        }
        if (!nextMeaningful()) { err = "unexpected end of file: missing 'END' after ROOMS"; return false; }
    }

    // ---- END and nothing after it ----------------------------------------------
    if (ltrim(rtrim(lines[i])) != "END") {
        err = "line " + lineNo(i) + ": expected 'END' (grid has more than " +
              std::to_string(GRID_H) + " rows?)";
        return false;
    }
    ++i;
    if (nextMeaningful()) {
        err = "line " + lineNo(i) + ": unexpected text after 'END'";
        return false;
    }

    // Success: commit atomically.
    gOut = g;
    peopleOut = people;
    return true;
}

// ----------------------------------------------------------------------------
// File I/O
// ----------------------------------------------------------------------------
bool loadMap(const std::string& path, Grid& g,
             std::vector<CellPos>& people, std::string& err) {
    std::ifstream in(path);
    if (!in) { err = "cannot open '" + path + "' (file missing?)"; return false; }

    std::vector<std::string> lines;
    std::string line;
    while (std::getline(in, line)) {
        if (lines.size() > 10000) { err = "'" + path + "' is far too long to be a map file"; return false; }
        lines.push_back(line);
    }

    std::string perr;
    if (!parseMap(lines, g, people, perr)) { err = path + ": " + perr; return false; }
    return true;
}

bool saveMap(const std::string& path, const Grid& g,
             const std::vector<CellPos>& people, std::string& err) {
    // Build the character matrix, then overlay people (only on empty floor).
    std::vector<std::string> rows(g.height(), std::string(g.width(), '.'));
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x)
            rows[y][x] = cellToChar(g.get(x, y));
    for (const CellPos& p : people)
        if (g.inBounds(p.x, p.y) && g.get(p.x, p.y) == CellType::Empty)
            rows[p.y][p.x] = 'P';

    std::ofstream out(path);
    if (!out) { err = "cannot open '" + path + "' for writing"; return false; }

    out << "// Disaster Evacuation Simulator map\n"
        << "// Symbols: . empty   # wall   E exit   F fire   P person\n"
        << "EVACMAP 1\n"
        << "SIZE " << g.width() << " " << g.height() << "\n"
        << "GRID\n";
    for (const std::string& r : rows) out << r << "\n";

    // Optional ROOMS section, only if some room has a colour (keeps old files tidy).
    bool anyRoom = false;
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x)
            if (g.room(x, y) != 0) anyRoom = true;
    if (anyRoom) {
        out << "ROOMS\n";
        for (int y = 0; y < g.height(); ++y) {
            for (int x = 0; x < g.width(); ++x) {
                int r = g.room(x, y);
                out << (char)(r == 0 ? '.' : '0' + r);
            }
            out << "\n";
        }
    }
    out << "END\n";

    if (!out) { err = "write error while saving '" + path + "'"; return false; }
    return true;
}

// ----------------------------------------------------------------------------
// Built-in sample building (same text format, so it is validated by parseMap).
// Top: 4 offices. Middle: main corridor with EXIT on the west wall.
// Bottom-left: 2 rooms. Bottom-centre: side corridor to the SOUTH exit.
// Bottom-right: hall with pillars. A small fire is already burning in office 3.
// ----------------------------------------------------------------------------
static const char* SAMPLE_MAP[] = {
    "// Built-in sample building",
    "EVACMAP 1",
    "SIZE 40 30",
    "GRID",
    "########################################",
    "#.........#.........#.........#........#",
    "#.........#..P......#.........#........#",
    "#..P......#.........#.........#..P.....#",
    "#.........#.........#...FF....#........#",
    "#......P..#.........#...F.....#........#",
    "#.........#.P.......#..................#",
    "#.........#.........#..................#",
    "#.........#......P..#......P..#........#",
    "#...P.....#.........#.P.......#.....P..#",
    "#.........#.........#.........#........#",
    "#.........#.........#.........#........#",
    "#####..########..#######..########..####",
    "E......................................#",
    "E......................................#",
    "E......................................#",
    "########..#########..#########..########",
    "#.................#..#.................#",
    "#.................#..#..P......P.......#",
    "#....P............#..#.................#",
    "#.............P...#......##......##....#",
    "#.................#....................#",
    "############.######..#.......P.........#",
    "#.................#..#.................#",
    "#..............P..#..#.................#",
    "#...P................#...##......##....#",
    "#....................#.................#",
    "#.........P.......#..#......P.......P..#",
    "#.................#..#.................#",
    "###################EE###################",
    "END",
};

void loadSampleBuilding(Grid& g, std::vector<CellPos>& people) {
    std::vector<std::string> lines(std::begin(SAMPLE_MAP), std::end(SAMPLE_MAP));
    std::string err;
    if (!parseMap(lines, g, people, err)) {
        // Cannot happen unless SAMPLE_MAP is edited incorrectly; fall back safely.
        g.clear();
        g.addBorderWalls();
        people.clear();
    }
}
