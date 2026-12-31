// =============================================================================
// grid.h  -  Building floor plan + map file I/O
// LAYER: SIMULATION. This file must never include or call OpenGL.
// =============================================================================
#pragma once

#include <cstdint>
#include <string>
#include <vector>

// Fixed grid size for this project (Phase 1 spec: 40 x 30 cells).
constexpr int GRID_W = 40;
constexpr int GRID_H = 30;

// What occupies a cell. People are NOT a cell type: they are stored
// separately in AgentSystem (agents.h) because they will move in Phase 3.
enum class CellType : std::uint8_t { Empty, Wall, Exit, Fire };

// One grid cell. Kept as a struct (not a bare enum) so later phases can add
// per-cell fields (heat, smoke, burn time) without changing every caller.
struct Cell {
    CellType type  = CellType::Empty;
    float    smoke = 0.0f;                // Phase 3: smoke density 0..1 (not saved in maps)
    std::uint8_t room = 0;                // Phase 5: room colour 0 = none, 1..8 (saved)
};

constexpr int NUM_ROOM_COLOURS = 8;

// Integer cell coordinate. Used for people positions in map files.
struct CellPos {
    int x, y;
};

class Grid {
public:
    Grid();                                   // GRID_W x GRID_H, all Empty

    int  width()  const { return w; }
    int  height() const { return h; }
    bool inBounds(int x, int y) const;

    // Out-of-bounds reads return Wall: "outside the building is solid".
    CellType get(int x, int y) const;
    void     set(int x, int y, CellType t);   // out-of-bounds writes are ignored

    // Smoke density 0..1 (out of bounds = 0).
    float smoke(int x, int y) const;
    void  setSmoke(int x, int y, float s);
    void  clearSmoke();

    // True if one of the 4 neighbours is burning.
    bool nearFire(int x, int y) const;

    // Room colour (Phase 5). 0 = none, 1..NUM_ROOM_COLOURS.
    int  room(int x, int y) const;
    void setRoom(int x, int y, int colour);
    void clearRooms();

    // A DOORWAY is a floor cell inside a gap of at most 2 cells in a straight
    // wall (the wall continues for at least 2 cells on both sides of the gap).
    // The room flood fill stops at doorways so it does not leak into corridors.
    bool isDoorway(int x, int y) const;

    void clear();                             // every cell -> Empty
    void addBorderWalls();                    // wall ring around the edge
    int  count(CellType t) const;

private:
    int w, h;
    std::vector<Cell> cells;                  // row-major: index = y * w + x
};

// ---------------------------------------------------------------------------
// Map file format (plain text, human-readable):
//
//   // comment lines start with //   (allowed only before GRID)
//   EVACMAP 1
//   SIZE 40 30
//   GRID
//   ########################################     <- exactly 30 rows of
//   #......P...............................#        exactly 40 symbols
//   ...
//   ROOMS                                           <- OPTIONAL (Phase 5):
//   ....111111.....                                    30 rows x 40 symbols,
//   ...                                                '.' or room colour 1-8
//   END
//
// Symbols:  .  empty floor     #  wall     E  exit     F  fire
//           P  person standing on empty floor
// ---------------------------------------------------------------------------

// Each function fills `err` with a clear, line-numbered message on failure.
// The output Grid / people are modified ONLY on success (load is atomic, so a
// bad file never destroys the map currently being edited).
bool saveMap(const std::string& path, const Grid& g,
             const std::vector<CellPos>& people, std::string& err);

bool loadMap(const std::string& path, Grid& g,
             std::vector<CellPos>& people, std::string& err);

// Parses map text already split into lines (used by loadMap and the sample).
bool parseMap(const std::vector<std::string>& lines, Grid& g,
              std::vector<CellPos>& people, std::string& err);

// Built-in sample: 8 rooms, a main corridor, a side corridor, 2 exits.
void loadSampleBuilding(Grid& g, std::vector<CellPos>& people);
