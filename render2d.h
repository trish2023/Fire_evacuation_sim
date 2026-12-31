// =============================================================================
// render2d.h  -  Top-down 2D view of the building (orthographic projection).
// LAYER: RENDERING. Reads simulation state through const references only.
// =============================================================================
#pragma once

#include <string>
#include "agents.h"
#include "batch.h"       // CompareResult (results panel)
#include "grid.h"
#include "transform.h"   // CellRect (selection)

// ---- World (logical) coordinate system -------------------------------------
// One cell = CELL_PX x CELL_PX logical pixels. The world is the grid area plus
// a HUD strip underneath. The world's origin is the TOP-LEFT corner and y grows
// DOWNWARDS (like the grid rows and like mouse coordinates).
constexpr int CELL_PX   = 16;
constexpr int GRID_PX_W = GRID_W * CELL_PX;     // 640
constexpr int GRID_PX_H = GRID_H * CELL_PX;     // 480
constexpr int HUD_H     = 120;                  // 7 text lines
constexpr int WORLD_W   = GRID_PX_W;            // 640
constexpr int WORLD_H   = GRID_PX_H + HUD_H;    // 600  -> aspect ratio 640:600

// ---- Editor state (owned by main.cpp, displayed by the renderer) -----------
enum class Tool { Wall, Exit, Person, Fire, Eraser, Fill, Select };
const char* toolName(Tool t);

struct EditorState {
    Tool        tool = Tool::Wall;
    int         hoverX = -1, hoverY = -1;    // cell under the mouse, -1 = none
    bool        painting = false;            // left button held
    int         lastX = -1, lastY = -1;      // last painted cell of this stroke
    std::string status;                      // message shown in the HUD
    bool        statusIsError = false;
    std::string mapFile = "building.map";
    // Phase 5
    int         roomColour = 1;              // Fill tool colour: 1..8, 0 = clear colour
    CellRect    selection;                   // Select tool: wall block (empty = none)
    bool        selecting = false;           // dragging out a new selection
    int         selAX = 0, selAY = 0;        // anchor cell of that drag
};

// ---- Simulation display info (owned by main.cpp) ---------------------------
struct SimDisplay {
    const char* mode = "EDIT";              // EDIT / RUNNING / PAUSED / FINISHED
    float       speed = 1.0f;               // speed multiplier shown in the HUD
    float       ticksPerSecond = 10.0f;     // at 1x
    bool        showPaths = false;          // draw every person's planned path
    bool        showSmoke = true;           // draw the smoke overlay
    float       fireSpread = 0.0f;          // current fire spread probability per tick
    // Interpolation factor 0..1 between the previous and the current tick.
    // Lets the screen move people smoothly at 60 fps although the simulation
    // only advances in discrete ticks.
    float       alpha = 1.0f;
    // Phase 5
    bool                 showHeatmap = false;   // congestion overlay + legend
    bool                 haveLayoutA = false;   // a layout is stored for comparison
    const CompareResult* compare = nullptr;     // results panel (nullptr = hidden)
};

// ---- Shared colour helpers (also used by the 3D view and the minimap) --------
// Room colour 1..8 as a pastel RGB.
void roomColour(int room, float rgb[3]);
// CG CONCEPT: COLOUR MAP for a heatmap: t in [0,1] -> blue, cyan, green,
// yellow, red by piecewise LINEAR INTERPOLATION between 5 key colours.
void heatColour(float t, float rgb[3]);
// Value that maps to full red: the largest waiting count, but at least 10 so a
// single short wait does not look like a jam.
float heatmapScaleMax(const AgentSystem& agents);

// ---- Viewport / window mapping ---------------------------------------------
struct View2D {
    int  winW = 1, winH = 1;                 // window size in screen pixels
    int  vpX = 0, vpY = 0, vpW = 1, vpH = 1; // letter-boxed viewport (GL coords, origin bottom-left)
    bool showGrid = true;
};

// CG CONCEPT: window-to-viewport mapping with preserved aspect ratio.
// Pure arithmetic: computes the largest viewport with the world's aspect ratio
// that fits in the window, centred (letter-boxing / pillar-boxing).
void reshape2D(View2D& v, int winW, int winH);

// Inverse mapping: mouse position (GLUT: origin top-left) -> world coordinates.
// Returns false if the mouse is outside the viewport (in the black bars).
bool windowToWorld(const View2D& v, int mx, int my, float& wx, float& wy);

// Mouse position -> grid cell. Returns false outside the grid (bars or HUD).
bool windowToCell(const View2D& v, int mx, int my, int& cx, int& cy);

// Draws the whole 2D frame (does not swap buffers).
void drawScene2D(const Grid& g, const AgentSystem& agents,
                 const View2D& v, const EditorState& ed, const SimDisplay& sim);
