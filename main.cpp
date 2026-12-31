// =============================================================================
// main.cpp  -  Disaster Evacuation Simulator : application layer
//
// Phase 1: 2D floor-plan editor.
// Phase 2: people walk to the exits (A*), driven by a fixed-timestep timer.
// Phase 3: fire spreads, smoke diffuses, people react (all tuning in config.h).
// Phase 4: 3D view (Tab) with top / orbit / first-person cameras.
// Phase 5: congestion heatmap, minimap (own viewport + clipping), room flood
//          fill, wall-block transforms (3x3 matrices), headless A/B comparison.
//
// Owns the simulation state, creates the GLUT window, translates input into
// commands, runs the simulation clock, and asks the renderer to draw.
// The only GL/GLUT calls here are window/callback/menu/timer setup and
// buffer swaps; all drawing is in render2d.
// =============================================================================
#include <GL/freeglut.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

#include "agents.h"
#include "batch.h"
#include "config.h"
#include "fire.h"
#include "grid.h"
#include "raster.h"
#include "render2d.h"
#include "render3d.h"
#include "minimap.h"
#include "transform.h"

namespace {

// Clock constants come from config.h (single place for all tuning values).
using cfg::TICK_SECONDS;
using cfg::FRAME_MS;
using cfg::MAX_TICKS_PER_FRAME;
using cfg::SPEEDS;
using cfg::NUM_SPEEDS;

enum class Mode { Edit, Running, Paused, Finished };

const char* modeName(Mode m) {
    switch (m) {
        case Mode::Edit:     return "EDIT";
        case Mode::Running:  return "RUNNING";
        case Mode::Paused:   return "PAUSED";
        case Mode::Finished: return "FINISHED";
    }
    return "?";
}

// ---------------------------------------------------------------------------
// Application state
// ---------------------------------------------------------------------------
struct App {
    Grid        grid;
    AgentSystem agents;
    FireSystem  fire;
    View2D      view;
    EditorState ed;

    Mode  mode = Mode::Edit;
    int   speedIndex = cfg::DEFAULT_SPEED_INDEX;
    bool  showPaths = false;
    bool  showSmoke = true;

    // 3D view state (Phase 4)
    bool     view3D = false;
    Camera3D cam;
    bool     orbitDrag = false;   // left button held in the 3D view
    int      dragX = 0, dragY = 0;
    float accumulator = 0.0f;     // un-simulated time (seconds, already speed-scaled)
    int   lastTimeMs = 0;         // GLUT_ELAPSED_TIME at the previous timer call

    // Snapshot of the layout when Start was pressed (for Reset).
    Grid                 initialGrid;
    std::vector<CellPos> initialPeople;

    // Phase 5
    bool                 showHeatmap = false;
    MinimapState         minimap;
    bool                 haveLayoutA = false;   // stored layout for the comparison
    Grid                 layoutA;
    std::vector<CellPos> peopleA;
    CompareResult        compare;
    bool                 showCompare = false;   // results panel visible
};
App app;

enum MenuId {
    M_TOOL_WALL = 1, M_TOOL_EXIT, M_TOOL_PERSON, M_TOOL_FIRE, M_TOOL_ERASER,
    M_SAVE, M_LOAD, M_NEW, M_SAMPLE,
    M_SIM_STARTPAUSE, M_SIM_STEP, M_SIM_RESET, M_SIM_FASTER, M_SIM_SLOWER, M_SIM_PATHS,
    M_FIRE_MORE, M_FIRE_LESS, M_SMOKE_VIEW,
    M_VIEW_TOGGLE, M_CAM_TOP, M_CAM_ORBIT, M_CAM_FP, M_FOLLOW_NEXT,
    M_TOGGLE_GRID, M_QUIT,
    // Phase 5
    M_TOOL_FILL, M_TOOL_SELECT, M_HEATMAP, M_MINIMAP, M_MINIMAP_RESET,
    M_STORE_A, M_COMPARE,
    M_TR_ROT_CW, M_TR_ROT_CCW, M_TR_SCALE_UP, M_TR_SCALE_DOWN,
    M_TR_MIRROR_H, M_TR_MIRROR_V, M_TR_SHEAR_X, M_TR_SHEAR_Y, M_TR_CLEAR
};

void setStatus(const std::string& msg, bool isError = false) {
    app.ed.status = msg;
    app.ed.statusIsError = isError;
    std::fprintf(isError ? stderr : stdout, "%s\n", msg.c_str());   // console log too
}

// ---------------------------------------------------------------------------
// Simulation control
// ---------------------------------------------------------------------------
void beginRun() {
    // Snapshot the editor layout so Reset can restore it exactly.
    app.initialGrid   = app.grid;
    app.initialPeople = app.agents.toCells();
    // Two SEPARATE seeded random streams -> every run of a layout is identical,
    // and adding a person never changes how the fire spreads.
    app.fire.reset(cfg::FIRE_SEED);
    app.grid.clearSmoke();
    app.agents.start(app.grid, cfg::PEOPLE_SEED);  // speeds, occupancy, first A* paths
    app.accumulator = 0.0f;
    app.lastTimeMs  = glutGet(GLUT_ELAPSED_TIME);
    app.ed.hoverX = app.ed.hoverY = -1;      // no editing highlight while simulating
    app.ed.painting = false;
}

// The run ends when nobody is walking any more AND either nobody is trapped
// or the fire has stopped growing (so trapped people's fate is decided).
// (The rule itself lives in batch.cpp so headless runs use the SAME rule.)
void checkFinished() {
    if (runFinished(app.agents, app.fire)) {
        app.mode = Mode::Finished;
        app.accumulator = 0.0f;
        SimStats st = app.agents.stats();
        setStatus("Evacuation finished at tick " + std::to_string(st.tick) + ": " +
                  std::to_string(st.escaped) + " escaped, " + std::to_string(st.trapped) +
                  " trapped, " + std::to_string(st.lost) + " lost. Press Z to reset.");
    }
}

// One simulation tick. ORDER MATTERS: hazards first (computed from a copy of
// the previous state inside FireSystem), then people react to the new state.
void simulateTick() {
    app.fire.step(app.grid);
    app.agents.step(app.grid);
}

void startOrPause() {
    switch (app.mode) {
        case Mode::Edit:
            beginRun();
            app.mode = Mode::Running;
            setStatus("Simulation started");
            checkFinished();                 // e.g. nobody placed
            break;
        case Mode::Running:
            app.mode = Mode::Paused;
            app.accumulator = 0.0f;
            setStatus("Paused  (Space = resume, . = single step)");
            break;
        case Mode::Paused:
            app.mode = Mode::Running;
            app.lastTimeMs = glutGet(GLUT_ELAPSED_TIME);   // don't count the paused time
            setStatus("Resumed");
            break;
        case Mode::Finished:
            setStatus("Run is finished. Press Z to reset to the initial layout.");
            break;
    }
}

void singleStep() {
    if (app.mode == Mode::Finished) { setStatus("Run is finished. Press Z to reset."); return; }
    if (app.mode == Mode::Edit) beginRun();
    app.mode = Mode::Paused;
    app.accumulator = 0.0f;
    simulateTick();
    setStatus("Single step -> tick " + std::to_string(app.agents.tick()));
    checkFinished();
}

void resetRun() {
    if (app.mode == Mode::Edit) { setStatus("Already in edit mode"); return; }
    app.grid = app.initialGrid;
    app.agents.setFromCells(app.initialPeople);
    app.mode = Mode::Edit;
    app.accumulator = 0.0f;
    setStatus("Reset to the initial layout (edit mode)");
}

// Leave any run WITHOUT restoring (used before New/Load/Sample replace the map).
void abandonRun() {
    if (app.mode != Mode::Edit) {
        app.grid = app.initialGrid;
        app.agents.setFromCells(app.initialPeople);
        app.mode = Mode::Edit;
        app.accumulator = 0.0f;
    }
}

void changeSpeed(int delta) {
    int i = app.speedIndex + delta;
    if (i < 0 || i >= NUM_SPEEDS) return;
    app.speedIndex = i;
    char buf[64];
    std::snprintf(buf, sizeof buf, "Speed x%g (%g ticks/s)", SPEEDS[i], SPEEDS[i] / TICK_SECONDS);
    setStatus(buf);
}

void changeFireSpread(int delta) {
    app.fire.setLevel(app.fire.level() + delta);
    char buf[64];
    std::snprintf(buf, sizeof buf, "Fire spread probability %.1f%% per tick",
                  app.fire.spreadProbability() * 100.0f);
    setStatus(buf);
}

void toggleSmokeView() {
    app.showSmoke = !app.showSmoke;
    setStatus(std::string("Smoke overlay ") + (app.showSmoke ? "shown" : "hidden"));
}

void togglePaths() {
    app.showPaths = !app.showPaths;
    setStatus(std::string("Planned paths ") + (app.showPaths ? "shown" : "hidden"));
}

// ---------------------------------------------------------------------------
// 3D view controls (only change camera / view state, never the simulation)
// ---------------------------------------------------------------------------
bool followable(const Agent& a) {
    return a.state == AgentState::Idle || a.state == AgentState::Moving ||
           a.state == AgentState::Trapped;
}

// Pick the next person (by id order, wrapping) who is still in the building.
bool followNext() {
    const std::vector<Agent>& all = app.agents.all();
    int best = -1, first = -1;
    for (const Agent& a : all) {
        if (!followable(a)) continue;
        if (first < 0 || a.id < first) first = a.id;
        if (a.id > app.cam.followId && (best < 0 || a.id < best)) best = a.id;
    }
    if (best < 0) best = first;
    app.cam.followId = best;
    return best >= 0;
}

// Called every frame: if the followed person escaped or was lost, move on.
void validateFollow() {
    if (app.cam.mode != CameraMode::FirstPerson) return;
    for (const Agent& a : app.agents.all())
        if (a.id == app.cam.followId && followable(a)) return;
    int old = app.cam.followId;
    if (followNext()) {
        setStatus("Person #" + std::to_string(old) + " is no longer in the building - following #" +
                  std::to_string(app.cam.followId));
    } else {
        app.cam.mode = CameraMode::Orbit;
        setStatus("Nobody left to follow - switched to the orbit camera");
    }
}

void setCamera(CameraMode m) {
    if (!app.view3D) app.view3D = true;
    app.cam.mode = m;
    if (m == CameraMode::FirstPerson) {
        bool ok = true;
        bool current = false;
        for (const Agent& a : app.agents.all())
            if (a.id == app.cam.followId && followable(a)) current = true;
        if (!current) ok = followNext();
        if (!ok) { app.cam.mode = CameraMode::Orbit; setStatus("No person to follow"); return; }
        setStatus("First-person camera, following person #" + std::to_string(app.cam.followId));
        return;
    }
    setStatus(std::string("Camera: ") + cameraName(m));
}

void cycleCamera() {
    switch (app.cam.mode) {
        case CameraMode::Top:         setCamera(CameraMode::Orbit);       break;
        case CameraMode::Orbit:       setCamera(CameraMode::FirstPerson); break;
        case CameraMode::FirstPerson: setCamera(CameraMode::Top);         break;
    }
}

void followNextCommand() {
    if (!followNext()) { setStatus("No person to follow"); return; }
    app.view3D = true;
    app.cam.mode = CameraMode::FirstPerson;
    setStatus("Following person #" + std::to_string(app.cam.followId));
}

void toggleView() {
    app.view3D = !app.view3D;
    app.ed.hoverX = app.ed.hoverY = -1;
    app.ed.painting = false;
    app.orbitDrag = false;
    setStatus(app.view3D ? std::string("3D view - camera: ") + cameraName(app.cam.mode)
                         : std::string("2D view"));
}

void orbitBy(float dYaw, float dPitch) {
    app.cam.yaw += dYaw;
    app.cam.pitch = std::min(89.0f, std::max(10.0f, app.cam.pitch + dPitch));
}

void zoomBy(float factor) {
    app.cam.dist = std::min(90.0f, std::max(6.0f, app.cam.dist * factor));
}

// ---------------------------------------------------------------------------
// CG CONCEPT: FIXED-TIMESTEP SIMULATION LOOP driven by glutTimerFunc.
//
// The timer fires about every 16 ms. It measures the real time that passed,
// scales it by the speed multiplier, and adds it to an accumulator. While the
// accumulator holds at least one tick, the simulation advances exactly one
// tick. So the SIMULATION rate (10 ticks/s x speed) is independent of the
// DRAWING rate (whatever the display can do). The leftover fraction
// alpha = accumulator / TICK is passed to the renderer for interpolation.
// The display callback never advances the simulation.
// ---------------------------------------------------------------------------
void onTimer(int) {
    int now = glutGet(GLUT_ELAPSED_TIME);
    float dt = (now - app.lastTimeMs) / 1000.0f;
    app.lastTimeMs = now;

    if (app.mode == Mode::Running) {
        app.accumulator += dt * SPEEDS[app.speedIndex];
        int n = 0;
        while (app.accumulator >= TICK_SECONDS && n < MAX_TICKS_PER_FRAME) {
            simulateTick();
            app.accumulator -= TICK_SECONDS;
            ++n;
            checkFinished();
            if (app.mode != Mode::Running) break;
        }
        if (n == MAX_TICKS_PER_FRAME) app.accumulator = 0.0f;   // fell too far behind
        glutPostRedisplay();                 // animate interpolation every frame
    }
    if (app.view3D) {
        validateFollow();
        glutPostRedisplay();                 // flames / flicker animate even when paused
    }
    glutTimerFunc(FRAME_MS, onTimer, 0);     // re-arm (GLUT timers are one-shot)
}

// ---------------------------------------------------------------------------
// Editing rules (pure logic on simulation state)
//   * Wall / Exit / Fire replace the cell and remove anyone standing there.
//   * A person can only be placed on EMPTY floor, one per cell.
//   * Eraser makes the cell empty floor and removes people.
// ---------------------------------------------------------------------------
void applyTool(int cx, int cy) {
    if (!app.grid.inBounds(cx, cy)) return;
    switch (app.ed.tool) {
        case Tool::Wall:
            app.grid.set(cx, cy, CellType::Wall);
            app.agents.removeAtCell(cx, cy);
            break;
        case Tool::Exit:
            app.grid.set(cx, cy, CellType::Exit);
            app.agents.removeAtCell(cx, cy);
            break;
        case Tool::Fire:
            app.grid.set(cx, cy, CellType::Fire);
            app.agents.removeAtCell(cx, cy);
            break;
        case Tool::Person:
            if (app.grid.get(cx, cy) == CellType::Empty) app.agents.addAtCell(cx, cy);
            break;
        case Tool::Eraser:
            app.grid.set(cx, cy, CellType::Empty);
            app.agents.removeAtCell(cx, cy);
            break;
        case Tool::Fill:        // handled on mouse press (doFill), not by dragging
        case Tool::Select:      // handled by the selection drag
            break;
    }
}

// CG CONCEPT (re-used in the editor): BRESENHAM LINE over CELLS.
// When the mouse moves fast, GLUT reports positions several cells apart.
// We rasterise the segment between the previous and current cell so the
// painted wall has no gaps - exactly the "which cells does a line cover" problem.
void paintStroke(int x0, int y0, int x1, int y1) {
    PixelList cells;
    bresenhamLine(x0, y0, x1, y1, cells);
    for (const Pixel& c : cells) applyTool(c.x, c.y);
}

// ---------------------------------------------------------------------------
// Editor commands
// ---------------------------------------------------------------------------
void selectTool(Tool t) {
    // Pressing the Fill key again cycles the room colour 1..8, then 0 (= clear).
    if (t == Tool::Fill && app.ed.tool == Tool::Fill)
        app.ed.roomColour = (app.ed.roomColour + 1) % (NUM_ROOM_COLOURS + 1);
    app.ed.tool = t;
    if (t == Tool::Fill) {
        setStatus(app.ed.roomColour == 0
                      ? std::string("Fill tool: CLEAR room colour (press B again for colour 1)")
                      : "Fill tool: room colour " + std::to_string(app.ed.roomColour) +
                            " (press B again for the next colour)");
        return;
    }
    if (t == Tool::Select) {
        setStatus("Select tool: drag a box around walls, then arrows / O / Y / J / U (Shift = reverse)");
        return;
    }
    if (app.mode == Mode::Edit) setStatus(std::string("Selected tool: ") + toolName(t));
    else setStatus(std::string("Selected tool: ") + toolName(t) + " (press Z to reset before editing)");
}

// ---------------------------------------------------------------------------
// Phase 5: room flood fill
// CG CONCEPT: FLOOD FILL (seed fill) with an explicit stack of spans (raster.cpp).
// The region = 4-connected floor cells; walls, exits and DOORWAYS are the
// boundary, so colouring a room does not leak through its door.
// ---------------------------------------------------------------------------
void doFill(int cx, int cy) {
    const Grid& g = app.grid;
    CellType t = g.get(cx, cy);
    if (t != CellType::Empty && t != CellType::Fire) { setStatus("Fill: click on the floor of a room", true); return; }
    if (g.isDoorway(cx, cy)) { setStatus("Fill: that cell is a doorway - click inside a room", true); return; }
    const int colour = app.ed.roomColour;
    int n = floodFillSpans(
        GRID_W, GRID_H, cx, cy,
        [&](int x, int y) {
            CellType c = g.get(x, y);
            return (c == CellType::Empty || c == CellType::Fire) && !g.isDoorway(x, y);
        },
        [&](int x, int y) { app.grid.setRoom(x, y, colour); });
    setStatus("Filled " + std::to_string(n) + " cells with " +
              (colour == 0 ? std::string("no colour (cleared)") : "room colour " + std::to_string(colour)));
}

// ---------------------------------------------------------------------------
// Phase 5: wall-block transformations with our own 3x3 homogeneous matrices
// ---------------------------------------------------------------------------
enum class BlockOp { Move, RotCW, RotCCW, ScaleUp, ScaleDown, MirrorH, MirrorV, ShearX, ShearY };

void transformSelection(BlockOp op, int dx = 0, int dy = 0) {
    if (app.mode != Mode::Edit) { setStatus("Editing is locked during a run - press Z first", true); return; }
    const CellRect sel = app.ed.selection;
    if (sel.empty()) { setStatus("No block selected: choose the Select tool (T) and drag a box", true); return; }

    // Build the composite matrix. Pivots are chosen so cell centres land on
    // cell centres (see transform.cpp): M = T(p) * Core * T(-p).
    float px, py;
    Mat3 M;
    std::string name;
    switch (op) {
        case BlockOp::Move:
            M = Mat3::translate((float)dx, (float)dy); name = "Moved"; break;
        case BlockOp::RotCW:
            rotationPivot(sel, px, py);
            M = aboutPivot(Mat3::rotate(90.0f), px, py);  name = "Rotated 90 deg clockwise"; break;
        case BlockOp::RotCCW:
            rotationPivot(sel, px, py);
            M = aboutPivot(Mat3::rotate(-90.0f), px, py); name = "Rotated 90 deg anticlockwise"; break;
        case BlockOp::ScaleUp:      // about the block's top-left corner: grows right/down
            M = aboutPivot(Mat3::scale(2.0f, 2.0f), (float)sel.x0, (float)sel.y0); name = "Scaled x2"; break;
        case BlockOp::ScaleDown:
            M = aboutPivot(Mat3::scale(0.5f, 0.5f), (float)sel.x0, (float)sel.y0); name = "Scaled x0.5"; break;
        case BlockOp::MirrorH:
            blockCentre(sel, px, py);
            M = aboutPivot(Mat3::reflectX(), px, py); name = "Mirrored left-right"; break;
        case BlockOp::MirrorV:
            blockCentre(sel, px, py);
            M = aboutPivot(Mat3::reflectY(), px, py); name = "Mirrored top-bottom"; break;
        case BlockOp::ShearX:       // top row stays, each row below shifts right by 0.5 cell
            M = aboutPivot(Mat3::shearX(0.5f), (float)sel.x0, sel.y0 + 0.5f); name = "Sheared in x"; break;
        case BlockOp::ShearY:       // left column stays, each column shifts down by 0.5 cell
            M = aboutPivot(Mat3::shearY(0.5f), sel.x0 + 0.5f, (float)sel.y0); name = "Sheared in y"; break;
    }

    // Try it on a copy first: refuse if any wall would leave the grid.
    Grid trial = app.grid;
    BlockResult r = transformWallBlock(trial, sel, M);
    if (r.clipped) { setStatus(name + " refused: the result would leave the building grid", true); return; }
    if (r.wallsBefore == 0) { setStatus("The selected block contains no walls", true); return; }

    app.grid = trial;
    int removed = 0;
    for (const CellPos& c : r.newWallCells) removed += app.agents.removeAtCell(c.x, c.y);
    app.ed.selection = r.newSelection;
    setStatus(name + ": " + std::to_string(r.wallsBefore) + " wall cells -> " +
              std::to_string(r.wallsAfter) +
              (removed ? "  (" + std::to_string(removed) + " people under new walls removed)" : ""));
}

void clearSelection() {
    app.ed.selection = CellRect{};
    app.ed.selecting = false;
}

// ---------------------------------------------------------------------------
// Phase 5: heatmap, minimap, layout comparison
// ---------------------------------------------------------------------------
void toggleHeatmap() {
    app.showHeatmap = !app.showHeatmap;
    if (app.showHeatmap && app.agents.maxWaitTicks() == 0)
        setStatus("Heatmap on - no waiting recorded yet (it fills while a run is going)");
    else
        setStatus(std::string("Congestion heatmap ") + (app.showHeatmap ? "on" : "off"));
}

void toggleMinimap() {
    bool& v = app.view3D ? app.minimap.visible3D : app.minimap.visible2D;
    v = !v;
    app.minimap.dragging = false;
    setStatus(std::string("Minimap ") + (v ? "shown" : "hidden") + (app.view3D ? " (3D view)" : " (2D view)"));
}

// The layout being edited (during a run: the layout the run started from).
void editLayout(Grid& g, std::vector<CellPos>& people) {
    g = (app.mode == Mode::Edit) ? app.grid : app.initialGrid;
    people = (app.mode == Mode::Edit) ? app.agents.toCells() : app.initialPeople;
    g.clearSmoke();
}

void storeLayoutA() {
    editLayout(app.layoutA, app.peopleA);
    app.haveLayoutA = true;
    setStatus("Stored the current layout as A (" + std::to_string(app.peopleA.size()) +
              " people). Edit it, then press D to compare A with the edited layout.");
}

void doCompare() {
    if (!app.haveLayoutA) { setStatus("Press A first to store a layout to compare against", true); return; }
    Grid b;
    std::vector<CellPos> peopleB;      // ignored: B uses A's starting cells
    editLayout(b, peopleB);
    if (app.peopleA.empty()) { setStatus("Layout A has no people - nothing to compare", true); return; }

    auto t0 = std::chrono::steady_clock::now();
    app.compare = compareLayouts(app.layoutA, b, app.peopleA, app.fire.level(), cfg::COMPARE_RUNS);
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    std::string err;
    bool csvOk = writeCompareCsv(cfg::COMPARE_CSV_FILE, app.compare, err);
    app.showCompare = true;
    app.view3D = false;                  // the results panel is part of the 2D view
    char buf[200];
    std::snprintf(buf, sizeof buf, "Compared A vs current: %d + %d headless runs in %.0f ms. ",
                  cfg::COMPARE_RUNS, cfg::COMPARE_RUNS, ms);
    if (csvOk) setStatus(std::string(buf) + "Saved " + cfg::COMPARE_CSV_FILE);
    else       setStatus(std::string(buf) + "CSV EXPORT FAILED: " + err, true);
}

void doSave() {
    // During a run, save the layout as it was when the run started.
    const Grid& g = (app.mode == Mode::Edit) ? app.grid : app.initialGrid;
    std::vector<CellPos> people = (app.mode == Mode::Edit) ? app.agents.toCells() : app.initialPeople;
    std::string err;
    if (saveMap(app.ed.mapFile, g, people, err))
        setStatus("Saved '" + app.ed.mapFile + "' (" + std::to_string(people.size()) +
                  " people, " + std::to_string(g.count(CellType::Exit)) + " exit cells)" +
                  (app.mode == Mode::Edit ? "" : " - initial layout of this run"));
    else
        setStatus("SAVE FAILED: " + err, true);
}

void doLoad() {
    Grid g;
    std::vector<CellPos> people;
    std::string err;
    if (loadMap(app.ed.mapFile, g, people, err)) {
        abandonRun();
        clearSelection();
        app.grid = g;
        app.agents.setFromCells(people);
        setStatus("Loaded '" + app.ed.mapFile + "' (" + std::to_string(app.agents.count()) +
                  " people)");
    } else {
        setStatus("LOAD REJECTED: " + err + "  (current map kept)", true);
    }
}

void doNew() {
    abandonRun();
    clearSelection();
    app.grid.clear();
    app.grid.addBorderWalls();
    app.agents.clear();
    setStatus("New empty building (border walls only)");
}

void doSample() {
    abandonRun();
    clearSelection();
    std::vector<CellPos> people;
    loadSampleBuilding(app.grid, people);
    app.agents.setFromCells(people);
    setStatus("Loaded built-in sample building");
}

void toggleGrid() {
    app.view.showGrid = !app.view.showGrid;
    setStatus(std::string("Grid lines ") + (app.view.showGrid ? "on" : "off"));
}

// Updates the hovered cell; returns true if it changed (avoids useless redraws).
// No hover highlight outside edit mode (the map cannot be edited then).
bool updateHover(int mx, int my) {
    int cx = -1, cy = -1;
    if (app.mode != Mode::Edit || !windowToCell(app.view, mx, my, cx, cy)) { cx = -1; cy = -1; }
    bool changed = (cx != app.ed.hoverX || cy != app.ed.hoverY);
    app.ed.hoverX = cx;
    app.ed.hoverY = cy;
    return changed;
}

// ---------------------------------------------------------------------------
// GLUT callbacks
// ---------------------------------------------------------------------------
void onDisplay() {
    SimDisplay sim;
    sim.mode = modeName(app.mode);
    sim.speed = SPEEDS[app.speedIndex];
    sim.ticksPerSecond = 1.0f / TICK_SECONDS;
    sim.showPaths = app.showPaths;
    sim.showSmoke = app.showSmoke;
    sim.fireSpread = app.fire.spreadProbability();
    // Running: show the in-between position. Otherwise the latest tick exactly.
    sim.alpha = (app.mode == Mode::Running) ? app.accumulator / TICK_SECONDS : 1.0f;
    if (sim.alpha > 1.0f) sim.alpha = 1.0f;

    sim.showHeatmap = app.showHeatmap;
    sim.haveLayoutA = app.haveLayoutA;
    sim.compare = app.showCompare ? &app.compare : nullptr;

    if (app.view3D)
        drawScene3D(app.grid, app.agents, app.view, app.cam, app.ed, sim,
                    glutGet(GLUT_ELAPSED_TIME) / 1000.0f);      // read-only access
    else
        drawScene2D(app.grid, app.agents, app.view, app.ed, sim);

    // Phase 5: the minimap is drawn LAST into its own viewport, on top.
    if (app.minimap.visible(app.view3D)) {
        MinimapLayout L = minimapLayout(app.view.winW, app.view.winH, app.view3D);
        int highlight = (app.view3D && app.cam.mode == CameraMode::FirstPerson) ? app.cam.followId : -1;
        drawMinimap(app.grid, app.agents, app.minimap, L, app.ed, sim, highlight);
    }
    glutSwapBuffers();                       // CG CONCEPT: double buffering (no flicker)
}

void onReshape(int w, int h) {
    reshape2D(app.view, w, h);               // recompute the aspect-correct viewport
    glutPostRedisplay();
}

void onKeyboard(unsigned char key, int, int) {
    const bool shift = (glutGetModifiers() & GLUT_ACTIVE_SHIFT) != 0;
    if (app.showCompare && key != 27) { app.showCompare = false; }   // any key closes the panel
    switch (std::tolower(key)) {
        // Editor
        case 'w': case '1': selectTool(Tool::Wall);   break;
        case 'x': case '2': selectTool(Tool::Exit);   break;
        case 'p': case '3': selectTool(Tool::Person); break;
        case 'f': case '4': selectTool(Tool::Fire);   break;
        case 'e': case '5': selectTool(Tool::Eraser); break;
        case 'b': case '6': selectTool(Tool::Fill);   break;
        case 't': case '7': selectTool(Tool::Select); break;
        // Block transforms (Shift = the reverse operation)
        case 'o': transformSelection(shift ? BlockOp::RotCCW : BlockOp::RotCW);       break;
        case 'y': transformSelection(shift ? BlockOp::MirrorV : BlockOp::MirrorH);    break;
        case 'j': transformSelection(shift ? BlockOp::ShearY : BlockOp::ShearX);      break;
        case 'u': transformSelection(shift ? BlockOp::ScaleDown : BlockOp::ScaleUp);  break;
        // Analysis
        case 'h': toggleHeatmap();  break;
        case 'm': toggleMinimap();  break;
        case 'a': storeLayoutA();   break;
        case 'd': doCompare();      break;
        case 's': doSave();     break;
        case 'l': doLoad();     break;
        case 'n': doNew();      break;
        case 'r': doSample();   break;
        case 'g': toggleGrid(); break;
        // Simulation
        case ' ':           startOrPause();   break;
        case '.':           singleStep();     break;
        case 'z': case 8:   resetRun();       break;   // 8 = Backspace
        case '+': case '=': changeSpeed(+1);  break;
        case '-': case '_': changeSpeed(-1);  break;
        case 'v':           togglePaths();    break;
        case ']':           changeFireSpread(+1); break;
        case '[':           changeFireSpread(-1); break;
        case 'k':           toggleSmokeView();    break;
        // 3D view
        case 9:             toggleView();         break;   // Tab
        case 'c':           cycleCamera();        break;
        case 'i':           followNextCommand();  break;
        case 27:                                           // Esc: close panel, else quit
            if (app.showCompare) { app.showCompare = false; break; }
            glutLeaveMainLoop(); return;
        case 'q': glutLeaveMainLoop(); return;
        default: return;
    }
    glutPostRedisplay();
}

// 2D: arrow keys move the selected wall block; Home resets the minimap.
// 3D: arrow keys / PageUp / PageDown / Home control the camera.
void onSpecial(int key, int, int) {
    if (!app.view3D) {
        switch (key) {
            case GLUT_KEY_LEFT:  transformSelection(BlockOp::Move, -1, 0); break;
            case GLUT_KEY_RIGHT: transformSelection(BlockOp::Move, +1, 0); break;
            case GLUT_KEY_UP:    transformSelection(BlockOp::Move, 0, -1); break;
            case GLUT_KEY_DOWN:  transformSelection(BlockOp::Move, 0, +1); break;
            case GLUT_KEY_HOME:  app.minimap.reset(); setStatus("Minimap view reset"); break;
            default: return;
        }
        glutPostRedisplay();
        return;
    }
    switch (key) {
        case GLUT_KEY_LEFT:      orbitBy(-5.0f, 0.0f); break;
        case GLUT_KEY_RIGHT:     orbitBy(+5.0f, 0.0f); break;
        case GLUT_KEY_UP:        orbitBy(0.0f, +3.0f); break;
        case GLUT_KEY_DOWN:      orbitBy(0.0f, -3.0f); break;
        case GLUT_KEY_PAGE_UP:   zoomBy(0.9f);         break;
        case GLUT_KEY_PAGE_DOWN: zoomBy(1.1f);         break;
        case GLUT_KEY_HOME:
            app.cam.resetOrbit(); app.minimap.reset();
            setStatus("Orbit camera and minimap reset"); break;
        default: return;
    }
    glutPostRedisplay();
}

bool overMinimap(int mx, int my, float& lx, float& ly, MinimapLayout& L) {
    if (!app.minimap.visible(app.view3D)) return false;
    L = minimapLayout(app.view.winW, app.view.winH, app.view3D);
    return minimapHit(L, app.view.winH, mx, my, lx, ly);
}

void onMouseWheel(int, int dir, int mx, int my) {
    float lx, ly;
    MinimapLayout L;
    if (overMinimap(mx, my, lx, ly, L)) {                 // zoom about the cursor
        minimapZoomAt(app.minimap, L, lx, ly, dir > 0 ? 1.25f : 0.8f);
        glutPostRedisplay();
        return;
    }
    if (!app.view3D) return;
    zoomBy(dir > 0 ? 0.9f : 1.1f);
    glutPostRedisplay();
}

// Select tool: the box between the anchor cell and (cx, cy).
void updateSelectionBox(int cx, int cy) {
    app.ed.selection.x0 = std::min(app.ed.selAX, cx);
    app.ed.selection.x1 = std::max(app.ed.selAX, cx);
    app.ed.selection.y0 = std::min(app.ed.selAY, cy);
    app.ed.selection.y1 = std::max(app.ed.selAY, cy);
}

void onMouse(int button, int state, int mx, int my) {
    if (button != GLUT_LEFT_BUTTON) return;  // right button is owned by the menu

    // Phase 5 routing: results panel, then minimap, then the main view.
    if (app.showCompare) {
        if (state == GLUT_DOWN) { app.showCompare = false; glutPostRedisplay(); }
        return;
    }
    if (state == GLUT_UP && app.minimap.dragging) { app.minimap.dragging = false; return; }
    {
        float lx, ly;
        MinimapLayout L;
        if (state == GLUT_DOWN && overMinimap(mx, my, lx, ly, L)) {
            app.minimap.dragging = true;
            app.minimap.lastMx = mx;
            app.minimap.lastMy = my;
            return;
        }
    }

    if (app.view3D) {                         // 3D: left drag orbits the camera
        app.orbitDrag = (state == GLUT_DOWN);
        app.dragX = mx;
        app.dragY = my;
        return;
    }
    if (state == GLUT_DOWN) {
        if (app.mode != Mode::Edit) {
            setStatus("Editing is locked during a run - press Z to reset to the layout first");
            glutPostRedisplay();
            return;
        }
        int cx, cy;
        if (app.ed.tool == Tool::Fill) {                  // one fill per click
            if (windowToCell(app.view, mx, my, cx, cy)) doFill(cx, cy);
            glutPostRedisplay();
            return;
        }
        if (app.ed.tool == Tool::Select) {                // start a selection box
            if (windowToCell(app.view, mx, my, cx, cy)) {
                app.ed.selecting = true;
                app.ed.selAX = cx;
                app.ed.selAY = cy;
                updateSelectionBox(cx, cy);
            } else {
                clearSelection();
                setStatus("Selection cleared");
            }
            glutPostRedisplay();
            return;
        }
        app.ed.painting = true;
        if (windowToCell(app.view, mx, my, cx, cy)) {
            applyTool(cx, cy);
            app.ed.lastX = cx;
            app.ed.lastY = cy;
        } else {
            app.ed.lastX = app.ed.lastY = -1; // started outside the grid
        }
    } else {
        if (app.ed.selecting) {
            app.ed.selecting = false;
            int walls = 0;
            const CellRect& s = app.ed.selection;
            for (int y = s.y0; y <= s.y1; ++y)
                for (int x = s.x0; x <= s.x1; ++x)
                    if (app.grid.get(x, y) == CellType::Wall) ++walls;
            setStatus("Selected " + std::to_string(s.width()) + "x" + std::to_string(s.height()) +
                      " block with " + std::to_string(walls) +
                      " wall cells. Arrows move, O rotate, Y mirror, J shear, U scale (Shift = reverse)");
        }
        app.ed.painting = false;
        app.ed.lastX = app.ed.lastY = -1;
    }
    updateHover(mx, my);
    glutPostRedisplay();
}

// Mouse moved WITH a button held: paint along the path.
void onMotion(int mx, int my) {
    if (app.minimap.dragging) {                           // pan the minimap
        MinimapLayout L = minimapLayout(app.view.winW, app.view.winH, app.view3D);
        minimapPan(app.minimap, L, mx - app.minimap.lastMx, my - app.minimap.lastMy);
        app.minimap.lastMx = mx;
        app.minimap.lastMy = my;
        glutPostRedisplay();
        return;
    }
    if (app.view3D) {
        if (app.orbitDrag && app.cam.mode == CameraMode::Orbit) {
            orbitBy((mx - app.dragX) * 0.4f, (my - app.dragY) * 0.3f);
            glutPostRedisplay();
        }
        app.dragX = mx;
        app.dragY = my;
        return;
    }
    updateHover(mx, my);
    if (app.ed.selecting) {
        int cx, cy;
        if (windowToCell(app.view, mx, my, cx, cy)) updateSelectionBox(cx, cy);
        glutPostRedisplay();
        return;
    }
    if (app.ed.painting && app.mode == Mode::Edit) {
        int cx, cy;
        if (windowToCell(app.view, mx, my, cx, cy)) {
            if (app.ed.lastX < 0) applyTool(cx, cy);                    // re-entered grid
            else paintStroke(app.ed.lastX, app.ed.lastY, cx, cy);      // fill the gap
            app.ed.lastX = cx;
            app.ed.lastY = cy;
        } else {
            app.ed.lastX = app.ed.lastY = -1;  // left the grid: don't bridge across
        }
    }
    glutPostRedisplay();
}

// Mouse moved with NO button held: only the hover highlight changes.
void onPassiveMotion(int mx, int my) {
    if (app.view3D) return;
    if (updateHover(mx, my)) glutPostRedisplay();
}

void onEntry(int state) {
    if (state == GLUT_LEFT) {
        app.ed.hoverX = app.ed.hoverY = -1;
        glutPostRedisplay();
    }
}

// If the menu pops up mid-stroke GLUT never sends the button-up event.
void onMenuStatus(int status, int, int) {
    if (status == GLUT_MENU_IN_USE) {
        app.ed.painting = false;
        app.ed.lastX = app.ed.lastY = -1;
        app.orbitDrag = false;
        app.ed.selecting = false;
        app.minimap.dragging = false;
    }
}

void onMenu(int id) {
    switch (id) {
        case M_TOOL_WALL:      selectTool(Tool::Wall);   break;
        case M_TOOL_EXIT:      selectTool(Tool::Exit);   break;
        case M_TOOL_PERSON:    selectTool(Tool::Person); break;
        case M_TOOL_FIRE:      selectTool(Tool::Fire);   break;
        case M_TOOL_ERASER:    selectTool(Tool::Eraser); break;
        case M_SAVE:           doSave();                 break;
        case M_LOAD:           doLoad();                 break;
        case M_NEW:            doNew();                  break;
        case M_SAMPLE:         doSample();               break;
        case M_SIM_STARTPAUSE: startOrPause();           break;
        case M_SIM_STEP:       singleStep();             break;
        case M_SIM_RESET:      resetRun();               break;
        case M_SIM_FASTER:     changeSpeed(+1);          break;
        case M_SIM_SLOWER:     changeSpeed(-1);          break;
        case M_SIM_PATHS:      togglePaths();            break;
        case M_FIRE_MORE:      changeFireSpread(+1);     break;
        case M_FIRE_LESS:      changeFireSpread(-1);     break;
        case M_SMOKE_VIEW:     toggleSmokeView();        break;
        case M_VIEW_TOGGLE:    toggleView();             break;
        case M_CAM_TOP:        setCamera(CameraMode::Top);         break;
        case M_CAM_ORBIT:      setCamera(CameraMode::Orbit);       break;
        case M_CAM_FP:         setCamera(CameraMode::FirstPerson); break;
        case M_FOLLOW_NEXT:    followNextCommand();      break;
        case M_TOGGLE_GRID:    toggleGrid();             break;
        case M_TOOL_FILL:      selectTool(Tool::Fill);   break;
        case M_TOOL_SELECT:    selectTool(Tool::Select); break;
        case M_HEATMAP:        toggleHeatmap();          break;
        case M_MINIMAP:        toggleMinimap();          break;
        case M_MINIMAP_RESET:  app.minimap.reset(); setStatus("Minimap view reset"); break;
        case M_STORE_A:        storeLayoutA();           break;
        case M_COMPARE:        doCompare();              break;
        case M_TR_ROT_CW:      transformSelection(BlockOp::RotCW);     break;
        case M_TR_ROT_CCW:     transformSelection(BlockOp::RotCCW);    break;
        case M_TR_SCALE_UP:    transformSelection(BlockOp::ScaleUp);   break;
        case M_TR_SCALE_DOWN:  transformSelection(BlockOp::ScaleDown); break;
        case M_TR_MIRROR_H:    transformSelection(BlockOp::MirrorH);   break;
        case M_TR_MIRROR_V:    transformSelection(BlockOp::MirrorV);   break;
        case M_TR_SHEAR_X:     transformSelection(BlockOp::ShearX);    break;
        case M_TR_SHEAR_Y:     transformSelection(BlockOp::ShearY);    break;
        case M_TR_CLEAR:       clearSelection(); setStatus("Selection cleared"); break;
        case M_QUIT:           glutLeaveMainLoop();      return;
    }
    glutPostRedisplay();
}

void createMenus() {
    int toolMenu = glutCreateMenu(onMenu);
    glutAddMenuEntry("Wall      (W / 1)", M_TOOL_WALL);
    glutAddMenuEntry("Exit      (X / 2)", M_TOOL_EXIT);
    glutAddMenuEntry("Person    (P / 3)", M_TOOL_PERSON);
    glutAddMenuEntry("Fire      (F / 4)", M_TOOL_FIRE);
    glutAddMenuEntry("Eraser    (E / 5)", M_TOOL_ERASER);
    glutAddMenuEntry("Fill room (B / 6, again = next colour)", M_TOOL_FILL);
    glutAddMenuEntry("Select wall block (T / 7)", M_TOOL_SELECT);

    int blockMenu = glutCreateMenu(onMenu);
    glutAddMenuEntry("Rotate 90 clockwise       (O)", M_TR_ROT_CW);
    glutAddMenuEntry("Rotate 90 anticlockwise   (Shift+O)", M_TR_ROT_CCW);
    glutAddMenuEntry("Scale x2                  (U)", M_TR_SCALE_UP);
    glutAddMenuEntry("Scale x0.5                (Shift+U)", M_TR_SCALE_DOWN);
    glutAddMenuEntry("Mirror left-right         (Y)", M_TR_MIRROR_H);
    glutAddMenuEntry("Mirror top-bottom         (Shift+Y)", M_TR_MIRROR_V);
    glutAddMenuEntry("Shear in x                (J)", M_TR_SHEAR_X);
    glutAddMenuEntry("Shear in y                (Shift+J)", M_TR_SHEAR_Y);
    glutAddMenuEntry("Clear selection", M_TR_CLEAR);

    int analysisMenu = glutCreateMenu(onMenu);
    glutAddMenuEntry("Congestion heatmap        (H)", M_HEATMAP);
    glutAddMenuEntry("Show/hide minimap         (M)", M_MINIMAP);
    glutAddMenuEntry("Reset minimap view        (Home)", M_MINIMAP_RESET);
    glutAddMenuEntry("Store layout as A         (A)", M_STORE_A);
    glutAddMenuEntry("Compare A vs current      (D)", M_COMPARE);

    int fileMenu = glutCreateMenu(onMenu);
    glutAddMenuEntry("Save map          (S)", M_SAVE);
    glutAddMenuEntry("Load map          (L)", M_LOAD);
    glutAddMenuEntry("New empty building (N)", M_NEW);
    glutAddMenuEntry("Load sample building (R)", M_SAMPLE);

    int simMenu = glutCreateMenu(onMenu);
    glutAddMenuEntry("Start / pause      (Space)", M_SIM_STARTPAUSE);
    glutAddMenuEntry("Single step        (.)", M_SIM_STEP);
    glutAddMenuEntry("Reset to layout    (Z)", M_SIM_RESET);
    glutAddMenuEntry("Faster             (+)", M_SIM_FASTER);
    glutAddMenuEntry("Slower             (-)", M_SIM_SLOWER);
    glutAddMenuEntry("Show/hide paths    (V)", M_SIM_PATHS);
    glutAddMenuEntry("Fire spread up     (])", M_FIRE_MORE);
    glutAddMenuEntry("Fire spread down   ([)", M_FIRE_LESS);
    glutAddMenuEntry("Show/hide smoke    (K)", M_SMOKE_VIEW);

    int viewMenu = glutCreateMenu(onMenu);
    glutAddMenuEntry("Toggle 2D / 3D     (Tab)", M_VIEW_TOGGLE);
    glutAddMenuEntry("Top camera", M_CAM_TOP);
    glutAddMenuEntry("Orbit camera", M_CAM_ORBIT);
    glutAddMenuEntry("First-person camera", M_CAM_FP);
    glutAddMenuEntry("Follow next person (I)", M_FOLLOW_NEXT);

    glutCreateMenu(onMenu);                  // main menu becomes the current menu
    glutAddSubMenu("Tool", toolMenu);
    glutAddSubMenu("File", fileMenu);
    glutAddSubMenu("Simulation", simMenu);
    glutAddSubMenu("View", viewMenu);
    glutAddSubMenu("Transform selection", blockMenu);
    glutAddSubMenu("Analysis", analysisMenu);
    glutAddMenuEntry("Toggle grid lines (G)", M_TOGGLE_GRID);
    glutAddMenuEntry("Quit (Esc)", M_QUIT);
    glutAttachMenu(GLUT_RIGHT_BUTTON);
}

} // namespace

// ---------------------------------------------------------------------------
// Entry point.   Usage:  evac [mapfile]     (default map file: building.map)
// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
    glutInit(&argc, argv);                   // removes GLUT's own args from argv
    // GLUT_DEPTH: the 3D view needs a depth (z) buffer.
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
    glutInitWindowSize(WORLD_W * 3 / 2, WORLD_H * 3 / 2);   // 960 x 876, scale 1.5
    glutCreateWindow("Disaster Evacuation Simulator - Phase 5: Advanced Features");
    glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_GLUTMAINLOOP_RETURNS);

    if (argc > 1) {
        app.ed.mapFile = argv[1];
        doLoad();
        if (app.ed.statusIsError) {          // bad file on the command line
            std::string err = app.ed.status;
            doSample();
            setStatus(err + " - showing sample instead", true);
        }
    } else {
        doSample();
        setStatus("Sample building loaded. Edit with the mouse, press Space to start the evacuation.");
    }

    glutDisplayFunc(onDisplay);
    glutReshapeFunc(onReshape);
    glutKeyboardFunc(onKeyboard);
    glutMouseFunc(onMouse);
    glutMotionFunc(onMotion);
    glutPassiveMotionFunc(onPassiveMotion);
    glutEntryFunc(onEntry);
    glutMenuStatusFunc(onMenuStatus);
    glutSpecialFunc(onSpecial);
    glutMouseWheelFunc(onMouseWheel);
    createMenus();

    // Simulation clock: separate from drawing (see onTimer).
    app.lastTimeMs = glutGet(GLUT_ELAPSED_TIME);
    glutTimerFunc(FRAME_MS, onTimer, 0);

    glutMainLoop();
    return 0;
}
