// =============================================================================
// agents.h  -  People in the building: placement, A* path planning, movement.
// LAYER: SIMULATION. No OpenGL here (Rule 1).
//
// Model (discrete time, one tick = one simulation step):
//   * Every person occupies exactly one cell; at most one person per cell.
//   * A person accumulates `progress += speed * smokeFactor` each tick and
//     steps one cell (4-neighbourhood) along its A* path when progress >= 1.
//   * If the next cell is occupied the person waits; after several blocked
//     ticks it replans (A* adds extra cost for occupied cells).
//   * If the remaining path becomes unsafe (fire on it, fire next to it,
//     dense smoke) the person replans.
//   * Fire in the person's cell, or too much smoke inhaled -> Lost.
//   * Reaching an exit cell = Escaped (the person leaves the grid at once).
// All tuning numbers live in config.h.
// =============================================================================
#pragma once

#include <random>
#include <vector>
#include "grid.h"

enum class AgentState {
    Idle,      // placed in the editor, simulation not started
    Moving,    // following a path (possibly waiting for a free cell)
    Escaped,   // reached an exit
    Trapped,   // alive, but no exit is reachable (retries periodically)
    Lost       // overcome by fire or smoke
};

struct Agent {
    int        id = 0;
    int        cx = 0, cy = 0;          // current cell
    int        prevX = 0, prevY = 0;    // cell at the start of the last tick (for smooth drawing)
    float      speed = 1.0f;            // normal speed, cells per tick (0 < speed <= 1)
    float      progress = 0.0f;         // movement accumulator
    float      health = 1.0f;           // 1 = unharmed, 0 = lost (smoke exposure)
    AgentState state = AgentState::Idle;
    bool       waiting = false;         // Moving but blocked by another person this tick
    std::vector<CellPos> path;          // planned cells, excluding the start, ending at an exit
    size_t     pathIndex = 0;           // next cell to enter = path[pathIndex]
    int        blockedTicks = 0;        // consecutive ticks spent waiting
    int        retryTimer = 0;          // Trapped: ticks until the next planning attempt
    int        lastPlanTick = -1000;    // tick of the last A* call
    int        endTick = -1;            // tick on which the person escaped / was lost
};

struct SimStats {
    int tick = 0;
    int total = 0;
    int moving = 0;
    int waiting = 0;                    // subset of moving
    int escaped = 0;
    int trapped = 0;
    int lost = 0;
    int remaining = 0;                  // still in the building and alive: moving + trapped
};

// A* on the 4-connected grid towards the NEAREST of several exits.
//   * Walkable cells: Empty and Exit.  Wall and Fire are blocked.
//   * Step cost into a cell = 1
//       + cfg::COST_OCCUPIED       if someone stands there (occ[cell] >= 0)
//       + cfg::COST_SMOKE * density
//       + cfg::COST_FIRE_ADJACENT  if a neighbour is burning
//   * Heuristic: Manhattan distance to the closest exit. Admissible because
//     every step costs at least 1, so A* still returns a cheapest path.
// `occ` has one entry per cell (index y*W+x), -1 = free.
// On success `path` holds the cells after `start`, ending on an exit.
bool findPathAStar(const Grid& g, CellPos start, const std::vector<int>& occ,
                   std::vector<CellPos>& path);

class AgentSystem {
public:
    // ---- Editor API (Phase 1) ------------------------------------------------
    bool addAtCell(int cx, int cy);     // false if the cell already holds someone
    int  removeAtCell(int cx, int cy);  // returns how many were removed
    bool occupied(int cx, int cy) const;
    void clear();
    int  count() const { return (int)agents.size(); }
    void                 setFromCells(const std::vector<CellPos>& cells);
    std::vector<CellPos> toCells() const;
    const std::vector<Agent>& all() const { return agents; }

    // ---- Simulation API ------------------------------------------------------
    // Seeds the PEOPLE random stream, assigns speeds, plans every path.
    void start(const Grid& g, unsigned seed);
    // Advances the people by exactly one tick (call AFTER the fire step).
    void step(const Grid& g);
    bool     anyoneMoving() const;      // is anybody still walking (or not started)?

    // Phase 5: congestion statistics - total ticks people spent WAITING
    // (blocked by another person) in each cell during this run.
    int waitTicksAt(int x, int y) const;
    int maxWaitTicks() const;
    int      tick() const { return tickCount; }
    SimStats stats() const;

private:
    bool plan(const Grid& g, Agent& a);         // A* from the agent's cell
    bool pathUnsafe(const Grid& g, const Agent& a, bool& mustReplan) const;
    void endAgent(Agent& a, AgentState s);      // Escaped / Lost: free the cell
    int  cellIndex(int x, int y) const { return y * GRID_W + x; }

    std::vector<Agent> agents;
    int                nextId = 0;
    std::vector<int>   occ;             // per cell: index into `agents`, or -1
    std::vector<int>   waitTicks;       // per cell: accumulated waiting ticks
    std::mt19937       rng;             // PEOPLE random stream (shuffle order, speeds)
    int                tickCount = 0;
};
