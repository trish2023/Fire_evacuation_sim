// =============================================================================
// fire.h  -  Fire spread + smoke diffusion (cellular automaton on the Grid).
// LAYER: SIMULATION. No OpenGL here (Rule 1).
//
// Each tick is computed from a COPY of the previous state (double buffering),
// so the result never depends on the order in which cells are visited.
// =============================================================================
#pragma once

#include <random>
#include "grid.h"

class FireSystem {
public:
    FireSystem();

    // Restart the random stream (call when a run starts) -> repeatable runs.
    void reset(unsigned seed);

    // One tick: fire spread, then smoke diffusion. Returns cells ignited.
    int step(Grid& g);

    // Ticks since the fire last grew (used to detect "hazards settled").
    int quietTicks() const { return quiet; }

    // Adjustable spread probability (index into cfg::FIRE_SPREAD_LEVELS).
    void  setLevel(int level);
    int   level() const { return levelIndex; }
    float spreadProbability() const;

private:
    int  spreadFire(Grid& g);
    void diffuseSmoke(Grid& g);

    std::mt19937 rng;          // FIRE random stream (separate from people)
    int          levelIndex;
    int          quiet = 0;
};
