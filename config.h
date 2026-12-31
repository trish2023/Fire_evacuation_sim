// =============================================================================
// config.h  -  ALL simulation tuning constants in one place.
// Change a number here, rebuild, and the whole program follows.
// (Pure constants: no OpenGL, no logic.)
// =============================================================================
#pragma once

namespace cfg {

// ---- Simulation clock -------------------------------------------------------
constexpr float TICK_SECONDS        = 0.1f;   // one tick at x1 speed (10 ticks/s)
constexpr int   FRAME_MS            = 16;     // timer period (~60 fps)
constexpr int   MAX_TICKS_PER_FRAME = 20;     // catch-up limit after a stall
constexpr float SPEEDS[]            = {0.25f, 0.5f, 1.0f, 2.0f, 4.0f, 8.0f};
constexpr int   NUM_SPEEDS          = sizeof(SPEEDS) / sizeof(SPEEDS[0]);
constexpr int   DEFAULT_SPEED_INDEX = 2;      // x1

// ---- Random streams (separate, so changing people never changes the fire) ---
constexpr unsigned FIRE_SEED   = 2024;
constexpr unsigned PEOPLE_SEED = 12345;

// ---- Fire ---------------------------------------------------------------------
// Probability that ONE burning 4-neighbour ignites a cell in one tick.
// With n burning neighbours: P(ignite) = 1 - (1 - p)^n.
constexpr float FIRE_SPREAD_LEVELS[]   = {0.0f, 0.005f, 0.01f, 0.02f, 0.03f, 0.05f, 0.08f, 0.12f};
constexpr int   NUM_FIRE_LEVELS        = sizeof(FIRE_SPREAD_LEVELS) / sizeof(FIRE_SPREAD_LEVELS[0]);
constexpr int   DEFAULT_FIRE_LEVEL     = 3;      // 0.02 per tick
constexpr bool  EXITS_CAN_BURN         = false;
// A run with only TRAPPED people left keeps going until the fire has not
// grown for this many ticks (hazards settled), so their fate plays out.
constexpr int   HAZARD_SETTLE_TICKS    = 100;

// ---- Smoke (density 0..1) -------------------------------------------------------
// Explicit diffusion: s' = s + D * sum(s_n - s) over non-wall neighbours.
// Stable only if D <= 0.25 (4 neighbours). Several sub-steps per tick make
// smoke spread much faster than fire.
constexpr float SMOKE_DIFFUSION        = 0.22f;
constexpr int   SMOKE_SUBSTEPS         = 3;
constexpr float SMOKE_SOURCE           = 1.0f;   // density held on burning cells
constexpr float SMOKE_DECAY            = 0.001f; // lost per sub-step (leaks, settling)
constexpr float SMOKE_MIN              = 0.005f; // below this treat as clean air

// ---- People ---------------------------------------------------------------------
constexpr float PERSON_MIN_SPEED       = 0.6f;   // cells per tick
constexpr float PERSON_MAX_SPEED       = 1.0f;
constexpr float SMOKE_SLOWDOWN         = 0.6f;   // speed *= 1 - 0.6 * density
constexpr float MIN_SPEED_FACTOR       = 0.35f;  // never slower than 35 % of normal
constexpr float SMOKE_DAMAGE_PER_TICK  = 0.015f; // health lost per tick at density 1
constexpr float SMOKE_HARMLESS_BELOW   = 0.15f;  // thin smoke does no damage
constexpr int   REPLAN_AFTER_BLOCKED   = 3;      // ticks waiting before replanning
constexpr int   TRAPPED_RETRY_TICKS    = 10;     // trapped people look for a route again
constexpr float UNSAFE_SMOKE           = 0.5f;   // path cell this smoky = unsafe
constexpr int   UNSAFE_REPLAN_COOLDOWN = 5;      // min ticks between "unsafe" replans

// ---- Layout comparison (Phase 5) ---------------------------------------------------
constexpr int      COMPARE_RUNS        = 10;     // seeds per layout
constexpr int      COMPARE_MAX_TICKS   = 6000;   // safety cap per headless run (10 min)
constexpr unsigned COMPARE_SEED_STEP   = 1000;   // run i uses SEED + i * STEP (run 0 = interactive seeds)
constexpr const char* COMPARE_CSV_FILE = "comparison.csv";

// ---- A* costs (base step cost = 1) ----------------------------------------------
constexpr float COST_OCCUPIED          = 4.0f;   // someone standing there
constexpr float COST_SMOKE             = 10.0f;  // multiplied by smoke density
constexpr float COST_FIRE_ADJACENT     = 6.0f;   // next to a burning cell
// Fire cells and walls are impassable.

} // namespace cfg
