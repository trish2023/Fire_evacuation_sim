// =============================================================================
// batch.h  -  Headless (no rendering) runs and the A/B layout comparison.
// LAYER: SIMULATION. No OpenGL here (Rule 1).
//
// A headless run uses exactly the same FireSystem + AgentSystem as the
// interactive simulation, in the same order, with the same "finished" rule,
// but in a plain loop: no timer, no window, no drawing. So it runs thousands
// of ticks in milliseconds.
// =============================================================================
#pragma once

#include <string>
#include <vector>
#include "agents.h"
#include "fire.h"
#include "grid.h"

// The single definition of "the run is over" (used by main.cpp too):
// nobody is walking AND (nobody is trapped OR the fire has stopped growing).
bool runFinished(const AgentSystem& agents, const FireSystem& fire);

struct RunResult {
    unsigned fireSeed = 0, peopleSeed = 0;
    int   ticks = 0;            // tick on which the run ended
    float evacTimeSec = 0.0f;   // time of the LAST escape (0 if nobody escaped)
    int   total = 0, escaped = 0, trapped = 0, lost = 0;
    bool  timedOut = false;     // hit cfg::COMPARE_MAX_TICKS
};

// One complete run without rendering. `layout` is copied (not modified).
RunResult runHeadless(const Grid& layout, const std::vector<CellPos>& people,
                      int fireLevel, unsigned fireSeed, unsigned peopleSeed, int maxTicks);

struct LayoutSummary {
    std::string name;
    std::vector<RunResult> runs;
    float avgEvacSec = 0.0f;    // averaged over runs where someone escaped
    float avgEscaped = 0.0f, avgTrapped = 0.0f, avgLost = 0.0f;
    int   timeouts = 0;
};

struct CompareResult {
    LayoutSummary a, b;
    int  people = 0;            // people used in both layouts
    int  skippedPeople = 0;     // A's people whose cell is not floor in B (left out of both)
    int  skippedFires = 0;      // A's fire cells that are walls/exits in B
    int  runs = 0;
    int  fireLevel = 0;
    bool valid = false;
};

// Compares layout A and layout B with the SAME starting conditions:
//   * the same people cells (A's people; those that would stand on a wall
//     or exit in B are left out of BOTH runs, so the counts stay equal),
//   * the same fire cells (A's fire is copied into B where B has floor),
//   * the same seeds per run i: FIRE_SEED + i*STEP, PEOPLE_SEED + i*STEP.
CompareResult compareLayouts(const Grid& layoutA, const Grid& layoutB,
                             const std::vector<CellPos>& peopleA,
                             int fireLevel, int runs);

// Writes every run plus the two averages as CSV. Returns false + err on failure.
bool writeCompareCsv(const std::string& path, const CompareResult& r, std::string& err);
