// =============================================================================
// batch.cpp  -  Headless runs and layout comparison (see batch.h).
// LAYER: SIMULATION. No OpenGL here (Rule 1).
// =============================================================================
#include "batch.h"

#include <fstream>
#include "config.h"

bool runFinished(const AgentSystem& agents, const FireSystem& fire) {
    SimStats st = agents.stats();
    return !agents.anyoneMoving() &&
           (st.trapped == 0 || fire.quietTicks() >= cfg::HAZARD_SETTLE_TICKS);
}

RunResult runHeadless(const Grid& layout, const std::vector<CellPos>& people,
                      int fireLevel, unsigned fireSeed, unsigned peopleSeed, int maxTicks) {
    Grid g = layout;                 // private copy: the editor's grid is untouched
    g.clearSmoke();
    AgentSystem agents;
    agents.setFromCells(people);
    FireSystem fire;
    fire.setLevel(fireLevel);
    fire.reset(fireSeed);
    agents.start(g, peopleSeed);

    RunResult r;
    r.fireSeed = fireSeed;
    r.peopleSeed = peopleSeed;
    while (!runFinished(agents, fire)) {
        if (agents.tick() >= maxTicks) { r.timedOut = true; break; }
        fire.step(g);                // same order as the interactive loop
        agents.step(g);
    }

    SimStats st = agents.stats();
    r.ticks = st.tick;
    r.total = st.total;
    r.escaped = st.escaped;
    r.trapped = st.trapped + st.moving;   // still inside at a timeout counts as trapped
    r.lost = st.lost;
    int lastEscape = 0;
    for (const Agent& a : agents.all())
        if (a.state == AgentState::Escaped && a.endTick > lastEscape) lastEscape = a.endTick;
    r.evacTimeSec = lastEscape * cfg::TICK_SECONDS;
    return r;
}

static void summarise(LayoutSummary& s) {
    int withEscape = 0;
    float evac = 0, esc = 0, tr = 0, lo = 0;
    for (const RunResult& r : s.runs) {
        if (r.escaped > 0) { evac += r.evacTimeSec; ++withEscape; }
        esc += r.escaped; tr += r.trapped; lo += r.lost;
        if (r.timedOut) ++s.timeouts;
    }
    float n = s.runs.empty() ? 1.0f : (float)s.runs.size();
    s.avgEvacSec = withEscape ? evac / withEscape : 0.0f;
    s.avgEscaped = esc / n;
    s.avgTrapped = tr / n;
    s.avgLost = lo / n;
}

CompareResult compareLayouts(const Grid& layoutA, const Grid& layoutB,
                             const std::vector<CellPos>& peopleA,
                             int fireLevel, int runs) {
    CompareResult res;
    res.runs = runs;
    res.fireLevel = fireLevel;

    // Same fire in both layouts: copy A's burning cells into B where B has floor.
    Grid b = layoutB;
    for (int y = 0; y < GRID_H; ++y)
        for (int x = 0; x < GRID_W; ++x) {
            bool fireA = layoutA.get(x, y) == CellType::Fire;
            if (b.get(x, y) == CellType::Fire && !fireA) b.set(x, y, CellType::Empty);
            if (!fireA) continue;
            if (b.get(x, y) == CellType::Empty) b.set(x, y, CellType::Fire);
            else if (b.get(x, y) != CellType::Fire) ++res.skippedFires;
        }

    // Same people: only cells that are floor in BOTH layouts.
    std::vector<CellPos> people;
    for (const CellPos& p : peopleA) {
        if (b.get(p.x, p.y) == CellType::Empty) people.push_back(p);
        else ++res.skippedPeople;
    }
    res.people = (int)people.size();

    res.a.name = "A";
    res.b.name = "B";
    for (int i = 0; i < runs; ++i) {
        unsigned fs = cfg::FIRE_SEED + (unsigned)i * cfg::COMPARE_SEED_STEP;
        unsigned ps = cfg::PEOPLE_SEED + (unsigned)i * cfg::COMPARE_SEED_STEP;
        res.a.runs.push_back(runHeadless(layoutA, people, fireLevel, fs, ps, cfg::COMPARE_MAX_TICKS));
        res.b.runs.push_back(runHeadless(b, people, fireLevel, fs, ps, cfg::COMPARE_MAX_TICKS));
    }
    summarise(res.a);
    summarise(res.b);
    res.valid = true;
    return res;
}

bool writeCompareCsv(const std::string& path, const CompareResult& r, std::string& err) {
    std::ofstream out(path);
    if (!out) { err = "cannot open '" + path + "' for writing"; return false; }
    out << "layout,run,fire_seed,people_seed,ticks,evac_time_s,people,escaped,trapped,lost,timed_out\n";
    for (const LayoutSummary* s : {&r.a, &r.b})
        for (size_t i = 0; i < s->runs.size(); ++i) {
            const RunResult& x = s->runs[i];
            out << s->name << ',' << (i + 1) << ',' << x.fireSeed << ',' << x.peopleSeed << ','
                << x.ticks << ',' << x.evacTimeSec << ',' << x.total << ',' << x.escaped << ','
                << x.trapped << ',' << x.lost << ',' << (x.timedOut ? 1 : 0) << '\n';
        }
    out << "\nlayout,avg_evac_time_s,avg_escaped,avg_trapped,avg_lost,timeouts\n";
    for (const LayoutSummary* s : {&r.a, &r.b})
        out << s->name << ',' << s->avgEvacSec << ',' << s->avgEscaped << ','
            << s->avgTrapped << ',' << s->avgLost << ',' << s->timeouts << '\n';
    out << "\n# people," << r.people << ",skipped_people," << r.skippedPeople
        << ",skipped_fire_cells," << r.skippedFires << ",fire_level," << r.fireLevel << '\n';
    if (!out) { err = "write error on '" + path + "'"; return false; }
    return true;
}
