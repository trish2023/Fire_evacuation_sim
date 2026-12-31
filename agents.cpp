// =============================================================================
// agents.cpp  -  People: placement, A* path planning, tick-based movement,
//                reactions to fire and smoke.
// LAYER: SIMULATION. No OpenGL here (Rule 1).
// =============================================================================
#include "agents.h"

#include <algorithm>
#include <cfloat>
#include <climits>
#include <cstdlib>
#include <queue>

#include "config.h"

static bool walkable(CellType t) { return t == CellType::Empty || t == CellType::Exit; }

// =============================================================================
// A* SEARCH  (4 directions, Manhattan heuristic, multiple goals, hazard costs)
// =============================================================================
bool findPathAStar(const Grid& g, CellPos start, const std::vector<int>& occ,
                   std::vector<CellPos>& path) {
    path.clear();
    const int W = g.width(), H = g.height(), N = W * H;

    // Multiple exits: collect every exit cell; any of them is a goal.
    std::vector<CellPos> exits;
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x)
            if (g.get(x, y) == CellType::Exit) exits.push_back({x, y});
    if (exits.empty() || !g.inBounds(start.x, start.y)) return false;

    // h(n) = Manhattan distance to the NEAREST exit. With several goals the
    // minimum over goals is still admissible (never overestimates).
    auto heuristic = [&](int x, int y) {
        int best = INT_MAX;
        for (const CellPos& e : exits)
            best = std::min(best, std::abs(e.x - x) + std::abs(e.y - y));
        return (float)best;
    };

    std::vector<float> gCost(N, FLT_MAX);  // best known cost from start
    std::vector<int>   parent(N, -1);      // for path reconstruction
    std::vector<char>  closed(N, 0);       // already expanded

    // Open list = min-heap on f = g + h. Ties: smaller h first (closer to the
    // goal), then smaller cell index, so the result is fully deterministic.
    struct Node { float f, h; int idx; };
    struct Worse {
        bool operator()(const Node& a, const Node& b) const {
            if (a.f != b.f) return a.f > b.f;
            if (a.h != b.h) return a.h > b.h;
            return a.idx > b.idx;
        }
    };
    std::priority_queue<Node, std::vector<Node>, Worse> open;

    const int s = start.y * W + start.x;
    gCost[s] = 0.0f;
    open.push({heuristic(start.x, start.y), heuristic(start.x, start.y), s});

    static const int DX[4] = {0, 1, 0, -1};   // N, E, S, W (fixed order)
    static const int DY[4] = {-1, 0, 1, 0};

    while (!open.empty()) {
        Node cur = open.top();
        open.pop();
        if (closed[cur.idx]) continue;          // stale duplicate entry
        closed[cur.idx] = 1;

        const int x = cur.idx % W, y = cur.idx / W;
        if (cur.idx != s && g.get(x, y) == CellType::Exit) {
            // Goal reached: walk parents back to the start.
            for (int i = cur.idx; i != s; i = parent[i]) path.push_back({i % W, i / W});
            std::reverse(path.begin(), path.end());
            return true;
        }

        for (int d = 0; d < 4; ++d) {
            const int nx = x + DX[d], ny = y + DY[d];
            if (!g.inBounds(nx, ny)) continue;
            const CellType t = g.get(nx, ny);
            if (!walkable(t)) continue;          // walls AND fire are blocked
            const int ni = ny * W + nx;
            if (closed[ni]) continue;

            float stepCost = 1.0f;
            if (t != CellType::Exit && occ[ni] >= 0) stepCost += cfg::COST_OCCUPIED;   // congestion
            stepCost += cfg::COST_SMOKE * g.smoke(nx, ny);                            // smoke
            if (g.nearFire(nx, ny)) stepCost += cfg::COST_FIRE_ADJACENT;              // heat

            const float ng = gCost[cur.idx] + stepCost;
            if (ng < gCost[ni]) {
                gCost[ni]  = ng;
                parent[ni] = cur.idx;
                const float h = heuristic(nx, ny);
                open.push({ng + h, h, ni});
            }
        }
    }
    return false;                                // open list empty: unreachable
}

// =============================================================================
// Editor API
// =============================================================================
bool AgentSystem::occupied(int cx, int cy) const {
    for (const Agent& a : agents)
        if (a.cx == cx && a.cy == cy &&
            (a.state == AgentState::Idle || a.state == AgentState::Moving ||
             a.state == AgentState::Trapped))
            return true;
    return false;
}

bool AgentSystem::addAtCell(int cx, int cy) {
    if (occupied(cx, cy)) return false;
    Agent a;
    a.id = nextId++;
    a.cx = a.prevX = cx;
    a.cy = a.prevY = cy;
    a.state = AgentState::Idle;
    agents.push_back(a);
    return true;
}

int AgentSystem::removeAtCell(int cx, int cy) {
    size_t before = agents.size();
    agents.erase(std::remove_if(agents.begin(), agents.end(),
                                [cx, cy](const Agent& a) { return a.cx == cx && a.cy == cy; }),
                 agents.end());
    return (int)(before - agents.size());
}

void AgentSystem::clear() {
    agents.clear();
    occ.clear();
    waitTicks.clear();
    nextId = 0;
    tickCount = 0;
}

void AgentSystem::setFromCells(const std::vector<CellPos>& cells) {
    clear();
    for (const CellPos& c : cells) addAtCell(c.x, c.y);
}

std::vector<CellPos> AgentSystem::toCells() const {
    std::vector<CellPos> out;
    out.reserve(agents.size());
    for (const Agent& a : agents) out.push_back({a.cx, a.cy});
    return out;
}

// =============================================================================
// Simulation helpers
// =============================================================================
bool AgentSystem::plan(const Grid& g, Agent& a) {
    bool ok = findPathAStar(g, {a.cx, a.cy}, occ, a.path);
    a.pathIndex = 0;
    a.lastPlanTick = tickCount;
    return ok;
}

// Is the rest of the path dangerous?  mustReplan = true when a path cell is
// actually burning (the path is now impossible, replan immediately).
bool AgentSystem::pathUnsafe(const Grid& g, const Agent& a, bool& mustReplan) const {
    mustReplan = false;
    bool risky = false;
    for (size_t k = a.pathIndex; k < a.path.size(); ++k) {
        const CellPos& c = a.path[k];
        if (g.get(c.x, c.y) == CellType::Fire) { mustReplan = true; return true; }
        if (g.nearFire(c.x, c.y) || g.smoke(c.x, c.y) >= cfg::UNSAFE_SMOKE) risky = true;
    }
    return risky;
}

void AgentSystem::endAgent(Agent& a, AgentState s) {
    if (occ.size() == (size_t)GRID_W * GRID_H) {
        int ci = cellIndex(a.cx, a.cy);
        if (occ[ci] >= 0 && &agents[occ[ci]] == &a) occ[ci] = -1;   // free the cell
    }
    a.state = s;
    a.waiting = false;
    a.endTick = tickCount;
    a.path.clear();
    a.pathIndex = 0;
}

// Seeded Fisher-Yates shuffle. Written by hand (instead of std::shuffle) so the
// order is identical with every compiler: mt19937's output is fixed by the
// C++ standard, std::shuffle's use of it is not.
static void seededShuffle(std::vector<int>& v, std::mt19937& rng) {
    for (int i = (int)v.size() - 1; i > 0; --i) {
        int j = (int)(rng() % (unsigned)(i + 1));
        std::swap(v[i], v[j]);
    }
}

// =============================================================================
// Simulation
// =============================================================================
void AgentSystem::start(const Grid& g, unsigned seed) {
    rng.seed(seed);
    tickCount = 0;

    occ.assign(GRID_W * GRID_H, -1);
    waitTicks.assign(GRID_W * GRID_H, 0);
    for (int i = 0; i < (int)agents.size(); ++i) occ[cellIndex(agents[i].cx, agents[i].cy)] = i;

    for (Agent& a : agents) {
        float u = (rng() % 1001) / 1000.0f;                // 0.000 .. 1.000 (portable)
        a.speed = cfg::PERSON_MIN_SPEED + u * (cfg::PERSON_MAX_SPEED - cfg::PERSON_MIN_SPEED);
        a.progress = 0.0f;
        a.health = 1.0f;
        a.prevX = a.cx; a.prevY = a.cy;
        a.blockedTicks = 0;
        a.waiting = false;
        a.endTick = -1;
        a.retryTimer = 0;
        a.lastPlanTick = -1000;
    }

    for (Agent& a : agents) {
        if (g.get(a.cx, a.cy) == CellType::Fire) { endAgent(a, AgentState::Lost); continue; }
        if (plan(g, a)) a.state = AgentState::Moving;
        else { a.state = AgentState::Trapped; a.retryTimer = cfg::TRAPPED_RETRY_TICKS; }
    }
}

void AgentSystem::step(const Grid& g) {
    ++tickCount;

    // Remember where everyone was, so the renderer can interpolate.
    for (Agent& a : agents) { a.prevX = a.cx; a.prevY = a.cy; }

    // Fair update order: shuffled every tick with the PEOPLE random stream.
    std::vector<int> order;
    for (int i = 0; i < (int)agents.size(); ++i)
        if (agents[i].state == AgentState::Moving || agents[i].state == AgentState::Trapped)
            order.push_back(i);
    seededShuffle(order, rng);

    for (int i : order) {
        Agent& a = agents[i];
        a.waiting = false;

        // ---- 1. Hazards at the person's own cell ------------------------------
        if (g.get(a.cx, a.cy) == CellType::Fire) { endAgent(a, AgentState::Lost); continue; }
        const float smokeHere = g.smoke(a.cx, a.cy);
        if (smokeHere > cfg::SMOKE_HARMLESS_BELOW) {
            a.health -= cfg::SMOKE_DAMAGE_PER_TICK * smokeHere;
            if (a.health <= 0.0f) { a.health = 0.0f; endAgent(a, AgentState::Lost); continue; }
        }

        // ---- 2. Trapped people periodically look for a route again -------------
        if (a.state == AgentState::Trapped) {
            if (--a.retryTimer <= 0) {
                if (plan(g, a)) a.state = AgentState::Moving;
                else a.retryTimer = cfg::TRAPPED_RETRY_TICKS;
            }
            if (a.state == AgentState::Trapped) continue;
        }

        // ---- 3. Replan if the path is used up or has become unsafe ---------------
        bool needPlan = a.pathIndex >= a.path.size();
        bool mustReplan = false;
        if (!needPlan && pathUnsafe(g, a, mustReplan)) {
            // Burning path: replan now. Merely risky: replan, but not every tick
            // (the safest path may still pass near the fire).
            if (mustReplan || tickCount - a.lastPlanTick >= cfg::UNSAFE_REPLAN_COOLDOWN)
                needPlan = true;
        }
        if (needPlan && !plan(g, a)) {
            a.state = AgentState::Trapped;
            a.retryTimer = cfg::TRAPPED_RETRY_TICKS;
            continue;
        }

        // ---- 4. Movement, slowed down by smoke ------------------------------------
        float factor = 1.0f - cfg::SMOKE_SLOWDOWN * smokeHere;
        if (factor < cfg::MIN_SPEED_FACTOR) factor = cfg::MIN_SPEED_FACTOR;
        a.progress += a.speed * factor;
        if (a.progress < 1.0f) continue;                 // not ready to step yet

        CellPos next = a.path[a.pathIndex];
        const int ni = cellIndex(next.x, next.y);
        if (occ[ni] >= 0) {
            // ONE PERSON PER CELL: wait. After several blocked ticks, replan
            // (the occupied-cell cost steers the new path around the jam).
            a.waiting = true;
            ++waitTicks[cellIndex(a.cx, a.cy)];          // congestion statistics
            a.progress = 1.0f;                           // ready as soon as it frees up
            if (++a.blockedTicks >= cfg::REPLAN_AFTER_BLOCKED) {
                a.blockedTicks = 0;
                if (!plan(g, a)) { a.state = AgentState::Trapped; a.retryTimer = cfg::TRAPPED_RETRY_TICKS; }
            }
            continue;
        }

        // Move one cell.
        occ[cellIndex(a.cx, a.cy)] = -1;
        a.cx = next.x;
        a.cy = next.y;
        ++a.pathIndex;
        a.progress -= 1.0f;
        a.blockedTicks = 0;

        if (g.get(a.cx, a.cy) == CellType::Exit) endAgent(a, AgentState::Escaped);
        else occ[ni] = i;
    }
}

bool AgentSystem::anyoneMoving() const {
    for (const Agent& a : agents)
        if (a.state == AgentState::Moving || a.state == AgentState::Idle) return true;
    return false;
}

int AgentSystem::waitTicksAt(int x, int y) const {
    if (waitTicks.empty() || x < 0 || y < 0 || x >= GRID_W || y >= GRID_H) return 0;
    return waitTicks[cellIndex(x, y)];
}

int AgentSystem::maxWaitTicks() const {
    int m = 0;
    for (int v : waitTicks) m = std::max(m, v);
    return m;
}

SimStats AgentSystem::stats() const {
    SimStats s;
    s.tick = tickCount;
    s.total = (int)agents.size();
    for (const Agent& a : agents) {
        switch (a.state) {
            case AgentState::Moving:  ++s.moving; if (a.waiting) ++s.waiting; break;
            case AgentState::Escaped: ++s.escaped; break;
            case AgentState::Trapped: ++s.trapped; break;
            case AgentState::Lost:    ++s.lost;    break;
            default: break;
        }
    }
    s.remaining = s.moving + s.trapped;
    return s;
}
