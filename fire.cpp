// =============================================================================
// fire.cpp  -  Fire spread + smoke diffusion (no OpenGL here).
// =============================================================================
#include "fire.h"

#include <cmath>
#include "config.h"

FireSystem::FireSystem() : rng(cfg::FIRE_SEED), levelIndex(cfg::DEFAULT_FIRE_LEVEL) {}

void FireSystem::reset(unsigned seed) {
    rng.seed(seed);
    quiet = 0;
}

void FireSystem::setLevel(int level) {
    if (level < 0) level = 0;
    if (level >= cfg::NUM_FIRE_LEVELS) level = cfg::NUM_FIRE_LEVELS - 1;
    levelIndex = level;
}

float FireSystem::spreadProbability() const { return cfg::FIRE_SPREAD_LEVELS[levelIndex]; }

int FireSystem::step(Grid& g) {
    int ignited = spreadFire(g);
    diffuseSmoke(g);
    quiet = (ignited > 0) ? 0 : quiet + 1;
    return ignited;
}

// Uniform number in [0,1) from the raw mt19937 output (portable: the
// distribution classes are implementation-defined, mt19937 itself is not).
static float uniform01(std::mt19937& rng) { return (rng() >> 8) * (1.0f / 16777216.0f); }

// -----------------------------------------------------------------------------
// FIRE: probabilistic cellular automaton.
// A cell can ignite if it is Empty (or an Exit, if allowed) and has n burning
// 4-neighbours in the PREVIOUS state. P = 1 - (1 - p)^n.
// Walls never burn, so fire cannot cross them. Cells are scanned in a fixed
// order and the random stream is seeded, so the same run is always identical.
// -----------------------------------------------------------------------------
int FireSystem::spreadFire(Grid& g) {
    const Grid old = g;                       // read from the copy, write into g
    const float p = spreadProbability();
    if (p <= 0.0f) return 0;

    int ignited = 0;
    for (int y = 0; y < g.height(); ++y) {
        for (int x = 0; x < g.width(); ++x) {
            CellType t = old.get(x, y);
            bool flammable = (t == CellType::Empty) ||
                             (t == CellType::Exit && cfg::EXITS_CAN_BURN);
            if (!flammable) continue;

            int n = 0;
            if (old.get(x + 1, y) == CellType::Fire) ++n;
            if (old.get(x - 1, y) == CellType::Fire) ++n;
            if (old.get(x, y + 1) == CellType::Fire) ++n;
            if (old.get(x, y - 1) == CellType::Fire) ++n;
            if (n == 0) continue;

            float pIgnite = 1.0f - std::pow(1.0f - p, (float)n);
            if (uniform01(rng) < pIgnite) {
                g.set(x, y, CellType::Fire);
                ++ignited;
            }
        }
    }
    return ignited;
}

// -----------------------------------------------------------------------------
// SMOKE: explicit diffusion (discrete heat equation), several sub-steps/tick.
//   s'(c) = s(c) + D * sum over non-wall neighbours n of (s(n) - s(c))
// Walls are skipped as neighbours -> smoke cannot pass through walls.
// Burning cells are sources (held at SMOKE_SOURCE); exits vent to outside (0).
// Each sub-step reads from a copy of the previous sub-step.
// -----------------------------------------------------------------------------
void FireSystem::diffuseSmoke(Grid& g) {
    static const int DX[4] = {1, -1, 0, 0};
    static const int DY[4] = {0, 0, 1, -1};

    for (int sub = 0; sub < cfg::SMOKE_SUBSTEPS; ++sub) {
        const Grid old = g;
        for (int y = 0; y < g.height(); ++y) {
            for (int x = 0; x < g.width(); ++x) {
                CellType t = old.get(x, y);
                if (t == CellType::Wall) { g.setSmoke(x, y, 0.0f); continue; }
                if (t == CellType::Fire) { g.setSmoke(x, y, cfg::SMOKE_SOURCE); continue; }
                if (t == CellType::Exit) { g.setSmoke(x, y, 0.0f); continue; }

                float s = old.smoke(x, y);
                float flow = 0.0f;
                for (int d = 0; d < 4; ++d) {
                    int nx = x + DX[d], ny = y + DY[d];
                    if (old.get(nx, ny) == CellType::Wall) continue;   // blocked
                    flow += old.smoke(nx, ny) - s;
                }
                float ns = s + cfg::SMOKE_DIFFUSION * flow - cfg::SMOKE_DECAY;
                if (ns < cfg::SMOKE_MIN) ns = 0.0f;
                g.setSmoke(x, y, ns);
            }
        }
    }
}
