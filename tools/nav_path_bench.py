import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
import nav_door_test as doors

src = doors.clipped_source() + r'''
#include <chrono>
#include <random>

int main() {
    // Build a realistic TF2-scale grid: 100x100 quads = 20,000 triangles (~59,600 directed arcs).
    constexpr int W = 100, H = 100;
    constexpr float CELL = 64.f;
    CNavEngineV2 g;
    NavV2Tile_t tile;
    tile.m_iTx = 0; tile.m_iTy = 0; tile.m_uNodeBase = 0;
    tile.m_vTris.reserve(W * H * 2);
    g.m_vNodeTile.reserve(W * H * 2);
    g.m_vNodeTri.reserve(W * H * 2);
    g.m_vNodeTier.assign(W * H * 2, 0);
    g.m_vNodeKeep.assign(W * H * 2, 1);
    g.m_vNodeComp.assign(W * H * 2, 0);
    g.m_uNodeCount = W * H * 2;

    auto triId = [&](int x, int y, int t) -> uint32_t { return uint32_t((y * W + x) * 2 + t); };
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            float x0 = x * CELL, y0 = y * CELL;
            float x1 = x0 + CELL, y1 = y0 + CELL;
            tile.m_vTris.push_back({{x0,y0,0},{x1,y0,0},{x0,y1,0},kNavV2AreaStand});
            g.m_vNodeTile.push_back(0); g.m_vNodeTri.push_back(triId(x,y,0));
            tile.m_vTris.push_back({{x1,y0,0},{x1,y1,0},{x0,y1,0},kNavV2AreaStand});
            g.m_vNodeTile.push_back(0); g.m_vNodeTri.push_back(triId(x,y,1));
        }
    }
    g.m_vTiles = { tile };
    g.m_offsets.resize(g.m_uNodeCount + 1, 0);
    g.m_arcs.reserve(g.m_uNodeCount * 3);
    for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
            float x0 = x * CELL, y0 = y * CELL;
            float x1 = x0 + CELL, y1 = y0 + CELL;
            g.m_offsets[triId(x,y,0)] = uint32_t(g.m_arcs.size());
            g.m_arcs.push_back({triId(x,y,1), {x1,y0,0}, {x0,y1,0}, 0});
            if (x > 0) g.m_arcs.push_back({triId(x-1,y,1), {x0,y1,0}, {x0,y0,0}, 0});
            if (y > 0) g.m_arcs.push_back({triId(x,y-1,1), {x0,y0,0}, {x1,y0,0}, 0});
            g.m_offsets[triId(x,y,1)] = uint32_t(g.m_arcs.size());
            g.m_arcs.push_back({triId(x,y,0), {x0,y1,0}, {x1,y0,0}, 0});
            if (x + 1 < W) g.m_arcs.push_back({triId(x+1,y,0), {x1,y0,0}, {x1,y1,0}, 0});
            if (y + 1 < H) g.m_arcs.push_back({triId(x,y+1,0), {x1,y1,0}, {x0,y1,0}, 0});
        }
    }
    g.m_offsets[g.m_uNodeCount] = uint32_t(g.m_arcs.size());
    g.BuildSpatialGrid();

    // Add 40 dynamic hazard boxes (realistic sentries + stickies + enemies footprint).
    std::mt19937 rng(12345);
    std::uniform_int_distribution<int> coord(5, W - 6);
    for (int i = 0; i < 40; ++i) {
        float hx = coord(rng) * CELL, hy = coord(rng) * CELL;
        g.m_vDynamicHazards.push_back({{hx - 128.f, hy - 128.f, -32.f}, {hx + 128.f, hy + 128.f, 128.f}, 600.f, 0});
    }
    ++g.m_uHazardCostRevision;
    auto tCache0 = std::chrono::steady_clock::now();
    auto pCache = g.GetNodeHazardCosts(g);
    auto tCache1 = std::chrono::steady_clock::now();
    const double cacheBuildUs = std::chrono::duration<double, std::micro>(tCache1 - tCache0).count();

    std::cout << "Graph: " << g.m_uNodeCount << " tris, " << g.m_arcs.size() << " arcs, "
              << g.m_vDynamicHazards.size() << " hazard boxes\n";
    std::cout << "One-time GetNodeHazardCosts build: " << cacheBuildUs << " us\n";

    std::vector<NavV2Waypoint_t> path;
    // Cold first call (allocates & zero-fills tScratch sized to m_arcs.size() + 1).
    auto tc0 = std::chrono::steady_clock::now();
    g.FindPathImpl({10*CELL+16,10*CELL+16,0}, {10*CELL+20,10*CELL+16,0}, path,
        g.m_vStaticHazards, g.m_vDynamicHazards, 2, g.m_doorAccess, nullptr, pCache.get());
    auto tc1 = std::chrono::steady_clock::now();
    std::cout << "Cold first 0-hop call (allocates tScratch): "
              << std::chrono::duration<double, std::micro>(tc1 - tc0).count() << " us\n";

    auto bench = [&](const char* label, int dx, int dy, int iters, bool useCache) {
        std::vector<double> samples;
        samples.reserve(iters);
        int ok = 0;
        for (int i = 0; i < iters; ++i) {
            int sx = 10 + (i * 7) % (W - 20 - std::abs(dx));
            int sy = 10 + (i * 11) % (H - 20 - std::abs(dy));
            Vector a{sx * CELL + 16.f, sy * CELL + 16.f, 0.f};
            Vector b{(sx + dx) * CELL + 16.f, (sy + dy) * CELL + 16.f, 0.f};
            auto t0 = std::chrono::steady_clock::now();
            bool r = g.FindPathImpl(a, b, path,
                g.m_vStaticHazards, g.m_vDynamicHazards, 2, g.m_doorAccess,
                nullptr, useCache ? pCache.get() : nullptr);
            auto t1 = std::chrono::steady_clock::now();
            if (r) ++ok;
            samples.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
        }
        std::sort(samples.begin(), samples.end());
        double sum = 0.0;
        for (double v : samples) sum += v;
        double avg = sum / samples.size();
        double p50 = samples[samples.size() / 2];
        double p95 = samples[(samples.size() * 95) / 100];
        std::cout << label << " (" << (useCache ? "O(1) cache" : "linear scan") << "): "
                  << "ok=" << ok << "/" << iters
                  << " avg=" << avg << "us p50=" << p50 << "us p95=" << p95 << "us\n";
    };

    bench("0-hop (same tri)",  0,  0, 500, true);
    bench("3-hop (~192 hu)",   2,  1, 500, true);
    bench("5-hop (~320 hu)",   3,  2, 500, true);
    bench("20-hop (~1280 hu)", 12, 8, 200, true);
    bench("60-hop (~3840 hu)", 36, 24, 100, true);

    bench("3-hop (~192 hu)",   2,  1, 500, false);
    bench("5-hop (~320 hu)",   3,  2, 500, false);
    bench("20-hop (~1280 hu)", 12, 8, 200, false);
    bench("60-hop (~3840 hu)", 36, 24, 100, false);

    return 0;
}
'''
doors.compile_clipped(src)
