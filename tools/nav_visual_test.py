"""CPU visual-selection regressions using production graph/flood code.

Exercises the directed Dijkstra flood, generation-stamped scratch reuse,
disconnected adjacency, one-way drop transitions, and graph-distance budget.
"""
import unittest
from pathlib import Path

import nav_door_test as doors

ROOT = Path(__file__).resolve().parent.parent
ENGINE = (ROOT / "Unibox/src/Features/NavBotV2/NavEngineV2.cpp").read_text()


def visual_source():
    source = doors.production_source()
    marker = " std::unique_ptr<NavV2AttachedRuntime_t> m_pAttachedRuntime;"
    assert source.count(marker) == 1
    source = source.replace(marker, marker + "\n struct VisualCache_t;\n std::unique_ptr<VisualCache_t> m_pVisualCache;\n void BuildVisualSelection(const CNavEngineV2&, uint32_t, const Vector&, float);", 1)
    source += "\nconstexpr uint8_t kRenderJump=4,kRenderDuckJump=5,kRenderDrop=6,kRenderCutGhost=7;\n"
    source += doors.fundamentals.excerpt(ENGINE, "struct CNavEngineV2::VisualCache_t", "CNavEngineV2::CNavEngineV2() = default;")
    source += doors.fundamentals.excerpt(ENGINE, "static uint8_t NavV2VisualStyle(", "void CNavEngineV2::ClearVisualEntries()")
    source += doors.fundamentals.excerpt(ENGINE, "void CNavEngineV2::UpdateHardHazardRevision()", "void CNavEngineV2::RefreshDynamicHazards()")
    source += doors.fundamentals.excerpt(ENGINE, "void CNavEngineV2::BuildVisualSelection(", "void CNavEngineV2::UpdateVisualCache(")
    source += r'''
static CNavEngineV2 MakeDirectedGraph() {
    CNavEngineV2 g;
    NavV2Tile_t tile;
    tile.m_vTris = {
        {{0,0,0},{200,0,0},{0,200,0},kNavV2AreaStand},
        {{300,0,0},{500,0,0},{300,200,0},kNavV2AreaStand},
        {{300,0,-200},{500,0,-200},{300,200,-200},kNavV2AreaStand},
        {{900,0,0},{1100,0,0},{900,200,0},kNavV2AreaStand},
    };
    g.m_vTiles = {tile};
    g.m_vNodeTile = {0,0,0,0};
    g.m_vNodeTri = {0,1,2,3};
    g.m_vNodeTier = {0,0,0,0};
    g.m_vNodeKeep = {1,1,1,1};
    g.m_uNodeCount = 4;
    g.m_offsets = {0,1,2,2,2};
    // 0 -> 1 walk portal (midpoint 250,100,0), then 1 -> 2 one-way drop.
    g.m_arcs = {
        {1,{250,0,0},{250,200,0},0},
        {2,{300,100,0},{300,100,-200},kNavV2LinkDrop},
    };
    g.m_pVisualCache = std::make_unique<CNavEngineV2::VisualCache_t>();
    return g;
}

static void Select(CNavEngineV2& g, uint32_t sourceNode, Vector sourcePoint, float drawDistance) {
    g.m_pVisualCache->m_vSelection.clear();
    g.BuildVisualSelection(g, sourceNode, sourcePoint, drawDistance);
}

int main() {
    auto g = MakeDirectedGraph();
    // Disconnected adjacent island must not appear when visible through graph distance only.
    Select(g, 0, {0,0,0}, 0.f);
    assert(g.m_pVisualCache->m_vSelection.size() == 3);
    assert(g.m_pVisualCache->m_vSelection[0].m_uNode == 0);
    assert(g.m_pVisualCache->m_vSelection[1].m_uNode == 1);
    assert(g.m_pVisualCache->m_vSelection[2].m_uNode == 2);
    for (const auto& sel : g.m_pVisualCache->m_vSelection) assert(sel.m_uNode != 3);
    assert(g.m_pVisualCache->m_vSelection[0].m_flDistance == 0.f);
    assert(g.m_pVisualCache->m_vSelection[1].m_flDistance > 250.f);
    assert(g.m_pVisualCache->m_vSelection[2].m_flDistance > g.m_pVisualCache->m_vSelection[1].m_flDistance);

    // Graph distance budget stops expansion before the drop destination.
    Select(g, 0, {0,0,0}, 300.f);
    assert(g.m_pVisualCache->m_vSelection.size() == 2);
    Select(g, 0, {0,0,0}, 200.f);
    assert(g.m_pVisualCache->m_vSelection.size() == 1);

    // One-way drop is directed: from the lower platform, upper platforms are absent.
    Select(g, 2, {300,100,-200}, 0.f);
    assert(g.m_pVisualCache->m_vSelection.size() == 1);
    assert(g.m_pVisualCache->m_vSelection[0].m_uNode == 2);
    // From the middle platform the drop destination is reachable, but the source above is not.
    Select(g, 1, {300,100,0}, 0.f);
    assert(g.m_pVisualCache->m_vSelection.size() == 2);
    assert(g.m_pVisualCache->m_vSelection[0].m_uNode == 1);
    assert(g.m_pVisualCache->m_vSelection[1].m_uNode == 2);

    // Generation-stamped scratch reuses storage across floods and never leaks old selections.
    const size_t states = g.m_pVisualCache->m_vStateStamp.capacity();
    for (int i = 0; i < 32; ++i) Select(g, 2, {300,100,-200}, 0.f);
    assert(g.m_pVisualCache->m_vSelection.size() == 1);
    assert(g.m_pVisualCache->m_vStateStamp.capacity() >= states);
    assert(g.m_pVisualCache->m_uFloods == 37);
    assert(g.m_pVisualCache->m_uBudgetHit == 0);
    // Hard hazards block visual traversal at the destination center, matching routing.
    auto h = MakeDirectedGraph();
    h.m_iLocalTeam = 2;
    Select(h, 0, {0,0,0}, 0.f);
    const std::vector<float> baselineDistances = [&]() {
        std::vector<float> out;
        for (const auto& sel : h.m_pVisualCache->m_vSelection) out.push_back(sel.m_flDistance);
        return out;
    }();
    assert(baselineDistances.size() == 3);
    CNavEngineV2::NavV2HazardBox_t middle{ {300,0,-1}, {500,200,1}, std::numeric_limits<float>::infinity(), 0 };
    h.m_vStaticHazards.push_back(middle);
    Select(h, 0, {0,0,0}, 0.f);
    assert(h.m_pVisualCache->m_vSelection.size() == 1 && h.m_pVisualCache->m_vSelection[0].m_uNode == 0);
    h.m_vStaticHazards[0].m_flCost = 25.f;
    Select(h, 0, {0,0,0}, 0.f);
    assert(h.m_pVisualCache->m_vSelection.size() == 3);
    for (size_t i = 0; i < 3; ++i)
        assert(h.m_pVisualCache->m_vSelection[i].m_flDistance == baselineDistances[i]);
    h.m_vStaticHazards[0].m_flCost = std::numeric_limits<float>::infinity();
    h.m_vStaticHazards[0].m_iTeamMask = 1 << 3;
    h.m_iLocalTeam = 2;
    Select(h, 0, {0,0,0}, 0.f);
    assert(h.m_pVisualCache->m_vSelection.size() == 3);
    h.m_iLocalTeam = 3;
    Select(h, 0, {0,0,0}, 0.f);
    assert(h.m_pVisualCache->m_vSelection.size() == 1);
    auto r = MakeDirectedGraph();
    r.m_vStaticHazards.push_back(middle);
    r.UpdateHardHazardRevision();
    const uint64_t rev0 = r.m_uHardHazardRevision;
    r.m_vStaticHazards.push_back({ {900,0,-1}, {1100,200,1}, std::numeric_limits<float>::infinity(), 0 });
    r.UpdateHardHazardRevision();
    const uint64_t rev1 = r.m_uHardHazardRevision;
    assert(rev1 > rev0);
    std::swap(r.m_vStaticHazards[0], r.m_vStaticHazards[1]);
    r.UpdateHardHazardRevision();
    assert(r.m_uHardHazardRevision == rev1);
    r.m_vDynamicHazards.push_back(middle);
    r.UpdateHardHazardRevision();
    const uint64_t rev2 = r.m_uHardHazardRevision;
    assert(rev2 > rev1);
    r.m_vDynamicHazards.clear();
    r.UpdateHardHazardRevision();
    const uint64_t rev3 = r.m_uHardHazardRevision;
    assert(rev3 > rev2);
    r.m_vStaticHazards[0].m_flCost = 5.f;
    r.m_vStaticHazards[1].m_flCost = 5.f;
    r.UpdateHardHazardRevision();
    assert(r.m_uHardHazardRevision > rev3);
    std::cout << "PASS visual selection: directed drop, disconnected island, distance budget, coherent scratch, hard hazards" << std::endl;
}
'''
    return source


class VisualTests(unittest.TestCase):
    def test_directed_visual_selection(self):
        doors.compile_clipped(visual_source())
        self.assertIn('c.m_uHardHazardRevision != m_uHardHazardRevision || c.m_iHazardTeam != m_iLocalTeam', ENGINE)
        self.assertIn('NavV2HazardCost(m_vStaticHazards, m_vDynamicHazards, m_iLocalTeam, vDestCenter)', ENGINE)
        self.assertIn('ClearVisualEntries();', ENGINE[ENGINE.index('else if (c.m_uHardHazardRevision'):ENGINE.index('const bool bOverlayDirty = m_bVisualOverlayDirty;')])

    def test_publish_visual_snapshot_ghost_cache(self):
        src = '#include <bit>\n#include <filesystem>\n#include <mutex>\n#include "clipper2/clipper.h"\n' + doors.production_source()
        old_floor = "struct NavV2Floor_t {};"
        self.assertIn(old_floor, src)
        src = src.replace(old_floor, r'''
struct NavV2Floor_t {
    Vector top{};
    float cosYaw = 1.f, sinYaw = 0.f, halfX = 0.f, halfY = 0.f, minZ = 0.f;
    bool operator==(const NavV2Floor_t&) const = default;
    bool Contains(const Vector& p) const {
        if (p.z < minZ || p.z >= top.z) return false;
        const float x = p.x - top.x, y = p.y - top.y;
        return std::fabs(x * cosYaw + y * sinYaw) <= halfX && std::fabs(y * cosYaw - x * sinYaw) <= halfY;
    }
};
''', 1)
        cls_idx = src.find("class CNavEngineV2")
        self.assertGreaterEqual(cls_idx, 0)
        pre = r'''
struct NavV2RenderTri_t {
    Vector m_vA{}, m_vB{}, m_vC{};
    uint8_t m_iArea = 1;
    uint8_t m_iBoundary = 0;
};
constexpr uint8_t kRenderJump=4, kRenderDuckJump=5, kRenderDrop=6, kRenderCutGhost=7;
constexpr float kTileWorld = 480.f;
inline uint64_t HashCombine(uint64_t h, uint64_t v) {
    h ^= v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
    return h;
}
namespace NavStage {
    static std::string DirForCache(const std::string&) { return {}; }
    template <typename T> static void WriteRenderSnapshot(const std::filesystem::path&, const T&) {}
    static std::filesystem::path File(const std::string& d, const char* n) { return std::filesystem::path(d) / n; }
}
namespace Vars { namespace Misc { namespace Movement { namespace NavEngineV2 {
    struct BoolVar { bool Value = true; };
    inline BoolVar Animate;
}}}}
struct MovableDummyMutex { void lock() {} void unlock() {} };
'''
        src = src[:cls_idx] + pre + src[cls_idx:]
        marker = " std::unique_ptr<NavV2AttachedRuntime_t> m_pAttachedRuntime;"
        self.assertEqual(src.count(marker), 1)
        src = src.replace(marker, marker + r'''
    struct NavV2RenderSnapshot_t {
        std::vector<NavV2RenderTri_t> m_vTris{};
        std::vector<std::pair<Vector, Vector>> m_vLinkEdges{};
        size_t m_uSurfaceCount = 0;
        bool m_bFiltered = false;
        uint64_t m_uGeneration = 0;
    };
    struct VisualCache_t;
    std::unique_ptr<VisualCache_t> m_pVisualCache;
    MovableDummyMutex m_tSnapshotMutex;
    std::shared_ptr<const NavV2RenderSnapshot_t> m_pRenderSnapshot;
    std::string m_sCachePath;
    void ClearVisualEntries();
    void PublishVisualSnapshot(const CNavEngineV2& graph);
''', 1)
        src += doors.fundamentals.excerpt(ENGINE, "struct CNavEngineV2::VisualCache_t", "CNavEngineV2::CNavEngineV2() = default;")
        src += doors.fundamentals.excerpt(ENGINE, "static void LiftFloorTriangles(", "static Vector NavV2TriangleBarycentricXY(")
        src += doors.fundamentals.excerpt(ENGINE, "void CNavEngineV2::ClearVisualEntries()", "void CNavEngineV2::ClearVisualCache()")
        pub = doors.fundamentals.excerpt(ENGINE, "void CNavEngineV2::PublishVisualSnapshot(", "void CNavEngineV2::RenderImGui(")
        pub = pub.replace("std::lock_guard<std::mutex> lock(m_tSnapshotMutex);", "std::lock_guard<MovableDummyMutex> lock(m_tSnapshotMutex);")
        src += pub
        src += r'''
static std::vector<NavV2RenderTri_t> ExtractGhosts(const CNavEngineV2& g) {
    std::vector<NavV2RenderTri_t> out;
    if (!g.m_pRenderSnapshot) return out;
    for (const auto& t : g.m_pRenderSnapshot->m_vTris)
        if (t.m_iArea == kRenderCutGhost) out.push_back(t);
    return out;
}
static void AssertGhostsEqual(const std::vector<NavV2RenderTri_t>& a, const std::vector<NavV2RenderTri_t>& b) {
    assert(a.size() == b.size());
    for (size_t i = 0; i < a.size(); ++i) {
        assert(a[i].m_iArea == b[i].m_iArea);
        assert(a[i].m_iBoundary == b[i].m_iBoundary);
        assert(std::fabs(a[i].m_vA.x - b[i].m_vA.x) < 1e-4f && std::fabs(a[i].m_vA.y - b[i].m_vA.y) < 1e-4f && std::fabs(a[i].m_vA.z - b[i].m_vA.z) < 1e-4f);
        assert(std::fabs(a[i].m_vB.x - b[i].m_vB.x) < 1e-4f && std::fabs(a[i].m_vB.y - b[i].m_vB.y) < 1e-4f && std::fabs(a[i].m_vB.z - b[i].m_vB.z) < 1e-4f);
        assert(std::fabs(a[i].m_vC.x - b[i].m_vC.x) < 1e-4f && std::fabs(a[i].m_vC.y - b[i].m_vC.y) < 1e-4f && std::fabs(a[i].m_vC.z - b[i].m_vC.z) < 1e-4f);
    }
}
int main() {
    CNavEngineV2 g, cutA, cutB;
    g.m_cutGraph.reset(&cutA, [](CNavEngineV2*){});
    g.m_revision = 1;
    NavV2Tile_t tile;
    tile.m_iTx = 0; tile.m_iTy = 0; tile.m_uNodeBase = 0;
    tile.m_vTris.push_back({{0,0,0},{400,0,0},{0,400,0},kNavV2AreaStand});
    g.m_vTiles = { tile };
    g.m_pVisualCache = std::make_unique<CNavEngineV2::VisualCache_t>();
    auto& c = *g.m_pVisualCache;
    CNavEngineV2::VisualCache_t::Entry_t e{};
    e.m_tBase = {{0,0,0},{200,0,0},{0,200,0},kNavV2AreaStand};
    e.m_iStyle = kNavV2AreaStand; e.m_iBoundary = 7;
    e.m_vPivotBary = {1.f/3.f, 1.f/3.f, 1.f/3.f};
    e.m_flProgress = 0.25f; e.m_flTarget = 1.0f; e.m_bSelected = true;
    c.m_mEntries[0] = e;
    c.m_bLinksDirty = false;
    g.m_cuts = { {{50,50,-20},{120,120,20}}, {{9000,9000,-20},{9100,9100,20}} };

    // 1. Fresh vs cached across animation progress (exact geometry + boundary flags).
    g.PublishVisualSnapshot(g);
    const auto fresh1 = ExtractGhosts(g);
    assert(c.m_bGhostCacheValid && fresh1.size() >= 2);
    c.m_mEntries[0].m_flProgress = 0.85f;
    g.m_vTiles[0].m_vTris[0] = {{0,0,50},{400,0,50},{0,400,50},kNavV2AreaStand}; // prove cache hit
    g.PublishVisualSnapshot(g);
    AssertGhostsEqual(ExtractGhosts(g), fresh1);
    g.m_vTiles[0].m_vTris[0] = {{0,0,0},{400,0,0},{0,400,0},kNavV2AreaStand};
    c.m_bGhostCacheValid = false; // forced fresh rebuild matches cached
    g.PublishVisualSnapshot(g);
    AssertGhostsEqual(ExtractGhosts(g), fresh1);

    // 2. Cut box change (same revision, same cut count) invalidates cache.
    g.m_cuts[0] = {{80,80,-20},{150,150,20}};
    g.PublishVisualSnapshot(g);
    const auto cachedCut = ExtractGhosts(g);
    c.m_bGhostCacheValid = false;
    g.PublishVisualSnapshot(g);
    AssertGhostsEqual(cachedCut, ExtractGhosts(g));
    assert(cachedCut.size() >= 2 && std::fabs(cachedCut[0].m_vA.x - fresh1[0].m_vA.x) > 1.f);

    // 3. Floor revision bump matches forced fresh rebuild including split boundary flags.
    NavV2Floor_t floor{};
    floor.top = {110, 110, 16}; floor.cosYaw = 1.f; floor.sinYaw = 0.f; floor.halfX = 20.f; floor.halfY = 20.f; floor.minZ = -8.f;
    g.m_floors = { floor };
    g.m_revision = 2;
    g.PublishVisualSnapshot(g);
    const auto cachedFloor = ExtractGhosts(g);
    c.m_bGhostCacheValid = false;
    g.PublishVisualSnapshot(g);
    AssertGhostsEqual(cachedFloor, ExtractGhosts(g));
    assert(cachedFloor.size() > cachedCut.size());

    // 4. Graph replacement invalidates cache even with identical revision and cuts.
    g.m_cutGraph.reset(&cutB, [](CNavEngineV2*){});
    g.m_vTiles[0].m_vTris[0] = {{0,0,4},{400,0,4},{0,400,4},kNavV2AreaStand};
    g.PublishVisualSnapshot(g);
    const auto cachedGraphSwap = ExtractGhosts(g);
    c.m_bGhostCacheValid = false;
    g.PublishVisualSnapshot(g);
    AssertGhostsEqual(cachedGraphSwap, ExtractGhosts(g));
    assert(cachedGraphSwap.size() == cachedFloor.size());
    bool sawZShift = false;
    for (size_t i = 0; i < cachedGraphSwap.size(); ++i)
        if (std::fabs(cachedGraphSwap[i].m_vA.z - cachedFloor[i].m_vA.z) > 1.f
            || std::fabs(cachedGraphSwap[i].m_vB.z - cachedFloor[i].m_vB.z) > 1.f
            || std::fabs(cachedGraphSwap[i].m_vC.z - cachedFloor[i].m_vC.z) > 1.f)
            sawZShift = true;
    assert(sawZShift);

    // 5. Empty-selection transition clears ghost cache cleanly.
    c.m_mEntries.clear();
    g.PublishVisualSnapshot(g);
    assert(ExtractGhosts(g).empty() && !c.m_bGhostCacheValid);

    // Restore and clear via ClearVisualEntries().
    c.m_mEntries[0] = e;
    g.PublishVisualSnapshot(g);
    assert(!ExtractGhosts(g).empty() && c.m_bGhostCacheValid);
    g.ClearVisualEntries();
    assert(!c.m_bGhostCacheValid && c.m_vCachedGhosts.empty());

    g.m_cutGraph.reset();
    std::cout << "PASS PublishVisualSnapshot ghost cache: exact geometry/boundary match vs fresh rebuild" << std::endl;
    return 0;
}
'''
        doors.compile_clipped(src)


if __name__ == "__main__":
    unittest.main()
