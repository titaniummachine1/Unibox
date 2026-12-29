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


if __name__ == "__main__":
    unittest.main()
