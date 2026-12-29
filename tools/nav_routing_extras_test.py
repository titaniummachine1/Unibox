import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
import nav_door_test as doors

src = doors.clipped_source() + r'''
int main() {
    CNavEngineV2 g;
    NavV2Tile_t tile;
    tile.m_iTx = 0; tile.m_iTy = 0; tile.m_uNodeBase = 0;
    tile.m_vTris = {
        {{0,0,0},{100,0,0},{0,100,0},kNavV2AreaStand},           // 0: start ~ (33,33)
        {{100,0,0},{200,0,0},{100,100,0},kNavV2AreaStand},       // 1: east ~ (133,33)
        {{0,100,0},{100,100,0},{0,500,0},kNavV2AreaStand},       // 2: north (long triangle touching portal (0,100)-(100,100))
        {{900,900,0},{1000,900,0},{900,1000,0},kNavV2AreaStand}, // 3: isolated ~ (933,933)
        {{-100,0,0},{0,0,0},{-100,100,0},kNavV2AreaStand},       // 4: west ~ (-66,33)
    };
    g.m_vTiles = { tile };
    g.m_vNodeTile = {0,0,0,0,0};
    g.m_vNodeTri = {0,1,2,3,4};
    g.m_vNodeTier = {0,0,0,0,0};
    g.m_vNodeKeep = {1,1,1,1,1};
    g.m_vNodeComp = {0,0,0,1,0};
    g.m_uNodeCount = 5;
    g.m_offsets = {0, 3, 4, 5, 5, 6};
    g.m_arcs = {
        {1, {100,0,0}, {100,100,0}, 0},   // 0->1 east
        {2, {0,100,0}, {100,100,0}, 0},   // 0->2 north (longer)
        {4, {0,0,0}, {0,100,0}, 0},       // 0->4 west (closer, hard-blocked)
        {0, {100,100,0}, {100,0,0}, 0},
        {0, {100,100,0}, {0,100,0}, 0},
        {0, {0,100,0}, {0,0,0}, 0},
    };
    g.BuildSpatialGrid();
    g.m_vDynamicHazards = {{{-110,-10,-20},{10,110,20},std::numeric_limits<float>::infinity(),0}};
    g.m_revision = 3;

    // 1. ComputeCostField + SampleCostField (start at (60,20,0) so east portal (100,50) is strictly closer than north portal (50,100))
    std::vector<float> costs;
    uint32_t rev = 0;
    assert(g.ComputeCostField({60,20,0}, costs, rev));
    assert(rev == 3 && costs.size() == 5);
    float cEast = 0, cNorth = 0, cIso = 0, cWest = 0;
    assert(g.SampleCostField(costs, {130,30,0}, rev, cEast));
    assert(g.SampleCostField(costs, {10,430,0}, rev, cNorth));
    assert(cEast < cNorth);
    assert(!g.SampleCostField(costs, {930,930,0}, rev, cIso));
    assert(!g.SampleCostField(costs, {-60,30,0}, rev, cWest));
    assert(!g.SampleCostField(costs, {130,30,0}, rev + 1, cEast));

    // 1b. Early-exit target set: stopping at east node (1) leaves far node (5) untouched.
    //     Add a 2-hop node (5) attached to north (2) so early exit on {1} stops before popping (5).
    g.m_vTiles[0].m_vTris.push_back({{0,500,0},{100,500,0},{0,600,0},kNavV2AreaStand}); // 5: far north
    g.m_vNodeTile.push_back(0);
    g.m_vNodeTri.push_back(5);
    g.m_vNodeTier.push_back(0);
    g.m_vNodeKeep.push_back(1);
    g.m_vNodeComp.push_back(0);
    g.m_uNodeCount = 6;
    g.m_offsets = {0, 3, 4, 6, 6, 7, 8};
    g.m_arcs = {
        {1, {100,0,0}, {100,100,0}, 0},   // 0->1 east
        {2, {0,100,0}, {100,100,0}, 0},   // 0->2 north
        {4, {0,0,0}, {0,100,0}, 0},       // 0->4 west (hard-blocked)
        {0, {100,100,0}, {100,0,0}, 0},
        {0, {100,100,0}, {0,100,0}, 0},
        {5, {0,500,0}, {100,500,0}, 0},   // 2->5 far north
        {0, {100,0,0}, {0,0,0}, 0},
        {2, {100,500,0}, {0,500,0}, 0},
    };
    g.BuildSpatialGrid();
    {
        std::vector<float> earlyCosts;
        const uint32_t targets[] = { 1u, 1u, 999u }; // duplicate + out-of-range tolerated
        assert(g.ComputeCostFieldImpl({60,20,0}, earlyCosts, g.m_vStaticHazards, g.m_vDynamicHazards,
            g.m_iLocalTeam, g.m_doorAccess, FLT_MAX, nullptr, targets));
        assert(std::isfinite(earlyCosts[1]) && !std::isfinite(earlyCosts[5]));

        // Only out-of-range target returns cleanly without running Dijkstra.
        const uint32_t badTargets[] = { 999u };
        assert(g.ComputeCostFieldImpl({60,20,0}, earlyCosts, g.m_vStaticHazards, g.m_vDynamicHazards,
            g.m_iLocalTeam, g.m_doorAccess, FLT_MAX, nullptr, badTargets));
        assert(!std::isfinite(earlyCosts[0]));

        // src itself as target settles immediately at cost 0 without expanding neighbors.
        const uint32_t srcTargets[] = { 0u };
        assert(g.ComputeCostFieldImpl({60,20,0}, earlyCosts, g.m_vStaticHazards, g.m_vDynamicHazards,
            g.m_iLocalTeam, g.m_doorAccess, FLT_MAX, nullptr, srcTargets));
        assert(earlyCosts[0] == 0.f && !std::isfinite(earlyCosts[1]));
    }

    // 2. FindNearestPath (multi-target A*): symmetric portals from (30,30,0) (both 72.801 to midpoint),
    //    but east goal (130,30,0) has a much shorter final inside-triangle leg than north goal (10,430,0).
    //    Hard-blocked west & isolated must be skipped; picks east (index 2) with exact total cost.
    std::vector<Vector> goals = { {930,930,0}, {10,430,0}, {130,30,0}, {-60,30,0} };
    size_t picked = SIZE_MAX;
    std::vector<NavV2Waypoint_t> path;
    float bestCost = 0.f;
    assert(g.FindNearestPath({30,30,0}, goals, picked, path, bestCost));
    const float expectedEastTotal = (Vector(30,30,0) - Vector(100,50,0)).Length() + (Vector(100,50,0) - Vector(130,30,0)).Length();
    assert(picked == 2 && !path.empty() && std::fabs(bestCost - expectedEastTotal) < 1e-2f);

    // Reverse check: symmetric portals from (30,30,0), now east goal is pushed far into its triangle
    // while north goal sits right past its portal -> must pick north (index 0).
    std::vector<Vector> goals2 = { {20,120,0}, {180,10,0} };
    assert(g.FindNearestPath({30,30,0}, goals2, picked, path, bestCost));
    const float expectedNorth2 = (Vector(30,30,0) - Vector(50,100,0)).Length() + (Vector(50,100,0) - Vector(20,120,0)).Length();
    assert(picked == 0 && std::fabs(bestCost - expectedNorth2) < 1e-2f);

    // Same-triangle multi-goal check: two goals on tri 0 (src), picks the closer one.
    std::vector<Vector> goals3 = { {90,5,0}, {35,30,0} };
    assert(g.FindNearestPath({30,30,0}, goals3, picked, path, bestCost));
    assert(picked == 1 && std::fabs(bestCost - 5.f) < 1e-2f);

    // 3. ValidateCorridor: east passes, west fails (hard hazard), off-mesh fails, closed door fails.
    std::vector<NavV2Waypoint_t> eastWps = { {{130,30,0}, {}, 0, false, 0, 0} };
    std::vector<NavV2Waypoint_t> westWps = { {{-60,30,0}, {}, 0, false, 0, 0} };
    std::vector<NavV2Waypoint_t> offMeshWps = { {{500,500,0}, {}, 0, false, 0, 0} };
    assert(g.ValidateCorridor({30,30,0}, eastWps));
    assert(!g.ValidateCorridor({30,30,0}, westWps));
    assert(!g.ValidateCorridor({30,30,0}, offMeshWps));

    CNavEngineV2::ActiveDoorway_t door{};
    door.doorIndex = 0;
    door.geometry.center = {100, 50, 0};
    door.geometry.normal = {1, 0, 0};
    door.geometry.pane = {{95,-10,-20},{105,110,100}};
    g.m_activeDoors = { door };
    assert(!g.ValidateCorridor({30,30,0}, eastWps));

    // 4. GetNodeHazardCosts cache: pointer reuse on steady state, invalidates on revision/team change,
    //    exact match for hard (+inf) and soft cost boxes.
    {
        g.m_iLocalTeam = 2;
        g.m_vDynamicHazards = {{{-110,-10,-20},{10,110,20},std::numeric_limits<float>::infinity(),0},
                               {{100,-10,-20},{200,110,20},400.f,1u << 2}};
        ++g.m_uHazardCostRevision;
        auto h1 = g.GetNodeHazardCosts(g);
        auto h2 = g.GetNodeHazardCosts(g);
        assert(h1 && h1 == h2);
        assert(!std::isfinite((*h1)[4]) && (*h1)[1] == 400.f && (*h1)[0] == 0.f);
        // Changing team excludes team-2-only box on node 1.
        g.m_iLocalTeam = 3;
        auto h3 = g.GetNodeHazardCosts(g);
        assert(h3 && h3 != h1 && (*h3)[1] == 0.f && !std::isfinite((*h3)[4]));
        // Clearing hazards returns nullptr cleanly.
        g.m_vDynamicHazards.clear();
        ++g.m_uHazardCostRevision;
        assert(!g.GetNodeHazardCosts(g));
    }

    // 5. HasNavmeshNear ignores closer pruned (unkept) triangles instead of falsely returning false!
    {
        g.m_vTiles[0].m_vTris.push_back({{20,20,0},{40,20,0},{20,40,0},kNavV2AreaStand}); // 6: pruned directly under (25,25,0)
        g.m_vNodeTile.push_back(0);
        g.m_vNodeTri.push_back(6);
        g.m_vNodeTier.push_back(0);
        g.m_vNodeKeep.push_back(0); // pruned!
        g.m_vNodeComp.push_back(99);
        g.m_uNodeCount = 7;
        g.m_offsets.push_back(g.m_offsets.back());
        g.BuildSpatialGrid();
        uint32_t hitNode = kNavV2NoNode;
        Vector hitPt{};
        float hitDist = 0.f;
        assert(g.QueryNearestSurface(25.f, 25.f, -96.f, 96.f, 96.f, kNavV2NoNode, hitNode, hitPt, hitDist, {}, true));
        assert(g.m_vNodeKeep[hitNode] == 1);
    }

    // 6. Tight XY snap (48 hu): a goal just past the eroded edge clips cleanly;
    //    a point far past a cut/edge (110+ hu) fails closed so blocked regions stay unreachable.
    {
        g.m_activeDoors.clear();
        std::vector<NavV2Waypoint_t> clipPath;
        assert(g.FindPath({30,30,0}, {210,30,0}, clipPath) && !clipPath.empty()); // ~28 hu from hypotenuse (190,10) -> clips!
        assert(clipPath.back().pos.x <= 200.1f);
        assert(!g.FindPath({30,30,0}, {280,30,0}, clipPath)); // 110 hu past edge/cut -> fails closed!
        assert(!g.FindPath({30,30,0}, {700,30,0}, clipPath)); // 500+ hu outside -> rejected!
    }

    // 7. Crouch (1.5x) vs Stand detour cost + dynamic hazard detour & recovery.
    //    Two parallel corridors from 0 (start) -> 3 (goal):
    //      - North (node 1): crouch, length = 200 -> weighted cost ~300
    //      - South (node 2): stand,  length = 240 -> weighted cost ~240 (preferred!)
    //    When south stand corridor is hard-blocked by a sentry/sticky hazard,
    //    route must detour through north crouch corridor (and mark crouch=true).
    //    Clearing the hazard restores the cheaper stand corridor.
    {
        CNavEngineV2 m;
        NavV2Tile_t mt;
        mt.m_iTx = 0; mt.m_iTy = 0; mt.m_uNodeBase = 0;
        mt.m_vTris = {
            {{ -50, -40, 0}, {  50, -40, 0}, {   0,  40, 0}, kNavV2AreaStand},  // 0: start
            {{  50,  40, 0}, { 150,  40, 0}, { 100, 110, 0}, kNavV2AreaCrouch}, // 1: crouch shortcut (north)
            {{  50,-110, 0}, { 150,-110, 0}, { 100, -40, 0}, kNavV2AreaStand},  // 2: stand detour (south)
            {{ 150, -40, 0}, { 250, -40, 0}, { 200,  40, 0}, kNavV2AreaStand},  // 3: goal
        };
        m.m_vTiles = { mt };
        m.m_vNodeTile = {0,0,0,0};
        m.m_vNodeTri  = {0,1,2,3};
        m.m_vNodeTier = {0,0,0,0};
        m.m_vNodeKeep = {1,1,1,1};
        m.m_vNodeComp = {0,0,0,0};
        m.m_uNodeCount = 4;
        // Distinct entry (x=60) and exit (x=140) portals give an 80 hu tunnel:
        //   crouch total = |(0,0)-(60,40)| + 80*1.5 + |(140,40)-(200,0)| = 72.1 + 120.0 + 72.1 = 264.2
        //   stand  total = |(0,0)-(60,-55)| + 80*1.0 + |(140,-55)-(200,0)| = 81.4 + 80.0 + 81.4 = 242.8 (cheaper!)
        m.m_offsets = {0, 2, 3, 4, 4};
        m.m_arcs = {
            {1, { 60,  20, 0}, { 60,  60, 0}, 0}, // 0->1 crouch entry (mid 60,40)
            {2, { 60, -75, 0}, { 60, -35, 0}, 0}, // 0->2 stand entry  (mid 60,-55)
            {3, {140,  20, 0}, {140,  60, 0}, 0}, // 1->3 crouch exit  (mid 140,40)
            {3, {140, -75, 0}, {140, -35, 0}, 0}, // 2->3 stand exit   (mid 140,-55)
        };
        m.BuildSpatialGrid();

        std::vector<NavV2Waypoint_t> p;
        auto hasCrouch = [](const std::vector<NavV2Waypoint_t>& wps) {
            for (const auto& w : wps) if (w.crouch) return true;
            return false;
        };
        // Normal: stand corridor wins (cheaper than 1.5x crouch shortcut).
        assert(m.FindPath({0,0,0}, {200,0,0}, p) && !p.empty() && !hasCrouch(p));

        // Block south stand corridor with a hard sentry/sticky hazard -> detours through crouch!
        m.m_vDynamicHazards = {{{50,-120,-20},{160,-30,80},std::numeric_limits<float>::infinity(),0}};
        ++m.m_uHazardCostRevision;
        assert(m.FindPath({0,0,0}, {200,0,0}, p) && !p.empty() && hasCrouch(p));

        // Clear hazard -> restores cheaper stand corridor immediately.
        m.m_vDynamicHazards.clear();
        ++m.m_uHazardCostRevision;
        assert(m.FindPath({0,0,0}, {200,0,0}, p) && !p.empty() && !hasCrouch(p));
    }

    // 8. Elevated objective (97 hu above rail, like payload cart) + disconnected pedestal fallback.
    {
        CNavEngineV2 e;
        NavV2Tile_t et;
        et.m_iTx = 0; et.m_iTy = 0; et.m_uNodeBase = 0;
        et.m_vTris = {
            {{  0,   0,  0}, {100,   0,  0}, {  0, 100,  0}, kNavV2AreaStand}, // 0: playable floor (comp 0)
            {{ 20,  20, 40}, { 60,  20, 40}, { 20,  60, 40}, kNavV2AreaStand}, // 1: disconnected decorative pedestal (comp 1)
        };
        e.m_vTiles = { et };
        e.m_vNodeTile = {0,0};
        e.m_vNodeTri  = {0,1};
        e.m_vNodeTier = {0,0};
        e.m_vNodeKeep = {1,1};
        e.m_vNodeComp = {0,1};
        e.m_uNodeCount = 2;
        e.m_offsets = {0, 0, 0};
        e.BuildSpatialGrid();

        std::vector<NavV2Waypoint_t> p;
        // Elevated goal 97 hu above floor snaps down cleanly (72 -> 256 hu Z drop fallback).
        assert(e.FindPath({10,10,0}, {80,10,97}, p) && !p.empty() && std::fabs(p.back().pos.z) < 1.f);
        // Goal on disconnected pedestal falls back to closest playable comp-0 floor.
        assert(e.FindPath({10,10,0}, {30,30,40}, p) && !p.empty() && std::fabs(p.back().pos.z) < 1.f);
    }

    // 9. One-way drop link routes downward cleanly, never upward.
    {
        CNavEngineV2 d;
        NavV2Tile_t dt;
        dt.m_iTx = 0; dt.m_iTy = 0; dt.m_uNodeBase = 0;
        dt.m_vTris = {
            {{  0,  0, 150}, {100,  0, 150}, {  0, 100, 150}, kNavV2AreaStand}, // 0: upper ledge
            {{120,  0,   0}, {220,  0,   0}, {120, 100,   0}, kNavV2AreaStand}, // 1: lower pit
        };
        d.m_vTiles = { dt };
        d.m_vNodeTile = {0,0};
        d.m_vNodeTri  = {0,1};
        d.m_vNodeTier = {0,0};
        d.m_vNodeKeep = {1,1};
        d.m_vNodeComp = {0,0};
        d.m_uNodeCount = 2;
        d.m_offsets = {0, 1, 1};
        d.m_arcs = {
            {1, {80, 15, 150}, {130, 15, 0}, kNavV2LinkDrop}, // 0->1 one-way drop ONLY
        };
        d.BuildSpatialGrid();

        std::vector<NavV2Waypoint_t> p;
        assert(d.FindPath({20,20,150}, {150,20,0}, p) && !p.empty());
        assert(std::any_of(p.begin(), p.end(), [](const NavV2Waypoint_t& w) { return w.action == kNavV2LinkDrop; }));
        assert(!d.FindPath({150,20,0}, {20,20,150}, p));
    }

    std::cout << "PASS cost field + multi-target A* + ValidateCorridor + O(1) hazard cache + crouch/hazard/elevation/drop" << std::endl;
    return 0;
}
'''
doors.compile_clipped(src)
