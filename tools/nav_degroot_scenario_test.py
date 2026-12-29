import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
import nav_door_test as doors

src = doors.clipped_source() + r'''
int main() {
    // Synthetic DeGroot-Keep + Intel + Spawn-Door map (single static component,
    // all objective gating is purely physical via Door 0/1/2).
    //
    //   [0: BLU Spawn] --(Door 0: BLU-only)-- [1: Courtyard Hub]
    //                                          /       |        \
    //                              [2: CP A]   [3: CP B]    --(Door 1: Castle Gate)-- [4: Castle / CP C]
    //                                                                                        |
    //                                                                              (Door 2: Vault Door)
    //                                                                                        |
    //                                                                                   [5: Intel] -- [6: Vault Drop]
    //
    // Note: Castle Gate / CP C (node 4) is physically CLOSER to hub (1) than CP B (node 3),
    // so a naive Euclidean picker slams into the closed gate in Phase 1.

    CNavEngineV2 g;
    NavV2Tile_t tile;
    tile.m_iTx = 0; tile.m_iTy = 0; tile.m_uNodeBase = 0;
    tile.m_vTris = {
        {{-200,  -50, 0}, {-100,  -50, 0}, {-150,   50, 0}, kNavV2AreaStand}, // 0: BLU Spawn
        {{ -50,  -50, 0}, {  50,  -50, 0}, {   0,   50, 0}, kNavV2AreaStand}, // 1: Courtyard Hub
        {{ -50,  100, 0}, {  50,  100, 0}, {   0,  200, 0}, kNavV2AreaStand}, // 2: CP A (north, close)
        {{ -50, -350, 0}, {  50, -350, 0}, {   0, -250, 0}, kNavV2AreaStand}, // 3: CP B (south, far)
        {{ 100,  -50, 0}, { 200,  -50, 0}, { 150,   50, 0}, kNavV2AreaStand}, // 4: Castle / CP C (east, CLOSER than B!)
        {{ 250,  -50, 0}, { 350,  -50, 0}, { 300,   50, 0}, kNavV2AreaStand}, // 5: Intel Room
        {{ 400,  -50, 0}, { 500,  -50, 0}, { 450,   50, 0}, kNavV2AreaStand}, // 6: Delivery Zone
    };
    g.m_vTiles = { tile };
    g.m_vNodeTile = {0,0,0,0,0,0,0};
    g.m_vNodeTri  = {0,1,2,3,4,5,6};
    g.m_vNodeTier = {0,0,0,0,0,0,0};
    g.m_vNodeKeep = {1,1,1,1,1,1,1};
    g.m_vNodeComp = {0,0,0,0,0,0,0}; // ALL in same static component!
    g.m_uNodeCount = 7;

    // 3 doors:
    //   door 0: BLU spawn gate (0 <-> 1)
    //   door 1: Castle gate (1 <-> 4), CLOSED until CP A & B captured
    //   door 2: Vault gate (4 <-> 5), CLOSED until CP C captured
    g.m_uDoorRegistryCount = 3;
    g.m_doorAccess.assign(3, {});

    auto makeArc = [&](uint32_t from, uint32_t to, Vector l, Vector r, uint32_t doorIdx = UINT32_MAX, uint8_t dirMask = 0) {
        CNavEngineV2::Arc a{};
        a.to = to;
        a.left = l;
        a.right = r;
        if (doorIdx != UINT32_MAX) {
            a.action = kNavV2LinkDoor;
            a.crossing = uint32_t(g.m_doorCrossings.size());
            g.m_doorCrossings.push_back({ doorIdx, from, to, l, r, dirMask, {} });
        }
        return a;
    };

    // Node outgoing arcs (CSR):
    // 0: ->1 (door 0, dir 0x1)
    // 1: ->0 (door 0, dir 0x2), ->2, ->3, ->4 (door 1, dir 0x1)
    // 2: ->1
    // 3: ->1
    // 4: ->1 (door 1, dir 0x2), ->5 (door 2, dir 0x1)
    // 5: ->4 (door 2, dir 0x2), ->6
    // 6: ->5
    g.m_offsets = {0, 1, 5, 6, 7, 9, 11, 12};
    g.m_arcs = {
        makeArc(0, 1, {-100,0,0}, {-50,0,0}, 0, 1u),      // 0->1 (Door 0: BLU spawn out)
        makeArc(1, 0, {-50,0,0}, {-100,0,0}, 0, 2u),      // 1->0 (Door 0: in)
        makeArc(1, 2, {-40,50,0}, {40,50,0}),             // 1->2 (CP A)
        makeArc(1, 3, {-40,-150,0}, {40,-150,0}),         // 1->3 (CP B, farther)
        makeArc(1, 4, {50,0,0}, {100,0,0}, 1, 1u),        // 1->4 (Door 1: Castle Gate)
        makeArc(2, 1, {40,50,0}, {-40,50,0}),             // 2->1
        makeArc(3, 1, {40,-150,0}, {-40,-150,0}),         // 3->1
        makeArc(4, 1, {100,0,0}, {50,0,0}, 1, 2u),        // 4->1 (Door 1)
        makeArc(4, 5, {200,0,0}, {250,0,0}, 2, 1u),       // 4->5 (Door 2: Vault)
        makeArc(5, 4, {250,0,0}, {200,0,0}, 2, 2u),       // 5->4 (Door 2)
        makeArc(5, 6, {375,-40,0}, {375,40,0}),           // 5->6 (Drop)
        makeArc(6, 5, {375,40,0}, {375,-40,0}),           // 6->5
    };
    g.BuildSpatialGrid();

    // Door geometry panes for RequiredActiveDoorways / DoorTopologyUsable / CrossesDoor
    auto makeDoorGeom = [](Vector center, float minX, float maxX) {
        CNavEngineV2::Doorway_t geom{};
        geom.center = center;
        geom.normal = {1, 0, 0};
        geom.pane = {{minX, -80, -20}, {maxX, 80, 120}};
        geom.halfWidth = 80.f;
        return geom;
    };
    g.m_doorways = {
        makeDoorGeom({-75, 0, 0}, -80, -70), // Door 0: BLU spawn
        makeDoorGeom({ 75, 0, 0},  70,  80), // Door 1: Castle Gate
        makeDoorGeom({225, 0, 0}, 220, 230), // Door 2: Vault Door
    };

    const Vector posSpawn{-150, 0, 0};
    const Vector posHub{0, 0, 0};
    const Vector posA{0, 150, 0};
    const Vector posB{0, -300, 0};
    const Vector posC{150, 0, 0};
    const Vector posIntel{300, 0, 0};
    const Vector posDrop{450, 0, 0};

    // Helper: publish exact door policy + active doorway separators (matches production DoorTopologyUsable).
    auto syncDoorState = [&](bool spawnOpenOut, bool spawnOpenIn, bool gateOpen, bool vaultOpen) {
        g.m_doorAccess[0].directions = uint8_t((spawnOpenOut ? 1u : 0u) | (spawnOpenIn ? 2u : 0u));
        g.m_doorAccess[1].directions = gateOpen ? 3u : 0u;
        g.m_doorAccess[2].directions = vaultOpen ? 3u : 0u;
        g.m_activeDoors.clear();
        for (size_t i = 0; i < g.m_doorways.size(); ++i)
            if (g.m_doorAccess[i].directions != 3u)
                g.m_activeDoors.push_back({ uint32_t(i), g.m_doorways[i] });
        ++g.m_uDoorTopologyRevision;
        g.m_uPublishedDoorTopologyRevision = g.m_uDoorTopologyRevision;
        ++g.m_revision;
    };

    // === PHASE 0: Round start (spawn open out for BLU; castle gate & vault physically closed) ===
    // All 3 CPs claim m_bCanCap = true; engine must see A & B reachable, C unreachable, and pick A.
    syncDoorState(true, false, false, false);
    std::vector<float> costs;
    uint32_t targetsABC[] = { 2u, 3u, 4u };
    assert(g.ComputeCostFieldImpl(posSpawn, costs, g.m_vStaticHazards, g.m_vDynamicHazards, 3, g.m_doorAccess, FLT_MAX, nullptr, targetsABC));
    assert(std::isfinite(costs[2]) && std::isfinite(costs[3]) && !std::isfinite(costs[4]));
    assert(!std::isfinite(costs[5]) && !std::isfinite(costs[6]));

    std::vector<Vector> goalsABC = { posC, posB, posA }; // C listed first AND closer than B!
    size_t picked = SIZE_MAX;
    std::vector<NavV2Waypoint_t> path;
    float bestCost = 0.f;
    if (!g.FindNearestPath(posSpawn, goalsABC, picked, path, bestCost)) {
        std::cerr << "FindNearestPath failed: doorUsable=" << g.DoorTopologyUsable()
                  << " picked=" << picked << " bestCost=" << bestCost
                  << " pathSize=" << path.size() << "\n";
        std::vector<NavV2Waypoint_t> pA;
        std::cerr << "FindPath(posSpawn, posA)=" << g.FindPath(posSpawn, posA, pA)
                  << " pA.size=" << pA.size() << "\n";
        assert(false);
    }
    assert(picked == 2 && !path.empty()); // Picked CP A (closest reachable)
    std::cout << "PASS Phase 0: BLU exits spawn door, sees C blocked, picks CP A\n";

    // === PHASE 1: CP A captured; remaining eligible {C, B} ===
    // CP C (150 hu) is physically CLOSER to hub than CP B (300 hu), yet blocked by Door 1!
    std::vector<Vector> goalsCB = { posC, posB };
    assert(g.FindNearestPath(posHub, goalsCB, picked, path, bestCost));
    assert(picked == 1 && !path.empty()); // Must pick CP B, NOT slam into closed Door 1!
    std::vector<NavV2Waypoint_t> routeToB = path;
    assert(g.ValidateCorridor(posHub, routeToB));
    std::cout << "PASS Phase 1: CP C closer but behind closed gate -> picks CP B\n";

    // === PHASE 2: CP A+B captured -> Castle Gate (Door 1) opens! ===
    syncDoorState(true, false, true, false);
    // Unrelated Door 1 opening must NOT invalidate the corridor heading to B.
    assert(g.ValidateCorridor(posHub, routeToB));
    uint32_t targetC[] = { 4u };
    assert(g.ComputeCostFieldImpl(posSpawn, costs, g.m_vStaticHazards, g.m_vDynamicHazards, 3, g.m_doorAccess, FLT_MAX, nullptr, targetC));
    assert(std::isfinite(costs[4]) && !std::isfinite(costs[5])); // C reachable; vault still closed
    std::vector<Vector> goalsC = { posC };
    assert(g.FindNearestPath(posSpawn, goalsC, picked, path, bestCost));
    assert(picked == 0 && !path.empty());
    std::vector<NavV2Waypoint_t> routeToC = path;
    assert(g.ValidateCorridor(posSpawn, routeToC));
    std::cout << "PASS Phase 2: Gate opens -> C reachable, B corridor stays valid\n";

    // === PHASE 3: Castle Gate slams shut mid-route -> ValidateCorridor catches it ===
    syncDoorState(true, false, false, false);
    assert(!g.ValidateCorridor(posSpawn, routeToC));
    std::cout << "PASS Phase 3: Mid-route gate close immediately invalidates C corridor\n";

    // === PHASE 4: Gate + Vault open -> Grab Intel (5) -> Deliver to Drop (6) ===
    syncDoorState(true, false, true, true);
    std::vector<NavV2Waypoint_t> routeIntel, routeDrop;
    assert(g.FindPath(posC, posIntel, routeIntel) && !routeIntel.empty());
    assert(g.ValidateCorridor(posC, routeIntel));
    assert(g.FindPath(posIntel, posDrop, routeDrop) && !routeDrop.empty());
    assert(g.ValidateCorridor(posIntel, routeDrop));

    // Close vault door behind carrier -> intel retrieval blocked, delivery still valid inside vault!
    syncDoorState(true, false, true, false);
    assert(!g.ValidateCorridor(posC, routeIntel));
    assert(g.ValidateCorridor(posIntel, routeDrop));
    std::cout << "PASS Phase 4: Intel grab + vault delivery + post-close isolation\n";

    // === PHASE 5: RED attacker cannot enter BLU spawn (one-way Door 0) ===
    // spawnOpenOut=true (0->1), spawnOpenIn=false (1->0 blocked)
    uint32_t targetSpawn[] = { 0u };
    assert(g.ComputeCostFieldImpl(posHub, costs, g.m_vStaticHazards, g.m_vDynamicHazards, 2, g.m_doorAccess, FLT_MAX, nullptr, targetSpawn));
    assert(!std::isfinite(costs[0]));
    assert(!g.FindPath(posHub, posSpawn, path));
    std::cout << "PASS Phase 5: One-way spawn door blocks RED entry\n";

    std::cout << "ALL 6 DEGROOT+INTEL+DOOR PHASES PASSED\n";
    return 0;
}
'''
doors.compile_clipped(src)
