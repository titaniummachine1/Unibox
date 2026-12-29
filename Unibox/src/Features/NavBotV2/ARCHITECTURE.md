# NavEngine V2 Architecture (target)

This document locks the target design for `NavEngineV2`. The current cell-grid
pipeline (`BuildTile` via `SDK::Trace`) is a prototype bootstrap only and must be
replaced by the pipeline below.

## Reference model

- **A* Pathfinding Project Pro 5.3.3** (extracted source in temp `navref/`):
  - Tiled Recast pipeline: `TileBuilder` / `JobBuildTileMeshFromVoxels`:
    voxelize -> filter ledges/low spans -> compact field -> connections ->
    erode by agent radius -> distance field -> watershed regions ->
    contours (simplify) -> ear-clip triangles.
  - Graph: `TriangleMeshNode` (one node per triangle), half-edge adjacency,
    `ConnectTiles` seam stitching, per-tile `BBTree`.
  - Dynamic updates: immutable `preCut` tile data + `NavmeshCut` 2D polygon
    cuts (Clipper2 boolean difference + local re-triangulation) + 4-neighbor
    `ConnectTiles`.
  - Reachability: `HierarchicalGraph` cluster components (incremental),
    never hide geometry globally by spawn flood. For playable-area pruning:
    Forward BFS from all spawns/objectives over Walk+Jump+Drop edges
    (`PlayableCore`), then Reverse BFS over incoming edges from `PlayableCore`
    (keeps high-ground roofs/perches that can drop back into the playable map,
    tagged HighGroundOnly; prunes sealed/out-of-bounds/3D-skybox geometry).
  - Pathfinding: edge-aware triangle A*, `Funnel` (simple stupid funnel), and
    first-class `OneWay` Drop / TwoWay Jump off-mesh links.
- **Source/TF2 engine** (`tf2-source-code`):
  - Live engine collision APIs (`GetBrushesInAABB`, `GetBrushInfo`,
    `GetCollidableFromDisplacementsInAABB`, `I::PhysicsCollision::CreateDebugMesh`)
    are available for a one-shot immutable static triangle snapshot.
  - Door classification mirrors `tf_nav_mesh.cpp`:
    `func_door*` + `trigger_multiple` + `filter_activator_tfteam`.
    Auto/openable friendly doors are NOT cuts (ignored geometry for
    pathing); untriggered/locked/enemy doors are active cuts.
  - Spawn seeds come from the BSP entity string captured before
    `CM_DiscardEntityString` (or decompressed Lua/BSP entities).

## Mandatory review gate

Every architectural decision in NavEngine V2 — hooks, threading/synchronization,
snapshot ownership, lifecycle/polling design, and every coherent commit — MUST
be approved by Astra (`xingchi/gpt-6.3-astra`, session
`ses_d4332646bffeYm4KG53sZ3QIrh`) before implementation or commit. No
exceptions. If unsure whether a change is architectural, consult Astra first.

## Dynamic surface architecture invariants

- No polling loops or fixed-interval rescans in the hot path. Drive attached
  moving surfaces from engine mutation/lifecycle hooks: `SetAbsOrigin`,
  `SetAbsAngles`, local setters (`SetLocalOrigin`, `SetLocalAngles`),
  parented-child propagation, bounds/solidity/model changes, and entity
  add/remove/dormancy.
- Hook writes go into a lock-free atomic per-entindex mailbox/seqlock or tiny
  spinlock; never take a heavy mutex inside `SetAbsOrigin`. Repeated transforms
  coalesce. One drain per simulation tick before nav update.
- One-time cold-start entity enumeration is permitted only when injected into an
  already-running map, strictly once on attach/load, guarded against repeats.
- Static snapshot is immutable. Dynamic attached-pad overlay is simulation-owned
  and updated from the exact pushed transform used for routing; rendering draws
  that snapshot only and never computes navigation.
- Static tile indices and metadata are never shifted by dynamic systems.

## Hard constraints

1. **Do not call `IEngineTrace::TraceRay` with `TRACE_EVERYTHING` from worker
   threads.** Source's `SpatialPartition` is live entity state.
2. Per-tile bake and dynamic updates must run on worker threads using only
   immutable CPU data (triangles) and pure math.
3. Main thread only: static geometry snapshot, engine queries, snapshot publish,
   and tile install.
4. Tiles: 32x32..48x48 voxels with border overlap; cell size from agent radius
   (TF2 hull half-width 24 hu, step 18 hu, height 82/62 hu, max slope ~45.5 deg).
5. Triangle graph is the routing graph; grid cell links are prototype-only.
6. Dynamic cut changes dirty only overlapped tiles; restore `preCut` when
   removed (door opens, building destroyed, cart leaves).
7. Disk cache per map keyed by map hash + params; reload < 5 ms.
8. Static geometry is extracted once from engine collision APIs and stored as
   Source Z-up triangle soup; convert to Recast Y-up with winding swap.
9. Playable component pruning (gameplay-anchor weighted): label weakly-connected
   components over all Walk/Jump/Drop edges (undirected for component IDs, so
   drop-accessible roofs belong to the main arena), then snap TF2 gameplay
   anchors to nearest triangles (XY <= 64 hu, Z in [-96,+48] hu) and score
   components:
   - BSP/map entities: info_player_teamspawn, team_control_point,
     trigger_capture_area, func_capturezone, item_teamflag, path_track = 3;
     item_healthkit_*/item_ammopack_*/func_regenerate = 1.
   - Live fallback anchors: networked respawn-room doorways, flags, cart/train,
     pickups, and grounded living players on both teams = 1.
   Keep every component with score > 0; prune all score == 0 components even if
   huge out-of-bounds terrain/3D-skybox. Only if total anchors == 0 fall back to
   largest component by walkable triangle area. Drop edges stay OneWay for A*.
   Anchor bounding box can also cull distant 3D-skybox islands before baking.
10. The prototype SDK::Trace cell-grid pipeline is scrapped as soon as the
    Recast worker-pool tiled triangle engine replaces it.

## Milestones

1. Static triangle extractor + `.navv2` cache.
2. Worker-pool Recast tile bake -> triangle mesh tiles + half-edge adjacency +
   seam connections + per-tile spatial index.
3. Dynamic `NavmeshCut` layer (buildings, doors, cart, visualizers) with local
   re-triangulation and incremental components.
4. Off-mesh Jump/Drop links from contour boundaries using TF2 physics.
5. Edge-aware A* + funnel + portal-plane progression; wire to NavBot jobs.
