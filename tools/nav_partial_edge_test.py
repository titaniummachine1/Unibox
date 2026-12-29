"""Red-first CPU regressions for partial-edge off-mesh generation.

Compiles production nav excerpts (same adapter as nav_door_test) and exercises
GenerateOffMeshLinks / Navigation span construction on partially walk-covered
directed edges. No engine or live map is required.
"""
from pathlib import Path

import nav_door_test as doors

ROOT = Path(__file__).resolve().parent.parent

CPP = r'''
static int failures = 0;
static void Check(bool ok, const char* label) {
 if (!ok) { std::cout << "FAIL " << label << "\n"; ++failures; }
 else std::cout << "PASS " << label << "\n";
}

static constexpr float kBase = 2000.f;
static Vector MapUV(int axis, float u, float v, float z) {
 if (axis == 0) return { kBase + v, kBase + u, z };
 return { kBase + u, kBase + v, z };
}
static float UCoord(int axis, const Vector& p) {
 return axis == 0 ? p.y - kBase : p.x - kBase;
}
static float VCoord(int axis, const Vector& p) {
 return axis == 0 ? p.x - kBase : p.y - kBase;
}

// Edge 0 is always the physical boundary at vEdge. positive selects world winding.
static NavV2Tri_t BoundaryTri(int axis, float u0, float u1, float vEdge, float vInside,
 float z, bool positive) {
 NavV2Tri_t t;
 t.m_vA = MapUV(axis, u0, vEdge, z);
 t.m_vB = MapUV(axis, u1, vEdge, z);
 t.m_vC = MapUV(axis, (u0 + u1) * 0.5f, vInside, z);
 t.m_iArea = kNavV2AreaStand;
 const float cr = (t.m_vB - t.m_vA).Cross(t.m_vC - t.m_vA).z;
 if ((cr > 0.f) != positive)
  std::swap(t.m_vA, t.m_vB);
 return t;
}

static void AddRectUV(CNavEngineV2& g, int axis, float u0, float u1, float v0, float v1, float z) {
 g.m_vTiles[0].m_vTris.push_back({ MapUV(axis, u0, v0, z), MapUV(axis, u1, v0, z),
  MapUV(axis, u1, v1, z), kNavV2AreaStand });
 g.m_vTiles[0].m_vTris.push_back({ MapUV(axis, u0, v0, z), MapUV(axis, u1, v1, z),
  MapUV(axis, u0, v1, z), kNavV2AreaStand });
}

static uint32_t AddDummy(CNavEngineV2& g, int axis, float offset) {
 const uint32_t index = uint32_t(g.m_vTiles[0].m_vTris.size());
 float x = 6000.f + offset, y = 6000.f + offset;
 g.m_vTiles[0].m_vTris.push_back({ { x, y, 0.f }, { x + 100.f, y, 0.f },
  { x, y + 100.f, 0.f }, kNavV2AreaStand });
 return index;
}

static void Finish(CNavEngineV2& g) {
 g.AssignNodeIds();
 g.BuildNodeLookup();
 g.BuildIntraTileAdjacency();
 g.BuildSeamAdjacency(nullptr);
 g.m_vNodeKeep.assign(g.m_uNodeCount, 1);
 g.m_vNodeComp.assign(g.m_uNodeCount, 0);
 g.m_vNodeTier.assign(g.m_uNodeCount, 0);
 g.BuildSpatialGrid();
}

static std::pair<uint16_t,uint16_t> EdgeInterval(const CNavEngineV2& g, uint32_t node,
 int axis, float uLo, float uHi) {
 const auto& tr = g.m_vTiles[0].m_vTris[node];
 const float a = UCoord(axis, tr.m_vA), b = UCoord(axis, tr.m_vB);
 const float fa = (uLo - a) / (b - a), fb = (uHi - a) / (b - a);
 auto quant = [](float f) {
  return uint16_t(std::lround(std::clamp(f, 0.f, 1.f) * 65535.f));
 };
 const uint16_t s = quant(std::min(fa, fb)), e = quant(std::max(fa, fb));
 return { s, e };
}

static void SetPrimary(CNavEngineV2& g, uint32_t node, int axis, float uLo, float uHi,
 uint32_t to) {
 const auto [s, e] = EdgeInterval(g, node, axis, uLo, uHi);
 g.m_vEdges[node].m_uNeighbor[0] = to;
 g.m_vEdges[node].m_uPortalStart[0] = s;
 g.m_vEdges[node].m_uPortalEnd[0] = e;
}

static void AddSupplemental(CNavEngineV2& g, uint32_t node, int axis, float uLo, float uHi,
 uint32_t to) {
 const auto [s, e] = EdgeInterval(g, node, axis, uLo, uHi);
 g.m_vExtraWalkPortals.push_back({ node, to, 0, s, e });
 std::sort(g.m_vExtraWalkPortals.begin(), g.m_vExtraWalkPortals.end(),
  [](const CNavEngineV2::WalkPortal_t& a, const CNavEngineV2::WalkPortal_t& b) {
   return std::tie(a.from, a.edge, a.start, a.end, a.to) <
    std::tie(b.from, b.edge, b.start, b.end, b.to);
  });
}

static bool IsLow(uint32_t node, uint32_t lowA, uint32_t lowB) {
 return node == lowA || node == lowB;
}

static void CheckOffMeshInvariants(const CNavEngineV2& g, const std::string& label) {
 std::unordered_set<uint64_t> pairs;
 bool duplicate = false, direct = false;
 for (const auto& l : g.m_vLinks) {
  const uint64_t key = (uint64_t(l.m_uFrom) << 32) | l.m_uTo;
  if (!pairs.insert(key).second) duplicate = true;
  if (g.IsDirectNeighbor(l.m_uFrom, l.m_uTo)) direct = true;
 }
 Check(!duplicate, (label + " no duplicate ordered link").c_str());
 Check(!direct, (label + " no off-mesh link on direct walk neighbour").c_str());
}

static void RunPartialSourceDrop(int axis, bool positiveWinding) {
 CNavEngineV2 g;
 g.m_vTiles.resize(1);
 g.m_vTiles[0].m_vTris.push_back(BoundaryTri(axis, 0.f, 256.f, 0.f, -100.f, 100.f, positiveWinding));
 const uint32_t lowBase = 1;
 AddRectUV(g, axis, -20.f, 276.f, 40.f, 240.f, 0.f);
 const uint32_t dummy = AddDummy(g, axis, 0.f);
 Finish(g);
 SetPrimary(g, 0, axis, 0.f, 128.f, dummy);

 g.GenerateOffMeshLinks({});
 int drops = 0;
 bool directLink = false;
 for (const auto& l : g.m_vLinks) {
  if (l.m_uTo == dummy || l.m_uFrom == dummy) directLink = true;
  if (l.m_uFrom == 0 && IsLow(l.m_uTo, lowBase, lowBase + 1) && l.m_iType == kNavV2LinkDrop) {
   ++drops;
   const float u = UCoord(axis, l.m_vFrom);
   const std::string label = std::string("partial source drop exposed half axis=") +
    std::to_string(axis) + " winding=" + std::to_string(positiveWinding);
   Check(u >= 127.5f && u <= 256.5f, (label + " departure in uncovered half").c_str());
  }
 }
 const std::string label = std::string("partial source edge remains traversable axis=") +
  std::to_string(axis) + " winding=" + std::to_string(positiveWinding);
 Check(drops >= 1, label.c_str());
 Check(!directLink, (label + " direct neighbor suppressed").c_str());
 CheckOffMeshInvariants(g, label);
}

static void RunMultipleGaps(int axis) {
 CNavEngineV2 g;
 g.m_vTiles.resize(1);
 g.m_vTiles[0].m_vTris.push_back(BoundaryTri(axis, 0.f, 256.f, 0.f, -100.f, 100.f, true));
 const uint32_t low1Base = 1;
 AddRectUV(g, axis, 36.f, 156.f, 40.f, 240.f, 0.f);
 const uint32_t low2Base = 3;
 AddRectUV(g, axis, 164.f, 284.f, 40.f, 240.f, 0.f);
 const uint32_t dummy = AddDummy(g, axis, 0.f);
 const uint32_t dummy2 = AddDummy(g, axis, 200.f);
 Finish(g);
 SetPrimary(g, 0, axis, 0.f, 64.f, dummy);
 AddSupplemental(g, 0, axis, 128.f, 192.f, dummy2);

 g.GenerateOffMeshLinks({});
 bool gap1 = false, gap2 = false;
 for (const auto& l : g.m_vLinks) {
  if (l.m_uFrom != 0 || l.m_iType != kNavV2LinkDrop) continue;
  const float u = UCoord(axis, l.m_vFrom);
  if (IsLow(l.m_uTo, low1Base, low1Base + 1) && u >= 63.5f && u <= 128.5f) gap1 = true;
  if (IsLow(l.m_uTo, low2Base, low2Base + 1) && u >= 191.5f && u <= 256.5f) gap2 = true;
 }
 const std::string label = "multiple primary+supplemental gaps axis=" + std::to_string(axis);
 Check(gap1 && gap2, label.c_str());
 CheckOffMeshInvariants(g, label);
}

static void RunFullyCovered(int axis) {
 CNavEngineV2 g;
 g.m_vTiles.resize(1);
 g.m_vTiles[0].m_vTris.push_back(BoundaryTri(axis, 0.f, 256.f, 0.f, -100.f, 100.f, true));
 AddRectUV(g, axis, -20.f, 276.f, 40.f, 240.f, 0.f);
 const uint32_t dummy = AddDummy(g, axis, 0.f);
 const uint32_t dummy2 = AddDummy(g, axis, 200.f);
 Finish(g);
 SetPrimary(g, 0, axis, 0.f, 128.f, dummy);
 AddSupplemental(g, 0, axis, 128.f, 256.f, dummy2);
 g.GenerateOffMeshLinks({});
 bool any = false;
 for (const auto& l : g.m_vLinks)
  if (l.m_uFrom == 0 && l.m_iType == kNavV2LinkDrop) any = true;
 const std::string label = "fully covered edge emits no drop axis=" + std::to_string(axis);
 Check(!any, label.c_str());
 CheckOffMeshInvariants(g, label);
}

static void RunDestinationPartialSpan(int axis, bool winding) {
 CNavEngineV2 g;
 g.m_vTiles.resize(1);
 g.m_vTiles[0].m_vTris.push_back(BoundaryTri(axis, 0.f, 256.f, 0.f, -100.f, 0.f, winding));
 g.m_vTiles[0].m_vTris.push_back(BoundaryTri(axis, 0.f, 256.f, 30.f, 130.f, 40.f, winding));
 const uint32_t dummy = AddDummy(g, axis, 0.f);
 Finish(g);
 SetPrimary(g, 1, axis, 0.f, 128.f, dummy);
 g.GenerateOffMeshLinks({});
 bool hasLink = false;
 for (const auto& l : g.m_vLinks) {
  if (l.m_uFrom != 0 || l.m_uTo != 1 || l.m_iType != kNavV2LinkJump) continue;
  hasLink = true;
  const Vector a0 = l.m_vFrom + l.fromHalf, a1 = l.m_vFrom - l.fromHalf;
  const Vector b0 = l.m_vTo + l.toHalf, b1 = l.m_vTo - l.toHalf;
  for (const Vector& p : { a0, a1, b0, b1 }) {
   const float u = UCoord(axis, p);
   const float v = VCoord(axis, p);
   const bool onBoundary = std::fabs(v) < 1.f || std::fabs(v - 30.f) < 1.f;
   if (!(u >= 127.5f && u <= 256.5f && onBoundary)) hasLink = false;
  }
 }
 const std::string label = "destination partial coverage constrains span axis=" +
  std::to_string(axis) + " winding=" + std::to_string(winding);
 Check(hasLink, label.c_str());
 CheckOffMeshInvariants(g, label);
}

static void RunDisjointSourceSpan(int axis, bool winding) {
 CNavEngineV2 g;
 g.m_vTiles.resize(1);
 g.m_vTiles[0].m_vTris.push_back(BoundaryTri(axis, 0.f, 256.f, 0.f, -100.f, 0.f, winding));
 g.m_vTiles[0].m_vTris.push_back(BoundaryTri(axis, 0.f, 256.f, 30.f, 130.f, 40.f, winding));
 const uint32_t dummy = AddDummy(g, axis, 0.f);
 const uint32_t dummy2 = AddDummy(g, axis, 200.f);
 Finish(g);
 SetPrimary(g, 0, axis, 64.f, 128.f, dummy);
 AddSupplemental(g, 0, axis, 192.f, 256.f, dummy2);
 g.GenerateOffMeshLinks({});
 bool hasLink = false;
 for (const auto& l : g.m_vLinks) {
  if (l.m_uFrom != 0 || l.m_uTo != 1 || l.m_iType != kNavV2LinkJump) continue;
  hasLink = true;
  const Vector a0 = l.m_vFrom + l.fromHalf, a1 = l.m_vFrom - l.fromHalf;
  const Vector b0 = l.m_vTo + l.toHalf, b1 = l.m_vTo - l.toHalf;
  float minU = 1e9f, maxU = -1e9f;
  for (const Vector& p : { a0, a1, b0, b1 }) {
   minU = std::min(minU, UCoord(axis, p));
   maxU = std::max(maxU, UCoord(axis, p));
  }
  const bool gap1 = minU >= -1.f && maxU <= 65.f;
  const bool gap2 = minU >= 127.f && maxU <= 193.f;
  if (!(gap1 || gap2)) hasLink = false;
 }
 const std::string label = "disjoint uncovered source intervals do not combine axis=" +
  std::to_string(axis) + " winding=" + std::to_string(winding);
 Check(hasLink, label.c_str());
 CheckOffMeshInvariants(g, label);
}

static void RunNarrowFragment(int axis) {
 CNavEngineV2 g;
 g.m_vTiles.resize(1);
 g.m_vTiles[0].m_vTris.push_back(BoundaryTri(axis, 0.f, 256.f, 0.f, -100.f, 0.f, true));
 g.m_vTiles[0].m_vTris.push_back(BoundaryTri(axis, 0.f, 256.f, 30.f, 130.f, 40.f, true));
 const uint32_t dummy = AddDummy(g, axis, 0.f);
 const uint32_t dummy2 = AddDummy(g, axis, 200.f);
 Finish(g);
 SetPrimary(g, 0, axis, 0.f, 100.f, dummy);
 AddSupplemental(g, 0, axis, 130.f, 256.f, dummy2);
 g.GenerateOffMeshLinks({});
 bool any = false;
 for (const auto& l : g.m_vLinks)
  if (l.m_uFrom == 0 && l.m_uTo == 1) any = true;
 const std::string label = "narrow uncovered fragment rejected axis=" + std::to_string(axis);
 Check(!any, label.c_str());
 CheckOffMeshInvariants(g, label);
}

static void RunDuplicateSuppression(int axis) {
 CNavEngineV2 g;
 g.m_vTiles.resize(1);
 g.m_vTiles[0].m_vTris.push_back(BoundaryTri(axis, 0.f, 256.f, 0.f, -100.f, 100.f, true));
 // One lower triangle covers both gaps so both probes target the same node.
 g.m_vTiles[0].m_vTris.push_back({ MapUV(axis, -20.f, 40.f, 0.f),
  MapUV(axis, 276.f, 40.f, 0.f), MapUV(axis, 128.f, 240.f, 0.f), kNavV2AreaStand });
 const uint32_t dummy = AddDummy(g, axis, 0.f);
 const uint32_t dummy2 = AddDummy(g, axis, 200.f);
 Finish(g);
 SetPrimary(g, 0, axis, 0.f, 64.f, dummy);
 AddSupplemental(g, 0, axis, 128.f, 192.f, dummy2);
 g.GenerateOffMeshLinks({});
 int count = 0;
 for (const auto& l : g.m_vLinks)
  if (l.m_uFrom == 0 && l.m_uTo == 1 && l.m_iType == kNavV2LinkDrop) ++count;
 const std::string label = "two gaps to same destination emit one link axis=" +
  std::to_string(axis);
 Check(count == 1, label.c_str());
 CheckOffMeshInvariants(g, label);
}

static void AddRectToTile(NavV2Tile_t& tile, float x0, float x1, float y0, float y1, float z) {
 tile.m_vTris.push_back({ { x0, y0, z }, { x1, y0, z }, { x1, y1, z }, kNavV2AreaStand });
 tile.m_vTris.push_back({ { x0, y0, z }, { x1, y1, z }, { x0, y1, z }, kNavV2AreaStand });
}

static bool CheckTopLinkContained(const CNavEngineV2& out, uint8_t linkType, bool padIsFrom,
 const std::string& label) {
 std::vector<uint8_t> isPad(out.m_uNodeCount, 0);
 for (const auto& ref : out.m_vCutPadRefs) {
  if (ref.m_uTile >= out.m_vTiles.size()) continue;
  const uint32_t base = out.m_vTiles[ref.m_uTile].m_uNodeBase;
  for (uint32_t j = 0; j < ref.m_uCount; ++j)
   if (base + ref.m_uStart + j < isPad.size()) isPad[base + ref.m_uStart + j] = 1;
 }
 bool found = false, contained = true;
 for (const auto& l : out.m_vLinks) {
  if (l.m_iType != linkType || l.m_uFrom >= isPad.size() || l.m_uTo >= isPad.size()) continue;
  const uint32_t padNode = padIsFrom ? l.m_uFrom : l.m_uTo;
  const uint32_t other = padIsFrom ? l.m_uTo : l.m_uFrom;
  if (!isPad[padNode] || isPad[other]) continue;
  const float otherZ = padIsFrom ? l.m_vTo.z : l.m_vFrom.z;
  if (otherZ >= 0.f) continue;
  found = true;
  const Vector p = padIsFrom ? l.m_vFrom : l.m_vTo;
  const Vector half = padIsFrom ? l.fromHalf : l.toHalf;
  for (const Vector& q : { p + half, p - half }) {
   if (!(q.y >= 127.5f && q.y <= 272.5f && std::fabs(q.x - 480.f) < 1.f))
    contained = false;
  }
  if (!padIsFrom && l.fromHalf.LengthSqr() > 1e-6f)
   contained = false; // unvalidated static floor departure remains point-only
 }
 Check(found, (label + " exists").c_str());
 Check(contained, (label + " endpoints inside uncovered fragment").c_str());
 return found && contained;
}

static void RunTempTopCase(float lowerZ, bool expectJump, bool expectDrop, const char* suffix) {
 CNavEngineV2 g;
 NavV2Tile_t t0, t1;
 t0.m_iTx = 0; t0.m_iTy = 0;
 t1.m_iTx = 1; t1.m_iTy = 0;
 AddRectToTile(t0, 0.f, 100.f, 0.f, 100.f, 0.f);
 AddRectToTile(t1, 480.f, 608.f, 16.f, 128.f, 16.f);
 AddRectToTile(t1, 480.f, 608.f, 160.f, 272.f, lowerZ);
 g.m_vTiles = { t0, t1 };
 Finish(g);
 std::vector<CNavEngineV2::DynamicTop_t> tops(1);
 tops[0].m_iArea = kNavV2AreaStand;
 tops[0].m_vCorners[0] = { 300.f, 16.f, 20.f };
 tops[0].m_vCorners[1] = { 480.f, 16.f, 20.f };
 tops[0].m_vCorners[2] = { 480.f, 272.f, 20.f };
 tops[0].m_vCorners[3] = { 300.f, 272.f, 20.f };
 std::vector<CNavEngineV2::Pane_t> cuts{ { { 40.f, 40.f, -10.f }, { 60.f, 60.f, 20.f } } };
 auto out = g.CutGraph(nullptr, {}, {}, cuts, tops, nullptr, {}, 0);
 auto out2 = g.CutGraph(out.get(), cuts, tops, cuts, tops, nullptr, {}, 0);
 for (const auto* graph : { out.get(), out2.get() }) {
  const std::string phase = graph == out.get() ? "temp top" : "repeated temp top";
  if (expectJump)
   CheckTopLinkContained(*graph, kNavV2LinkJump, false,
    phase + " jump " + suffix);
  if (expectDrop)
   CheckTopLinkContained(*graph, kNavV2LinkDrop, true,
    phase + " drop " + suffix);
 }
}

static void RunPartialDropClipping() {
 CNavEngineV2 g;
 g.m_vTiles.resize(1);
 g.m_vTiles[0].m_vTris.push_back(BoundaryTri(0, 0.f, 256.f, 0.f, -100.f, 100.f, true));
 AddRectUV(g, 0, -20.f, 276.f, 40.f, 240.f, 0.f);
 const uint32_t dummy = AddDummy(g, 0, 0.f);
 Finish(g);
 SetPrimary(g, 0, 0, 0.f, 128.f, dummy);
 g.GenerateOffMeshLinks({});
 std::vector<CNavEngineV2::Pane_t> cuts{ { { 2220.f, 2250.f, -10.f },
  { 2240.f, 2276.f, 20.f } } };
 auto clipped = g.CutGraph(nullptr, {}, {}, cuts, {}, nullptr, {}, 0);
 auto clipped2 = g.CutGraph(clipped.get(), cuts, {}, cuts, {}, nullptr, {}, 0);
 auto hasDrop = [](const CNavEngineV2& graph) {
  for (const auto& l : graph.m_vLinks)
   if (l.m_iType == kNavV2LinkDrop && l.m_vFrom.z > 99.f && l.m_vTo.z < 1.f) return true;
  return false;
 };
 Check(hasDrop(*clipped), "clipped partial drop remains valid");
 Check(hasDrop(*clipped2), "repeated clipped partial drop remains valid");
}

int main() {
 for (int axis : { 0, 1 }) {
  for (bool winding : { false, true }) {
   RunPartialSourceDrop(axis, winding);
   RunDestinationPartialSpan(axis, winding);
   RunDisjointSourceSpan(axis, winding);
  }
  RunMultipleGaps(axis);
  RunFullyCovered(axis);
  RunNarrowFragment(axis);
  RunDuplicateSuppression(axis);
 }
 RunTempTopCase(-100.f, false, true, "drop");
 RunTempTopCase(-20.f, true, true, "jump+drop");
 RunPartialDropClipping();
 std::cout << "FAILURES=" << failures << "\n";
 return failures ? 1 : 0;
}
'''

source = doors.clipped_source() + CPP
if __name__ == '__main__':
    doors.compile_clipped(source)
