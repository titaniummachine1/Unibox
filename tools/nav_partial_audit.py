"""Offline partial-edge coverage audit over validated cache files.

Compiles the production seam-adjacency implementation and inspects each cached
tile graph: partially covered directed edges, supplemental portals, uncovered
fragment widths, and cached jump/drop links whose endpoints lie on exposed
fragments. Existing commands are not needed; this reads .navc files directly.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import nav_door_test as doors

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CACHES = [
    ("ctf_turbine", r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2\tf\maps\ctf_turbine.navc"),
    ("cp_process_final", r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2\tf\maps\cp_process_final.navc"),
    ("ctf_foundry", r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2\tf\maps\ctf_foundry.navc"),
    ("cp_reckoner", r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2\tf\maps\cp_reckoner.navc"),
    ("cp_snakewater_final1", r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2\tf\maps\cp_snakewater_final1.navc"),
    ("pl_upward", r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2\tf\maps\pl_upward.navc"),
    ("pl_badwater", r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2\tf\maps\pl_badwater.navc"),
    ("ctf_haarp", r"C:\Program Files (x86)\Steam\steamapps\common\Team Fortress 2\tf\maps\ctf_haarp.navc"),
]

CPP = r'''
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

struct AuditCacheHeader_t
{
 char m_szMagic[8];
 uint32_t m_uVersion;
 uint32_t m_uHeaderSize;
 uint64_t m_uBspKey;
 uint64_t m_uParamsHash;
 int32_t m_iMinTx;
 int32_t m_iMinTy;
 int32_t m_iCountX;
 int32_t m_iCountY;
 uint32_t m_uTileCount;
 uint32_t m_uLinkCount;
 uint32_t m_uNodeCount;
};
static_assert(sizeof(AuditCacheHeader_t) == 64);

static float PointSegmentDist2D(const Vector& p, const Vector& a, const Vector& b)
{
 const float dx = b.x - a.x, dy = b.y - a.y;
 const float l2 = dx * dx + dy * dy;
 const float t = l2 > 1e-8f ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0.f, 1.f) : 0.f;
 const float qx = a.x + dx * t, qy = a.y + dy * t;
 return std::hypot(p.x - qx, p.y - qy);
}

static bool LoadCache(const std::string& path, CNavEngineV2& g, std::vector<NavV2Link_t>& links,
 uint32_t& version, uint64_t& bspKey)
{
 FILE* f = std::fopen(path.c_str(), "rb");
 if (!f) return false;
 AuditCacheHeader_t hdr{};
 if (std::fread(&hdr, sizeof(hdr), 1, f) != 1) { std::fclose(f); return false; }
 if (std::memcmp(hdr.m_szMagic, "NAVV2CA1", 8) != 0 || hdr.m_uHeaderSize != sizeof(hdr)) { std::fclose(f); return false; }
 version = hdr.m_uVersion; bspKey = hdr.m_uBspKey;
 g.m_vTiles.resize(hdr.m_uTileCount);
 uint64_t sumNodes = 0;
 for (uint32_t ti = 0; ti < hdr.m_uTileCount; ++ti)
 {
  int32_t tx = 0, ty = 0; uint32_t nt = 0;
  if (std::fread(&tx, 4, 1, f) != 1 || std::fread(&ty, 4, 1, f) != 1 || std::fread(&nt, 4, 1, f) != 1 || nt > 100000)
  { std::fclose(f); return false; }
  auto& tile = g.m_vTiles[ti];
  tile.m_iTx = tx; tile.m_iTy = ty; tile.m_vTris.resize(nt);
  for (uint32_t i = 0; i < nt; ++i)
  {
   float x[9]; uint8_t area = 0;
   if (std::fread(x, sizeof(x), 1, f) != 1 || std::fread(&area, 1, 1, f) != 1) { std::fclose(f); return false; }
   auto& t = tile.m_vTris[i];
   t.m_vA = { x[0], x[1], x[2] }; t.m_vB = { x[3], x[4], x[5] }; t.m_vC = { x[6], x[7], x[8] };
   t.m_iArea = area;
  }
  sumNodes += nt;
 }
 if (sumNodes != hdr.m_uNodeCount) { std::fclose(f); return false; }
 links.resize(hdr.m_uLinkCount);
 for (uint32_t i = 0; i < hdr.m_uLinkCount; ++i)
 {
  uint32_t typ = 0; float a[3], b[3];
  if (std::fread(&links[i].m_uFrom, 4, 1, f) != 1 || std::fread(&links[i].m_uTo, 4, 1, f) != 1
   || std::fread(&typ, 4, 1, f) != 1 || std::fread(a, sizeof(a), 1, f) != 1 || std::fread(b, sizeof(b), 1, f) != 1)
  { std::fclose(f); return false; }
  links[i].m_iType = uint8_t(typ);
  links[i].m_vFrom = { a[0], a[1], a[2] }; links[i].m_vTo = { b[0], b[1], b[2] };
 }
 for (uint32_t i = 0; i < hdr.m_uLinkCount; ++i)
 {
  float s[6];
  if (std::fread(s, sizeof(s), 1, f) != 1) { std::fclose(f); return false; }
  links[i].fromHalf = { s[0], s[1], s[2] }; links[i].toHalf = { s[3], s[4], s[5] };
 }
 std::fclose(f);
 return true;
}

int main(int argc, char** argv)
{
 for (int ai = 1; ai + 1 < argc; ai += 2)
 {
  const std::string name = argv[ai], path = argv[ai + 1];
  CNavEngineV2 g;
  std::vector<NavV2Link_t> links;
  uint32_t version = 0; uint64_t bspKey = 0;
  if (!LoadCache(path, g, links, version, bspKey))
  {
   std::cout << "{\"map\":\"" << name << "\",\"error\":\"load failed\"}\n";
   continue;
  }
  g.AssignNodeIds();
  g.BuildNodeLookup();
  g.BuildIntraTileAdjacency();
  g.BuildSeamAdjacency(nullptr);
  const uint32_t nodeCount = g.m_uNodeCount;
  auto fPortalCount = [&](uint32_t n, uint8_t e) -> int
  {
   int count = g.m_vEdges[n].m_uNeighbor[e] != kNavV2NoNode ? 1 : 0;
   auto it = std::lower_bound(g.m_vExtraWalkPortals.begin(), g.m_vExtraWalkPortals.end(),
    std::pair<uint32_t, uint8_t>{ n, e },
    [](const CNavEngineV2::WalkPortal_t& p, const std::pair<uint32_t, uint8_t>& key)
    {
     return p.from < key.first || (p.from == key.first && p.edge < key.second);
    });
   while (it != g.m_vExtraWalkPortals.end() && it->from == n && it->edge == e) { ++count; ++it; }
   return count;
  };
  struct Frag_t { uint32_t node; uint8_t edge; Vector a, b; float len; bool linked; };
  std::vector<Frag_t> frags;
  uint64_t totalEdges = uint64_t(nodeCount) * 3ull;
  uint64_t openEdges = 0, fullyCoveredEdges = 0, partialEdges = 0;
  uint64_t supplementalEdges = 0;
  std::unordered_set<uint64_t> extraEdgeSet;
  for (const auto& p : g.m_vExtraWalkPortals)
   if (extraEdgeSet.insert((uint64_t(p.from) << 8) | p.edge).second) ++supplementalEdges;
  uint64_t widthLt4 = 0, width4to24 = 0, width24to48 = 0, width48to96 = 0, widthGe96 = 0;
  for (uint32_t n = 0; n < nodeCount; ++n)
  {
   for (int e = 0; e < 3; ++e)
   {
    const int pc = fPortalCount(n, uint8_t(e));
    if (pc == 0) { ++openEdges; continue; }
    std::vector<std::pair<Vector,Vector>> fragments;
    g.ForEachUncoveredEdgeFragment(n, uint8_t(e), [&](const Vector& a, const Vector& b)
    {
     fragments.emplace_back(a, b);
    });
    if (fragments.empty()) { ++fullyCoveredEdges; continue; }
    ++partialEdges;
    for (const auto& [a, b] : fragments)
    {
     const float len = std::hypot(b.x - a.x, b.y - a.y);
     if (len < 4.f) ++widthLt4;
     else if (len < 24.f) ++width4to24;
     else if (len < 48.f) ++width24to48;
     else if (len < 96.f) ++width48to96;
     else ++widthGe96;
     frags.push_back({ n, uint8_t(e), a, b, len, false });
    }
   }
  }
  uint64_t linksTotal = links.size(), linksJump = 0, linksDrop = 0, linksDuck = 0;
  uint64_t fromPartialJump = 0, fromPartialDrop = 0, fromPartialDuck = 0;
  uint64_t toPartialJump = 0, toPartialDrop = 0, toPartialDuck = 0;
  uint64_t duplicatePairs = 0;
  std::unordered_set<uint64_t> pairSet;
  auto fMatchFragment = [&](uint32_t node, const Vector& p, bool mark) -> bool
  {
   bool matched = false;
   for (auto& f : frags)
   {
    if (f.node != node) continue;
    if (PointSegmentDist2D(p, f.a, f.b) <= 1.25f)
    {
     if (mark) f.linked = true;
     matched = true;
     return true;
    }
   }
   return matched;
  };
  for (const auto& l : links)
  {
   const uint64_t pair = (uint64_t(l.m_uFrom) << 32) | uint64_t(l.m_uTo);
   if (!pairSet.insert(pair).second) ++duplicatePairs;
   if (l.m_iType == kNavV2LinkJump) ++linksJump;
   else if (l.m_iType == kNavV2LinkDrop) ++linksDrop;
   else if (l.m_iType == kNavV2LinkDuckJump) ++linksDuck;
   const bool srcPartial = l.m_uFrom < nodeCount && fMatchFragment(l.m_uFrom, l.m_vFrom, true);
   const bool dstPartial = l.m_uTo < nodeCount && fMatchFragment(l.m_uTo, l.m_vTo, false);
   if (srcPartial)
   {
    if (l.m_iType == kNavV2LinkJump) ++fromPartialJump;
    else if (l.m_iType == kNavV2LinkDrop) ++fromPartialDrop;
    else if (l.m_iType == kNavV2LinkDuckJump) ++fromPartialDuck;
   }
   if (dstPartial)
   {
    if (l.m_iType == kNavV2LinkJump) ++toPartialJump;
    else if (l.m_iType == kNavV2LinkDrop) ++toPartialDrop;
    else if (l.m_iType == kNavV2LinkDuckJump) ++toPartialDuck;
   }
  }
  uint64_t linkedFrags = 0, unlinkedFrags = 0, linkedWideFrags = 0, unlinkedWideFrags = 0;
  for (const auto& f : frags)
  {
   if (f.linked) ++linkedFrags; else ++unlinkedFrags;
   if (f.len >= 48.f) { if (f.linked) ++linkedWideFrags; else ++unlinkedWideFrags; }
  }
  const std::string& base = name;
  std::cout << "{"
   << "\"map\":\"" << base << "\",\"version\":" << version << ",\"bspKey\":" << bspKey
   << ",\"nodes\":" << nodeCount << ",\"directedEdges\":" << totalEdges
   << ",\"openEdges\":" << openEdges << ",\"fullyCoveredEdges\":" << fullyCoveredEdges
   << ",\"partialDirectedEdges\":" << partialEdges
   << ",\"supplementalPortals\":" << g.m_vExtraWalkPortals.size()
   << ",\"supplementalDirectedEdges\":" << supplementalEdges
   << ",\"fragments\":" << frags.size()
   << ",\"widthBuckets\":{\"lt4\":" << widthLt4 << ",\"w4to24\":" << width4to24
   << ",\"w24to48\":" << width24to48 << ",\"w48to96\":" << width48to96 << ",\"ge96\":" << widthGe96 << "}"
   << ",\"links\":{\"total\":" << linksTotal << ",\"jump\":" << linksJump << ",\"drop\":" << linksDrop
   << ",\"duck\":" << linksDuck << ",\"duplicatePairs\":" << duplicatePairs << "}"
   << ",\"linksFromPartial\":{\"jump\":" << fromPartialJump << ",\"drop\":" << fromPartialDrop
   << ",\"duck\":" << fromPartialDuck << "}"
   << ",\"linksToPartial\":{\"jump\":" << toPartialJump << ",\"drop\":" << toPartialDrop
   << ",\"duck\":" << toPartialDuck << "}"
   << ",\"fragmentsWithLink\":" << linkedFrags << ",\"fragmentsWithoutLink\":" << unlinkedFrags
   << ",\"wideFragmentsWithLink\":" << linkedWideFrags << ",\"wideFragmentsWithoutLink\":" << unlinkedWideFrags
   << ",\"fragmentDetails\":[";
  bool firstFrag = true;
  for (const auto& f : frags)
  {
   if (!firstFrag) std::cout << ",";
   firstFrag = false;
   std::cout << "{\"node\":" << f.node << ",\"edge\":" << int(f.edge)
    << ",\"a\":[" << f.a.x << "," << f.a.y << "," << f.a.z << "]"
    << ",\"b\":[" << f.b.x << "," << f.b.y << "," << f.b.z << "]"
    << ",\"length\":" << f.len << ",\"linked\":" << (f.linked ? "true" : "false") << "}";
  }
  std::cout << "]}\n";
 }
 return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "output/nav_partial_edge/coverage_v74.json")
    parser.add_argument("caches", nargs="*", default=None,
                        help="optional map=path cache pairs; defaults to the eight validated v74 maps")
    args = parser.parse_args()
    caches = DEFAULT_CACHES if not args.caches else [
        tuple(item.split("=", 1)) for item in args.caches
    ]
    source = doors.clipped_source() + CPP
    clip = ROOT / "Unibox/include/Clipper2"
    base = Path(os.environ.get("LOCALAPPDATA", tempfile.gettempdir())) / "Temp/opencode"
    base.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="nav-partial-audit-", dir=base) as directory:
        cpp, exe = Path(directory) / "audit.cpp", Path(directory) / "audit.exe"
        cpp.write_text(source, encoding="utf-8")
        subprocess.run([
            "g++", "-std=c++20", "-O1", "-I", str(clip / "include"),
            "-I", str(ROOT / "Unibox/src/Features/NavBot"), str(cpp),
            str(clip / "src/clipper.engine.cpp"), str(clip / "src/clipper.triangulation.cpp"),
            "-o", str(exe)
        ], check=True)
        result = subprocess.run([str(exe), *[part for pair in caches for part in pair]],
                                check=True, capture_output=True, text=True)
    rows = [json.loads(line) for line in result.stdout.splitlines() if line.strip()]
    report = {
        "cacheVersion": 74,
        "note": "Offline audit rebuilds intra-tile/seam adjacency from cache triangles using production excerpts; cached off-mesh links are classified by endpoint proximity to uncovered fragments of partially covered directed edges.",
        "maps": rows,
    }
    out = args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
