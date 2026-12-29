"""Offline spatial-client connectivity comparison probe for saved navc files.

For each query point (x y targetZ) finds the nearest nav triangle containing XY
and reports node id, triangle elevation, local walk degree and connected
component size after rebuilding the production intra-tile and seam graph.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile

import nav_door_test as doors
from nav_phase4_v75_validate import V74, V75, IN

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "output/nav_realmap/v75_targeted_connectivity.json"

CPP = r'''
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

struct ProbeHeader_t
{
 char magic[8];
 uint32_t version;
 uint32_t headerSize;
 uint64_t bspKey;
 uint64_t params;
 int32_t minTx, minTy, countX, countY;
 uint32_t tileCount, linkCount, nodeCount;
};
static_assert(sizeof(ProbeHeader_t) == 64);

static bool LoadCache(const std::string& path, CNavEngineV2& g, std::vector<NavV2Link_t>& links, uint32_t& version)
{
 FILE* f = std::fopen(path.c_str(), "rb");
 if (!f) return false;
 ProbeHeader_t hdr{};
 if (std::fread(&hdr, sizeof(hdr), 1, f) != 1) { std::fclose(f); return false; }
 if (std::memcmp(hdr.magic, "NAVV2CA1", 8) != 0 || hdr.headerSize != sizeof(hdr)) { std::fclose(f); return false; }
 version = hdr.version;
 g.m_vTiles.resize(hdr.tileCount);
 uint64_t sum = 0;
 for (uint32_t ti = 0; ti < hdr.tileCount; ++ti)
 {
  int32_t tx = 0, ty = 0; uint32_t nt = 0;
  if (std::fread(&tx, 4, 1, f) != 1 || std::fread(&ty, 4, 1, f) != 1 || std::fread(&nt, 4, 1, f) != 1) { std::fclose(f); return false; }
  auto& tile = g.m_vTiles[ti]; tile.m_iTx = tx; tile.m_iTy = ty; tile.m_vTris.resize(nt);
  for (uint32_t i = 0; i < nt; ++i)
  {
   float x[9]; uint8_t area = 0;
   if (std::fread(x, sizeof(x), 1, f) != 1 || std::fread(&area, 1, 1, f) != 1) { std::fclose(f); return false; }
   auto& t = tile.m_vTris[i];
   t.m_vA = { x[0], x[1], x[2] }; t.m_vB = { x[3], x[4], x[5] }; t.m_vC = { x[6], x[7], x[8] }; t.m_iArea = area;
  }
  sum += nt;
 }
 if (sum != hdr.nodeCount) { std::fclose(f); return false; }
 links.resize(hdr.linkCount);
 for (uint32_t i = 0; i < hdr.linkCount; ++i)
 {
  uint32_t typ = 0; float a[3], b[3];
  if (std::fread(&links[i].m_uFrom, 4, 1, f) != 1 || std::fread(&links[i].m_uTo, 4, 1, f) != 1
   || std::fread(&typ, 4, 1, f) != 1 || std::fread(a, sizeof(a), 1, f) != 1 || std::fread(b, sizeof(b), 1, f) != 1)
  { std::fclose(f); return false; }
  links[i].m_iType = uint8_t(typ); links[i].m_vFrom = { a[0], a[1], a[2] }; links[i].m_vTo = { b[0], b[1], b[2] };
 }
 for (uint32_t i = 0; i < hdr.linkCount; ++i)
 {
  float s[6];
  if (std::fread(s, sizeof(s), 1, f) != 1) { std::fclose(f); return false; }
  links[i].fromHalf = { s[0], s[1], s[2] }; links[i].toHalf = { s[3], s[4], s[5] };
 }
 std::fclose(f);
 return true;
}

struct DSU
{
 std::vector<size_t> p, sz;
 explicit DSU(size_t n) : p(n), sz(n, 1) { std::iota(p.begin(), p.end(), 0); }
 size_t find(size_t x) { while (p[x] != x) { p[x] = p[p[x]]; x = p[x]; } return x; }
 void unite(size_t a, size_t b) { a = find(a); b = find(b); if (a != b) { if (sz[a] < sz[b]) std::swap(a, b); p[b] = a; sz[a] += sz[b]; } }
};

int main(int argc, char** argv)
{
 if (argc < 2) return 2;
 CNavEngineV2 g; std::vector<NavV2Link_t> links; uint32_t version = 0;
 if (!LoadCache(argv[1], g, links, version)) { std::printf("ERROR load\n"); return 1; }
 g.AssignNodeIds(); g.BuildNodeLookup(); g.BuildIntraTileAdjacency(); g.BuildSeamAdjacency(nullptr);
 const size_t n = g.m_uNodeCount;
 DSU dsu(n);
 std::vector<int> degree(n, 0);
 for (uint32_t u = 0; u < n; ++u)
 {
  g.ForEachWalkPortal(u, [&](uint32_t v, uint8_t, uint16_t s, uint16_t e)
  {
   if (s >= e || v >= n) return;
   ++degree[u]; dsu.unite(u, v);
  });
 }
 for (const auto& l : links)
  if (l.m_uFrom < n && l.m_uTo < n) { ++degree[l.m_uFrom]; dsu.unite(l.m_uFrom, l.m_uTo); }
 double x = 0, y = 0, target = 0;
 while (std::scanf("%lf %lf %lf", &x, &y, &target) == 3)
 {
  int best = -1; double bestZ = 0, bestDelta = 1e30;
  for (uint32_t u = 0; u < n; ++u)
  {
   const uint32_t ti = g.m_vNodeTile[u], tr = g.m_vNodeTri[u];
   if (ti >= g.m_vTiles.size() || tr >= g.m_vTiles[ti].m_vTris.size()) continue;
   const auto& t = g.m_vTiles[ti].m_vTris[tr];
   const double ax = t.m_vA.x, ay = t.m_vA.y, az = t.m_vA.z;
   const double bx = t.m_vB.x, by = t.m_vB.y, bz = t.m_vB.z;
   const double cx = t.m_vC.x, cy = t.m_vC.y, cz = t.m_vC.z;
   const double den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
   if (std::fabs(den) < 1e-9) continue;
   const double l1 = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / den;
   const double l2 = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / den;
   const double l3 = 1.0 - l1 - l2;
   if (l1 < -1e-4 || l2 < -1e-4 || l3 < -1e-4) continue;
   const double z = l1 * az + l2 * bz + l3 * cz;
   const double delta = std::fabs(z - target);
   if (delta < bestDelta) { bestDelta = delta; best = int(u); bestZ = z; }
  }
  if (best < 0 || bestDelta > 100.0)
   std::printf("RESULT %.3f %.3f %.3f -1 0.000 -1 -1 0 0 0 %.3f\n", x, y, target, bestDelta);
  else
  {
   const size_t root = dsu.find(size_t(best));
   std::printf("RESULT %.3f %.3f %.3f %d %.3f %u %u %d %zu %u %.3f\n",
    x, y, target, best, bestZ, g.m_vNodeTile[best], g.m_vNodeTri[best], degree[best], dsu.sz[root], version, bestDelta);
  }
 }
 return 0;
}
'''

def build_probe():
    clip = ROOT / "Unibox/include/Clipper2"
    base = Path(os.environ.get("LOCALAPPDATA", tempfile.gettempdir())) / "Temp/opencode"
    base.mkdir(parents=True, exist_ok=True)
    tmp = tempfile.TemporaryDirectory(prefix="nav-v75-conn-", dir=base)
    directory = Path(tmp.name)
    cpp, exe = directory / "probe.cpp", directory / "probe.exe"
    cpp.write_text(doors.clipped_source() + CPP, encoding="utf-8")
    subprocess.run([
        "g++", "-std=c++20", "-O1", "-I", str(clip / "include"),
        "-I", str(ROOT / "Unibox/src/Features/NavBot"), str(cpp),
        str(clip / "src/clipper.engine.cpp"), str(clip / "src/clipper.triangulation.cpp"),
        "-o", str(exe)], check=True)
    return tmp, exe


def probe(exe, cache, points):
    lines = "\n".join(f"{x:.6f} {y:.6f} {z:.6f}" for x, y, z in points) + "\n"
    res = subprocess.run([str(exe), str(cache)], input=lines, capture_output=True, text=True, check=True)
    rows = []
    for line in res.stdout.splitlines():
        if not line.startswith("RESULT "):
            continue
        p = line.split()
        rows.append({"x": float(p[1]), "y": float(p[2]), "targetZ": float(p[3]),
                     "node": int(p[4]), "triZ": float(p[5]), "tileX": int(p[6]),
                     "tileY": int(p[7]), "degree": int(p[8]), "component": int(p[9]),
                     "version": int(p[10]), "delta": float(p[11])})
    return rows


def main():
    src = json.loads(IN.read_text())
    report = {"source": str(IN), "maps": [], "totals": {
        "v74Probed": 0, "v75Probed": 0, "v75Connected": 0,
        "v74Connected": 0}}
    tmp, exe = build_probe()
    try:
        for map_entry in src["maps"]:
            map_name = map_entry["map"]
            rows = [r for r in map_entry["validated"] if r["belowFloorSamples"] >= 2]
            if not rows:
                continue
            tri_points = []
            for row in rows:
                tri = row["triangle"]
                anom = row["anomalousVertex"]
                pair = [j for j in range(3) if j != anom]
                flat = (tri[pair[0]][2] + tri[pair[1]][2]) * 0.5
                for wa, wb, wc in [
                    (0.34, 0.33, 0.33), (0.55, 0.25, 0.20), (0.20, 0.55, 0.25),
                    (0.20, 0.25, 0.55), (0.45, 0.45, 0.10), (0.45, 0.10, 0.45),
                    (0.10, 0.45, 0.45)]:
                    x = tri[0][0] * wa + tri[1][0] * wb + tri[2][0] * wc
                    y = tri[0][1] * wa + tri[1][1] * wb + tri[2][1] * wc
                    tri_points.append((x, y, flat))
            r74 = probe(exe, V74 / (map_name + ".navc"), tri_points)
            r75 = probe(exe, V75 / (map_name + ".navc"), tri_points)
            map_rows = []
            offset = 0
            for row in rows:
                pts = tri_points[offset:offset + len(r74) // len(rows)]
                # Use exactly 7 points per candidate.
                pts = tri_points[offset:offset + 7]
                p74 = r74[offset:offset + 7]
                p75 = r75[offset:offset + 7]
                offset += 7
                map_rows.append({"node_v74": row["node"], "points": pts,
                                 "v74": p74, "v75": p75})
            report["totals"]["v74Probed"] += sum(1 for p in r74 if p["node"] >= 0)
            report["totals"]["v75Probed"] += sum(1 for p in r75 if p["node"] >= 0)
            report["totals"]["v74Connected"] += sum(1 for p in r74 if p["degree"] > 0)
            report["totals"]["v75Connected"] += sum(1 for p in r75 if p["degree"] > 0)
            report["maps"].append({"map": map_name, "candidates": map_rows})
            print(f"{map_name}: points={len(tri_points)} "
                  f"v74nodes={sum(1 for p in r74 if p['node']>=0)} "
                  f"v75nodes={sum(1 for p in r75 if p['node']>=0)} "
                  f"v74deg>0={sum(1 for p in r74 if p['degree']>0)} "
                  f"v75deg>0={sum(1 for p in r75 if p['degree']>0)} "
                  f"v75component>1={sum(1 for p in r75 if p['component']>1)}")
    finally:
        tmp.cleanup()
    OUT.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report["totals"], indent=2))
    print(OUT)


if __name__ == "__main__":
    main()
