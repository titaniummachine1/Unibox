"""Offline Recast bake reproduction for the lane-6 false walk surface.

Uses production Recast parameters/helpers (extracted from NavEngineV2.cpp) and
the repository Recast sources to capture intermediate stages around the
x=480 seam for the lane-6 platform/ramp geometry. No engine process involved.
"""
import json
import os
from pathlib import Path
import subprocess
import tempfile

import nav_door_test as doors

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "output/nav_partial_fixture/lane6_bake_repro.txt"
ENGINE = (ROOT / "Unibox/src/Features/NavBotV2/NavEngineV2.cpp").read_text()

def excerpt(text, start, end):
    a = text.index(start)
    return text[a:text.index(end, a)]

ERODE = excerpt(ENGINE, "\tbool NavV2NeighborBlocked(", "\t// -------------------------------------------------------------------------\n\t// Recast bake parameters")
NUDGE_FILL = excerpt(ENGINE, "\t// Recast's cell clipping emits", "\tconstexpr unsigned char kRawAreaSlope")
CEIL = excerpt(ENGINE, "\tvoid NavV2ErodeCeilings(", "\tinline uint64_t HashCombine")

CPP_PREAMBLE = r'''
struct Vector4D { float x=0,y=0,z=0,w=0; };
namespace NavV2Geo {
 struct Brush_t { std::vector<Vector4D> m_vPlanes; Vector m_vMins={}, m_vMaxs={}; };
}
constexpr unsigned char kRawAreaSlope = 62;
constexpr int kWalkRadius = 4;
constexpr int kWalkHeight = 31;
constexpr int kStandClearanceCells = 41;
constexpr int kBorder = kWalkRadius + 3; // 7 voxel overlap
constexpr int kTileVoxelsOut = 80;
constexpr int kField = kTileVoxelsOut + kBorder * 2; // 94
constexpr float kWalkableSlope = 45.5f;
constexpr int kMaxEdgeLen = 80;
constexpr float kMaxSimplificationError = 1.3f;
constexpr int kMinRegionArea = 4;
constexpr int kMergeRegionArea = 400;
constexpr int kMaxVertsPerPoly = 6;
constexpr float kDetailSampleDist = 36.f;
constexpr float kDetailSampleMaxError = 4.f;
'''

CPP_MAIN = r'''
#include <array>
#include <cstring>
#include <cstdint>
#include <iostream>
#include <iomanip>
#include <map>
#include <sstream>

struct SolidFace_t { std::vector<std::array<float,3>> pts; };
struct Solid_t
{
 std::vector<std::array<float,3>> tris;
 std::vector<SolidFace_t> faces;
 NavV2Geo::Brush_t brush;
};

static void AddSolid(Solid_t& solid, const std::vector<std::array<float,3>>& verts,
 const std::vector<std::vector<int>>& faceIdx)
{
 std::array<float,3> center{0,0,0};
 for (const auto& v : verts) for (int i=0;i<3;++i) center[i]+=v[i];
 for (int i=0;i<3;++i) center[i]/=float(verts.size());
 NavV2Geo::Brush_t brush;
 brush.m_vMins = {FLT_MAX, FLT_MAX, FLT_MAX};
 brush.m_vMaxs = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
 for (const auto& v : verts) for (int i=0;i<3;++i)
 {
  brush.m_vMins[i] = std::min(brush.m_vMins[i], v[i]);
  brush.m_vMaxs[i] = std::max(brush.m_vMaxs[i], v[i]);
 }
 for (const auto& fi : faceIdx)
 {
  std::vector<std::array<float,3>> poly;
  for (int idx : fi) poly.push_back(verts[idx]);
  // Orient face outward from the solid centroid.
  auto fa = poly[0];
  auto fb = poly[1];
  auto fc = poly[2];
  float ux=fb[0]-fa[0], uy=fb[1]-fa[1], uz=fb[2]-fa[2];
  float vx=fc[0]-fa[0], vy=fc[1]-fa[1], vz=fc[2]-fa[2];
  float nx=uy*vz-uz*vy, ny=uz*vx-ux*vz, nz=ux*vy-uy*vx;
  float fcx=0,fcy=0,fcz=0;
  for (const auto& p : poly) { fcx+=p[0]; fcy+=p[1]; fcz+=p[2]; }
  fcx/=float(poly.size()); fcy/=float(poly.size()); fcz/=float(poly.size());
  if (nx*(fcx-center[0])+ny*(fcy-center[1])+nz*(fcz-center[2]) < 0.f)
   std::reverse(poly.begin(), poly.end());
  // Recompute outward normal and plane.
  fa=poly[0]; fb=poly[1]; fc=poly[2];
  ux=fb[0]-fa[0]; uy=fb[1]-fa[1]; uz=fb[2]-fa[2];
  vx=fc[0]-fa[0]; vy=fc[1]-fa[1]; vz=fc[2]-fa[2];
  nx=uy*vz-uz*vy; ny=uz*vx-ux*vz; nz=ux*vy-uy*vx;
  float len=std::sqrt(nx*nx+ny*ny+nz*nz);
  if (len>1e-6f)
  {
   nx/=len; ny/=len; nz/=len;
   Vector4D pl; pl.x=nx; pl.y=ny; pl.z=nz; pl.w=nx*fa[0]+ny*fa[1]+nz*fa[2];
   brush.m_vPlanes.push_back(pl);
  }
  for (size_t i=1;i+1<poly.size();++i)
  {
   solid.tris.push_back(poly[0]);
   solid.tris.push_back(poly[i]);
   solid.tris.push_back(poly[i+1]);
   SolidFace_t face; face.pts = {poly[0], poly[i], poly[i+1]};
   solid.faces.push_back(face);
  }
 }
 solid.brush = brush;
}

static void AddBox(Solid_t& s, float x0,float x1,float y0,float y1,float z0,float z1)
{
 std::vector<std::array<float,3>> v = {
  {x0,y0,z0},{x1,y0,z0},{x1,y1,z0},{x0,y1,z0},
  {x0,y0,z1},{x1,y0,z1},{x1,y1,z1},{x0,y1,z1}
 };
 std::vector<std::vector<int>> faces = {
  {0,1,2,3}, {4,5,6,7}, {0,1,5,4}, {2,3,7,6}, {0,3,7,4}, {1,2,6,5}
 };
 AddSolid(s,v,faces);
}

static void AddRamp(Solid_t& s, float x0,float x1,float y0,float y1,float zb,float zlo,float zhi)
{
 std::vector<std::array<float,3>> v = {
  {x0,y0,zb},{x1,y0,zb},{x1,y1,zb},{x0,y1,zb},
  {x0,y0,zlo},{x1,y0,zlo},{x1,y1,zhi},{x0,y1,zhi}
 };
 std::vector<std::vector<int>> faces = {
  {4,5,6,7}, {0,1,2,3}, {0,1,5,4}, {1,2,6,5}, {2,3,7,6}, {3,0,4,7}
 };
 AddSolid(s,v,faces);
}

static float CellWorldX(float bminX, int ix) { return bminX + (ix + 0.5f) * 6.f; }
static float CellWorldY(float bminZ, int iz) { return bminZ + (iz + 0.5f) * 6.f; }

static void DumpRawSpans(const rcHeightfield& hf, const char* tag)
{
 std::cout << "STAGE " << tag << "\n";
 for (int iz : {22,35,47,55,59,60,61,62})
 {
  for (int ix : {84,85,86,87})
  {
   if (ix<0||iz<0||ix>=hf.width||iz>=hf.height) continue;
   std::cout << " raw x=" << CellWorldX(hf.bmin[0],ix) << " y=" << CellWorldY(hf.bmin[2],iz)
    << " ix=" << ix << " iz=" << iz << " spans:";
   for (const rcSpan* s=hf.spans[ix+iz*hf.width]; s; s=s->next)
    std::cout << " (" << int(s->smin) << "," << int(s->smax) << ",a" << int(s->area) << ")";
   std::cout << "\n";
  }
 }
}

static void DumpCompact(const rcCompactHeightfield& chf, const char* tag)
{
 std::cout << "STAGE " << tag << "\n";
 for (int iz : {22,35,47,55,59,60,61,62})
 {
  for (int ix : {84,85,86,87})
  {
   if (ix<0||iz<0||ix>=chf.width||iz>=chf.height) continue;
   const rcCompactCell& c = chf.cells[ix + iz*chf.width];
   std::cout << " " << tag << " x=" << CellWorldX(chf.bmin[0],ix) << " y=" << CellWorldY(chf.bmin[2],iz)
    << " ix=" << ix << " iz=" << iz << " spans:";
   for (int i=int(c.index), n=int(c.index+c.count); i<n; ++i)
   {
    const rcCompactSpan& s = chf.spans[i];
    std::cout << " (y" << int(s.y) << ",h" << int(s.h) << ",a" << int(chf.areas[i])
     << ",reg" << int(s.reg) << ",z" << (chf.bmin[1] + s.y*chf.ch) << ")";
   }
   std::cout << "\n";
  }
 }
}

static void DumpContours(const rcContourSet& cset, const char* tag)
{
 std::cout << "STAGE " << tag << " contours=" << cset.nconts << "\n";
 for (int ci=0; ci<cset.nconts; ++ci)
 {
  const rcContour& c = cset.conts[ci];
  bool near = false;
  for (int i=0;i<c.nverts;++i)
  {
   const int* v = &c.verts[i*4];
   float wx = cset.bmin[0] + v[0]*cset.cs;
   float wz = cset.bmin[2] + v[2]*cset.cs;
   if (wx > 430.f && wx < 530.f && wz > 2400.f && wz < 2800.f) near = true;
  }
  if (!near) continue;
  std::cout << " contour " << ci << " reg=" << int(c.reg) << " area=" << int(c.area) << " nverts=" << c.nverts << ":";
  for (int i=0;i<c.nverts;++i)
  {
   const int* v=&c.verts[i*4];
   std::cout << " [" << (cset.bmin[0]+v[0]*cset.cs) << "," << (cset.bmin[2]+v[2]*cset.cs)
    << ",z" << (cset.bmin[1]+v[1]*cset.ch) << ",r" << v[3] << "]";
  }
  std::cout << "\n";
 }
}

static void DumpPolyMesh(const rcPolyMesh& mesh, const char* tag)
{
 std::cout << "STAGE " << tag << " nverts=" << mesh.nverts << " npolys=" << mesh.npolys << "\n";
 for (int i=0;i<mesh.nverts;++i)
 {
  const unsigned short* v=&mesh.verts[i*3];
  float wx=mesh.bmin[0]+v[0]*mesh.cs;
  float wz=mesh.bmin[2]+v[2]*mesh.cs;
  if (wx<430||wx>530||wz<2400||wz>2800) continue;
  std::cout << " polyvert " << i << " [" << wx << "," << wz << ",z" << (mesh.bmin[1]+v[1]*mesh.ch) << "] idx(" << v[0] << "," << v[1] << "," << v[2] << ")\n";
 }
 for (int pi=0; pi<mesh.npolys; ++pi)
 {
  const unsigned short* p=&mesh.polys[pi*2*mesh.nvp];
  bool near=false;
  for (int j=0;j<mesh.nvp && p[j]!=0xffff;++j)
  {
   const unsigned short* v=&mesh.verts[p[j]*3];
   float wx=mesh.bmin[0]+v[0]*mesh.cs;
   float wz=mesh.bmin[2]+v[2]*mesh.cs;
   if (wx>430&&wx<530&&wz>2400&&wz<2800) near=true;
  }
  if (!near) continue;
  std::cout << " poly " << pi << " reg=" << int(mesh.regs[pi]) << " area=" << int(mesh.areas[pi]) << " verts:";
  for (int j=0;j<mesh.nvp && p[j]!=0xffff;++j)
  {
   const unsigned short* v=&mesh.verts[p[j]*3];
   std::cout << " [" << (mesh.bmin[0]+v[0]*mesh.cs) << "," << (mesh.bmin[2]+v[2]*mesh.cs)
    << ",z" << (mesh.bmin[1]+v[1]*mesh.ch) << "]";
  }
  std::cout << "\n";
 }
}

static void DumpDetail(const rcPolyMeshDetail& detail, const char* tag)
{
 std::cout << "STAGE " << tag << " meshes=" << detail.nmeshes << " verts=" << detail.nverts << " tris=" << detail.ntris << "\n";
 for (int mi=0; mi<detail.nmeshes; ++mi)
 {
  const unsigned int vBase=detail.meshes[mi*4+0];
  const unsigned int tStart=detail.meshes[mi*4+2];
  const unsigned int tCount=detail.meshes[mi*4+3];
  for (unsigned int tt=0; tt<tCount; ++tt)
  {
   const unsigned int t=tStart+tt;
   unsigned char a=detail.tris[t*4+0], b=detail.tris[t*4+1], c=detail.tris[t*4+2];
   const float* pa=&detail.verts[(vBase+a)*3];
   const float* pb=&detail.verts[(vBase+b)*3];
   const float* pc=&detail.verts[(vBase+c)*3];
   bool near = (pa[0]>430&&pa[0]<530&&pa[2]>2400&&pa[2]<2800)
    || (pb[0]>430&&pb[0]<530&&pb[2]>2400&&pb[2]<2800)
    || (pc[0]>430&&pc[0]<530&&pc[2]>2400&&pc[2]<2800);
   if (!near) continue;
   auto show=[&](const float* p){ std::cout << "[" << p[0] << "," << p[2] << ",z" << p[1] << "]"; };
   std::cout << " detailtri mesh" << mi << "_" << tt << " "; show(pa); show(pb); show(pc); std::cout << "\n";
  }
 }
}

static void BakeTile(int tx, int ty, const std::vector<Solid_t>& solids,
 const std::vector<std::array<float,3>>& allTrisSource, const std::vector<uint8_t>& allAreas,
 float yMin, float yMax)
{
 const float flPad = float(kBorder) * kCellSize;
 const float coreMinX = float(tx) * kTileWorld;
 const float coreMinY = float(ty) * kTileWorld;
 // Recast coords conversion matching production (source A,C,B).
 std::vector<float> recast(allTrisSource.size()*9);
 for (size_t i=0;i<allTrisSource.size();++i)
 {
  const auto& A=allTrisSource[i*3+0]; const auto& B=allTrisSource[i*3+1]; const auto& C=allTrisSource[i*3+2];
  float* p=&recast[i*9];
  p[0]=A[0]; p[1]=A[2]; p[2]=A[1];
  p[3]=C[0]; p[4]=C[2]; p[5]=C[1];
  p[6]=B[0]; p[7]=B[2]; p[8]=B[1];
 }
 std::vector<int> vInput;
 for (size_t i=0;i<allTrisSource.size();++i)
 {
  const float* p=&recast[i*9];
  float minx=std::min({p[0],p[3],p[6]}), maxx=std::max({p[0],p[3],p[6]});
  float minz=std::min({p[2],p[5],p[8]}), maxz=std::max({p[2],p[5],p[8]});
  if (maxx < coreMinX-flPad || minx > coreMinX+kTileWorld+flPad) continue;
  if (maxz < coreMinY-flPad || minz > coreMinY+kTileWorld+flPad) continue;
  vInput.push_back(int(i));
 }
 std::vector<float> vVerts; std::vector<int> vIdx; std::vector<unsigned char> vAreas;
 vVerts.reserve(vInput.size()*9);
 for (int gi : vInput)
 {
  float vTri[9]; std::memcpy(vTri,&recast[size_t(gi)*9],sizeof(vTri));
  NavV2NudgeGridAlignedVerticalTri(vTri,kCellSize,coreMinX-flPad,coreMinY-flPad);
  int base=int(vVerts.size()/3);
  vVerts.insert(vVerts.end(),vTri,vTri+9);
  vIdx.push_back(base); vIdx.push_back(base+1); vIdx.push_back(base+2);
  vAreas.push_back(allAreas[size_t(gi)]);
 }
 std::cout << "TILE tx=" << tx << " ty=" << ty << " inputTris=" << vInput.size() << "\n";
 rcConfig cfg{};
 cfg.cs=kCellSize; cfg.ch=kCellHeight; cfg.tileSize=80; cfg.borderSize=kBorder;
 cfg.width=kField; cfg.height=kField;
 cfg.bmin[0]=coreMinX-flPad; cfg.bmin[1]=yMin; cfg.bmin[2]=coreMinY-flPad;
 cfg.bmax[0]=cfg.bmin[0]+float(cfg.width)*cfg.cs; cfg.bmax[1]=yMax; cfg.bmax[2]=cfg.bmin[2]+float(cfg.height)*cfg.cs;
 cfg.walkableSlopeAngle=kWalkableSlope; cfg.walkableHeight=kWalkHeight; cfg.walkableClimb=10;
 cfg.walkableRadius=kWalkRadius; cfg.maxEdgeLen=kMaxEdgeLen;
 cfg.maxSimplificationError=kMaxSimplificationError; cfg.minRegionArea=kMinRegionArea;
 cfg.mergeRegionArea=kMergeRegionArea; cfg.maxVertsPerPoly=kMaxVertsPerPoly;
 cfg.detailSampleDist=kDetailSampleDist; cfg.detailSampleMaxError=kDetailSampleMaxError;
 rcContext ctx(false);
 rcHeightfield* pHF=rcAllocHeightfield();
 rcCreateHeightfield(&ctx,*pHF,cfg.width,cfg.height,cfg.bmin,cfg.bmax,cfg.cs,cfg.ch);
 std::vector<int> order(vInput.size()); std::iota(order.begin(),order.end(),0);
 std::stable_partition(order.begin(),order.end(),[&](int i){return vAreas[size_t(i)]!=RC_NULL_AREA;});
 std::vector<int> sIdx; std::vector<unsigned char> sAreas;
 for (int i : order)
 {
  sIdx.push_back(vIdx[size_t(i)*3+0]); sIdx.push_back(vIdx[size_t(i)*3+1]); sIdx.push_back(vIdx[size_t(i)*3+2]);
  sAreas.push_back(vAreas[size_t(i)]);
 }
 rcRasterizeTriangles(&ctx,vVerts.data(),int(vVerts.size()/3),sIdx.data(),sAreas.data(),int(vInput.size()),*pHF,1);
 for (const auto& solid : solids) NavV2FillBrushSpans(ctx,*pHF,solid.brush);
 rcFilterWalkableLowHeightSpans(&ctx,cfg.walkableHeight,*pHF);
 DumpRawSpans(*pHF,"raw_after_raster_brush_filter");
 rcCompactHeightfield* pCHF=rcAllocCompactHeightfield();
 rcBuildCompactHeightfield(&ctx,cfg.walkableHeight,cfg.walkableClimb,*pHF,*pCHF);
 DumpCompact(*pCHF,"compact_before_classify");
 for (int i=0;i<pCHF->spanCount;++i)
 {
  if (pCHF->areas[i]==RC_NULL_AREA) continue;
  bool slope = pCHF->areas[i]==kRawAreaSlope;
  const rcCompactSpan& span=pCHF->spans[i];
  pCHF->areas[i] = span.h < kStandClearanceCells ? kNavV2AreaCrouch : (slope ? kNavV2AreaSlope : kNavV2AreaStand);
 }
 DumpCompact(*pCHF,"compact_classified");
 NavV2ErodeWalls(*pCHF,*pHF,cfg.walkableRadius);
 NavV2ErodeCeilings(*pCHF,*pHF,cfg.walkableRadius);
 DumpCompact(*pCHF,"compact_after_erosion");
 rcFreeHeightField(pHF); pHF=nullptr;
 rcBuildDistanceField(&ctx,*pCHF);
 rcBuildRegions(&ctx,*pCHF,cfg.borderSize,cfg.minRegionArea,cfg.mergeRegionArea);
 DumpCompact(*pCHF,"compact_after_regions");
 rcContourSet* pCSet=rcAllocContourSet();
 rcBuildContours(&ctx,*pCHF,cfg.maxSimplificationError,cfg.maxEdgeLen,*pCSet,
  RC_CONTOUR_TESS_WALL_EDGES | RC_CONTOUR_TESS_AREA_EDGES);
 DumpContours(*pCSet,"contours");
 rcPolyMesh* pMesh=rcAllocPolyMesh();
 rcBuildPolyMesh(&ctx,*pCSet,cfg.maxVertsPerPoly,*pMesh);
 DumpPolyMesh(*pMesh,"polymesh");
 rcPolyMeshDetail* pDetail=rcAllocPolyMeshDetail();
 rcBuildPolyMeshDetail(&ctx,*pMesh,*pCHF,cfg.detailSampleDist,cfg.detailSampleMaxError,*pDetail);
 DumpDetail(*pDetail,"detail");
 rcFreeCompactHeightfield(pCHF); rcFreeContourSet(pCSet); rcFreePolyMesh(pMesh); rcFreePolyMeshDetail(pDetail);
}

int main()
{
 Solid_t a; AddBox(a,240,480,2460,2756,-32,0);
 Solid_t ramp; AddRamp(ramp,480,720,2460,2756,-200,0,-160);
 std::vector<Solid_t> solids={a,ramp};
 std::vector<std::array<float,3>> tris;
 for (const auto& s : solids)
  for (const auto& t : s.tris) tris.push_back(t);
 std::vector<float> recast(tris.size()*3);
 for (size_t i=0;i<tris.size()/3;++i)
 {
  const auto& A=tris[i*3+0]; const auto& B=tris[i*3+1]; const auto& C=tris[i*3+2];
  float* p=&recast[i*9];
  p[0]=A[0]; p[1]=A[2]; p[2]=A[1];
  p[3]=C[0]; p[4]=C[2]; p[5]=C[1];
  p[6]=B[0]; p[7]=B[2]; p[8]=B[1];
 }
 size_t nt=tris.size()/3;
 std::vector<int> idx(nt*3); std::iota(idx.begin(),idx.end(),0);
 std::vector<unsigned char> areas(nt,RC_NULL_AREA);
 rcContext mk(false);
 rcMarkWalkableTriangles(&mk,kWalkableSlope,recast.data(),int(nt*3),idx.data(),int(nt),areas.data());
 for (size_t i=0;i<nt;++i)
 {
  if (areas[i]==RC_NULL_AREA) continue;
  const float* p=&recast[i*9];
  float ux=p[3]-p[0], uy=p[4]-p[1], uz=p[5]-p[2];
  float vx=p[6]-p[0], vy=p[7]-p[1], vz=p[8]-p[2];
  float nx=uy*vz-uz*vy, ny=uz*vx-ux*vz, nz=ux*vy-uy*vx;
  float len=std::sqrt(nx*nx+ny*ny+nz*nz);
  if (len>1e-6f && ny/len < 0.9781476f) areas[i]=kRawAreaSlope;
 }
 BakeTile(0,5,solids,tris,areas,-734.f,736.f);
 BakeTile(1,5,solids,tris,areas,-734.f,736.f);
 return 0;
}
'''

source = ('#include "Recast.h"\n' + doors.clipped_source() + CPP_PREAMBLE + ERODE + NUDGE_FILL + CEIL + CPP_MAIN)

if __name__ == '__main__':
    recast_dir = ROOT / "Unibox/include/Recast"
    recast_sources = sorted((recast_dir / "Source").glob("*.cpp"))
    clip = ROOT / "Unibox/include/Clipper2"
    base = Path(os.environ.get("LOCALAPPDATA", tempfile.gettempdir())) / "Temp/opencode"
    base.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="nav-lane6-bake-", dir=base) as directory:
        cpp, exe = Path(directory)/"bake.cpp", Path(directory)/"bake.exe"
        cpp.write_text(source, encoding="utf-8")
        cmd = ["g++", "-std=c++20", "-O1",
               "-I", str(recast_dir), "-I", str(clip/"include"), "-I", str(ROOT/"Unibox/src/Features/NavBot"),
               str(cpp), *[str(s) for s in recast_sources],
               str(clip/"src/clipper.engine.cpp"), str(clip/"src/clipper.triangulation.cpp"),
               "-o", str(exe)]
        subprocess.run(cmd, check=True)
        res = subprocess.run([str(exe)], capture_output=True, text=True, check=True)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(res.stdout, encoding="utf-8")
    text = res.stdout
    coarse_flat = "[480,2502,z2] [462,2496,z2]" in text and "poly 1 reg=5 area=1 verts: [480,2502,z2]" in text
    detail_bad = "[480,2727.75,z-140]" in text
    print(f"wrote {OUT} ({len(text.splitlines())} lines)")
    print(f"coarse_platform_flat={coarse_flat} detail_ramp_vertex_reproduced={detail_bad}")
