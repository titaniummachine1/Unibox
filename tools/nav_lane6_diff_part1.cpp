
#include <chrono>
#include <cmath>

const char* g_dbg_scenario = nullptr;
int g_dbg_detail = 0;
int g_detail_fix_mode = 0;
int g_detail_fix_count = 0;

static void AddRampX(Solid_t& s, float x0,float x1,float y0,float y1,float zb,float zlo,float zhi)
{
 std::vector<std::array<float,3>> v = {
  {x0,y0,zb},{x1,y0,zb},{x1,y1,zb},{x0,y1,zb},
  {x0,y0,zlo},{x1,y0,zhi},{x1,y1,zhi},{x0,y1,zlo}
 };
 std::vector<std::vector<int>> faces = {
  {4,5,6,7},{0,1,2,3},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}
 };
 AddSolid(s,v,faces);
}

static void AddPrismTopZ(Solid_t& s, const std::vector<std::array<float,2>>& poly,
 const std::vector<float>& topZ, float zBot)
{
 const int n = int(poly.size());
 std::vector<std::array<float,3>> v;
 v.reserve(size_t(n)*2);
 for (int i=0;i<n;++i) v.push_back({poly[i][0],poly[i][1],zBot});
 for (int i=0;i<n;++i) v.push_back({poly[i][0],poly[i][1],topZ[i]});
 std::vector<std::vector<int>> faces;
 std::vector<int> top,bottom;
 for (int i=0;i<n;++i) top.push_back(n+i);
 for (int i=0;i<n;++i) bottom.push_back(i);
 faces.push_back(top);
 faces.push_back(bottom);
 for (int i=0;i<n;++i)
 {
  int j=(i+1)%n;
  faces.push_back({i,j,n+j,n+i});
 }
 AddSolid(s,v,faces);
}

static void AddPrism(Solid_t& s, const std::vector<std::array<float,2>>& poly, float zBot, float zTop)
{
 AddPrismTopZ(s,poly,std::vector<float>(poly.size(),zTop),zBot);
}

struct STri { Vector a, b, c; uint8_t area; };
struct TileOut { int tx=0, ty=0; std::vector<STri> tris; };

static float FlatAreaXY(const STri& t)
{
 const float ax=t.b.x-t.a.x, ay=t.b.y-t.a.y;
 const float bx=t.c.x-t.a.x, by=t.c.y-t.a.y;
 return 0.5f*std::fabs(ax*by-ay*bx);
}

static void BakeTileEx(int tx, int ty, const std::vector<Solid_t>& solids,
 const std::vector<std::array<float,3>>& allTris, const std::vector<uint8_t>& allAreas,
 float yMin, float yMax, bool coarseOnly, TileOut& out)
{
 out.tx=tx; out.ty=ty; out.tris.clear();
 const float flPad=float(kBorder)*kCellSize;
 const float coreMinX=float(tx)*kTileWorld;
 const float coreMinY=float(ty)*kTileWorld;
 std::vector<float> recast(allTris.size()*3);
 for (size_t i=0;i<allTris.size()/3;++i)
 {
  const auto& A=allTris[i*3+0]; const auto& B=allTris[i*3+1]; const auto& C=allTris[i*3+2];
  float* p=&recast[i*9];
  p[0]=A[0]; p[1]=A[2]; p[2]=A[1];
  p[3]=C[0]; p[4]=C[2]; p[5]=C[1];
  p[6]=B[0]; p[7]=B[2]; p[8]=B[1];
 }
 std::vector<int> vInput;
 for (size_t i=0;i<allTris.size()/3;++i)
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
 rcCompactHeightfield* pCHF=rcAllocCompactHeightfield();
 rcBuildCompactHeightfield(&ctx,cfg.walkableHeight,cfg.walkableClimb,*pHF,*pCHF);
 for (int i=0;i<pCHF->spanCount;++i)
 {
  if (pCHF->areas[i]==RC_NULL_AREA) continue;
  bool slope=pCHF->areas[i]==kRawAreaSlope;
  const rcCompactSpan& span=pCHF->spans[i];
  pCHF->areas[i] = span.h < kStandClearanceCells ? kNavV2AreaCrouch : (slope ? kNavV2AreaSlope : kNavV2AreaStand);
 }
 NavV2ErodeWalls(*pCHF,*pHF,cfg.walkableRadius);
 NavV2ErodeCeilings(*pCHF,*pHF,cfg.walkableRadius);
 rcFreeHeightField(pHF); pHF=nullptr;
 rcBuildDistanceField(&ctx,*pCHF);
 rcBuildRegions(&ctx,*pCHF,cfg.borderSize,cfg.minRegionArea,cfg.mergeRegionArea);
 rcContourSet* pCSet=rcAllocContourSet();
 rcBuildContours(&ctx,*pCHF,cfg.maxSimplificationError,cfg.maxEdgeLen,*pCSet,
  RC_CONTOUR_TESS_WALL_EDGES | RC_CONTOUR_TESS_AREA_EDGES);
 rcPolyMesh* pMesh=rcAllocPolyMesh();
 rcBuildPolyMesh(&ctx,*pCSet,cfg.maxVertsPerPoly,*pMesh);
 if (coarseOnly)
 {
  for (int pi=0;pi<pMesh->npolys;++pi)
  {
   unsigned char area=pMesh->areas[pi];
   if (area==RC_NULL_AREA) continue;
   if (area!=kNavV2AreaStand && area!=kNavV2AreaCrouch && area!=kNavV2AreaSlope) area=kNavV2AreaStand;
   const unsigned short* p=&pMesh->polys[pi*2*pMesh->nvp];
   std::vector<Vector> pv;
   for (int j=0;j<pMesh->nvp && p[j]!=0xffff;++j)
   {
    const unsigned short* v=&pMesh->verts[p[j]*3];
    pv.push_back({pMesh->bmin[0]+v[0]*pMesh->cs, pMesh->bmin[2]+v[2]*pMesh->cs,
     pMesh->bmin[1]+v[1]*pMesh->ch});
   }
   for (size_t j=1;j+1<pv.size();++j)
    out.tris.push_back({pv[0],pv[j],pv[j+1],area});
  }
 }
 else
 {
  rcPolyMeshDetail* pDetail=rcAllocPolyMeshDetail();
  rcBuildPolyMeshDetail(&ctx,*pMesh,*pCHF,cfg.detailSampleDist,cfg.detailSampleMaxError,*pDetail);
  for (int pi=0;pi<pMesh->npolys;++pi)
  {
   unsigned char area=pMesh->areas[pi];
   if (area==RC_NULL_AREA) continue;
   if (area!=kNavV2AreaStand && area!=kNavV2AreaCrouch && area!=kNavV2AreaSlope) area=kNavV2AreaStand;
   const unsigned int vb=pDetail->meshes[pi*4+0];
   const unsigned int ts=pDetail->meshes[pi*4+2];
   const unsigned int tc=pDetail->meshes[pi*4+3];
   for (unsigned int tt=0;tt<tc;++tt)
   {
    const unsigned int t=ts+tt;
    const unsigned char ia=pDetail->tris[t*4+0], ib=pDetail->tris[t*4+1], ic=pDetail->tris[t*4+2];
    const float* pa=&pDetail->verts[(vb+ia)*3];
    const float* pb=&pDetail->verts[(vb+ib)*3];
    const float* pc=&pDetail->verts[(vb+ic)*3];
    STri tr{{pa[0],pa[2],pa[1]},{pb[0],pb[2],pb[1]},{pc[0],pc[2],pc[1]},area};
    if (FlatAreaXY(tr) < 0.05f) continue;
    out.tris.push_back(tr);
   }
  }
  rcFreePolyMeshDetail(pDetail);
 }
 rcFreeCompactHeightfield(pCHF); rcFreeContourSet(pCSet); rcFreePolyMesh(pMesh);
}
