
struct RectDef { float x0,x1,y0,y1,top; };

static bool TriZAt(const STri& t, float x, float y, float& z)
{
 const float den=(t.b.y-t.c.y)*(t.a.x-t.c.x)+(t.c.x-t.b.x)*(t.a.y-t.c.y);
 if (std::fabs(den)<1e-6f) return false;
 const float l1=((t.b.y-t.c.y)*(x-t.c.x)+(t.c.x-t.b.x)*(y-t.c.y))/den;
 const float l2=((t.c.y-t.a.y)*(x-t.c.x)+(t.a.x-t.c.x)*(y-t.c.y))/den;
 const float l3=1.f-l1-l2;
 if (l1<-1e-4f || l2<-1e-4f || l3<-1e-4f) return false;
 z=l1*t.a.z+l2*t.b.z+l3*t.c.z;
 return true;
}

struct FlatEval { int samples=0, uncovered=0, below=0, above=0; float minRel=0, maxRel=0; };
static FlatEval EvalFlat(const std::vector<STri>& tris, const RectDef& r)
{
 FlatEval out; out.minRel=1e9f; out.maxRel=-1e9f;
 for (float x=r.x0+6.f; x<=r.x1-6.f+1e-3f; x+=12.f)
  for (float y=r.y0+6.f; y<=r.y1-6.f+1e-3f; y+=12.f)
  {
   bool any=false; float minz=1e9f, maxz=-1e9f;
   for (const auto& t : tris)
   {
    float z;
    if (TriZAt(t,x,y,z)) { any=true; minz=std::min(minz,z); maxz=std::max(maxz,z); }
   }
   ++out.samples;
   if (!any) { ++out.uncovered; continue; }
   float lo=minz-r.top, hi=maxz-r.top;
   out.minRel=std::min(out.minRel,lo); out.maxRel=std::max(out.maxRel,hi);
   if (lo < -4.f) ++out.below;
   if (hi > 8.f) ++out.above;
  }
 if (out.samples==0) { out.minRel=0; out.maxRel=0; }
 return out;
}

struct RampEval { int samples=0, uncovered=0, bad=0; float maxErr=0; };
static RampEval EvalRamp(const std::vector<STri>& tris, float x0,float x1,float y0,float y1,
 bool alongX, float zStart, float zEnd)
{
 RampEval out;
 for (float x=x0+6.f; x<=x1-6.f+1e-3f; x+=12.f)
  for (float y=y0+6.f; y<=y1-6.f+1e-3f; y+=12.f)
  {
   float u = alongX ? (x-x0)/(x1-x0) : (y-y0)/(y1-y0);
   float expect = zStart + (zEnd-zStart)*u;
   bool any=false; float bestErr=1e9f;
   for (const auto& t : tris)
   {
    float z;
    if (TriZAt(t,x,y,z)) { any=true; bestErr=std::min(bestErr,std::fabs(z-expect)); }
   }
   ++out.samples;
   if (!any) { ++out.uncovered; continue; }
   out.maxErr=std::max(out.maxErr,bestErr);
   if (bestErr>6.f) ++out.bad;
  }
 return out;
}

static int CountCrossTileWalkPortals(const std::vector<TileOut>& tiles)
{
 CNavEngineV2 g;
 g.m_vTiles.clear();
 for (const auto& to : tiles)
 {
  NavV2Tile_t tile; tile.m_iTx=to.tx; tile.m_iTy=to.ty;
  for (const auto& t : to.tris)
  {
   NavV2Tri_t tr; tr.m_vA=t.a; tr.m_vB=t.b; tr.m_vC=t.c; tr.m_iArea=t.area;
   tile.m_vTris.push_back(tr);
  }
  g.m_vTiles.push_back(tile);
 }
 g.AssignNodeIds();
 g.BuildNodeLookup();
 g.BuildIntraTileAdjacency();
 g.BuildSeamAdjacency(nullptr);
 int count=0;
 for (uint32_t n=0;n<g.m_uNodeCount;++n)
 {
  const uint32_t ti=g.m_vNodeTile[n];
  g.ForEachWalkPortal(n,[&](uint32_t to,uint8_t,uint16_t s,uint16_t e)
  {
   if (s<e && to<g.m_uNodeCount && g.m_vNodeTile[to]!=ti) ++count;
  });
 }
 return count;
}

static int CountUnreciprocatedCrossTile(const std::vector<TileOut>& tiles)
{
 CNavEngineV2 g;
 g.m_vTiles.clear();
 for (const auto& to : tiles)
 {
  NavV2Tile_t tile; tile.m_iTx=to.tx; tile.m_iTy=to.ty;
  for (const auto& t : to.tris)
  {
   NavV2Tri_t tr; tr.m_vA=t.a; tr.m_vB=t.b; tr.m_vC=t.c; tr.m_iArea=t.area;
   tile.m_vTris.push_back(tr);
  }
  g.m_vTiles.push_back(tile);
 }
 g.AssignNodeIds();
 g.BuildNodeLookup();
 g.BuildIntraTileAdjacency();
 g.BuildSeamAdjacency(nullptr);
 int bad=0;
 for (uint32_t n=0;n<g.m_uNodeCount;++n)
 {
  const uint32_t ti=g.m_vNodeTile[n];
  g.ForEachWalkPortal(n,[&](uint32_t to,uint8_t,uint16_t s,uint16_t e)
  {
   if (s>=e || to>=g.m_uNodeCount || g.m_vNodeTile[to]==ti) return;
   bool reciprocal=false;
   g.ForEachWalkPortal(to,[&](uint32_t back,uint8_t,uint16_t s2,uint16_t e2)
   {
    if (back==n && s2<e2) reciprocal=true;
   });
   if (!reciprocal) ++bad;
  });
 }
 return bad;
}

static int CountPortalGeometryMismatches(const std::vector<TileOut>& tiles)
{
 CNavEngineV2 g;
 g.m_vTiles.clear();
 for (const auto& to : tiles)
 {
  NavV2Tile_t tile; tile.m_iTx=to.tx; tile.m_iTy=to.ty;
  for (const auto& t : to.tris)
  {
   NavV2Tri_t tr; tr.m_vA=t.a; tr.m_vB=t.b; tr.m_vC=t.c; tr.m_iArea=t.area;
   tile.m_vTris.push_back(tr);
  }
  g.m_vTiles.push_back(tile);
 }
 g.AssignNodeIds();
 g.BuildNodeLookup();
 g.BuildIntraTileAdjacency();
 g.BuildSeamAdjacency(nullptr);
 auto dist=[&](const Vector& a,const Vector& b){
  const float dx=a.x-b.x,dy=a.y-b.y,dz=a.z-b.z;
  return std::sqrt(dx*dx+dy*dy+dz*dz);
 };
 auto endpoints=[&](uint32_t from,uint8_t edge,uint16_t s,uint16_t e,Vector& p0,Vector& p1)->bool{
  if (from>=g.m_uNodeCount) return false;
  const uint32_t ti=g.m_vNodeTile[from], tri=g.m_vNodeTri[from];
  if (ti>=g.m_vTiles.size() || tri>=g.m_vTiles[ti].m_vTris.size()) return false;
  const auto& tr=g.m_vTiles[ti].m_vTris[tri];
  const Vector& va=edge==0?tr.m_vA:(edge==1?tr.m_vB:tr.m_vC);
  const Vector& vb=edge==0?tr.m_vB:(edge==1?tr.m_vC:tr.m_vA);
  const uint16_t lo=s<e?s:e, hi=s<e?e:s;
  const float u0=float(lo)/65535.f, u1=float(hi)/65535.f;
  p0=va+(vb-va)*u0; p1=va+(vb-va)*u1;
  return true;
 };
 int bad=0;
 for (uint32_t n=0;n<g.m_uNodeCount;++n)
 {
  const uint32_t ti=g.m_vNodeTile[n];
  g.ForEachWalkPortal(n,[&](uint32_t to,uint8_t edge,uint16_t s,uint16_t e)
  {
   if (s>=e || to>=g.m_uNodeCount || g.m_vNodeTile[to]==ti) return;
   Vector p0,p1;
   if (!endpoints(n,edge,s,e,p0,p1)) { ++bad; return; }
   bool compatible=false;
   g.ForEachWalkPortal(to,[&](uint32_t back,uint8_t edge2,uint16_t s2,uint16_t e2)
   {
    if (back!=n || s2>=e2) return;
    Vector q0,q1;
    if (!endpoints(to,edge2,s2,e2,q0,q1)) return;
    const float d1=dist(p0,q0)+dist(p1,q1);
    const float d2=dist(p0,q1)+dist(p1,q0);
    if (std::min(d1,d2)<=0.75f) compatible=true;
   });
   if (!compatible) ++bad;
  });
 }
 return bad;
}

static void PrepTriangles(const std::vector<Solid_t>& solids,
 std::vector<std::array<float,3>>& tris, std::vector<uint8_t>& areas);

static void Rotate2D(float cx, float cy, float angleDeg, float u, float v, float& x, float& y)
{
 const float a=angleDeg*(3.14159265358979323846f/180.f);
 const float c=std::cos(a), s=std::sin(a);
 x=cx + u*c - v*s;
 y=cy + u*s + v*c;
}

static void RunOblique(bool withRamp)
{
 const float cx=324.f, cy=2604.f, ang=45.f;
 auto P=[&](float u,float v){ float x,y; Rotate2D(cx,cy,ang,u,v,x,y); return std::array<float,2>{x,y}; };
 std::vector<Solid_t> solids;
 Solid_t plat;
 std::vector<std::array<float,2>> pp={P(-120,-100),P(0,-100),P(0,100),P(-120,100)};
 AddPrism(plat,pp,-32,0);
 solids.push_back(plat);
 if (withRamp)
 {
  Solid_t ramp;
  std::vector<std::array<float,2>> rp={P(0,-100),P(120,-100),P(120,100),P(0,100)};
  std::vector<float> rz={0,-80,-80,0};
  AddPrismTopZ(ramp,rp,rz,-200);
  solids.push_back(ramp);
 }
 std::vector<std::array<float,3>> tris; std::vector<uint8_t> areas;
 PrepTriangles(solids,tris,areas);
 std::vector<TileOut> outs;
 const int fixBefore=g_detail_fix_count;
 g_dbg_scenario=withRamp?"oblique_touching_ramp":"oblique_platform_alone"; g_dbg_detail=0;
 TileOut out;
 BakeTileEx(0,5,solids,tris,areas,-734.f,736.f,false,out);
 outs.push_back(std::move(out));
 std::vector<STri> allTris;
 for (const auto& o : outs) for (const auto& t : o.tris) allTris.push_back(t);
 int samples=0, uncovered=0, below=0, above=0;
 float minRel=1e9f, maxRel=-1e9f;
 for (float u=-114.f; u<=-6.f+1e-3f; u+=12.f)
  for (float v=-90.f; v<=90.f+1e-3f; v+=12.f)
  {
   float x,y; Rotate2D(cx,cy,ang,u,v,x,y);
   bool any=false; float minz=1e9f,maxz=-1e9f;
   for (const auto& t : allTris)
   {
    float z;
    if (TriZAt(t,x,y,z)) { any=true; minz=std::min(minz,z); maxz=std::max(maxz,z); }
   }
   ++samples;
   if (!any) { ++uncovered; continue; }
   minRel=std::min(minRel,minz); maxRel=std::max(maxRel,maxz);
   if (minz < -4.f) ++below;
   if (maxz > 8.f) ++above;
  }
 std::cout << "DIFF oblique_" << (withRamp?"touching_ramp":"platform_alone")
  << " flat=1 samples=" << samples << " uncovered=" << uncovered
  << " below=" << below << " above=" << above
  << " minRel=" << minRel << " maxRel=" << maxRel
  << " ramp=0 rampSamples=0 rampUncovered=0 rampBad=0 rampMaxErr=0 crossSeamPortals=-1"
  << " reciprocalMismatches=-1 portalGeometryMismatches=-1 fixes="
  << (g_detail_fix_count-fixBefore) << " coarse=0\n";
}

struct SceneDef
{
 std::string name;
 std::vector<Solid_t> solids;
 std::vector<std::pair<int,int>> tiles;
 RectDef flat{};
 bool hasFlat=false;
 bool hasRamp=false;
 float rx0=0,rx1=0,ry0=0,ry1=0,rz0=0,rz1=0;
 bool rampAlongX=false;
 bool seamCheck=false;
 bool coarseOnly=false;
};

static void PrepTriangles(const std::vector<Solid_t>& solids,
 std::vector<std::array<float,3>>& tris, std::vector<uint8_t>& areas)
{
 tris.clear();
 for (const auto& s : solids) for (const auto& t : s.tris) tris.push_back(t);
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
 areas.assign(nt,RC_NULL_AREA);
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
}

static void PrintField(const char* k, const std::string& v)
{
 std::cout << "\"" << k << "\":\"" << v << "\"";
}

static void RunScene(const SceneDef& sc)
{
 std::vector<std::array<float,3>> tris; std::vector<uint8_t> areas;
 PrepTriangles(sc.solids,tris,areas);
 std::vector<TileOut> outs;
 const int fixBefore=g_detail_fix_count;
 g_dbg_scenario=sc.name.c_str(); g_dbg_detail=0;
 for (const auto& [tx,ty] : sc.tiles)
 {
  TileOut out;
  BakeTileEx(tx,ty,sc.solids,tris,areas,-734.f,736.f,sc.coarseOnly,out);
  outs.push_back(std::move(out));
 }
 std::vector<STri> allTris;
 for (const auto& o : outs) for (const auto& t : o.tris) allTris.push_back(t);
 FlatEval fe;
 if (sc.hasFlat) fe=EvalFlat(allTris,sc.flat);
 RampEval re;
 if (sc.hasRamp) re=EvalRamp(allTris,sc.rx0,sc.rx1,sc.ry0,sc.ry1,sc.rampAlongX,sc.rz0,sc.rz1);
 int seamPortals = sc.seamCheck ? CountCrossTileWalkPortals(outs) : -1;
 int recip = sc.seamCheck ? CountUnreciprocatedCrossTile(outs) : -1;
 int geomMismatch = sc.seamCheck ? CountPortalGeometryMismatches(outs) : -1;
 std::cout << "DIFF " << sc.name
  << " flat=" << (sc.hasFlat?1:0)
  << " samples=" << fe.samples << " uncovered=" << fe.uncovered
  << " below=" << fe.below << " above=" << fe.above
  << " minRel=" << fe.minRel << " maxRel=" << fe.maxRel
  << " ramp=" << (sc.hasRamp?1:0)
  << " rampSamples=" << re.samples << " rampUncovered=" << re.uncovered
  << " rampBad=" << re.bad << " rampMaxErr=" << re.maxErr
  << " crossSeamPortals=" << seamPortals
  << " reciprocalMismatches=" << recip
  << " portalGeometryMismatches=" << geomMismatch
  << " fixes=" << (g_detail_fix_count-fixBefore)
  << " coarse=" << (sc.coarseOnly?1:0) << "\n";
}

static void RunStacked()
{
 Solid_t lower, upper;
 AddBox(lower,240,480,2460,2756,-32,0);
 AddBox(upper,240,480,2460,2756,68,100);
 std::vector<Solid_t> solids={lower,upper};
 std::vector<std::array<float,3>> tris; std::vector<uint8_t> areas;
 PrepTriangles(solids,tris,areas);
 std::vector<TileOut> outs;
 g_dbg_scenario="disconnected_stacked"; g_dbg_detail=0;
 for (const auto& [tx,ty] : std::vector<std::pair<int,int>>{{0,5},{1,5}})
 {
  TileOut out; BakeTileEx(tx,ty,solids,tris,areas,-734.f,736.f,false,out); outs.push_back(std::move(out));
 }
 std::vector<STri> allTris;
 for (const auto& o : outs) for (const auto& t : o.tris) allTris.push_back(t);
 int samples=0, covLower=0, covUpper=0, midTri=0;
 for (float x=246.f; x<=474.f+1e-3f; x+=12.f)
  for (float y=2466.f; y<=2750.f+1e-3f; y+=12.f)
  {
   bool low=false, up=false;
   for (const auto& t : allTris)
   {
    float z;
    if (!TriZAt(t,x,y,z)) continue;
    if (std::fabs(z-0.f)<=8.f) low=true;
    else if (std::fabs(z-100.f)<=8.f) up=true;
    else if (z>-50.f && z<150.f) ++midTri;
   }
   ++samples; if (low) ++covLower; if (up) ++covUpper;
  }
 std::cout << "DIFF disconnected_stacked flat=1 samples=" << samples
  << " uncovered=" << (samples-std::min(covLower,covUpper))
  << " below=" << (samples-covLower) << " above=" << (samples-covUpper)
  << " minRel=0 maxRel=0 ramp=0 rampSamples=0 rampUncovered=0 rampBad=0 rampMaxErr=0 crossSeamPortals=-1"
  << " reciprocalMismatches=-1 portalGeometryMismatches=-1 fixes=0 coarse=0"
  << " covLower=" << covLower << " covUpper=" << covUpper << " midTriangles=" << midTri << "\n";
}

int main(int argc, char** argv)
{
 if (argc > 1)
 {
  if (std::strcmp(argv[1], "candA") == 0) g_detail_fix_mode = 1;
  else if (std::strcmp(argv[1], "candB") == 0) g_detail_fix_mode = 2;
 }
 if (argc > 2 && std::strcmp(argv[2], "bench") == 0)
 {
  Solid_t a,r; AddBox(a,240,480,2460,2756,-32,0); AddRamp(r,480,720,2460,2756,-200,0,-160);
  Solid_t rl,rr; AddRampX(rl,240,480,2460,2756,-200,0,-80); AddRampX(rr,480,720,2460,2756,-200,-80,-160);
  std::vector<Solid_t> sol1={a,r}, sol2={rl,rr};
  std::vector<std::array<float,3>> tris1,tris2; std::vector<uint8_t> areas1,areas2;
  PrepTriangles(sol1,tris1,areas1); PrepTriangles(sol2,tris2,areas2);
  const int rounds=120;
  long long tris=0;
  auto t0=std::chrono::steady_clock::now();
  for (int i=0;i<rounds;++i)
  {
   TileOut o0,o1,o2,o3;
   BakeTileEx(0,5,sol1,tris1,areas1,-734.f,736.f,false,o0);
   BakeTileEx(1,5,sol1,tris1,areas1,-734.f,736.f,false,o1);
   BakeTileEx(0,5,sol2,tris2,areas2,-734.f,736.f,false,o2);
   BakeTileEx(1,5,sol2,tris2,areas2,-734.f,736.f,false,o3);
   tris += (long long)o0.tris.size()+o1.tris.size()+o2.tris.size()+o3.tris.size();
  }
  auto t1=std::chrono::steady_clock::now();
  const double ms=std::chrono::duration<double,std::milli>(t1-t0).count();
  std::printf("BENCH mode=%d rounds=%d bakes=%d ms=%.3f tris=%lld fixes=%d\n",
   g_detail_fix_mode, rounds, rounds*4, ms, tris, g_detail_fix_count);
  return 0;
 }
 std::vector<SceneDef> scenes;
 auto AddScene=[&](const std::string& name, std::vector<Solid_t> solids,
  std::vector<std::pair<int,int>> tiles, RectDef flat, bool seamCheck=false, bool coarse=false)
 {
  SceneDef s; s.name=name; s.solids=std::move(solids); s.tiles=std::move(tiles);
  s.flat=flat; s.hasFlat=true; s.seamCheck=seamCheck; s.coarseOnly=coarse; scenes.push_back(std::move(s));
 };
 const RectDef lane6Flat{240,480,2460,2756,0};
 const std::vector<std::pair<int,int>> tiles05{{0,5},{1,5}};
 // Platform alone
 { Solid_t a; AddBox(a,240,480,2460,2756,-32,0); AddScene("platform_alone",{a},tiles05,lane6Flat); }
 // Equal-height neighbor
 { Solid_t a,b; AddBox(a,240,480,2460,2756,-32,0); AddBox(b,480,720,2460,2756,-32,0);
   AddScene("equal_height_seam",{a,b},tiles05,{240,720,2460,2756,0},true); }
 // Touching descending ramp (native red geometry)
 { Solid_t a,r; AddBox(a,240,480,2460,2756,-32,0); AddRamp(r,480,720,2460,2756,-200,0,-160);
   AddScene("touching_ramp_desc",{a,r},tiles05,lane6Flat); }
 // Separation variants
 for (int gap : {6,12,24})
 { Solid_t a,r; AddBox(a,240,480,2460,2756,-32,0); AddRamp(r,480+gap,720+gap,2460,2756,-200,0,-160);
   AddScene("separation_"+std::to_string(gap),{a,r},tiles05,lane6Flat); }
 // Mirrored across seam
 { Solid_t a,r; AddBox(a,480,720,2460,2756,-32,0); AddRamp(r,240,480,2460,2756,-200,0,-160);
   AddScene("mirrored_x",{a,r},tiles05,{480,720,2460,2756,0}); }
 // Rotated axis: seam horizontal y=480, slope along x
 { Solid_t a,r; AddBox(a,2460,2756,240,480,-32,0); AddRampX(r,2460,2756,480,720,-200,0,-160);
   AddScene("rotated_xy",{a,r},{{5,0},{5,1}},{2460,2756,240,480,0}); }
 // Translated -120 inside tile: A/ramp boundary x360 decoupled from seam480
 { Solid_t a,r; AddBox(a,120,360,2460,2756,-32,0); AddRamp(r,360,600,2460,2756,-200,0,-160);
   AddScene("translated_120",{a,r},tiles05,{120,360,2460,2756,0}); }
 // Ascending ramp touching seam
 { Solid_t a,r; AddBox(a,240,480,2460,2756,-32,0); AddRamp(r,480,720,2460,2756,-200,0,160);
   AddScene("ascending_ramp",{a,r},tiles05,lane6Flat); }
 { Solid_t a,r; AddBox(a,240,480,2460,2756,-32,0); AddRamp(r,480,720,2460,2756,-200,0,160);
   AddScene("ascending_ramp_coarse_only",{a,r},tiles05,lane6Flat,false,true); }
 // Continuous legitimate ramp across seam (slope along seam)
 { Solid_t rl,rr; AddRamp(rl,240,480,2460,2756,-200,0,-160); AddRamp(rr,480,720,2460,2756,-200,0,-160);
   SceneDef s; s.name="continuous_ramp_seam"; s.solids={rl,rr}; s.tiles=tiles05;
   s.hasRamp=true; s.rx0=240;s.rx1=720;s.ry0=2460;s.ry1=2756;s.rz0=0;s.rz1=-160;
   s.rampAlongX=false; s.seamCheck=true; scenes.push_back(s); }
 // Continuous legitimate ramp perpendicular to x=480 seam
 { Solid_t rl,rr;
   AddRampX(rl,240,480,2460,2756,-200,0,-80);
   AddRampX(rr,480,720,2460,2756,-200,-80,-160);
   SceneDef s; s.name="continuous_ramp_cross_seam"; s.solids={rl,rr}; s.tiles=tiles05;
   s.hasRamp=true; s.rx0=240;s.rx1=720;s.ry0=2460;s.ry1=2756;s.rz0=0;s.rz1=-160;
   s.rampAlongX=true; s.seamCheck=true; scenes.push_back(s); }
 // Legal 18hu step across seam
 for (bool coarse : {false, true})
 {
  Solid_t l,u; AddBox(l,240,480,2460,2756,-32,0); AddBox(u,480,720,2460,2756,-14,18);
  SceneDef s; s.name=coarse ? "legal_18hu_step_coarse_only" : "legal_18hu_step";
  s.solids={l,u}; s.tiles=tiles05; s.flat={240,480,2460,2756,0};
  s.hasFlat=true; s.seamCheck=true; s.coarseOnly=coarse; scenes.push_back(s);
 }
 // Coarse control of lane6
 { Solid_t a,r; AddBox(a,240,480,2460,2756,-32,0); AddRamp(r,480,720,2460,2756,-200,0,-160);
   AddScene("touching_ramp_coarse_only",{a,r},tiles05,lane6Flat,false,true); }
 for (const auto& sc : scenes)
 {
  if (sc.name.rfind("legal_18hu_step", 0) == 0)
  {
   std::vector<std::array<float,3>> tris; std::vector<uint8_t> areas;
   PrepTriangles(sc.solids,tris,areas);
   std::vector<TileOut> outs;
   const int fixBefore=g_detail_fix_count;
   for (const auto& [tx,ty] : sc.tiles) { TileOut o; BakeTileEx(tx,ty,sc.solids,tris,areas,-734.f,736.f,sc.coarseOnly,o); outs.push_back(std::move(o)); }
   std::vector<STri> all;
   for (const auto& o : outs) for (const auto& t : o.tris) all.push_back(t);
   FlatEval lo=EvalFlat(all,{240,480,2460,2756,0});
   FlatEval hi=EvalFlat(all,{480,720,2460,2756,18});
   int sp=CountCrossTileWalkPortals(outs);
   int recip=CountUnreciprocatedCrossTile(outs);
   int geomMismatch=CountPortalGeometryMismatches(outs);
   std::cout << "DIFF " << sc.name << " flat=1 samples=" << (lo.samples+hi.samples)
    << " uncovered=" << (lo.uncovered+hi.uncovered) << " below=" << (lo.below+hi.below) << " above=" << (lo.above+hi.above)
    << " minRel=" << std::min(lo.minRel,hi.minRel) << " maxRel=" << std::max(lo.maxRel,hi.maxRel)
    << " ramp=0 rampSamples=0 rampUncovered=0 rampBad=0 rampMaxErr=0 crossSeamPortals=" << sp
    << " reciprocalMismatches=" << recip << " portalGeometryMismatches=" << geomMismatch
    << " fixes=" << (g_detail_fix_count-fixBefore)
    << " coarse=" << (sc.coarseOnly?1:0)
    << " loMin=" << lo.minRel << " loMax=" << lo.maxRel << " hiMin=" << hi.minRel << " hiMax=" << hi.maxRel << "\n";
   continue;
  }
  RunScene(sc);
 }
 RunOblique(false);
 RunOblique(true);
 RunStacked();
 // Detail diagnostic run for touching ramp: only temporary Recast copy logs seam samples.
 if (g_detail_fix_mode == 0)
 {
  Solid_t a,r; AddBox(a,240,480,2460,2756,-32,0); AddRamp(r,480,720,2460,2756,-200,0,-160);
  std::vector<std::array<float,3>> tris; std::vector<uint8_t> areas;
  PrepTriangles({a,r},tris,areas);
  g_dbg_scenario="debug_touching_ramp"; g_dbg_detail=1;
  TileOut o;
  BakeTileEx(0,5,{a,r},tris,areas,-734.f,736.f,false,o);
  BakeTileEx(1,5,{a,r},tris,areas,-734.f,736.f,false,o);
  g_dbg_detail=0;
 }
 if (g_detail_fix_mode == 0)
 {
  Solid_t l,u; AddBox(l,240,480,2460,2756,-32,0); AddBox(u,480,720,2460,2756,-14,18);
  std::vector<std::array<float,3>> tris; std::vector<uint8_t> areas;
  PrepTriangles({l,u},tris,areas);
  g_dbg_scenario="debug_legal_step"; g_dbg_detail=1;
  TileOut o;
  BakeTileEx(0,5,{l,u},tris,areas,-734.f,736.f,false,o);
  BakeTileEx(1,5,{l,u},tris,areas,-734.f,736.f,false,o);
  g_dbg_detail=0;
 }
 std::printf("FIXCOUNT mode=%d count=%d\n", g_detail_fix_mode, g_detail_fix_count);
 return 0;
}
