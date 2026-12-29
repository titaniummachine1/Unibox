"""CPU-only regressions; compiles small excerpts of the actual nav implementation."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

import numpy as np

from nav_stage_render import BOX, area_colors, box_sel, tri_sel
from nav_fixture_check import parse_path

ROOT = Path(__file__).resolve().parent.parent
ENGINE = (ROOT / "Unibox/src/Features/NavBotV2/NavEngineV2.cpp").read_text()
HEADER = (ROOT / "Unibox/src/Features/NavBotV2/NavEngineV2.h").read_text()


def excerpt(text, start, end):
    begin = text.index(start)
    return text[begin:text.index(end, begin)]


class DiagnosticTests(unittest.TestCase):
    def test_route_response_rejects_nonfinite_or_inconsistent_points(self):
        valid = "map=test revision=1 ok=1 count=1 points=[0,0,4,0,0,0,0,0]"
        self.assertTrue(parse_path(valid)[0])
        for invalid in (valid.replace("count=1", "count=2"), valid.replace("0,0,4", "0,0,nan"), valid.replace(",0,0,0]", ",0,0]")):
            with self.assertRaises(ValueError):
                parse_path(invalid)

    def test_slope_palette_is_blue_not_orange(self):
        colors = area_colors(np.array([1, 2, 3, 4, 62]))
        for i in (2, 4):
            self.assertGreater(colors[i, 2], colors[i, 0])
            self.assertGreater(colors[i, 2], colors[i, 1])
        np.testing.assert_equal(colors[2], colors[4])
        self.assertGreater(colors[3, 0], colors[3, 2])

    def test_crop_keeps_triangles_whose_centroid_is_outside(self):
        triangles = np.array([
            [[0, 0, 0], [100, 0, 0], [0, 100, 0]],
            [[100, 100, 0], [110, 100, 0], [100, 110, 0]],
        ])
        np.testing.assert_equal(tri_sel(triangles, [0, 0, 10, 10], -1, 1), [True, False])

    def test_height_selection_is_conservative_not_geometric_clipping(self):
        triangle = np.array([[[0, 0, -10], [10, 0, 10], [0, 10, 10]]])
        self.assertTrue(tri_sel(triangle, [-1, -1, 11, 11], -1, 1)[0])

    def test_box_crop_rejects_other_floors(self):
        boxes = np.array([
            ([0, 0, -2], [10, 10, 2], 0),
            ([0, 0, 80], [10, 10, 100], 0),
        ], dtype=BOX)
        np.testing.assert_equal(box_sel(boxes, [0, 0, 10, 10], -5, 5), [True, False])


    def test_nav_cli_simulation_drain(self):
        root = ROOT
        frame = (root / "Unibox/src/Hooks/CHLClient_FrameStageNotify.cpp").read_text()
        core = (root / "Unibox/src/Core/Core.cpp").read_text()
        move = (root / "Unibox/src/Features/Createmove/Createmove.cpp").read_text()
        shutdown = (root / "Unibox/src/Hooks/CHLClient_LevelShutdown.cpp").read_text()
        self.assertNotIn("FindPath", frame)
        self.assertNotIn("HasNavmeshNear", frame)
        self.assertNotIn("RunNavBenchmark", frame)
        self.assertNotIn("NavBench", frame)
        self.assertNotIn("ProcessNavSimulation", frame)
        self.assertIn("AmalgamCli::ProcessGameThread();", frame)
        # Frame-stage game thread processing no longer performs nav queries.
        start = core.index("void AmalgamCli::ProcessGameThread()")
        end = core.index("void AmalgamCli::ProcessNavSimulation()", start)
        game_thread = core[start:end]
        for token in ("NavPath", "NavNear", "NavBench", "FindPath", "HasNavmeshNear", "RunNavBenchmark"):
            self.assertNotIn(token, game_thread)
        nav_start = end
        nav_end = core.index("void AmalgamCli::NotifyLevelShutdown()", nav_start)
        nav_drain = core[nav_start:nav_end]
        self.assertIn("FindPath", nav_drain)
        self.assertIn("HasNavmeshNear", nav_drain)
        self.assertIn("RunNavBenchmark", nav_drain)
        self.assertIn("kMaxNavRequestsPerTick = 4", nav_drain)
        self.assertIn("g_vCliNavQueued", core)
        self.assertIn("g_sCliExpired", core)
        self.assertIn("m_uMapEpoch", core)
        self.assertIn("AmalgamCli::NotifyLevelShutdown();", shutdown)
        nav_run = move.index("F::NavEngineV2.Run(pLocal, pWeapon, pCmd);")
        nav_cli = move.index("AmalgamCli::ProcessNavSimulation();")
        nav_legacy = move.index("F::NavEngine.Run(pLocal, pWeapon, pCmd);")
        self.assertLess(nav_legacy, nav_cli)
        self.assertIn("void AmalgamCli::ProcessNavSimulation() {}", core)

class ProductionExcerptTests(unittest.TestCase):
    def test_one_to_many_seam_routes(self):
        import nav_door_test as doors
        source = doors.clipped_source()
        source += r'''
static Vector Center(const NavV2Tri_t& t){return (t.m_vA+t.m_vB+t.m_vC)/3.f;}
static void Finish(CNavEngineV2& g,std::vector<NavV2Link_t>* jumps=nullptr){
 g.AssignNodeIds();g.BuildNodeLookup();g.BuildIntraTileAdjacency();g.BuildSeamAdjacency(jumps);
 g.m_vNodeKeep.assign(g.m_uNodeCount,1);g.m_vNodeComp.assign(g.m_uNodeCount,0);
 g.m_vNodeTier.assign(g.m_uNodeCount,0);g.BuildSpatialGrid();g.BuildRoutingGraph();
 for(const auto& p:g.m_vExtraWalkPortals){assert(p.start<p.end);
  assert(g.m_vEdges[p.from].m_uNeighbor[p.edge]!=kNavV2NoNode);}
}
static CNavEngineV2 Seam(int count,bool horizontal=false,int winding=0,float gap=0){
 CNavEngineV2 g;NavV2Tile_t a,b;b.m_iTx=1;
 a.m_vTris={{{480,16,4},{480,272,4},{352,144,4},1}};
 for(int i=0;i<count;++i){float lo=16+256.f*i/count,hi=16+256.f*(i+1)/count;
  b.m_vTris.push_back({{480,lo+gap,4},{608,(lo+hi)/2,4},{480,hi-gap,4},1});}
 if(horizontal){b.m_iTx=0;b.m_iTy=1;}
 for(auto* tile:{&a,&b})for(auto& t:tile->m_vTris){
  if(horizontal)for(auto* v:{&t.m_vA,&t.m_vB,&t.m_vC})std::swap(v->x,v->y);
  if(winding&(tile==&a?1:2))std::swap(t.m_vA,t.m_vB);
 }
 g.m_vTiles={a,b};Finish(g);return g;
}
static void Route(CNavEngineV2& g,Vector a,Vector b,int axis,float lo,float hi){
 std::vector<NavV2Waypoint_t> path;
 assert(g.FindPathImpl(a,b,path,{},{},2,g.m_doorAccess));
 bool crossed=false;Vector p=a;
 for(const auto& w:path){assert(w.action==0);const Vector q=w.pos;
  if((p[axis]<480&&q[axis]>=480)||(p[axis]>480&&q[axis]<=480)){
   float f=(480-p[axis])/(q[axis]-p[axis]);float x=std::lerp(p[1-axis],q[1-axis],f);
   assert(x>=lo-.02f&&x<=hi+.02f);crossed=true;
  }p=q;
 }
 assert(crossed);
}
static void AllRoutes(CNavEngineV2& g,int count,int axis,float gap=0){
 assert(g.m_arcs.size()==size_t(2*count));
 for(int i=0;i<count;++i){
  const auto a=Center(g.m_vTiles[0].m_vTris[0]),b=Center(g.m_vTiles[1].m_vTris[i]);
  float lo=16+256.f*i/count+gap,hi=16+256.f*(i+1)/count-gap;
  Route(g,a,b,axis,lo,hi);Route(g,b,a,axis,lo,hi);
  assert(g.IsDirectNeighbor(0,i+1)&&g.IsDirectNeighbor(i+1,0));
  const CNavEngineV2::Arc *fwd=nullptr,*rev=nullptr;
  for(auto j=g.m_offsets[0];j<g.m_offsets[1];++j)if(g.m_arcs[j].to==uint32_t(i+1))fwd=&g.m_arcs[j];
  for(auto j=g.m_offsets[i+1];j<g.m_offsets[i+2];++j)if(g.m_arcs[j].to==0)rev=&g.m_arcs[j];
  assert(fwd&&rev);
  assert(fwd->left.DistToSqr(rev->right)<.001f&&fwd->right.DistToSqr(rev->left)<.001f);
 }
}
int main(){
 static_assert(sizeof(CNavEngineV2::WalkPortal_t)==16);
 static_assert(sizeof(NavV2Edge_t)==24);
 for(bool horizontal:{false,true})for(int winding:{0,1,2,3})for(int n:{2,8}){
  auto g=Seam(n,horizontal,winding);AllRoutes(g,n,horizontal?1:0);
  g.GenerateOffMeshLinks({});assert(g.m_vLinks.empty());
  // The only walking/return seed is on a short edge, including a supplemental neighbour.
  g.m_vSpawns={Center(g.m_vTiles[1].m_vTris.back())};g.PruneComponents();
  assert(g.m_uKeptNodes==g.m_uNodeCount&&g.m_uKeptComponents==1);
  for(auto tier:g.m_vNodeTier)assert(tier==0);
  g.BuildRoutingGraph();AllRoutes(g,n,horizontal?1:0);
  Finish(g);AllRoutes(g,n,horizontal?1:0);
 }
 {auto g=Seam(2,false,false,12);AllRoutes(g,2,0,12);
  for(const auto& a:g.m_arcs){float lo=std::min(a.left.y,a.right.y),hi=std::max(a.left.y,a.right.y);
   assert(!(lo<144&&hi>144));}}
 // A competing stacked edge cannot allocate an already occupied source interval.
 {auto g=Seam(2);auto t=g.m_vTiles[1].m_vTris[0];t.m_vA.z=t.m_vB.z=t.m_vC.z=8;
  g.m_vTiles[1].m_vTris.push_back(t);Finish(g);
  assert(g.m_arcs.size()==4);assert(!g.IsDirectNeighbor(0,3));}
 // Longest overlap claims [16,200]; the remaining [200,272] of the second survives.
 {auto g=Seam(2);g.m_vTiles[1].m_vTris[0]={{480,16,4},{608,108,4},{480,200,4},1};
  g.m_vTiles[1].m_vTris[1]={{480,144,4},{608,208,4},{480,272,4},1};Finish(g);
  assert(g.m_arcs.size()==4);const auto a=Center(g.m_vTiles[0].m_vTris[0]);
  Route(g,a,Center(g.m_vTiles[1].m_vTris[1]),0,200,272);
  Route(g,Center(g.m_vTiles[1].m_vTris[1]),a,0,200,272);}
 // An excessive rise doesn't consume the eligible lower neighbour or become a walk arc.
 {auto g=Seam(2);for(auto* p:{&g.m_vTiles[1].m_vTris[1].m_vA,&g.m_vTiles[1].m_vTris[1].m_vB,&g.m_vTiles[1].m_vTris[1].m_vC})p->z=44;
  std::vector<NavV2Link_t> jumps;Finish(g,&jumps);
  assert(g.m_arcs.size()==2&&g.IsDirectNeighbor(0,1)&&!g.IsDirectNeighbor(0,2));
  assert(jumps.size()==1&&jumps[0].m_uFrom==0&&jumps[0].m_uTo==2);}
 // Clip away one entire half, reuse unchanged clipped tiles, then restore the base.
 {auto g=Seam(2);const auto a=Center(g.m_vTiles[0].m_vTris[0]);
  const auto b=Center(g.m_vTiles[1].m_vTris[0]);
  std::vector<CNavEngineV2::Pane_t> cuts{{{470,144,-10},{620,280,20}}};
  auto clipped=g.CutGraph(nullptr,{},{},cuts,{},nullptr,{},0);
  Route(*clipped,a,b,0,16,144);
  std::vector<NavV2Waypoint_t> blocked;
  assert(!clipped->FindPathImpl(a,Center(g.m_vTiles[1].m_vTris[1]),blocked,{},{},2,g.m_doorAccess));
  for(const auto& arc:clipped->m_arcs){assert(arc.to<clipped->m_uNodeCount);
   if(std::fabs(arc.left.x-480)<.01f&&std::fabs(arc.right.x-480)<.01f)
    assert(std::max(arc.left.y,arc.right.y)<=144.02f);}
  for(int i=0;i<3;++i){
   auto reused=g.CutGraph(clipped.get(),cuts,{},cuts,{},nullptr,{},0);
   assert(reused->m_arcs.size()==clipped->m_arcs.size());
   assert(reused->m_vExtraWalkPortals.size()==clipped->m_vExtraWalkPortals.size());
   Route(*reused,a,b,0,16,144);clipped=std::move(reused);
  }
  auto restored=g.CutGraph(clipped.get(),cuts,{},{},{},nullptr,{},0);
  AllRoutes(*restored,2,0);AllRoutes(g,2,0);
  g.m_cutGraph=std::move(restored);g.ReleaseBaseRouting();
  assert(g.m_vEdges.empty()&&g.m_vExtraWalkPortals.empty()&&g.m_arcs.empty());
  g.EnsureBaseRouting();AllRoutes(g,2,0);
  assert(g.m_vExtraWalkPortals.size()==1);
 }
 // Temporary tops spanning a seam remain routable after actual CutGraph clipping.
 {CNavEngineV2 g;NavV2Tile_t tile;
  tile.m_vTris={{{100,16,4},{300,16,4},{300,272,4},1},{{100,16,4},{300,272,4},{100,272,4},1}};
  g.m_vTiles={tile};Finish(g);
  std::vector<CNavEngineV2::DynamicTop_t> tops(3);
  auto rect=[](CNavEngineV2::DynamicTop_t& t,float x0,float x1,float y0,float y1){
   t.m_vCorners[0]={x0,y0,20};t.m_vCorners[1]={x1,y0,20};
   t.m_vCorners[2]={x1,y1,20};t.m_vCorners[3]={x0,y1,20};t.m_iArea=1;
  };
  rect(tops[0],300,480,16,272);rect(tops[1],480,608,16,128);rect(tops[2],480,608,160,272);
  auto out=g.CutGraph(nullptr,{},{},{},tops,nullptr,{},0);
  assert(!out->m_vExtraWalkPortals.empty());
  std::vector<int> owner(out->m_uNodeCount,-1);
  bool active[3]={};for(const auto& ref:out->m_vCutPadRefs){
   for(uint32_t j=0;j<ref.m_uCount;++j){auto n=out->m_vTiles[ref.m_uTile].m_uNodeBase+ref.m_uStart+j;
    assert(out->m_vNodeKeep[n]);active[ref.m_uTop]=true;owner[n]=int(ref.m_uTop);
   }
  }for(bool a:active)assert(a);
  for(const auto& link:out->m_vLinks){assert(!(owner[link.m_uFrom]<0&&owner[link.m_uTo]>0));
   assert(!(owner[link.m_uTo]<0&&owner[link.m_uFrom]>0));}
  for(float y:{80.f,208.f}){std::vector<NavV2Waypoint_t> path;
   assert(out->FindPathImpl({250,y,4},{570,y,20},path,{},{},2,g.m_doorAccess));}
 }
 // Attached pad definitions stay appended and excluded from static seam arcs.
 {auto g=Seam(2);NavV2AttachedRoot_t root;root.m_uDefsRevision=9;NavV2AttachedPadDef_t def;
  def.m_uHandle=123;Vector v[6]={{480,16,4},{608,16,4},{480,144,4},{480,144,4},{608,16,4},{608,144,4}};
  std::copy(v,v+6,def.m_vLocalTris);root.m_vDefs.push_back(def);
  auto out=g.CutGraph(nullptr,{},{},{},{},&root,{},0);
  assert(out->m_vTiles.size()==3&&out->m_vTiles.back().m_iTx==kAttachedPadTileTx);
  assert(out->m_vTiles[0].m_uNodeBase==0&&out->m_vTiles[1].m_uNodeBase==1);
  assert(out->m_pAttachedRuntime&&out->m_pAttachedRuntime->m_uDefsRevision==9);
  assert(out->m_pAttachedRuntime->m_uBaseArcCount==4);AllRoutes(*out,2,0);
  const auto base=out->m_vTiles.back().m_uNodeBase;
  for(const auto& p:out->m_vExtraWalkPortals)assert(p.from<base&&p.to<base);
  // Feed a prepared dynamic overlay into the actual routing enumerator. The
  // static supplemental arc and dynamic arc must coexist without rebasing IDs.
  auto& rt=*out->m_pAttachedRuntime;
  rt.m_vDynHead[0]=4;rt.m_vDynHead[base]=5;
  rt.m_vDynNext={kNavV2NoNode,kNavV2NoNode};
  out->m_arcs.push_back({base,{480,80,4},{500,80,4},kNavV2LinkJump});
  out->m_arcs.push_back({0,{500,80,4},{480,80,4},kNavV2LinkJump});
  int walk=0,dyn=0;NavV2ForEachOutgoingArc(0,out->m_uNodeCount,out->m_offsets,out->m_arcs,&rt,
   [&](uint32_t i,const CNavEngineV2::Arc& arc){if(arc.action==0)++walk;else {assert(i==4&&arc.to==base);++dyn;}return true;});
  assert(walk==2&&dyn==1);int back=0;
  NavV2ForEachOutgoingArc(base,out->m_uNodeCount,out->m_offsets,out->m_arcs,&rt,
   [&](uint32_t i,const CNavEngineV2::Arc& arc){assert(i==5&&arc.to==0);++back;return true;});
  assert(back==1);
  rt.m_mCompNode[0]=1;rt.m_vOverlayAdj={{1},{0}};rt.m_vPads[0].m_bValid=true;
  assert(NavV2OverlayReachable(&rt,out->m_vNodeComp,0,base));
  assert(NavV2OverlayReachable(&rt,out->m_vNodeComp,base,0));
 }
 // Isolate the exact CutGraph activation queue: geometric pad probes can also
 // activate tops, so the end-to-end fixture alone doesn't prove this consumer.
 {auto graph=Seam(2);auto* out=&graph;graph.m_vNodeKeep.assign(3,0);
  std::vector<CNavEngineV2::DynamicTop_t> tops(3);
  std::vector<std::vector<uint32_t>> padNodes{{0},{1},{2}};
  std::vector<uint8_t> isPadNode(3,1),padActive(3,0),padTier(3,0);
  std::vector<int32_t> nodePad{0,1,2};std::vector<uint32_t> padComp(3,0);
  std::vector<std::pair<uint32_t,uint32_t>> compPairs,padLinks;
  std::deque<uint32_t> vPadQueue;
  // EXACT_ACTIVATE_PAD
  fActivatePad(0,7,0);
  // EXACT_PROPAGATE_PADS
  for(uint32_t n=0;n<3;++n)assert(graph.m_vNodeKeep[n]&&graph.m_vNodeComp[n]==7&&graph.m_vNodeTier[n]==0);
 }
 std::cout<<"PASS seam routes: 2/8, both axes/windings, gaps, overlaps, height, short-side pruning/tier0, rebuild\n";
}
'''
        source = source.replace('// EXACT_ACTIVATE_PAD', excerpt(doors.CUTS, '\tauto fActivatePad =', '\tauto fAddPadLink ='))
        source = source.replace('// EXACT_PROPAGATE_PADS', excerpt(doors.CUTS, '\tfor (int iPass =', '\tfor (const auto& [uFrom, uTo] : padLinks)\n\t{'))
        doors.compile_clipped(source)

    def test_walk_seam_accepts_one_eroded_voxel(self):
        source = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <tuple>
#include <unordered_map>
#include <vector>
struct Vector {
 float x=0,y=0,z=0;
 float& operator[](int i) {return (&x)[i];}
 const float& operator[](int i) const {return (&x)[i];}
};
'''
        source += excerpt(HEADER, "inline constexpr uint32_t kNavV2NoNode", "// Map I/O")
        source += excerpt(HEADER, "inline constexpr uint8_t kNavV2AreaStand", "struct NavV2Waypoint_t")
        source += excerpt(ENGINE, "\tstruct ClosestPoint_t", "\tinline float TriAreaXY")
        source += r'''
constexpr float kCellSize=6.f,kCellHeight=2.f,kDropThreshold=72.f,kTileWorld=480.f;
constexpr int kAttachedPadTileTx=1000000;
class CNavEngineV2 {
public:
 std::vector<NavV2Tile_t> m_vTiles;std::vector<NavV2Edge_t> m_vEdges;
'''
        source += excerpt(HEADER, '\tstruct WalkPortal_t', '\tstd::vector<uint16_t> m_vNodeTile')
        source += r'''
 float m_flStepHeight=18.f;
 void BuildSeamAdjacency(std::vector<NavV2Link_t>*);
};
'''
        source += excerpt(ENGINE, "void CNavEngineV2::BuildSeamAdjacency(", "void CNavEngineV2::BuildSpatialGrid()")
        source += r'''
static void Check(float width,float height,bool expectWalk,bool expectJump) {
 CNavEngineV2 g;NavV2Tile_t left,right;right.m_iTx=1;right.m_uNodeBase=1;
 left.m_vTris.push_back({{480,10,0},{480,10+width,0},{400,10,0},1});
 right.m_vTris.push_back({{480,10,height},{560,10,height},{480,10+width,height},1});
 g.m_vTiles={left,right};g.m_vEdges.resize(2);std::vector<NavV2Link_t> jumps;
 g.BuildSeamAdjacency(&jumps);
 bool connected=false;
 for (auto n:g.m_vEdges[0].m_uNeighbor) connected|=n==1;
 std::cout << "seam width="<<width<<" rise="<<height<<" walk="<<connected<<" jumps="<<jumps.size()<<std::endl;
 assert(connected==expectWalk && (!jumps.empty())==expectJump);
 if (connected) {bool reverse=false;for(auto n:g.m_vEdges[1].m_uNeighbor)reverse|=n==0;assert(reverse);}
}
int main() {
 Check(6,0,true,false);Check(5,0,false,false);Check(0,0,false,false);
 Check(6,20,true,false);Check(6,22,false,false);
 Check(6,40,false,false);Check(8,40,false,true);
 std::cout << "PASS seam: voxel-width walk portals survive; narrow/steep/jump limits preserved\n";
}
'''
        self.compile_and_run(source)

    def test_team_spawns_take_priority_over_generic_starts(self):
        source = r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>
#define sscanf_s sscanf
struct Vector {
 float x=0,y=0,z=0;
 Vector operator+(Vector b) const {return {x+b.x,y+b.y,z+b.z};}
 Vector operator-(Vector b) const {return {x-b.x,y-b.y,z-b.z};}
};
struct ModelInfo { void GetModelBounds(const void*,Vector&,Vector&) {} };
struct ModelLoader { const void* FindModel(const char*) {return nullptr;} };
namespace I { ModelInfo* ModelInfoClient=nullptr; ModelLoader* ModelLoader=nullptr; }
constexpr int TF_TEAM_RED=2,TF_TEAM_BLUE=3;
constexpr float kCellSize=6.f;
class CNavEngineV2 {
public:
 struct Anchor {Vector m_vPos;int m_iWeight;};
 struct Feature {Vector m_vPos;int m_iValue;};
 struct Pane {Vector mins,maxs;};
 std::vector<Anchor> m_vAnchors;std::vector<Vector> m_vSpawns;
 std::vector<Feature> m_vTeamSpawns,m_vControlPoints,m_vHealthPoints,m_vAmmoPoints;
 std::vector<Pane> m_vPanes;std::vector<std::string> m_vMoveLinearModels;
 void ParseEntityAnchors(const std::string&);
};
'''
        source += excerpt(ENGINE, "\tbool NextToken(", "\n}\n\n// -----------------------------------------------------------------------------\n// Worker bake context")
        source += excerpt(ENGINE, "void CNavEngineV2::ParseEntityAnchors(", "void CNavEngineV2::ParseMapEvents(")
        source += r'''
int main() {
 const std::string generic=R"({ "classname" "info_player_start" "origin" "990 -1477 384" })";
 const std::string team=R"({ "classname" "info_player_teamspawn" "TeamNum" "2" "origin" "2400 3808 180" })";
 const std::string neutral=R"({ "classname" "info_player_teamspawn" "TeamNum" "0" "origin" "10 20 30" })";
 for (const auto& entities : {generic+team,team+generic}) {
  CNavEngineV2 g;g.ParseEntityAnchors(entities);
  assert(g.m_vSpawns.size()==1 && g.m_vAnchors.size()==1 && g.m_vTeamSpawns.size()==1);
  assert(g.m_vSpawns[0].x==2400 && g.m_vTeamSpawns[0].m_iValue==2);
 }
 { CNavEngineV2 g;g.ParseEntityAnchors(generic+neutral);
   assert(g.m_vSpawns.size()==1 && g.m_vAnchors.size()==1 && g.m_vTeamSpawns.size()==1);
   assert(g.m_vSpawns[0].x==990 && g.m_vTeamSpawns[0].m_iValue==0); }
 std::cout << "PASS spawn seeds: team spawns win in either entity order; generic-only fallback retained\n";
}
'''
        self.compile_and_run(source)

    def test_cache_version_invalidates_midpoint_links(self):
        self.assertIn("constexpr uint32_t kCacheVersion = 76;", ENGINE)
        self.assertIn("hdr.m_uVersion != kCacheVersion", ENGINE)
        cache = excerpt(ENGINE, "bool CNavEngineV2::TryLoadCache()", "void CNavEngineV2::BakeWorker(")
        self.assertNotIn("m_vExtraWalkPortals", cache)
        self.assertNotIn("m_vEdges", cache)

    def test_drop_departure_and_snapshot_colors(self):
        source = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <unordered_set>
#include <vector>
struct Vector {
 float x=0,y=0,z=0;
 Vector operator+(Vector b) const { return {x+b.x,y+b.y,z+b.z}; }
 Vector operator-(Vector b) const { return {x-b.x,y-b.y,z-b.z}; }
 Vector operator*(float s) const { return {x*s,y*s,z*s}; }
 float Length() const { return std::sqrt(x*x+y*y+z*z); }
};
'''
        source += excerpt(HEADER, "inline constexpr uint32_t kNavV2NoNode", "// Map I/O")
        source += excerpt(HEADER, "inline constexpr uint8_t kNavV2AreaStand", "struct NavV2Tri_t")
        source += excerpt(HEADER, "struct NavV2Link_t", "struct NavV2Waypoint_t")
        source += excerpt(ENGINE, "\tconstexpr uint8_t kRenderJump", "\tconstexpr int kWalkHeight")
        source += excerpt(ENGINE, "static uint8_t NavV2VisualStyle(", "static Vector NavV2TriangleBarycentricXY(")
        source += r'''
int main() {
 assert(NavV2VisualStyle(kNavV2AreaSlope,3)==kNavV2AreaSlope);
 assert(NavV2VisualStyle(kNavV2AreaCrouch,3)==kNavV2AreaCrouch);
 assert(NavV2VisualStyle(kNavV2AreaStand,0)==kNavV2AreaStand);
 assert(NavV2VisualStyle(kNavV2AreaStand,1)==kRenderJump);
 assert(NavV2VisualStyle(kNavV2AreaStand,2)==kRenderJump);
 assert(NavV2VisualStyle(kNavV2AreaStand,3)==kRenderDrop);
 std::cout << "PASS snapshot: style classification keeps slope/crouch and maps jump/drop tiers\n";
 std::vector<NavV2Link_t> m_vLinks;std::unordered_set<uint64_t> setLinks;
 uint32_t uFrom=0,uTo=1;
 Vector va{0,0,100},vb{0,480,100},p{0,12,100},vHit{30,12,0};
'''
        begin = ENGINE.index("NavV2Link_t l;", ENGINE.index("// Drops land on a point of the lower surface"))
        end = ENGINE.index("m_vLinks.push_back(l);", begin) + len("m_vLinks.push_back(l);")
        source += ENGINE[begin:end]
        source += r'''
 const auto& saved=m_vLinks.back();
 const float displacement=(saved.m_vFrom-p).Length();
 const float gap=std::hypot(saved.m_vFrom.x-vHit.x,saved.m_vFrom.y-vHit.y);
 const float maxReach=300.f*std::sqrt(2.f*(p.z-vHit.z)/800.f)+48.f;
 std::cout << "drop departure displacement=" << displacement << " gap=" << gap << " maxReach=" << maxReach << std::endl;
 assert(displacement<.001f && gap<=maxReach);
 assert((saved.m_vTo-vHit).Length()<.001f);
 assert(saved.fromHalf.Length()<.001f && saved.toHalf.Length()<.001f);
 std::cout << "PASS drop: routing retains the exact tested departure and landing\n";
}
'''
        self.compile_and_run(source)

    @staticmethod
    def compile_and_run(source):
        base = Path(os.environ.get("LOCALAPPDATA", tempfile.gettempdir())) / "Temp/opencode"
        base.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="nav-fundamentals-", dir=base) as directory:
            cpp = Path(directory) / "test.cpp"
            exe = Path(directory) / "test.exe"
            cpp.write_text(source)
            subprocess.run(["g++", "-std=c++20", "-O2", str(cpp), "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main(verbosity=2)
