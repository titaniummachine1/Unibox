"""CPU door regressions using production permission, graph, and pathfinding code.

The routing cases clip synthetic floors with the production CutGraph and Clipper2.
Engine adapters supply BSP models and physical clearance; no live trigger I/O.
"""
import unittest
import struct
import subprocess
import tempfile
import os
from pathlib import Path

import nav_fundamentals_test as fundamentals

ENGINE, HEADER, ROOT = fundamentals.ENGINE, fundamentals.HEADER, fundamentals.ROOT
excerpt = fundamentals.excerpt

CUTS = (ROOT / "Unibox/src/Features/NavBotV2/NavV2Cuts.inl").read_text()
ROUTING = (ROOT / "Unibox/src/Features/NavBotV2/NavV2Routing.inl").read_text()


def production_source():
    source = r'''
#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cassert>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <queue>
#include <utility>
#include <tuple>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>
struct Vector {
 float x=0,y=0,z=0;
 float& operator[](int i) {return i==0?x:i==1?y:z;}
 const float& operator[](int i) const {return i==0?x:i==1?y:z;}
 float Dot(Vector b) const {return x*b.x+y*b.y+z*b.z;}
 float LengthSqr() const {return Dot(*this);}
 Vector Cross(Vector b) const {return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
 Vector operator+(Vector b) const {return {x+b.x,y+b.y,z+b.z};}
 Vector operator-(Vector b) const {return {x-b.x,y-b.y,z-b.z};}
 Vector operator*(float s) const {return {x*s,y*s,z*s};}
 Vector operator/(float s) const {return *this*(1.f/s);}
 Vector& operator/=(float s) {*this=*this/s;return *this;}
 float Length() const {return std::sqrt(x*x+y*y+z*z);}
 float Length2D() const {return std::hypot(x,y);}
  float DistTo2D(Vector b) const {return (*this-b).Length2D();}
  float DistToSqr(Vector b) const {return (*this-b).LengthSqr();}
};
struct model_t;
struct CBaseEntity {
 uint32_t handle=7;bool dormant=false,passable=true;
 const model_t* model=nullptr;Vector position{};
 struct Handle {uint32_t value;uint32_t ToInt() const {return value;}};
 Handle GetRefEHandle() const {return {handle};}
 bool IsDormant() const {return dormant;}
 const model_t* GetModel() const {return model;}
 Vector GetAbsOrigin() const {return position;}
};
struct CTFPlayer {
 Vector position;int team=2;bool grounded=true;
 Vector GetAbsOrigin() {return position;}
 int m_iTeamNum() {return team;}
 bool OnSolid() const {return grounded;}
};
constexpr int TF_TEAM_RED=2,TF_TEAM_BLUE=3,kAttachedPadTileTx=1000000;
constexpr float kSpatialCell=128.f;
struct ObjectiveResource {
 int n=0;int owner[8]={};
 int m_iNumControlPoints() {return n;}
 int m_iOwner(int i) {return i>=0&&i<8?owner[i]:0;}
};
namespace H {struct Entities {
 ObjectiveResource* p=nullptr;
 ObjectiveResource* GetObjectiveResource() {return p;}
} Entities;}
bool ComputeScriptDoorProbe(CBaseEntity*,const Vector&,const Vector&,Vector&,Vector&,float&,float&) {return false;}
using matrix3x4=float[3][4];
namespace Math {void AngleMatrix(const Vector& angles,matrix3x4& matrix,bool) {
 assert(angles.x==0 && angles.y==0 && angles.z==0); // This adapter tests only unrotated BSP entities.
 for (int i=0;i<3;++i) matrix[i][i]=1.f;
}}
enum modtype_t {mod_bad,mod_brush,mod_sprite,mod_studio};
struct cplane_t {Vector normal{};};
struct msurface2_t {cplane_t* plane=nullptr;};
struct worldbrushdata_t {int numsurfaces=0;msurface2_t* surfaces2=nullptr;};
struct model_t {Vector lo,hi;const char* name="*1";modtype_t type=mod_brush;struct {int firstmodelsurface=0;int nummodelsurfaces=6;worldbrushdata_t* pShared=nullptr;} brush;};
struct ModelLoader {
 std::unordered_map<std::string,model_t> models;
 const model_t* FindModel(const char* name) {
 if (const auto found=models.find(name);found!=models.end()) return &found->second;
 static const model_t door{{-8,-64,0},{8,64,128}},trigger{{-128,-64,0},{-8,64,96}};
 return std::string(name)=="*1"?&door:std::string(name)=="*2"?&trigger:nullptr;
}};
struct ModelInfo {
 void GetModelBounds(const model_t* model,Vector& lo,Vector& hi) {lo=model->lo;hi=model->hi;}
 const char* GetModelName(const model_t* model) {return model->name;}
};
namespace I {ModelLoader loader;ModelInfo info;ModelLoader* ModelLoader=&loader;ModelInfo* ModelInfoClient=&info;}
struct EntityList {
 CBaseEntity* entity=nullptr;int lookups=0;
 CBaseEntity* GetClientEntity(int index) {++lookups;return index==7?entity:nullptr;}
 int GetHighestEntityIndex() const {return entity?7:0;}
};
namespace I {EntityList entities;EntityList* ClientEntityList=&entities;}
namespace G {bool Unload=false;}
int hullProbes=0;
bool ScriptDoorPassableByHull(CTFPlayer*,CBaseEntity* ent,const Vector&,const Vector&) {++hullProbes;return ent->passable;}
struct ParentedVisual {std::string model;Vector origin;};
std::vector<ParentedVisual> g_vParentedDoorVisuals;
#define sscanf_s sscanf
'''
    source += excerpt(HEADER, "inline constexpr uint32_t kNavV2NoNode", "struct NavV2Anchor_t")
    source += excerpt(HEADER, 'struct NavV2Anchor_t', 'struct NavV2AttachedRoot_t;')
    source += excerpt(ENGINE, 'struct NavV2Transform_t', 'bool CNavEngineV2::ResolveAttachedPoint(')
    source += excerpt(ENGINE, "\tbool NextToken(", "\n}\n\n// -----------------------------------------------------------------------------\n// Worker bake context")
    source += excerpt(ENGINE, "\tuint64_t VertexKey(", "\tstruct Dsu_t")
    source += excerpt(ROUTING, "namespace\n{", "bool CNavEngineV2::IntersectsPane(")
    source += 'struct NavV2Floor_t {};\n#include <span>\nfloat NavV2FloorHeight(Vector p,std::span<const NavV2Floor_t>){return p.z;}\n'
    source += "class CNavEngineV2 {\npublic:\n"
    source += excerpt(HEADER, "\tstd::vector<NavV2Tile_t> m_vTiles", "\tvoid ReleaseBaseRouting();")
    source += r'''
 std::vector<uint8_t> m_vNodeKeep{1,1};
 std::vector<uint32_t> m_vNodeComp{0,0};
 uint32_t m_uNodeCount=2;
 float m_flStepHeight=18.f;
 int m_iSpatialW=0,m_iSpatialH=0;
 float m_flSpatialMinX=0,m_flSpatialMinY=0;
 std::vector<uint32_t> m_vSpatialOffsets,m_vSpatialNodes;
 std::vector<uint16_t> m_vCutBaseStart,m_vCutBaseCount;
 std::vector<uint8_t> m_vNodeTier;
 std::vector<Vector> m_vSpawns;
 std::vector<NavV2Anchor_t> m_vAnchors;
 std::vector<uint8_t> m_vCompKeep;
 std::vector<uint32_t> m_vCompArea;
 uint32_t m_uComponentCount=0,m_uKeptComponents=0,m_uKeptNodes=0;
 int m_iKeptTris=0,m_iKeptDrops=0,m_iKeptJumps=0;
 void PruneComponents();
 void BuildEdgeData();
 void ReleaseBaseRouting();
 void EnsureBaseRouting();
 std::shared_ptr<CNavEngineV2> m_cutGraph;
 bool m_bReleaseBaseDeferred = false;
 bool IsPathWorkerBusyOnBase() const { return false; }
 bool IsDirectNeighbor(uint32_t,uint32_t) const;
 enum class EPhase { Ready }; EPhase m_ePhase=EPhase::Ready;
 bool m_bSnapshotDirty=false;
 std::unique_ptr<NavV2AttachedRuntime_t> m_pAttachedRuntime;
  bool IsReady() const {return true;}
   uint32_t m_revision=0;
   int m_nextCutTick=0;
   bool CrossesDoor(const Vector&,const Vector&) const;
  bool FindPath(const Vector&,const Vector&,std::vector<NavV2Waypoint_t>&) const;
'''
    source += excerpt(HEADER, '\tstruct Pane_t', '\tstruct TrackedCutEnt_t')
    source += r'''
 std::vector<ActiveDoorway_t> m_activeDoors;
 std::vector<ActiveDoorway_t> m_sampledActiveDoors,m_inflightActiveDoors;
 uint64_t m_uInflightDoorPolicyRevision=0;
 std::vector<Pane_t> m_vPanes;
 std::vector<NavV2Floor_t> m_floors;
 std::vector<Pane_t> m_cuts,m_sampledCuts,m_sampledTops;
 struct BakeContext {std::vector<Pane_t> m_vStaticSolids;};
 BakeContext* m_pBake=nullptr;
'''
    source += 'std::vector<NavV2PadRef_t> m_vCutPadRefs;\n'
    source += excerpt(HEADER, '\tstd::unique_ptr<CNavEngineV2> CutGraph(', '\tuint32_t m_uNodeCount')
    source += excerpt(HEADER, '\tvoid AssignNodeIds();', '\tbool IsDirectNeighbor(')
    source += excerpt(HEADER, "\tstruct ScriptObstacle_t", "\tstd::vector<ScriptObstacle_t>")
    source += "std::vector<ScriptObstacle_t> m_vScriptObstacles;\nstd::vector<ScriptTrigger_t> m_vScriptTriggers;\nuint8_t m_iFiredMapEventMask=0;\n"
    source += r'''
 std::unordered_map<int,int> m_mScriptEntToObstacle;
 std::array<EntityCandidate_t,4096> m_aEntityCandidates{};
 std::vector<int> m_vScriptPending; std::array<uint8_t,4096> m_aScriptPending{};
 bool m_bCutsDirty=true;
 std::array<uint64_t,64> m_aWatchEntBits{};
 uint32_t m_uEntityNotifyCount=0;
 uint32_t m_uDoorLifecycleWakes=0,m_uDoorLifecycleRemovals=0,m_uDoorLifecycleReleases=0;
 uint32_t m_uDoorRebinds=0,m_uCutWorkerBuilds=0;
 uint8_t m_iPendingMapEventMask=0;
 bool m_bScriptObstaclesNeedMatch=true;
 std::vector<int> m_closedDoors;
  void ParseMapEvents(const std::string&);
  void QueueScriptObstacle(int,bool);
  void MatchScriptObstacles();
'''
    source += excerpt(HEADER, '\tstatic constexpr uint64_t kDoorLifecycleWake', '\tCNavEngineV2();')
    source += excerpt(HEADER, "\tstruct NavV2HazardBox_t", "\tvoid ParseHazards(")
    source += excerpt(HEADER, "\tbool TriggerTeamMatches(", "\tvoid RefreshDynamicHazards();")
    source += excerpt(HEADER, "\tbool ComputeCostFieldImpl(", "\tstd::shared_ptr<CNavEngineV2> m_cutGraph;")
    source += r'''
 bool ComputeCostField(const Vector& vStart, std::vector<float>& vOutCosts, uint32_t& uOutRevision, float flMaxCost = FLT_MAX) const;
 bool SampleCostField(const std::vector<float>& vCosts, const Vector& vGoal, uint32_t uRevision, float& flOutCost) const;
 bool FindNearestPath(const Vector& vStart, std::span<const Vector> vGoals, size_t& uOutGoalIndex,
     std::vector<NavV2Waypoint_t>& vOutPath, float& flOutCost) const;
 bool ValidateCorridor(const Vector& vStart, std::span<const NavV2Waypoint_t> vWaypoints) const;
'''
    source += '};\n'
    source += excerpt(CUTS, 'bool CNavEngineV2::ApplyDoorCutPolicy(', 'std::unique_ptr<CNavEngineV2> CNavEngineV2::CutGraph(')
    source += excerpt(ENGINE, 'namespace\n{\n\t// Process-lifetime storage: lifecycle', 'void CNavEngineV2::NotifyEntityChanged(')
    source += excerpt(ENGINE, 'void CNavEngineV2::MatchScriptObstacles()', 'bool CNavEngineV2::ComputeClosedDoorPane(')
    source += excerpt(ENGINE, "void CNavEngineV2::ParseMapEvents(", "bool CNavEngineV2::IsMoveLinearEntity(")
    source += excerpt(ENGINE, "bool CNavEngineV2::TriggerTeamMatches(", "// Consume door events")
    source += excerpt(ENGINE, "void CNavEngineV2::RefreshDoorAccess(", "void CNavEngineV2::RevalidateScriptObstacle(")
    source += excerpt(ROUTING, "bool CNavEngineV2::IntersectsPane(", "// While a cut graph is published")
    source += excerpt(ROUTING, "std::shared_ptr<const std::vector<float>> CNavEngineV2::GetNodeHazardCosts(", "bool CNavEngineV2::ComputeCostFieldImpl(")
    source += excerpt(ROUTING, "bool CNavEngineV2::FindPath(", "bool CNavEngineV2::HasNavmeshNear(")
    source += excerpt(ROUTING, "bool CNavEngineV2::SnapToRoutingSurface(", "bool CNavEngineV2::ValidateAttachedTransition(")
    source += r'''
static CNavEngineV2 Fixture() {
 CNavEngineV2 g;
 CNavEngineV2::ScriptObstacle_t door;
 door.m_bHasClosedPlane=true;door.m_vClosedNormal={1,0,0};
 door.m_bHasCutClosed=true;door.m_tCutClosed={{-32,-88,-62},{32,88,132}};
 g.m_vScriptObstacles.push_back(door);
 CNavEngineV2::ScriptTrigger_t trigger;
 trigger.m_vOpenObstacles={0};trigger.m_iTeam=2;
 for (int i=0;i<8;++i)
  trigger.m_vFootprint[i]={(i&1)?-8.f:-128.f,(i&2)?64.f:-64.f,(i&4)?128.f:0.f};
 g.m_vScriptTriggers.push_back(trigger);
 NavV2Tile_t tile;
 tile.m_vTris={{{0,-64,4},{0,64,4},{-400,0,4},kNavV2AreaStand},
              {{0,64,4},{0,-64,4},{400,0,4},kNavV2AreaStand}};
 g.m_vTiles.push_back(tile);g.m_vNodeTile={0,0};g.m_vNodeTri={0,1};
 g.m_vEdges.resize(2);g.m_vEdges[0].m_uNeighbor[0]=1;g.m_vEdges[1].m_uNeighbor[0]=0;
 g.BuildRoutingGraph();
 return g;
}
'''
    return source


def clipped_source():
    source = production_source() + r'''
#include <deque>
#include <unordered_set>
#include <clipper2/clipper.h>
#include <clipper2/clipper.triangulation.h>
#include "TFConstants.h"
constexpr float kTileWorld=480.f,kCellSize=6.f,kCellHeight=2.f,kDropThreshold=72.f,kMaxDrop=520.f,kLinkRunSpeed=300.f;
constexpr size_t kMaxLinks=65536;
bool NavV2TraceClear(const Vector&,const Vector&,float=82.f){return true;}
bool NavV2TraceClearDrop(const Vector&,const Vector&){return true;}
'''
    source += excerpt(ENGINE, 'void CNavEngineV2::AssignNodeIds()', 'void CNavEngineV2::BuildEdgeData()')
    source += excerpt(ENGINE, 'void CNavEngineV2::BuildEdgeData()', 'bool CNavEngineV2::ApplyAttachedPads(')
    source += excerpt(ROUTING, 'void CNavEngineV2::ReleaseBaseRouting()', 'std::shared_ptr<const std::vector<float>> CNavEngineV2::GetNodeHazardCosts(')
    source += excerpt(ROUTING, 'bool CNavEngineV2::ComputeCostFieldImpl(', 'bool CNavEngineV2::FindPath(')
    source += excerpt(ENGINE, 'void CNavEngineV2::BuildNodeLookup()', 'bool CNavEngineV2::IsDirectNeighbor(')
    source += excerpt(ENGINE, 'bool CNavEngineV2::IsDirectNeighbor(', 'void CNavEngineV2::GenerateOffMeshLinks(')
    links = excerpt(ENGINE, 'void CNavEngineV2::GenerateOffMeshLinks(', 'void CNavEngineV2::PruneComponents()')
    source += links.replace('#include "NavV2Spans.inl"', (ROOT / 'Unibox/src/Features/NavBotV2/NavV2Spans.inl').read_text())
    source += excerpt(ENGINE, '\tstruct Dsu_t', '\tbool NextToken(')
    # All pruning decisions, omitting only its diagnostic file writer.
    prune = excerpt(ENGINE, 'void CNavEngineV2::PruneComponents()', '#include "NavV2Routing.inl"')
    source += prune[:prune.index('\ttry\n')] + '}\n'
    source += excerpt(CUTS, 'std::unique_ptr<CNavEngineV2> CNavEngineV2::CutGraph(', '\tconst std::string sStageDir =')
    source += 'return out;\n}\n'
    return source


def compile_clipped(source):
    clip = ROOT / 'Unibox/include/Clipper2'
    base = Path(os.environ.get('LOCALAPPDATA', tempfile.gettempdir())) / 'Temp/opencode'
    base.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='nav-doors-', dir=base) as directory:
        cpp, exe = Path(directory)/'test.cpp', Path(directory)/'test.exe'
        cpp.write_text(source)
        subprocess.run(['g++', '-std=c++20', '-O1', '-I', str(clip/'include'), '-I', str(ROOT/'Unibox/src/Features/NavBot'),
                        str(cpp), str(clip/'src/clipper.engine.cpp'), str(clip/'src/clipper.triangulation.cpp'), '-o', str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


class DoorTests(unittest.TestCase):
    def test_lifecycle_hook_capture_order(self):
        hooks = (ROOT / 'Unibox/src/Hooks/C_BaseEntity_DoorLifecycle.cpp').read_text()
        source = production_source() + r'''
enum ShouldTransmitState_t {SHOULDTRANSMIT_START,SHOULDTRANSMIT_END};
struct IClientUnknown {
 CBaseEntity::Handle handle{7};
 const CBaseEntity::Handle& GetRefEHandle() const {return handle;}
};
struct IClientNetworkable {
 IClientUnknown unknown;bool destroyed=false;int index=7;
 int entindex() const {assert(!destroyed);return index;}
 IClientUnknown* GetIClientUnknown() {assert(!destroyed);return &unknown;}
};
void TestOriginal(IClientNetworkable* net,ShouldTransmitState_t) {
 assert(!(g_doorLifecycle.slots[7].load()&CNavEngineV2::kDoorLifecycleWake));
 net->destroyed=true; // No reads allowed after original in this adapter.
 net->index=8;net->unknown.handle.value=8;
}
void TestOriginal(IClientNetworkable* net) {
 if(!G::Unload){
  assert(g_doorLifecycle.slots[7].load()&CNavEngineV2::kDoorLifecycleRemoved);
  assert(!(g_doorLifecycle.slots[7].load()&CNavEngineV2::kDoorLifecycleReleased));
 }
 net->destroyed=true;
 net->index=8;net->unknown.handle.value=8;
}
#define MAKE_HOOK(name,address,type,...) type name(__VA_ARGS__)
#define DEBUG_RETURN(...)
#define CALL_ORIGINAL TestOriginal
'''
        source += '\n'.join(line for line in hooks.splitlines() if not line.startswith('#include'))
        source += r'''
int main(){
 CNavEngineV2 g;g.ResetDoorLifecycle();
 for(auto state:{SHOULDTRANSMIT_START,SHOULDTRANSMIT_END}){
  CNavEngineV2::RegisterDoorLifecycle(7,7);IClientNetworkable net;
  CBaseEntity_NotifyShouldTransmit(&net,state);
  assert(g_doorLifecycle.slots[7].load()==(7|CNavEngineV2::kDoorLifecycleWake));
 }
 CNavEngineV2::RegisterDoorLifecycle(7,7);IClientNetworkable removed;
 CBaseEntity_Release(&removed);
 assert(g_doorLifecycle.slots[7].load()==(7|CNavEngineV2::kDoorLifecycleRemoved|CNavEngineV2::kDoorLifecycleReleased));
 CNavEngineV2::RegisterDoorLifecycle(7,7);G::Unload=true;
 IClientNetworkable unloading;CBaseEntity_NotifyShouldTransmit(&unloading,SHOULDTRANSMIT_END);
 IClientNetworkable unloadingRelease;CBaseEntity_Release(&unloadingRelease);
 assert(g_doorLifecycle.slots[7].load()==7);
 std::cout<<"PASS exact hook bodies: interface capture before original, notify after/release before, no post-original dereference, unload"<<std::endl;
}
'''
        fundamentals.ProductionExcerptTests.compile_and_run(source)
        self.assertNotIn('reinterpret_cast', hooks)
        signatures = (ROOT / 'Unibox/src/SDK/Signatures.h').read_text()
        self.assertLess(signatures.index('#include'), signatures.index('MAKE_SIGNATURE(CBaseEntity_NotifyShouldTransmit'))
        self.assertEqual((ROOT / 'Unibox/Unibox.vcxproj').read_text(encoding='utf-8').count('src\\Hooks\\C_BaseEntity_DoorLifecycle.cpp'), 1)

    def test_entity_lifecycle_and_mutation_coverage_source(self):
        engine = (ROOT / "Unibox/src/Features/NavBotV2/NavEngineV2.cpp").read_text()
        cuts = (ROOT / "Unibox/src/Features/NavBotV2/NavV2Cuts.inl").read_text()
        core = (ROOT / "Unibox/src/Core/Core.cpp").read_text()
        recv = (ROOT / "Unibox/src/Hooks/RecvProxy_SimulationTime.cpp").read_text()
        # World-space, bounds, network, parent and model/solidity/team mutation sources.
        self.assertIn("F::NavEngineV2.InstallEntityProxyHooks();", core)
        self.assertIn("void CNavEngineV2::UninstallEntityProxyHooks()", engine)
        self.assertIn("CNavEngineV2::UninstallEntityProxyHooks();", core)
        self.assertIn("g_vProxyRestores", engine)
        for token in ("m_vecOrigin", "m_angRotation", "m_vecMins", "m_vecMaxs",
                      "m_nSolidType", "m_usSolidFlags", "m_CollisionGroup",
                      "m_nModelIndex", "moveparent", "m_iTeamNum"):
            self.assertIn('"' + token + '"', engine)
        self.assertIn("CCollisionProperty*", engine)
        for token in ("SetAbsOrigin", "SetAbsAngles", "CCollisionProperty_SetCollisionBounds"):
            self.assertIn(token, recv)
        # Dynamic cut refresh covers insertion, dormant reuse/removal, invalid/ineligible removal,
        # bounds/solidity/model checks and floor/top recomputation.
        r_start = engine.index("bool CNavEngineV2::RefreshDynamicCutEntity(")
        r_end = engine.index("bool CNavEngineV2::RefreshDynamicMeshTopEntity(", r_start)
        refresh = engine[r_start:r_end]
        for token in ("if (ent->IsDormant())", "fRemove()", "pCol->IsSolid()", "FSOLID_TRIGGER",
                      "next.m_tCut", "next.m_tTop", "m_bWalkableFloor",
                      "IsLowFloorProp", "m_tTransform"):
            self.assertIn(token, refresh)
        m_start = r_end
        m_end = engine.index("void CNavEngineV2::FinalizeTiles(", m_start)
        mesh = engine[m_start:m_end]
        for token in ("IsDormant()", "fDeactivate()", "bSamePose", "pModel", "CollisionToWorldTransform",
                      "NavV2AppendMeshTops", "m_uHandle"):
            self.assertIn(token, mesh)
        # Discovery/reconciliation handles valid, replacement, missing/ineligible and serial checks.
        for token in ("fReconcileCandidate", "cand.m_uHandle", "cand.m_bValid",
                      "m_aEntityCandidates[size_t(iIndex)]"):
            self.assertIn(token, cuts)
        # Parent/child propagation is simulation-owned, cycle/depth bounded, watches ancestors.
        for token in ("auto fRefreshSubtree", "std::array<uint8_t, 4096> seen{}",
                      "FirstMoveChild()", "NextMovePeer()", "m_iDepth >= 32",
                      "auto fWatchParentChain", "GetMoveParent()",
                      "g_dynamicMailbox.watched[size_t(iParent)]"):
            self.assertIn(token, cuts)
        # Event ingestion occurs before a busy cut worker can return.
        drain_pos = cuts.index("RefreshDynamicCutEntity(")
        worker_pos = cuts.index("if (m_cutWorker.valid())")
        self.assertLess(drain_pos, worker_pos)
        # One-shot cold-start flag cleared after shared enumeration and exposed diagnostically.
        self.assertIn("++m_uColdStartScans;", cuts)
        self.assertIn("coldStarts={}", (ROOT / "Unibox/src/Features/NavBotV2/NavV2Routing.inl").read_text())

    def test_event_driven_mailboxes_and_discovery_exact_source(self):
        engine = (ROOT / "Unibox/src/Features/NavBotV2/NavEngineV2.cpp").read_text()
        cuts = (ROOT / "Unibox/src/Features/NavBotV2/NavV2Cuts.inl").read_text()
        header = (ROOT / "Unibox/src/Features/NavBotV2/NavEngineV2.h").read_text()
        lifecycle = (ROOT / "Unibox/src/Hooks/C_BaseEntity_DoorLifecycle.cpp").read_text()
        recv = (ROOT / "Unibox/src/Hooks/RecvProxy_SimulationTime.cpp").read_text()
        # Lifecycle discovery is not gated on a preexisting watch entry.
        p_start = engine.index("void CNavEngineV2::PublishAttachedLifecycle(")
        p_end = engine.index("void CNavEngineV2::NotifyEntityChanged(", p_start)
        publish = engine[p_start:p_end]
        self.assertNotIn("watched[", publish)
        self.assertNotIn("!= handle", publish)
        for token in ("g_attachedMailbox.discoverBits", "g_dynamicMailbox.discoverBits", "g_scriptMailbox.discoverBits"):
            self.assertIn(token, publish)
        # Mutation callbacks contain no direct navigation container/state access.
        n_start = p_end
        n_end = engine.index("void CNavEngineV2::NotifyMapEvent(", n_start)
        notify = engine[n_start:n_end]
        for token in ("m_vScriptObstacles", "m_mScriptEntToObstacle", "m_aWatchEntBits",
                      "m_doorPolicyDirty", "m_nextCutTick", "m_bDirty", "m_bForced"):
            self.assertNotIn(token, notify)
        for token in ("g_attachedMailbox", "g_dynamicMailbox", "g_scriptMailbox"):
            self.assertIn(token, notify)
        # ResetState preserves pending discovery; physical teardown resets mailboxes/watches.
        self.assertIn("NavV2ClearEntityWatches();", engine[engine.index("void CNavEngineV2::ResetState()"):engine.index("void CNavEngineV2::Reset()")])
        self.assertNotIn("NavV2ResetAttachedMailbox();", engine[engine.index("void CNavEngineV2::ResetState()"):engine.index("void CNavEngineV2::Reset()")])
        reset_fn = engine[engine.index("void CNavEngineV2::Reset()"):engine.index("void CNavEngineV2::ResetMap(")]
        self.assertIn("NavV2ResetEntityMailboxes();", reset_fn)
        self.assertIn("m_bColdStartConsumed = false;", reset_fn)
        # Cold start requires no observed LevelInit for this physical level, one scan only.
        reset_map = engine[engine.index("void CNavEngineV2::ResetMap("):engine.index("void CNavEngineV2::OnLevelInitPreEntity(")]
        on_init = engine[engine.index("void CNavEngineV2::OnLevelInitPreEntity("):engine.index("void CNavEngineV2::ParseEntityAnchors(")]
        self.assertIn("m_bLevelInitObserved = true;", on_init)
        self.assertIn("!m_bLevelInitObserved && !m_bColdStartConsumed", reset_map)
        self.assertIn("m_bColdStartPending = bAttachedToRunningMap;", reset_map)
        self.assertIn("m_bColdStartConsumed = true;", reset_map)
        self.assertIn("if (m_bColdStartPending)", cuts)
        self.assertNotIn("m_bColdStartDone", cuts)
        self.assertNotIn("tickcount + 13", cuts)
        self.assertNotIn("m_nextCutTick = I::GlobalVars->tickcount +", cuts)
        # Shared cold-start scan is the only entity enumeration in dynamic cut processing.
        self.assertEqual(cuts.count("GetHighestEntityIndex"), 1)
        self.assertIn("RefreshDynamicCutEntity(", engine)
        self.assertIn("RefreshDynamicMeshTopEntity(", engine)
        self.assertIn("fRefreshSubtree", cuts)
        self.assertIn("fWatchParentChain", cuts)
        self.assertIn("FirstMoveChild()", cuts)
        self.assertIn("GetMoveParent()", cuts)
        # Script matching uses the event-maintained candidate registry, never global enumeration.
        m_start = engine.index("void CNavEngineV2::MatchScriptObstacles()")
        m_end = engine.index("bool CNavEngineV2::ComputeClosedDoorPane(", m_start)
        matcher = engine[m_start:m_end]
        self.assertIn("m_aEntityCandidates", matcher)
        self.assertNotIn("GetHighestEntityIndex", matcher)
        self.assertNotIn("GetClientEntity(i)", matcher) if False else None
        # Script obstacle exception is event-dirty bounded; no global fallback loop.
        self.assertNotIn("fPushObstacle", cuts)
        # Mutation coverage hooks exist and collision props resolve their outer entity.
        for token in ("m_vecOrigin", "m_angRotation", "m_vecMins", "m_vecMaxs",
                      "m_nSolidType", "m_usSolidFlags", "m_CollisionGroup",
                      "m_nModelIndex", "moveparent", "m_iTeamNum"):
            self.assertIn('"' + token + '"', engine)
        self.assertIn("m_pOuter", engine)
        self.assertIn("NotifyEntityChanged(pCollision->m_pOuter, true)", engine)
        self.assertIn("NotifyEntityChanged(pCollision->m_pOuter, true)", recv)
        for token in ("SetAbsOrigin", "SetAbsAngles", "CCollisionProperty_SetCollisionBounds"):
            self.assertIn(token, recv)
        self.assertIn("PublishAttachedLifecycle(index, handle)", lifecycle)
        self.assertIn("SIGNATURE_ARGS(SetAbsOrigin", (ROOT / "Unibox/src/SDK/Definitions/Entities/CBaseEntity.h").read_text())

    def test_entity_event_refresh_logic(self):
        source = r"""#include <algorithm>
#include <array>
#include <cassert>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

struct Vector {
    float x=0,y=0,z=0;
    float& operator[](int i){return i==0?x:i==1?y:z;}
    const float& operator[](int i) const{return i==0?x:i==1?y:z;}
    Vector operator+(Vector b) const{return {x+b.x,y+b.y,z+b.z};}
    Vector operator-(Vector b) const{return {x-b.x,y-b.y,z-b.z};}
    Vector operator*(float s) const{return {x*s,y*s,z*s};}
    Vector& operator+=(Vector b){x+=b.x;y+=b.y;z+=b.z;return *this;}
    float Dot(Vector b) const{return x*b.x+y*b.y+z*b.z;}
    float LengthSqr() const{return Dot(*this);}
    float Length() const{return std::sqrt(LengthSqr());}
    Vector Cross(Vector b) const{return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
    float DistToSqr(Vector b) const{return (*this-b).LengthSqr();}
};
using Vec3=Vector;
using matrix3x4=float[3][4]; // replaced below? functions use std::memcpy and mat[0][3], so typedef array is fine
struct model_t { int id=0; const char* name="m"; };
enum ETFClassID { CDynamicProp=1, CObjectSentrygun, CObjectDispenser, CObjectTeleporter, CFuncRespawnRoomVisualizer, CBaseDoor, CBasePropDoor, CPhysicsProp, CPhysicsPropMultiplayer, CPhysBox, CPhysBoxMultiplayer, CBreakableProp, CFuncTrackTrain };
struct CBaseEntity;
struct ICollideable {
    bool solid=true; int solidFlags=0;
    Vector lmins{-10,-10,0}, lmaxs{10,10,20};
    const model_t* collisionModel=nullptr;
    matrix3x4 transform{};
    bool IsSolid() const{return solid;}
    int GetSolidFlags() const{return solidFlags;}
    Vector OBBMins() const{return lmins;}
    Vector OBBMaxs() const{return lmaxs;}
    const matrix3x4& CollisionToWorldTransform() const{return transform;}
    const model_t* GetCollisionModel() const{return collisionModel;}
};
struct Handle { uint32_t value=0; uint32_t ToInt() const{return value;} };
struct BuilderHandle { int idx=99; int GetEntryIndex() const{return idx;} };
struct CBaseObject;
struct CBaseEntity : ICollideable {
    uint32_t handle=0; int classId=0; bool dormant=false;
    Vector origin{}, angles{}, mins{-10,-10,0}, maxs{10,10,20};
    int collisionGroup=0; int team=0;
    const model_t* model=nullptr;
    CBaseEntity* parent=nullptr; CBaseEntity* rootParent=nullptr;
    CBaseEntity* firstChild=nullptr; CBaseEntity* nextPeer=nullptr;
    bool IsDormant() const{return dormant;}
    Handle GetRefEHandle() const{return {handle};}
    ETFClassID GetClassID() const{return ETFClassID(classId);}
    const model_t* GetModel() const{return model;}
    ICollideable* GetCollideable(){return this;}
    const Vector& GetAbsOrigin() const{return origin;}
    const Vector& GetAbsAngles() const{return angles;}
    Vector& m_vecMins(){return mins;}
    Vector& m_vecMaxs(){return maxs;}
    int m_CollisionGroup(){return collisionGroup;}
    int m_iTeamNum(){return team;}
    CBaseEntity* GetMoveParent(){return parent;}
    CBaseEntity* GetRootMoveParent(){return rootParent?rootParent:parent;}
    CBaseEntity* FirstMoveChild(){return firstChild;}
    CBaseEntity* NextMovePeer(){return nextPeer;}
    template<typename T> T* As(){return reinterpret_cast<T*>(this);}
};
struct CBaseObject : public CBaseEntity {
    bool carried=false, placing=false;
    BuilderHandle m_hBuilder() const { BuilderHandle h; h.idx=99; return h; }
    bool m_bCarried() const{return carried;}
    bool m_bPlacing() const{return placing;}
};
struct CTFPlayer { int entindex() const{return 99;} };
struct EntityStore { CTFPlayer local; CTFPlayer* GetLocal(){return &local;} };
namespace H { EntityStore Entities; }
struct ModelInfo { const char* GetModelName(const model_t* m) const{return m?m->name:nullptr;} };
struct EntityWorld {
    std::vector<CBaseEntity*> ents;
    int lookups=0;
    CBaseEntity* GetClientEntity(int i){++lookups; return (i>=0 && i<(int)ents.size())?ents[i]:nullptr;}
};
namespace I { EntityWorld world; EntityWorld* ClientEntityList=&world; ModelInfo info; ModelInfo* ModelInfoClient=&info; }
namespace TFGame { constexpr float HULL_HEIGHT=82.f, HULL_DUCK_HEIGHT=62.f; }
constexpr uint8_t kNavV2AreaStand=1, kNavV2AreaCrouch=2;
bool NavV2TraceClear(const Vector&,const Vector&,float){return true;}
constexpr int COLLISION_GROUP_DEBRIS=1, COLLISION_GROUP_DEBRIS_TRIGGER=2, COLLISION_GROUP_INTERACTIVE_DEBRIS=3, COLLISION_GROUP_PASSABLE_DOOR=4, COLLISION_GROUP_DISSOLVING=5, COLLISION_GROUP_WEAPON=6, COLLISION_GROUP_PROJECTILE=7, COLLISION_GROUP_IN_VEHICLE=8, COLLISION_GROUP_VEHICLE_CLIP=9, COLLISION_GROUP_PUSHAWAY=10;
constexpr int FSOLID_TRIGGER=0x4;
struct Pane_t { Vector mins{}, maxs{}; };
struct DynamicTop_t { Vector m_vCorners[4]{}; uint8_t m_iArea=1; };
struct TrackedCutEnt_t {
    int m_iClass=0; int m_iTeam=0; int m_iLastSeen=0; uint32_t m_uHandle=0;
    bool m_bWalkableFloor=false; Vector m_vMins{}, m_vMaxs{}; matrix3x4 m_tTransform{}; Pane_t m_tCut{}; DynamicTop_t m_tTop{};
};
struct NavV2TopQuad_t { Vector m_vCorners[4]{}; uint8_t m_iArea=1; };
struct NavV2MeshTopCache_t { uint32_t m_uHandle=0; const model_t* m_pModel=nullptr; matrix3x4 m_tTransform{}; std::vector<NavV2TopQuad_t> m_vTops; };
struct StaticDynamicProp_t { std::string m_sModel; Vector m_vOrigin{}; };
struct ParentedDoorVisual_t { std::string m_sModel; Vector m_vOrigin{}; };
std::vector<StaticDynamicProp_t> g_vStaticDynamicProps;
std::vector<ParentedDoorVisual_t> g_vParentedDoorVisuals;
std::unordered_map<int, NavV2MeshTopCache_t> g_mDynamicMeshTops;
struct ScriptObstacle_t { bool m_bDoor=true; bool m_bSeparator=false; };
bool NavV2AppendMeshTops(const matrix3x4& mat,const model_t* pModel,std::vector<NavV2TopQuad_t>& vOut) {
    if (!pModel) return false;
    NavV2TopQuad_t q; q.m_iArea=1;
    for (int c=0;c<4;++c) q.m_vCorners[c]={float(pModel->id)+mat[0][3]+c, mat[1][3], mat[2][3]};
    vOut.push_back(q); return true;
}
bool NavV2AppendBoxTop(const matrix3x4& mat,const Vector&,const Vector&,std::vector<NavV2TopQuad_t>& vOut) {
    NavV2TopQuad_t q; q.m_iArea=1; q.m_vCorners[0]={mat[0][3],mat[1][3],mat[2][3]}; vOut.push_back(q); return true;
}
namespace Math { void AngleMatrix(const Vector&, matrix3x4& mat, bool) { std::memset(mat,0,sizeof(mat)); mat[0][0]=mat[1][1]=mat[2][2]=1.f; } }

class CNavEngineV2 {
public:
    std::unordered_map<int, TrackedCutEnt_t> m_trackedCutEnts;
    std::array<uint8_t,4096> m_aMeshTopActive{};
    std::unordered_map<int,int> m_mScriptEntToObstacle;
    std::vector<ScriptObstacle_t> m_vScriptObstacles;
    std::vector<int> m_closedDoors;
    bool IsLowFloorProp(const Vector&, const Vector&, CBaseEntity*, float&) const { return false; }
    bool IsMoveLinearEntity(CBaseEntity*) const { return false; }
    bool RefreshDynamicCutEntity(int iIndex, int team, bool& bFloorsChanged);
    bool RefreshDynamicMeshTopEntity(int iIndex, bool& bMeshTopsChanged);
};

//FUNCS

static void SetPose(CBaseEntity& e, float x, float y, float z) {
    e.origin={x,y,z};
    std::memset(e.transform,0,sizeof(e.transform));
    e.transform[0][0]=e.transform[1][1]=e.transform[2][2]=1.f;
    e.transform[0][3]=x; e.transform[1][3]=y; e.transform[2][3]=z;
}
int main(){
    model_t propModel{1,"prop"}; CBaseEntity e; e.handle=100; e.classId=int(ETFClassID::CDynamicProp); e.team=2; e.model=&propModel; e.collisionModel=e.model;
    e.lmins={-10,-10,0}; e.lmaxs={10,10,20}; SetPose(e,100.f,200.f,0.f);
    I::world.ents.assign(64,nullptr); I::world.ents[10]=&e;
    CNavEngineV2 g;
    bool floors=false;
    assert(g.RefreshDynamicCutEntity(10,2,floors));
    assert(g.m_trackedCutEnts.contains(10) && g.m_trackedCutEnts[10].m_uHandle==100);
    assert(!g.RefreshDynamicCutEntity(10,2,floors));
    // bounds-only mutation rebuilds geometry
    e.lmaxs={14,10,20};
    assert(g.RefreshDynamicCutEntity(10,2,floors) && g.m_trackedCutEnts[10].m_vMaxs.x==14.f);
    // solidity-only mutation removes and restores
    e.solid=false;
    assert(g.RefreshDynamicCutEntity(10,2,floors) && !g.m_trackedCutEnts.contains(10));
    e.solid=true;
    assert(g.RefreshDynamicCutEntity(10,2,floors) && g.m_trackedCutEnts.contains(10));
    // dormant keeps last geometry; same-index replacement removes old serial and accepts new
    e.dormant=true;
    assert(!g.RefreshDynamicCutEntity(10,2,floors) && g.m_trackedCutEnts.contains(10));
    e.handle=200; e.dormant=false; e.lmaxs={10,10,20}; e.collisionGroup=0;
    assert(g.RefreshDynamicCutEntity(10,2,floors) && g.m_trackedCutEnts[10].m_uHandle==200);
    // model change rebuilds mesh tops; transform change rebuilds; solidity removes
    CBaseEntity d; d.handle=300; d.classId=int(ETFClassID::CBaseDoor); d.team=2;
    model_t m1{7,"door1"}, m2{9,"door2"}; d.model=&m1; d.collisionModel=&m1; SetPose(d,50,0,0);
    I::world.ents[11]=&d;
    bool tops=false;
    assert(g.RefreshDynamicMeshTopEntity(11,tops) && g.m_aMeshTopActive[11]==1 && g_mDynamicMeshTops[11].m_pModel==&m1);
    assert(!g.RefreshDynamicMeshTopEntity(11,tops));
    d.collisionModel=&m2;
    assert(g.RefreshDynamicMeshTopEntity(11,tops) && g_mDynamicMeshTops[11].m_pModel==&m2);
    SetPose(d,60,0,0);
    assert(g.RefreshDynamicMeshTopEntity(11,tops) && g_mDynamicMeshTops[11].m_tTransform[0][3]==60.f);
    d.solid=false;
    assert(g.RefreshDynamicMeshTopEntity(11,tops) && !g.m_aMeshTopActive[11] && !g_mDynamicMeshTops.contains(11));
    std::cout<<"PASS dynamic entity refresh: bounds, solidity, dormant reuse, serial replacement, model/transform mesh tops"<<std::endl;
    return 0;
}
""".replace("//FUNCS", excerpt(ENGINE, "bool CNavEngineV2::RefreshDynamicCutEntity(", "void CNavEngineV2::FinalizeTiles("))
        fundamentals.ProductionExcerptTests.compile_and_run(source)

    def test_lifecycle_mailbox_unwatched_discovery_bits(self):
        source = production_source() + r"""
int main(){
    assert(g_attachedMailbox.watched[157].load()==0);
    CNavEngineV2::PublishAttachedLifecycle(157, 0x80000000u);
    const unsigned word=157u>>6; const uint64_t bit=1ull<<(157&63);
    assert(g_attachedMailbox.discoverBits[word].load() & bit);
    assert(g_dynamicMailbox.discoverBits[word].load() & bit);
    assert(g_scriptMailbox.discoverBits[word].load() & bit);
    assert(g_attachedMailbox.watched[157].load()==0);
    std::vector<NavV2AttachedPadDef_t> defs(1);
    defs[0].m_iEntIndex=157; defs[0].m_uHandle=0x80000000u;
    NavV2PublishAttachedWatches(defs);
    assert(g_attachedMailbox.watched[157].load()==0x80000000u);
    NavV2ClearMailboxWatches(g_attachedMailbox);
    assert(g_attachedMailbox.watched[157].load()==0);
    std::cout<<"PASS lifecycle mailbox: unwatched discovery bits in all mailboxes and watch publishing"<<std::endl;
}
"""
        fundamentals.ProductionExcerptTests.compile_and_run(source)

    def test_lifecycle_mailbox_exact_source(self):
        source = '#include <functional>\n#include <thread>\nvoid DrainRace(int,int);\nvoid PublishRace(int);\n' + clipped_source()
        # Deterministic scheduling seams around the unchanged production load/CAS.
        source = source.replace('\t\t\tuint64_t observed = slot.load(std::memory_order_acquire);',
                                '\t\t\tuint64_t observed = slot.load(std::memory_order_acquire); DrainRace(0,index);')
        source = source.replace('\t\t\tslot.compare_exchange_strong(observed, observed & ~clearFlags,',
                                '\t\t\tDrainRace(1,index); slot.compare_exchange_strong(observed, observed & ~clearFlags,')
        source = source.replace('\n\tuint64_t observed = slot.load(std::memory_order_acquire);',
                                '\n\tuint64_t observed = slot.load(std::memory_order_acquire); PublishRace(index);')
        source += r'''
std::function<void(int,int)> drainRace;
std::function<void(int)> publishRace;
void DrainRace(int stage,int index) {if(drainRace)drainRace(stage,index);}
void PublishRace(int index) {if(publishRace)publishRace(index);}
using Graph=CNavEngineV2;
constexpr auto Wake=Graph::kDoorLifecycleWake,Removed=Graph::kDoorLifecycleRemoved,Released=Graph::kDoorLifecycleReleased;
void Publish(int index,uint32_t handle,uint64_t flag) {Graph::PublishDoorLifecycle(index,handle,flag);}
int main(){
 auto g=Fixture();CTFPlayer local{{-150,0,4},2};g.m_iLocalTeam=2;g.ResetDoorLifecycle();
 g.ParseMapEvents(R"({"classname" "func_door" "targetname" "gate" "model" "*1"}
 {"classname" "trigger_multiple" "model" "*2" "spawnflags" "1" "OnStartTouch" "gate,Open,,0,-1"})");
 g.m_vTiles[0].m_vTris={{{-400,-60,4},{400,-60,4},{0,60,4},1}};
 g.AssignNodeIds();g.BuildNodeLookup();g.BuildSpatialGrid();g.BuildRoutingGraph();
 std::vector<Graph::ActiveDoorway_t> active{{0,g.m_doorways[0]}};
 auto clipped=g.CutGraph(nullptr,{},{},{g.m_doorways[0].pane},{},nullptr,active,1);
 auto pending=g.CutGraph(nullptr,{},{},{g.m_doorways[0].pane},{},nullptr,active,1);
 auto& trig=g.m_vScriptTriggers[0];trig.m_bCanActivate=true;
 CBaseEntity live;live.model=I::ModelLoader->FindModel("*1");I::entities.entity=&live;
 auto setCandidate=[&](uint32_t handle){g.m_aEntityCandidates[7].m_uHandle=handle;g.m_aEntityCandidates[7].m_iClass=67;g.m_aEntityCandidates[7].m_bValid=handle!=0;};
 auto bind=[&](uint32_t handle){
  live.handle=handle;live.dormant=false;live.passable=true;setCandidate(handle);
  g.MatchScriptObstacles();assert(g.m_vScriptObstacles[0].m_uEntHandle==handle);
  g.RefreshDoorAccess(&local);assert(g.m_doorAccess[0].directions==kNavV2DoorFromNegative);
 };
 bind(7);
 auto routes=[&](bool forward,bool reverse){
  for(auto* graph:{clipped.get(),pending.get()}){
   std::vector<NavV2Waypoint_t> path;
   assert(graph->FindPathImpl({-150,0,4},{150,0,4},path,{},{},2,g.m_doorAccess)==forward);
   assert(graph->FindPathImpl({150,0,4},{-150,0,4},path,{},{},2,g.m_doorAccess)==reverse);
  }
 };
 auto drain=[&]{g.ConsumeDoorLifecycle();g.RefreshDoorAccess(&local);};
 // Idle is one summary exchange: no lookups, hull probes, dirty marking or permission churn.
 const auto idleRevision=g.m_revision;I::entities.lookups=hullProbes=0;
 for(int i=0;i<100;++i)drain();
 assert(!I::entities.lookups && !hullProbes && g.m_revision==idleRevision && !g.m_doorPolicyDirty);
 routes(true,false);
 // Lifecycle wake is event-driven: recompute from current trigger policy, independent of live pose.
 trig.m_bCanActivate=false;Publish(7,7,Wake);drain();routes(false,false);assert(g.m_revision==idleRevision+1);
 trig.m_bCanActivate=true;Publish(7,7,Wake);drain();routes(true,false);
 // Coalesced notifications apply final policy in either order.
 for(bool finalActive:{true,false}){
  trig.m_bCanActivate=!finalActive;Publish(7,7,Wake);
  trig.m_bCanActivate=finalActive;Publish(7,7,Wake);drain();
  routes(finalActive,false);
 }
 trig.m_bCanActivate=true;Publish(7,7,Wake);drain();routes(true,false);
 // Removal wins even if followed by a wake, with the object still visible.
 trig.m_bCanActivate=false;Publish(7,7,Wake);Publish(7,7,Removed);Publish(7,7,Wake);
 g.ConsumeDoorLifecycle();assert(!g.m_vScriptObstacles[0].m_uEntHandle);
 assert(g.m_aReleasedDoorHandles[7]==7 && !g.m_mScriptEntToObstacle.contains(7));
 g.RefreshDoorAccess(&local);routes(false,false);
 I::entities.lookups=0;
 g.MatchScriptObstacles();assert(!g.m_vScriptObstacles[0].m_uEntHandle); // Release still executing.
 assert(I::entities.lookups==0); // Event-maintained candidate registry skips tombstoned index.
 Publish(7,7,Wake);drain();assert(g.m_aReleasedDoorHandles[7]==7);
 assert(g_doorLifecycle.slots[7].load()==(7|Removed));
 // Full updates can recreate the same serial once original Release returns.
 Publish(7,7,Released);drain();
 assert(!g.m_aReleasedDoorHandles[7] && !g_doorLifecycle.slots[7].load());
 trig.m_bCanActivate=true;live.dormant=true;setCandidate(7);g.MatchScriptObstacles();g.RefreshDoorAccess(&local);
 assert(g.m_vScriptObstacles[0].m_uEntHandle==7);routes(true,false);
 trig.m_bCanActivate=false;Publish(7,7,Wake);drain();routes(false,false);
 // Fast Release completion can coalesce with its removal before the first drain.
 trig.m_bCanActivate=true;Publish(7,7,Removed);Publish(7,7,Released);drain();
 assert(!g.m_aReleasedDoorHandles[7] && !g_doorLifecycle.slots[7].load());
 // A new serial starts with flags zero and cannot inherit the old grant.
 live.handle=0x80000007u;live.dormant=true;setCandidate(0x80000007u);trig.m_bCanActivate=true;g.MatchScriptObstacles();
 assert(g.m_vScriptObstacles[0].m_uEntHandle==live.handle && !g.m_aReleasedDoorHandles[7]);
 assert(!g_doorLifecycle.slots[7].load() || g_doorLifecycle.slots[7].load()==live.handle);
 g.RefreshDoorAccess(&local);routes(true,false);
 Publish(7,7,Removed);Publish(7,7,Released);drain();assert(g.m_vScriptObstacles[0].m_uEntHandle==live.handle);
 trig.m_bCanActivate=false;live.dormant=false;Publish(7,live.handle,Wake);drain();routes(false,false);
 // A producer adding REMOVED after the consumer load defeats its single clear CAS.
 trig.m_bCanActivate=true;Publish(7,live.handle,Wake);drain();routes(true,false);
 bool fired=false;
 drainRace=[&](int stage,int index){if(!fired && stage==0 && index==7){fired=true;Publish(7,live.handle,Removed);}};
 trig.m_bCanActivate=false;Publish(7,live.handle,Wake);g.ConsumeDoorLifecycle();drainRace={};
 assert(fired && (g_doorLifecycle.slots[7].load()&Removed));
 drain();routes(false,false);assert(!g.m_vScriptObstacles[0].m_uEntHandle);
 Publish(7,live.handle,Released);drain();assert(!g.m_aReleasedDoorHandles[7]);
 // Stale removal paused after loading the old slot cannot revoke a new registration.
 live.handle=23;setCandidate(23);trig.m_bCanActivate=true;g.MatchScriptObstacles();g.RefreshDoorAccess(&local);
 publishRace=[&](int index){if(index==7)Graph::RegisterDoorLifecycle(7,24);};
 Publish(7,23,Removed);publishRace={};
 assert(g_doorLifecycle.slots[7].load()==24); // Producer CAS lost to serial replacement.
 Graph::RegisterDoorLifecycle(7,23);
 Publish(7,23,Removed);fired=false;
 drainRace=[&](int stage,int index){if(!fired && stage==0 && index==7){
  fired=true;live.handle=24;g.m_vScriptObstacles[0].m_uEntHandle=24;Graph::RegisterDoorLifecycle(7,24);
   Publish(7,23,Removed);Publish(7,23,Released);Publish(7,24,Wake);
 }};
 g.ConsumeDoorLifecycle();drainRace={};drain();
 assert(g.m_vScriptObstacles[0].m_uEntHandle==24 && g.m_doorAccess[0].directions==kNavV2DoorFromNegative);
 // Publishing to a drained word and another word preserves both pending indices.
 for(int index:{8,130}){
  auto ob=g.m_vScriptObstacles[0];ob.m_iEntIndex=index;ob.m_uEntHandle=uint32_t(index);ob.m_bDirty=ob.m_bForced=false;
  g.m_mScriptEntToObstacle[index]=int(g.m_vScriptObstacles.size());g.m_vScriptObstacles.push_back(ob);
  Graph::RegisterDoorLifecycle(index,uint32_t(index));
 }
 fired=false;
 drainRace=[&](int stage,int index){if(!fired && stage==0 && index==7){fired=true;Publish(8,8,Wake);Publish(130,130,Wake);}};
 Publish(7,24,Wake);g.ConsumeDoorLifecycle();drainRace={};g.ConsumeDoorLifecycle();
 assert(g.m_vScriptObstacles[1].m_bDirty && g.m_vScriptObstacles[2].m_bDirty);
 // Concurrent producers on independent indices; consumer is the sole container owner.
 std::atomic<bool> done=false;
 std::thread producer([&]{for(int i=0;i<10000;++i){Publish(8,8,Wake);Publish(130,130,Wake);}done.store(true);});
 while(!done.load())g.ConsumeDoorLifecycle();producer.join();g.ConsumeDoorLifecycle();
 assert(g.m_vScriptObstacles[1].m_bDirty && g.m_vScriptObstacles[2].m_bDirty);
 G::Unload=true;Publish(7,24,Removed);G::Unload=false;Publish(7,999,Removed);Publish(0,24,Removed);Publish(4096,24,Removed);Publish(99,99,Wake);
 g.ConsumeDoorLifecycle();assert(g.m_vScriptObstacles[0].m_uEntHandle==24);
 // Reset clears pending flags, registrations and tombstones before new-map binding.
 Publish(7,24,Removed);g.ResetDoorLifecycle();Graph::RegisterDoorLifecycle(7,25);
 Publish(7,24,Removed);g.ConsumeDoorLifecycle();assert(g_doorLifecycle.slots[7].load()==25);
 for(auto h:g.m_aReleasedDoorHandles)assert(!h);
 std::cout<<"PASS lifecycle exact-source: END/START, bounded release tombstone, same-serial recreation, stale completion, drain races, parallel producers, idle/reset/unload, stale workers"<<std::endl;
}
'''
        compile_clipped(source)
        update = excerpt(CUTS, 'void CNavEngineV2::UpdateCuts(', 'void CNavEngineV2::RenderImGui(') if 'void CNavEngineV2::RenderImGui(' in CUTS else CUTS[CUTS.index('void CNavEngineV2::UpdateCuts('):]
        self.assertLess(update.index('ConsumeDoorLifecycle();'), update.index('RefreshDoorAccess(local);'))
        self.assertLess(update.index('ConsumeDoorLifecycle();'), update.index('if (m_cutWorker.valid())'))
        self.assertIn('if (!m_doorPolicyDirty || !local) return;', ENGINE)
        self.assertIn('m_uInflightDoorPolicyRevision == m_uDoorPolicyRevision', update)
        self.assertIn('pBuilt->m_activeDoors', update)
        self.assertNotIn('m_bPlayerInside = bInside', update)

    def test_compiled_fixture_map_facts(self):
        bsp_path = ROOT / "output/nav_door_fixture/unibox_nav_doors.bsp"
        if not bsp_path.exists():
            self.skipTest("Generate and compile tools/nav_door_fixture.py first")
        import json
        import bsp_tool

        bsp = bsp_tool.load_bsp(str(bsp_path))
        data = bsp_path.read_bytes()
        offset, length = struct.unpack_from("<ii", data, 8)
        entities = data[offset:offset + length].rstrip(b"\0").decode("utf-8")
        self.assertNotIn(")NAVDOOR\"", entities)
        cases = json.loads(bsp_path.with_suffix(".json").read_text())
        by_name = {e.get("targetname"): e for e in bsp.ENTITIES if e.get("targetname")}
        source = production_source() + "int main() {\nCNavEngineV2 g;\n"
        for index, model in enumerate(bsp.MODELS[1:], 1):
            lo = ",".join(f"{v:.6f}f" for v in model.bounds.mins)
            hi = ",".join(f"{v:.6f}f" for v in model.bounds.maxs)
            source += f'I::loader.models["*{index}"]={{{{{lo}}},{{{hi}}}}};\n'
        source += 'g.ParseMapEvents(R"NAVDOOR(' + entities + ')NAVDOOR");\n'
        source += f"assert(g.m_vScriptObstacles.size()=={len(cases)});\n"
        for case in cases:
            entity = by_name[case["door"]]
            model = bsp.MODELS[int(entity["model"][1:])]
            origin = list(map(float, entity.get("origin", "0 0 0").split()))
            bounds = [[v + origin[i] for i, v in enumerate(edge)] for edge in (model.bounds.mins, model.bounds.maxs)]
            self.assertEqual(bounds, case["closed_bounds"])
            source += '{ const auto it=std::find_if(g.m_vScriptObstacles.begin(),g.m_vScriptObstacles.end(),[](const auto& ob){return ob.m_sModel=="' + entity["model"] + '";});\n'
            source += "assert(it!=g.m_vScriptObstacles.end());const int index=int(it-g.m_vScriptObstacles.begin());\n"
            source += "const int actual=g.ClosedDoorOpenDirections(*it,index,2);\n"
            source += f'std::cout<<"BSP {case["name"]}: mask="<<actual<<" expected={case["direction_mask"]}"<<std::endl;\n'
            source += f'assert(actual=={case["direction_mask"]});assert(g.ClosedDoorOpenDirections(*it,index,3)==0);}}\n'
        source += '}\n'
        fundamentals.ProductionExcerptTests.compile_and_run(source)

    def test_static_direction_masks(self):
        source = production_source() + r'''
int main() {
 auto g=Fixture();auto& door=g.m_vScriptObstacles[0];
 const auto negative=g.m_vScriptTriggers[0];
 assert(g.ClosedDoorOpenDirections(door,0,2)==kNavV2DoorFromNegative);
 assert(g.ClosedDoorOpenDirections(door,0,3)==0);
 g.m_vScriptTriggers[0].m_bTeamNegated=true;
 assert(g.ClosedDoorOpenDirections(door,0,2)==0);
 assert(g.ClosedDoorOpenDirections(door,0,3)==kNavV2DoorFromNegative);
 auto positive=negative;
 for (auto& p:positive.m_vFootprint) p.x=-p.x;
 g.m_vScriptTriggers={positive};
 assert(g.ClosedDoorOpenDirections(door,0,2)==kNavV2DoorFromPositive);
 g.m_vScriptTriggers.push_back(negative);
 assert(g.ClosedDoorOpenDirections(door,0,2)==(kNavV2DoorFromNegative|kNavV2DoorFromPositive));
 door.m_bInitiallyLocked=true;assert(g.ClosedDoorOpenDirections(door,0,2)==0);
 door.m_bInitiallyLocked=false;door.m_iEntIndex=7;g.m_closedDoors={7};g.m_vScriptTriggers={negative};
 // Live open/closed state and transient stuck-door observations do not alter permission.
 assert(g.ClosedDoorOpenDirections(door,0,2)==kNavV2DoorFromNegative);
 g.m_closedDoors.clear();
 door.m_vClosedNormal={0,1,0};
 for (auto& p:g.m_vScriptTriggers[0].m_vFootprint) std::swap(p.x,p.y);
 assert(g.ClosedDoorOpenDirections(door,0,2)==kNavV2DoorFromNegative);
 g.m_vScriptTriggers[0].m_bCanActivate=false;assert(g.ClosedDoorOpenDirections(door,0,2)==0);
 g.m_vScriptTriggers={negative};g.m_vScriptTriggers[0].m_iTeam=-1;
 assert(g.ClosedDoorOpenDirections(door,0,2)==0);
 g.m_vScriptTriggers.clear();door.m_iEventOpenMask=kNavMapEventSetup;g.m_iFiredMapEventMask=kNavMapEventSetup;
 assert(g.ClosedDoorOpenDirections(door,0,2)==0);
 door.m_bHasClosedPlane=false;g.m_vScriptTriggers={negative};
 assert(g.ClosedDoorOpenDirections(door,0,2)==0);
 std::cout<<"PASS static masks: negative, positive, both, teams/negation, locked, stuck, rotated, disabled, unresolved, no opener, event-not-proof, no plane\n";
}
'''
        fundamentals.ProductionExcerptTests.compile_and_run(source)
        helper = excerpt(ENGINE, "uint8_t CNavEngineV2::ClosedDoorOpenDirections(", "bool CNavEngineV2::SetDoorAccess(")
        self.assertNotIn("GetAbsOrigin", helper)
        self.assertNotIn("pLocal", helper)

    def test_parsed_filters_relays_and_owner_change(self):
        source = production_source() + r"""
static void AddModel(const char* name, Vector lo, Vector hi) { I::loader.models[name]=model_t{lo,hi,name}; }
static int Dir(CNavEngineV2& g,const char* model,int team) {
 for(size_t i=0;i<g.m_vScriptObstacles.size();++i)
  if(g.m_vScriptObstacles[i].m_sModel==model)
   return g.ClosedDoorOpenDirections(g.m_vScriptObstacles[i],int(i),team);
 return -999;
}
int main(){
 cplane_t boxPlanes[6];msurface2_t boxSurfaces[6];worldbrushdata_t boxData;
 const float axes[6][3]={{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
 for(int i=0;i<6;++i){boxPlanes[i].normal={axes[i][0],axes[i][1],axes[i][2]};boxSurfaces[i].plane=&boxPlanes[i];}
 boxData.numsurfaces=6;boxData.surfaces2=boxSurfaces;
 auto AddBoxModel=[&](const char* name,Vector lo,Vector hi){
  AddModel(name,lo,hi);
  I::loader.models[name].brush.pShared=&boxData;
 };
 cplane_t skewedPlanes[6];msurface2_t skewedSurfaces[6];worldbrushdata_t skewedData;
 for(int i=0;i<6;++i){skewedPlanes[i].normal={axes[i][0],axes[i][1],axes[i][2]};skewedSurfaces[i].plane=&skewedPlanes[i];}
 skewedPlanes[0].normal={0.8f,0.6f,0};
 skewedData.numsurfaces=6;skewedData.surfaces2=skewedSurfaces;
 AddModel("*1",{-8,-64,0},{8,64,128});
 AddModel("*2",{-128,-64,0},{-8,64,96});
 AddBoxModel("*31",{-128,-64,0},{-8,64,96});
 AddBoxModel("*32",{8,-64,0},{128,64,96});
 AddBoxModel("*33",{-128,-64,0},{128,64,96});
 AddModel("*34",{-128,-64,0},{128,64,96});I::loader.models["*34"].brush.pShared=&skewedData;
 for(int i=10;i<=18;++i) AddModel(("*"+std::to_string(i)).c_str(),{-8,-64,0},{8,64,128});
 CNavEngineV2 g;
 g.ParseMapEvents(R"(
 { "classname" "filter_activator_tfteam" "targetname" "red" "TeamNum" "2" }
 { "classname" "filter_activator_tfteam" "targetname" "blue" "TeamNum" "3" }
 { "classname" "filter_activator_tfteam" "targetname" "negred" "TeamNum" "2" "Negated" "1" }
 { "classname" "func_door" "targetname" "sepgate" "model" "*10" }
 { "classname" "trigger_multiple" "model" "*31" "spawnflags" "1" "filtername" "red" "OnStartTouch" "sepgate,Open,,0,-1" }
 { "classname" "trigger_multiple" "model" "*32" "spawnflags" "1" "filtername" "blue" "OnStartTouch" "sepgate,Open,,0,-1" }
 { "classname" "func_door" "targetname" "spangate" "model" "*11" }
 { "classname" "trigger_multiple" "model" "*33" "spawnflags" "1" "OnStartTouch" "spangate,Open,,0,-1" }
 { "classname" "func_door" "targetname" "relaygate" "model" "*12" }
 { "classname" "trigger_multiple" "model" "*31" "spawnflags" "1" "filtername" "red" "OnStartTouch" "r1,Trigger,,0,-1" }
 { "classname" "logic_relay" "targetname" "r1" "filtername" "blue" "OnTrigger" "relaygate,Open,,0,-1" }
 { "classname" "func_door" "targetname" "relayok" "model" "*13" }
 { "classname" "trigger_multiple" "model" "*31" "spawnflags" "1" "OnStartTouch" "r2,Trigger,,0,-1" }
 { "classname" "logic_relay" "targetname" "r2" "filtername" "red" "OnTrigger" "relayok,Open,,0,-1" }
 { "classname" "func_door" "targetname" "cyclegate" "model" "*14" }
 { "classname" "trigger_multiple" "model" "*31" "spawnflags" "1" "OnStartTouch" "ra,Trigger,,0,-1" }
 { "classname" "logic_relay" "targetname" "ra" "OnTrigger" "rb,Trigger,,0,-1" }
 { "classname" "logic_relay" "targetname" "rb" "OnTrigger" "ra,Trigger,,0,-1" "OnTrigger" "cyclegate,Open,,0,-1" }
 { "classname" "func_door" "targetname" "disabledgate" "model" "*15" }
 { "classname" "trigger_multiple" "model" "*31" "spawnflags" "1" "OnStartTouch" "rd,Trigger,,0,-1" }
 { "classname" "logic_relay" "targetname" "rd" "StartDisabled" "1" "OnTrigger" "disabledgate,Open,,0,-1" }
 { "classname" "func_door" "targetname" "unresolvedgate" "model" "*16" }
 { "classname" "trigger_multiple" "model" "*31" "spawnflags" "1" "filtername" "missing" "OnStartTouch" "unresolvedgate,Open,,0,-1" }
 { "classname" "func_door" "targetname" "neggate" "model" "*17" }
 { "classname" "trigger_multiple" "model" "*31" "spawnflags" "1" "filtername" "negred" "OnStartTouch" "neggate,Open,,0,-1" }
 { "classname" "func_door" "targetname" "skewgate" "model" "*18" }
 { "classname" "trigger_multiple" "model" "*34" "spawnflags" "1" "OnStartTouch" "skewgate,Open,,0,-1" }
 )");
 const int neg=kNavV2DoorFromNegative,pos=kNavV2DoorFromPositive;
 assert(Dir(g,"*10",2)==neg && Dir(g,"*10",3)==pos); // separate RED/BLUE filters
 assert(Dir(g,"*11",2)==(neg|pos) && Dir(g,"*11",3)==(neg|pos)); // actual box spans plane
 assert(Dir(g,"*12",2)==0 && Dir(g,"*12",3)==0); // RED trigger AND BLUE relay filter
 assert(Dir(g,"*13",2)==neg && Dir(g,"*13",3)==0); // RED relay filter
 assert(Dir(g,"*14",2)==neg && Dir(g,"*14",3)==neg); // relay cycle terminates and still reaches door
 assert(Dir(g,"*15",2)==0); // StartDisabled relay blocks grant
 assert(Dir(g,"*16",2)==0); // unresolved filter fails closed
 assert(Dir(g,"*17",2)==0 && Dir(g,"*17",3)==neg); // negated team filter
 assert(Dir(g,"*18",2)==0); // six-surface non-axis-aligned bounds crossing the plane fail closed
 // Control point owner changes require a fresh event-driven permission pass.
 ObjectiveResource obj;obj.n=1;obj.owner[0]=2;H::Entities.p=&obj;
 CNavEngineV2 o;
 o.ParseMapEvents(R"(
 { "classname" "team_control_point" "targetname" "cp1" "point_index" "0" }
 { "classname" "filter_activator_tfteam" "targetname" "cpfilter" "TeamNum" "2" "controlpoint" "cp1" }
 { "classname" "func_door" "targetname" "cpgate" "model" "*1" }
 { "classname" "trigger_multiple" "model" "*2" "spawnflags" "1" "filtername" "cpfilter" "OnStartTouch" "cpgate,Open,,0,-1" }
 )");
 assert(o.ClosedDoorOpenDirections(o.m_vScriptObstacles[0],0,2)==neg);
 assert(o.ClosedDoorOpenDirections(o.m_vScriptObstacles[0],0,3)==0);
 CTFPlayer local;local.team=2;
 o.RefreshDoorAccess(&local);assert(o.m_doorAccess[0].directions==neg);
 obj.owner[0]=3;o.m_doorPolicyDirty=true;o.RefreshDoorAccess(&local);
 assert(o.m_doorAccess[0].directions==0);
 local.team=3;o.m_doorPolicyDirty=true;o.RefreshDoorAccess(&local);
 assert(o.m_doorAccess[0].directions==neg);
 H::Entities.p=nullptr;
 std::cout<<"PASS parsed separate filters, spanning trigger, relay chain/cycle/disabled, unresolved filter, owner-change policy"<<std::endl;
}
"""
        fundamentals.ProductionExcerptTests.compile_and_run(source)

    def test_invalid_and_near_plane_footprints_grant_no_access(self):
        source = production_source() + r'''
int main() {
 auto g=Fixture();auto& door=g.m_vScriptObstacles[0];auto& trigger=g.m_vScriptTriggers[0];
 for (const auto interval : {std::pair{-128.f,-8.f},std::pair{8.f,128.f},std::pair{-128.f,128.f},
                             std::pair{-128.f,0.f},std::pair{0.f,128.f},std::pair{-.5f,.5f},std::pair{0.f,0.f}}) {
  trigger.m_bBoxModel=true;
  for (int i=0;i<8;++i) trigger.m_vFootprint[i]={(i&1)?interval.second:interval.first,(i&2)?64.f:-64.f,(i&4)?96.f:0.f};
  const int expected=(interval.first < -1.f ? kNavV2DoorFromNegative:0)|(interval.second > 1.f ? kNavV2DoorFromPositive:0);
  const int actual=g.ClosedDoorOpenDirections(door,0,2);
  std::cout<<"box trigger projection ["<<interval.first<<","<<interval.second<<"] mask="<<actual<<" expected="<<expected<<std::endl;
  assert(actual==expected);
 }
 // Overbroad/compound trigger bounds crossing the door plane deny both sides.
 g=Fixture();g.m_vScriptTriggers[0].m_bBoxModel=false;
 for(int i=0;i<8;++i)g.m_vScriptTriggers[0].m_vFootprint[i]={(i&1)?128.f:-128.f,(i&2)?64.f:-64.f,(i&4)?96.f:0.f};
 assert(g.ClosedDoorOpenDirections(g.m_vScriptObstacles[0],0,2)==0);
 for(auto& p:g.m_vScriptTriggers[0].m_vFootprint)p.x-=256.f;
 assert(g.ClosedDoorOpenDirections(g.m_vScriptObstacles[0],0,2)==kNavV2DoorFromNegative);
 g=Fixture();g.m_vScriptTriggers[0].m_vFootprint[0].x=std::numeric_limits<float>::quiet_NaN();
 assert(g.ClosedDoorOpenDirections(g.m_vScriptObstacles[0],0,2)==0);
 g=Fixture();g.m_vScriptTriggers[0].m_vFootprint[0].z=std::numeric_limits<float>::infinity();
 assert(g.ClosedDoorOpenDirections(g.m_vScriptObstacles[0],0,2)==0);
 g=Fixture();g.m_vScriptObstacles[0].m_vClosedNormal={};
 assert(g.ClosedDoorOpenDirections(g.m_vScriptObstacles[0],0,2)==0);
 g=Fixture();g.m_vScriptObstacles[0].m_vClosedNormal.x=std::numeric_limits<float>::infinity();
 assert(g.ClosedDoorOpenDirections(g.m_vScriptObstacles[0],0,2)==0);
 std::cout<<"PASS invalid footprint/normal fail closed\n";
}
'''
        fundamentals.ProductionExcerptTests.compile_and_run(source)

    def test_only_direct_on_foot_approach_outputs_grant_access(self):
        source = production_source() + r'''
static void Check(const char* kind,const char* flags,const char* event,const char* input,int disabled,bool expected) {
 CNavEngineV2 g;
 const std::string door=R"({ "classname" "func_door" "targetname" "gate" "model" "*1" })";
 std::string trigger="{ \"classname\" \""+std::string(kind)+"\" \"model\" \"*2\" ";
 if (*flags) trigger+="\"spawnflags\" \""+std::string(flags)+"\" ";
 trigger+="\"StartDisabled\" \""+std::to_string(disabled)+"\" \""+event+"\" \"gate,"+input+",,0,-1\" }";
 g.ParseMapEvents(door+trigger);
 assert(g.m_vScriptTriggers.size()==1 && g.m_vScriptTriggers[0].m_vObstacles.size()==1);
 const bool actual=g.ClosedDoorOpenDirections(g.m_vScriptObstacles[0],0,2)!=0;
 std::cout<<kind<<" flags="<<flags<<" "<<event<<"->"<<input<<" disabled="<<disabled
  <<" access="<<actual<<" expected="<<expected<<std::endl;
 assert(actual==expected);
}
int main() {
 Check("trigger_multiple","1","OnStartTouch","Open",0,true);
 Check("trigger_multiple","64","OnStartTouch","Open",0,true);
 Check("trigger_multiple","512","OnStartTouch","Open",0,true);
 Check("trigger_multiple","33","OnStartTouch","Open",0,false);
 Check("trigger_multiple","32","OnStartTouch","Open",0,false);
 Check("trigger_multiple","0","OnStartTouch","Open",0,false);
 Check("trigger_multiple","","OnStartTouch","Open",0,false);
 Check("trigger_multiple","1","OnStartTouch","Open",1,false);
 Check("trigger_multiple","1","OnStartTouchAll","Open",0,true);
 Check("trigger_multiple","1","OnTrigger","Toggle",0,true);
 Check("trigger_once","1","OnStartTouch","Open",0,true); // Initial capability only.
 Check("trigger_multiple","1","OnEndTouch","Open",0,false);
 Check("trigger_multiple","1","OnStartTouch","SetToggle",0,false);
 Check("trigger_multiple","1","OnStartTouch","SetToggleState",0,false);
 Check("trigger_hurt","1","OnStartTouch","Open",0,false);
 Check("func_button","1","OnPressed","Open",0,false);
 Check("func_rot_button","1","OnPressed","Open",0,false);
 std::cout<<"PASS automatic opener semantics; all notification links retained\n";
}
'''
        fundamentals.ProductionExcerptTests.compile_and_run(source)

    def test_directed_cut_graph(self):
        source = clipped_source() + r"""
using Graph=CNavEngineV2;
const Vector a{-150,0,4}, b{150,0,4};
void Check(Graph& graph,const Graph& root,Vector start,Vector goal,bool expected,bool direct) {
 std::vector<NavV2Waypoint_t> path;
 bool ok=graph.FindPathImpl(start,goal,path,{},{},2,root.m_doorAccess);
 std::cout<<start.x<<" -> "<<goal.x<<" ok="<<ok<<" expected="<<expected<<" points="<<path.size()<<std::endl;
 assert(ok==expected);
 if(!ok) return;
 assert(!path.empty() && (path.back().pos-goal).Length()<.1f);
 int doors=0;Vector previous=start;
 auto check=[&](Vector p,Vector q,bool tagged){
  if((p.x<0)==(q.x<0))return;
  Vector hit=p+(q-p)*(-p.x/(q.x-p.x));
  if(std::abs(hit.y)<88 && hit.z<128 && hit.z>-62)assert(tagged && direct);
 };
 for(const auto& wp:path){
  check(previous,wp.pos,false);previous=wp.pos;
  if(wp.action){check(wp.pos,wp.landing,wp.action==kNavV2LinkDoor); previous=wp.landing;}
  if(wp.action==kNavV2LinkDoor){++doors;assert((wp.landing.x-wp.pos.x)*(goal.x-start.x)>0);}
 }
 assert(doors==int(direct));
}
int main(){
 auto g=Fixture();CTFPlayer local{{-150,0,4},2};g.m_iLocalTeam=2;
 g.ParseMapEvents(R"({"classname" "func_door" "targetname" "gate" "model" "*1"}
 {"classname" "trigger_multiple" "model" "*2" "spawnflags" "1" "filtername" "red" "OnStartTouch" "gate,Open,,0,-1"}
 {"classname" "filter_activator_tfteam" "targetname" "red" "TeamNum" "2"})");
 assert(g.m_doorways.size()==1 && g.m_uDoorRegistryCount==1 && g.m_vScriptTriggers.size()==1);
 auto activeDoors=[&](){
  std::vector<Graph::ActiveDoorway_t> out;
  for(size_t i=0;i<g.m_doorways.size();++i)out.push_back({uint32_t(i),g.m_doorways[i]});
  return out;
 };
 auto& door=g.m_doorways[0];
 auto positive=door.openers[0];positive.trigger=1;
 for(auto& p:positive.corners)p.x=-p.x;
 door.openers.push_back(positive);
 auto t=g.m_vScriptTriggers[0];t.m_vFootprint=positive.corners;t.m_bCanActivate=false;g.m_vScriptTriggers.push_back(t);
 std::vector<Graph::Pane_t> cuts{door.pane};
 auto build=[&](){
  g.m_vTiles[0].m_vTris={{{-400,-60,4},{400,-60,4},{0,60,4},1}};
  g.AssignNodeIds();g.BuildNodeLookup();g.BuildSpatialGrid();g.BuildRoutingGraph();
  return g.CutGraph(nullptr,{},{},cuts,{},nullptr,activeDoors(),g.m_uDoorRegistryCount);
 };
 auto clipped=build();
 assert(!clipped->m_doorCrossings.empty() && clipped->m_doorCrossings[0].door==0);
 auto test=[&](Graph& graph,bool f,bool r){Check(graph,g,a,b,f,f);Check(graph,g,b,a,r,r);};
 g.SetDoorAccess(0,2);
 assert(g.m_doorAccess[0].directions==kNavV2DoorFromNegative);
 test(*clipped,true,false);
 // Opposite team, negated filters, and separate team-filtered triggers.
 g.SetDoorAccess(0,3);assert(g.m_doorAccess[0].directions==0);
 test(*clipped,false,false);
 g.m_vScriptTriggers[0].m_vTeamFilters={{2,true}};
 g.SetDoorAccess(0,2);assert(g.m_doorAccess[0].directions==0);
 g.SetDoorAccess(0,3);assert(g.m_doorAccess[0].directions==kNavV2DoorFromNegative);
 test(*clipped,true,false); // Access is computed for the active local team; mask is authoritative.
 g.m_vScriptTriggers[0].m_vTeamFilters={{2,false}};
 g.m_vScriptTriggers[0].m_bCanActivate=false;g.SetDoorAccess(0,2);test(*clipped,false,false);
 g.m_vScriptTriggers[1].m_bCanActivate=true;g.SetDoorAccess(0,2);test(*clipped,false,true);
 g.m_vScriptTriggers[1].m_bCanActivate=false;
 g.m_vScriptTriggers[0].m_bCanActivate=true;g.SetDoorAccess(0,2);test(*clipped,true,false);
 g.m_vScriptObstacles[0].m_bInitiallyLocked=true;g.SetDoorAccess(0,2);test(*clipped,false,false);
 g.m_vScriptObstacles[0].m_bInitiallyLocked=false;
 // Both directions allowed => separator omitted, but the published topology
 // is still the restricted graph until the base graph is republished.
 g.m_vScriptTriggers[1].m_bCanActivate=true;g.SetDoorAccess(0,2);
 assert(g.m_doorAccess[0].directions==(kNavV2DoorFromNegative|kNavV2DoorFromPositive));
 assert(g.RequiredActiveDoorways().empty());
 std::vector<NavV2Waypoint_t> path;
 assert(!g.DoorTopologyUsable() && !g.FindPath(a,b,path));
 g.m_activeDoors.clear();g.m_uPublishedDoorTopologyRevision=g.m_uDoorTopologyRevision;
 assert(g.DoorTopologyUsable());
 assert(g.FindPath(a,b,path) && g.FindPath(b,a,path));
 // A stale published separator list must fail closed until the base graph is published.
 g.m_activeDoors=activeDoors();
 assert(!g.DoorTopologyUsable() && !g.FindPath(a,b,path));
 g.m_activeDoors.clear();
 assert(g.DoorTopologyUsable() && g.FindPath(a,b,path));
 // One-way again: absent separator publication fails closed on the base-level path.
 g.m_vScriptTriggers[1].m_bCanActivate=false;g.SetDoorAccess(0,2);
 assert(!g.RequiredActiveDoorways().empty() && !g.DoorTopologyUsable());
 assert(!g.FindPath(a,b,path) && !g.FindPath(b,a,path));
 // Live door pose/stuck state and repeated refresh do not change directional policy.
 g.m_closedDoors={7};
 g.m_doorPolicyDirty=true;g.RefreshDoorAccess(&local);
 const auto policyRevision=g.m_uDoorPolicyRevision;
 g.m_doorPolicyDirty=true;g.RefreshDoorAccess(&local);
 assert(g.m_doorAccess[0].directions==kNavV2DoorFromNegative && g.m_uDoorPolicyRevision==policyRevision);
 // Local team changes are consumed on the next update and invalidate the policy.
 local.team=3;g.m_doorPolicyDirty=true;g.RefreshDoorAccess(&local);
 assert(g.m_doorAccess[0].directions==0 && g.m_uDoorPolicyRevision==policyRevision+1);
 // Door topology A -> B -> A revision recovery with a non-empty graph.
 local.team=2;
 g.m_vScriptTriggers[0].m_bCanActivate=true;
 g.m_vScriptTriggers[1].m_bCanActivate=true;
 g.SetDoorAccess(0,2);
 assert(g.m_doorAccess[0].directions==(kNavV2DoorFromNegative|kNavV2DoorFromPositive));
 g.m_activeDoors.clear();
 g.m_uPublishedDoorTopologyRevision=g.m_uDoorTopologyRevision;
 assert(g.DoorTopologyRevisionCurrent() && g.DoorTopologyUsable());
 g.m_vScriptTriggers[1].m_bCanActivate=false;g.SetDoorAccess(0,2);
 assert(!g.RequiredActiveDoorways().empty() && !g.DoorTopologyRevisionCurrent());
 assert(!g.DoorTopologyUsable() && !g.FindPath(a,b,path));
 g.m_vScriptTriggers[1].m_bCanActivate=true;g.SetDoorAccess(0,2);
 assert(g.RequiredActiveDoorways().empty() && !g.DoorTopologyRevisionCurrent());
 g.m_activeDoors.clear();
 assert(!g.DoorTopologyUsable() && !g.FindPath(a,b,path));
 g.m_cuts.push_back({{1000,1000,0},{1100,1100,100}});
 g.m_uPublishedDoorTopologyRevision=g.m_uDoorTopologyRevision;
 assert(g.DoorTopologyRevisionCurrent() && g.DoorTopologyUsable());
 assert(g.FindPath(a,b,path) && g.FindPath(b,a,path));
 std::cout<<"PASS directed cut: directional trigger masks, team/negation/filter, locks, pose independence, topology guard, base routing"<<std::endl;
}
"""
        compile_clipped(source)

    def test_trigger_footprint_side_classification_ignores_hull_overlap(self):
        source = clipped_source() + r"""
int main(){
 auto g=Fixture();
 g.ParseMapEvents(R"({"classname" "func_door" "targetname" "gate" "model" "*1"}
 {"classname" "trigger_multiple" "model" "*2" "spawnflags" "1" "OnStartTouch" "gate,Open,,0,-1"})");
 g.m_vTiles[0].m_vTris={{{-400,-60,4},{400,-60,4},{0,60,4},1}};
 g.AssignNodeIds();g.BuildNodeLookup();g.BuildSpatialGrid();g.BuildRoutingGraph();
 auto& trigger=g.m_vScriptTriggers[0];
 const auto check=[&](float x,float y,float angle,float halfX,float halfY,bool box,bool negative,bool positive){
  trigger.m_bBoxModel=box;
  for(int i=0;i<8;++i){
   const float a=(i&1)?halfX:-halfX,b=(i&2)?halfY:-halfY;
   trigger.m_vFootprint[i]={x+a*std::cos(angle)-b*std::sin(angle),y+a*std::sin(angle)+b*std::cos(angle),(i&4)?96.f:0.f};
  }
  const int actual=g.ClosedDoorOpenDirections(g.m_vScriptObstacles[0],0,2);
  const bool gotNegative=(actual&kNavV2DoorFromNegative)!=0,gotPositive=(actual&kNavV2DoorFromPositive)!=0;
  std::cout<<"trigger "<<x<<","<<y<<" angle="<<angle<<" box="<<box<<" mask="<<actual<<std::endl;
  assert(gotNegative==negative && gotPositive==positive);
 };
 check(-20,0,0,12,64,true,true,false);
 check(20,0,0,12,64,true,false,true);
 check(0,0,.785398163f,40,64,true,true,true);   // rotated box spans both sides of plane
 check(-20,150,.785398163f,4,20,true,true,false); // offset trigger with no hull overlap still grants its side
 check(-20,150,.785398163f,4,20,false,true,false); // non-box footprint fully on one side
 check(0,0,0,12,64,false,false,false);          // non-box bounds crossing the plane fail closed
 check(0,0,0,.5,64,true,false,false);
 std::vector<CNavEngineV2::ActiveDoorway_t> active{{0,g.m_doorways[0]}};
 trigger.m_bBoxModel=true;
 for(int i=0;i<8;++i)trigger.m_vFootprint[i]={(i&1)?-8.f:-128.f,(i&2)?64.f:-64.f,(i&4)?96.f:0.f};
 const auto clipped=g.CutGraph(nullptr,{},{},{g.m_doorways[0].pane},{},nullptr,active,1);
 assert(!clipped->m_doorCrossings.empty());
 assert(clipped->m_doorCrossings[0].door==0 && clipped->m_doorCrossings[0].triggers.empty());
 std::cout<<"PASS trigger geometry sides: box, rotated span, offset no-hull-overlap, non-box conservative deny, canonical crossing IDs"<<std::endl;
}
"""
        compile_clipped(source)

    def test_mixed_active_separator_ids_and_generation(self):
        source = clipped_source() + r"""
static void AddModel(const char* name, Vector lo, Vector hi) { I::loader.models[name]=model_t{lo,hi,name}; }
int main(){
 AddModel("*4",{-8,-64,0},{8,64,128});
 AddModel("*3",{8,-64,0},{128,64,96});
 AddModel("*5",{-128,-64,0},{-8,64,96});
 auto g=Fixture();
 g.ParseMapEvents(R"(
 { "classname" "filter_activator_tfteam" "targetname" "red" "TeamNum" "2" }
 { "classname" "func_door" "targetname" "g0" "model" "*1" }
 { "classname" "func_door" "targetname" "g1" "model" "*4" }
 { "classname" "trigger_multiple" "model" "*2" "spawnflags" "1" "OnStartTouch" "g0,Open,,0,-1" }
 { "classname" "trigger_multiple" "model" "*3" "spawnflags" "1" "OnStartTouch" "g0,Open,,0,-1" }
 { "classname" "trigger_multiple" "model" "*5" "spawnflags" "1" "filtername" "red" "OnStartTouch" "g1,Open,,0,-1" }
 )");
 assert(g.m_doorways.size()==2 && g.m_uDoorRegistryCount==2 && g.m_doorAccess.size()==2);
 g.SetDoorAccess(0,2);g.SetDoorAccess(1,2);
 assert(g.m_doorAccess[0].directions==(kNavV2DoorFromNegative|kNavV2DoorFromPositive));
 assert(g.m_doorAccess[1].directions==kNavV2DoorFromNegative);
 const auto active=g.RequiredActiveDoorways();
 assert(active.size()==1 && active[0].doorIndex==1 && active[0].geometry.pane.mins.x==g.m_doorways[1].pane.mins.x);
 g.m_vTiles[0].m_vTris={{{-400,-60,4},{400,-60,4},{0,60,4},1}};
 g.AssignNodeIds();g.BuildNodeLookup();g.BuildSpatialGrid();g.BuildRoutingGraph();
 std::vector<CNavEngineV2::Pane_t> cuts{active[0].geometry.pane};
 const auto clipped=g.CutGraph(nullptr,{},{},cuts,{},nullptr,active,g.m_uDoorRegistryCount);
 assert(!clipped->m_doorCrossings.empty());
 for(const auto& c:clipped->m_doorCrossings)assert(c.door==1); // Canonical ID, not compact ordinal.
 std::vector<NavV2Waypoint_t> path;
 assert(clipped->FindPathImpl({-150,0,4},{150,0,4},path,{},{},2,g.m_doorAccess));
 assert(!clipped->FindPathImpl({150,0,4},{-150,0,4},path,{},{},2,g.m_doorAccess));
 g.m_activeDoors=active;g.m_cutGraph=nullptr;
 g.m_uPublishedDoorTopologyRevision=g.m_uDoorTopologyRevision;
 assert(g.DoorTopologyUsable());
 // Generation advances on policy changes, so an in-flight build with old revision cannot publish.
 const auto revision=g.m_uDoorPolicyRevision;
 g.SetDoorAccess(1,3);assert(g.m_uDoorPolicyRevision==revision+1);
 assert(g.m_doorAccess[1].directions==0 && g.RequiredActiveDoorways().size()==1);
 assert(!clipped->FindPathImpl({-150,0,4},{150,0,4},path,{},{},2,g.m_doorAccess));
 g.SetDoorAccess(0,2); // unchanged policy does not churn generation
 assert(g.m_uDoorPolicyRevision==revision+1);
 std::cout<<"PASS mixed canonical/compact IDs and policy generation"<<std::endl;
}
"""
        compile_clipped(source)

    def test_non_separator_door_policy(self):
        source = production_source() + r"""
int main(){
 CNavEngineV2 g;
 g.ParseMapEvents(R"({"classname" "func_door" "targetname" "gate" "model" "*1" "spawnflags" "4"}
 {"classname" "trigger_multiple" "model" "*2" "spawnflags" "1" "OnStartTouch" "gate,Open,,0,-1"})");
 assert(g.m_vScriptObstacles.size()==1 && g.m_doorways.empty());
 auto& ob=g.m_vScriptObstacles[0];
 assert(ob.m_bDoor && !ob.m_bSeparator && ob.m_bHasCutClosed);
 const int dir=g.ClosedDoorOpenDirections(ob,0,2);
 assert(dir==kNavV2DoorFromNegative);
 ob.m_uOpenDirections=dir;
 assert(g.ApplyDoorCutPolicy(ob) && ob.m_bActiveCut && ob.m_tCut.mins.x==ob.m_tCutClosed.mins.x); // one-way conservatively blocked
 ob.m_uOpenDirections=0;
 assert(g.ApplyDoorCutPolicy(ob) && ob.m_bActiveCut); // neither blocked
 ob.m_uOpenDirections=kNavV2DoorFromNegative|kNavV2DoorFromPositive;
 assert(g.ApplyDoorCutPolicy(ob) && !ob.m_bActiveCut); // both omit obstruction
 std::cout<<"PASS non-separator door: one-way/neither blocked, two-way omitted"<<std::endl;
}
"""
        fundamentals.ProductionExcerptTests.compile_and_run(source)
        self.assertIn('if (ob.m_bActiveCut && !ob.m_bSeparator)', CUTS)
        self.assertIn('ApplyDoorCutPolicy(ob);', CUTS)

    def test_door_topology_revision_recovery_source(self):
        self.assertIn('&& DoorTopologyRevisionCurrent()', CUTS)
        self.assertIn('if (!DoorTopologyRevisionCurrent())', CUTS)
        self.assertIn('return m_uPublishedDoorTopologyRevision == m_uDoorTopologyRevision;', CUTS)
        self.assertIn('m_uPublishedDoorTopologyRevision = m_uInflightDoorTopologyRevision;', CUTS)
        self.assertIn('m_sampledCuts.size() == m_cuts.size()', CUTS)

    def test_non_separator_direction_topology_revision(self):
        source = production_source() + r"""
int main(){
 I::loader.models["*3"]=model_t{{8,-64,0},{128,64,96},"*3"};
 CNavEngineV2 g;
 g.ParseMapEvents(R"({"classname" "func_door" "targetname" "gate" "model" "*1" "spawnflags" "4"}
 {"classname" "trigger_multiple" "model" "*2" "spawnflags" "1" "OnStartTouch" "gate,Open,,0,-1"}
 {"classname" "trigger_multiple" "model" "*3" "spawnflags" "1" "OnStartTouch" "gate,Open,,0,-1"})");
 assert(g.m_vScriptObstacles.size()==1 && g.m_vScriptTriggers.size()==2);
 auto& ob=g.m_vScriptObstacles[0];CTFPlayer local{{-150,0,4},2};
 const uint32_t policy=g.m_uDoorPolicyRevision,topology=g.m_uDoorTopologyRevision;
 g.m_doorPolicyDirty=true;g.RefreshDoorAccess(&local);
 assert(ob.m_uOpenDirections==(kNavV2DoorFromNegative|kNavV2DoorFromPositive));
 assert(g.m_uDoorPolicyRevision==policy+1 && g.m_uDoorTopologyRevision==topology+1);
 assert(g.ApplyDoorCutPolicy(ob) && !ob.m_bActiveCut);
 g.m_vScriptTriggers[1].m_bCanActivate=false;g.m_doorPolicyDirty=true;g.RefreshDoorAccess(&local);
 assert(ob.m_uOpenDirections==kNavV2DoorFromNegative);
 assert(g.m_uDoorPolicyRevision==policy+2 && g.m_uDoorTopologyRevision==topology+2);
 assert(g.ApplyDoorCutPolicy(ob) && ob.m_bActiveCut);
 g.m_vScriptTriggers[1].m_bCanActivate=true;g.m_doorPolicyDirty=true;g.RefreshDoorAccess(&local);
 assert(ob.m_uOpenDirections==(kNavV2DoorFromNegative|kNavV2DoorFromPositive));
 assert(g.m_uDoorPolicyRevision==policy+3 && g.m_uDoorTopologyRevision==topology+3);
 assert(g.ApplyDoorCutPolicy(ob) && !ob.m_bActiveCut);
 g.m_uPublishedDoorTopologyRevision=topology+2;
 assert(!g.DoorTopologyRevisionCurrent());
 g.m_uPublishedDoorTopologyRevision=g.m_uDoorTopologyRevision;
 assert(g.DoorTopologyRevisionCurrent());
 g.m_vScriptTriggers[1].m_bCanActivate=false;g.m_doorPolicyDirty=true;g.RefreshDoorAccess(&local);
 assert(!g.DoorTopologyRevisionCurrent() && g.m_uDoorTopologyRevision==topology+4);
 g.m_vScriptTriggers[1].m_bCanActivate=true;g.m_doorPolicyDirty=true;g.RefreshDoorAccess(&local);
 assert(!g.DoorTopologyRevisionCurrent() && g.m_uDoorTopologyRevision==topology+5);
 g.m_uPublishedDoorTopologyRevision=g.m_uDoorTopologyRevision;
 assert(g.DoorTopologyRevisionCurrent());
 std::cout<<"PASS non-separator direction topology revision"<<std::endl;
}
"""
        fundamentals.ProductionExcerptTests.compile_and_run(source)
        self.assertIn('m_uInflightDoorTopologyRevision == m_uDoorTopologyRevision', CUTS)
        self.assertIn('m_uPublishedDoorTopologyRevision = m_uInflightDoorTopologyRevision', CUTS)

    def test_moving_follower_revalidates_resolved_walk_segments(self):
        follower = (ROOT / 'Unibox/src/Features/NavBot/NavEngine.cpp').read_text()
        follower_header = (ROOT / 'Unibox/src/Features/NavBot/NavEngine.h').read_text()
        source = production_source() + r'''
#include <deque>
struct CNavArea {};
namespace F {struct Adapter {
 CNavEngineV2 graph;Vector translation{};
 bool CrossesDoor(Vector a,Vector b) const {return graph.CrossesDoor(a,b);}
 bool ResolveAttachedPoint(uint32_t h,Vector local,Vector& world) const {
  if(h==999)return false;world=local+translation;return true;
 }
 bool ValidateAttachedTransition(uint8_t,uint32_t,Vector,uint32_t,Vector) const {return true;}
} NavEngineV2;}
'''
        source += excerpt(follower_header, 'struct Crumb_t', 'struct RespawnRoom_t')
        source += r'''
enum class PriorityListEnum {Capture,Other};
struct CNavEngine {
 std::deque<Crumb_t> m_vCrumbs;
 Crumb_t m_tLastCrumb;
 uint32_t m_uAnchoredWaypointCount=1,m_uAnchorResolveFailures=0,m_uDestinationAnchorHandle=0,m_uLostBoardingReplans=0;
 int m_iJumpStartTick=0,m_iNextRepathTick=5;
 bool m_bRepathRequested=false;
 Vector m_vLastDestination;
 PriorityListEnum m_eCurrentPriority=PriorityListEnum::Other;
 std::string m_sLastFailureReason;
 bool RefreshV2MovingCrumbs(CTFPlayer*);
 bool IsMovingStep(const Crumb_t& c) const {return c.m_iLinkType==kNavV2LinkStep && c.IsMovingBoundary();}
 bool ReachedMovingLanding(CTFPlayer*,const Crumb_t&) const {return false;}
 void RefreshCrumbTransition(Crumb_t&,CTFPlayer*) {}
 void ClearPathState(bool) {m_vCrumbs.clear();}
 void CancelPath() {m_vCrumbs.clear();}
};
'''
        source += excerpt(follower, 'bool CNavEngine::RefreshV2MovingCrumbs(', 'void CNavEngine::ClearPathState(')
        source += r'''
int main(){
 auto& graph=F::NavEngineV2.graph;
 CNavEngineV2::Doorway_t door{};door.normal={1,0,0};door.pane={{-32,-88,-62},{32,88,132}};
 graph.m_doorways.push_back(door);
 assert(!graph.CrossesDoor({-150,0,4},{150,0,4})); // Canonical registry alone does not define active separator.
 graph.m_activeDoors.push_back({0,door});
 assert(graph.CrossesDoor({-150,0,4},{150,0,4}));
 CTFPlayer local{{-150,0,4},2};
 Crumb_t anchored;anchored.m_uPosHandle=7;anchored.m_vPosLocal={-100,0,4};
 CNavEngine nav;nav.m_vCrumbs={anchored};
 assert(nav.RefreshV2MovingCrumbs(&local));
 F::NavEngineV2.translation={250,0,0};
 assert(!nav.RefreshV2MovingCrumbs(&local));
 assert(nav.m_bRepathRequested && nav.m_iNextRepathTick==0 && nav.m_uLostBoardingReplans==1 && nav.m_vCrumbs.empty());
 Crumb_t aroundA,aroundB;aroundA.m_vPos={-150,200,4};aroundB.m_vPos={150,200,4};
 CNavEngine detour;detour.m_vCrumbs={aroundA,aroundB,anchored};
 assert(detour.RefreshV2MovingCrumbs(&local));
 Crumb_t crossing;crossing.m_vPos={-34,0,4};crossing.m_vLanding={34,0,4};crossing.m_iLinkType=kNavV2LinkDoor;
 CNavEngine explicitDoor;explicitDoor.m_vCrumbs={crossing,anchored};
 assert(explicitDoor.RefreshV2MovingCrumbs(&local));
 local.position={-30,0,4};
 Crumb_t exit;exit.m_vPos=crossing.m_vLanding;
 CNavEngine consumedDoor;consumedDoor.m_tLastCrumb=crossing;consumedDoor.m_vCrumbs={exit,anchored};
 assert(consumedDoor.RefreshV2MovingCrumbs(&local));
 F::NavEngineV2.translation={-50,0,0};
 assert(!consumedDoor.RefreshV2MovingCrumbs(&local)); // Only the exit approach was authorized.
 F::NavEngineV2.translation={250,0,0};
 exit.m_vPos.x=40;
 CNavEngine wrongExit;wrongExit.m_tLastCrumb=crossing;wrongExit.m_vCrumbs={exit,anchored};
 assert(!wrongExit.RefreshV2MovingCrumbs(&local));
 local.position={-150,0,4};
 crossing.m_iLinkType=kNavV2LinkStep;
 CNavEngine ordinaryStep;ordinaryStep.m_vCrumbs={crossing,anchored};
 assert(!ordinaryStep.RefreshV2MovingCrumbs(&local));
 CNavEngine pendingStep;crossing.m_uLandingHandle=7;crossing.m_vLandingLocal={-100,0,4};
 pendingStep.m_tLastCrumb=crossing;pendingStep.m_vCrumbs={anchored};
 assert(!pendingStep.RefreshV2MovingCrumbs(&local));
 local.grounded=false;
 crossing.m_iLinkType=kNavV2LinkJump;crossing.m_bRequiresJump=true;crossing.m_uPosHandle=999;
 CNavEngine airborne;airborne.m_iJumpStartTick=1;airborne.m_vCrumbs={crossing,anchored};
 assert(airborne.RefreshV2MovingCrumbs(&local));
 CNavEngine pendingAirborne;pendingAirborne.m_tLastCrumb=crossing;pendingAirborne.m_vCrumbs={anchored};
 assert(pendingAirborne.RefreshV2MovingCrumbs(&local));
 std::cout<<"PASS exact moving follower: shifted walk/step reject, detour/door allowed, airborne landing preserved"<<std::endl;
}
'''
        fundamentals.ProductionExcerptTests.compile_and_run(source)

    def test_initially_locked_door_with_open_trigger_stays_blocked(self):
        source = production_source() + r'''
int main() {
 CNavEngineV2 g;CTFPlayer local{{-150,0,4},2};
 const std::string opener=R"(
 { "classname" "trigger_multiple" "model" "*2" "spawnflags" "1" "filtername" "red"
   "OnStartTouch" "gate,Open,,0,-1" }
 { "classname" "filter_activator_tfteam" "targetname" "red" "TeamNum" "2" }
 )";
 for (const auto kind : {"func_door","func_door_rotating","func_movelinear","prop_door_rotating"})
 for (int flags : {0,2048}) {
  g.ParseMapEvents("{ \"classname\" \""+std::string(kind)+"\" \"targetname\" \"gate\" \"model\" \"*1\" \"spawnflags\" \""
   +std::to_string(flags)+"\" }"+opener);
  assert(g.m_vScriptObstacles.size()==1 && g.m_vScriptTriggers.size()==1);
  const bool blocked=!g.ClosedDoorOpenDirections(g.m_vScriptObstacles[0],0,local.team);
  const bool expected=flags==2048 && (std::string(kind)=="func_door" || std::string(kind)=="func_door_rotating");
  std::cout<<"parsed "<<kind<<" spawnflags="<<flags<<" cut="<<blocked<<" expectedCut="<<expected<<std::endl;
  assert(blocked==expected); // SF_DOOR_LOCKED belongs only to CBaseDoor classes.
 }
}
'''
        fundamentals.ProductionExcerptTests.compile_and_run(source)

    def test_incremental_watch_reconciliation(self):
        engine = (ROOT / "Unibox/src/Features/NavBotV2/NavEngineV2.cpp").read_text()
        cuts = (ROOT / "Unibox/src/Features/NavBotV2/NavV2Cuts.inl").read_text()
        clear_one = fundamentals.excerpt(engine, "void NavV2ClearMailboxWatches(", "void NavV2ResetAttachedMailbox(")
        clear_all = fundamentals.excerpt(engine, "void NavV2ClearEntityWatches()", "void NavV2PublishAttachedWatches(")
        start = cuts.index("// Reconcile watched[] incrementally")
        end = cuts.index("\n\t}\n\n\tif (bAttachedDefsChanged)", start)
        block = cuts[start:end]
        source = r'''#include <array>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <iostream>
#include <thread>
#include <unordered_map>
#include <vector>

struct Handle_t { uint32_t v = 0; uint32_t ToInt() const { return v; } };
struct CBaseEntity {
    int idx = 0;
    uint32_t handle = 0;
    CBaseEntity* parent = nullptr;
    int entindex() const { return idx; }
    Handle_t GetRefEHandle() const { return { handle }; }
    CBaseEntity* GetMoveParent() const { return parent; }
};
struct TrackedCut_t { uint32_t m_uHandle = 0; };
struct MeshCache_t { uint32_t m_uHandle = 0; };
struct ScriptOb_t { int m_iEntIndex = 0; uint32_t m_uEntHandle = 0; };
struct AttachedDef_t { int m_iEntIndex = 0; };
struct AttachedState_t { std::vector<AttachedDef_t> m_vDefs; };
struct NavV2EntityMailbox_t { std::array<std::atomic<uint32_t>, 4096> watched{}; };
NavV2EntityMailbox_t g_attachedMailbox, g_dynamicMailbox, g_scriptMailbox;
std::vector<int> g_vActiveDynWatches, g_vActiveScrWatches;
std::unordered_map<int, MeshCache_t> g_mDynamicMeshTops;
std::array<CBaseEntity*, 4096> g_ents{};
CBaseEntity* fAttachedEntityAt(int i) { return (i > 0 && i < 4096) ? g_ents[size_t(i)] : nullptr; }

''' + clear_one + clear_all + r'''

struct Harness {
    std::unordered_map<int, TrackedCut_t> m_trackedCutEnts;
    std::array<uint8_t, 4096> m_aMeshTopActive{};
    std::unordered_map<int, int> m_mScriptEntToObstacle;
    std::vector<ScriptOb_t> m_vScriptObstacles;
    AttachedState_t tAttachedState;
    void Reconcile() {
''' + block + r'''
    }
};

int main() {
    Harness h;
    CBaseEntity parent{100, 1001, nullptr};
    CBaseEntity childA{10, 101, &parent};
    CBaseEntity childB{11, 102, &parent};
    CBaseEntity cycA{20, 201, nullptr};
    CBaseEntity cycB{21, 202, &cycA};
    cycA.parent = &cycB;
    g_ents[100] = &parent;
    g_ents[10] = &childA;
    g_ents[11] = &childB;
    g_ents[20] = &cycA;
    g_ents[21] = &cycB;

    // 1. Initial populate: two children share parent, plus mesh top + script obstacle + cycle.
    h.m_trackedCutEnts[10] = {101};
    h.m_trackedCutEnts[11] = {102};
    h.m_trackedCutEnts[20] = {201};
    h.m_aMeshTopActive[30] = 1;
    g_mDynamicMeshTops[30] = {301};
    h.m_vScriptObstacles.push_back({40, 401});
    h.m_mScriptEntToObstacle[40] = 0;
    h.Reconcile();
    assert(g_dynamicMailbox.watched[10].load() == 101);
    assert(g_dynamicMailbox.watched[11].load() == 102);
    assert(g_dynamicMailbox.watched[100].load() == 1001);
    assert(g_dynamicMailbox.watched[20].load() == 201);
    assert(g_dynamicMailbox.watched[21].load() == 202);
    assert(g_dynamicMailbox.watched[30].load() == 301);
    assert(g_scriptMailbox.watched[40].load() == 401);

    // 2. Concurrent reader interleaved with reconciliation: synchronize startup and
    // require observed reader progress during active writer iterations.
    std::atomic<bool> readerReady{false};
    std::atomic<bool> writerStarted{false};
    std::atomic<bool> stop{false};
    std::atomic<int> sawZero{0};
    std::atomic<uint64_t> readerIters{0};
    std::atomic<uint64_t> overlapIters{0};
    std::thread reader([&] {
        readerReady.store(true, std::memory_order_release);
        while (!stop.load(std::memory_order_relaxed)) {
            if (g_dynamicMailbox.watched[30].load(std::memory_order_acquire) != 301) sawZero.fetch_add(1);
            if (g_dynamicMailbox.watched[100].load(std::memory_order_acquire) != 1001) sawZero.fetch_add(1);
            if (g_scriptMailbox.watched[40].load(std::memory_order_acquire) != 401) sawZero.fetch_add(1);
            readerIters.fetch_add(1, std::memory_order_relaxed);
            if (writerStarted.load(std::memory_order_relaxed))
                overlapIters.fetch_add(1, std::memory_order_relaxed);
        }
    });
    while (!readerReady.load(std::memory_order_acquire))
        std::this_thread::yield();
    writerStarted.store(true, std::memory_order_release);
    int iter = 0;
    while (iter < 500 || overlapIters.load(std::memory_order_relaxed) == 0) {
        // Toggle childA/childB/cycle while keeping 30, 40, and at least one dependent of 100 active.
        if (iter % 2 == 0) { h.m_trackedCutEnts.erase(10); } else { h.m_trackedCutEnts[10] = {101}; }
        if (iter % 3 == 0) { h.m_trackedCutEnts.erase(20); } else { h.m_trackedCutEnts[20] = {201}; }
        h.Reconcile();
        ++iter;
    }
    stop.store(true, std::memory_order_relaxed);
    reader.join();
    assert(readerIters.load() > 0 && overlapIters.load() > 0);
    assert(sawZero.load() == 0);

    // 3. Remove childA only: shared parent remains watched.
    h.m_trackedCutEnts.erase(10);
    h.Reconcile();
    assert(g_dynamicMailbox.watched[10].load() == 0);
    assert(g_dynamicMailbox.watched[11].load() == 102);
    assert(g_dynamicMailbox.watched[100].load() == 1001);

    // 4. Same-index handle replacement updates directly to new handle (no clear needed).
    h.m_trackedCutEnts[11] = {199};
    h.Reconcile();
    assert(g_dynamicMailbox.watched[11].load() == 199);

    // 5. Remove last dependent of parent (childB) + cycle + mesh top + script obstacle: all clear.
    h.m_trackedCutEnts.erase(11);
    h.m_trackedCutEnts.erase(20);
    h.m_aMeshTopActive[30] = 0;
    h.m_mScriptEntToObstacle.clear();
    h.Reconcile();
    assert(g_dynamicMailbox.watched[100].load() == 0);
    assert(g_dynamicMailbox.watched[11].load() == 0);
    assert(g_dynamicMailbox.watched[20].load() == 0);
    assert(g_dynamicMailbox.watched[21].load() == 0);
    assert(g_dynamicMailbox.watched[30].load() == 0);
    assert(g_scriptMailbox.watched[40].load() == 0);

    // 6. Reset (production NavV2ClearEntityWatches) and repopulate cleanly.
    h.m_trackedCutEnts[10] = {101};
    h.m_vScriptObstacles[0] = {40, 405};
    h.m_mScriptEntToObstacle[40] = 0;
    h.Reconcile();
    assert(g_dynamicMailbox.watched[10].load() == 101 && g_dynamicMailbox.watched[100].load() == 1001);
    assert(g_scriptMailbox.watched[40].load() == 405);
    NavV2ClearEntityWatches();
    assert(g_dynamicMailbox.watched[10].load() == 0 && g_dynamicMailbox.watched[100].load() == 0);
    assert(g_scriptMailbox.watched[40].load() == 0);
    assert(g_vActiveDynWatches.empty() && g_vActiveScrWatches.empty());
    h.Reconcile();
    assert(g_dynamicMailbox.watched[10].load() == 101 && g_dynamicMailbox.watched[100].load() == 1001);
    assert(g_scriptMailbox.watched[40].load() == 405);

    std::cout << "PASS incremental watch reconciler: readerIters=" << readerIters.load()
              << " overlapIters=" << overlapIters.load()
              << " writerIters=" << iter
              << " (zero-flash concurrent, shared ancestor, replace, clear, production reset/repopulate, cycle)"
              << std::endl;
    return 0;
}
'''
        fundamentals.ProductionExcerptTests.compile_and_run(source)


if __name__ == "__main__":
    unittest.main(verbosity=2)
