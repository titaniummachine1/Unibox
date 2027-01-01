#pragma once
#include "../../SDK/SDK.h"
#include "NavEngineV2Config.h"
#include "NavV2Floor.h"

#include <atomic>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

struct ImDrawList;
class CNavFile;
namespace NavV2Geo { struct BspPvs_t; }

inline constexpr uint32_t kNavV2NoNode = 0xFFFFFFFFu;
inline constexpr uint16_t kNavV2NoIndex = 0xFFFFu;

// Map I/O event classes propagated through the entity output graph.
enum NavMapEventBits : uint8_t
{
	kNavMapEventRound    = 1u << 0,
	kNavMapEventCapture  = 1u << 1,
	kNavMapEventPayload  = 1u << 2,
	kNavMapEventFlag     = 1u << 3,
	kNavMapEventTrigger  = 1u << 4,
	kNavMapEventPeriodic = 1u << 5,
	kNavMapEventSetup    = 1u << 6
};
inline constexpr uint8_t kNavV2AreaStand = 1;
inline constexpr uint8_t kNavV2AreaCrouch = 2;
inline constexpr uint8_t kNavV2AreaSlope = 3;
inline constexpr uint8_t kNavV2LinkJump = 1;
inline constexpr uint8_t kNavV2LinkDrop = 2;
inline constexpr uint8_t kNavV2LinkStep = 3; // Runtime only: cross a cut margin on foot.
inline constexpr uint8_t kNavV2LinkDuckJump = 4;
inline constexpr uint8_t kNavV2LinkDoor = 5; // Runtime walk; preserve both sides of the separator.
inline constexpr uint8_t kNavV2DoorFromNegative = 1u << 0;
inline constexpr uint8_t kNavV2DoorFromPositive = 1u << 1;

struct NavV2Tri_t
{
	Vector m_vA = {};
	Vector m_vB = {};
	Vector m_vC = {};
	uint8_t m_iArea = kNavV2AreaStand;
};

// Per-node routing/portal data kept separately from immutable triangle
// geometry so a retained base graph can drop it while a cut graph is active.
struct NavV2Edge_t
{
	uint32_t m_uNeighbor[3] = { kNavV2NoNode, kNavV2NoNode, kNavV2NoNode };
	// Fraction of each directed edge available to the funnel, rebuilt on cache
	// load. 1/65535 resolution is sub-0.01hu on any nav triangle.
	uint16_t m_uPortalStart[3] = {};
	uint16_t m_uPortalEnd[3] = { 65535, 65535, 65535 };
};

struct NavV2Tile_t
{
	int m_iTx = 0;
	int m_iTy = 0;
	uint32_t m_uNodeBase = 0;
	std::vector<NavV2Tri_t> m_vTris = {};
};

struct NavV2Link_t
{
	uint32_t m_uFrom = kNavV2NoNode;
	uint32_t m_uTo = kNavV2NoNode;
	Vector m_vFrom = {};
	Vector m_vTo = {};
	uint8_t m_iType = kNavV2LinkJump;
	Vector fromHalf = {}, toHalf = {}; // midpoint +/- half spans, positive toward travel-left
};

struct NavV2Waypoint_t
{
	Vector pos, landing;
	uint8_t action = 0;
	bool crouch = false;
	// Moving-surface attachment: full entity handle + platform-local point.
	// Zero handle means the point is static world space.
	uint32_t m_uPosHandle = 0;
	uint32_t m_uLandingHandle = 0;
	Vector m_vPosLocal = {};
	Vector m_vLandingLocal = {};
};

struct NavV2Anchor_t
{
	Vector m_vPos = {};
	int m_iWeight = 1;
};

struct NavV2AttachedRoot_t;
struct NavV2AttachedRuntime_t;

struct NavV2RenderTri_t
{
	Vector m_vA = {};
	Vector m_vB = {};
	Vector m_vC = {};
	uint8_t m_iArea = kNavV2AreaStand;
	uint8_t m_iBoundary = 0; // bit e set when edge e is a crisp visible boundary
};

class CNavEngineV2
{
private:
	enum class EPhase : uint8_t
	{
		Idle = 0,
		Baking = 1,
		Ready = 2
	};

	struct NavV2RenderSnapshot_t
	{
		std::vector<NavV2RenderTri_t> m_vTris = {};
		std::vector<std::pair<Vector, Vector>> m_vLinkEdges = {};
		size_t m_uSurfaceCount = 0;
		uint64_t m_uGeneration = 0;
	};
	struct VisualCache_t;

	struct BakeContext;

	std::vector<NavV2Tile_t> m_vTiles = {};
	std::vector<NavV2Edge_t> m_vEdges = {};
	struct WalkPortal_t
	{
		uint32_t from, to;
		uint8_t edge;
		uint16_t start, end;
	};
	std::vector<WalkPortal_t> m_vExtraWalkPortals;
	template<class F> void ForEachWalkPortal(uint32_t from, F&& visit, size_t* cursor = nullptr) const
	{
		if (from >= m_vEdges.size()) return;
		const auto& edges = m_vEdges[from];
		for (uint8_t edge = 0; edge < 3; ++edge)
			if (edges.m_uNeighbor[edge] != kNavV2NoNode)
				visit(edges.m_uNeighbor[edge], edge, edges.m_uPortalStart[edge], edges.m_uPortalEnd[edge]);
		size_t i = cursor ? *cursor : size_t(std::lower_bound(m_vExtraWalkPortals.begin(), m_vExtraWalkPortals.end(), from,
			[](const WalkPortal_t& p, uint32_t node) { return p.from < node; }) - m_vExtraWalkPortals.begin());
		while (i < m_vExtraWalkPortals.size() && m_vExtraWalkPortals[i].from < from) ++i;
		while (i < m_vExtraWalkPortals.size() && m_vExtraWalkPortals[i].from == from)
		{
			const auto& p = m_vExtraWalkPortals[i++];
			visit(p.to, p.edge, p.start, p.end);
		}
		if (cursor) *cursor = i;
	}
	std::vector<uint16_t> m_vNodeTile = {};
	std::vector<uint16_t> m_vNodeTri = {};
	// Enumerate uncovered sub-intervals of one directed triangle edge. Walk
	// portals own the covered portions; consumers probe or span only the
	// reported fragments in their original edge orientation.
	template<class F> void ForEachUncoveredEdgeFragment(uint32_t uFrom, uint8_t uEdge, F&& visit) const
	{
		if (uEdge >= 3 || uFrom >= m_vEdges.size() || uFrom >= m_vNodeTile.size()
			|| uFrom >= m_vNodeTri.size())
			return;
		const uint32_t uTile = m_vNodeTile[uFrom];
		const uint32_t uTri = m_vNodeTri[uFrom];
		if (uTile >= m_vTiles.size() || uTri >= m_vTiles[uTile].m_vTris.size())
			return;
		const auto& tr = m_vTiles[uTile].m_vTris[uTri];
		const Vector& va = uEdge == 0 ? tr.m_vA : (uEdge == 1 ? tr.m_vB : tr.m_vC);
		const Vector& vb = uEdge == 0 ? tr.m_vB : (uEdge == 1 ? tr.m_vC : tr.m_vA);
		auto fPoint = [&](uint32_t uParam) -> Vector
		{
			return va + (vb - va) * (float(uParam) / 65535.f);
		};
		const auto& edge = m_vEdges[uFrom];
		const bool bHasPrimary = edge.m_uNeighbor[uEdge] != kNavV2NoNode;
		const auto itExtra = std::lower_bound(m_vExtraWalkPortals.begin(), m_vExtraWalkPortals.end(),
			std::pair<uint32_t, uint8_t>{ uFrom, uEdge },
			[](const WalkPortal_t& p, const std::pair<uint32_t, uint8_t>& key)
			{
				return p.from < key.first || (p.from == key.first && p.edge < key.second);
			});
		size_t iExtra = size_t(itExtra - m_vExtraWalkPortals.begin());
		const bool bHasExtra = iExtra < m_vExtraWalkPortals.size()
			&& m_vExtraWalkPortals[iExtra].from == uFrom
			&& m_vExtraWalkPortals[iExtra].edge == uEdge;
		if (!bHasPrimary && !bHasExtra)
		{
			visit(va, vb);
			return;
		}
		const uint16_t uPrimaryStart = bHasPrimary ? std::min(edge.m_uPortalStart[uEdge], edge.m_uPortalEnd[uEdge]) : 0;
		const uint16_t uPrimaryEnd = bHasPrimary ? std::max(edge.m_uPortalStart[uEdge], edge.m_uPortalEnd[uEdge]) : 0;
		if (bHasPrimary && uPrimaryStart == 0 && uPrimaryEnd == 65535)
			return;
		if (!bHasExtra)
		{
			if (uPrimaryStart > 0)
				visit(fPoint(0), fPoint(uPrimaryStart));
			if (uPrimaryEnd < 65535)
				visit(fPoint(uPrimaryEnd), fPoint(65535));
			return;
		}
		std::vector<std::pair<uint16_t, uint16_t>> coverage;
		coverage.reserve(4);
		auto fAddCoverage = [&](uint16_t uStart, uint16_t uEnd)
		{
			if (uStart > uEnd)
				std::swap(uStart, uEnd);
			if (uStart != uEnd)
				coverage.emplace_back(uStart, uEnd);
		};
		if (bHasPrimary)
			fAddCoverage(uPrimaryStart, uPrimaryEnd);
		for (size_t i = iExtra; i < m_vExtraWalkPortals.size()
			&& m_vExtraWalkPortals[i].from == uFrom
			&& m_vExtraWalkPortals[i].edge == uEdge; ++i)
			fAddCoverage(m_vExtraWalkPortals[i].start, m_vExtraWalkPortals[i].end);
		if (coverage.empty())
		{
			visit(va, vb);
			return;
		}
		std::sort(coverage.begin(), coverage.end());
		uint32_t uCovered = 0;
		for (const auto& [uStart, uEnd] : coverage)
		{
			if (uint32_t(uEnd) <= uCovered)
				continue;
			if (uint32_t(uStart) > uCovered)
				visit(fPoint(uCovered), fPoint(uStart));
			uCovered = std::max(uCovered, uint32_t(uEnd));
			if (uCovered >= 65535)
				return;
		}
		if (uCovered < 65535)
			visit(fPoint(uCovered), fPoint(65535));
	}
	std::vector<NavV2Link_t> m_vLinks = {};
	struct Arc { uint32_t to; Vector left, right; uint8_t action; uint32_t crossing = kNavV2NoNode; };
	std::vector<Arc> m_arcs;
	std::vector<uint32_t> m_offsets;
	void BuildRoutingGraph();
	void ReleaseBaseRouting();
	void EnsureBaseRouting();
	void BuildEdgeData();
	std::vector<uint32_t> m_vNodeComp = {};
	std::vector<uint8_t> m_vCompKeep = {};
	std::vector<uint8_t> m_vNodeKeep = {};
	std::vector<uint32_t> m_vCompArea = {};
	std::vector<NavV2Anchor_t> m_vAnchors = {};
	std::vector<Vector> m_vSpawns = {};
	struct FeaturePoint_t { Vector m_vPos = {}; int m_iValue = 0; };
	std::vector<FeaturePoint_t> m_vTeamSpawns, m_vControlPoints, m_vHealthPoints, m_vAmmoPoints;
	std::vector<uint8_t> m_vNodeTier = {};
	struct Pane_t { Vector mins, maxs; };
	struct DoorOpener_t
	{
		uint32_t trigger;
		std::array<Vector, 8> corners;
	};
	struct Doorway_t
	{
		uint32_t obstacle;
		Pane_t pane;
		Vector center, normal;
		float halfWidth;
		std::vector<DoorOpener_t> openers;
	};
	struct ActiveDoorway_t
	{
		uint32_t doorIndex = 0; // Canonical m_doorways index.
		Doorway_t geometry;
	};
	struct DoorAccess_t
	{
		uint8_t directions = 0;
		std::vector<uint32_t> triggers;
		bool operator==(const DoorAccess_t&) const = default;
	};
	struct DoorCrossing_t
	{
		uint32_t door, from, to;
		Vector entry, exit;
		uint8_t direction;
		std::vector<uint32_t> triggers;
	};
	// Geometry is copied into the cut graph. Only the root owns live permissions.
	// m_doorways is the canonical registry; active separators are a compact
	// subset carrying canonical door IDs into worker inputs and crossings.
	std::vector<Doorway_t> m_doorways;
	std::vector<DoorAccess_t> m_doorAccess;
	std::vector<DoorCrossing_t> m_doorCrossings;
	uint32_t m_uDoorRegistryCount = 0;
	uint64_t m_uDoorPolicyRevision = 0;
	uint64_t m_uDoorTopologyRevision = 0;
	uint64_t m_uPublishedDoorTopologyRevision = 0;
	bool m_doorPolicyDirty = false;
	std::array<uint32_t, 4096> m_aReleasedDoorHandles{};
	static void RegisterDoorLifecycle(int index, uint32_t handle);
	void ResetDoorLifecycle();
	void ConsumeDoorLifecycle();
	bool DoorArcAllowed(const Arc& arc, const std::vector<DoorAccess_t>& access) const;
	static bool IntersectsPane(const Vector& a, const Vector& b, const Pane_t& pane);
	void RefreshDoorAccess(CTFPlayer* local);
	bool SetDoorAccess(size_t door, int team);
	bool DoorTopologyRevisionCurrent() const;
	bool DoorTopologyUsable() const;
	std::vector<ActiveDoorway_t> RequiredActiveDoorways() const;
	struct DynamicTop_t
	{
		Vector m_vCorners[4] = {};
		uint8_t m_iArea = kNavV2AreaStand;
	};
	struct NavV2PadRef_t
	{
		uint32_t m_uTop = 0;
		uint32_t m_uTile = 0;
		uint32_t m_uStart = 0;
		uint32_t m_uCount = 0;
		int m_iTx = 0;
		int m_iTy = 0;
	};
	struct EntityCandidate_t
	{
		uint32_t m_uHandle = 0;
		int m_iClass = 0;
		bool m_bValid = false;
	};
	struct TrackedCutEnt_t
	{
		int m_iClass = 0;
		int m_iTeam = 0;
		int m_iLastSeen = 0;
		uint32_t m_uHandle = 0;
		bool m_bWalkableFloor = false;
		Vector m_vMins{}, m_vMaxs{};
		matrix3x4 m_tTransform{};
		Pane_t m_tCut{};
		DynamicTop_t m_tTop{};
	};
	struct ScriptObstacle_t
	{
		std::string m_sModel;
		bool m_bDoor = true;
		bool m_bInitiallyLocked = false;
		int8_t m_iRuntimeLockState = 0; // 0 = initial spawnflag, -1 = unlocked by map event, 1 = locked by map event
		bool IsLocked() const { return m_iRuntimeLockState != 0 ? (m_iRuntimeLockState > 0) : m_bInitiallyLocked; }
		bool m_bSeparator = false;
		bool m_bNonRendered = false;
		bool m_bHoldOpen = false;
		bool m_bCanDisable = false;
		Vector m_vClosedOrigin{};
		Vector m_vClosedAngles{};
		Vector m_vClosedCenter{};
		Vector m_vClosedNormal{};
		Vector m_vLastOrigin{};
		Vector m_vLastAngles{};
		uint8_t m_iEventMask = kNavMapEventPeriodic;
		uint8_t m_iEventOpenMask = 0;
		uint8_t m_iEventUnlockMask = 0;
		uint8_t m_iEventLockMask = 0;
		uint8_t m_iEventDisableMask = 0;
		bool m_bEventOpened = false;
		Vector m_vLastWorldMins{};
		Vector m_vLastWorldMaxs{};
		bool m_bHasLastWorldBounds = false;
		int m_iEntIndex = 0;
		uint32_t m_uEntHandle = 0;
		int m_iLastCheckTick = 0;
		int m_iLastUpdateTick = 0;
		bool m_bHasLastPose = false;
		bool m_bDirty = true;
		bool m_bForced = true;
		bool m_bActiveCut = false;
		bool m_bHasCutClosed = false;
		bool m_bHasClosedPlane = false;
		uint8_t m_uOpenDirections = 0;
		int m_iNextMatchTick = 0;
		Pane_t m_tCut{};
		Pane_t m_tCutClosed{};
		std::vector<Pane_t> m_vLocalSubBounds; // per-convex-brush local AABBs for multi-brush inline models
		std::vector<Pane_t> m_vActiveSubCuts;
		DynamicTop_t m_tTop{};
		bool m_bHasTop = false;
	};
	struct ScriptTrigger_t
	{
		Vector m_vMins{};
		Vector m_vMaxs{};
		std::array<Vector, 8> m_vFootprint{};
		std::vector<int> m_vObstacles;     // notification/wake targets
		std::vector<int> m_vOpenObstacles; // confirmed open-capable targets
		std::vector<std::pair<int, bool>> m_vTeamFilters; // packed legacy filter + negated
		int m_iTeam = 0; // 0 = any team, >0 = matching team, -1 = unresolved filter
		bool m_bTeamNegated = false;
		bool m_bBoxModel = false; // bounds corners are the actual rectangular brush volume
		bool m_bCanActivate = true;
		bool m_bInitiallyDisabled = false;
		uint8_t m_iEventEnableMask = 0;
		bool m_bPlayerInside = false;
	};
	std::vector<ScriptObstacle_t> m_vScriptObstacles;
	std::vector<ScriptTrigger_t> m_vScriptTriggers;
	std::unordered_map<int, int> m_mScriptEntToObstacle;
	std::shared_ptr<NavV2Geo::BspPvs_t> m_pBspPvs;
	uint32_t m_uEntityNotifyCount = 0;
	uint32_t m_uDoorLifecycleWakes = 0;
	uint32_t m_uDoorLifecycleRemovals = 0;
	uint32_t m_uDoorLifecycleReleases = 0;
	uint32_t m_uDoorRebinds = 0;
	uint32_t m_uCutWorkerBuilds = 0;
	uint8_t m_iPendingMapEventMask = 0;
	uint8_t m_iFiredMapEventMask = 0;
	bool m_bScriptObstaclesNeedMatch = true;
	std::vector<Pane_t> m_vPanes;
	std::vector<std::string> m_vMoveLinearModels;
	// m_cuts/m_tops describe the dynamic geometry currently published in m_cutGraph.
	// m_sampledCuts/m_sampledTops are the latest entity scan; m_inflight* is being built.
	std::vector<Pane_t> m_cuts;
	std::vector<DynamicTop_t> m_tops;
	std::vector<ActiveDoorway_t> m_activeDoors;
	std::vector<Pane_t> m_sampledCuts, m_inflightCuts;
	std::vector<DynamicTop_t> m_sampledTops, m_inflightTops;
	std::vector<ActiveDoorway_t> m_sampledActiveDoors, m_inflightActiveDoors;
	uint64_t m_uInflightDoorPolicyRevision = 0;
	uint64_t m_uInflightDoorTopologyRevision = 0;
	// Persistent per-base-node mapping from base triangles to cut fragments, kept on
	// cut graphs so unchanged tiles can be reused verbatim across incremental rebuilds.
	std::vector<uint16_t> m_vCutBaseStart, m_vCutBaseCount;
	std::vector<NavV2PadRef_t> m_vCutPadRefs;
	std::unordered_map<int, TrackedCutEnt_t> m_trackedCutEnts;
	std::array<uint8_t, 4096> m_aMeshTopActive{};
	std::array<EntityCandidate_t, 4096> m_aEntityCandidates{};
	std::vector<int> m_vScriptPending;
	std::array<uint8_t, 4096> m_aScriptPending{};
	bool m_bCutsDirty = true;
	std::vector<NavV2Floor_t> m_floors;
	int m_iTrackedTeam = -1;
	struct NavV2HazardBox_t
	{
		Vector m_vMins = {};
		Vector m_vMaxs = {};
		float m_flCost = 0.f;
		int m_iTeamMask = 0; // 0 = any team; otherwise bitmask of 1<<team
	};
	int m_iLocalTeam = 0;
	std::vector<NavV2HazardBox_t> m_vStaticHazards;
	std::vector<NavV2HazardBox_t> m_vDynamicHazards;
	std::vector<NavV2HazardBox_t> m_vHardHazardCanonical;
	uint64_t m_uHardHazardRevision = 0;
	uint64_t m_uHazardCostRevision = 0;
	mutable std::shared_ptr<const std::vector<float>> m_pNodeHazardCosts;
	mutable std::weak_ptr<const CNavEngineV2> m_wHazardCostCut;
	mutable bool m_bHazardCostOnBase = false;
	mutable uint32_t m_uHazardCostGraphRev = 0;
	mutable uint32_t m_uHazardCostNodeCount = 0;
	mutable uint64_t m_uHazardCostBuildRev = 0;
	mutable int m_iHazardCostTeam = 0;
	std::shared_ptr<const std::vector<float>> GetNodeHazardCosts(const CNavEngineV2& graph) const;
	void UpdateHardHazardRevision();
	static float NavV2HazardCost(const std::vector<NavV2HazardBox_t>& vStatic,
		const std::vector<NavV2HazardBox_t>& vDynamic, int iLocalTeam, const Vector& p);
	void ParseHazards(const std::string& sEntities, const std::string& sLevelName);
	void ParseMapEvents(const std::string& sEntities);
	void PopulateScriptObstacleSubBounds();
	void QueueScriptObstacle(int iObstacle, bool bForce);
	void MatchScriptObstacles();
	void RevalidateScriptObstacle(ScriptObstacle_t& obstacle, int iObstacle, CBaseEntity* pEntity, CTFPlayer* pLocal, bool bForce);
	bool ComputeClosedDoorPane(const ScriptObstacle_t& obstacle, CBaseEntity* pEntity, Pane_t& outPane) const;
	bool TriggerTeamMatches(const ScriptTrigger_t& trig, int iTeam) const;
	bool IsTriggerActive(const ScriptTrigger_t& trig) const;
	bool DoorBlockedByTeamOwner(const ScriptObstacle_t& obstacle, int iObstacle, int iTeam) const;
	uint8_t ClosedDoorOpenDirections(const ScriptObstacle_t& obstacle, int iObstacle, int iTeam) const;
	bool ApplyDoorCutPolicy(ScriptObstacle_t& obstacle) const;
	void RefreshDynamicHazards();
	bool RefreshDynamicCutEntity(int iIndex, int iTeam, bool& bFloorsChanged);
	bool RefreshDynamicMeshTopEntity(int iIndex, bool& bMeshTopsChanged);
	bool ComputeCostFieldImpl(const Vector& vStart, std::vector<float>& vOutCosts,
		const std::vector<NavV2HazardBox_t>& vStatic, const std::vector<NavV2HazardBox_t>& vDynamic,
		int iLocalTeam, const std::vector<DoorAccess_t>& access, float flMaxCost = FLT_MAX,
		const std::atomic<bool>* pCancel = nullptr,
		std::span<const uint32_t> vTargetNodes = {},
		const std::vector<float>* pNodeHazardCosts = nullptr) const;
	bool FindPathImpl(const Vector& start, const Vector& goal, std::vector<NavV2Waypoint_t>& path,
		const std::vector<NavV2HazardBox_t>& vStatic, const std::vector<NavV2HazardBox_t>& vDynamic, int iLocalTeam,
		const std::vector<DoorAccess_t>& access, const std::atomic<bool>* pCancel = nullptr,
		const std::vector<float>* pNodeHazardCosts = nullptr) const;
	bool SnapToRoutingSurface(const Vector& p, uint32_t& node, Vector& point, float flDrop = 72.f,
		uint32_t uOnlyComp = UINT32_MAX, int iAllowPad = -1, bool bDestination = false,
		float flRadiusXY = 48.f) const;
	std::shared_ptr<CNavEngineV2> m_cutGraph;
	struct V2PathWorker_t;
	std::unique_ptr<V2PathWorker_t> m_pPathWorker;
	bool m_bReleaseBaseDeferred = false;
	bool IsPathWorkerBusyOnBase() const;
	void StopPathWorker();
	std::future<std::unique_ptr<CNavEngineV2>> m_cutWorker;
	std::unique_ptr<NavV2AttachedRoot_t> m_pAttachedRoot;
	std::unique_ptr<NavV2AttachedRuntime_t> m_pAttachedRuntime;
	std::unique_ptr<VisualCache_t> m_pVisualCache;
	bool m_bVisualOverlayDirty = false;
	bool ApplyAttachedPads(const NavV2AttachedRoot_t& rootState);
	// Door indices that actually blocked movement; only these are cut, and
	// only while their live collision still blocks the player hull.
	std::vector<int> m_closedDoors;
	int m_nextCutTick = 0;
	uint32_t m_revision = 0;
	bool m_bLevelInitObserved = false;
	bool m_bColdStartPending = false;
	bool m_bColdStartConsumed = false;
	uint32_t m_uColdStartScans = 0;
	bool IsLowFloorProp(const Vector& mins, const Vector& maxs, CBaseEntity* ent, float& topZ) const;
	void UpdateCuts(CTFPlayer* local);
	std::unique_ptr<CNavEngineV2> CutGraph(const CNavEngineV2* prev,
		const std::vector<Pane_t>& prevCuts, const std::vector<DynamicTop_t>& prevTops,
		const std::vector<Pane_t>& cuts, const std::vector<DynamicTop_t>& tops,
		const NavV2AttachedRoot_t* pAttachedRoot, const std::vector<ActiveDoorway_t>& doors,
		uint32_t uDoorRegistryCount) const;
	uint32_t m_uNodeCount = 0;
	uint32_t m_uComponentCount = 0;
	uint32_t m_uKeptComponents = 0;
	uint32_t m_uKeptNodes = 0;
	int m_iKeptTris = 0;
	int m_iKeptDrops = 0;
	int m_iKeptJumps = 0;

	EPhase m_ePhase = EPhase::Idle;
	std::string m_sMapName;
	std::string m_sMapStem;
	std::string m_sGameDir;
	std::string m_sCachePath;
	std::string m_sStageDir;
	uint64_t m_uBspKey = 0;
	uint64_t m_uParamsHash = 0;
	float m_flStepHeight = 18.f;
	bool m_bCacheHit = false;
	bool m_bGeoExtracted = false;
	Vector m_vMapMins = {};
	Vector m_vMapMaxs = {};
	bool m_bMapBoundsValid = false;
	Vector m_vGeoMins = {};
	Vector m_vGeoMaxs = {};
	float m_flGridMinX = 0.f;
	float m_flGridMinY = 0.f; // Source Y == Recast Z
	int m_iMinTx = 0;
	int m_iMinTy = 0;
	int m_iTileCountX = 0;
	int m_iTileCountY = 0;
	int m_iBakedTiles = 0;
	double m_flGeoMs = 0.0;
	double m_flBakeMs = 0.0;
	double m_flFinalizeMs = 0.0;
	double m_flCacheMs = 0.0;
	int m_iGeoInputTris = 0;
	int m_iWalkableInputTris = 0;
	int m_iInputBrushUp = 0, m_iInputBrushDown = 0;
	int m_iInputDispUp = 0, m_iInputDispDown = 0;
	int m_iInputPropUp = 0, m_iInputPropDown = 0;

	// Worker pool state (immutable bake data + results written by workers).
	std::shared_ptr<BakeContext> m_pBake;
	std::vector<std::thread> m_vBakeThreads;
	std::atomic<bool> m_bCancelBake = false;

	// Pending entity capture from CHLClient::LevelInitPreEntity.
	std::mutex m_tPendingMutex;
	std::string m_sPendingMap;
	std::string m_sPendingEntities;
	bool m_bHasPendingEntities = false;

	// Spatial grid used for anchors and off-mesh link generation.
	float m_flSpatialMinX = 0.f;
	float m_flSpatialMinY = 0.f;
	int m_iSpatialW = 0;
	int m_iSpatialH = 0;
	std::vector<uint32_t> m_vSpatialOffsets = {};
	std::vector<uint32_t> m_vSpatialNodes = {};

	// Render snapshot. Simulation publishes immutable selected geometry;
	// the render thread only projects and draws it.
	std::mutex m_tSnapshotMutex;
	std::shared_ptr<const NavV2RenderSnapshot_t> m_pRenderSnapshot;
	Vector m_vLastOrigin = {};
	int m_iLastLoggedTiles = -1;
	std::chrono::steady_clock::time_point m_tLastLog = {};

	// Map/setup helpers.
	void ResetState();
	void ResetMap(const std::string& sLevelName);
	void LoadMapBounds(const std::string& sLevelName);
	void CollectAnchors(const std::string& sEntities, bool bIncludeLive);
	void ParseEntityAnchors(const std::string& sEntities);
	void CollectLiveAnchors();
	void BeginMapLoad();

	// Bake pipeline.
	bool TryLoadCache();
	bool SaveCache() const;
	bool StartBakeFromGeometry();
	void CancelBakeAndJoin();
	void JoinBakeThreads();
	void OnBakeComplete();
	void FinalizeTiles(bool bGenerateLinks);

	// Graph helpers.
	void AssignNodeIds();
	void BuildIntraTileAdjacency();
	void BuildSeamAdjacency(std::vector<NavV2Link_t>* jumps);
	void BuildNodeLookup();
	void BuildSpatialGrid();
	void GenerateOffMeshLinks(const std::vector<NavV2Link_t>& seamJumps);
	bool QueryNearestSurface(float flX, float flY, float flMinZ, float flMaxZ, float flRadiusXY,
		uint32_t uIgnoreNode, uint32_t& uOutNode, Vector& vOutPoint, float& flOutDistXY,
		std::span<const NavV2Floor_t> floors = {}, bool bOnlyKept = false) const;
	bool IsDirectNeighbor(uint32_t uFrom, uint32_t uTo) const;
	void PruneComponents();
	void UpdateVisualCache(const CNavEngineV2& graph, CTFPlayer* local);
	void ClearVisualCache();
	void ClearVisualEntries();
	void BuildVisualSelection(const CNavEngineV2& graph, uint32_t uSourceNode, const Vector& vSourcePoint,
		float flDrawDistance);
	void PublishVisualSnapshot(const CNavEngineV2& graph);

	// Threading.
	static void BakeWorker(std::shared_ptr<BakeContext> pCtx);
	static void BakeOneTile(const BakeContext& tCtx, size_t uIndex, std::vector<NavV2Tri_t>& vOutTris, int& iInputTris);

	// Diagnostics.
	void WriteDiag(const char* szStage) const;

public:
	static constexpr uint64_t kDoorLifecycleWake = 1ull << 32;
	static constexpr uint64_t kDoorLifecycleRemoved = 1ull << 33;
	static constexpr uint64_t kDoorLifecycleReleased = 1ull << 34;
	static void PublishDoorLifecycle(int index, uint32_t handle, uint64_t flag);
	static void PublishAttachedLifecycle(int index, uint32_t handle);
	static void InstallEntityProxyHooks();
	static void UninstallEntityProxyHooks();
	CNavEngineV2();
	~CNavEngineV2();
	void Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd);
	void RenderImGui(ImDrawList* pDrawList);
	void Reset();
	void OnLevelInitPreEntity(const char* szMapName, const char* szEntities);

	bool IsReady() const { return m_ePhase == EPhase::Ready; }
	bool IsMoveLinearEntity(CBaseEntity* pEntity) const;
	uint32_t Revision() const { return m_revision; }
	void SetDoorBlocked(int index, bool blocked);
	// Map I/O event wake from Events.cpp / trigger touch; schedule only matching
	// script obstacles for revalidation instead of polling every entity.
	void NotifyMapEvent(uint8_t eventMask);
	// Per-entity callback fired by the global Source hooks when a watched
	// entity's transform/collision/network state changes. Fast rejects
	// non-watched entities without touching wake lists.
	void NotifyEntityChanged(CBaseEntity* pEntity, bool bForce = false);
	struct V2PathResult_t
	{
		uint64_t m_uRequestId = 0;
		uint64_t m_uWorldGeneration = 0;
		uint32_t m_uRevision = 0;
		int m_iPriority = 0;
		bool m_bRepathOnFail = false;
		bool m_bIgnoreTraces = false;
		bool m_bCancelled = false;
		bool m_bOk = false;
		Vector m_vStart = {};
		Vector m_vDestination = {};
		std::vector<NavV2Waypoint_t> m_vPath;
	};
	bool HasActiveAttachedPads() const;
	bool SubmitPath(uint64_t uRequestId, uint64_t uWorldGeneration, const Vector& vStart, const Vector& vGoal,
		int iPriority, bool bRepathOnFail, bool bIgnoreTraces, const char** ppFailReason = nullptr);
	bool PollPath(V2PathResult_t& outResult);
	void CancelPathQueries();
	struct V2ReachResult_t
	{
		uint32_t m_uRequestId = 0;
		uint32_t m_uRevision = 0;
		Vector m_vStart = {};
		std::vector<uint8_t> m_vReachable;
		bool m_bOk = false;
	};
	bool ComputeCostField(const Vector& vStart, std::vector<float>& vOutCosts, uint32_t& uOutRevision, float flMaxCost = FLT_MAX) const;
	bool SampleCostField(const std::vector<float>& vCosts, const Vector& vGoal, uint32_t uRevision, float& flOutCost) const;
	// Admissible multi-target A*: heuristic is min distance across all snapped
	// goals, including the final leg inside the goal triangle, returning the
	// exact closest reachable goal and its path.
	bool FindNearestPath(const Vector& vStart, std::span<const Vector> vGoals, size_t& uOutGoalIndex,
		std::vector<NavV2Waypoint_t>& vOutPath, float& flOutCost) const;
	bool SubmitReachability(const Vector& vStart, const std::vector<Vector>& vGoals, uint32_t uRequestId = 0);
	bool PollReachability(V2ReachResult_t& outResult);
	bool ValidateCorridor(const Vector& vStart, std::span<const NavV2Waypoint_t> vWaypoints) const;
	bool FindPath(const Vector& start, const Vector& goal, std::vector<NavV2Waypoint_t>& path) const;
	bool CrossesDoor(const Vector& a, const Vector& b) const;
	bool ResolveAttachedPoint(uint32_t uHandle, const Vector& vLocal, Vector& vWorld) const;
	bool ValidateAttachedTransition(uint8_t action, uint32_t fromHandle, const Vector& from,
		uint32_t toHandle, const Vector& to) const;
	bool HasNavmeshNear(const Vector& vPos, float flXYTolerance = 96.f, float flZTolerance = 96.f) const;
	std::string RunBenchmark(int iIterations = 3) const;
	// Populates an in-memory legacy CNavFile from the immutable V2 base mesh so
	// gameplay jobs/hazards/goal queries work without any .nav file on disk.
	void BuildLegacyNavFile(CNavFile& out);
};

ADD_FEATURE(CNavEngineV2, NavEngineV2);
