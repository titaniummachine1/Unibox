#include "NavEngineV2.h"
#include "NavV2Geometry.h"
#include "../../Utils/NetVars/NetVars.h"

// Includes NavV2Cuts.inl (incremental cuts/props/visualizers/scripted obstacles + dynamic pads + large/sloped flat tracktrain pads + dormant/unbound/stuck/team-owned door handling) and NavV2Routing.inl (A* routing with hazards, kept-surface snapping, and trigger-door access diagnostics).

#include "../NavBot/TFConstants.h"
#include "../NavBot/Hazards.h"
#include "../../SDK/Helpers/TraceFilters/TraceFilters.h"
#include <ImGui/imgui.h>
#include <Recast/Recast.h>
#include <clipper2/clipper.h>
#include <clipper2/clipper.triangulation.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <format>
#include <fstream>
#include <limits>
#include <numeric>
#include <queue>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

// Object-attached walkable top definitions/runtime owned by CNavEngineV2.
// Root owns discovered definitions and latest pushed poses; each cut graph owns
// its node bindings, validity and dynamic arc tables.
struct NavV2Transform_t
{
	float m[3][4] = {};
};
struct NavV2AttachedPadDef_t
{
	uint32_t m_uHandle = 0;
	int m_iEntIndex = 0;
	Vector m_vLocalTris[6] = {};
	uint8_t m_iArea = kNavV2AreaStand;
};
struct NavV2AttachedCachedLink_t
{
	uint32_t m_uFrom = kNavV2NoNode;
	uint32_t m_uTo = kNavV2NoNode;
	Vector m_vFrom = {};
	Vector m_vTo = {};
	uint8_t m_iType = 0;
};
struct NavV2AttachedPadRuntime_t
{
	uint32_t m_uDefIndex = 0;
	uint32_t m_uHandle = 0;
	uint32_t m_uTile = 0;
	uint32_t m_uNodeBase = 0;
	uint32_t m_uNodeCount = 0;
	matrix3x4 m_tLastTransform{};
	Vector m_vLastCenter = {};
	bool m_bHasTransform = false;
	bool m_bValid = false;
	bool m_bHasIncoming = false;
	bool m_bHasOutgoing = false;
	bool m_bLinksDirty = true;
	std::vector<NavV2AttachedCachedLink_t> m_vLinks;
};
struct NavV2AttachedRuntime_t
{
	uint32_t m_uDefsRevision = 0;
	uint32_t m_uBaseArcCount = 0;
	uint64_t m_uApplyCount = 0;
	uint64_t m_uDynRejected = 0;
	uint64_t m_uWalkFailSlope = 0;
	uint64_t m_uWalkFailClear = 0;
	uint64_t m_uCandFloors = 0;
	uint64_t m_uGeoRejects = 0;
	uint64_t m_uHullRejects = 0;
	uint64_t m_uStepAttempts = 0, m_uStepAccepted = 0;
	uint64_t m_uJumpAttempts = 0, m_uJumpAccepted = 0;
	uint64_t m_uDropAttempts = 0, m_uDropAccepted = 0;
	uint64_t m_uHullTraces = 0;
	double m_flDynValidationUs = 0.0;
	std::unordered_map<uint32_t, uint32_t> m_mCompNode;
	std::vector<std::vector<uint32_t>> m_vOverlayAdj;
	std::vector<NavV2AttachedPadRuntime_t> m_vPads;
	std::vector<uint32_t> m_vDynHead;
	std::vector<uint32_t> m_vDynNext;
	std::vector<uint32_t> m_vDynFrom;
};
struct NavV2AttachedRoot_t
{
	std::vector<NavV2AttachedPadDef_t> m_vDefs;
	std::vector<NavV2Transform_t> m_vTransforms;
	std::vector<uint8_t> m_vTransformValid;
	uint64_t m_uNotifyCount = 0;
	uint64_t m_uReconcileReads = 0;
	uint64_t m_uWorkerBuilds = 0;
	uint32_t m_uDefsRevision = 0;
};

// Lock-free per-entity mailbox shared by engine mutation hooks and the
// simulation-thread drain. Hooks only do atomic slot operations; all entity
// reads, geometry evaluation and container mutation stay in UpdateCuts.
struct NavV2EntityMailbox_t
{
	std::array<std::atomic<uint32_t>, 4096> watched{};
	std::array<std::atomic<uint64_t>, 64> dirtyBits{};
	std::array<std::atomic<uint64_t>, 64> rebuildBits{};
	std::array<std::atomic<uint64_t>, 64> discoverBits{};
	std::atomic<uint64_t> dirtySummary{ 0 };
	std::atomic<uint64_t> rebuildSummary{ 0 };
	std::atomic<uint64_t> discoverSummary{ 0 };
	std::atomic<uint64_t> notifyCount{ 0 };

	NavV2EntityMailbox_t()
	{
		for (auto& value : watched) value.store(0, std::memory_order_relaxed);
		for (auto& value : dirtyBits) value.store(0, std::memory_order_relaxed);
		for (auto& value : rebuildBits) value.store(0, std::memory_order_relaxed);
		for (auto& value : discoverBits) value.store(0, std::memory_order_relaxed);
	}
};
using NavV2AttachedMailbox_t = NavV2EntityMailbox_t;
static_assert(std::atomic<uint32_t>::is_always_lock_free);
static_assert(std::atomic<uint64_t>::is_always_lock_free);
NavV2EntityMailbox_t g_attachedMailbox;
NavV2EntityMailbox_t g_dynamicMailbox;
NavV2EntityMailbox_t g_scriptMailbox;
std::vector<int> g_vActiveDynWatches;
std::vector<int> g_vActiveScrWatches;

void NavV2MarkMailboxBits(std::array<std::atomic<uint64_t>, 64>& bits,
	std::atomic<uint64_t>& summary, int iIndex)
{
	if (iIndex <= 0 || iIndex >= 4096)
		return;
	const unsigned uWord = unsigned(iIndex) >> 6;
	bits[uWord].fetch_or(1ull << (iIndex & 63), std::memory_order_release);
	summary.fetch_or(1ull << uWord, std::memory_order_release);
}
void NavV2MarkAttachedBits(std::array<std::atomic<uint64_t>, 64>& bits,
	std::atomic<uint64_t>& summary, int iIndex)
{
	NavV2MarkMailboxBits(bits, summary, iIndex);
}

void NavV2ResetMailbox(NavV2EntityMailbox_t& mailbox)
{
	for (auto& value : mailbox.watched) value.store(0, std::memory_order_release);
	for (auto& value : mailbox.dirtyBits) value.store(0, std::memory_order_release);
	for (auto& value : mailbox.rebuildBits) value.store(0, std::memory_order_release);
	for (auto& value : mailbox.discoverBits) value.store(0, std::memory_order_release);
	mailbox.dirtySummary.store(0, std::memory_order_release);
	mailbox.rebuildSummary.store(0, std::memory_order_release);
	mailbox.discoverSummary.store(0, std::memory_order_release);
	mailbox.notifyCount.store(0, std::memory_order_release);
}
void NavV2ClearMailboxWatches(NavV2EntityMailbox_t& mailbox)
{
	for (auto& value : mailbox.watched) value.store(0, std::memory_order_release);
}
void NavV2ResetAttachedMailbox()
{
	NavV2ResetMailbox(g_attachedMailbox);
}
void NavV2ResetEntityMailboxes()
{
	NavV2ResetMailbox(g_attachedMailbox);
	NavV2ResetMailbox(g_dynamicMailbox);
	NavV2ResetMailbox(g_scriptMailbox);
	g_vActiveDynWatches.clear();
	g_vActiveScrWatches.clear();
}
void NavV2ClearEntityWatches()
{
	NavV2ClearMailboxWatches(g_attachedMailbox);
	NavV2ClearMailboxWatches(g_dynamicMailbox);
	NavV2ClearMailboxWatches(g_scriptMailbox);
	g_vActiveDynWatches.clear();
	g_vActiveScrWatches.clear();
}

void NavV2PublishAttachedWatches(const std::vector<NavV2AttachedPadDef_t>& vDefs)
{
	NavV2ClearMailboxWatches(g_attachedMailbox);
	for (const auto& def : vDefs)
		if (def.m_iEntIndex > 0 && def.m_iEntIndex < 4096 && def.m_uHandle)
			g_attachedMailbox.watched[size_t(def.m_iEntIndex)].store(def.m_uHandle, std::memory_order_release);
}


// Attached node ownership is a static property of the runtime binding and must
// not depend on current transform validity: an invalidated pad still owns its
// node range so it can never be mistaken for a static nav node.
static int NavV2AttachedPadOwner(const NavV2AttachedRuntime_t* pRuntime, uint32_t uNode)
{
	if (!pRuntime)
		return -1;
	for (size_t pi = 0; pi < pRuntime->m_vPads.size(); ++pi)
	{
		const auto& pad = pRuntime->m_vPads[pi];
		if (uNode >= pad.m_uNodeBase && uNode < pad.m_uNodeBase + pad.m_uNodeCount)
			return int(pi);
	}
	return -1;
}

static bool NavV2TransformAttachedPoint(const matrix3x4& mat, const Vector& local, Vector& world)
{
	world = {
		mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
		mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
		mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
	};
	return std::isfinite(world.x) && std::isfinite(world.y) && std::isfinite(world.z);
}

static bool NavV2WorldToAttachedLocal(const matrix3x4& mat, const Vector& world, Vector& local)
{
	const float a = mat[0][0], b = mat[0][1], c = mat[0][2];
	const float d = mat[1][0], e = mat[1][1], f = mat[1][2];
	const float g = mat[2][0], h = mat[2][1], i = mat[2][2];
	const float det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
	if (!std::isfinite(det) || std::fabs(det) < 1e-8f)
		return false;
	const float invDet = 1.f / det;
	const float inv00 = (e * i - f * h) * invDet;
	const float inv01 = (c * h - b * i) * invDet;
	const float inv02 = (b * f - c * e) * invDet;
	const float inv10 = (f * g - d * i) * invDet;
	const float inv11 = (a * i - c * g) * invDet;
	const float inv12 = (c * d - a * f) * invDet;
	const float inv20 = (d * h - e * g) * invDet;
	const float inv21 = (b * g - a * h) * invDet;
	const float inv22 = (a * e - b * d) * invDet;
	const float dx = world.x - mat[0][3];
	const float dy = world.y - mat[1][3];
	const float dz = world.z - mat[2][3];
	local = {
		inv00 * dx + inv01 * dy + inv02 * dz,
		inv10 * dx + inv11 * dy + inv12 * dz,
		inv20 * dx + inv21 * dy + inv22 * dz
	};
	return std::isfinite(local.x) && std::isfinite(local.y) && std::isfinite(local.z);
}

bool CNavEngineV2::ResolveAttachedPoint(uint32_t uHandle, const Vector& vLocal, Vector& vWorld) const
{
	if (!uHandle || !m_pAttachedRoot)
		return false;
	const auto& root = *m_pAttachedRoot;
	for (size_t di = 0; di < root.m_vDefs.size(); ++di)
	{
		if (root.m_vDefs[di].m_uHandle != uHandle)
			continue;
		if (di >= root.m_vTransforms.size() || di >= root.m_vTransformValid.size()
			|| !root.m_vTransformValid[di])
			return false;
		if (const auto* pRt = m_cutGraph ? m_cutGraph->m_pAttachedRuntime.get() : nullptr)
		{
			// During a cut-graph replacement the published runtime may still be
			// the previous or freshly-built revision. Root definitions/transforms
			// are authoritative; only enforce runtime pad validity when revisions
			// match, so stable anchors survive graph swaps.
			if (pRt->m_uDefsRevision == root.m_uDefsRevision)
			{
				bool bFoundPad = false;
				for (const auto& pad : pRt->m_vPads)
				{
					if (pad.m_uDefIndex != uint32_t(di))
						continue;
					bFoundPad = true;
					if (!pad.m_bValid)
						return false;
					break;
				}
				if (!bFoundPad)
					return false;
			}
		}
		matrix3x4 mat{};
		std::memcpy(mat, root.m_vTransforms[di].m, sizeof(matrix3x4));
		return NavV2TransformAttachedPoint(mat, vLocal, vWorld);
	}
	return false;
}

// Simulation-owned visualization state. The render thread never touches this
// cache or the navigation graph; it only receives immutable snapshots.
struct CNavEngineV2::VisualCache_t
{
	struct Selection_t
	{
		uint32_t m_uNode = kNavV2NoNode;
		float m_flDistance = 0.f;
		Vector m_vPivotBary = { 1.f / 3.f, 1.f / 3.f, 1.f / 3.f };
	};
	struct Entry_t
	{
		NavV2Tri_t m_tBase{};
		uint8_t m_iStyle = kNavV2AreaStand;
		uint8_t m_iBoundary = 0;
		Vector m_vPivotBary = { 1.f / 3.f, 1.f / 3.f, 1.f / 3.f };
		float m_flDistance = 0.f;
		float m_flProgress = 0.f;
		float m_flTarget = 0.f;
		float m_flDelay = 0.f;
		bool m_bSelected = false;
	};
	struct HeapItem_t
	{
		float m_flDistance = 0.f;
		uint32_t m_uState = 0;
	};

	std::unordered_map<uint32_t, Entry_t> m_mEntries;
	std::vector<Selection_t> m_vSelection;
	std::vector<std::pair<Vector, Vector>> m_vLinkEdges;
	std::vector<std::pair<uint32_t, uint32_t>> m_vLinkLookup;
	struct GhostTri_t
	{
		Vector m_vA = {};
		Vector m_vB = {};
		Vector m_vC = {};
		uint8_t m_iBoundary = 7;
	};
	std::vector<GhostTri_t> m_vCachedGhosts;
	const CNavEngineV2* m_pGhostCutGraph = nullptr;
	uint32_t m_uGhostRevision = 0;
	size_t m_uGhostCutCount = 0;
	uint64_t m_uGhostCutsHash = 0;
	Vector m_vGhostMin{};
	Vector m_vGhostMax{};
	bool m_bGhostCacheValid = false;

	std::vector<float> m_vStateDist;
	std::vector<uint32_t> m_vStateStamp;
	std::vector<float> m_vNodeDist;
	std::vector<uint32_t> m_vNodeStamp;
	std::vector<HeapItem_t> m_vHeap;
	uint32_t m_uFloodGeneration = 0;

	const CNavEngineV2* m_pGraph = nullptr;
	uint32_t m_uRevision = 0;
	uint32_t m_uSourceNode = kNavV2NoNode;
	Vector m_vSourcePoint{};
	uint64_t m_uHardHazardRevision = 0;
	int m_iHazardTeam = 0;
	float m_flDrawDistance = -1.f;
	bool m_bFiltered = false;
	bool m_bInitialized = false;
	bool m_bNeedFlood = true;
	bool m_bNeedPublish = true;
	bool m_bLinksDirty = true;
	bool m_bLinkLookupValid = false;
	double m_dLastUpdateTime = 0.0;
	double m_dSnapLostSince = 0.0;

	uint64_t m_uFloods = 0;
	uint64_t m_uVisitedStates = 0;
	uint64_t m_uVisitedArcs = 0;
	uint64_t m_uSelectedNodes = 0;
	uint64_t m_uPublishedTris = 0;
	uint64_t m_uPublishedLinks = 0;
	uint64_t m_uSnapshotGeneration = 0;
	uint64_t m_uBudgetHit = 0;
};

CNavEngineV2::CNavEngineV2() = default;

namespace
{
	// Solid prop_dynamic visuals parented to map doors (e.g. shoji paper wall
	// panels) move with the door and are not independent obstacles. The live
	// client entity does not expose a usable move-parent in every case, so
	// remember their map-lump model/closed-origin descriptors and skip them in
	// the prop scan; the real door's script obstacle owns passability.
	struct NavV2ParentedDoorVisual_t
	{
		std::string m_sModel;
		Vector m_vOrigin{};
	};
	std::vector<NavV2ParentedDoorVisual_t> g_vParentedDoorVisuals;

	struct NavV2StaticDynamicProp_t
	{
		std::string m_sModel;
		Vector m_vOrigin{};
	};
	std::vector<NavV2StaticDynamicProp_t> g_vStaticDynamicProps;

	constexpr int kAttachedPadTileTx = 1000000;

	class CNavV2StaticTraceFilter : public ITraceFilter
	{
	public:
		bool ShouldHitEntity(IHandleEntity* pHandleEntity, int nContentsMask) override
		{
			if (!pHandleEntity)
				return false;
			auto pEntity = reinterpret_cast<CBaseEntity*>(pHandleEntity);
			if (!pEntity)
				return false;
			// World brushes only (entindex 0). Static props bypass ShouldHitEntity
			// under TRACE_EVERYTHING and still collide; all brush entities are dynamic.
			return pEntity->entindex() == 0;
		}
		TraceType_t GetTraceType() const override { return TRACE_EVERYTHING; }
	};

	class CNavV2AttachedTraceFilter : public ITraceFilter
	{
	public:
		CBaseEntity* m_pSelfTrain = nullptr;
		CBaseEntity* m_pSelfTrain2 = nullptr;
		bool ShouldHitEntity(IHandleEntity* pHandleEntity, int nContentsMask) override
		{
			if (!pHandleEntity)
				return false;
			auto* pEntity = reinterpret_cast<CBaseEntity*>(pHandleEntity);
			if (!pEntity)
				return false;
			if (pEntity->entindex() == 0)
				return (nContentsMask & CONTENTS_SOLID) != 0;
			if (pEntity == m_pSelfTrain || pEntity == m_pSelfTrain2)
				return false;
			if ((m_pSelfTrain && pEntity->GetRootMoveParent() == m_pSelfTrain)
				|| (m_pSelfTrain2 && pEntity->GetRootMoveParent() == m_pSelfTrain2))
				return false;
			switch (pEntity->GetClassID())
			{
			case ETFClassID::CBaseDoor:
			case ETFClassID::CBasePropDoor:
			case ETFClassID::CFuncTrackTrain:
			case ETFClassID::CObjectCartDispenser:
			case ETFClassID::CDynamicProp:
			case ETFClassID::CPhysicsProp:
			case ETFClassID::CPhysicsPropMultiplayer:
			case ETFClassID::CFuncConveyor:
			case ETFClassID::CPhysBox:
			case ETFClassID::CPhysBoxMultiplayer:
			case ETFClassID::CBreakableProp:
			case ETFClassID::CFuncRotating:
				return (nContentsMask & CONTENTS_MOVEABLE) != 0;
			case ETFClassID::CFuncRespawnRoomVisualizer:
				return (nContentsMask & CONTENTS_PLAYERCLIP) != 0;
			default:
				return false;
			}
		}
		TraceType_t GetTraceType() const override { return TRACE_EVERYTHING; }
	};

	class CNavV2WorldOnlyTraceFilter : public ITraceFilter
	{
	public:
		bool ShouldHitEntity(IHandleEntity* pHandleEntity, int nContentsMask) override
		{
			if (!pHandleEntity)
				return false;
			auto pEntity = reinterpret_cast<CBaseEntity*>(pHandleEntity);
			return pEntity && pEntity->entindex() == 0;
		}
		// World-only traces return straight after the lock-free CM_BoxTrace world
		// test, making them safe to call from the Recast worker threads.
		TraceType_t GetTraceType() const override { return TRACE_WORLD_ONLY; }
	};

	// Generic script-obstacle door probe: uses the closed doorway pose parsed
	// from the map entity lump and probes live collision with bidirectional
	// player-hull sweeps through the doorway.
	bool ComputeScriptDoorProbe(CBaseEntity* pDoor, const Vector& vClosedOrigin, const Vector& vClosedAngles,
		Vector& vCenter, Vector& vNormal, float& flHalfThick, float& flFloorZ)
	{
		if (!pDoor)
			return false;
		Vector vMins{}, vMaxs{};
		bool bHaveBounds = false;
		if (ICollideable* pCol = pDoor->GetCollideable())
		{
			const Vector a = pCol->OBBMins(), b = pCol->OBBMaxs();
			if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z)
				&& std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z)
				&& b.x > a.x + 0.05f && b.y > a.y + 0.05f && b.z > a.z + 0.05f)
			{
				vMins = a; vMaxs = b; bHaveBounds = true;
			}
		}
		if (!bHaveBounds)
		{
			vMins = pDoor->m_vecMins(); vMaxs = pDoor->m_vecMaxs();
			if (!(vMaxs.x > vMins.x + 0.05f && vMaxs.y > vMins.y + 0.05f && vMaxs.z > vMins.z + 0.05f))
				return false;
		}
		matrix3x4 tMat{};
		Math::AngleMatrix(vClosedAngles, tMat, true);
		tMat[0][3] = vClosedOrigin.x;
		tMat[1][3] = vClosedOrigin.y;
		tMat[2][3] = vClosedOrigin.z;
		const float flDx = vMaxs.x - vMins.x, flDy = vMaxs.y - vMins.y;
		const int iAxis = flDx <= flDy ? 0 : 1;
		vNormal = { tMat[0][iAxis], tMat[1][iAxis], 0.f };
		const float flLen = std::sqrt(vNormal.x * vNormal.x + vNormal.y * vNormal.y);
		if (flLen < 0.5f)
			return false;
		vNormal.x /= flLen; vNormal.y /= flLen;
		const Vector vLCenter{ (vMins.x + vMaxs.x) * 0.5f, (vMins.y + vMaxs.y) * 0.5f, (vMins.z + vMaxs.z) * 0.5f };
		vCenter = {
			tMat[0][0] * vLCenter.x + tMat[0][1] * vLCenter.y + tMat[0][2] * vLCenter.z + tMat[0][3],
			tMat[1][0] * vLCenter.x + tMat[1][1] * vLCenter.y + tMat[1][2] * vLCenter.z + tMat[1][3],
			tMat[2][0] * vLCenter.x + tMat[2][1] * vLCenter.y + tMat[2][2] * vLCenter.z + tMat[2][3]
		};
		float flMinZ = FLT_MAX;
		for (int c = 0; c < 8; ++c)
		{
			const Vector local = {
				(c & 1) ? vMaxs.x : vMins.x,
				(c & 2) ? vMaxs.y : vMins.y,
				(c & 4) ? vMaxs.z : vMins.z
			};
			const float z = tMat[2][0] * local.x + tMat[2][1] * local.y + tMat[2][2] * local.z + tMat[2][3];
			if (!std::isfinite(z)) return false;
			flMinZ = std::min(flMinZ, z);
		}
		if (!std::isfinite(vCenter.x) || !std::isfinite(vCenter.y) || !std::isfinite(vCenter.z))
			return false;
		vCenter.z = flMinZ;
		flHalfThick = 0.5f * (iAxis == 0 ? flDx : flDy);
		flFloorZ = flMinZ;
		return true;
	}

	bool ScriptDoorPassableByHull(CTFPlayer* pLocal, CBaseEntity* pDoor, const Vector& vClosedOrigin, const Vector& vClosedAngles)
	{
		if (!I::EngineTrace)
			return false;
		Vector vCenter{}, vNormal{};
		float flHalfThick = 0.f, flFloorZ = 0.f;
		if (!ComputeScriptDoorProbe(pDoor, vClosedOrigin, vClosedAngles, vCenter, vNormal, flHalfThick, flFloorZ))
			return false;
		Vector vBase = vCenter;
		vBase.z += 1.f;
		const float flReach = flHalfThick + 64.f;
		const Vector vA = vBase - vNormal * flReach;
		const Vector vB = vBase + vNormal * flReach;
		static const Vector vMins = { -24.f, -24.f, 16.f };
		static const Vector vMaxs = { 24.f, 24.f, 82.f };
		auto fSweep = [&](const Vector& vStart, const Vector& vEnd) -> bool
		{
			CTraceFilterWorldAndPropsOnly tFilter(pLocal);
			CGameTrace tTrace{};
			SDK::TraceHull(vStart, vEnd, vMins, vMaxs, MASK_PLAYERSOLID, &tFilter, &tTrace);
			return !tTrace.startsolid && !tTrace.allsolid && tTrace.fraction >= 0.999f;
		};
		return fSweep(vA, vB) && fSweep(vB, vA);
	}

	bool NavV2TraceClear(const Vector& a, const Vector& b, float height = 62.f)
	{
		if (!I::EngineTrace)
			return true;
		auto fSweep = [height](const Vector& vStart, const Vector& vEnd) -> bool
		{
			Ray_t ray;
			const Vector vMins = { -24.f, -24.f, 0.f };
			const Vector vMaxs = { 24.f, 24.f, height };
			ray.Init(vStart + Vector(0.f, 0.f, 2.f), vEnd + Vector(0.f, 0.f, 2.f), vMins, vMaxs);
			CNavV2StaticTraceFilter filter;
			trace_t tr = {};
			I::EngineTrace->TraceRay(ray, MASK_PLAYERSOLID, &filter, &tr);
			return !tr.startsolid && !tr.allsolid && tr.fraction >= 0.999f;
		};
		// Bidirectional: Source displacement collision is one-sided, so a reverse
		// sweep catches frontfaces that a forward-only sweep passes straight through
		// (e.g. drop links from a rock ceiling attic down into the tunnel).
		return fSweep(a, b) && fSweep(b, a);
	}

	// Drop validation: go horizontally out from the ledge at source height, then
	// straight down onto the landing. Avoids clipping 90-degree balcony/roof corners.
	bool NavV2TraceClearDrop(const Vector& p, const Vector& hit)
	{
		const Vector corner = { hit.x, hit.y, p.z };
		return NavV2TraceClear(p, corner) && NavV2TraceClear(corner, hit);
	}

	struct NavV2MeshTri_t
	{
		Vector a{}, b{}, c{};
		float m_flAreaXY = 0.f;
	};

	struct NavV2TopQuad_t
	{
		Vector m_vCorners[4] = {};
		uint8_t m_iArea = kNavV2AreaStand;
	};

	struct NavV2MeshTopCache_t
	{
		uint32_t m_uHandle = 0;
		const model_t* m_pModel = nullptr;
		matrix3x4 m_tTransform{};
		std::vector<NavV2TopQuad_t> m_vTops;
	};

	std::unordered_map<const model_t*, std::vector<NavV2MeshTri_t>> g_mDynamicModelTris;
	std::unordered_map<int, NavV2MeshTopCache_t> g_mDynamicMeshTops;

	const std::vector<NavV2MeshTri_t>& NavV2GetModelUpTris(const model_t* pModel)
	{
		static const std::vector<NavV2MeshTri_t> sEmpty;
		if (!pModel || !I::ModelInfoClient || !I::PhysicsCollision)
			return sEmpty;
		auto it = g_mDynamicModelTris.find(pModel);
		if (it != g_mDynamicModelTris.end())
			return it->second;
		std::vector<NavV2MeshTri_t> vOut;
		try
		{
			vcollide_t* pVC = I::ModelInfoClient->GetVCollide(pModel);
			if (pVC && pVC->solids)
			{
				for (unsigned short s = 0; s < pVC->solidCount; ++s)
				{
					CPhysCollide* pSolid = pVC->solids[s];
					if (!pSolid)
						continue;
					Vec3* pVerts = nullptr;
					const int iVerts = I::PhysicsCollision->CreateDebugMesh(pSolid, &pVerts);
					if (iVerts <= 0 || !pVerts)
						continue;
					for (int v = 0; v + 2 < iVerts; v += 3)
					{
						// Debug mesh is DirectX CW (inward); flip to Source CCW outward.
						const Vector a = pVerts[v], b = pVerts[v + 2], c = pVerts[v + 1];
						const Vector n = (b - a).Cross(c - a);
						const float flLen = n.Length();
						if (flLen < 1e-4f)
							continue;
						const float flNz = n.z / flLen;
						if (flNz < 0.68f)
							continue;
						const float flArea = n.z * 0.5f;
						if (flArea < 24.f)
							continue;
						vOut.push_back({ a, b, c, flArea });
					}
					I::PhysicsCollision->DestroyDebugMesh(iVerts, pVerts);
				}
			}
		}
		catch (...) {}
		std::sort(vOut.begin(), vOut.end(), [](const NavV2MeshTri_t& x, const NavV2MeshTri_t& y)
		{
			if (std::fabs(x.m_flAreaXY - y.m_flAreaXY) > 0.01f)
				return x.m_flAreaXY > y.m_flAreaXY;
			if (x.a.x != y.a.x) return x.a.x < y.a.x;
			if (x.a.y != y.a.y) return x.a.y < y.a.y;
			return x.a.z < y.a.z;
		});
		if (vOut.size() > 384)
			vOut.resize(384);
		auto [ins, _] = g_mDynamicModelTris.emplace(pModel, std::move(vOut));
		return ins->second;
	}

	bool NavV2AppendMeshTops(const matrix3x4& mat, const model_t* pModel, std::vector<NavV2TopQuad_t>& vOut)
	{
		const auto& vTris = NavV2GetModelUpTris(pModel);
		if (vTris.empty())
			return false;
		bool bAny = false;
		for (const auto& t : vTris)
		{
			const Vector a = { mat[0][0] * t.a.x + mat[0][1] * t.a.y + mat[0][2] * t.a.z + mat[0][3],
				mat[1][0] * t.a.x + mat[1][1] * t.a.y + mat[1][2] * t.a.z + mat[1][3],
				mat[2][0] * t.a.x + mat[2][1] * t.a.y + mat[2][2] * t.a.z + mat[2][3] };
			const Vector b = { mat[0][0] * t.b.x + mat[0][1] * t.b.y + mat[0][2] * t.b.z + mat[0][3],
				mat[1][0] * t.b.x + mat[1][1] * t.b.y + mat[1][2] * t.b.z + mat[1][3],
				mat[2][0] * t.b.x + mat[2][1] * t.b.y + mat[2][2] * t.b.z + mat[2][3] };
			const Vector c = { mat[0][0] * t.c.x + mat[0][1] * t.c.y + mat[0][2] * t.c.z + mat[0][3],
				mat[1][0] * t.c.x + mat[1][1] * t.c.y + mat[1][2] * t.c.z + mat[1][3],
				mat[2][0] * t.c.x + mat[2][1] * t.c.y + mat[2][2] * t.c.z + mat[2][3] };
			const Vector n = (b - a).Cross(c - a);
			const float flLen = n.Length();
			if (flLen < 1e-4f || n.z / flLen < 0.68f)
				continue;
			if (n.z * 0.5f < 24.f)
				continue;
			const Vector ctr = (a + b + c) * (1.f / 3.f);
			const Vector vA = { ctr.x, ctr.y, ctr.z + 1.f };
			const Vector vB = { ctr.x, ctr.y, ctr.z + 2.f };
			uint8_t uArea = 0;
			if (NavV2TraceClear(vA, vB, TFGame::HULL_HEIGHT))
				uArea = kNavV2AreaStand;
			else if (NavV2TraceClear(vA, vB, TFGame::HULL_DUCK_HEIGHT))
				uArea = kNavV2AreaCrouch;
			if (!uArea)
				continue;
			NavV2TopQuad_t top;
			top.m_vCorners[0] = a;
			top.m_vCorners[1] = b;
			top.m_vCorners[2] = c;
			top.m_vCorners[3] = c;
			top.m_iArea = uArea;
			vOut.push_back(top);
			bAny = true;
			if (vOut.size() >= 384)
				break;
		}
		return bAny;
	}

	bool NavV2AppendBoxTop(const matrix3x4& mat, const Vector& lmins, const Vector& lmaxs, std::vector<NavV2TopQuad_t>& vOut)
	{
		if (mat[2][2] <= 0.94f)
			return false;
		const float flWidth = lmaxs.x - lmins.x, flDepth = lmaxs.y - lmins.y, flThick = lmaxs.z - lmins.z;
		if (flThick > 32.f || flWidth < 48.f || flDepth < 48.f)
			return false;
		const Vector local[4] = {
			{ lmins.x, lmins.y, lmaxs.z }, { lmaxs.x, lmins.y, lmaxs.z },
			{ lmaxs.x, lmaxs.y, lmaxs.z }, { lmins.x, lmaxs.y, lmaxs.z }
		};
		Vector corners[4];
		for (int i = 0; i < 4; ++i)
		{
			const Vector& v = local[i];
			corners[i] = { mat[0][0] * v.x + mat[0][1] * v.y + mat[0][2] * v.z + mat[0][3],
				mat[1][0] * v.x + mat[1][1] * v.y + mat[1][2] * v.z + mat[1][3],
				mat[2][0] * v.x + mat[2][1] * v.y + mat[2][2] * v.z + mat[2][3] };
		}
		const float flTopZ = (corners[0].z + corners[1].z + corners[2].z + corners[3].z) * 0.25f;
		for (auto& c : corners)
			c.z = flTopZ;
		const Vector ctr = (corners[0] + corners[1] + corners[2] + corners[3]) * 0.25f;
		const Vector vA = { ctr.x, ctr.y, flTopZ + 1.f };
		const Vector vB = { ctr.x, ctr.y, flTopZ + 2.f };
		uint8_t uArea = 0;
		if (NavV2TraceClear(vA, vB, TFGame::HULL_HEIGHT))
			uArea = kNavV2AreaStand;
		else if (NavV2TraceClear(vA, vB, TFGame::HULL_DUCK_HEIGHT))
			uArea = kNavV2AreaCrouch;
		if (!uArea)
			return false;
		double flSigned = 0.0;
		for (int i = 0; i < 4; ++i)
			flSigned += double(corners[i].x) * corners[(i + 1) % 4].y - double(corners[(i + 1) % 4].x) * corners[i].y;
		if (flSigned < 0.0)
			std::reverse(std::begin(corners), std::end(corners));
		NavV2TopQuad_t top;
		for (int i = 0; i < 4; ++i)
			top.m_vCorners[i] = corners[i];
		top.m_iArea = uArea;
		vOut.push_back(top);
		return true;
	}

	// True when the neighbor column contains raw solid geometry intersecting the
	// space a standing/crouching hull needs above this floor (wall, too-high step,
	// low ceiling). Open-air drop-offs return false so narrow ramps/catwalks are
	// not eroded away from their open sides.
	bool NavV2NeighborBlocked(const rcCompactHeightfield& chf, const rcHeightfield& hf, int x, int z, const rcCompactSpan& span, int dir)
	{
		const int nx = x + rcGetDirOffsetX(dir);
		const int nz = z + rcGetDirOffsetY(dir);
		if (nx < 0 || nz < 0 || nx >= hf.width || nz >= hf.height)
			return true;
		const int iLo = int(span.y) + chf.walkableClimb;
		const int iHi = int(span.y) + chf.walkableHeight;
		for (const rcSpan* s = hf.spans[nx + nz * hf.width]; s; s = s->next)
		{
			if (int(s->smax) > iLo && int(s->smin) < iHi)
				return true;
		}
		return false;
	}

	// Wall-only erosion: full agent-radius clearance from solid walls/ceilings,
	// zero erosion from open drop edges. Replaces rcErodeWalkableArea, which
	// treated open ramp sides exactly like walls and pinched narrow TF2 ramps
	// and doorways shut.
	void NavV2ErodeWalls(rcCompactHeightfield& chf, const rcHeightfield& hf, int iRadius)
	{
		const int w = chf.width;
		const int h = chf.height;
		const int stride = w;
		std::vector<unsigned char> dist(size_t(chf.spanCount), 0xff);
		for (int z = 0; z < h; ++z)
		{
			for (int x = 0; x < w; ++x)
			{
				const rcCompactCell& cell = chf.cells[x + z * stride];
				for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
				{
					if (chf.areas[i] == RC_NULL_AREA)
					{
						dist[size_t(i)] = 0;
						continue;
					}
					const rcCompactSpan& span = chf.spans[i];
					bool bWallBoundary = false;
					for (int dir = 0; dir < 4 && !bWallBoundary; ++dir)
					{
						const int con = rcGetCon(span, dir);
						if (con == RC_NOT_CONNECTED)
						{
							if (NavV2NeighborBlocked(chf, hf, x, z, span, dir))
								bWallBoundary = true;
							continue;
						}
						const int nx = x + rcGetDirOffsetX(dir);
						const int nz = z + rcGetDirOffsetY(dir);
						const int nIdx = int(chf.cells[nx + nz * stride].index) + con;
						if (nIdx < 0 || nIdx >= chf.spanCount || chf.areas[nIdx] == RC_NULL_AREA)
							bWallBoundary = true;
					}
					if (bWallBoundary)
						dist[size_t(i)] = 0;
				}
			}
		}

		auto relax = [&](int i, int ai, unsigned char uAdd)
		{
			const int v = std::min(255, int(dist[size_t(ai)]) + int(uAdd));
			if (v < int(dist[size_t(i)]))
				dist[size_t(i)] = (unsigned char)v;
		};
		// Chamfer distance transform (same metric as rcErodeWalkableArea: 2 cardinal, 3 diagonal).
		for (int z = 0; z < h; ++z)
		{
			for (int x = 0; x < w; ++x)
			{
				const rcCompactCell& cell = chf.cells[x + z * stride];
				for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
				{
					const rcCompactSpan& span = chf.spans[i];
					if (rcGetCon(span, 0) != RC_NOT_CONNECTED)
					{
						const int ax = x + rcGetDirOffsetX(0), az = z + rcGetDirOffsetY(0);
						const int ai = int(chf.cells[ax + az * stride].index) + rcGetCon(span, 0);
						const rcCompactSpan& aSpan = chf.spans[ai];
						relax(i, ai, 2);
						if (rcGetCon(aSpan, 3) != RC_NOT_CONNECTED)
						{
							const int bx = ax + rcGetDirOffsetX(3), bz = az + rcGetDirOffsetY(3);
							relax(i, int(chf.cells[bx + bz * stride].index) + rcGetCon(aSpan, 3), 3);
						}
					}
					if (rcGetCon(span, 3) != RC_NOT_CONNECTED)
					{
						const int ax = x + rcGetDirOffsetX(3), az = z + rcGetDirOffsetY(3);
						const int ai = int(chf.cells[ax + az * stride].index) + rcGetCon(span, 3);
						const rcCompactSpan& aSpan = chf.spans[ai];
						relax(i, ai, 2);
						if (rcGetCon(aSpan, 2) != RC_NOT_CONNECTED)
						{
							const int bx = ax + rcGetDirOffsetX(2), bz = az + rcGetDirOffsetY(2);
							relax(i, int(chf.cells[bx + bz * stride].index) + rcGetCon(aSpan, 2), 3);
						}
					}
				}
			}
		}
		for (int z = h - 1; z >= 0; --z)
		{
			for (int x = w - 1; x >= 0; --x)
			{
				const rcCompactCell& cell = chf.cells[x + z * stride];
				for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
				{
					const rcCompactSpan& span = chf.spans[i];
					if (rcGetCon(span, 2) != RC_NOT_CONNECTED)
					{
						const int ax = x + rcGetDirOffsetX(2), az = z + rcGetDirOffsetY(2);
						const int ai = int(chf.cells[ax + az * stride].index) + rcGetCon(span, 2);
						const rcCompactSpan& aSpan = chf.spans[ai];
						relax(i, ai, 2);
						if (rcGetCon(aSpan, 1) != RC_NOT_CONNECTED)
						{
							const int bx = ax + rcGetDirOffsetX(1), bz = az + rcGetDirOffsetY(1);
							relax(i, int(chf.cells[bx + bz * stride].index) + rcGetCon(aSpan, 1), 3);
						}
					}
					if (rcGetCon(span, 1) != RC_NOT_CONNECTED)
					{
						const int ax = x + rcGetDirOffsetX(1), az = z + rcGetDirOffsetY(1);
						const int ai = int(chf.cells[ax + az * stride].index) + rcGetCon(span, 1);
						const rcCompactSpan& aSpan = chf.spans[ai];
						relax(i, ai, 2);
						if (rcGetCon(aSpan, 0) != RC_NOT_CONNECTED)
						{
							const int bx = ax + rcGetDirOffsetX(0), bz = az + rcGetDirOffsetY(0);
							relax(i, int(chf.cells[bx + bz * stride].index) + rcGetCon(aSpan, 0), 3);
						}
					}
				}
			}
		}
		const unsigned char uMinDist = (unsigned char)(iRadius * 2);
		for (int i = 0; i < chf.spanCount; ++i)
		{
			if (dist[size_t(i)] < uMinDist)
				chf.areas[i] = RC_NULL_AREA;
		}
	}

	// -------------------------------------------------------------------------
	// Recast bake parameters (TF2 player hull: 48x48x82, duck 62, step 18).
	// -------------------------------------------------------------------------
	// Recast's cell clipping emits a pure vertical triangle lying exactly on a
	// voxel grid plane into the column on its positive side. A brush riser face
	// at e.g. X=-336 then bleeds into the adjacent walkable step column and its
	// tall null span overwrites the flat step. Nudge such faces 0.01 hu into the
	// solid side (opposite the outward normal) before rasterization.
	void NavV2NudgeGridAlignedVerticalTri(float* p, float flCellSize, float flMinX, float flMinZ)
	{
		const float ux = p[3] - p[0], uy = p[4] - p[1], uz = p[5] - p[2];
		const float vx = p[6] - p[0], vy = p[7] - p[1], vz = p[8] - p[2];
		const float nx = uy * vz - uz * vy;
		const float ny = uz * vx - ux * vz;
		const float nz = ux * vy - uy * vx;
		const float flLen = std::sqrt(nx * nx + ny * ny + nz * nz);
		if (flLen < 1e-6f || std::fabs(ny) > 1e-4f * flLen)
			return;
		auto fNearGrid = [&](float flCoord, float flMin)
		{
			const float flT = (flCoord - flMin) / flCellSize;
			return std::fabs(flT - std::round(flT)) < 1e-3f;
		};
		constexpr float kEps = 0.01f;
		const float flMinPX = std::min({ p[0], p[3], p[6] });
		const float flMaxPX = std::max({ p[0], p[3], p[6] });
		if (flMaxPX - flMinPX < 1e-3f)
		{
			if (fNearGrid(flMinPX, flMinX) && std::fabs(nx) > 1e-6f)
			{
				const float flShift = nx > 0.f ? -kEps : kEps;
				p[0] += flShift; p[3] += flShift; p[6] += flShift;
			}
			return;
		}
		const float flMinPZ = std::min({ p[2], p[5], p[8] });
		const float flMaxPZ = std::max({ p[2], p[5], p[8] });
		if (flMaxPZ - flMinPZ < 1e-3f && fNearGrid(flMinPZ, flMinZ) && std::fabs(nz) > 1e-6f)
		{
			const float flShift = nz > 0.f ? -kEps : kEps;
			p[2] += flShift; p[5] += flShift; p[8] += flShift;
		}
	}

	// Fill a convex world brush's interior into the raw heightfield as solid
	// RC_NULL_AREA spans. Recast otherwise only sees thin face shells, leaving
	// hollow interiors that turn buried faces (rock ceiling backfaces,
	// playerclip/func_detail geometry) into fake floors. This runs after triangle
	// rasterization with a small merge threshold so a buried lower floor span
	// (e.g. a floor triangle running under a steep ramp/wall brush) stays buried
	// instead of inheriting the solid top height and becoming a walkable face;
	// unwalkable triangles themselves are protected from inheriting walkable
	// area ids in RecastRasterization.cpp.
	void NavV2FillBrushSpans(rcContext& ctx, rcHeightfield& hf, const NavV2Geo::Brush_t& brush)
	{
		const auto& planes = brush.m_vPlanes;
		if (planes.size() < 4 || hf.cs <= 0.f)
			return;
		const int x0 = std::clamp(int(std::floor((brush.m_vMins.x - hf.bmin[0]) / hf.cs)), 0, hf.width - 1);
		const int x1 = std::clamp(int(std::floor((brush.m_vMaxs.x - hf.bmin[0]) / hf.cs)), 0, hf.width - 1);
		const int z0 = std::clamp(int(std::floor((brush.m_vMins.y - hf.bmin[2]) / hf.cs)), 0, hf.height - 1);
		const int z1 = std::clamp(int(std::floor((brush.m_vMaxs.y - hf.bmin[2]) / hf.cs)), 0, hf.height - 1);
		const float flMinY = hf.bmin[1];
		const float flMaxY = hf.bmax[1];
		for (int z = z0; z <= z1; ++z)
		{
			const float flSourceY = hf.bmin[2] + (float(z) + 0.5f) * hf.cs;
			for (int x = x0; x <= x1; ++x)
			{
				const float flSourceX = hf.bmin[0] + (float(x) + 0.5f) * hf.cs;
				float flLo = flMinY;
				float flHi = flMaxY;
				bool bInside = true;
				for (const auto& pl : planes)
				{
					// Source-space plane: nx*X + ny*Y + nz*Z <= w (outward normal).
					const float flConst = pl.x * flSourceX + pl.y * flSourceY - pl.w;
					if (std::fabs(pl.z) > 1e-4f)
					{
						const float flZ = -flConst / pl.z;
						if (pl.z > 0.f)
							flHi = std::min(flHi, flZ);
						else
							flLo = std::max(flLo, flZ);
					}
					else if (flConst > 0.05f)
					{
						bInside = false;
						break;
					}
					if (flLo >= flHi - 0.01f)
					{
						bInside = false;
						break;
					}
				}
				if (!bInside)
					continue;
				int smin = int(std::floor((flLo - flMinY) / hf.ch));
				int smax = int(std::ceil((flHi - flMinY) / hf.ch));
				smin = std::clamp(smin, 0, RC_SPAN_MAX_HEIGHT);
				smax = std::clamp(smax, 0, RC_SPAN_MAX_HEIGHT);
				if (smax > smin)
					rcAddSpan(&ctx, hf, x, z, (unsigned short)smin, (unsigned short)smax, RC_NULL_AREA, 1);
			}
		}
	}

	constexpr unsigned char kRawAreaSlope = 62; // input triangle slope > 12 deg (below RC_WALKABLE_AREA=63)

	constexpr float kCellSize = 6.f;           // hu per voxel (x/z): finer => keeps 64hu doors/ramps after erosion
	constexpr float kCellHeight = 2.f;         // hu per voxel (y): resolves 18hu TF2 stairs
	constexpr int kTileVoxels = 80;            // 80x80 voxel tiles = 480 hu
	constexpr float kTileWorld = kCellSize * kTileVoxels; // 480 hu
	constexpr int kWalkRadius = 4;             // 24 hu erosion radius = TF2 hull half-width
	constexpr uint8_t kRenderJump = 4, kRenderDuckJump = 5, kRenderDrop = 6, kRenderCutGhost = 7;
	constexpr int kWalkHeight = 31;            // 62 hu crouch clearance
	constexpr int kStandClearanceCells = 41;   // 82 hu standing clearance
	constexpr int kBorder = kWalkRadius + 3;   // 7 voxel overlap
	constexpr int kField = kTileVoxels + kBorder * 2; // 94
	constexpr float kWalkableSlope = 45.5f;    // TF2 stands only when normal.z >= 0.7 (~45.57 deg)
	constexpr int kMaxEdgeLen = kTileVoxels;
	constexpr float kMaxSimplificationError = 1.3f;
	constexpr int kMinRegionArea = 4;
	constexpr int kMergeRegionArea = 400;
	constexpr int kMaxVertsPerPoly = 6;
	constexpr float kDetailSampleDist = kCellSize * 6.f;      // 36 hu: resample ramps/stairs, flat rooms stay cheap
	constexpr float kDetailSampleMaxError = kCellHeight * 2.f; // 4 hu: follow floor creases without floating chords
	constexpr float kDropThreshold = 72.f;
	constexpr float kMaxDrop = 520.f;
	constexpr float kLinkRunSpeed = 300.f;
	constexpr float kSpatialCell = 128.f;
	constexpr uint32_t kCacheVersion = 76;
	constexpr size_t kMaxLinks = 24000;

	// Recast only checks ceiling clearance in each column centre, while the TF2
	// player hull spans the full 48x48 footprint. Near sloped/low overhangs
	// (wooden ramp edges, rock shelves) the hull shoulder/head can hit a ceiling
	// in an adjacent column even though every column centre passes. Check the raw
	// heightfield solid spans across the hull footprint and remove/downgrade
	// spans whose footprint clearance is insufficient.
	void NavV2ErodeCeilings(rcCompactHeightfield& chf, const rcHeightfield& hf, int iRadius)
	{
		const int stride = chf.width;
		const int w = chf.width;
		const int h = chf.height;
		const int iClimb = chf.walkableClimb;
		for (int z = 0; z < h; ++z)
		{
			for (int x = 0; x < w; ++x)
			{
				const rcCompactCell& cell = chf.cells[x + z * stride];
				for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
				{
					const uint8_t uArea = chf.areas[i];
					if (uArea == RC_NULL_AREA)
						continue;
					const rcCompactSpan& span = chf.spans[i];
					const int iFloor = int(span.y);
					const int iLo = iFloor + iClimb;
					const int iHiStand = iFloor + kStandClearanceCells;
					const int iHiCrouch = iFloor + kWalkHeight;
					bool bBlockedStand = false;
					bool bBlockedCrouch = false;
					for (int dz = -iRadius; dz <= iRadius && !bBlockedCrouch; ++dz)
					{
						const int nz = z + dz;
						for (int dx = -iRadius; dx <= iRadius && !bBlockedCrouch; ++dx)
						{
							const int nx = x + dx;
							if (nx < 0 || nz < 0 || nx >= w || nz >= h)
							{
								bBlockedStand = bBlockedCrouch = true;
								break;
							}
							for (const rcSpan* s = hf.spans[nx + nz * w]; s; s = s->next)
							{
								if (int(s->smax) <= iLo)
									continue;
								// A span whose solid starts at or below this floor is grounded
								// terrain, a step, or a wall, not an overhead ceiling. Solid
								// brush fills extend down to the brush bottom, so checking
								// only smax incorrectly treats higher ground within the hull
								// footprint as a low ceiling and erases stair/ramp edges.
								if (int(s->smin) <= iFloor)
									continue;
								// A thin floating ramp/step slab whose underside is within
								// step height above this floor is walkable approach terrain
								// (e.g. a 10hu-thick ramp lip extended over the floor), not
								// an overhead ceiling. Real ceilings have a non-walkable
								// underside or sit above step reach.
								if (s->area != RC_NULL_AREA && int(s->smin) <= iFloor + iClimb)
									continue;
								if (int(s->smin) < iHiStand)
									bBlockedStand = true;
								if (int(s->smin) < iHiCrouch)
								{
									bBlockedCrouch = true;
									break;
								}
							}
						}
					}
					if (bBlockedCrouch)
						chf.areas[i] = RC_NULL_AREA;
					else if (bBlockedStand && uArea != kNavV2AreaCrouch)
						chf.areas[i] = kNavV2AreaCrouch;
				}
			}
		}
	}


	inline uint64_t HashCombine(uint64_t h, uint64_t v)
	{
		h ^= v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
		return h;
	}

	// Diagnostics are opt-in: set UNIBOX_NAV_DIAG_DIR to write them. No
	// repository/workstation-specific path is baked into the module.
	std::ofstream OpenNavDiagFile(const char* szName, bool bAppend)
	{
		const char* szDir = std::getenv("UNIBOX_NAV_DIAG_DIR");
		if (!szDir || !*szDir)
			return {};
		std::error_code tError;
		const std::filesystem::path tDir(szDir);
		std::filesystem::create_directories(tDir, tError);
		return std::ofstream(tDir / szName, bAppend ? std::ios::app : std::ios::trunc);
	}

	// Binary stage captures for offline visual inspection, enabled per map by
	// a <cache>.stage sentinel or UNIBOX_NAV_STAGE_DIR.
	namespace NavStage
	{
		struct Tri_t { float v[9]; uint32_t area; };
		struct Point_t { float x, y, z; uint32_t area; };
		struct Box_t { float mins[3], maxs[3]; uint32_t kind; };

		template <typename T>
		void Write(const std::filesystem::path& path, const char* szMagic, const std::vector<T>& v)
		{
			std::ofstream f(path, std::ios::binary);
			if (!f)
				return;
			const uint32_t uCount = uint32_t(v.size());
			f.write(szMagic, 4);
			f.write(reinterpret_cast<const char*>(&uCount), 4);
			if (uCount)
				f.write(reinterpret_cast<const char*>(v.data()), std::streamsize(v.size() * sizeof(T)));
		}

		std::filesystem::path File(const std::string& sDir, const char* szName)
		{
			return std::filesystem::path(sDir) / szName;
		}

		std::string DirForCache(const std::string& sCachePath)
		{
			if (sCachePath.empty())
				return {};
			std::error_code ec;
			if (std::filesystem::exists(sCachePath + ".stage", ec))
				return sCachePath + ".stage.d";
			if (const char* szDir = std::getenv("UNIBOX_NAV_STAGE_DIR"); szDir && *szDir)
				return (std::filesystem::path(szDir) / std::filesystem::path(sCachePath).stem()).string();
			return {};
		}

		std::filesystem::path TileFile(const std::string& sDir, const char* szStage, int tx, int ty)
		{
			return std::filesystem::path(sDir) / "spans" / (std::string(szStage) + "_" + std::to_string(tx) + "_" + std::to_string(ty) + ".bin");
		}

		void WriteMeshTriangles(const std::filesystem::path& path, const NavV2Geo::Mesh_t& mesh)
		{
			std::vector<Tri_t> v;
			v.reserve(mesh.m_vIdx.size() / 3);
			for (size_t i = 0; i + 2 < mesh.m_vIdx.size(); i += 3)
			{
				const Vector& a = mesh.m_vVerts[mesh.m_vIdx[i]];
				const Vector& b = mesh.m_vVerts[mesh.m_vIdx[i + 1]];
				const Vector& c = mesh.m_vVerts[mesh.m_vIdx[i + 2]];
				Tri_t t{};
				t.v[0]=a.x; t.v[1]=a.y; t.v[2]=a.z; t.v[3]=b.x; t.v[4]=b.y; t.v[5]=b.z; t.v[6]=c.x; t.v[7]=c.y; t.v[8]=c.z;
				t.area = (i / 3 < mesh.m_vUnwalkable.size() && mesh.m_vUnwalkable[i / 3]) ? 0u : 1u;
				v.push_back(t);
			}
			Write(path, "NVT1", v);
		}

		void WriteTileTriangles(const std::filesystem::path& path, const std::vector<NavV2Tile_t>& tiles)
		{
			std::vector<Tri_t> v;
			for (const auto& tile : tiles)
			{
				if (tile.m_iTx >= kAttachedPadTileTx) continue;
				for (const auto& tr : tile.m_vTris)
				{
					Tri_t t{};
					t.v[0]=tr.m_vA.x; t.v[1]=tr.m_vA.y; t.v[2]=tr.m_vA.z;
					t.v[3]=tr.m_vB.x; t.v[4]=tr.m_vB.y; t.v[5]=tr.m_vB.z;
					t.v[6]=tr.m_vC.x; t.v[7]=tr.m_vC.y; t.v[8]=tr.m_vC.z;
					t.area = tr.m_iArea;
					v.push_back(t);
				}
			}
			Write(path, "NVT1", v);
		}

		void WriteWalkable(const std::filesystem::path& path, const std::vector<float>& verts,
			const std::vector<uint8_t>& areas)
		{
			std::vector<Tri_t> v;
			const size_t n = std::min(verts.size() / 9, areas.size());
			v.reserve(n);
			for (size_t i = 0; i < n; ++i)
			{
				if (areas[i] == RC_NULL_AREA)
					continue;
				const float* p = &verts[i * 9];
				Tri_t t{};
				t.v[0]=p[0]; t.v[1]=p[2]; t.v[2]=p[1];
				t.v[3]=p[3]; t.v[4]=p[5]; t.v[5]=p[4];
				t.v[6]=p[6]; t.v[7]=p[8]; t.v[8]=p[7];
				t.area = areas[i];
				v.push_back(t);
			}
			Write(path, "NVT1", v);
		}

		void WriteSpans(const std::filesystem::path& path, const rcCompactHeightfield& chf)
		{
			std::vector<Point_t> v;
			for (int z = 0; z < chf.height; ++z)
			{
				for (int x = 0; x < chf.width; ++x)
				{
					const rcCompactCell& cell = chf.cells[x + z * chf.width];
					for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
					{
						if (chf.areas[i] == RC_NULL_AREA)
							continue;
						Point_t p{};
						p.x = chf.bmin[0] + (float(x) + 0.5f) * chf.cs;
						p.y = chf.bmin[2] + (float(z) + 0.5f) * chf.cs;
						p.z = chf.bmin[1] + float(chf.spans[i].y) * chf.ch;
						p.area = chf.areas[i];
						v.push_back(p);
					}
				}
			}
			Write(path, "NVP1", v);
		}

		template <typename T>
		void WriteRenderSnapshot(const std::filesystem::path& path, const T& snapshot)
		{
			std::vector<Tri_t> v;
			v.reserve(snapshot.m_vTris.size());
			for (const auto& tr : snapshot.m_vTris)
			{
				Tri_t t{};
				t.v[0]=tr.m_vA.x; t.v[1]=tr.m_vA.y; t.v[2]=tr.m_vA.z;
				t.v[3]=tr.m_vB.x; t.v[4]=tr.m_vB.y; t.v[5]=tr.m_vB.z;
				t.v[6]=tr.m_vC.x; t.v[7]=tr.m_vC.y; t.v[8]=tr.m_vC.z;
				t.area = tr.m_iArea;
				v.push_back(t);
			}
			Write(path, "NVT1", v);
		}
	}

	uint64_t ComputeParamsHash(float stepHeight)
	{
		uint64_t h = 1469598103934665603ull;
		h = HashCombine(h, kCacheVersion);
		h = HashCombine(h, uint64_t(kCellSize * 100.f));
		h = HashCombine(h, uint64_t(kCellHeight * 100.f));
		h = HashCombine(h, kTileVoxels);
		h = HashCombine(h, kWalkRadius);
		h = HashCombine(h, std::bit_cast<uint32_t>(stepHeight));
		h = HashCombine(h, kWalkHeight);
		h = HashCombine(h, kStandClearanceCells);
		h = HashCombine(h, kBorder);
		h = HashCombine(h, uint64_t(kWalkableSlope * 100.f));
		h = HashCombine(h, kMaxEdgeLen);
		h = HashCombine(h, uint64_t(kMaxSimplificationError * 100.f));
		h = HashCombine(h, kMinRegionArea);
		h = HashCombine(h, kMergeRegionArea);
		h = HashCombine(h, kMaxVertsPerPoly);
		h = HashCombine(h, uint64_t(kDetailSampleDist * 100.f));
		h = HashCombine(h, uint64_t(kDetailSampleMaxError * 100.f));
		return h;
	}

	std::string NormalizeSlashes(std::string s)
	{
		std::replace(s.begin(), s.end(), '\\', '/');
		return s;
	}

	std::string StemOf(const std::string& sPath)
	{
		std::string s = NormalizeSlashes(sPath);
		const size_t uSlash = s.find_last_of('/');
		if (uSlash != std::string::npos)
			s = s.substr(uSlash + 1);
		const size_t uDot = s.find_last_of('.');
		if (uDot != std::string::npos)
			s = s.substr(0, uDot);
		return s;
	}

	uint64_t VertexKey(const Vector& v)
	{
		// 0.25 hu quantisation for edge matching inside a tile.
		const int64_t x = int64_t(std::llround(double(v.x) * 4.0)) & 0x1FFFFF;
		const int64_t y = int64_t(std::llround(double(v.y) * 4.0)) & 0x1FFFFF;
		const int64_t z = int64_t(std::llround(double(v.z) * 4.0)) & 0x1FFFFF;
		return (uint64_t(x) << 42) | (uint64_t(y) << 21) | uint64_t(z);
	}

	struct ClosestPoint_t
	{
		float m_flX = 0.f;
		float m_flY = 0.f;
		float m_flZ = 0.f;
		float m_flDist2 = 0.f;
	};

	ClosestPoint_t ClosestPointOnTriangleXY(const NavV2Tri_t& t, float qx, float qy)
	{
		const Vector& a = t.m_vA;
		const Vector& b = t.m_vB;
		const Vector& c = t.m_vC;
		const float v0x = b.x - a.x, v0y = b.y - a.y;
		const float v1x = c.x - a.x, v1y = c.y - a.y;
		const float v2x = qx - a.x, v2y = qy - a.y;
		const float den = v0x * v1y - v1x * v0y;
		if (std::fabs(den) > 1e-6f)
		{
			const float inv = 1.f / den;
			const float u = (v2x * v1y - v1x * v2y) * inv;
			const float v = (v0x * v2y - v2x * v0y) * inv;
			if (u >= -1e-4f && v >= -1e-4f && u + v <= 1.0001f)
			{
				const float w = 1.f - u - v;
				return { qx, qy, a.z * w + b.z * u + c.z * v, 0.f };
			}
		}

		auto fEdge = [&](const Vector& p0, const Vector& p1) -> ClosestPoint_t
		{
			const float ex = p1.x - p0.x, ey = p1.y - p0.y;
			const float len2 = ex * ex + ey * ey;
			float s = len2 > 1e-8f ? ((qx - p0.x) * ex + (qy - p0.y) * ey) / len2 : 0.f;
			s = std::clamp(s, 0.f, 1.f);
			const float px = p0.x + ex * s;
			const float py = p0.y + ey * s;
			const float pz = p0.z + (p1.z - p0.z) * s;
			const float dx = qx - px, dy = qy - py;
			return { px, py, pz, dx * dx + dy * dy };
		};
		ClosestPoint_t best = fEdge(a, b);
		const ClosestPoint_t e1 = fEdge(b, c);
		if (e1.m_flDist2 < best.m_flDist2)
			best = e1;
		const ClosestPoint_t e2 = fEdge(c, a);
		if (e2.m_flDist2 < best.m_flDist2)
			best = e2;
		return best;
	}

	inline float TriAreaXY(const NavV2Tri_t& t)
	{
		const float ax = t.m_vB.x - t.m_vA.x, ay = t.m_vB.y - t.m_vA.y;
		const float bx = t.m_vC.x - t.m_vA.x, by = t.m_vC.y - t.m_vA.y;
		return 0.5f * std::fabs(ax * by - ay * bx);
	}

	struct Dsu_t
	{
		std::vector<uint32_t> m_vParent;
		std::vector<uint8_t> m_vRank;

		explicit Dsu_t(uint32_t n) : m_vParent(n), m_vRank(n, 0)
		{
			std::iota(m_vParent.begin(), m_vParent.end(), 0u);
		}
		uint32_t Find(uint32_t x)
		{
			uint32_t r = x;
			while (m_vParent[r] != r)
				r = m_vParent[r];
			while (m_vParent[x] != x)
			{
				const uint32_t n = m_vParent[x];
				m_vParent[x] = r;
				x = n;
			}
			return r;
		}
		void Unite(uint32_t a, uint32_t b)
		{
			a = Find(a);
			b = Find(b);
			if (a == b)
				return;
			if (m_vRank[a] < m_vRank[b])
				std::swap(a, b);
			m_vParent[b] = a;
			if (m_vRank[a] == m_vRank[b])
				m_vRank[a]++;
		}
	};

	struct CacheHeader_t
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

	// ---------------- KeyValues entity parser --------------------------------
	bool NextToken(const std::string& s, size_t& uPos, std::string& sOut)
	{
		const size_t n = s.size();
		while (uPos < n && (s[uPos] == ' ' || s[uPos] == '\t' || s[uPos] == '\r' || s[uPos] == '\n'))
			uPos++;
		if (uPos >= n)
			return false;
		if (s[uPos] == '"')
		{
			uPos++;
			const size_t uStart = uPos;
			while (uPos < n && s[uPos] != '"')
				uPos++;
			sOut.assign(s, uStart, uPos - uStart);
			if (uPos < n)
				uPos++;
			return true;
		}
		if (s[uPos] == '{' || s[uPos] == '}')
		{
			sOut.assign(1, s[uPos++]);
			return true;
		}
		const size_t uStart = uPos;
		while (uPos < n && s[uPos] != ' ' && s[uPos] != '\t' && s[uPos] != '\r' && s[uPos] != '\n'
			&& s[uPos] != '{' && s[uPos] != '}' && s[uPos] != '"')
			uPos++;
		if (uPos == uStart)
		{
			uPos++;
			return false;
		}
		sOut.assign(s, uStart, uPos - uStart);
		return true;
	}

	int AnchorWeightForClass(std::string_view sClass)
	{
		if (sClass == "info_player_teamspawn" || sClass == "info_player_start"
			|| sClass == "team_control_point" || sClass == "trigger_capture_area"
			|| sClass == "func_capturezone" || sClass == "item_teamflag"
			|| sClass == "path_track" || sClass == "team_control_point_round")
			return 3;
		if (sClass.starts_with("item_healthkit") || sClass.starts_with("item_ammopack")
			|| sClass == "func_regenerate" || sClass == "item_healthkit_full"
			|| sClass == "item_ammopack_full" || sClass == "item_ammopack_small"
			|| sClass == "item_healthkit_small" || sClass == "item_healthkit_medium"
			|| sClass == "item_ammopack_medium")
			return 1;
		return 0;
	}
}

// -----------------------------------------------------------------------------
// Worker bake context
// -----------------------------------------------------------------------------
struct CNavEngineV2::BakeContext
{
	int walkClimb = 0;
	std::vector<float> m_vRecastVerts;       // 9 floats per triangle (Recast Y-up, winding-swapped)
	std::vector<uint8_t> m_vRecastAreas;     // one area id per input triangle
	std::vector<std::vector<int>> m_vTileInputs;
	std::vector<std::vector<NavV2Tri_t>> m_vTileTris;
	std::vector<int> m_vTileInputCounts;
	std::vector<int> m_vTileTx;
	std::vector<int> m_vTileTy;
	std::vector<NavV2Geo::Brush_t> m_vBrushes;
	std::vector<std::vector<int>> m_vTileBrushes;
	std::vector<Pane_t> m_vStaticSolids;
	std::atomic<size_t> m_uNext = 0;
	std::atomic<size_t> m_uCompleted = 0;
	std::atomic<bool> m_bCancel = false;
	mutable std::atomic<uint64_t> m_uVoidStripped = 0;
	int m_iMinTx = 0;
	int m_iMinTy = 0;
	int m_iCountX = 0;
	int m_iCountY = 0;
	float m_flYMin = 0.f;
	float m_flYMax = 0.f;
	std::string m_sStageDir;
	std::chrono::steady_clock::time_point m_tStart = {};
};

// -----------------------------------------------------------------------------
// Async V2 path query worker (immutable cut-graph / guarded base-graph queries)
// -----------------------------------------------------------------------------
struct CNavEngineV2::V2PathWorker_t
{
	struct Request_t
	{
		uint64_t m_uRequestId = 0;
		uint64_t m_uWorldGeneration = 0;
		uint32_t m_uRevision = 0;
		int m_iPriority = 0;
		bool m_bRepathOnFail = false;
		bool m_bIgnoreTraces = false;
		Vector m_vStart = {};
		Vector m_vGoal = {};
		const CNavEngineV2* m_pOwner = nullptr;
		std::shared_ptr<const CNavEngineV2> m_pCutSnapshot;
		bool m_bOnBase = false;
		std::shared_ptr<const std::vector<float>> m_pNodeHazardCosts;
		std::vector<DoorAccess_t> m_vDoorAccess;
		std::vector<NavV2Floor_t> m_vFloors;
		int m_iLocalTeam = 0;
		std::shared_ptr<std::atomic<bool>> m_pCancel;
	};

	struct ReachRequest_t
	{
		uint32_t m_uRequestId = 0;
		uint32_t m_uRevision = 0;
		Vector m_vStart = {};
		std::vector<Vector> m_vGoals;
		const CNavEngineV2* m_pOwner = nullptr;
		std::shared_ptr<const CNavEngineV2> m_pCutSnapshot;
		bool m_bOnBase = false;
		std::shared_ptr<const std::vector<float>> m_pNodeHazardCosts;
		std::vector<DoorAccess_t> m_vDoorAccess;
		int m_iLocalTeam = 0;
		std::shared_ptr<std::atomic<bool>> m_pCancel;
	};

	std::thread m_tThread;
	std::mutex m_tPendingMutex;
	std::condition_variable m_tCv;
	std::optional<Request_t> m_oPending;
	std::optional<ReachRequest_t> m_oPendingReach;
	std::shared_ptr<std::atomic<bool>> m_pActiveCancel;
	std::atomic<bool> m_bRunning{ false };
	std::atomic<bool> m_bBusyOnBase{ false };

	std::mutex m_tCompletedMutex;
	std::deque<V2PathResult_t> m_vCompleted;
	std::optional<V2ReachResult_t> m_oCompletedReach;

	~V2PathWorker_t() { Stop(); }

	void Start()
	{
		if (m_bRunning.load(std::memory_order_acquire))
			return;
		m_bRunning.store(true, std::memory_order_release);
		try
		{
			m_tThread = std::thread([this] { Run(); });
		}
		catch (...)
		{
			m_bRunning.store(false, std::memory_order_release);
		}
	}

	void CancelAll()
	{
		std::lock_guard<std::mutex> lock(m_tPendingMutex);
		if (m_pActiveCancel)
			m_pActiveCancel->store(true, std::memory_order_release);
		if (m_oPending && m_oPending->m_pCancel)
			m_oPending->m_pCancel->store(true, std::memory_order_release);
		m_oPending.reset();
	}

	void Stop()
	{
		m_bRunning.store(false, std::memory_order_release);
		CancelAll();
		{
			std::lock_guard<std::mutex> lock(m_tPendingMutex);
			m_oPendingReach.reset();
		}
		m_tCv.notify_all();
		if (m_tThread.joinable())
			m_tThread.join();
		{
			std::lock_guard<std::mutex> lock(m_tPendingMutex);
			m_oPending.reset();
			m_oPendingReach.reset();
			m_pActiveCancel.reset();
		}
		{
			std::lock_guard<std::mutex> lock(m_tCompletedMutex);
			m_vCompleted.clear();
			m_oCompletedReach.reset();
		}
		m_bBusyOnBase.store(false, std::memory_order_release);
	}

	bool Submit(Request_t tReq)
	{
		if (!m_bRunning.load(std::memory_order_acquire))
			Start();
		if (!m_bRunning.load(std::memory_order_acquire))
			return false;
		tReq.m_pCancel = std::make_shared<std::atomic<bool>>(false);
		{
			std::lock_guard<std::mutex> lock(m_tPendingMutex);
			if (m_pActiveCancel)
				m_pActiveCancel->store(true, std::memory_order_release);
			if (m_oPending && m_oPending->m_pCancel)
				m_oPending->m_pCancel->store(true, std::memory_order_release);
			m_oPending = std::move(tReq);
		}
		m_tCv.notify_one();
		return true;
	}

	bool SubmitReach(ReachRequest_t tReq)
	{
		if (!m_bRunning.load(std::memory_order_acquire))
			Start();
		if (!m_bRunning.load(std::memory_order_acquire))
			return false;
		{
			std::lock_guard<std::mutex> lock(m_tPendingMutex);
			m_oPendingReach = std::move(tReq);
		}
		m_tCv.notify_one();
		return true;
	}

	bool Poll(V2PathResult_t& out)
	{
		std::lock_guard<std::mutex> lock(m_tCompletedMutex);
		if (m_vCompleted.empty())
			return false;
		out = std::move(m_vCompleted.front());
		m_vCompleted.pop_front();
		return true;
	}

	bool PollReach(V2ReachResult_t& out)
	{
		std::lock_guard<std::mutex> lock(m_tCompletedMutex);
		if (!m_oCompletedReach)
			return false;
		out = std::move(*m_oCompletedReach);
		m_oCompletedReach.reset();
		return true;
	}

	void Run()
	{
		while (m_bRunning.load(std::memory_order_acquire))
		{
			std::optional<Request_t> oReq;
			std::optional<ReachRequest_t> oReach;
			{
				std::unique_lock<std::mutex> lock(m_tPendingMutex);
				m_tCv.wait(lock, [this] { return !m_bRunning.load(std::memory_order_acquire) || m_oPending.has_value() || m_oPendingReach.has_value(); });
				if (!m_bRunning.load(std::memory_order_acquire))
					return;
				// Path requests always take priority over reachability fields.
				if (m_oPending)
				{
					oReq = std::move(*m_oPending);
					m_oPending.reset();
					m_pActiveCancel = oReq->m_pCancel;
					m_bBusyOnBase.store(oReq->m_bOnBase, std::memory_order_release);
				}
				else if (m_oPendingReach)
				{
					oReach = std::move(*m_oPendingReach);
					m_oPendingReach.reset();
					oReach->m_pCancel = std::make_shared<std::atomic<bool>>(false);
					m_pActiveCancel = oReach->m_pCancel;
					m_bBusyOnBase.store(oReach->m_bOnBase, std::memory_order_release);
				}
				else
					continue;
			}

			if (oReq)
			{
				auto& tReq = *oReq;
				V2PathResult_t tRes;
				tRes.m_uRequestId = tReq.m_uRequestId;
				tRes.m_uWorldGeneration = tReq.m_uWorldGeneration;
				tRes.m_uRevision = tReq.m_uRevision;
				tRes.m_iPriority = tReq.m_iPriority;
				tRes.m_bRepathOnFail = tReq.m_bRepathOnFail;
				tRes.m_bIgnoreTraces = tReq.m_bIgnoreTraces;
				tRes.m_vStart = tReq.m_vStart;
				tRes.m_vDestination = tReq.m_vGoal;

				const CNavEngineV2* pGraph = tReq.m_pCutSnapshot ? tReq.m_pCutSnapshot.get() : tReq.m_pOwner;
				if (pGraph && !tReq.m_pCancel->load(std::memory_order_relaxed))
				{
					static const std::vector<NavV2HazardBox_t> s_vNoHazards;
					tRes.m_bOk = pGraph->FindPathImpl(tReq.m_vStart, tReq.m_vGoal, tRes.m_vPath,
						s_vNoHazards, s_vNoHazards, tReq.m_iLocalTeam,
						tReq.m_vDoorAccess, tReq.m_pCancel.get(), tReq.m_pNodeHazardCosts.get());
					if (tRes.m_bOk && !tReq.m_vFloors.empty())
					{
						for (auto& point : tRes.m_vPath)
						{
							if (!point.m_uPosHandle)
								point.pos.z = NavV2FloorHeight(point.pos, tReq.m_vFloors);
							if (point.action && !point.m_uLandingHandle)
								point.landing.z = NavV2FloorHeight(point.landing, tReq.m_vFloors);
						}
					}
				}
				tRes.m_bCancelled = !pGraph || tReq.m_pCancel->load(std::memory_order_relaxed);

				{
					std::lock_guard<std::mutex> lock(m_tPendingMutex);
					if (m_pActiveCancel == tReq.m_pCancel)
						m_pActiveCancel.reset();
					m_bBusyOnBase.store(false, std::memory_order_release);
				}
				std::lock_guard<std::mutex> lock(m_tCompletedMutex);
				while (m_vCompleted.size() >= 2)
					m_vCompleted.pop_front();
				m_vCompleted.push_back(std::move(tRes));
			}
			else if (oReach)
			{
				auto& tReq = *oReach;
				V2ReachResult_t tRes;
				tRes.m_uRequestId = tReq.m_uRequestId;
				tRes.m_uRevision = tReq.m_uRevision;
				tRes.m_vStart = tReq.m_vStart;
				tRes.m_vReachable.assign(tReq.m_vGoals.size(), 0);
				bool bCancelled = tReq.m_pCancel && tReq.m_pCancel->load(std::memory_order_relaxed);
				const CNavEngineV2* pGraph = tReq.m_pCutSnapshot ? tReq.m_pCutSnapshot.get() : tReq.m_pOwner;
				if (!bCancelled && pGraph && pGraph->IsReady() && pGraph->m_uNodeCount
					&& tReq.m_vDoorAccess.size() == pGraph->m_uDoorRegistryCount)
				{
					uint32_t src = kNavV2NoNode;
					Vector a{};
					if (pGraph->SnapToRoutingSurface(tReq.m_vStart, src, a))
					{
						tRes.m_bOk = true;
						std::vector<uint32_t> vGoalNodes(tReq.m_vGoals.size(), kNavV2NoNode);
						std::vector<uint32_t> vTargetNodes;
						vTargetNodes.reserve(tReq.m_vGoals.size());
						const int iStartPad = NavV2AttachedPadOwner(pGraph->m_pAttachedRuntime.get(), src);
						for (size_t i = 0; i < tReq.m_vGoals.size(); ++i)
						{
							uint32_t dst = kNavV2NoNode;
							Vector b{};
							if (!pGraph->SnapToRoutingSurface(tReq.m_vGoals[i], dst, b, 72.f, UINT32_MAX, iStartPad, true)
								&& !pGraph->SnapToRoutingSurface(tReq.m_vGoals[i], dst, b, 256.f, UINT32_MAX, iStartPad, true))
								continue;
							const bool bStartPad = iStartPad >= 0;
							const bool bDstPad = NavV2AttachedPadOwner(pGraph->m_pAttachedRuntime.get(), dst) >= 0;
							const bool bPotential = (!bStartPad && !bDstPad
									&& src < pGraph->m_vNodeComp.size() && dst < pGraph->m_vNodeComp.size()
									&& pGraph->m_vNodeComp[src] == pGraph->m_vNodeComp[dst])
								|| src == dst
								|| (pGraph->m_pAttachedRuntime != nullptr);
							if (!bPotential)
								continue;
							vGoalNodes[i] = dst;
							vTargetNodes.push_back(dst);
						}
						// Skip Dijkstra completely if every goal is off-mesh or disconnected.
						if (!vTargetNodes.empty())
						{
							std::vector<float> vCosts;
							static const std::vector<NavV2HazardBox_t> s_vNoHazards;
							if (pGraph->ComputeCostFieldImpl(tReq.m_vStart, vCosts,
								s_vNoHazards, s_vNoHazards, tReq.m_iLocalTeam,
								tReq.m_vDoorAccess, FLT_MAX, tReq.m_pCancel.get(), vTargetNodes,
								tReq.m_pNodeHazardCosts.get()))
							{
								for (size_t i = 0; i < vGoalNodes.size(); ++i)
								{
									const uint32_t dst = vGoalNodes[i];
									if (dst != kNavV2NoNode && dst < vCosts.size() && std::isfinite(vCosts[dst]))
										tRes.m_vReachable[i] = 1;
								}
							}
							else
							{
								bCancelled = tReq.m_pCancel && tReq.m_pCancel->load(std::memory_order_relaxed);
								tRes.m_bOk = false;
							}
						}
					}
				}
				{
					std::lock_guard<std::mutex> lock(m_tPendingMutex);
					if (m_pActiveCancel == tReq.m_pCancel)
						m_pActiveCancel.reset();
					m_bBusyOnBase.store(false, std::memory_order_release);
					// Resume a preempted reachability pass after higher-priority path work
					// unless a newer reachability request or shutdown superseded it.
					if (bCancelled && m_bRunning.load(std::memory_order_acquire) && !m_oPendingReach)
					{
						tReq.m_pCancel.reset();
						m_oPendingReach = std::move(tReq);
					}
				}
				if (!bCancelled)
				{
					std::lock_guard<std::mutex> lock(m_tCompletedMutex);
					m_oCompletedReach = std::move(tRes);
				}
			}
		}
	}
};

bool CNavEngineV2::HasActiveAttachedPads() const
{
	return m_cutGraph && m_cutGraph->m_pAttachedRuntime && !m_cutGraph->m_pAttachedRuntime->m_vPads.empty();
}

bool CNavEngineV2::IsPathWorkerBusyOnBase() const
{
	return m_pPathWorker && m_pPathWorker->m_bBusyOnBase.load(std::memory_order_acquire);
}

void CNavEngineV2::StopPathWorker()
{
	if (m_pPathWorker)
		m_pPathWorker->Stop();
	m_bReleaseBaseDeferred = false;
}

bool CNavEngineV2::SubmitPath(uint64_t uRequestId, uint64_t uWorldGeneration, const Vector& vStart, const Vector& vGoal,
	int iPriority, bool bRepathOnFail, bool bIgnoreTraces)
{
	if (!DoorTopologyUsable() || HasActiveAttachedPads())
		return false;
	if (!m_pPathWorker)
		m_pPathWorker = std::make_unique<V2PathWorker_t>();
	V2PathWorker_t::Request_t tReq;
	tReq.m_uRequestId = uRequestId;
	tReq.m_uWorldGeneration = uWorldGeneration;
	tReq.m_uRevision = m_revision;
	tReq.m_iPriority = iPriority;
	tReq.m_bRepathOnFail = bRepathOnFail;
	tReq.m_bIgnoreTraces = bIgnoreTraces;
	tReq.m_vStart = vStart;
	tReq.m_vGoal = vGoal;
	tReq.m_pOwner = this;
	if (m_cutGraph)
	{
		tReq.m_pCutSnapshot = m_cutGraph;
		tReq.m_bOnBase = false;
	}
	else
	{
		tReq.m_bOnBase = true;
	}
	tReq.m_pNodeHazardCosts = GetNodeHazardCosts(m_cutGraph ? *m_cutGraph : *this);
	tReq.m_vDoorAccess.resize(m_doorAccess.size());
	for (size_t i = 0; i < m_doorAccess.size(); ++i)
		tReq.m_vDoorAccess[i].directions = m_doorAccess[i].directions;
	tReq.m_vFloors = m_floors;
	tReq.m_iLocalTeam = m_iLocalTeam;
	return m_pPathWorker->Submit(std::move(tReq));
}

bool CNavEngineV2::SubmitReachability(const Vector& vStart, const std::vector<Vector>& vGoals, uint32_t uRequestId)
{
	if (!DoorTopologyUsable() || HasActiveAttachedPads())
		return false;
	if (!m_pPathWorker)
		m_pPathWorker = std::make_unique<V2PathWorker_t>();
	V2PathWorker_t::ReachRequest_t tReq;
	tReq.m_uRequestId = uRequestId;
	tReq.m_uRevision = m_revision;
	tReq.m_vStart = vStart;
	tReq.m_vGoals = vGoals;
	tReq.m_pOwner = this;
	if (m_cutGraph)
	{
		tReq.m_pCutSnapshot = m_cutGraph;
		tReq.m_bOnBase = false;
	}
	else
	{
		tReq.m_bOnBase = true;
	}
	tReq.m_pNodeHazardCosts = GetNodeHazardCosts(m_cutGraph ? *m_cutGraph : *this);
	tReq.m_vDoorAccess.resize(m_doorAccess.size());
	for (size_t i = 0; i < m_doorAccess.size(); ++i)
		tReq.m_vDoorAccess[i].directions = m_doorAccess[i].directions;
	tReq.m_iLocalTeam = m_iLocalTeam;
	return m_pPathWorker->SubmitReach(std::move(tReq));
}

bool CNavEngineV2::PollReachability(V2ReachResult_t& outResult)
{
	return m_pPathWorker && m_pPathWorker->PollReach(outResult);
}

bool CNavEngineV2::PollPath(V2PathResult_t& outResult)
{
	return m_pPathWorker && m_pPathWorker->Poll(outResult);
}

void CNavEngineV2::CancelPathQueries()
{
	if (m_pPathWorker)
		m_pPathWorker->CancelAll();
}

// -----------------------------------------------------------------------------
// Lifecycle
// -----------------------------------------------------------------------------
CNavEngineV2::~CNavEngineV2()
{
	CancelBakeAndJoin();
}

void CNavEngineV2::CancelBakeAndJoin()
{
	StopPathWorker();
	if (m_cutWorker.valid()) m_cutWorker.wait();
	m_cutWorker = {};
	m_cutGraph.reset();
	m_pAttachedRuntime.reset();
	m_pAttachedRoot.reset();
	m_cuts.clear();
	m_tops.clear();
	m_sampledCuts.clear();
	m_sampledTops.clear();
	m_inflightCuts.clear();
	m_inflightTops.clear();
	m_vCutBaseStart.clear();
	m_vCutBaseCount.clear();
	m_vCutPadRefs.clear();
	m_trackedCutEnts.clear();
	m_aMeshTopActive.fill(0);
	m_aEntityCandidates = {};
	m_vScriptPending.clear();
	m_aScriptPending.fill(0);
	m_bCutsDirty = true;
	m_floors.clear();
	m_iTrackedTeam = -1;
	m_vStaticHazards.clear();
	m_vDynamicHazards.clear();
	m_vHardHazardCanonical.clear();
	m_pNodeHazardCosts.reset();
	m_wHazardCostCut.reset();
	m_bHazardCostOnBase = false;
	++m_uHazardCostRevision;
	m_iLocalTeam = 0;
	m_closedDoors.clear();
	m_doorways.clear();
	m_doorAccess.clear();
	m_doorCrossings.clear();
	m_activeDoors.clear();
	m_sampledActiveDoors.clear();
	m_inflightActiveDoors.clear();
	m_uDoorRegistryCount = 0;
	m_uDoorPolicyRevision = 0;
	m_uDoorTopologyRevision = 0;
	m_uPublishedDoorTopologyRevision = 0;
	m_uInflightDoorPolicyRevision = 0;
	m_uInflightDoorTopologyRevision = 0;
	m_doorPolicyDirty = false;
	m_nextCutTick = 0;
	if (m_pBake)
		m_pBake->m_bCancel.store(true, std::memory_order_release);
	for (auto& t : m_vBakeThreads)
	{
		if (t.joinable())
			t.join();
	}
	m_vBakeThreads.clear();
	m_pBake.reset();
}

void CNavEngineV2::JoinBakeThreads()
{
	for (auto& t : m_vBakeThreads)
	{
		if (t.joinable())
			t.join();
	}
	m_vBakeThreads.clear();
}

void CNavEngineV2::ResetState()
{
	CancelBakeAndJoin();
	ResetDoorLifecycle();
	NavV2ClearEntityWatches();
	m_vTiles.clear();
	m_vEdges.clear();
	m_vExtraWalkPortals.clear();
	m_vNodeTile.clear();
	m_vNodeTri.clear();
	m_vLinks.clear();
	m_arcs.clear();
	m_offsets.clear();
	m_vNodeComp.clear();
	m_vCompKeep.clear();
	m_vNodeKeep.clear();
	m_vNodeTier.clear();
	m_vScriptObstacles.clear();
	m_vScriptTriggers.clear();
	g_vParentedDoorVisuals.clear();
	g_vStaticDynamicProps.clear();
	g_mDynamicMeshTops.clear();
	g_mDynamicModelTris.clear();
	m_mScriptEntToObstacle.clear();
	m_uEntityNotifyCount = 0;
	m_uDoorLifecycleWakes = 0;
	m_uDoorLifecycleRemovals = 0;
	m_uDoorLifecycleReleases = 0;
	m_uDoorRebinds = 0;
	m_uCutWorkerBuilds = 0;
	m_iPendingMapEventMask = 0;
	m_iFiredMapEventMask = 0;
	m_bScriptObstaclesNeedMatch = true;
	m_vSpawns.clear();
	m_vCompArea.clear();
	m_vAnchors.clear();
	m_uNodeCount = 0;
	m_uComponentCount = 0;
	m_uKeptComponents = 0;
	m_uKeptNodes = 0;
	m_iKeptTris = 0;
	m_iKeptDrops = 0;
	m_iKeptJumps = 0;
	m_ePhase = EPhase::Idle;
	m_bCacheHit = false;
	m_bGeoExtracted = false;
	m_vMapMins = {};
	m_vMapMaxs = {};
	m_bMapBoundsValid = false;
	m_vGeoMins = {};
	m_vGeoMaxs = {};
	m_flGridMinX = 0.f;
	m_flGridMinY = 0.f;
	m_iMinTx = 0;
	m_iMinTy = 0;
	m_iTileCountX = 0;
	m_iTileCountY = 0;
	m_iBakedTiles = 0;
	m_flGeoMs = 0.0;
	m_flBakeMs = 0.0;
	m_flFinalizeMs = 0.0;
	m_flCacheMs = 0.0;
	m_iGeoInputTris = 0;
	m_iWalkableInputTris = 0;
	m_iInputBrushUp = m_iInputBrushDown = 0;
	m_iInputDispUp = m_iInputDispDown = 0;
	m_iInputPropUp = m_iInputPropDown = 0;
	m_flSpatialMinX = 0.f;
	m_flSpatialMinY = 0.f;
	m_iSpatialW = 0;
	m_iSpatialH = 0;
	m_vSpatialOffsets.clear();
	m_vSpatialNodes.clear();
	m_bVisualOverlayDirty = false;
	ClearVisualCache();
	m_iLastLoggedTiles = -1;
	m_tLastLog = {};
}

void CNavEngineV2::Reset()
{
	ResetState();
	NavV2ResetEntityMailboxes();
	m_bLevelInitObserved = false;
	m_bColdStartPending = false;
	m_bColdStartConsumed = false;
	m_uColdStartScans = 0;
	m_sMapName.clear();
	m_sMapStem.clear();
	m_sGameDir.clear();
	m_sCachePath.clear();
	m_uBspKey = 0;
	m_vLastOrigin = {};
}

void CNavEngineV2::ResetMap(const std::string& sLevelName)
{
	const bool bAttachedToRunningMap = !m_bLevelInitObserved && !m_bColdStartConsumed
		&& I::EngineClient && I::EngineClient->IsInGame();
	ResetState();
	m_bLevelInitObserved = false;
	m_bColdStartPending = bAttachedToRunningMap;
	m_bColdStartConsumed = true;
	m_sMapName = sLevelName;
	m_sMapStem = StemOf(sLevelName);
	LoadMapBounds(sLevelName);

	std::error_code ec;
	std::filesystem::path tGameDir = I::EngineClient && I::EngineClient->GetGameDirectory() ? I::EngineClient->GetGameDirectory() : "";
	if (tGameDir.is_relative())
		tGameDir = std::filesystem::current_path(ec) / tGameDir;
	tGameDir = tGameDir.lexically_normal();
	m_sGameDir = tGameDir.string();

	std::filesystem::path tBspPath = tGameDir / NormalizeSlashes(sLevelName);
	if (!std::filesystem::is_regular_file(tBspPath, ec))
		tBspPath = tGameDir / "maps" / (m_sMapStem + ".bsp");
	m_uBspKey = 0;
	if (std::filesystem::is_regular_file(tBspPath, ec))
	{
		const uint64_t uSize = uint64_t(std::filesystem::file_size(tBspPath, ec));
		const auto tWrite = std::filesystem::last_write_time(tBspPath, ec);
		const uint64_t uTicks = uint64_t(tWrite.time_since_epoch().count());
		m_uBspKey = HashCombine(uSize, uTicks);
	}
	m_uParamsHash = ComputeParamsHash(m_flStepHeight);

	// Keep generated navmeshes next to the map next to TF2's own .nav files
	// so they survive/reuse across sessions with the rest of the map set.
	std::filesystem::path tCacheDir = tGameDir / "maps";
	if (std::filesystem::is_regular_file(tBspPath, ec))
		tCacheDir = tBspPath.parent_path();
	m_sCachePath = (tCacheDir / (m_sMapStem + ".navc")).string();
	const std::string sStageDir = NavStage::DirForCache(m_sCachePath);
	if (!sStageDir.empty())
	{
		std::filesystem::remove_all(sStageDir, ec);
		std::filesystem::create_directories(std::filesystem::path(sStageDir) / "spans", ec);
	}
}

void CNavEngineV2::LoadMapBounds(const std::string& sLevelName)
{
	m_bMapBoundsValid = false;
	try
	{
		if (I::ModelInfoClient)
		{
			Vector vBestMins = {}, vBestMaxs = {};
			bool bFoundWorld = false;
			auto fnTryModel = [&](const model_t* pModel) -> bool
			{
				if (!pModel)
					return false;
				const char* szModelName = I::ModelInfoClient->GetModelName(pModel);
				if (szModelName && !std::strstr(szModelName, ".bsp") && !std::strstr(szModelName, "maps/"))
					return false;
				Vector vMins = {}, vMaxs = {};
				I::ModelInfoClient->GetModelBounds(pModel, vMins, vMaxs);
				if (!std::isfinite(vMins.x) || !std::isfinite(vMins.y) || !std::isfinite(vMins.z)
					|| !std::isfinite(vMaxs.x) || !std::isfinite(vMaxs.y) || !std::isfinite(vMaxs.z))
					return false;
				const float flDx = vMaxs.x - vMins.x;
				const float flDy = vMaxs.y - vMins.y;
				const float flDz = vMaxs.z - vMins.z;
				if (flDx < 120.f || flDy < 120.f || flDz < 32.f || flDx > 65536.f || flDy > 65536.f || flDz > 65536.f)
					return false;
				vBestMins = vMins;
				vBestMaxs = vMaxs;
				return true;
			};
			if (I::ClientEntityList)
			{
				IClientEntity* pWorld = I::ClientEntityList->GetClientEntity(0);
				if (pWorld && pWorld->GetModel())
					bFoundWorld = fnTryModel(pWorld->GetModel());
			}
			if (!bFoundWorld)
			{
				for (int i = 1; i < 8 && !bFoundWorld; ++i)
					bFoundWorld = fnTryModel(I::ModelInfoClient->GetModel(i));
			}
			if (bFoundWorld)
			{
				m_vMapMins = { vBestMins.x - 64.f, vBestMins.y - 64.f, vBestMins.z - 64.f };
				m_vMapMaxs = { vBestMaxs.x + 64.f, vBestMaxs.y + 64.f, vBestMaxs.z + 64.f };
				m_bMapBoundsValid = true;
				return;
			}
		}
	}
	catch (...)
	{
		m_bMapBoundsValid = false;
	}
}

void CNavEngineV2::OnLevelInitPreEntity(const char* szMapName, const char* szEntities)
{
	m_bLevelInitObserved = true;
	std::lock_guard<std::mutex> lock(m_tPendingMutex);
	m_sPendingMap = szMapName ? szMapName : "";
	m_sPendingEntities = szEntities ? szEntities : "";
	m_bHasPendingEntities = true;
}

// -----------------------------------------------------------------------------
// Anchors
// -----------------------------------------------------------------------------
void CNavEngineV2::ParseEntityAnchors(const std::string& sEntities)
{
	std::vector<std::pair<Vector, int>> vFallbackStarts;
	size_t uPos = 0;
	std::string sTok;
	while (NextToken(sEntities, uPos, sTok))
	{
		if (sTok != "{")
			continue;
		std::string sClass;
		std::string sOrigin;
		std::string sModel;
		std::string sTeamNum;
		bool bAlwaysSolid = false, bFixed = true;
		bool bHaveOrigin = false;
		while (NextToken(sEntities, uPos, sTok))
		{
			if (sTok == "}")
				break;
			const std::string sKey = sTok;
			std::string sVal;
			if (!NextToken(sEntities, uPos, sVal))
				break;
			if (sKey == "classname")
				sClass = sVal;
			else if (sKey == "model")
				sModel = sVal;
			else if (sKey == "TeamNum" || sKey == "teamnum")
				sTeamNum = sVal;
			else if (sKey == "Solidity" || sKey == "solidity")
				bAlwaysSolid = sVal == "2";
			else if ((sKey == "parentname" && !sVal.empty()) || (sKey == "angles" && sVal != "0 0 0"))
				bFixed = false;
			else if (sKey == "origin")
			{
				sOrigin = sVal;
				bHaveOrigin = true;
			}
		}
		if (sClass.empty())
			continue;
		const int iWeight = AnchorWeightForClass(sClass);
		if (sClass == "func_movelinear" && sModel.starts_with("*")
			&& std::find(m_vMoveLinearModels.begin(), m_vMoveLinearModels.end(), sModel) == m_vMoveLinearModels.end())
			m_vMoveLinearModels.push_back(sModel);
		const bool bPane = sClass == "func_brush" && bAlwaysSolid && bFixed && sModel.starts_with("*");
		if ((iWeight <= 0 && !bPane) || !bHaveOrigin)
			continue;
		Vector vOrigin = {};
		if (sscanf_s(sOrigin.c_str(), "%f %f %f", &vOrigin.x, &vOrigin.y, &vOrigin.z) != 3)
			continue;
		if (!std::isfinite(vOrigin.x) || !std::isfinite(vOrigin.y) || !std::isfinite(vOrigin.z))
			continue;
		if (bPane)
		{
			// Inline models are absent from the world brush query. Limit the bounds
			// approximation to thin, upright panels; never box a whole room or arch.
			const auto* model = I::ModelLoader ? I::ModelLoader->FindModel(sModel.c_str()) : nullptr;
			if (model && I::ModelInfoClient)
			{
				Vector lo, hi;
				I::ModelInfoClient->GetModelBounds(model, lo, hi);
				const Vector size = hi - lo;
				if (size.x > 0 && size.y > 0 && std::min(size.x, size.y) <= kCellSize
					&& std::max(size.x, size.y) >= 48.f && size.z >= 62.f)
					m_vPanes.push_back({ vOrigin + lo, vOrigin + hi });
			}
			continue;
		}
		if (std::fabs(vOrigin.x) < 0.01f && std::fabs(vOrigin.y) < 0.01f && std::fabs(vOrigin.z) < 0.01f)
			continue;
		if (sClass == "info_player_start")
		{
			vFallbackStarts.emplace_back(vOrigin, sTeamNum.empty() ? 0 : std::atoi(sTeamNum.c_str()));
			continue;
		}
		if (sClass == "info_player_teamspawn")
		{
			const int iTeam = sTeamNum.empty() ? 0 : std::atoi(sTeamNum.c_str());
			// Map 3D-skybox cameras (e.g. MatchSummary teamspawns) use TeamNum 0
			// and must never seed a playable component of the navmesh.
			if (sClass == "info_player_teamspawn" && iTeam != TF_TEAM_RED && iTeam != TF_TEAM_BLUE)
				continue;
			m_vSpawns.push_back(vOrigin);
			m_vTeamSpawns.push_back({ vOrigin, iTeam });
		}
		else if (sClass == "team_control_point")
			m_vControlPoints.push_back({ vOrigin, 0 });
		else if (sClass == "func_regenerate")
		{
			m_vHealthPoints.push_back({ vOrigin, 0 });
			m_vAmmoPoints.push_back({ vOrigin, 0 });
		}
		else if (sClass.starts_with("item_healthkit"))
			m_vHealthPoints.push_back({ vOrigin, 0 });
		else if (sClass.starts_with("item_ammopack"))
			m_vAmmoPoints.push_back({ vOrigin, 0 });
		m_vAnchors.push_back({ vOrigin, iWeight });
	}
	// Generic editor starts can sit outside gameplay; use them only without TF2 team spawns.
	if (m_vSpawns.empty())
	{
		for (const auto& [pos, team] : vFallbackStarts)
		{
			m_vSpawns.push_back(pos);
			m_vTeamSpawns.push_back({ pos, team });
			m_vAnchors.push_back({ pos, 3 });
		}
	}
}

void CNavEngineV2::ParseMapEvents(const std::string& sEntities)
{
	m_doorways.clear();
	m_doorAccess.clear();
	m_doorCrossings.clear();
	m_activeDoors.clear();
	m_sampledActiveDoors.clear();
	m_inflightActiveDoors.clear();
	m_uDoorRegistryCount = 0;
	++m_uDoorPolicyRevision;
	++m_uDoorTopologyRevision;
	m_doorPolicyDirty = true;
	m_vScriptObstacles.clear();
	m_vScriptTriggers.clear();
	m_mScriptEntToObstacle.clear();
	m_uEntityNotifyCount = 0;
	m_uDoorLifecycleWakes = 0;
	m_uDoorLifecycleRemovals = 0;
	m_uDoorLifecycleReleases = 0;
	m_uDoorRebinds = 0;
	m_uCutWorkerBuilds = 0;
	m_iPendingMapEventMask = 0;
	m_iFiredMapEventMask = 0;
	m_bScriptObstaclesNeedMatch = true;
	if (sEntities.empty())
		return;

	auto fLower = [](std::string s)
	{
		for (char& c : s)
			c = char(std::tolower(static_cast<unsigned char>(c)));
		return s;
	};
	auto fTrim = [](std::string s)
	{
		size_t a = 0, b = s.size();
		while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
		while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
		return s.substr(a, b - a);
	};
	auto fWildcard = [](const std::string& sPat, const std::string& sName)
	{
		size_t p = 0, n = 0, star = std::string::npos, mark = 0;
		while (n < sName.size())
		{
			if (p < sPat.size() && (sPat[p] == '?' || sPat[p] == sName[n]))
			{
				++p; ++n;
			}
			else if (p < sPat.size() && sPat[p] == '*')
			{
				star = p++; mark = n;
			}
			else if (star != std::string::npos)
			{
				p = star + 1; n = ++mark;
			}
			else
				return false;
		}
		while (p < sPat.size() && sPat[p] == '*')
			++p;
		return p == sPat.size();
	};

	struct IoOutput_t
	{
		std::string m_sTarget;
		std::string m_sInput;
		std::string m_sKey;
		uint8_t m_uMask = 0;
		bool m_bOpens = false;
		bool m_bApproach = false;
	};
	struct IoEntity_t
	{
		std::string m_sClass;
		std::string m_sTarget;
		std::string m_sModel;
		std::string m_sParent;
		std::string m_sFilter;
		std::string m_sTeamNum;
		std::string m_sNegated;
		std::string m_sControlPoint;
		std::string m_sPointIndex;
		std::string m_sSpawnFlags;
		std::string m_sStartDisabled;
		Vector m_vOrigin{};
		Vector m_vAngles{};
		std::vector<IoOutput_t> m_vOutputs;
	};
	std::vector<IoEntity_t> entities;
	size_t uPos = 0;
	std::string sTok;
	while (NextToken(sEntities, uPos, sTok))
	{
		if (sTok != "{")
			continue;
		IoEntity_t e;
		std::string sOrigin, sAngles;
		while (NextToken(sEntities, uPos, sTok))
		{
			if (sTok == "}")
				break;
			const std::string sKey = sTok;
			std::string sVal;
			if (!NextToken(sEntities, uPos, sVal))
				break;
			if (sKey == "classname")
				e.m_sClass = fLower(sVal);
			else if (sKey == "targetname")
				e.m_sTarget = fLower(fTrim(sVal));
			else if (sKey == "model")
				e.m_sModel = sVal;
			else if (sKey == "parentname")
				e.m_sParent = sVal;
			else if (sKey == "filtername")
				e.m_sFilter = fLower(fTrim(sVal));
			else if (sKey == "TeamNum" || sKey == "teamnum")
				e.m_sTeamNum = fTrim(sVal);
			else if (sKey == "Negated" || sKey == "negated")
				e.m_sNegated = fTrim(sVal);
			else if (sKey == "controlpoint" || sKey == "ControlPoint")
				e.m_sControlPoint = fTrim(sVal);
			else if (sKey == "point_index" || sKey == "PointIndex")
				e.m_sPointIndex = fTrim(sVal);
			else if (sKey == "spawnflags" || sKey == "SpawnFlags")
				e.m_sSpawnFlags = fTrim(sVal);
			else if (sKey == "StartDisabled" || sKey == "startdisabled")
				e.m_sStartDisabled = fTrim(sVal);
			else if (sKey == "origin")
				sOrigin = sVal;
			else if (sKey == "angles")
				sAngles = sVal;
			else if (sKey.size() >= 2 && sKey[0] == 'O' && sKey[1] == 'n')
			{
				auto fNextField = [](std::string_view& sv) -> std::string
				{
					const size_t uEnd = sv.find_first_of(",\x1b");
					std::string sOut(sv.substr(0, uEnd));
					sv.remove_prefix(uEnd == std::string_view::npos ? sv.size() : uEnd + 1);
					return sOut;
				};
				std::string_view svValue(sVal);
				std::string sTarget = fLower(fTrim(fNextField(svValue)));
				if (sTarget.empty() || sTarget[0] == '!')
					continue;
				const std::string sInput = fLower(fTrim(fNextField(svValue)));
				const std::string sLowerKey = fLower(sKey);
				uint8_t uHint = 0;
				if (sLowerKey.find("cap") != std::string::npos)
					uHint = kNavMapEventCapture;
				else if (sLowerKey.find("setup") != std::string::npos)
					uHint = kNavMapEventSetup;
				else if (sLowerKey.find("round") != std::string::npos || sLowerKey.find("spawn") != std::string::npos)
					uHint = kNavMapEventRound;
				else if (sLowerKey.find("flag") != std::string::npos)
					uHint = kNavMapEventFlag;
				else if (sLowerKey.find("train") != std::string::npos || sLowerKey.find("payload") != std::string::npos
					|| sLowerKey.find("escort") != std::string::npos)
					uHint = kNavMapEventPayload;
				else if (sLowerKey.find("trigger") != std::string::npos || sLowerKey.find("touch") != std::string::npos
					|| sLowerKey.find("use") != std::string::npos || sLowerKey.find("press") != std::string::npos
					|| sLowerKey.find("open") != std::string::npos || sLowerKey.find("close") != std::string::npos)
					uHint = kNavMapEventTrigger;
				else if (sLowerKey.find("timer") != std::string::npos || sLowerKey.find("tick") != std::string::npos)
					uHint = kNavMapEventPeriodic;
				// Only explicit opening inputs grant automatic trigger-side access.
				const bool bOpens = sInput == "open" || sInput == "toggle";
				const bool bApproach = sLowerKey == "onstarttouch" || sLowerKey == "onstarttouchall" || sLowerKey == "ontrigger";
				e.m_vOutputs.push_back({ sTarget, sInput, sLowerKey, uHint, bOpens, bApproach });
			}
		}
		if (e.m_sClass.empty())
			continue;
		if (!sOrigin.empty())
		{
			if (sscanf_s(sOrigin.c_str(), "%f %f %f", &e.m_vOrigin.x, &e.m_vOrigin.y, &e.m_vOrigin.z) != 3)
				e.m_vOrigin = {};
		}
		if (!sAngles.empty())
		{
			if (sscanf_s(sAngles.c_str(), "%f %f %f", &e.m_vAngles.x, &e.m_vAngles.y, &e.m_vAngles.z) != 3)
				e.m_vAngles = {};
		}
		entities.push_back(std::move(e));
	}
	if (entities.empty())
		return;

	// Unfiltered triggers can open for either team; filter_activator_tfteam
	// limits the opening side to the matching team (or non-matching when
	// negated). Control-point-owner filters resolve the live point owner at
	// runtime (and fall back to the filter's TeamNum while unowned).
	struct TeamFilter_t
	{
		int m_iTeam = 0;
		int m_iControlPoint = -1;
		bool m_bNegated = false;
	};
	std::unordered_map<std::string, int> controlPointIndices;
	for (const auto& e : entities)
	{
		if (e.m_sClass != "team_control_point" || e.m_sTarget.empty() || e.m_sPointIndex.empty())
			continue;
		const int iIndex = std::atoi(e.m_sPointIndex.c_str());
		if (iIndex >= 0)
			controlPointIndices[e.m_sTarget] = iIndex;
	}
	std::unordered_map<std::string, TeamFilter_t> teamFilters;
	for (const auto& e : entities)
	{
		if (e.m_sClass != "filter_activator_tfteam" || e.m_sTarget.empty())
			continue;
		const int iTeam = std::atoi(e.m_sTeamNum.c_str());
		if (iTeam <= 0)
			continue;
		int iControlPoint = -1;
		if (!e.m_sControlPoint.empty())
		{
			const auto itCP = controlPointIndices.find(fLower(fTrim(e.m_sControlPoint)));
			if (itCP != controlPointIndices.end())
				iControlPoint = itCP->second;
			else
				iControlPoint = -2; // unresolved control-point filter
		}
		teamFilters[e.m_sTarget] = {
			iTeam,
			iControlPoint,
			std::atoi(e.m_sNegated.c_str()) != 0
		};
	}

	std::unordered_map<std::string, std::vector<int>> byName;
	for (int i = 0; i < int(entities.size()); ++i)
		if (!entities[size_t(i)].m_sTarget.empty())
			byName[entities[size_t(i)].m_sTarget].push_back(i);

	struct Edge_t { int to; uint8_t mask; bool m_bOpens; std::string sKey; std::string sInput; };
	std::vector<std::vector<Edge_t>> adj(entities.size());
	auto fResolveTargets = [&](const std::string& sPat, std::vector<int>& vOut)
	{
		if (sPat.find('*') == std::string::npos && sPat.find('?') == std::string::npos)
		{
			if (const auto it = byName.find(sPat); it != byName.end())
				vOut.insert(vOut.end(), it->second.begin(), it->second.end());
			return;
		}
		for (const auto& [name, ids] : byName)
			if (fWildcard(sPat, name))
				vOut.insert(vOut.end(), ids.begin(), ids.end());
	};
	auto fClassMask = [](const std::string& sClass) -> uint8_t
	{
		if (sClass == "logic_auto") return kNavMapEventRound;
		if (sClass.starts_with("team_control_point") || sClass.starts_with("trigger_capture"))
			return kNavMapEventCapture;
		if (sClass.starts_with("path_track"))
			return kNavMapEventPayload;
		if (sClass.starts_with("trigger_") || sClass == "func_button" || sClass == "func_rot_button")
			return kNavMapEventTrigger;
		if (sClass.starts_with("logic_timer")) return kNavMapEventPeriodic;
		return 0;
	};

	for (size_t i = 0; i < entities.size(); ++i)
	{
		std::vector<int> vTargets;
		for (const auto& out : entities[i].m_vOutputs)
		{
			vTargets.clear();
			fResolveTargets(out.m_sTarget, vTargets);
			for (int to : vTargets)
				if (to >= 0 && to < int(entities.size()) && to != int(i))
					adj[i].push_back({ to, out.m_uMask, out.m_bOpens, out.m_sKey, out.m_sInput });
		}
	}

	std::vector<uint8_t> masks(entities.size(), 0);
	for (size_t i = 0; i < entities.size(); ++i)
	{
		masks[i] = fClassMask(entities[i].m_sClass);
		for (const auto& e : adj[i])
			if (e.mask)
				masks[size_t(e.to)] |= e.mask;
	}
	auto fPropagate = [&]()
	{
		bool bChanged = true;
		int iPasses = 0;
		while (bChanged && iPasses++ < 64)
		{
			bChanged = false;
			for (size_t i = 0; i < entities.size(); ++i)
			{
				if (!masks[i])
					continue;
				for (const auto& e : adj[i])
				{
					const uint8_t uNew = masks[size_t(e.to)] | masks[i] | e.mask;
					if (uNew != masks[size_t(e.to)])
					{
						masks[size_t(e.to)] = uNew;
						bChanged = true;
					}
				}
			}
		}
	};
	fPropagate();
	for (size_t i = 0; i < entities.size(); ++i)
	{
		if (!adj[i].empty() && masks[i] == 0)
		{
			masks[i] = kNavMapEventPeriodic;
			fPropagate();
		}
	}

	auto fIsDoorClass = [](const std::string& sClass)
	{
		return sClass == "func_door" || sClass == "func_door_rotating"
			|| sClass == "prop_door_rotating" || sClass == "func_movelinear";
	};
	g_vParentedDoorVisuals.clear();
	for (const auto& e : entities)
	{
		if (e.m_sParent.empty() || e.m_sClass.empty() || e.m_sModel.empty()
			|| e.m_sModel[0] == '*' || fIsDoorClass(e.m_sClass))
			continue;
		const std::string sParent = fLower(fTrim(e.m_sParent));
		const bool bDoorParent = std::any_of(entities.begin(), entities.end(), [&](const IoEntity_t& p)
		{
			return p.m_sTarget == sParent && fIsDoorClass(p.m_sClass);
		});
		if (bDoorParent)
			g_vParentedDoorVisuals.push_back({ e.m_sModel, e.m_vOrigin });
	}
	auto fIsObstacleClass = [&](const std::string& sClass)
	{
		return fIsDoorClass(sClass) || sClass == "func_brush" || sClass == "func_wall_toggle"
			|| sClass == "func_breakable" || sClass == "func_physbox" || sClass == "func_physbox_multiplayer"
			|| sClass == "prop_dynamic" || sClass == "prop_physics" || sClass == "prop_physics_multiplayer";
	};
	std::vector<int> entityObstacle(entities.size(), -1);
	for (size_t i = 0; i < entities.size(); ++i)
	{
		const IoEntity_t& e = entities[i];
		if (!fIsObstacleClass(e.m_sClass) || e.m_sModel.empty())
			continue;
		const bool bDoor = fIsDoorClass(e.m_sClass);
		if (!bDoor)
		{
			if (!e.m_sParent.empty())
				continue; // parented visual/animated prop
			const std::string sLowerModel = fLower(e.m_sModel);
			if (sLowerModel.find("door") != std::string::npos)
				continue; // door visual prop, real blocker is the door brush
			if (masks[i] == 0)
				continue; // unscripted dynamic props are handled by the live prop scan
		}
		ScriptObstacle_t ob;
		ob.m_sModel = e.m_sModel;
		ob.m_bDoor = bDoor;
		// SF_DOOR_LOCKED belongs to CBaseDoor, not movelinear/prop-door flags.
		ob.m_bInitiallyLocked = (e.m_sClass == "func_door" || e.m_sClass == "func_door_rotating")
			&& (std::atoi(e.m_sSpawnFlags.c_str()) & 2048) != 0;
		ob.m_vClosedOrigin = e.m_vOrigin;
		ob.m_vClosedAngles = e.m_vAngles;
		ob.m_iEventMask = uint8_t((masks[i] ? masks[i] : kNavMapEventPeriodic) | kNavMapEventPeriodic);
		if (bDoor && I::ModelLoader && I::ModelInfoClient)
		{
			if (const model_t* pDoorModel = I::ModelLoader->FindModel(e.m_sModel.c_str()))
			{
				Vector lo{}, hi{};
				I::ModelInfoClient->GetModelBounds(pDoorModel, lo, hi);
				if (std::isfinite(lo.x) && std::isfinite(lo.y) && std::isfinite(lo.z)
					&& std::isfinite(hi.x) && std::isfinite(hi.y) && std::isfinite(hi.z)
					&& hi.x > lo.x + 0.05f && hi.y > lo.y + 0.05f && hi.z > lo.z + 0.05f)
				{
					matrix3x4 mat{};
					Math::AngleMatrix(e.m_vAngles, mat, true);
					mat[0][3] = e.m_vOrigin.x; mat[1][3] = e.m_vOrigin.y; mat[2][3] = e.m_vOrigin.z;
					Vector wmin = { FLT_MAX, FLT_MAX, FLT_MAX }, wmax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
					for (int c = 0; c < 8; ++c)
					{
						const Vector local = { (c & 1) ? hi.x : lo.x, (c & 2) ? hi.y : lo.y, (c & 4) ? hi.z : lo.z };
						const Vector p = {
							mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
							mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
							mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
						};
						wmin.x = std::min(wmin.x, p.x); wmin.y = std::min(wmin.y, p.y); wmin.z = std::min(wmin.z, p.z);
						wmax.x = std::max(wmax.x, p.x); wmax.y = std::max(wmax.y, p.y); wmax.z = std::max(wmax.z, p.z);
					}
					if (std::isfinite(wmin.x) && std::isfinite(wmin.y) && std::isfinite(wmin.z)
						&& std::isfinite(wmax.x) && std::isfinite(wmax.y) && std::isfinite(wmax.z))
					{
						ob.m_tCutClosed = { wmin - Vector(24, 24, 62), wmax + Vector(24, 24, 0) };
						ob.m_bHasCutClosed = true;
						const int iAxis = (hi.x - lo.x) <= (hi.y - lo.y) ? 0 : 1;
						Vector vNormal = { mat[0][iAxis], mat[1][iAxis], 0.f };
						const float flLen = vNormal.Length();
						if (flLen > 0.5f)
						{
							vNormal /= flLen;
							const Vector localCenter = { (lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f };
							Vector vCenter = {
								mat[0][0] * localCenter.x + mat[0][1] * localCenter.y + mat[0][2] * localCenter.z + mat[0][3],
								mat[1][0] * localCenter.x + mat[1][1] * localCenter.y + mat[1][2] * localCenter.z + mat[1][3],
								wmin.z
							};
							ob.m_vClosedCenter = vCenter;
							ob.m_vClosedNormal = vNormal;
							ob.m_bHasClosedPlane = std::isfinite(vCenter.x) && std::isfinite(vCenter.y);
							// Only upright, fixed-frame door leaves. Moving slabs and platforms
							// continue through the existing mover handling.
							const float width = std::max(hi.x - lo.x, hi.y - lo.y);
							const float thickness = std::min(hi.x - lo.x, hi.y - lo.y);
							const bool brushDoor = e.m_sClass == "func_door" || e.m_sClass == "func_door_rotating";
							if (ob.m_bHasClosedPlane && e.m_sParent.empty() && mat[2][2] > .999f
								&& ((brushDoor && !(std::atoi(e.m_sSpawnFlags.c_str()) & (4 | 8))) || e.m_sClass == "prop_door_rotating")
								&& width >= 48.f && width > thickness && hi.z - lo.z >= 62.f)
							{
								ob.m_bSeparator = true;
								ob.m_bActiveCut = true;
								ob.m_tCut = ob.m_tCutClosed;
								m_doorways.push_back({ uint32_t(m_vScriptObstacles.size()), ob.m_tCutClosed,
									vCenter, vNormal, width * .5f, {} });
							}
						}
					}
				}
			}
		}
		entityObstacle[i] = int(m_vScriptObstacles.size());
		m_vScriptObstacles.push_back(std::move(ob));
	}

	// Only explicit opening inputs on obstacle edges, reached through logic
	// relays, grant automatic trigger-side door access. Notification traversal
	// still uses the full graph above.
	std::vector<std::vector<int>> openAdj(entities.size());
	for (size_t i = 0; i < entities.size(); ++i)
	{
		for (const auto& edge : adj[i])
		{
			const int to = edge.to;
			if (entityObstacle[size_t(to)] >= 0)
			{
				if (edge.m_bOpens)
					openAdj[i].push_back(to);
			}
			else
			{
				const std::string& sClass = entities[size_t(to)].m_sClass;
				if (sClass.starts_with("logic_") || sClass.starts_with("math_"))
					openAdj[i].push_back(to);
			}
		}
	}
	std::vector<std::vector<Edge_t>> openGraph(entities.size());
	for (size_t i = 0; i < openAdj.size(); ++i)
		for (int to : openAdj[i])
			openGraph[i].push_back({ to, 0, false, {}, {} });

	// Event-driven doors (setup gates, payload checkpoint gates, capture gates)
	// have no player trigger volume. Mark which map-event bits can open them via
	// explicit Open/Toggle paths through logic/math relays so unobserved/dormant
	// doors are not statically sealed before the event fires.
	{
		constexpr uint8_t kEventOpenBits = kNavMapEventRound | kNavMapEventCapture | kNavMapEventPayload
			| kNavMapEventFlag | kNavMapEventSetup;
		std::vector<uint8_t> nodeBits(entities.size(), 0);
		std::vector<int> stack;
		auto fSeed = [&](int node, uint8_t bits)
		{
			if (node < 0 || node >= int(entities.size()) || !bits)
				return;
			if (entityObstacle[size_t(node)] >= 0)
				return;
			const std::string& sClass = entities[size_t(node)].m_sClass;
			if (!sClass.starts_with("logic_") && !sClass.starts_with("math_"))
				return;
			if ((nodeBits[size_t(node)] | bits) == nodeBits[size_t(node)])
				return;
			nodeBits[size_t(node)] |= bits;
			stack.push_back(node);
		};
		for (size_t i = 0; i < entities.size(); ++i)
		{
			for (const auto& edge : adj[i])
			{
				uint8_t bits = edge.mask & kEventOpenBits;
				if (!bits && edge.mask == 0)
					bits = fClassMask(entities[i].m_sClass) & kEventOpenBits;
				if (!bits)
					continue;
				const int to = edge.to;
				if (entityObstacle[size_t(to)] >= 0)
				{
					if (edge.m_bOpens)
						m_vScriptObstacles[size_t(entityObstacle[size_t(to)])].m_iEventOpenMask |= bits;
				}
				else
					fSeed(to, bits);
			}
		}
		while (!stack.empty())
		{
			const int cur = stack.back();
			stack.pop_back();
			const uint8_t bits = nodeBits[size_t(cur)] & kEventOpenBits;
			for (const auto& edge : openGraph[size_t(cur)])
			{
				const int to = edge.to;
				if (entityObstacle[size_t(to)] >= 0)
				{
					m_vScriptObstacles[size_t(entityObstacle[size_t(to)])].m_iEventOpenMask |= bits;
					continue;
				}
				if ((nodeBits[size_t(to)] | bits) != nodeBits[size_t(to)])
				{
					nodeBits[size_t(to)] |= bits;
					stack.push_back(to);
				}
			}
		}
	}

	auto fIsTriggerClass = [](const std::string& sClass)
	{
		return sClass.starts_with("trigger_") || sClass == "func_button" || sClass == "func_rot_button";
	};
	auto fIsAxisAlignedBoxModel = [](const model_t* pModel) -> bool
	{
		if (!pModel || pModel->type != mod_brush || pModel->brush.nummodelsurfaces != 6)
			return false;
		const auto& brush = pModel->brush;
		const worldbrushdata_t* pShared = brush.pShared;
		if (!pShared || !pShared->surfaces2 || pShared->numsurfaces <= 0
			|| brush.firstmodelsurface < 0 || brush.firstmodelsurface > pShared->numsurfaces
			|| brush.nummodelsurfaces > pShared->numsurfaces - brush.firstmodelsurface)
			return false;
		int iSeen[3][2] = {};
		for (int i = 0; i < brush.nummodelsurfaces; ++i)
		{
			const msurface2_t& surf = pShared->surfaces2[brush.firstmodelsurface + i];
			const cplane_t* pPlane = surf.plane;
			if (!pPlane)
				return false;
			const Vector& n = pPlane->normal;
			if (!std::isfinite(n.x) || !std::isfinite(n.y) || !std::isfinite(n.z))
				return false;
			int iAxis = -1;
			for (int axis = 0; axis < 3; ++axis)
				if (std::fabs(n[axis]) > 0.999f)
				{
					iAxis = axis;
					break;
				}
			if (iAxis < 0)
				return false;
			for (int axis = 0; axis < 3; ++axis)
				if (axis != iAxis && std::fabs(n[axis]) > 0.01f)
					return false;
			const int iSign = n[iAxis] < 0.f ? 1 : 0;
			if (iSeen[iAxis][iSign])
				return false;
			iSeen[iAxis][iSign] = 1;
		}
		for (int axis = 0; axis < 3; ++axis)
			if (!iSeen[axis][0] || !iSeen[axis][1])
				return false;
		return true;
	};
	auto fFilterConditions = [&](const std::string& sFilter,
		std::vector<std::pair<int, bool>>& vOut) -> bool
	{
		if (sFilter.empty())
			return true;
		const auto itFilter = teamFilters.find(sFilter);
		if (itFilter == teamFilters.end() || itFilter->second.m_iControlPoint == -2)
			return false;
		const auto& tFilter = itFilter->second;
		int iPacked = tFilter.m_iTeam;
		if (tFilter.m_iControlPoint >= 0)
			iPacked = -(((tFilter.m_iControlPoint + 1) << 2) | (tFilter.m_iTeam & 3));
		vOut.emplace_back(iPacked, tFilter.m_bNegated);
		return true;
	};
	for (int si = 0; si < int(entities.size()); ++si)
	{
		const IoEntity_t& e = entities[size_t(si)];
		if (!fIsTriggerClass(e.m_sClass) || e.m_vOutputs.empty() || e.m_sModel.empty() || e.m_sModel[0] != '*')
			continue;
		const model_t* pModel = I::ModelLoader ? I::ModelLoader->FindModel(e.m_sModel.c_str()) : nullptr;
		if (!pModel || !I::ModelInfoClient)
			continue;
		Vector lo{}, hi{};
		I::ModelInfoClient->GetModelBounds(pModel, lo, hi);
		if (!std::isfinite(lo.x) || !std::isfinite(lo.y) || !std::isfinite(lo.z)
			|| !std::isfinite(hi.x) || !std::isfinite(hi.y) || !std::isfinite(hi.z)
			|| hi.x - lo.x < 4.f || hi.y - lo.y < 4.f || hi.z - lo.z < 4.f)
			continue;
		matrix3x4 mat{};
		Math::AngleMatrix(e.m_vAngles, mat, true);
		mat[0][3] = e.m_vOrigin.x; mat[1][3] = e.m_vOrigin.y; mat[2][3] = e.m_vOrigin.z;
		ScriptTrigger_t trig;
		trig.m_bBoxModel = fIsAxisAlignedBoxModel(pModel);
		Vector mins = { FLT_MAX, FLT_MAX, FLT_MAX }, maxs = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
		for (int c = 0; c < 8; ++c)
		{
			const Vector local = { (c & 1) ? hi.x : lo.x, (c & 2) ? hi.y : lo.y, (c & 4) ? hi.z : lo.z };
			const Vector p = {
				mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
				mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
				mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
			};
			if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
			{
				mins = maxs;
				break;
			}
			trig.m_vFootprint[size_t(c)] = p;
			mins.x = std::min(mins.x, p.x); mins.y = std::min(mins.y, p.y); mins.z = std::min(mins.z, p.z);
			maxs.x = std::max(maxs.x, p.x); maxs.y = std::max(maxs.y, p.y); maxs.z = std::max(maxs.z, p.z);
		}
		if (!std::isfinite(mins.x) || !std::isfinite(mins.y) || !std::isfinite(mins.z)
			|| !std::isfinite(maxs.x) || !std::isfinite(maxs.y) || !std::isfinite(maxs.z)
			|| maxs.x - mins.x < 4.f || maxs.y - mins.y < 4.f || maxs.z - mins.z < 4.f)
			continue;
		trig.m_vMins = mins; trig.m_vMaxs = maxs;
		// Buttons and other trigger classes remain notification dependencies, not proven walk-in openers.
		trig.m_bCanActivate = e.m_sClass == "trigger_multiple" || e.m_sClass == "trigger_once";
		if (!e.m_sStartDisabled.empty() && std::atoi(e.m_sStartDisabled.c_str()) != 0)
			trig.m_bCanActivate = false;
		if (e.m_sClass.starts_with("trigger_"))
		{
			const int iFlags = std::atoi(e.m_sSpawnFlags.c_str());
			if ((iFlags & (0x01 | 0x40 | 0x200)) == 0 || (iFlags & 0x20) != 0)
				trig.m_bCanActivate = false;
		}
		std::vector<std::pair<int, bool>> baseFilters;
		if (!fFilterConditions(e.m_sFilter, baseFilters))
		{
			trig.m_iTeam = -1;
			trig.m_bCanActivate = false;
		}
		else if (!baseFilters.empty())
		{
			trig.m_iTeam = baseFilters[0].first;
			trig.m_bTeamNegated = baseFilters[0].second;
		}
		// Full notification graph: wake all reachable obstacles regardless of
		// whether a particular output is an opening input.
		{
			std::vector<uint8_t> seen(entities.size(), 0);
			std::vector<int> stack;
			for (const auto& edge : adj[size_t(si)])
				if (edge.to >= 0 && edge.to < int(entities.size()) && edge.to != si && !seen[size_t(edge.to)])
				{
					seen[size_t(edge.to)] = 1;
					stack.push_back(edge.to);
				}
			while (!stack.empty())
			{
				const int cur = stack.back();
				stack.pop_back();
				if (entityObstacle[size_t(cur)] >= 0)
					trig.m_vObstacles.push_back(entityObstacle[size_t(cur)]);
				for (const auto& edge : adj[size_t(cur)])
					if (edge.to >= 0 && edge.to < int(entities.size()) && !seen[size_t(edge.to)])
					{
						seen[size_t(edge.to)] = 1;
						stack.push_back(edge.to);
					}
			}
			std::sort(trig.m_vObstacles.begin(), trig.m_vObstacles.end());
			trig.m_vObstacles.erase(std::unique(trig.m_vObstacles.begin(), trig.m_vObstacles.end()), trig.m_vObstacles.end());
		}
		if (!trig.m_bCanActivate || trig.m_vObstacles.empty())
		{
			m_vScriptTriggers.push_back(std::move(trig));
			continue;
		}
		struct Grant_t
		{
			std::vector<std::pair<int, bool>> filters;
			std::vector<int> obstacles;
		};
		std::vector<Grant_t> grants;
		auto fAddGrant = [&](const std::vector<std::pair<int, bool>>& filters, int obs)
		{
			auto it = std::find_if(grants.begin(), grants.end(), [&](const Grant_t& g) { return g.filters == filters; });
			if (it == grants.end())
			{
				grants.push_back({ filters, { obs } });
			}
			else if (std::find(it->obstacles.begin(), it->obstacles.end(), obs) == it->obstacles.end())
				it->obstacles.push_back(obs);
		};
		auto fRelayConditions = [&](int iEntity, std::vector<std::pair<int, bool>>& filters) -> bool
		{
			const IoEntity_t& relay = entities[size_t(iEntity)];
			if (relay.m_sClass != "logic_relay")
				return false;
			if (!relay.m_sStartDisabled.empty() && std::atoi(relay.m_sStartDisabled.c_str()) != 0)
				return false;
			return fFilterConditions(relay.m_sFilter, filters);
		};
		std::function<void(int, bool, std::vector<int>&, std::vector<std::pair<int, bool>>&, int)> fVisitOpen;
		fVisitOpen = [&](int iEntity, bool bTriggerSource, std::vector<int>& path,
			std::vector<std::pair<int, bool>>& filters, int iDepth)
		{
			if (iDepth > 16 || path.size() > 16)
				return;
			const IoEntity_t& src = entities[size_t(iEntity)];
			for (const auto& out : src.m_vOutputs)
			{
				if (bTriggerSource)
				{
					if (!out.m_bApproach)
						continue;
				}
				else if (out.m_sKey != "ontrigger")
					continue;
				std::vector<int> targets;
				fResolveTargets(out.m_sTarget, targets);
				for (const int to : targets)
				{
					if (to < 0 || to >= int(entities.size()) || to == iEntity)
						continue;
					if (std::find(path.begin(), path.end(), to) != path.end())
						continue;
					const int obs = entityObstacle[size_t(to)];
					if (obs >= 0)
					{
						if (out.m_bOpens)
							fAddGrant(filters, obs);
						continue;
					}
					const IoEntity_t& target = entities[size_t(to)];
					if (target.m_sClass != "logic_relay")
						continue;
					if (out.m_sInput != "trigger" && out.m_sInput != "toggle")
						continue;
					std::vector<std::pair<int, bool>> nextFilters = filters;
					if (!fRelayConditions(to, nextFilters))
						continue;
					path.push_back(to);
					fVisitOpen(to, false, path, nextFilters, iDepth + 1);
					path.pop_back();
				}
			}
		};
		{
			std::vector<int> path{ si };
			std::vector<std::pair<int, bool>> filters = baseFilters;
			fVisitOpen(si, true, path, filters, 0);
		}
		if (grants.empty())
		{
			m_vScriptTriggers.push_back(std::move(trig));
			continue;
		}
		for (auto& grant : grants)
		{
			ScriptTrigger_t instance = trig;
			instance.m_vTeamFilters = std::move(grant.filters);
			instance.m_vOpenObstacles = std::move(grant.obstacles);
			std::sort(instance.m_vOpenObstacles.begin(), instance.m_vOpenObstacles.end());
			instance.m_vOpenObstacles.erase(std::unique(instance.m_vOpenObstacles.begin(), instance.m_vOpenObstacles.end()),
				instance.m_vOpenObstacles.end());
			m_vScriptTriggers.push_back(std::move(instance));
		}
	}
	m_doorAccess.assign(m_doorways.size(), {});
	m_uDoorRegistryCount = uint32_t(m_doorways.size());
	++m_uDoorPolicyRevision;
	for (auto& door : m_doorways)
		for (uint32_t i = 0; i < m_vScriptTriggers.size(); ++i)
		{
			const auto& t = m_vScriptTriggers[i];
			if (std::find(t.m_vOpenObstacles.begin(), t.m_vOpenObstacles.end(), int(door.obstacle)) != t.m_vOpenObstacles.end())
				door.openers.push_back({ i, t.m_vFootprint });
		}
}

bool CNavEngineV2::IsMoveLinearEntity(CBaseEntity* pEntity) const
{
	if (!pEntity || m_vMoveLinearModels.empty() || !I::ModelInfoClient)
		return false;
	const model_t* pModel = pEntity->GetModel();
	if (!pModel)
		return false;
	// Brush movers have no CFuncMoveLinear client class; match the inline model
	// name against func_movelinear entities parsed from the map entity lump.
	const char* szModel = I::ModelInfoClient->GetModelName(pModel);
	// Inline brush models start with '*'; reject props without allocating.
	return szModel && szModel[0] == '*' && std::find(m_vMoveLinearModels.begin(), m_vMoveLinearModels.end(), szModel) != m_vMoveLinearModels.end();
}

// Included routing definitions also report live door clearance for diagnostics.
namespace
{
	// Process-lifetime storage: lifecycle callbacks can also run on the listen-server job.
	static_assert(std::atomic<uint64_t>::is_always_lock_free);
	struct DoorLifecycleMailbox_t
	{
		std::array<std::atomic<uint64_t>, 4096> slots{};
		std::array<std::atomic<uint64_t>, 64> pending{};
		std::atomic<uint64_t> summary{};
	} g_doorLifecycle;
	int g_doorProbeCalls = 0;
	int g_doorProbePass = 0;
}

void CNavEngineV2::RegisterDoorLifecycle(int index, uint32_t handle)
{
	if (index > 0 && index < 4096)
		g_doorLifecycle.slots[index].store(handle, std::memory_order_release);
}

void CNavEngineV2::ResetDoorLifecycle()
{
	// Existing quiescent map teardown owns reset; callbacks never replace identities.
	for (auto& slot : g_doorLifecycle.slots) slot.store(0, std::memory_order_release);
	for (auto& word : g_doorLifecycle.pending) word.store(0, std::memory_order_release);
	g_doorLifecycle.summary.store(0, std::memory_order_release);
	m_aReleasedDoorHandles.fill(0);
	g_doorProbeCalls = 0;
	g_doorProbePass = 0;
}

void CNavEngineV2::PublishDoorLifecycle(int index, uint32_t handle, uint64_t flag)
{
	if (G::Unload || index <= 0 || index >= 4096 || !handle) return;
	flag &= kDoorLifecycleWake | kDoorLifecycleRemoved | kDoorLifecycleReleased;
	if (!flag) return;
	auto& slot = g_doorLifecycle.slots[index];
	uint64_t observed = slot.load(std::memory_order_acquire);
	do
	{
		if (uint32_t(observed) != handle) return;
	} while (!slot.compare_exchange_weak(observed, observed | flag, std::memory_order_acq_rel, std::memory_order_acquire));
	const unsigned word = unsigned(index) >> 6;
	g_doorLifecycle.pending[word].fetch_or(1ull << (index & 63), std::memory_order_release);
	g_doorLifecycle.summary.fetch_or(1ull << word, std::memory_order_release);
}

void CNavEngineV2::QueueScriptObstacle(int iObstacle, bool bForce)
{
	if (iObstacle < 0 || size_t(iObstacle) >= m_vScriptObstacles.size())
		return;
	auto& ob = m_vScriptObstacles[size_t(iObstacle)];
	if (bForce)
		ob.m_bForced = true;
	ob.m_bDirty = true;
	if (iObstacle < 4096 && !m_aScriptPending[size_t(iObstacle)])
	{
		if (iObstacle < 4096) m_aScriptPending[size_t(iObstacle)] = 1;
		m_vScriptPending.push_back(iObstacle);
	}
}

void CNavEngineV2::ConsumeDoorLifecycle()
{
	uint64_t words = g_doorLifecycle.summary.exchange(0, std::memory_order_acq_rel);
	while (words)
	{
		const unsigned word = std::countr_zero(words);
		words &= words - 1;
		uint64_t indices = g_doorLifecycle.pending[word].exchange(0, std::memory_order_acq_rel);
		while (indices)
		{
			const int index = int(word * 64 + std::countr_zero(indices));
			indices &= indices - 1;
			auto& slot = g_doorLifecycle.slots[index];
			uint64_t observed = slot.load(std::memory_order_acquire);
			const uint64_t flags = observed & (kDoorLifecycleWake | kDoorLifecycleRemoved | kDoorLifecycleReleased);
			if (!flags) continue;
			const auto it = m_mScriptEntToObstacle.find(index);
			if (it != m_mScriptEntToObstacle.end() && it->second >= 0 && size_t(it->second) < m_vScriptObstacles.size())
			{
				auto& ob = m_vScriptObstacles[size_t(it->second)];
				if (ob.m_bDoor && ob.m_iEntIndex == index && ob.m_uEntHandle == uint32_t(observed))
				{
					m_doorPolicyDirty = true;
					QueueScriptObstacle(it->second, true);
					m_bCutsDirty = true;
					if (flags & kDoorLifecycleRemoved)
					{
						++m_uDoorLifecycleRemovals;
						m_aReleasedDoorHandles[index] = ob.m_uEntHandle;
						if (g_scriptMailbox.watched[size_t(index)].load(std::memory_order_acquire) == ob.m_uEntHandle)
							g_scriptMailbox.watched[size_t(index)].store(0, std::memory_order_release);
						m_mScriptEntToObstacle.erase(it);
						ob.m_iEntIndex = 0;
						ob.m_uEntHandle = 0;
						ob.m_bHasLastPose = ob.m_bHasTop = false;
						m_bScriptObstaclesNeedMatch = true;
					}
					else if (flags & kDoorLifecycleWake)
						++m_uDoorLifecycleWakes;
				}
			}
			if ((flags & kDoorLifecycleReleased) && m_aReleasedDoorHandles[index] == uint32_t(observed))
			{
				// Release has returned: a full update may now recreate this exact serial.
				++m_uDoorLifecycleReleases;
				m_aReleasedDoorHandles[index] = 0;
				RegisterDoorLifecycle(index, 0);
				m_bScriptObstaclesNeedMatch = true;
				m_bCutsDirty = true;
			}
			// Keep REMOVED/identity until completion so the post-Release publisher can match.
			const uint64_t clearFlags = (flags & kDoorLifecycleReleased) ? flags : (flags & kDoorLifecycleWake);
			// A newer producer owns its flags and republishes pending/summary. Never retry clearing.
			slot.compare_exchange_strong(observed, observed & ~clearFlags, std::memory_order_acq_rel, std::memory_order_acquire);
		}
	}
}

void CNavEngineV2::PublishAttachedLifecycle(int index, uint32_t handle)
{
	if (G::Unload || index <= 0 || index >= 4096 || !handle)
		return;
	// Lifecycle discovery/reconciliation runs for the current occupant of the
	// index even when it is unwatched, so dormancy, creation and serial reuse
	// cannot strand stationary surfaces without periodic enumeration.
	NavV2MarkMailboxBits(g_attachedMailbox.discoverBits, g_attachedMailbox.discoverSummary, index);
	NavV2MarkMailboxBits(g_dynamicMailbox.discoverBits, g_dynamicMailbox.discoverSummary, index);
	NavV2MarkMailboxBits(g_scriptMailbox.discoverBits, g_scriptMailbox.discoverSummary, index);
}

// Transform/collision/network hooks reject unwatched entities with one bitset check.
void CNavEngineV2::NotifyEntityChanged(CBaseEntity* pEntity, bool bForce)
{
	if (!pEntity || G::Unload)
		return;
	const int iIndex = pEntity->entindex();
	if (iIndex <= 0 || iIndex >= 4096)
		return;
	const uint32_t uHandle = uint32_t(pEntity->GetRefEHandle().ToInt());
	if (!uHandle)
		return;
	if (pEntity->GetClassID() == ETFClassID::CFuncTrackTrain)
	{
		const uint32_t uWatched = g_attachedMailbox.watched[size_t(iIndex)].load(std::memory_order_acquire);
		if (uWatched == uHandle)
		{
			NavV2MarkMailboxBits(g_attachedMailbox.dirtyBits, g_attachedMailbox.dirtySummary, iIndex);
			if (bForce)
				NavV2MarkMailboxBits(g_attachedMailbox.rebuildBits, g_attachedMailbox.rebuildSummary, iIndex);
			g_attachedMailbox.notifyCount.fetch_add(1, std::memory_order_relaxed);
		}
		else
			NavV2MarkMailboxBits(g_attachedMailbox.discoverBits, g_attachedMailbox.discoverSummary, iIndex);
	}
	if (pEntity->IsPlayer())
		return;
	if (g_dynamicMailbox.watched[size_t(iIndex)].load(std::memory_order_acquire) == uHandle)
	{
		NavV2MarkMailboxBits(g_dynamicMailbox.dirtyBits, g_dynamicMailbox.dirtySummary, iIndex);
		if (bForce)
			NavV2MarkMailboxBits(g_dynamicMailbox.rebuildBits, g_dynamicMailbox.rebuildSummary, iIndex);
		g_dynamicMailbox.notifyCount.fetch_add(1, std::memory_order_relaxed);
	}
	else if (bForce)
		NavV2MarkMailboxBits(g_dynamicMailbox.discoverBits, g_dynamicMailbox.discoverSummary, iIndex);
	if (g_scriptMailbox.watched[size_t(iIndex)].load(std::memory_order_acquire) == uHandle)
	{
		NavV2MarkMailboxBits(g_scriptMailbox.dirtyBits, g_scriptMailbox.dirtySummary, iIndex);
		if (bForce)
			NavV2MarkMailboxBits(g_scriptMailbox.rebuildBits, g_scriptMailbox.rebuildSummary, iIndex);
		g_scriptMailbox.notifyCount.fetch_add(1, std::memory_order_relaxed);
	}
	else if (bForce)
		NavV2MarkMailboxBits(g_scriptMailbox.discoverBits, g_scriptMailbox.discoverSummary, iIndex);
}

void CNavEngineV2::NotifyMapEvent(uint8_t eventMask)
{
	if (!eventMask)
		return;
	m_doorPolicyDirty = true;
	m_bCutsDirty = true;
	m_iPendingMapEventMask |= eventMask;
	m_iFiredMapEventMask |= eventMask;
	m_nextCutTick = 0;
	if (eventMask & (kNavMapEventRound | kNavMapEventSetup))
		m_bScriptObstaclesNeedMatch = true;
}

namespace
{
	RecvVarProxyFn g_oldOriginProxy = nullptr;
	RecvVarProxyFn g_oldAnglesProxy = nullptr;
	RecvVarProxyFn g_oldMinsProxy = nullptr;
	RecvVarProxyFn g_oldMaxsProxy = nullptr;
	RecvVarProxyFn g_oldSolidTypeProxy = nullptr;
	RecvVarProxyFn g_oldSolidFlagsProxy = nullptr;
	RecvVarProxyFn g_oldCollisionGroupProxy = nullptr;
	RecvVarProxyFn g_oldModelIndexProxy = nullptr;
	RecvVarProxyFn g_oldMoveParentProxy = nullptr;
	RecvVarProxyFn g_oldTeamProxy = nullptr;
	std::atomic<bool> g_bProxyHooksInstalled{ false };
	struct NavV2ProxyRestore_t
	{
		RecvProp* m_pProp = nullptr;
		RecvVarProxyFn m_Old = nullptr;
		RecvVarProxyFn m_New = nullptr;
	};
	std::vector<NavV2ProxyRestore_t> g_vProxyRestores;

	#define NAV_V2_PROXY_WRAPPER(NAME, OLD, FORCE) \
	void NAME(const CRecvProxyData* pData, void* pStruct, void* pOut) \
	{ \
		if (OLD) OLD(pData, pStruct, pOut); \
		if (pStruct && !G::Unload) \
			F::NavEngineV2.NotifyEntityChanged(reinterpret_cast<CBaseEntity*>(pStruct), FORCE); \
	}
	NAV_V2_PROXY_WRAPPER(NavV2ProxyOrigin, g_oldOriginProxy, false)
	NAV_V2_PROXY_WRAPPER(NavV2ProxyAngles, g_oldAnglesProxy, false)
	#define NAV_V2_COLLISION_PROXY_WRAPPER(NAME, OLD) \
	void NAME(const CRecvProxyData* pData, void* pStruct, void* pOut) \
	{ \
		if (OLD) OLD(pData, pStruct, pOut); \
		if (pStruct && !G::Unload) \
		{ \
			auto* pCollision = reinterpret_cast<CCollisionProperty*>(pStruct); \
			if (pCollision->m_pOuter) \
				F::NavEngineV2.NotifyEntityChanged(pCollision->m_pOuter, true); \
		} \
	}
	NAV_V2_COLLISION_PROXY_WRAPPER(NavV2ProxyMins, g_oldMinsProxy)
	NAV_V2_COLLISION_PROXY_WRAPPER(NavV2ProxyMaxs, g_oldMaxsProxy)
	NAV_V2_COLLISION_PROXY_WRAPPER(NavV2ProxySolidType, g_oldSolidTypeProxy)
	NAV_V2_COLLISION_PROXY_WRAPPER(NavV2ProxySolidFlags, g_oldSolidFlagsProxy)
	NAV_V2_PROXY_WRAPPER(NavV2ProxyCollisionGroup, g_oldCollisionGroupProxy, true)
	NAV_V2_PROXY_WRAPPER(NavV2ProxyModelIndex, g_oldModelIndexProxy, true)
	NAV_V2_PROXY_WRAPPER(NavV2ProxyMoveParent, g_oldMoveParentProxy, true)
	NAV_V2_PROXY_WRAPPER(NavV2ProxyTeam, g_oldTeamProxy, true)
}

void CNavEngineV2::InstallEntityProxyHooks()
{
	bool bExpected = false;
	if (!g_bProxyHooksInstalled.compare_exchange_strong(bExpected, true, std::memory_order_acq_rel))
		return;
	if (!I::Client)
	{
		g_bProxyHooksInstalled.store(false, std::memory_order_release);
		return;
	}
	RecvTable* pTable = nullptr;
	for (ClientClass* pClass = I::Client->GetAllClasses(); pClass; pClass = pClass->m_pNext)
	{
		if (pClass->m_pRecvTable && pClass->m_pNetworkName && std::strcmp(pClass->m_pNetworkName, "CBaseEntity") == 0)
		{
			pTable = pClass->m_pRecvTable;
			break;
		}
	}
	if (!pTable)
	{
		g_bProxyHooksInstalled.store(false, std::memory_order_release);
		return;
	}
	std::function<RecvProp*(RecvTable*, const char*)> fFindProp = [&](RecvTable* tbl, const char* szName) -> RecvProp*
	{
		if (!tbl)
			return nullptr;
		for (int i = 0; i < tbl->GetNumProps(); ++i)
		{
			RecvProp* pProp = tbl->GetProp(i);
			if (!pProp)
				continue;
			if (pProp->m_pVarName && std::strcmp(pProp->m_pVarName, szName) == 0)
				return pProp;
			if (RecvTable* pChild = pProp->GetDataTable())
				if (RecvProp* pFound = fFindProp(pChild, szName))
					return pFound;
		}
		return nullptr;
	};
	auto fPatch = [&](const char* szName, RecvVarProxyFn fn, RecvVarProxyFn& oldFn)
	{
		RecvProp* pProp = fFindProp(pTable, szName);
		if (!pProp)
			return;
		oldFn = pProp->GetProxyFn();
		g_vProxyRestores.push_back({ pProp, oldFn, fn });
		pProp->SetProxyFn(fn);
	};
	fPatch("m_vecOrigin", &NavV2ProxyOrigin, g_oldOriginProxy);
	fPatch("m_angRotation", &NavV2ProxyAngles, g_oldAnglesProxy);
	fPatch("m_vecMins", &NavV2ProxyMins, g_oldMinsProxy);
	fPatch("m_vecMaxs", &NavV2ProxyMaxs, g_oldMaxsProxy);
	fPatch("m_nSolidType", &NavV2ProxySolidType, g_oldSolidTypeProxy);
	fPatch("m_usSolidFlags", &NavV2ProxySolidFlags, g_oldSolidFlagsProxy);
	fPatch("m_CollisionGroup", &NavV2ProxyCollisionGroup, g_oldCollisionGroupProxy);
	fPatch("m_nModelIndex", &NavV2ProxyModelIndex, g_oldModelIndexProxy);
	fPatch("moveparent", &NavV2ProxyMoveParent, g_oldMoveParentProxy);
	fPatch("m_iTeamNum", &NavV2ProxyTeam, g_oldTeamProxy);
}

void CNavEngineV2::UninstallEntityProxyHooks()
{
	if (!g_bProxyHooksInstalled.exchange(false, std::memory_order_acq_rel))
		return;
	for (auto it = g_vProxyRestores.rbegin(); it != g_vProxyRestores.rend(); ++it)
	{
		if (it->m_pProp && it->m_pProp->GetProxyFn() == it->m_New)
			it->m_pProp->SetProxyFn(it->m_Old);
	}
	g_vProxyRestores.clear();
}

void CNavEngineV2::MatchScriptObstacles()
{
	m_bScriptObstaclesNeedMatch = false;
	if (m_vScriptObstacles.empty() || !I::ModelInfoClient)
		return;
	for (size_t oi = 0; oi < m_vScriptObstacles.size(); ++oi)
	{
		auto& ob = m_vScriptObstacles[oi];
		if (ob.m_iEntIndex > 0)
			continue;
		int iBest = 0;
		uint32_t uBestHandle = 0;
		float flBestDist = FLT_MAX;
		const bool bBrush = !ob.m_sModel.empty() && ob.m_sModel[0] == '*';
		for (int i = 1; i < 4096; ++i)
		{
			const auto& cand = m_aEntityCandidates[size_t(i)];
			if (!cand.m_bValid || !cand.m_uHandle)
				continue;
			if (m_aReleasedDoorHandles[size_t(i)]) continue;
			if (m_mScriptEntToObstacle.contains(i))
				continue;
			CBaseEntity* pEnt = I::ClientEntityList
				? reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(i)) : nullptr;
			if (!pEnt || uint32_t(pEnt->GetRefEHandle().ToInt()) != cand.m_uHandle)
				continue;
			if (!pEnt->GetModel())
				continue;
			const uint32_t handle = cand.m_uHandle;
			if (ob.m_bDoor && !handle)
				continue;
			const char* szModel = I::ModelInfoClient->GetModelName(pEnt->GetModel());
			if (!szModel || ob.m_sModel != szModel)
				continue;
			if (bBrush)
			{
				iBest = i;
				uBestHandle = handle;
				break;
			}
			const float flDist = pEnt->GetAbsOrigin().DistToSqr(ob.m_vClosedOrigin);
			if (flDist < flBestDist)
			{
				flBestDist = flDist;
				iBest = i;
				uBestHandle = handle;
			}
		}
		if (iBest && (bBrush || flBestDist <= 256.f * 256.f))
		{
			ob.m_iEntIndex = iBest;
			if (ob.m_bDoor) m_doorPolicyDirty = true;
			ob.m_uEntHandle = uBestHandle;
			ob.m_bDirty = true;
			ob.m_bForced = true;
			ob.m_bHasLastPose = false;
			ob.m_iLastUpdateTick = 0;
			ob.m_iLastCheckTick = 0;
			m_mScriptEntToObstacle[iBest] = int(oi);
			if (ob.m_bDoor)
			{
				++m_uDoorRebinds;
				m_aReleasedDoorHandles[iBest] = 0;
				RegisterDoorLifecycle(iBest, uBestHandle);
			}
			if (iBest > 0 && iBest < 4096)
				g_scriptMailbox.watched[size_t(iBest)].store(uBestHandle, std::memory_order_release);
			if (ob.m_iEventMask & kNavMapEventPeriodic)
				QueueScriptObstacle(int(oi), true);
		}
	}
}

bool CNavEngineV2::ComputeClosedDoorPane(const ScriptObstacle_t& obstacle, CBaseEntity* pEnt, Pane_t& outPane) const
{
	if (!pEnt)
		return false;
	Vector lmins{}, lmaxs{};
	bool bHaveBounds = false;
	if (ICollideable* pCol = pEnt->GetCollideable())
	{
		const Vector a = pCol->OBBMins(), b = pCol->OBBMaxs();
		if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z)
			&& std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z)
			&& b.x > a.x + 0.05f && b.y > a.y + 0.05f && b.z > a.z + 0.05f)
		{
			lmins = a; lmaxs = b;
			bHaveBounds = true;
		}
	}
	if (!bHaveBounds)
	{
		lmins = pEnt->m_vecMins(); lmaxs = pEnt->m_vecMaxs();
		if (!(lmaxs.x > lmins.x + 0.05f && lmaxs.y > lmins.y + 0.05f && lmaxs.z > lmins.z + 0.05f))
			return false;
	}
	matrix3x4 mat{};
	Math::AngleMatrix(obstacle.m_vClosedAngles, mat, true);
	mat[0][3] = obstacle.m_vClosedOrigin.x;
	mat[1][3] = obstacle.m_vClosedOrigin.y;
	mat[2][3] = obstacle.m_vClosedOrigin.z;
	Vector wmin = { FLT_MAX, FLT_MAX, FLT_MAX }, wmax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
	for (int c = 0; c < 8; ++c)
	{
		const Vector local = {
			(c & 1) ? lmaxs.x : lmins.x,
			(c & 2) ? lmaxs.y : lmins.y,
			(c & 4) ? lmaxs.z : lmins.z
		};
		const Vector p = {
			mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
			mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
			mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
		};
		if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
			return false;
		wmin.x = std::min(wmin.x, p.x); wmin.y = std::min(wmin.y, p.y); wmin.z = std::min(wmin.z, p.z);
		wmax.x = std::max(wmax.x, p.x); wmax.y = std::max(wmax.y, p.y); wmax.z = std::max(wmax.z, p.z);
	}
	outPane = { wmin - Vector(24, 24, 62), wmax + Vector(24, 24, 0) };
	return true;
}

bool CNavEngineV2::TriggerTeamMatches(const ScriptTrigger_t& trig, int iTeam) const
{
	auto fMatch = [&](int iTeamField, bool bNegated) -> bool
	{
		if (iTeamField < 0 && iTeamField != -1)
		{
			const int uPacked = -iTeamField;
			int iFilterTeam = uPacked & 3;
			const int iPoint = (uPacked >> 2) - 1;
			if (auto pResource = H::Entities.GetObjectiveResource())
			{
				const int iNumPoints = std::clamp(pResource->m_iNumControlPoints(), 0, 8);
				if (iPoint >= 0 && iPoint < iNumPoints)
				{
					const int iOwner = pResource->m_iOwner(iPoint);
					if (iOwner == TF_TEAM_RED || iOwner == TF_TEAM_BLUE)
						iFilterTeam = iOwner;
				}
			}
			if (iFilterTeam != TF_TEAM_RED && iFilterTeam != TF_TEAM_BLUE)
				return false;
			const bool bMatch = iTeam == iFilterTeam;
			return bNegated ? !bMatch : bMatch;
		}
		if (iTeamField < 0)
			return false;
		if (iTeamField == 0)
			return true;
		const bool bMatch = iTeam == iTeamField;
		return bNegated ? !bMatch : bMatch;
	};
	if (!trig.m_vTeamFilters.empty())
	{
		for (const auto& [iTeamField, bNegated] : trig.m_vTeamFilters)
			if (!fMatch(iTeamField, bNegated))
				return false;
		return true;
	}
	return fMatch(trig.m_iTeam, trig.m_bTeamNegated);
}

// Native TF2 team-owned doors block the opposite team even when momentarily
// open (e.g. an enemy spawn gate held open by its owner). If any usable
// trigger is unrestricted, or matches the local team, the door is not
// team-owned against us.
bool CNavEngineV2::DoorBlockedByTeamOwner(const ScriptObstacle_t&, int iObstacle, int iTeam) const
{
	bool bRestrictedToOtherTeam = false;
	for (const auto& trig : m_vScriptTriggers)
	{
		if (!trig.m_bCanActivate)
			continue;
		if (std::find(trig.m_vOpenObstacles.begin(), trig.m_vOpenObstacles.end(), iObstacle) == trig.m_vOpenObstacles.end())
			continue;
		if (TriggerTeamMatches(trig, iTeam) && trig.m_iTeam == 0)
			return false;
		if (TriggerTeamMatches(trig, iTeam))
			return false;
		if (trig.m_iTeam != -1 || !trig.m_vTeamFilters.empty())
			bRestrictedToOtherTeam = true;
	}
	return bRestrictedToOtherTeam;
}

uint8_t CNavEngineV2::ClosedDoorOpenDirections(const ScriptObstacle_t& obstacle, int iObstacle, int iTeam) const
{
	if (!obstacle.m_bHasClosedPlane || obstacle.m_bInitiallyLocked)
		return 0;
	if (DoorBlockedByTeamOwner(obstacle, iObstacle, iTeam))
		return 0;
	const Vector& vCenter = obstacle.m_vClosedCenter;
	const Vector& vNormal = obstacle.m_vClosedNormal;
	const float flNormal2 = vNormal.x * vNormal.x + vNormal.y * vNormal.y;
	if (!std::isfinite(flNormal2) || flNormal2 < 0.25f
		|| !std::isfinite(vCenter.x) || !std::isfinite(vCenter.y) || !std::isfinite(vCenter.z))
		return 0;
	uint8_t uDirections = 0;
	constexpr float kSideEps = 1.f;
	for (const auto& trig : m_vScriptTriggers)
	{
		if (!trig.m_bCanActivate || !TriggerTeamMatches(trig, iTeam)
			|| std::find(trig.m_vOpenObstacles.begin(), trig.m_vOpenObstacles.end(), iObstacle) == trig.m_vOpenObstacles.end())
			continue;
		float flTrigLo = FLT_MAX, flTrigHi = -FLT_MAX;
		bool bValid = true;
		for (const auto& point : trig.m_vFootprint)
		{
			const float flSide = (point.x - vCenter.x) * vNormal.x + (point.y - vCenter.y) * vNormal.y;
			if (!std::isfinite(flSide) || !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
			{
				bValid = false;
				break;
			}
			flTrigLo = std::min(flTrigLo, flSide);
			flTrigHi = std::max(flTrigHi, flSide);
		}
		if (!bValid)
			continue;
		if (trig.m_bBoxModel)
		{
			if (flTrigLo < -kSideEps)
				uDirections |= kNavV2DoorFromNegative;
			if (flTrigHi > kSideEps)
				uDirections |= kNavV2DoorFromPositive;
		}
		else
		{
			// For non-box/compound trigger brushes the transformed bounds can
			// overstate occupancy. Only a side fully containing the bounds is
			// proven; a plane-crossing bound grants neither side.
			if (flTrigHi < -kSideEps)
				uDirections |= kNavV2DoorFromNegative;
			else if (flTrigLo > kSideEps)
				uDirections |= kNavV2DoorFromPositive;
		}
	}
	return uDirections;
}

bool CNavEngineV2::SetDoorAccess(size_t index, int team)
{
	if (index >= m_doorways.size())
		return false;
	const auto& door = m_doorways[index];
	const auto& ob = m_vScriptObstacles[door.obstacle];
	DoorAccess_t next;
	if (team == TF_TEAM_RED || team == TF_TEAM_BLUE)
	{
		next.directions = ClosedDoorOpenDirections(ob, int(door.obstacle), team);
		if (next.directions)
			for (const auto& opener : door.openers)
			{
				const auto& t = m_vScriptTriggers[opener.trigger];
				if (t.m_bCanActivate && TriggerTeamMatches(t, team))
					next.triggers.push_back(opener.trigger);
			}
	}
	if (next == m_doorAccess[index]) return false;
	constexpr uint8_t kBothDirections = kNavV2DoorFromNegative | kNavV2DoorFromPositive;
	const bool bWasRestricted = m_doorAccess[index].directions != kBothDirections;
	const bool bIsRestricted = next.directions != kBothDirections;
	m_doorAccess[index] = std::move(next);
	++m_uDoorPolicyRevision;
	if (bWasRestricted != bIsRestricted)
		++m_uDoorTopologyRevision;
	return true;
}

// Consume door events before waiting for a cut worker. Workers never own permissions.
void CNavEngineV2::RefreshDoorAccess(CTFPlayer* local)
{
	// Lifecycle hooks and existing dirty wakes supply binding changes; never poll.
	if (!m_doorPolicyDirty || !local) return;
	m_doorPolicyDirty = false;
	const int team = local->m_iTeamNum();
	bool changed = false;
	for (size_t oi = 0; oi < m_vScriptObstacles.size(); ++oi)
	{
		auto& ob = m_vScriptObstacles[oi];
		if (!ob.m_bDoor)
			continue;
		const uint8_t uDirections = (team == TF_TEAM_RED || team == TF_TEAM_BLUE)
			? ClosedDoorOpenDirections(ob, int(oi), team) : 0;
		if (ob.m_uOpenDirections != uDirections)
		{
			constexpr uint8_t kBothDirections = kNavV2DoorFromNegative | kNavV2DoorFromPositive;
			const bool bWasRestricted = ob.m_uOpenDirections != kBothDirections;
			const bool bIsRestricted = uDirections != kBothDirections;
			ob.m_uOpenDirections = uDirections;
			if (!ob.m_bSeparator)
			{
				++m_uDoorPolicyRevision;
				if (bWasRestricted != bIsRestricted)
					++m_uDoorTopologyRevision;
			}
			changed = true;
		}
	}
	for (size_t i = 0; i < m_doorways.size(); ++i)
		changed |= SetDoorAccess(i, team);
	if (changed)
	{
		++m_revision;
		m_bCutsDirty = true;
		m_nextCutTick = 0;
	}
}

void CNavEngineV2::RevalidateScriptObstacle(ScriptObstacle_t& obstacle, int iObstacle, CBaseEntity* pEnt, CTFPlayer* pLocal, bool bForce)
{
	if (!pEnt || pEnt->IsDormant())
		return;
	const Vector vOrigin = pEnt->GetAbsOrigin();
	const Vector vAngles = pEnt->GetAbsAngles();
	if (!bForce && obstacle.m_bHasLastPose
		&& vOrigin.DistToSqr(obstacle.m_vLastOrigin) <= 0.01f
		&& vAngles.DistToSqr(obstacle.m_vLastAngles) <= 0.01f)
		return;
	obstacle.m_vLastOrigin = vOrigin;
	obstacle.m_vLastAngles = vAngles;
	obstacle.m_bHasLastPose = true;
	obstacle.m_bHasTop = false;

	ICollideable* pCol = pEnt->GetCollideable();
	if (!obstacle.m_bDoor && (!pCol || !pCol->IsSolid() || (pCol->GetSolidFlags() & FSOLID_TRIGGER)))
	{
		obstacle.m_bActiveCut = false;
		return;
	}

	matrix3x4 mat{};
	Vector lmins{}, lmaxs{};
	bool bHaveBounds = false;
	if (pCol)
	{
		const Vector a = pCol->OBBMins(), b = pCol->OBBMaxs();
		if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z)
			&& std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z)
			&& b.x > a.x + 0.05f && b.y > a.y + 0.05f && b.z > a.z + 0.05f)
		{
			lmins = a; lmaxs = b;
			std::memcpy(mat, &pCol->CollisionToWorldTransform(), sizeof(mat));
			bHaveBounds = true;
		}
	}
	if (!bHaveBounds)
	{
		lmins = pEnt->m_vecMins(); lmaxs = pEnt->m_vecMaxs();
		if (!(lmaxs.x > lmins.x + 0.05f && lmaxs.y > lmins.y + 0.05f && lmaxs.z > lmins.z + 0.05f))
		{
			obstacle.m_bActiveCut = false;
			return;
		}
		Math::AngleMatrix(pEnt->GetAbsAngles(), mat, true);
		mat[0][3] = vOrigin.x; mat[1][3] = vOrigin.y; mat[2][3] = vOrigin.z;
	}
	auto fTransform = [&](const Vector& local)
	{
		return Vector{
			mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
			mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
			mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
		};
	};
	Vector wmin = { FLT_MAX, FLT_MAX, FLT_MAX }, wmax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
	for (int c = 0; c < 8; ++c)
	{
		const Vector local = {
			(c & 1) ? lmaxs.x : lmins.x,
			(c & 2) ? lmaxs.y : lmins.y,
			(c & 4) ? lmaxs.z : lmins.z
		};
		const Vector p = fTransform(local);
		if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
		{
			obstacle.m_bActiveCut = false;
			return;
		}
		wmin.x = std::min(wmin.x, p.x); wmin.y = std::min(wmin.y, p.y); wmin.z = std::min(wmin.z, p.z);
		wmax.x = std::max(wmax.x, p.x); wmax.y = std::max(wmax.y, p.y); wmax.z = std::max(wmax.z, p.z);
	}

	// Scripted non-door props can be huge animated/background models (e.g. a
	// rocket-flight prop whose model AABB spans the whole playable volume).
	// Their box cut would erase the map navmesh; only door brushes are allowed
	// to cut at that scale.
	if (!obstacle.m_bDoor)
	{
		const Vector propSize = lmaxs - lmins;
		const Vector worldSize = wmax - wmin;
		if (propSize.x > 2048.f || propSize.y > 2048.f || propSize.z > 2048.f
			|| worldSize.x > 2048.f || worldSize.y > 2048.f || worldSize.z > 2048.f)
		{
			obstacle.m_bActiveCut = false;
			return;
		}
	}

	// Horizontal moving brush surfaces (retractable bridges, lowering control
	// point plates, moving platforms) are excluded from the permanent bake.
	// Publish their live top as a dynamic pad so they become traversable while
	// present; the pad activates only when it links to existing floor/pads.
	{
		const Vector size = lmaxs - lmins;
		if (mat[2][2] > 0.94f && size.x >= 48.f && size.y >= 48.f)
		{
			const float flInset = std::min(6.f, 0.15f * std::min(size.x, size.y));
			const float x0 = lmins.x + flInset, x1 = lmaxs.x - flInset;
			const float y0 = lmins.y + flInset, y1 = lmaxs.y - flInset;
			if (x1 - x0 >= 4.f && y1 - y0 >= 4.f)
			{
				const Vector localCorners[4] = {
					{ x0, y0, lmaxs.z }, { x1, y0, lmaxs.z },
					{ x1, y1, lmaxs.z }, { x0, y1, lmaxs.z }
				};
				Vector corners[4];
				bool bTopFinite = true;
				for (int c = 0; c < 4; ++c)
				{
					corners[c] = fTransform(localCorners[c]);
					if (!std::isfinite(corners[c].x) || !std::isfinite(corners[c].y) || !std::isfinite(corners[c].z))
						bTopFinite = false;
				}
				if (bTopFinite)
				{
					const float flTopZ = (corners[0].z + corners[1].z + corners[2].z + corners[3].z) * 0.25f;
					for (auto& c : corners)
						c.z = flTopZ;
					const Vector vCenter = (corners[0] + corners[1] + corners[2] + corners[3]) * 0.25f;
					const Vector vProbeA = { vCenter.x, vCenter.y, flTopZ + 1.f };
					const Vector vProbeB = { vCenter.x, vCenter.y, flTopZ + 2.f };
					uint8_t uArea = 0;
					if (NavV2TraceClear(vProbeA, vProbeB, TFGame::HULL_HEIGHT))
						uArea = kNavV2AreaStand;
					else if (NavV2TraceClear(vProbeA, vProbeB, TFGame::HULL_DUCK_HEIGHT))
						uArea = kNavV2AreaCrouch;
					if (uArea)
					{
						double flArea = 0.0;
						for (int c = 0; c < 4; ++c)
							flArea += double(corners[c].x) * corners[(c + 1) % 4].y - double(corners[(c + 1) % 4].x) * corners[c].y;
						if (flArea < 0.0)
							std::reverse(std::begin(corners), std::end(corners));
						DynamicTop_t tTop;
						for (int c = 0; c < 4; ++c)
							tTop.m_vCorners[c] = corners[c];
						tTop.m_iArea = uArea;
						obstacle.m_tTop = tTop;
						obstacle.m_bHasTop = true;
					}
				}
			}
		}
	}

	bool bBlocking = false;
	if (obstacle.m_bDoor)
	{
		// Directional trigger permission is authoritative. Live door pose/hull
		// clearance and transient stuck observations do not change permission.
		if (!obstacle.m_bHasCutClosed && ComputeClosedDoorPane(obstacle, pEnt, obstacle.m_tCutClosed))
			obstacle.m_bHasCutClosed = true;
		ApplyDoorCutPolicy(obstacle);
		return;
	}
	else
	{
		// Scripted low floor props (e.g. cap_point_base plates) are walkable
		// platforms, not blockers. Cutting their full pane punches a nav hole
		// through control-point capture spots; base geometry already has the top.
		float floorTop = 0.f;
		if (mat[2][2] > 0.999f && (wmax.z - wmin.z) <= m_flStepHeight
			&& IsLowFloorProp(wmin, wmax, pEnt, floorTop))
		{
			obstacle.m_bActiveCut = false;
			return;
		}
		bBlocking = true;
	}
	if (!bBlocking)
	{
		obstacle.m_bActiveCut = false;
		return;
	}
	obstacle.m_tCut = { wmin - Vector(24, 24, 62), wmax + Vector(24, 24, 0) };
	obstacle.m_bActiveCut = true;
}

void CNavEngineV2::ParseHazards(const std::string& sEntities, const std::string&)
{
	m_vStaticHazards.clear();
	m_pNodeHazardCosts.reset();
	++m_uHazardCostRevision;
	if (sEntities.empty())
	{
		UpdateHardHazardRevision();
		return;
	}
	struct HurtRaw_t
	{
		Vector m_vMins{}, m_vMaxs{};
		float m_flDamage = 0.f;
		std::string m_sFilter;
	};
	auto fBoundsForModel = [](const std::string& sModel, const Vector& vOrigin, const Vector& vAngles, Vector& vMins, Vector& vMaxs) -> bool
	{
		if (sModel.empty() || !I::ModelLoader || !I::ModelInfoClient)
			return false;
		const auto* model = I::ModelLoader->FindModel(sModel.c_str());
		if (!model)
			return false;
		Vector lo{}, hi{};
		I::ModelInfoClient->GetModelBounds(model, lo, hi);
		if (!std::isfinite(lo.x) || !std::isfinite(lo.y) || !std::isfinite(lo.z)
			|| !std::isfinite(hi.x) || !std::isfinite(hi.y) || !std::isfinite(hi.z)
			|| hi.x <= lo.x + 0.1f || hi.y <= lo.y + 0.1f || hi.z <= lo.z + 0.1f)
			return false;
		matrix3x4 mat{};
		Math::AngleMatrix(vAngles, mat, true);
		mat[0][3] = vOrigin.x; mat[1][3] = vOrigin.y; mat[2][3] = vOrigin.z;
		vMins = { FLT_MAX, FLT_MAX, FLT_MAX };
		vMaxs = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
		for (int c = 0; c < 8; ++c)
		{
			const Vector local = { (c & 1) ? hi.x : lo.x, (c & 2) ? hi.y : lo.y, (c & 4) ? hi.z : lo.z };
			const Vector p = {
				mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
				mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
				mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
			};
			if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
				return false;
			vMins.x = std::min(vMins.x, p.x); vMins.y = std::min(vMins.y, p.y); vMins.z = std::min(vMins.z, p.z);
			vMaxs.x = std::max(vMaxs.x, p.x); vMaxs.y = std::max(vMaxs.y, p.y); vMaxs.z = std::max(vMaxs.z, p.z);
		}
		return true;
	};
	std::unordered_map<std::string, int> mFilterTeam;
	std::vector<HurtRaw_t> vHurts;
	size_t uPos = 0;
	std::string sTok;
	while (NextToken(sEntities, uPos, sTok))
	{
		if (sTok != "{")
			continue;
		std::string sClass, sModel, sOrigin, sAngles, sDamage, sFilterName, sTargetName, sTeamNum, sStartDisabled;
		while (NextToken(sEntities, uPos, sTok))
		{
			if (sTok == "}")
				break;
			const std::string sKey = sTok;
			std::string sVal;
			if (!NextToken(sEntities, uPos, sVal))
				break;
			if (sKey == "classname") sClass = sVal;
			else if (sKey == "model") sModel = sVal;
			else if (sKey == "origin") sOrigin = sVal;
			else if (sKey == "angles") sAngles = sVal;
			else if (sKey == "damage" || sKey == "Damage") sDamage = sVal;
			else if (sKey == "filtername") sFilterName = sVal;
			else if (sKey == "targetname") sTargetName = sVal;
			else if (sKey == "TeamNum" || sKey == "teamnum") sTeamNum = sVal;
			else if (sKey == "StartDisabled" || sKey == "startdisabled") sStartDisabled = sVal;
		}
		if (sClass.empty())
			continue;
		if (sClass == "filter_activator_tfteam")
		{
			mFilterTeam[sTargetName] = sTeamNum.empty() ? 0 : std::atoi(sTeamNum.c_str());
			continue;
		}
		if (sClass != "trigger_hurt")
			continue;
		if (!sStartDisabled.empty() && std::atoi(sStartDisabled.c_str()) != 0)
			continue;
		const float flDamage = sDamage.empty() ? 0.f : std::strtof(sDamage.c_str(), nullptr);
		if (!(flDamage > 0.f) || !std::isfinite(flDamage))
			continue;
		Vector vOrigin{};
		if (!sOrigin.empty())
			sscanf_s(sOrigin.c_str(), "%f %f %f", &vOrigin.x, &vOrigin.y, &vOrigin.z);
		Vector vAngles{};
		if (!sAngles.empty())
			sscanf_s(sAngles.c_str(), "%f %f %f", &vAngles.x, &vAngles.y, &vAngles.z);
		Vector vMins{}, vMaxs{};
		if (!fBoundsForModel(sModel, vOrigin, vAngles, vMins, vMaxs))
			continue;
		HurtRaw_t raw;
		raw.m_vMins = vMins; raw.m_vMaxs = vMaxs;
		raw.m_flDamage = flDamage;
		raw.m_sFilter = sFilterName;
		vHurts.push_back(std::move(raw));
	}
	for (const auto& raw : vHurts)
	{
		NavV2HazardBox_t box;
		box.m_vMins = raw.m_vMins - Vector(24.f, 24.f, 2.f);
		box.m_vMaxs = raw.m_vMaxs + Vector(24.f, 24.f, 2.f);
		box.m_flCost = raw.m_flDamage >= 75.f
			? std::numeric_limits<float>::infinity()
			: std::clamp(raw.m_flDamage * 30.f, 150.f, 2000.f);
		int iTeam = 0;
		if (!raw.m_sFilter.empty())
		{
			const auto it = mFilterTeam.find(raw.m_sFilter);
			if (it != mFilterTeam.end())
				iTeam = it->second;
		}
		box.m_iTeamMask = iTeam == 2 ? (1 << 2) : iTeam == 3 ? (1 << 3) : ((1 << 2) | (1 << 3));
		m_vStaticHazards.push_back(box);
	}
	UpdateHardHazardRevision();
}

void CNavEngineV2::UpdateHardHazardRevision()
{
	if (m_vStaticHazards.empty() && m_vDynamicHazards.empty() && m_vHardHazardCanonical.empty())
		return;
	static thread_local std::vector<NavV2HazardBox_t> vHard;
	vHard.clear();
	auto fAdd = [&](const std::vector<NavV2HazardBox_t>& list)
	{
		for (const auto& box : list)
		{
			if (std::isfinite(box.m_flCost))
				continue;
			if (!std::isfinite(box.m_vMins.x) || !std::isfinite(box.m_vMins.y) || !std::isfinite(box.m_vMins.z)
				|| !std::isfinite(box.m_vMaxs.x) || !std::isfinite(box.m_vMaxs.y) || !std::isfinite(box.m_vMaxs.z))
				continue;
			vHard.push_back(box);
		}
	};
	fAdd(m_vStaticHazards);
	fAdd(m_vDynamicHazards);
	std::sort(vHard.begin(), vHard.end(), [](const NavV2HazardBox_t& a, const NavV2HazardBox_t& b)
	{
		if (a.m_vMins.x != b.m_vMins.x) return a.m_vMins.x < b.m_vMins.x;
		if (a.m_vMins.y != b.m_vMins.y) return a.m_vMins.y < b.m_vMins.y;
		if (a.m_vMins.z != b.m_vMins.z) return a.m_vMins.z < b.m_vMins.z;
		if (a.m_vMaxs.x != b.m_vMaxs.x) return a.m_vMaxs.x < b.m_vMaxs.x;
		if (a.m_vMaxs.y != b.m_vMaxs.y) return a.m_vMaxs.y < b.m_vMaxs.y;
		if (a.m_vMaxs.z != b.m_vMaxs.z) return a.m_vMaxs.z < b.m_vMaxs.z;
		return a.m_iTeamMask < b.m_iTeamMask;
	});
	const bool bSame = vHard.size() == m_vHardHazardCanonical.size()
		&& std::equal(vHard.begin(), vHard.end(), m_vHardHazardCanonical.begin(), [](const NavV2HazardBox_t& a, const NavV2HazardBox_t& b)
		{
			return a.m_vMins.x == b.m_vMins.x && a.m_vMins.y == b.m_vMins.y && a.m_vMins.z == b.m_vMins.z
				&& a.m_vMaxs.x == b.m_vMaxs.x && a.m_vMaxs.y == b.m_vMaxs.y && a.m_vMaxs.z == b.m_vMaxs.z
				&& a.m_iTeamMask == b.m_iTeamMask;
		});
	if (bSame)
		return;
	m_vHardHazardCanonical = std::move(vHard);
	++m_uHardHazardRevision;
}

void CNavEngineV2::RefreshDynamicHazards()
{
	if (F::Hazards.GetHazardMap().empty())
	{
		if (m_vDynamicHazards.empty())
			return;
		m_vDynamicHazards.clear();
		m_pNodeHazardCosts.reset();
		++m_uHazardCostRevision;
		UpdateHardHazardRevision();
		return;
	}
	static thread_local std::unordered_map<CNavArea*, float> mCosts;
	F::Hazards.SnapshotCosts(mCosts);
	if (mCosts.empty())
	{
		if (m_vDynamicHazards.empty())
			return;
		m_vDynamicHazards.clear();
		m_pNodeHazardCosts.reset();
		++m_uHazardCostRevision;
		UpdateHardHazardRevision();
		return;
	}
	static thread_local std::vector<NavV2HazardBox_t> vNext;
	vNext.clear();
	vNext.reserve(mCosts.size());
	for (const auto& [pArea, flCost] : mCosts)
	{
		if (!pArea || !(flCost > 0.f))
			continue;
		const float flMinX = std::min(pArea->m_vNwCorner.x, pArea->m_vSeCorner.x);
		const float flMaxX = std::max(pArea->m_vNwCorner.x, pArea->m_vSeCorner.x);
		const float flMinY = std::min(pArea->m_vNwCorner.y, pArea->m_vSeCorner.y);
		const float flMaxY = std::max(pArea->m_vNwCorner.y, pArea->m_vSeCorner.y);
		if (!std::isfinite(flMinX) || !std::isfinite(flMaxX) || !std::isfinite(flMinY) || !std::isfinite(flMaxY))
			continue;
		if (!std::isfinite(pArea->m_flMinZ) || !std::isfinite(pArea->m_flMaxZ))
			continue;
		NavV2HazardBox_t box;
		box.m_vMins = { flMinX, flMinY, pArea->m_flMinZ };
		box.m_vMaxs = { flMaxX, flMaxY, pArea->m_flMaxZ };
		box.m_flCost = flCost;
		box.m_iTeamMask = 0;
		vNext.push_back(box);
	}
	const bool bSame = vNext.size() == m_vDynamicHazards.size()
		&& std::equal(vNext.begin(), vNext.end(), m_vDynamicHazards.begin(),
			[](const NavV2HazardBox_t& a, const NavV2HazardBox_t& b)
			{
				return a.m_vMins.x == b.m_vMins.x && a.m_vMins.y == b.m_vMins.y && a.m_vMins.z == b.m_vMins.z
					&& a.m_vMaxs.x == b.m_vMaxs.x && a.m_vMaxs.y == b.m_vMaxs.y && a.m_vMaxs.z == b.m_vMaxs.z
					&& a.m_flCost == b.m_flCost && a.m_iTeamMask == b.m_iTeamMask;
			});
	if (bSame)
		return;
	m_vDynamicHazards.swap(vNext);
	m_pNodeHazardCosts.reset();
	++m_uHazardCostRevision;
	UpdateHardHazardRevision();
}

void CNavEngineV2::BuildLegacyNavFile(CNavFile& out)
{
	out.m_vAreas.clear();
	out.m_vPlaces.clear();
	out.m_vLadders.clear();
	out.m_vTailData.clear();
	const bool bTemporaryBase = m_cutGraph && m_uNodeCount && m_offsets.size() != size_t(m_uNodeCount) + 1;
	if (m_uNodeCount && m_offsets.size() != size_t(m_uNodeCount) + 1)
		EnsureBaseRouting();
	if (!m_uNodeCount || m_vNodeTile.size() < m_uNodeCount || m_offsets.size() < m_uNodeCount + 1)
	{
		if (bTemporaryBase) ReleaseBaseRouting();
		return;
	}
	std::vector<uint32_t> nodeToArea(m_uNodeCount, kNavV2NoNode);
	std::vector<uint32_t> areaNodes;
	areaNodes.reserve(m_uNodeCount);
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		if (n < m_vNodeKeep.size() && !m_vNodeKeep[n])
			continue;
		const uint32_t ti = m_vNodeTile[n], triI = m_vNodeTri[n];
		if (ti >= m_vTiles.size() || triI >= m_vTiles[ti].m_vTris.size())
			continue;
		nodeToArea[n] = uint32_t(areaNodes.size());
		areaNodes.push_back(n);
	}
	if (areaNodes.empty())
	{
		if (bTemporaryBase) ReleaseBaseRouting();
		return;
	}
	out.m_vAreas.resize(areaNodes.size());
	for (uint32_t ai = 0; ai < areaNodes.size(); ++ai)
	{
		const uint32_t n = areaNodes[ai];
		const auto& t = m_vTiles[m_vNodeTile[n]].m_vTris[m_vNodeTri[n]];
		const Vector& A = t.m_vA;
		const Vector& B = t.m_vB;
		const Vector& C = t.m_vC;
		const Vector normal = (B - A).Cross(C - A);
		const float nz = normal.z;
		auto planeZ = [&](float x, float y) -> float
		{
			if (std::fabs(nz) > 1e-5f)
				return A.z - (normal.x * (x - A.x) + normal.y * (y - A.y)) / nz;
			return (A.z + B.z + C.z) / 3.f;
		};
		const float minX = std::min({ A.x, B.x, C.x }), maxX = std::max({ A.x, B.x, C.x });
		const float minY = std::min({ A.y, B.y, C.y }), maxY = std::max({ A.y, B.y, C.y });
		CNavArea& area = out.m_vAreas[ai];
		area.m_uId = ai + 1;
		area.m_iAttributeFlags = t.m_iArea == kNavV2AreaCrouch ? NAV_MESH_CROUCH : 0;
		area.m_iTFAttributeFlags = 0;
		area.m_vNwCorner = { minX, minY, planeZ(minX, minY) };
		area.m_vSeCorner = { maxX, maxY, planeZ(maxX, maxY) };
		area.m_flNeZ = planeZ(maxX, minY);
		area.m_flSwZ = planeZ(minX, maxY);
		area.m_vCenter = (A + B + C) / 3.f;
		area.m_vCenter.z = planeZ(area.m_vCenter.x, area.m_vCenter.y);
		area.m_flMinZ = std::min({ A.z, B.z, C.z, area.m_vNwCorner.z, area.m_vSeCorner.z, area.m_flNeZ, area.m_flSwZ });
		area.m_flMaxZ = std::max({ A.z, B.z, C.z, area.m_vNwCorner.z, area.m_vSeCorner.z, area.m_flNeZ, area.m_flSwZ });
		area.m_flInvDxCorners = maxX - minX > 0.01f ? 1.f / (maxX - minX) : 0.f;
		area.m_flInvDyCorners = maxY - minY > 0.01f ? 1.f / (maxY - minY) : 0.f;
	}
	auto fNear = [&](const Vector& p, float flRadiusXY, float flRadiusZ) -> std::vector<uint32_t>
	{
		std::vector<uint32_t> outAreas;
		const float r2 = flRadiusXY * flRadiusXY;
		for (uint32_t ai = 0; ai < out.m_vAreas.size(); ++ai)
		{
			const auto& c = out.m_vAreas[ai].m_vCenter;
			const float dx = c.x - p.x, dy = c.y - p.y, dz = std::fabs(c.z - p.z);
			if (dx * dx + dy * dy <= r2 && dz <= flRadiusZ)
				outAreas.push_back(ai);
		}
		return outAreas;
	};
	auto fNearest = [&](const Vector& p, float flMaxDist) -> int
	{
		int iBest = -1;
		float flBest = flMaxDist * flMaxDist;
		for (uint32_t ai = 0; ai < out.m_vAreas.size(); ++ai)
		{
			const float flD = (out.m_vAreas[ai].m_vCenter - p).LengthSqr();
			if (flD < flBest) { flBest = flD; iBest = int(ai); }
		}
		return iBest;
	};
	for (const auto& sp : m_vTeamSpawns)
	{
		const uint32_t uFlag = sp.m_iValue == TF_TEAM_RED ? TF_NAV_SPAWN_ROOM_RED : sp.m_iValue == TF_TEAM_BLUE ? TF_NAV_SPAWN_ROOM_BLUE : TF_NAV_SPAWN_ROOM_ANY;
		for (uint32_t ai : fNear(sp.m_vPos, 360.f, 220.f))
			out.m_vAreas[ai].m_iTFAttributeFlags |= uFlag;
	}
	for (const auto& cp : m_vControlPoints)
		for (uint32_t ai : fNear(cp.m_vPos, 280.f, 180.f))
			out.m_vAreas[ai].m_iTFAttributeFlags |= TF_NAV_CONTROL_POINT;
	for (const auto& hp : m_vHealthPoints)
		if (const int ai = fNearest(hp.m_vPos, 256.f); ai >= 0)
			out.m_vAreas[size_t(ai)].m_iTFAttributeFlags |= TF_NAV_HAS_HEALTH;
	for (const auto& ap : m_vAmmoPoints)
		if (const int ai = fNearest(ap.m_vPos, 256.f); ai >= 0)
			out.m_vAreas[size_t(ai)].m_iTFAttributeFlags |= TF_NAV_HAS_AMMO;

	// Count outgoing arcs first so each area's connection vector is allocated
	// once at exact capacity instead of repeatedly growing during finalize.
	std::vector<uint32_t> vConnCount(out.m_vAreas.size(), 0);
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		const uint32_t uFrom = nodeToArea[n];
		if (uFrom == kNavV2NoNode)
			continue;
		for (uint32_t i = m_offsets[n]; i < m_offsets[n + 1]; ++i)
		{
			const auto& arc = m_arcs[i];
			if (arc.to >= m_uNodeCount)
				continue;
			const uint32_t uTo = nodeToArea[arc.to];
			if (uTo != kNavV2NoNode && uTo != uFrom)
				++vConnCount[uFrom];
		}
	}
	for (uint32_t ai = 0; ai < out.m_vAreas.size(); ++ai)
		if (vConnCount[ai])
			out.m_vAreas[ai].m_vConnections.reserve(vConnCount[ai]);

	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		const uint32_t uFrom = nodeToArea[n];
		if (uFrom == kNavV2NoNode)
			continue;
		CNavArea& from = out.m_vAreas[uFrom];
		for (uint32_t i = m_offsets[n]; i < m_offsets[n + 1]; ++i)
		{
			const auto& arc = m_arcs[i];
			if (arc.to >= m_uNodeCount)
				continue;
			const uint32_t uTo = nodeToArea[arc.to];
			if (uTo == kNavV2NoNode || uTo == uFrom)
				continue;
			CNavArea& to = out.m_vAreas[uTo];
			bool bDuplicate = false;
			for (const auto& existing : from.m_vConnections)
				if (existing.m_pArea == &to)
				{
					bDuplicate = true;
					break;
				}
			if (bDuplicate)
				continue;
			NavConnect_t conn{};
			conn.m_uId = to.m_uId;
			conn.m_pArea = &to;
			const Vector d = to.m_vCenter - from.m_vCenter;
			conn.m_iDir = static_cast<unsigned char>(std::fabs(d.x) > std::fabs(d.y) ? (d.x > 0.f ? 1 : 3) : (d.y > 0.f ? 2 : 0));
			from.m_vConnections.push_back(conn);
		}
	}
	out.m_sMapName = m_sMapName;
	out.m_bHasUnnamedAreas = false;
	out.m_bAnalyzed = true;
	out.m_bOK = true;
	out.RebuildSpatialIndex();
	if (bTemporaryBase) ReleaseBaseRouting();
}

void CNavEngineV2::CollectLiveAnchors()
{
	if (!I::ClientEntityList)
		return;
	const int iMax = std::min(I::ClientEntityList->GetHighestEntityIndex(), 4096);
	for (int i = 1; i <= iMax; ++i)
	{
		IClientEntity* pEnt = I::ClientEntityList->GetClientEntity(i);
		if (!pEnt || pEnt->IsDormant())
			continue;
		CBaseEntity* pBase = reinterpret_cast<CBaseEntity*>(pEnt);
		if (!pBase)
			continue;
		const auto eClass = pBase->GetClassID();
		if (eClass == ETFClassID::CTFPlayer)
		{
			CTFPlayer* pPlayer = reinterpret_cast<CTFPlayer*>(pBase);
			if (pPlayer->IsAlive() && (pPlayer->m_fFlags() & FL_ONGROUND))
				m_vAnchors.push_back({ pPlayer->GetAbsOrigin(), 1 });
		}
		else if (eClass == ETFClassID::CCaptureFlag || eClass == ETFClassID::CCaptureZone)
		{
			m_vAnchors.push_back({ pBase->GetAbsOrigin(), 3 });
		}
		else if (eClass == ETFClassID::CObjectSentrygun || eClass == ETFClassID::CObjectDispenser
			|| eClass == ETFClassID::CObjectTeleporter)
		{
			m_vAnchors.push_back({ pBase->GetAbsOrigin(), 1 });
		}
	}
}

void CNavEngineV2::CollectAnchors(const std::string& sEntities, bool bIncludeLive)
{
	m_vAnchors.clear();
	m_vSpawns.clear();
	m_vTeamSpawns.clear();
	m_vControlPoints.clear();
	m_vHealthPoints.clear();
	m_vAmmoPoints.clear();
	m_vPanes.clear();
	m_vMoveLinearModels.clear();
	if (!sEntities.empty())
		ParseEntityAnchors(sEntities);
	ParseMapEvents(sEntities);
	g_vStaticDynamicProps.clear();
	if (!sEntities.empty())
	{
		for (const auto& info : NavV2Geo::ParseStaticDynamicProps(sEntities.c_str()))
			g_vStaticDynamicProps.push_back({ info.m_sModel, info.m_vOrigin });
	}
	if (bIncludeLive)
		CollectLiveAnchors();
	// Deduplicate identical coordinates (keep max weight).
	std::sort(m_vAnchors.begin(), m_vAnchors.end(), [](const NavV2Anchor_t& a, const NavV2Anchor_t& b)
	{
		if (a.m_vPos.x != b.m_vPos.x) return a.m_vPos.x < b.m_vPos.x;
		if (a.m_vPos.y != b.m_vPos.y) return a.m_vPos.y < b.m_vPos.y;
		return a.m_vPos.z < b.m_vPos.z;
	});
	std::vector<NavV2Anchor_t> vOut;
	vOut.reserve(m_vAnchors.size());
	for (const auto& a : m_vAnchors)
	{
		if (!vOut.empty() && std::fabs(vOut.back().m_vPos.x - a.m_vPos.x) < 0.5f
			&& std::fabs(vOut.back().m_vPos.y - a.m_vPos.y) < 0.5f
			&& std::fabs(vOut.back().m_vPos.z - a.m_vPos.z) < 0.5f)
		{
			vOut.back().m_iWeight = std::max(vOut.back().m_iWeight, a.m_iWeight);
			continue;
		}
		vOut.push_back(a);
	}
	m_vAnchors.swap(vOut);
	// Drop bogus (0,0,0) origins from brush entities / dormant live objects.
	std::erase_if(m_vAnchors, [](const NavV2Anchor_t& a)
	{
		return std::fabs(a.m_vPos.x) < 1.f && std::fabs(a.m_vPos.y) < 1.f && std::fabs(a.m_vPos.z) < 1.f;
	});
	try
	{
		std::ofstream f = OpenNavDiagFile("navv2_anchors.txt", false);
		if (f)
		{
			for (const auto& a : m_vAnchors)
				f << std::format("{:.1f} {:.1f} {:.1f} {}\n", a.m_vPos.x, a.m_vPos.y, a.m_vPos.z, a.m_iWeight);
		}
	}
	catch (...) {}
}

// -----------------------------------------------------------------------------
// Map start / cache
// -----------------------------------------------------------------------------
void CNavEngineV2::BeginMapLoad()
{
	std::string sEntities;
	{
		std::lock_guard<std::mutex> lock(m_tPendingMutex);
		if (m_bHasPendingEntities && (StemOf(m_sPendingMap) == m_sMapStem || m_sPendingMap.empty()))
		{
			sEntities = m_sPendingEntities;
			m_bHasPendingEntities = false;
		}
	}
	if (sEntities.empty() && I::EngineClient)
	{
		if (const char* szLive = I::EngineClient->GetMapEntitiesString(); szLive && *szLive)
			sEntities = szLive;
	}
	CollectAnchors(sEntities, true);
	ParseHazards(sEntities, m_sMapName);
	m_vDynamicHazards.clear();
	m_pNodeHazardCosts.reset();
	++m_uHazardCostRevision;
	// Never reuse a bake made without the same inline collision geometry.
	m_uParamsHash = ComputeParamsHash(m_flStepHeight);
	for (const auto& [lo, hi] : m_vPanes)
		for (int axis = 0; axis < 3; ++axis)
		{
			m_uParamsHash = HashCombine(m_uParamsHash, uint64_t(std::llround(lo[axis] * 32.f)));
			m_uParamsHash = HashCombine(m_uParamsHash, uint64_t(std::llround(hi[axis] * 32.f)));
		}

	const auto tStart = std::chrono::steady_clock::now();
	if (TryLoadCache())
	{
		const auto tAfterLoad = std::chrono::steady_clock::now();
		m_flCacheMs = std::chrono::duration<double, std::milli>(tAfterLoad - tStart).count();
		m_bCacheHit = true;
		FinalizeTiles(false);
		m_ePhase = EPhase::Ready;
		SDK::Output("NavEngineV2", std::format("cache hit: map={} tiles={} tris={} nodes={} links={} load={:.2f}ms finalize={:.2f}ms",
			m_sMapStem, m_vTiles.size(), m_uNodeCount, m_uNodeCount, m_vLinks.size(), m_flCacheMs, m_flFinalizeMs).c_str(),
			{ 120, 200, 255 }, OUTPUT_CONSOLE | OUTPUT_DEBUG);
		WriteDiag("cache_ready");
		return;
	}

	if (StartBakeFromGeometry())
	{
		m_ePhase = EPhase::Baking;
		SDK::Output("NavEngineV2", std::format("Recast bake started: map={} tiles={} ({}) inputTris={} walkable={} geo={:.1f}ms",
			m_sMapStem, m_iTileCountX * m_iTileCountY, std::format("{}x{}", m_iTileCountX, m_iTileCountY),
			m_iGeoInputTris, m_iWalkableInputTris, m_flGeoMs).c_str(),
			{ 120, 200, 255 }, OUTPUT_CONSOLE | OUTPUT_DEBUG);
		WriteDiag("bake_start");
	}
}

bool CNavEngineV2::TryLoadCache()
{
	if (m_sCachePath.empty())
		return false;
	std::error_code ec;
	if (!std::filesystem::is_regular_file(m_sCachePath, ec))
		return false;
	std::ifstream f(m_sCachePath, std::ios::binary);
	if (!f)
		return false;
	CacheHeader_t hdr = {};
	f.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
	if (!f || std::memcmp(hdr.m_szMagic, "NAVV2CA1", 8) != 0 || hdr.m_uVersion != kCacheVersion
		|| hdr.m_uHeaderSize != sizeof(CacheHeader_t))
		return false;
	if (hdr.m_uParamsHash != m_uParamsHash || hdr.m_uBspKey != m_uBspKey)
		return false;
	if (hdr.m_uTileCount > 8192 || hdr.m_uLinkCount > 200000 || hdr.m_uNodeCount > 4000000)
		return false;
	std::vector<NavV2Tile_t> vTiles;
	vTiles.reserve(hdr.m_uTileCount);
	uint64_t uSumNodes = 0;
	for (uint32_t ti = 0; ti < hdr.m_uTileCount; ++ti)
	{
		int32_t tx = 0, ty = 0;
		uint32_t uTris = 0;
		f.read(reinterpret_cast<char*>(&tx), sizeof(tx));
		f.read(reinterpret_cast<char*>(&ty), sizeof(ty));
		f.read(reinterpret_cast<char*>(&uTris), sizeof(uTris));
		if (!f || uTris > 100000)
			return false;
		NavV2Tile_t tile;
		tile.m_iTx = tx;
		tile.m_iTy = ty;
		tile.m_vTris.resize(uTris);
		for (uint32_t i = 0; i < uTris; ++i)
		{
			float a[9];
			uint8_t area = kNavV2AreaStand;
			f.read(reinterpret_cast<char*>(a), sizeof(a));
			f.read(reinterpret_cast<char*>(&area), sizeof(area));
			if (!f)
				return false;
			NavV2Tri_t& tr = tile.m_vTris[i];
			tr.m_vA = { a[0], a[1], a[2] };
			tr.m_vB = { a[3], a[4], a[5] };
			tr.m_vC = { a[6], a[7], a[8] };
			tr.m_iArea = area;
		}
		uSumNodes += uTris;
		vTiles.push_back(std::move(tile));
	}
	if (uSumNodes != hdr.m_uNodeCount)
		return false;
	m_iMinTx = hdr.m_iMinTx;
	m_iMinTy = hdr.m_iMinTy;
	m_iTileCountX = hdr.m_iCountX;
	m_iTileCountY = hdr.m_iCountY;
	m_flGridMinX = float(m_iMinTx) * kTileWorld;
	m_flGridMinY = float(m_iMinTy) * kTileWorld;
	std::vector<NavV2Link_t> vLinks;
	vLinks.reserve(hdr.m_uLinkCount);
	for (uint32_t i = 0; i < hdr.m_uLinkCount; ++i)
	{
		NavV2Link_t l;
		uint32_t type = 0;
		float a[3], b[3];
		f.read(reinterpret_cast<char*>(&l.m_uFrom), sizeof(l.m_uFrom));
		f.read(reinterpret_cast<char*>(&l.m_uTo), sizeof(l.m_uTo));
		f.read(reinterpret_cast<char*>(&type), sizeof(type));
		f.read(reinterpret_cast<char*>(a), sizeof(a));
		f.read(reinterpret_cast<char*>(b), sizeof(b));
		if (!f || l.m_uFrom >= uSumNodes || l.m_uTo >= uSumNodes)
			return false;
		if (type != kNavV2LinkJump && type != kNavV2LinkDrop && type != kNavV2LinkDuckJump) return false;
		l.m_iType = uint8_t(type);
		l.m_vFrom = { a[0], a[1], a[2] };
		l.m_vTo = { b[0], b[1], b[2] };
		vLinks.push_back(l);
	}
	for (auto& l : vLinks)
	{
		float span[6];
		if (!f.read(reinterpret_cast<char*>(span), sizeof(span))) return false;
		for (float x : span) if (!std::isfinite(x)) return false;
		l.fromHalf = {span[0],span[1],span[2]};
		l.toHalf = {span[3],span[4],span[5]};
	}
	if (!f)
		return false;
	m_vTiles.swap(vTiles);
	m_vLinks.swap(vLinks);
	return true;
}

bool CNavEngineV2::SaveCache() const
{
	if (m_sCachePath.empty() || m_vTiles.empty())
		return false;
	std::error_code ec;
	const std::filesystem::path tPath(m_sCachePath);
	std::filesystem::create_directories(tPath.parent_path(), ec);
	if (ec)
		return false;
	std::ofstream f(m_sCachePath, std::ios::binary | std::ios::trunc);
	if (!f)
		return false;
	CacheHeader_t hdr = {};
	std::memcpy(hdr.m_szMagic, "NAVV2CA1", 8);
	hdr.m_uVersion = kCacheVersion;
	hdr.m_uHeaderSize = sizeof(CacheHeader_t);
	hdr.m_uBspKey = m_uBspKey;
	hdr.m_uParamsHash = m_uParamsHash;
	hdr.m_iMinTx = m_iMinTx;
	hdr.m_iMinTy = m_iMinTy;
	hdr.m_iCountX = m_iTileCountX;
	hdr.m_iCountY = m_iTileCountY;
	hdr.m_uTileCount = uint32_t(m_vTiles.size());
	hdr.m_uLinkCount = uint32_t(m_vLinks.size());
	hdr.m_uNodeCount = m_uNodeCount;
	f.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
	for (const auto& tile : m_vTiles)
	{
		const int32_t tx = tile.m_iTx, ty = tile.m_iTy;
		const uint32_t uTris = uint32_t(tile.m_vTris.size());
		f.write(reinterpret_cast<const char*>(&tx), sizeof(tx));
		f.write(reinterpret_cast<const char*>(&ty), sizeof(ty));
		f.write(reinterpret_cast<const char*>(&uTris), sizeof(uTris));
		for (const auto& tr : tile.m_vTris)
		{
			float a[9] = { tr.m_vA.x, tr.m_vA.y, tr.m_vA.z, tr.m_vB.x, tr.m_vB.y, tr.m_vB.z, tr.m_vC.x, tr.m_vC.y, tr.m_vC.z };
			f.write(reinterpret_cast<const char*>(a), sizeof(a));
			f.write(reinterpret_cast<const char*>(&tr.m_iArea), sizeof(tr.m_iArea));
		}
	}
	for (const auto& l : m_vLinks)
	{
		const uint32_t uType = l.m_iType;
		const float a[3] = { l.m_vFrom.x, l.m_vFrom.y, l.m_vFrom.z };
		const float b[3] = { l.m_vTo.x, l.m_vTo.y, l.m_vTo.z };
		f.write(reinterpret_cast<const char*>(&l.m_uFrom), sizeof(l.m_uFrom));
		f.write(reinterpret_cast<const char*>(&l.m_uTo), sizeof(l.m_uTo));
		f.write(reinterpret_cast<const char*>(&uType), sizeof(uType));
		f.write(reinterpret_cast<const char*>(a), sizeof(a));
		f.write(reinterpret_cast<const char*>(b), sizeof(b));
	}
	for (const auto& l : m_vLinks)
	{
		const float span[] = {l.fromHalf.x,l.fromHalf.y,l.fromHalf.z,l.toHalf.x,l.toHalf.y,l.toHalf.z};
		f.write(reinterpret_cast<const char*>(span), sizeof(span));
	}
	return bool(f);
}

// -----------------------------------------------------------------------------
// Worker-pool Recast bake
// -----------------------------------------------------------------------------
void CNavEngineV2::BakeWorker(std::shared_ptr<BakeContext> pCtx)
{
	const size_t uTotal = pCtx->m_vTileTx.size();
	while (!pCtx->m_bCancel.load(std::memory_order_acquire))
	{
		const size_t uIndex = pCtx->m_uNext.fetch_add(1, std::memory_order_acq_rel);
		if (uIndex >= uTotal)
			break;
		int iInputTris = 0;
		BakeOneTile(*pCtx, uIndex, pCtx->m_vTileTris[uIndex], iInputTris);
		pCtx->m_vTileInputCounts[uIndex] = iInputTris;
		pCtx->m_uCompleted.fetch_add(1, std::memory_order_release);
	}
}

void CNavEngineV2::BakeOneTile(const BakeContext& tCtx, size_t uIndex, std::vector<NavV2Tri_t>& vOutTris, int& iInputTris)
{
	vOutTris.clear();
	iInputTris = 0;
	const auto& vInput = tCtx.m_vTileInputs[uIndex];
	const size_t uCount = vInput.size();
	if (uCount == 0)
		return;

	std::vector<float> vVerts;
	vVerts.reserve(uCount * 9);
	std::vector<int> vIdx;
	vIdx.reserve(uCount * 3);
	std::vector<unsigned char> vAreas;
	vAreas.reserve(uCount);
	const int iTx = tCtx.m_vTileTx[uIndex];
	const int iTy = tCtx.m_vTileTy[uIndex];
	const float flPad = float(kBorder) * kCellSize;
	const float flCoreMinX = float(iTx) * kTileWorld;
	const float flCoreMinY = float(iTy) * kTileWorld;
	for (int gi : vInput)
	{
		float vTri[9];
		std::memcpy(vTri, &tCtx.m_vRecastVerts[size_t(gi) * 9], sizeof(vTri));
		NavV2NudgeGridAlignedVerticalTri(vTri, kCellSize, flCoreMinX - flPad, flCoreMinY - flPad);
		const int iBase = int(vVerts.size() / 3);
		vVerts.insert(vVerts.end(), vTri, vTri + 9);
		vIdx.push_back(iBase);
		vIdx.push_back(iBase + 1);
		vIdx.push_back(iBase + 2);
		vAreas.push_back(tCtx.m_vRecastAreas[size_t(gi)]);
	}
	iInputTris = int(uCount);
	rcConfig cfg = {};
	cfg.cs = kCellSize;
	cfg.ch = kCellHeight;
	cfg.tileSize = kTileVoxels;
	cfg.borderSize = kBorder;
	cfg.width = kField;
	cfg.height = kField;
	cfg.bmin[0] = flCoreMinX - flPad;
	cfg.bmin[1] = tCtx.m_flYMin;
	cfg.bmin[2] = flCoreMinY - flPad;
	cfg.bmax[0] = cfg.bmin[0] + float(cfg.width) * cfg.cs;
	cfg.bmax[1] = tCtx.m_flYMax;
	cfg.bmax[2] = cfg.bmin[2] + float(cfg.height) * cfg.cs;
	cfg.walkableSlopeAngle = kWalkableSlope;
	cfg.walkableHeight = kWalkHeight;
	cfg.walkableClimb = tCtx.walkClimb;
	cfg.walkableRadius = kWalkRadius;
	cfg.maxEdgeLen = kMaxEdgeLen;
	cfg.maxSimplificationError = kMaxSimplificationError;
	cfg.minRegionArea = kMinRegionArea;
	cfg.mergeRegionArea = kMergeRegionArea;
	cfg.maxVertsPerPoly = kMaxVertsPerPoly;
	cfg.detailSampleDist = kDetailSampleDist;
	cfg.detailSampleMaxError = kDetailSampleMaxError;

	rcContext ctx(false);
	rcHeightfield* pHF = rcAllocHeightfield();
	if (!pHF)
		return;
	if (!rcCreateHeightfield(&ctx, *pHF, cfg.width, cfg.height, cfg.bmin, cfg.bmax, cfg.cs, cfg.ch))
	{
		rcFreeHeightField(pHF);
		return;
	}
	// Rasterize walkable surfaces before unwalkable ones. An unwalkable triangle
	// that raises the merged span top within the 1-cell merge threshold of a
	// walkable floor preserves RC_NULL_AREA in addSpan, so thin obstacles/steep
	// faces cannot be promoted to walkable area ids; floor-height brush seams
	// whose top does not rise above the floor still merge normally.
	std::vector<int> vOrder(uCount);
	for (size_t i = 0; i < uCount; ++i)
		vOrder[i] = int(i);
	std::stable_partition(vOrder.begin(), vOrder.end(), [&](int i)
	{
		return vAreas[size_t(i)] != RC_NULL_AREA;
	});
	std::vector<int> vSortedIdx;
	vSortedIdx.reserve(vIdx.size());
	std::vector<unsigned char> vSortedAreas;
	vSortedAreas.reserve(uCount);
	for (int i : vOrder)
	{
		const size_t uI = size_t(i);
		vSortedIdx.push_back(vIdx[uI * 3 + 0]);
		vSortedIdx.push_back(vIdx[uI * 3 + 1]);
		vSortedIdx.push_back(vIdx[uI * 3 + 2]);
		vSortedAreas.push_back(vAreas[uI]);
	}
	if (!rcRasterizeTriangles(&ctx, vVerts.data(), int(vVerts.size() / 3), vSortedIdx.data(), vSortedAreas.data(), int(uCount), *pHF, 1))
	{
		rcFreeHeightField(pHF);
		return;
	}
	// Fill solid convex brush interiors after the triangle shells so buried
	// floors cannot be promoted onto steep brush tops.
	for (int iBrush : tCtx.m_vTileBrushes[uIndex])
		NavV2FillBrushSpans(ctx, *pHF, tCtx.m_vBrushes[size_t(iBrush)]);
	// No rcFilterLowHangingWalkableObstacles: its walkableClimb promotion would
	// turn steep (RC_NULL_AREA) pipe-wall spans back into walkable floor.
	// No rcFilterLedgeSpans: it strips an extra cell from narrow open-sided ramps.
	// Open drop-offs are kept; NavV2ErodeWalls handles wall clearance below.
	rcFilterWalkableLowHeightSpans(&ctx, cfg.walkableHeight, *pHF);

	rcCompactHeightfield* pCHF = rcAllocCompactHeightfield();
	if (!pCHF)
	{
		rcFreeHeightField(pHF);
		return;
	}
	if (!rcBuildCompactHeightfield(&ctx, cfg.walkableHeight, cfg.walkableClimb, *pHF, *pCHF))
	{
		rcFreeHeightField(pHF);
		rcFreeCompactHeightfield(pCHF);
		return;
	}
	// Strip spans whose floor is inside solid geometry or whose standing space
	// pokes into BSP void (top faces of ceiling slabs, 3D-skybox/out-of-bounds
	// roofs, inside-wall surfaces). PointOutsideWorld is a read-only BSP walk.
	if (I::EngineTrace)
	{
		for (int iz = 0; iz < pCHF->height; ++iz)
		{
			for (int ix = 0; ix < pCHF->width; ++ix)
			{
				const rcCompactCell& cell = pCHF->cells[ix + iz * pCHF->width];
				const float wx = pCHF->bmin[0] + (float(ix) + 0.5f) * pCHF->cs;
				const float wy = pCHF->bmin[2] + (float(iz) + 0.5f) * pCHF->cs; // Source Y
				for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
				{
					if (pCHF->areas[i] == RC_NULL_AREA)
						continue;
					const float wz = pCHF->bmin[1] + float(pCHF->spans[i].y) * pCHF->ch; // Source Z
					if (I::EngineTrace->PointOutsideWorld(Vector(wx, wy, wz + 16.f))
						|| I::EngineTrace->PointOutsideWorld(Vector(wx, wy, wz + 56.f)))
					{
						pCHF->areas[i] = RC_NULL_AREA;
						++tCtx.m_uVoidStripped;
					}
				}
			}
		}
	}

	// Tag standing vs crouch-only clearance and mark sloped/stair spans with a
	// distinct area id so Recast's area-edge tessellation never merges a flat floor
	// and a stair/ramp into one warped polygon (keeps stair foot/lip edges crisp).
	for (int iz = 0; iz < pCHF->height; ++iz)
	{
		for (int ix = 0; ix < pCHF->width; ++ix)
		{
			const rcCompactCell& cell = pCHF->cells[ix + iz * pCHF->width];
			for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
			{
				if (pCHF->areas[i] == RC_NULL_AREA)
					continue;
				const bool bInputSlope = pCHF->areas[i] == kRawAreaSlope;
				const rcCompactSpan& span = pCHF->spans[i];
				pCHF->areas[i] = span.h < kStandClearanceCells ? kNavV2AreaCrouch
					: (bInputSlope ? kNavV2AreaSlope : kNavV2AreaStand);
			}
		}
	}

	if (!tCtx.m_sStageDir.empty())
		NavStage::WriteSpans(NavStage::TileFile(tCtx.m_sStageDir, "preclip", iTx, iTy), *pCHF);
	NavV2ErodeWalls(*pCHF, *pHF, cfg.walkableRadius);
	NavV2ErodeCeilings(*pCHF, *pHF, cfg.walkableRadius);
	if (!tCtx.m_sStageDir.empty())
		NavStage::WriteSpans(NavStage::TileFile(tCtx.m_sStageDir, "postclip", iTx, iTy), *pCHF);

	rcFreeHeightField(pHF);
	pHF = nullptr;
	rcBuildDistanceField(&ctx, *pCHF);
	if (!rcBuildRegions(&ctx, *pCHF, cfg.borderSize, cfg.minRegionArea, cfg.mergeRegionArea))
	{
		rcFreeCompactHeightfield(pCHF);
		return;
	}

	rcContourSet* pCSet = rcAllocContourSet();
	if (!pCSet)
	{
		rcFreeCompactHeightfield(pCHF);
		return;
	}
	if (!rcBuildContours(&ctx, *pCHF, cfg.maxSimplificationError, cfg.maxEdgeLen, *pCSet,
		RC_CONTOUR_TESS_WALL_EDGES | RC_CONTOUR_TESS_AREA_EDGES))
	{
		rcFreeCompactHeightfield(pCHF);
		rcFreeContourSet(pCSet);
		return;
	}

	rcPolyMesh* pMesh = rcAllocPolyMesh();
	if (!pMesh)
	{
		rcFreeCompactHeightfield(pCHF);
		rcFreeContourSet(pCSet);
		return;
	}
	if (!rcBuildPolyMesh(&ctx, *pCSet, cfg.maxVertsPerPoly, *pMesh))
	{
		rcFreeCompactHeightfield(pCHF);
		rcFreeContourSet(pCSet);
		rcFreePolyMesh(pMesh);
		return;
	}

	rcPolyMeshDetail* pDetail = rcAllocPolyMeshDetail();
	if (!pDetail)
	{
		rcFreeCompactHeightfield(pCHF);
		rcFreeContourSet(pCSet);
		rcFreePolyMesh(pMesh);
		return;
	}
	if (!rcBuildPolyMeshDetail(&ctx, *pMesh, *pCHF, cfg.detailSampleDist, cfg.detailSampleMaxError, *pDetail))
	{
		rcFreeCompactHeightfield(pCHF);
		rcFreeContourSet(pCSet);
		rcFreePolyMesh(pMesh);
		rcFreePolyMeshDetail(pDetail);
		return;
	}

	vOutTris.reserve(size_t(pDetail->ntris));
	for (int pi = 0; pi < pMesh->npolys; ++pi)
	{
		unsigned char area = pMesh->areas[pi];
		if (area == RC_NULL_AREA)
			continue;
		if (area != kNavV2AreaStand && area != kNavV2AreaCrouch && area != kNavV2AreaSlope)
			area = kNavV2AreaStand;
		const unsigned int uVertBase = pDetail->meshes[pi * 4 + 0];
		const unsigned int uTriStart = pDetail->meshes[pi * 4 + 2];
		const unsigned int uTriCount = pDetail->meshes[pi * 4 + 3];
		for (unsigned int t = 0; t < uTriCount; ++t)
		{
			const unsigned int uT = (uTriStart + t) * 4;
			const unsigned int ia = uVertBase + pDetail->tris[uT + 0];
			const unsigned int ib = uVertBase + pDetail->tris[uT + 1];
			const unsigned int ic = uVertBase + pDetail->tris[uT + 2];
			const float* pa = &pDetail->verts[ia * 3];
			const float* pb = &pDetail->verts[ib * 3];
			const float* pc = &pDetail->verts[ic * 3];
			NavV2Tri_t tr;
			// Recast world (x, y_up, z_srcY) -> Source (x, y=z, z=y_up).
			tr.m_vA = { pa[0], pa[2], pa[1] };
			tr.m_vB = { pb[0], pb[2], pb[1] };
			tr.m_vC = { pc[0], pc[2], pc[1] };
			tr.m_iArea = area;
			if (TriAreaXY(tr) < 0.05f)
				continue;
			const Vector normal = (tr.m_vB - tr.m_vA).Cross(tr.m_vC - tr.m_vA);
			(void)normal;
			vOutTris.push_back(tr);
		}
	}

	rcFreeCompactHeightfield(pCHF);
	rcFreeContourSet(pCSet);
	rcFreePolyMesh(pMesh);
	rcFreePolyMeshDetail(pDetail);
}

bool CNavEngineV2::StartBakeFromGeometry()
{
	if (!m_bMapBoundsValid)
	{
		m_vMapMins = { m_vLastOrigin.x - 4096.f, m_vLastOrigin.y - 4096.f, m_vLastOrigin.z - 1024.f };
		m_vMapMaxs = { m_vLastOrigin.x + 4096.f, m_vLastOrigin.y + 4096.f, m_vLastOrigin.z + 1024.f };
		m_bMapBoundsValid = true;
	}
	m_bGeoExtracted = true;

	NavV2Geo::Mesh_t tGeo;
	NavV2Geo::Stats_t tStats;
	const auto tGeoStart = std::chrono::steady_clock::now();
	NavV2Geo::Extract(m_vMapMins, m_vMapMaxs, tGeo, tStats);
	// Accepted static entity brushes are appended after world brushes by Extract.
	// Reuse their exact bounds; fallback panes are appended only afterward below.
	std::vector<Pane_t> vStaticSolids;
	const size_t uEntityBrushCount = size_t(std::max(tStats.m_iEntityBrushes, 0));
	if (uEntityBrushCount <= tGeo.m_vBrushes.size())
	{
		for (size_t i = tGeo.m_vBrushes.size() - uEntityBrushCount; i < tGeo.m_vBrushes.size(); ++i)
			vStaticSolids.push_back({ tGeo.m_vBrushes[i].m_vMins, tGeo.m_vBrushes[i].m_vMaxs });
	}
	// Bake stationary unnamed prop_dynamic collision meshes. Maps use them for
	// large concave fixtures (rocket silos, machinery interiors) whose walkable
	// floors are not in the BSP world mesh; their entity AABBs must also not be
	// treated as solid cuts later.
	{
		std::vector<NavV2StaticDynamicProp_t> vBaked;
		try
		{
			if (I::ModelLoader && I::ModelInfoClient && I::PhysicsCollision)
			{
				const auto infos = NavV2Geo::ParseStaticDynamicProps(I::EngineClient ? I::EngineClient->GetMapEntitiesString() : nullptr);
				for (const auto& info : g_vStaticDynamicProps)
				{
					const model_t* pModel = I::ModelLoader->FindModel(info.m_sModel.c_str());
					vcollide_t* pVC = pModel ? I::ModelInfoClient->GetVCollide(pModel) : nullptr;
					if (!pModel)
						continue;
					if (!pVC || !pVC->solids || pVC->solidCount <= 0)
						continue;
					matrix3x4 mat{};
					QAngle ang{};
					for (const auto& cand : infos)
						if (cand.m_sModel == info.m_sModel && cand.m_vOrigin.DistToSqr(info.m_vOrigin) < 1.f)
							ang = cand.m_vAngles;
					Math::AngleMatrix(ang, mat, true);
					mat[0][3] = info.m_vOrigin.x; mat[1][3] = info.m_vOrigin.y; mat[2][3] = info.m_vOrigin.z;
					bool bAdded = false;
					for (unsigned short sidx = 0; sidx < pVC->solidCount; ++sidx)
					{
						CPhysCollide* pSolid = pVC->solids[sidx];
						if (!pSolid)
							continue;
						Vec3* pVerts = nullptr;
						const int iVerts = I::PhysicsCollision->CreateDebugMesh(pSolid, &pVerts);
						if (iVerts <= 0 || !pVerts)
							continue;
						bAdded = true;
						for (int v = 0; v + 2 < iVerts; v += 3)
						{
							const Vector a = NavV2Geo::TransformPoint(mat, pVerts[v]);
							const Vector b = NavV2Geo::TransformPoint(mat, pVerts[v + 1]);
							const Vector c = NavV2Geo::TransformPoint(mat, pVerts[v + 2]);
							if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z)
								|| !std::isfinite(b.x) || !std::isfinite(b.y) || !std::isfinite(b.z)
								|| !std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.z))
								continue;
							tGeo.AddTriangle(a, c, b);
							NavV2Geo::CountNormal(a, c, b, tStats.m_iPropUp, tStats.m_iPropDown);
							tStats.m_iStaticPropVerts += 3;
						}
						I::PhysicsCollision->DestroyDebugMesh(iVerts, pVerts);
					}
					if (bAdded)
						vBaked.push_back(info);
				}
			}
		}
		catch (...) {}
		if (!vBaked.empty())
			g_vStaticDynamicProps = std::move(vBaked);
	}
	// Static solid brush entities are baked into the base mesh but invisible to
	// engine world traces. Their world AABBs came from the brush suffix above.
	// The pane heuristic is a fallback when exact BSP brush geometry is incomplete;
	// it would otherwise fill door/window openings inside frame models.
	if (tStats.m_iBspLoaded && tStats.m_iBspMisses == 0)
	{
		m_vPanes.clear();
	}
	else
	{
		for (const auto& [lo, hi] : m_vPanes)
		{
			// Expand the side planes by half a cell for the column-centre test.
			constexpr float pad = kCellSize * 0.5f - 0.06f;
			NavV2Geo::Brush_t pane;
			pane.m_vMins = lo;
			pane.m_vMaxs = hi;
			pane.m_vPlanes = { { -1,0,0,-lo.x + pad }, { 1,0,0,hi.x + pad },
				{ 0,-1,0,-lo.y + pad }, { 0,1,0,hi.y + pad }, { 0,0,-1,-lo.z }, { 0,0,1,hi.z } };
			tGeo.m_vBrushes.push_back(std::move(pane));
		}
	}
	const std::string sStageDir = NavStage::DirForCache(m_sCachePath);
	if (!sStageDir.empty())
	{
		NavStage::WriteMeshTriangles(NavStage::File(sStageDir, "extract_tris.bin"), tGeo);
		std::vector<NavStage::Box_t> vBoxes;
		const size_t uPanes = m_vPanes.size();
		const size_t uTotal = tGeo.m_vBrushes.size();
		const size_t uPaneBase = uTotal >= uPanes ? uTotal - uPanes : 0;
		const size_t uEntityBase = uPaneBase >= uEntityBrushCount ? uPaneBase - uEntityBrushCount : 0;
		for (size_t i = 0; i < uTotal; ++i)
		{
			const auto& br = tGeo.m_vBrushes[i];
			NavStage::Box_t b{};
			b.mins[0]=br.m_vMins.x; b.mins[1]=br.m_vMins.y; b.mins[2]=br.m_vMins.z;
			b.maxs[0]=br.m_vMaxs.x; b.maxs[1]=br.m_vMaxs.y; b.maxs[2]=br.m_vMaxs.z;
			b.kind = i >= uPaneBase ? 2u : (i >= uEntityBase ? 1u : 0u);
			vBoxes.push_back(b);
		}
		NavStage::Write(NavStage::File(sStageDir, "brushes.bin"), "NVB1", vBoxes);
		std::ofstream ent(NavStage::File(sStageDir, "entities.txt"), std::ios::trunc);
		if (ent && I::EngineClient)
		{
			auto tMapEntities = NavV2Geo::ParseMapBrushEntities(I::EngineClient->GetMapEntitiesString());
			std::vector<int> vModels;
			for (const auto& [id, info] : tMapEntities) vModels.push_back(id);
			std::sort(vModels.begin(), vModels.end());
			for (int id : vModels)
			{
				const auto& info = tMapEntities.at(id);
				const bool bStaticClass = info.m_sClass == "func_brush" ? info.m_iSolidity == 2
					: (info.m_sClass == "func_conveyor" || info.m_sClass == "func_breakable" || info.m_sClass == "func_wall");
				const bool bKeep = bStaticClass && info.m_sParent.empty() && !info.m_bStartDisabled;
				ent << std::format("model={} class={} candidate={} keep={} solidity={} parent={} startdisabled={} origin={:.1f},{:.1f},{:.1f} angles={:.1f},{:.1f},{:.1f}\n",
					id, info.m_sClass, bStaticClass ? 1 : 0, bKeep ? 1 : 0, info.m_iSolidity,
					info.m_sParent.empty() ? "-" : info.m_sParent, info.m_bStartDisabled ? 1 : 0,
					info.m_vOrigin.x, info.m_vOrigin.y, info.m_vOrigin.z,
					info.m_vAngles.x, info.m_vAngles.y, info.m_vAngles.z);
			}
		}
	}
	m_flGeoMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tGeoStart).count();
	m_iGeoInputTris = int(tGeo.m_vIdx.size() / 3);
	m_iInputBrushUp = tStats.m_iBrushUp;
	m_iInputBrushDown = tStats.m_iBrushDown;
	m_iInputDispUp = tStats.m_iDispUp;
	m_iInputDispDown = tStats.m_iDispDown;
	m_iInputPropUp = tStats.m_iPropUp;
	m_iInputPropDown = tStats.m_iPropDown;

	try
	{
		std::ofstream f = OpenNavDiagFile("navv2_geo.txt", true);
		if (f)
		{
			for (const auto& [lo, hi] : m_vPanes)
				f << std::format("pane=[{},{},{}]..[{},{},{}]\n", lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
			f << std::format("map={} bounds=[{:.0f},{:.0f},{:.0f}]..[{:.0f},{:.0f},{:.0f}] brushes={} faces={} brushTris={} bsp={} bspModels={} bspMisses={} entBrushes={} entBrushTris={} dispChunks={} dispVerts={} props={} propVerts={} dispRejected={} totalVerts={} totalTris={} ms={:.2f} (brush={:.2f} disp={:.2f} prop={:.2f}) upDown(brush={}/{},disp={}/{},prop={}/{})\n",
				m_sMapStem, m_vMapMins.x, m_vMapMins.y, m_vMapMins.z, m_vMapMaxs.x, m_vMapMaxs.y, m_vMapMaxs.z,
				tStats.m_iBrushes, tStats.m_iBrushFaces, tStats.m_iBrushTris, tStats.m_iBspLoaded, tStats.m_iBspModels,
				tStats.m_iBspMisses, tStats.m_iEntityBrushes, tStats.m_iEntityBrushTris, tStats.m_iDispChunks, tStats.m_iDispVerts,
				tStats.m_iStaticProps, tStats.m_iStaticPropVerts, tStats.m_iDispRejected, tStats.m_iTotalVerts, tStats.m_iTotalTris, m_flGeoMs,
				tStats.m_flBrushMs, tStats.m_flDispMs, tStats.m_flPropMs,
				tStats.m_iBrushUp, tStats.m_iBrushDown, tStats.m_iDispUp, tStats.m_iDispDown, tStats.m_iPropUp, tStats.m_iPropDown);
			if (!tStats.m_sBspDiag.empty())
				f << std::format("bspDiag={}\n", tStats.m_sBspDiag);
		}
	}
	catch (...) {}

	if (m_iGeoInputTris <= 0)
		return false;

	// Geometry bounds.
	Vector vGeoMin = { FLT_MAX, FLT_MAX, FLT_MAX };
	Vector vGeoMax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
	for (const auto& v : tGeo.m_vVerts)
	{
		vGeoMin.x = std::min(vGeoMin.x, v.x);
		vGeoMin.y = std::min(vGeoMin.y, v.y);
		vGeoMin.z = std::min(vGeoMin.z, v.z);
		vGeoMax.x = std::max(vGeoMax.x, v.x);
		vGeoMax.y = std::max(vGeoMax.y, v.y);
		vGeoMax.z = std::max(vGeoMax.z, v.z);
	}
	m_vGeoMins = vGeoMin;
	m_vGeoMaxs = vGeoMax;

	m_iMinTx = int(std::floor(vGeoMin.x / kTileWorld));
	m_iMinTy = int(std::floor(vGeoMin.y / kTileWorld));
	const int iMaxTx = int(std::floor(vGeoMax.x / kTileWorld));
	const int iMaxTy = int(std::floor(vGeoMax.y / kTileWorld));
	m_iTileCountX = std::max(1, iMaxTx - m_iMinTx + 1);
	m_iTileCountY = std::max(1, iMaxTy - m_iMinTy + 1);
	m_flGridMinX = float(m_iMinTx) * kTileWorld;
	m_flGridMinY = float(m_iMinTy) * kTileWorld;
	const size_t uTileCount = size_t(m_iTileCountX) * size_t(m_iTileCountY);
	if (uTileCount > 8192 || m_iGeoInputTris > 2000000)
		return false;

	auto pCtx = std::make_shared<BakeContext>();
	pCtx->m_sStageDir = sStageDir;
	pCtx->m_vStaticSolids = std::move(vStaticSolids);
	// +1 cell absorbs heightfield quantisation: real 18 hu steps can occupy 20 hu
	// in the 2 hu voxel grid and must stay native walkable Recast connections.
	pCtx->walkClimb = int(std::ceil(m_flStepHeight / kCellHeight)) + 1;
	pCtx->m_iMinTx = m_iMinTx;
	pCtx->m_iMinTy = m_iMinTy;
	pCtx->m_iCountX = m_iTileCountX;
	pCtx->m_iCountY = m_iTileCountY;
	pCtx->m_flYMin = vGeoMin.z - 64.f;
	pCtx->m_flYMax = vGeoMax.z + 256.f;
	pCtx->m_tStart = std::chrono::steady_clock::now();

	const size_t uN = size_t(m_iGeoInputTris);
	pCtx->m_vRecastVerts.resize(uN * 9);
	std::vector<int> vMarkIdx(uN * 3);
	for (size_t i = 0; i < uN; ++i)
	{
		const uint32_t uI = tGeo.m_vIdx[i * 3 + 0];
		const uint32_t uJ = tGeo.m_vIdx[i * 3 + 2]; // swap (b,c) after Z-up -> Y-up reflection
		const uint32_t uK = tGeo.m_vIdx[i * 3 + 1];
		const Vector& a = tGeo.m_vVerts[uI];
		const Vector& b = tGeo.m_vVerts[uJ];
		const Vector& c = tGeo.m_vVerts[uK];
		float* p = &pCtx->m_vRecastVerts[i * 9];
		*p++ = a.x; *p++ = a.z; *p++ = a.y;
		*p++ = b.x; *p++ = b.z; *p++ = b.y;
		*p++ = c.x; *p++ = c.z; *p++ = c.y;
		vMarkIdx[i * 3 + 0] = int(i * 3 + 0);
		vMarkIdx[i * 3 + 1] = int(i * 3 + 1);
		vMarkIdx[i * 3 + 2] = int(i * 3 + 2);
	}
	pCtx->m_vRecastAreas.assign(uN, RC_NULL_AREA);
	rcContext tCtx(false);
	rcMarkWalkableTriangles(&tCtx, kWalkableSlope, pCtx->m_vRecastVerts.data(), int(uN * 3), vMarkIdx.data(), int(uN), pCtx->m_vRecastAreas.data());
	if (tGeo.m_vUnwalkable.size() == uN)
	{
		for (size_t i = 0; i < uN; ++i)
			if (tGeo.m_vUnwalkable[i])
				pCtx->m_vRecastAreas[i] = RC_NULL_AREA;
	}
	// Mark real sloped input triangles (>12 deg from horizontal) with a stable raw
	// area id so ramp/corridor slope tagging never alternates on height quantisation.
	constexpr float kFlatCos12 = 0.9781476f;
	for (size_t i = 0; i < uN; ++i)
	{
		if (pCtx->m_vRecastAreas[i] == RC_NULL_AREA)
			continue;
		const float* p = &pCtx->m_vRecastVerts[i * 9];
		const float ux = p[3] - p[0], uy = p[4] - p[1], uz = p[5] - p[2];
		const float vx = p[6] - p[0], vy = p[7] - p[1], vz = p[8] - p[2];
		const float nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
		const float flLen = std::sqrt(nx * nx + ny * ny + nz * nz);
		if (flLen > 1e-6f && ny / flLen < kFlatCos12)
			pCtx->m_vRecastAreas[i] = kRawAreaSlope;
	}
	m_iWalkableInputTris = 0;
	for (uint8_t a : pCtx->m_vRecastAreas)
		if (a != RC_NULL_AREA)
			m_iWalkableInputTris++;
	if (!sStageDir.empty())
		NavStage::WriteWalkable(NavStage::File(sStageDir, "walkable.bin"), pCtx->m_vRecastVerts, pCtx->m_vRecastAreas);

	// Bucket input triangles into tiles (expanded by border overlap).
	pCtx->m_vTileInputs.resize(uTileCount);
	pCtx->m_vTileTris.resize(uTileCount);
	pCtx->m_vTileInputCounts.assign(uTileCount, 0);
	pCtx->m_vTileTx.resize(uTileCount);
	pCtx->m_vTileTy.resize(uTileCount);
	for (int ty = 0; ty < m_iTileCountY; ++ty)
		for (int tx = 0; tx < m_iTileCountX; ++tx)
		{
			const size_t idx = size_t(ty) * size_t(m_iTileCountX) + size_t(tx);
			pCtx->m_vTileTx[idx] = m_iMinTx + tx;
			pCtx->m_vTileTy[idx] = m_iMinTy + ty;
		}
	const float flPad = float(kBorder) * kCellSize;
	for (size_t i = 0; i < uN; ++i)
	{
		const float* p = &pCtx->m_vRecastVerts[i * 9];
		const float flMinX = std::min({ p[0], p[3], p[6] });
		const float flMaxX = std::max({ p[0], p[3], p[6] });
		const float flMinZ = std::min({ p[2], p[5], p[8] });
		const float flMaxZ = std::max({ p[2], p[5], p[8] });
		int tx0 = int(std::floor((flMinX - flPad) / kTileWorld)) - 1;
		int tx1 = int(std::floor((flMaxX + flPad) / kTileWorld)) + 1;
		int ty0 = int(std::floor((flMinZ - flPad) / kTileWorld)) - 1;
		int ty1 = int(std::floor((flMaxZ + flPad) / kTileWorld)) + 1;
		tx0 = std::max(tx0, m_iMinTx);
		tx1 = std::min(tx1, iMaxTx);
		ty0 = std::max(ty0, m_iMinTy);
		ty1 = std::min(ty1, iMaxTy);
		for (int ty = ty0; ty <= ty1; ++ty)
		{
			const float flTileMinZ = float(ty) * kTileWorld - flPad;
			const float flTileMaxZ = float(ty + 1) * kTileWorld + flPad;
			if (flMaxZ < flTileMinZ || flMinZ > flTileMaxZ)
				continue;
			for (int tx = tx0; tx <= tx1; ++tx)
			{
				const float flTileMinX = float(tx) * kTileWorld - flPad;
				const float flTileMaxX = float(tx + 1) * kTileWorld + flPad;
				if (flMaxX < flTileMinX || flMinX > flTileMaxX)
					continue;
				const size_t idx = size_t(ty - m_iMinTy) * size_t(m_iTileCountX) + size_t(tx - m_iMinTx);
				pCtx->m_vTileInputs[idx].push_back(int(i));
			}
		}
	}

	// Bucket convex solid brushes into tiles (expanded by border overlap).
	pCtx->m_vBrushes = std::move(tGeo.m_vBrushes);
	pCtx->m_vTileBrushes.resize(uTileCount);
	for (size_t bi = 0; bi < pCtx->m_vBrushes.size(); ++bi)
	{
		const auto& br = pCtx->m_vBrushes[bi];
		const float flMinX = br.m_vMins.x, flMaxX = br.m_vMaxs.x;
		const float flMinZ = br.m_vMins.y, flMaxZ = br.m_vMaxs.y; // Recast z = Source Y
		int tx0 = int(std::floor((flMinX - flPad) / kTileWorld)) - 1;
		int tx1 = int(std::floor((flMaxX + flPad) / kTileWorld)) + 1;
		int ty0 = int(std::floor((flMinZ - flPad) / kTileWorld)) - 1;
		int ty1 = int(std::floor((flMaxZ + flPad) / kTileWorld)) + 1;
		tx0 = std::max(tx0, m_iMinTx);
		tx1 = std::min(tx1, iMaxTx);
		ty0 = std::max(ty0, m_iMinTy);
		ty1 = std::min(ty1, iMaxTy);
		for (int ty = ty0; ty <= ty1; ++ty)
		{
			const float flTileMinZ = float(ty) * kTileWorld - flPad;
			const float flTileMaxZ = float(ty + 1) * kTileWorld + flPad;
			if (flMaxZ < flTileMinZ || flMinZ > flTileMaxZ)
				continue;
			for (int tx = tx0; tx <= tx1; ++tx)
			{
				const float flTileMinX = float(tx) * kTileWorld - flPad;
				const float flTileMaxX = float(tx + 1) * kTileWorld + flPad;
				if (flMaxX < flTileMinX || flMinX > flTileMaxX)
					continue;
				const size_t idx = size_t(ty - m_iMinTy) * size_t(m_iTileCountX) + size_t(tx - m_iMinTx);
				pCtx->m_vTileBrushes[idx].push_back(int(bi));
			}
		}
	}

	m_pBake = pCtx;
	const unsigned int uHW = std::thread::hardware_concurrency();
	const unsigned int uThreads = std::clamp(uHW > 2 ? uHW - 1 : (uHW ? uHW : 1u), 1u, 8u);
	m_vBakeThreads.reserve(uThreads);
	for (unsigned int i = 0; i < uThreads; ++i)
		m_vBakeThreads.emplace_back([pCtx]() { BakeWorker(pCtx); });
	return true;
}

void CNavEngineV2::OnBakeComplete()
{
	if (!m_pBake)
		return;
	JoinBakeThreads();
	auto pCtx = m_pBake;
	m_flBakeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - pCtx->m_tStart).count();
	const uint64_t uVoidStripped = pCtx->m_uVoidStripped.load(std::memory_order_relaxed);
	m_vTiles.clear();
	m_vTiles.reserve(pCtx->m_vTileTx.size());
	int iTotalTris = 0;
	for (size_t i = 0; i < pCtx->m_vTileTx.size(); ++i)
	{
		NavV2Tile_t tile;
		tile.m_iTx = pCtx->m_vTileTx[i];
		tile.m_iTy = pCtx->m_vTileTy[i];
		tile.m_vTris = std::move(pCtx->m_vTileTris[i]);
		iTotalTris += int(tile.m_vTris.size());
		if (!tile.m_vTris.empty())
			m_vTiles.push_back(std::move(tile));
	}
	m_iBakedTiles = int(m_vTiles.size());
	m_bGeoExtracted = true;
	const std::string sStageDir = NavStage::DirForCache(m_sCachePath);
	if (!sStageDir.empty())
		NavStage::WriteTileTriangles(NavStage::File(sStageDir, "baked.bin"), m_vTiles);
	FinalizeTiles(true);
	const bool bSaved = SaveCache();
	m_pBake.reset();
	SDK::Output("NavEngineV2", std::format("Recast bake ready: map={} tiles={} tris={} nodes={} links={} (drop={}) comps={} kept={} anchors={} voidStripped={} bake={:.1f}ms finalize={:.1f}ms saved={}",
		m_sMapStem, m_vTiles.size(), iTotalTris, m_uNodeCount, m_vLinks.size(), m_iKeptDrops, m_uComponentCount, m_uKeptComponents,
		m_vAnchors.size(), uVoidStripped, m_flBakeMs, m_flFinalizeMs, bSaved ? 1 : 0).c_str(),
		{ 120, 200, 255 }, OUTPUT_CONSOLE | OUTPUT_DEBUG);
	WriteDiag("ready");
}

// -----------------------------------------------------------------------------
// Graph construction
// -----------------------------------------------------------------------------
void CNavEngineV2::AssignNodeIds()
{
	std::sort(m_vTiles.begin(), m_vTiles.end(), [](const NavV2Tile_t& a, const NavV2Tile_t& b)
	{
		// Attached pad tiles are appended after base tile indices have already
		// been mapped (baseTileOut / m_vCutPadRefs). Keep them at the end so a
		// re-sort here can never shift static tile indices or their node bases.
		const bool bAttA = a.m_iTx >= kAttachedPadTileTx;
		const bool bAttB = b.m_iTx >= kAttachedPadTileTx;
		if (bAttA != bAttB) return !bAttA;
		if (a.m_iTy != b.m_iTy) return a.m_iTy < b.m_iTy;
		return a.m_iTx < b.m_iTx;
	});
	uint32_t uBase = 0;
	for (auto& tile : m_vTiles)
	{
		tile.m_uNodeBase = uBase;
		uBase += uint32_t(tile.m_vTris.size());
	}
	m_uNodeCount = uBase;
	m_vEdges.assign(m_uNodeCount, NavV2Edge_t{});
	m_vExtraWalkPortals.clear();
}

void CNavEngineV2::BuildEdgeData()
{
	if (!m_uNodeCount)
	{
		m_vEdges.clear();
		m_vExtraWalkPortals.clear();
		return;
	}
	AssignNodeIds();
	BuildIntraTileAdjacency();
	BuildSeamAdjacency(nullptr);
}

bool CNavEngineV2::ApplyAttachedPads(const NavV2AttachedRoot_t& rootState)
{
	if (!m_pAttachedRuntime)
		return false;
	NavV2AttachedRuntime_t& rt = *m_pAttachedRuntime;
	if (rt.m_vPads.empty() || rt.m_uDefsRevision != rootState.m_uDefsRevision
		|| rt.m_vPads.size() != rootState.m_vDefs.size()
		|| rootState.m_vTransforms.size() != rootState.m_vDefs.size()
		|| rootState.m_vTransformValid.size() != rootState.m_vDefs.size())
		return false;
	if (rt.m_vDynHead.size() < m_uNodeCount)
		rt.m_vDynHead.assign(m_uNodeCount, kNavV2NoNode);

	auto fHullTrace = [&](const Vector& start, const Vector& end, float height,
		CBaseEntity* pSkipA, CBaseEntity* pSkipB) -> bool
	{
		if (!I::EngineTrace)
			return true;
		CNavV2AttachedTraceFilter tFilter;
		tFilter.m_pSelfTrain = pSkipA;
		tFilter.m_pSelfTrain2 = pSkipB;
		auto fOne = [&](const Vector& a, const Vector& b) -> bool
		{
			++rt.m_uHullTraces;
			CGameTrace tr{};
			SDK::TraceHull(a + Vector(0.f, 0.f, 2.f), b + Vector(0.f, 0.f, 2.f),
				Vector(-TFGame::HULL_HALF_WIDTH, -TFGame::HULL_HALF_WIDTH, 0.f),
				Vector(TFGame::HULL_HALF_WIDTH, TFGame::HULL_HALF_WIDTH, height),
				MASK_PLAYERSOLID, &tFilter, &tr);
			return !tr.startsolid && !tr.allsolid && tr.fraction >= 0.999f;
		};
		const bool bForward = fOne(start, end);
		const bool bBackward = fOne(end, start);
		return bForward && bBackward;
	};
	auto fXformMat = [](const matrix3x4& mat, const Vector& l) -> Vector
	{
		return {
			mat[0][0] * l.x + mat[0][1] * l.y + mat[0][2] * l.z + mat[0][3],
			mat[1][0] * l.x + mat[1][1] * l.y + mat[1][2] * l.z + mat[1][3],
			mat[2][0] * l.x + mat[2][1] * l.y + mat[2][2] * l.z + mat[2][3]
		};
	};
	auto fPadEntity = [](const NavV2AttachedPadDef_t& def) -> CBaseEntity*
	{
		if (!I::ClientEntityList || def.m_iEntIndex <= 0)
			return nullptr;
		return reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(def.m_iEntIndex));
	};
	auto fEvalPadWalk = [&](const NavV2AttachedPadDef_t& def, const matrix3x4& mat,
		CBaseEntity* pSelf, uint8_t& uArea) -> bool
	{
		uArea = kNavV2AreaStand;
		Vector lc{};
		for (int vi = 0; vi < 6; ++vi)
			lc += def.m_vLocalTris[vi];
		lc = lc / 6.f;
		const Vector wc = fXformMat(mat, lc);
		if (!std::isfinite(wc.x) || !std::isfinite(wc.y) || !std::isfinite(wc.z))
			return false;
		if (mat[2][2] <= 0.82f)
		{
			++rt.m_uWalkFailSlope;
			return false;
		}
		const auto t0 = std::chrono::steady_clock::now();
		if (fHullTrace(wc + Vector(0.f, 0.f, 1.f), wc + Vector(0.f, 0.f, 1.f), TFGame::HULL_HEIGHT, pSelf, nullptr))
		{
			rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
			uArea = kNavV2AreaStand;
			return true;
		}
		if (fHullTrace(wc + Vector(0.f, 0.f, 1.f), wc + Vector(0.f, 0.f, 1.f), TFGame::HULL_DUCK_HEIGHT, pSelf, nullptr))
		{
			rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
			uArea = kNavV2AreaCrouch;
			return true;
		}
		rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
		++rt.m_uWalkFailClear;
		return false;
	};

	struct PadMove_t { size_t m_iPad = 0; Vector m_vOldCenter = {}; };
	std::vector<PadMove_t> vPadMoves;
	bool bMoved = false;
	for (size_t pi = 0; pi < rt.m_vPads.size(); ++pi)
	{
		auto& padRt = rt.m_vPads[pi];
		if (padRt.m_uDefIndex >= rootState.m_vDefs.size() || padRt.m_uTile >= m_vTiles.size())
			continue;
		const auto& def = rootState.m_vDefs[padRt.m_uDefIndex];
		const bool bPoseValid = rootState.m_vTransformValid[padRt.m_uDefIndex] != 0;
		if (!bPoseValid)
		{
			if (padRt.m_bValid || padRt.m_bHasTransform)
			{
				PadMove_t mv;
				mv.m_iPad = pi;
				mv.m_vOldCenter = padRt.m_vLastCenter;
				vPadMoves.push_back(mv);
				bMoved = true;
			}
			padRt.m_bValid = false;
			padRt.m_bHasTransform = false;
			padRt.m_bHasIncoming = false;
			padRt.m_bHasOutgoing = false;
			padRt.m_bLinksDirty = true;
			padRt.m_vLinks.clear();
			for (uint32_t n = padRt.m_uNodeBase; n < padRt.m_uNodeBase + padRt.m_uNodeCount && n < m_vNodeKeep.size(); ++n)
				m_vNodeKeep[n] = 0;
			continue;
		}
		const auto& xt = rootState.m_vTransforms[padRt.m_uDefIndex];
		matrix3x4 mat{};
		std::memcpy(mat, xt.m, sizeof(mat));
		auto& tile = m_vTiles[padRt.m_uTile];
		if (tile.m_vTris.size() != padRt.m_uNodeCount)
			continue;
		bool bPadMoved = !padRt.m_bHasTransform || !padRt.m_bValid;
		if (!bPadMoved)
		{
			for (int r = 0; r < 3 && !bPadMoved; ++r)
				for (int c = 0; c < 4; ++c)
					if (std::fabs(mat[r][c] - padRt.m_tLastTransform[r][c]) > 1e-4f)
					{
						bPadMoved = true;
						break;
					}
		}
		if (!bPadMoved)
			continue;
		PadMove_t mv;
		mv.m_iPad = pi;
		mv.m_vOldCenter = padRt.m_vLastCenter;
		uint8_t uArea = kNavV2AreaStand;
		const bool bWalkable = fEvalPadWalk(def, mat, fPadEntity(def), uArea);
		for (uint32_t ti = 0; ti < padRt.m_uNodeCount && ti < 2; ++ti)
		{
			auto& tr = tile.m_vTris[ti];
			tr.m_vA = fXformMat(mat, def.m_vLocalTris[ti * 3 + 0]);
			tr.m_vB = fXformMat(mat, def.m_vLocalTris[ti * 3 + 1]);
			tr.m_vC = fXformMat(mat, def.m_vLocalTris[ti * 3 + 2]);
			tr.m_iArea = uArea;
		}
		Vector vLocalCenter{};
		for (int vi = 0; vi < 6; ++vi)
			vLocalCenter += def.m_vLocalTris[vi];
		vLocalCenter = vLocalCenter / 6.f;
		padRt.m_vLastCenter = fXformMat(mat, vLocalCenter);
		for (uint32_t n = padRt.m_uNodeBase; n < padRt.m_uNodeBase + padRt.m_uNodeCount && n < m_vNodeKeep.size(); ++n)
			m_vNodeKeep[n] = bWalkable ? 1 : 0;
		std::memcpy(padRt.m_tLastTransform, mat, sizeof(matrix3x4));
		padRt.m_bHasTransform = true;
		padRt.m_bValid = bWalkable;
		padRt.m_bLinksDirty = true;
		padRt.m_vLinks.clear();
		vPadMoves.push_back(mv);
		bMoved = true;
	}
	if (!bMoved)
		return false;

	// Nearby movers invalidate affected pads only; distant stationary pads keep
	// their cached validated links.
	std::vector<uint8_t> vMovedPad(rt.m_vPads.size(), 0);
	for (const auto& mv : vPadMoves)
		vMovedPad[mv.m_iPad] = 1;
	std::vector<uint8_t> vNearbyMark(rt.m_vPads.size(), 0);
	std::vector<size_t> vNearbyDirty;
	for (const auto& mv : vPadMoves)
	{
		for (size_t oi = 0; oi < rt.m_vPads.size(); ++oi)
		{
			if (vMovedPad[oi])
				continue;
			auto& other = rt.m_vPads[oi];
			if (!other.m_bValid && !other.m_bHasTransform)
				continue;
			const float flD = std::min(other.m_vLastCenter.DistToSqr(mv.m_vOldCenter),
				other.m_vLastCenter.DistToSqr(rt.m_vPads[mv.m_iPad].m_vLastCenter));
			if (flD > 700.f * 700.f || vNearbyMark[oi])
				continue;
			vNearbyMark[oi] = 1;
			if (!other.m_bLinksDirty)
			{
				other.m_bLinksDirty = true;
				other.m_vLinks.clear();
			}
			vNearbyDirty.push_back(oi);
		}
	}
	// Re-check clearance for stationary nearby pads (a mover can block/clear them).
	for (size_t oi : vNearbyDirty)
	{
		auto& padRt = rt.m_vPads[oi];
		if (!padRt.m_bHasTransform || padRt.m_uDefIndex >= rootState.m_vDefs.size())
			continue;
		const auto& def = rootState.m_vDefs[padRt.m_uDefIndex];
		const auto& xt = rootState.m_vTransforms[padRt.m_uDefIndex];
		if (padRt.m_uDefIndex >= rootState.m_vTransformValid.size() || !rootState.m_vTransformValid[padRt.m_uDefIndex])
			continue;
		matrix3x4 mat{};
		std::memcpy(mat, xt.m, sizeof(mat));
		uint8_t uArea = kNavV2AreaStand;
		const bool bWalkable = fEvalPadWalk(def, mat, fPadEntity(def), uArea);
		if (padRt.m_bValid != bWalkable)
		{
			padRt.m_bValid = bWalkable;
			for (uint32_t n = padRt.m_uNodeBase; n < padRt.m_uNodeBase + padRt.m_uNodeCount && n < m_vNodeKeep.size(); ++n)
				m_vNodeKeep[n] = bWalkable ? 1 : 0;
		}
		if (padRt.m_uTile < m_vTiles.size())
			for (auto& tr : m_vTiles[padRt.m_uTile].m_vTris)
				tr.m_iArea = uArea;
	}
	++rt.m_uApplyCount;

	for (uint32_t uFrom : rt.m_vDynFrom)
		if (uFrom < rt.m_vDynHead.size())
			rt.m_vDynHead[uFrom] = kNavV2NoNode;
	rt.m_vDynFrom.clear();
	if (rt.m_uBaseArcCount <= m_arcs.size())
		m_arcs.resize(rt.m_uBaseArcCount);
	rt.m_vDynNext.clear();
	rt.m_mCompNode.clear();
	rt.m_vOverlayAdj.clear();
	for (auto& pad : rt.m_vPads)
	{
		pad.m_bHasIncoming = false;
		pad.m_bHasOutgoing = false;
	}

	auto fPadOfNode = [&](uint32_t uNode) -> int
	{
		return NavV2AttachedPadOwner(&rt, uNode);
	};
	std::unordered_set<uint64_t> setDynLinks;
	setDynLinks.reserve(256);
	struct PadConn_t { int m_iPadA = -1, m_iPadB = -1; uint32_t m_uCompA = 0, m_uCompB = 0; };
	std::vector<PadConn_t> vConns;
	vConns.reserve(64);
	auto fAddArc = [&](uint32_t uFrom, uint32_t uTo, uint8_t uAction, const Vector& vLeft, const Vector& vRight,
		bool bRecordConnectivity) -> bool
	{
		if (uFrom >= m_uNodeCount || uTo >= m_uNodeCount || CrossesDoor(vLeft, vRight))
			return false;
		const uint64_t uKey = (uint64_t(uFrom) << 32) | uint64_t(uTo);
		if (!setDynLinks.insert(uKey).second)
			return false;
		Arc arc{};
		arc.to = uTo; arc.left = vLeft; arc.right = vRight; arc.action = uAction;
		const uint32_t uArcId = uint32_t(m_arcs.size());
		m_arcs.push_back(arc);
		rt.m_vDynNext.push_back(rt.m_vDynHead[uFrom]);
		if (rt.m_vDynHead[uFrom] == kNavV2NoNode)
			rt.m_vDynFrom.push_back(uFrom);
		rt.m_vDynHead[uFrom] = uArcId;
		if (!bRecordConnectivity)
			return true;
		const int iPadFrom = fPadOfNode(uFrom);
		const int iPadTo = fPadOfNode(uTo);
		if (iPadFrom >= 0 && iPadTo >= 0 && iPadFrom == iPadTo)
			return true;
		if (iPadFrom >= 0 && iPadTo >= 0)
		{
			rt.m_vPads[size_t(iPadFrom)].m_bHasOutgoing = true;
			rt.m_vPads[size_t(iPadTo)].m_bHasIncoming = true;
			PadConn_t c; c.m_iPadA = iPadFrom; c.m_iPadB = iPadTo;
			vConns.push_back(c);
		}
		else if (iPadFrom >= 0)
		{
			rt.m_vPads[size_t(iPadFrom)].m_bHasOutgoing = true;
			PadConn_t c; c.m_iPadA = iPadFrom;
			if (uTo < m_vNodeComp.size()) c.m_uCompB = m_vNodeComp[uTo];
			vConns.push_back(c);
		}
		else if (iPadTo >= 0)
		{
			rt.m_vPads[size_t(iPadTo)].m_bHasIncoming = true;
			PadConn_t c; c.m_iPadB = iPadTo;
			if (uFrom < m_vNodeComp.size()) c.m_uCompA = m_vNodeComp[uFrom];
			vConns.push_back(c);
		}
		return true;
	};
	auto fCacheLink = [&](size_t pi, uint32_t uFrom, uint32_t uTo, uint8_t uType, const Vector& vFrom, const Vector& vTo)
	{
		NavV2AttachedCachedLink_t l;
		l.m_uFrom = uFrom; l.m_uTo = uTo; l.m_iType = uType; l.m_vFrom = vFrom; l.m_vTo = vTo;
		for (const auto& old : rt.m_vPads[pi].m_vLinks)
			if (old.m_uFrom == uFrom && old.m_uTo == uTo && old.m_iType == uType)
				return;
		rt.m_vPads[pi].m_vLinks.push_back(l);
	};

	auto fQueryStaticFloor = [&](float qx, float qy, float flMinZ, float flMaxZ, float flRadius,
		uint32_t uIgnoreNode, const std::vector<uint32_t>& vSkip, uint32_t& uOutNode, Vector& vOutPoint) -> bool
	{
		if (m_iSpatialW <= 0 || m_iSpatialH <= 0 || m_vSpatialOffsets.empty())
			return false;
		const int x0 = std::clamp(int(std::floor((qx - flRadius - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		const int x1 = std::clamp(int(std::floor((qx + flRadius - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		const int y0 = std::clamp(int(std::floor((qy - flRadius - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
		const int y1 = std::clamp(int(std::floor((qy + flRadius - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
		const float flR2 = flRadius * flRadius;
		float flBestZ = -FLT_MAX, flBest2 = FLT_MAX;
		bool bFound = false;
		for (int y = y0; y <= y1; ++y)
			for (int x = x0; x <= x1; ++x)
			{
				const size_t uCell = size_t(y) * m_iSpatialW + size_t(x);
				const uint32_t uBeg = m_vSpatialOffsets[uCell];
				const uint32_t uEnd = m_vSpatialOffsets[uCell + 1];
				for (uint32_t k = uBeg; k < uEnd; ++k)
				{
					const uint32_t uNode = m_vSpatialNodes[k];
					if (uNode == uIgnoreNode || uNode >= m_vNodeTile.size() || uNode >= m_vNodeKeep.size()
						|| !m_vNodeKeep[uNode] || uNode >= m_vNodeTri.size())
						continue;
					bool bSkipped = false;
					for (uint32_t uSkip : vSkip)
						if (uSkip == uNode)
						{
							bSkipped = true;
							break;
						}
					if (bSkipped)
						continue;
					const uint32_t uTile = m_vNodeTile[uNode];
					const uint32_t uTri = m_vNodeTri[uNode];
					if (uTile >= m_vTiles.size() || uTri >= m_vTiles[uTile].m_vTris.size())
						continue;
					const ClosestPoint_t cp = ClosestPointOnTriangleXY(m_vTiles[uTile].m_vTris[uTri], qx, qy);
					if (cp.m_flZ < flMinZ || cp.m_flZ > flMaxZ || cp.m_flDist2 > flR2)
						continue;
					if (!bFound || cp.m_flZ > flBestZ + 0.5f
						|| (std::fabs(cp.m_flZ - flBestZ) <= 0.5f && cp.m_flDist2 < flBest2))
					{
						bFound = true;
						flBestZ = cp.m_flZ;
						flBest2 = cp.m_flDist2;
						uOutNode = uNode;
						vOutPoint = { cp.m_flX, cp.m_flY, cp.m_flZ };
					}
				}
			}
		return bFound;
	};

	auto fTryStep = [&](const Vector& a, const Vector& b,
		float height, CBaseEntity* pSkipA, CBaseEntity* pSkipB) -> bool
	{
		++rt.m_uStepAttempts;
		const auto t0 = std::chrono::steady_clock::now();
		const bool bOk = fHullTrace(a, b, height, pSkipA, pSkipB);
		rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
		if (!bOk)
		{
			++rt.m_uHullRejects;
			return false;
		}
		++rt.m_uStepAccepted;
		return true;
	};
	auto fTryJump = [&](const Vector& a, const Vector& b,
		float flRise, CBaseEntity* pSkipA, CBaseEntity* pSkipB) -> bool
	{
		++rt.m_uJumpAttempts;
		const auto t0 = std::chrono::steady_clock::now();
		const float flHull = flRise > TFGame::JUMP_APEX ? TFGame::HULL_DUCK_HEIGHT : TFGame::HULL_HEIGHT;
		const bool bOk = fHullTrace(a, b, flHull, pSkipA, pSkipB);
		rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
		if (!bOk)
		{
			++rt.m_uHullRejects;
			return false;
		}
		++rt.m_uJumpAccepted;
		return true;
	};
	auto fTryDrop = [&](const Vector& a, const Vector& b,
		CBaseEntity* pSkipA, CBaseEntity* pSkipB) -> bool
	{
		++rt.m_uDropAttempts;
		const auto t0 = std::chrono::steady_clock::now();
		const Vector vCorner = { b.x, b.y, a.z };
		const bool bOk = fHullTrace(a, vCorner, TFGame::HULL_HEIGHT, pSkipA, pSkipB)
			&& fHullTrace(vCorner, b, TFGame::HULL_HEIGHT, pSkipA, pSkipB);
		rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
		if (!bOk)
		{
			++rt.m_uHullRejects;
			return false;
		}
		++rt.m_uDropAccepted;
		return true;
	};

	// Generate and cache links only for pads needing refresh.
	static constexpr float s_aPadProbe[] = { 30.f, 34.f, 38.f, 42.f, 46.f, 50.f, 56.f, 62.f, 70.f, 78.f, 88.f, 100.f, 114.f, 130.f, 148.f };
	for (size_t pi = 0; pi < rt.m_vPads.size(); ++pi)
	{
		auto& pad = rt.m_vPads[pi];
		if (!pad.m_bValid || !pad.m_bLinksDirty || pad.m_uTile >= m_vTiles.size())
			continue;
		if (pad.m_uDefIndex >= rootState.m_vDefs.size())
			continue;
		const auto& tile = m_vTiles[pad.m_uTile];
		if (tile.m_vTris.empty())
			continue;
		const auto& def = rootState.m_vDefs[pad.m_uDefIndex];
		CBaseEntity* pSelfEnt = fPadEntity(def);
		Vector vPadCenter{};
		int iCenterCount = 0;
		for (uint32_t li = 0; li < pad.m_uNodeCount && li < tile.m_vTris.size(); ++li)
		{
			const auto& tr = tile.m_vTris[li];
			vPadCenter += tr.m_vA + tr.m_vB + tr.m_vC;
			iCenterCount += 3;
		}
		if (!iCenterCount)
			continue;
		vPadCenter = vPadCenter / float(iCenterCount);
		const uint8_t uPadArea = tile.m_vTris[0].m_iArea;
		const float flHullPad = uPadArea == kNavV2AreaCrouch ? TFGame::HULL_DUCK_HEIGHT : TFGame::HULL_HEIGHT;

		for (uint32_t li = 0; li < pad.m_uNodeCount && li < tile.m_vTris.size(); ++li)
		{
			const uint32_t uPadNode = pad.m_uNodeBase + li;
			if (uPadNode >= m_vEdges.size())
				continue;
			const auto& tr = tile.m_vTris[li];
			const auto& ed = m_vEdges[uPadNode];
			const Vector vv[3] = { tr.m_vA, tr.m_vB, tr.m_vC };
			for (int e = 0; e < 3; ++e)
			{
				if (ed.m_uNeighbor[e] != kNavV2NoNode)
					continue;
				const Vector& va = vv[e];
				const Vector& vb = vv[(e + 1) % 3];
				const float flDX = vb.x - va.x, flDY = vb.y - va.y;
				const float flLen = std::sqrt(flDX * flDX + flDY * flDY);
				if (!std::isfinite(flLen) || flLen < 3.f)
					continue;
				const Vector vMid = (va + vb) * 0.5f;
				float flOutX = -flDY / flLen, flOutY = flDX / flLen;
				if ((vMid.x - vPadCenter.x) * flOutX + (vMid.y - vPadCenter.y) * flOutY < 0.f)
				{
					flOutX = -flOutX;
					flOutY = -flOutY;
				}
				const int iSamples = std::max(1, int(std::ceil(flLen / 32.f)));
				for (int s = 0; s < iSamples; ++s)
				{
					const float t = (float(s) + 0.5f) / float(iSamples);
					const Vector p = va + (vb - va) * t;
					const float flMargin = TFGame::HULL_HALF_WIDTH + 6.f;
					const float flStepX = p.x + flOutX * flMargin, flStepY = p.y + flOutY * flMargin;
					uint32_t uFloor = kNavV2NoNode;
					Vector vHit{};
					std::vector<uint32_t> vSkip;
					bool bLinked = false;

					// Same-height step.
					for (int attempt = 0; attempt < 4 && !bLinked; ++attempt)
					{
						if (!fQueryStaticFloor(flStepX, flStepY, p.z - m_flStepHeight, p.z + m_flStepHeight,
							kCellSize, uPadNode, vSkip, uFloor, vHit))
							break;
						++rt.m_uCandFloors;
						const float flRise = p.z - vHit.z;
						const float flGap = std::hypot(p.x - vHit.x, p.y - vHit.y);
						if (std::fabs(flRise) > m_flStepHeight || flGap > TFGame::HULL_HALF_WIDTH + 12.f)
						{
							++rt.m_uGeoRejects;
							vSkip.push_back(uFloor);
							continue;
						}
						if (fTryStep(vHit, p, flHullPad, pSelfEnt, nullptr))
						{
							fCacheLink(pi, uFloor, uPadNode, kNavV2LinkStep, vHit, p);
							fCacheLink(pi, uPadNode, uFloor, kNavV2LinkStep, p, vHit);
							bLinked = true;
							break;
						}
						++rt.m_uDynRejected;
						vSkip.push_back(uFloor);
					}

					auto fProbeRange = [&](bool bJumpRange) -> bool
					{
						const float flMinZ = bJumpRange ? p.z - TFGame::CROUCH_JUMP_REACH - 0.5f : p.z - kMaxDrop;
						const float flMaxZ = p.z - 0.5f;
						for (const float flDist : s_aPadProbe)
						{
							const float qx = p.x + flOutX * flDist, qy = p.y + flOutY * flDist;
							for (int attempt = 0; attempt < 3; ++attempt)
							{
								if (!fQueryStaticFloor(qx, qy, flMinZ, flMaxZ, 16.f, uPadNode, vSkip, uFloor, vHit))
									break;
								++rt.m_uCandFloors;
								const float flRise = p.z - vHit.z;
								const float flGap = std::hypot(p.x - vHit.x, p.y - vHit.y);
								bool bAdded = false;
								bool bEligible = false;
								if (bJumpRange && flRise > 0.5f && flRise <= TFGame::CROUCH_JUMP_REACH + .01f
									&& TFGame::CanJumpAcross(flGap, flRise, kLinkRunSpeed))
								{
									bEligible = true;
									if (fTryJump(vHit, p, flRise, pSelfEnt, nullptr))
									{
										const uint8_t uType = flRise > TFGame::JUMP_APEX ? kNavV2LinkDuckJump : kNavV2LinkJump;
										fCacheLink(pi, uFloor, uPadNode, uType, vHit, p);
										bAdded = true;
									}
									else
										++rt.m_uDynRejected;
								}
								if (flRise > m_flStepHeight && TFGame::CanWalkOffAcross(flGap, flRise, kLinkRunSpeed))
								{
									bEligible = true;
									if (fTryDrop(p, vHit, pSelfEnt, nullptr))
									{
										fCacheLink(pi, uPadNode, uFloor, kNavV2LinkDrop, p, vHit);
										bAdded = true;
									}
									else
										++rt.m_uDynRejected;
								}
								if (!bEligible && !bJumpRange)
									++rt.m_uGeoRejects;
								if (bAdded)
									return true;
								vSkip.push_back(uFloor);
							}
						}
						return false;
					};
					if (!bLinked)
						bLinked = fProbeRange(true);
					if (!bLinked)
						bLinked = fProbeRange(false);
				}
			}
		}

		// Pad-to-pad traversal candidates (nearby valid pads only).
		for (size_t oi = 0; oi < rt.m_vPads.size(); ++oi)
		{
			if (oi == pi)
				continue;
			auto& other = rt.m_vPads[oi];
			if (!other.m_bValid || other.m_uTile >= m_vTiles.size())
				continue;
			if (pad.m_vLastCenter.DistToSqr(other.m_vLastCenter) > 700.f * 700.f)
				continue;
			const auto& otherTile = m_vTiles[other.m_uTile];
			if (otherTile.m_vTris.empty() || other.m_uDefIndex >= rootState.m_vDefs.size())
				continue;
			CBaseEntity* pOtherEnt = fPadEntity(rootState.m_vDefs[other.m_uDefIndex]);
			const uint8_t uOtherArea = otherTile.m_vTris[0].m_iArea;
			const float flHullOther = uOtherArea == kNavV2AreaCrouch ? TFGame::HULL_DUCK_HEIGHT : TFGame::HULL_HEIGHT;
			for (uint32_t li = 0; li < pad.m_uNodeCount && li < tile.m_vTris.size(); ++li)
			{
				const uint32_t uPadNode = pad.m_uNodeBase + li;
				if (uPadNode >= m_vEdges.size())
					continue;
				const auto& tr = tile.m_vTris[li];
				const auto& ed = m_vEdges[uPadNode];
				const Vector vv[3] = { tr.m_vA, tr.m_vB, tr.m_vC };
				for (int e = 0; e < 3; ++e)
				{
					if (ed.m_uNeighbor[e] != kNavV2NoNode)
						continue;
					const int iSamples = 2;
					for (int s = 0; s < iSamples; ++s)
					{
						const Vector p = vv[e] + (vv[(e + 1) % 3] - vv[e]) * ((float(s) + 0.5f) / float(iSamples));
						Vector vBestQ{};
						uint32_t uBestOtherNode = kNavV2NoNode;
						float flBestD2 = FLT_MAX;
						for (uint32_t oti = 0; oti < other.m_uNodeCount && oti < otherTile.m_vTris.size(); ++oti)
						{
							const ClosestPoint_t cp = ClosestPointOnTriangleXY(otherTile.m_vTris[oti], p.x, p.y);
							if (cp.m_flDist2 < flBestD2)
							{
								flBestD2 = cp.m_flDist2;
								vBestQ = { cp.m_flX, cp.m_flY, cp.m_flZ };
								uBestOtherNode = other.m_uNodeBase + oti;
							}
						}
						if (uBestOtherNode == kNavV2NoNode)
							continue;
						const float flGap = std::sqrt(flBestD2);
						if (flGap > 200.f)
							continue;
						const float flRise = vBestQ.z - p.z;
						// A -> B
						if (std::fabs(flRise) <= m_flStepHeight && flGap <= TFGame::HULL_HALF_WIDTH + 12.f)
						{
							++rt.m_uCandFloors;
							if (fTryStep(p, vBestQ, std::min(flHullPad, flHullOther), pSelfEnt, pOtherEnt))
							{
								fCacheLink(pi, uPadNode, uBestOtherNode, kNavV2LinkStep, p, vBestQ);
								fCacheLink(pi, uBestOtherNode, uPadNode, kNavV2LinkStep, vBestQ, p);
							}
							else
								++rt.m_uDynRejected;
						}
						else if (flRise > m_flStepHeight && flRise <= TFGame::CROUCH_JUMP_REACH + .01f
							&& TFGame::CanJumpAcross(flGap, flRise, kLinkRunSpeed))
						{
							++rt.m_uCandFloors;
							if (fTryJump(p, vBestQ, flRise, pSelfEnt, pOtherEnt))
							{
								const uint8_t uType = flRise > TFGame::JUMP_APEX ? kNavV2LinkDuckJump : kNavV2LinkJump;
								fCacheLink(pi, uPadNode, uBestOtherNode, uType, p, vBestQ);
							}
							else
								++rt.m_uDynRejected;
						}
						if (flRise < -m_flStepHeight && -flRise <= kMaxDrop
							&& TFGame::CanWalkOffAcross(flGap, -flRise, kLinkRunSpeed))
						{
							++rt.m_uCandFloors;
							if (fTryDrop(p, vBestQ, pSelfEnt, pOtherEnt))
								fCacheLink(pi, uPadNode, uBestOtherNode, kNavV2LinkDrop, p, vBestQ);
							else
								++rt.m_uDynRejected;
						}
						// B -> A reverse.
						const float flRiseRev = -flRise;
						if (std::fabs(flRiseRev) <= m_flStepHeight && flGap <= TFGame::HULL_HALF_WIDTH + 12.f)
						{
							++rt.m_uCandFloors;
							if (fTryStep(vBestQ, p, std::min(flHullPad, flHullOther), pSelfEnt, pOtherEnt))
							{
								fCacheLink(pi, uBestOtherNode, uPadNode, kNavV2LinkStep, vBestQ, p);
								fCacheLink(pi, uPadNode, uBestOtherNode, kNavV2LinkStep, p, vBestQ);
							}
							else
								++rt.m_uDynRejected;
						}
						else if (flRiseRev > m_flStepHeight && flRiseRev <= TFGame::CROUCH_JUMP_REACH + .01f
							&& TFGame::CanJumpAcross(flGap, flRiseRev, kLinkRunSpeed))
						{
							++rt.m_uCandFloors;
							if (fTryJump(vBestQ, p, flRiseRev, pSelfEnt, pOtherEnt))
							{
								const uint8_t uType = flRiseRev > TFGame::JUMP_APEX ? kNavV2LinkDuckJump : kNavV2LinkJump;
								fCacheLink(pi, uBestOtherNode, uPadNode, uType, vBestQ, p);
							}
							else
								++rt.m_uDynRejected;
						}
						if (flRiseRev < -m_flStepHeight && -flRiseRev <= kMaxDrop
							&& TFGame::CanWalkOffAcross(flGap, -flRiseRev, kLinkRunSpeed))
						{
							++rt.m_uCandFloors;
							if (fTryDrop(vBestQ, p, pSelfEnt, pOtherEnt))
								fCacheLink(pi, uBestOtherNode, uPadNode, kNavV2LinkDrop, vBestQ, p);
							else
								++rt.m_uDynRejected;
						}
					}
				}
			}
		}
		pad.m_bLinksDirty = false;
	}

	// Replay retained cached links, then internal pad triangle adjacency.
	auto fLinkEndpointValid = [&](uint32_t uNode) -> bool
	{
		if (uNode >= m_uNodeCount || uNode >= m_vNodeKeep.size() || !m_vNodeKeep[uNode])
			return false;
		const int iPad = fPadOfNode(uNode);
		return iPad < 0 || rt.m_vPads[size_t(iPad)].m_bValid;
	};
	for (size_t pi = 0; pi < rt.m_vPads.size(); ++pi)
	{
		const auto& pad = rt.m_vPads[pi];
		if (!pad.m_bValid)
			continue;
		for (const auto& l : pad.m_vLinks)
		{
			if (!fLinkEndpointValid(l.m_uFrom) || !fLinkEndpointValid(l.m_uTo))
				continue;
			fAddArc(l.m_uFrom, l.m_uTo, l.m_iType, l.m_vFrom, l.m_vTo, true);
		}
	}
	for (size_t pi = 0; pi < rt.m_vPads.size(); ++pi)
	{
		const auto& pad = rt.m_vPads[pi];
		if (!pad.m_bValid || pad.m_uTile >= m_vTiles.size())
			continue;
		const auto& tile = m_vTiles[pad.m_uTile];
		for (uint32_t li = 0; li < pad.m_uNodeCount && li < tile.m_vTris.size(); ++li)
		{
			const uint32_t uNode = pad.m_uNodeBase + li;
			if (uNode >= m_vEdges.size())
				continue;
			const auto& tr = tile.m_vTris[li];
			const auto& ed = m_vEdges[uNode];
			const Vector vv[3] = { tr.m_vA, tr.m_vB, tr.m_vC };
			for (int e = 0; e < 3; ++e)
			{
				const uint32_t uNb = ed.m_uNeighbor[e];
				if (uNb == kNavV2NoNode || fPadOfNode(uNb) < 0)
					continue;
				const Vector d = vv[(e + 1) % 3] - vv[e];
				constexpr float kPortalScale = 1.f / 65535.f;
				Vector left = vv[e] + d * (ed.m_uPortalStart[e] * kPortalScale);
				Vector right = vv[e] + d * (ed.m_uPortalEnd[e] * kPortalScale);
				const Vector& vOpp = vv[(e + 2) % 3];
				if ((right.x - left.x) * (vOpp.y - left.y) - (right.y - left.y) * (vOpp.x - left.x) > 0.f)
					std::swap(left, right);
				fAddArc(uNode, uNb, 0, left, right, false);
			}
		}
	}

	// Directed connectivity overlay: pad nodes 0..padCount-1, static comps after.
	// Always allocate the pad slots, even with zero external edges, so an
	// occupied isolated pad remains internally routable.
	int iOverlayNodes = int(rt.m_vPads.size());
	if (!vConns.empty())
	{
		auto fCompNode = [&](uint32_t uComp) -> int
		{
			auto it = rt.m_mCompNode.find(uComp);
			if (it != rt.m_mCompNode.end())
				return int(it->second);
			const uint32_t uId = uint32_t(iOverlayNodes++);
			rt.m_mCompNode.emplace(uComp, uId);
			return int(uId);
		};
		for (const auto& c : vConns)
		{
			if (c.m_iPadA >= 0 && c.m_iPadB < 0)
				fCompNode(c.m_uCompB);
			else if (c.m_iPadA < 0 && c.m_iPadB >= 0)
				fCompNode(c.m_uCompA);
		}
		rt.m_vOverlayAdj.assign(size_t(iOverlayNodes), {});
		auto fAddOverlay = [&](int a, int b)
		{
			if (a < 0 || b < 0 || a == b)
				return;
			auto& adj = rt.m_vOverlayAdj[size_t(a)];
			if (std::find(adj.begin(), adj.end(), uint32_t(b)) == adj.end())
				adj.push_back(uint32_t(b));
		};
		for (const auto& c : vConns)
		{
			if (c.m_iPadA >= 0 && c.m_iPadB >= 0)
				fAddOverlay(c.m_iPadA, c.m_iPadB);
			else if (c.m_iPadA >= 0)
				fAddOverlay(c.m_iPadA, fCompNode(c.m_uCompB));
			else if (c.m_iPadB >= 0)
				fAddOverlay(fCompNode(c.m_uCompA), c.m_iPadB);
		}
	}
	else
		rt.m_vOverlayAdj.assign(size_t(iOverlayNodes), {});
	return true;
}

void CNavEngineV2::BuildNodeLookup()
{
	m_vNodeTile.assign(m_uNodeCount, kNavV2NoIndex);
	m_vNodeTri.assign(m_uNodeCount, kNavV2NoIndex);
	for (uint32_t ti = 0; ti < uint32_t(m_vTiles.size()); ++ti)
	{
		const auto& tile = m_vTiles[ti];
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			const uint32_t uNode = tile.m_uNodeBase + i;
			m_vNodeTile[uNode] = uint16_t(ti);
			m_vNodeTri[uNode] = uint16_t(i);
		}
	}
}

void CNavEngineV2::BuildIntraTileAdjacency()
{
	for (auto& tile : m_vTiles)
	{
		const int iNT = int(tile.m_vTris.size());
		if (iNT <= 0)
			continue;
		std::unordered_map<uint64_t, uint32_t> mVertIds;
		mVertIds.reserve(size_t(iNT) * 3);
		std::vector<std::array<uint32_t, 3>> vTriVerts;
		vTriVerts.resize(size_t(iNT));
		auto fGetVid = [&](const Vector& v) -> uint32_t
		{
			const uint64_t uKey = VertexKey(v);
			auto it = mVertIds.find(uKey);
			if (it != mVertIds.end())
				return it->second;
			const uint32_t uNew = uint32_t(mVertIds.size());
			mVertIds.emplace(uKey, uNew);
			return uNew;
		};
		for (int i = 0; i < iNT; ++i)
		{
			const auto& tr = tile.m_vTris[size_t(i)];
			vTriVerts[size_t(i)] = { fGetVid(tr.m_vA), fGetVid(tr.m_vB), fGetVid(tr.m_vC) };
		}
		std::unordered_map<uint64_t, uint32_t> mEdges;
		mEdges.reserve(size_t(iNT) * 3);
		for (int i = 0; i < iNT; ++i)
		{
			for (int e = 0; e < 3; ++e)
			{
				const uint32_t ua = vTriVerts[size_t(i)][size_t(e)];
				const uint32_t ub = vTriVerts[size_t(i)][size_t((e + 1) % 3)];
				if (ua == ub)
					continue;
				const uint32_t ulo = std::min(ua, ub), uhi = std::max(ua, ub);
				const uint64_t uKey = (uint64_t(ulo) << 32) | uint64_t(uhi);
				const uint32_t uPack = uint32_t(i * 3 + e);
				auto it = mEdges.find(uKey);
				if (it == mEdges.end())
				{
					mEdges.emplace(uKey, uPack);
				}
				else
				{
					const uint32_t uOther = it->second;
					const int j = int(uOther / 3);
					const int ej = int(uOther % 3);
					if (j == i)
						continue;
					NavV2Edge_t& tA = m_vEdges[tile.m_uNodeBase + uint32_t(i)];
					NavV2Edge_t& tB = m_vEdges[tile.m_uNodeBase + uint32_t(j)];
					if (tA.m_uNeighbor[e] == kNavV2NoNode && tB.m_uNeighbor[size_t(ej)] == kNavV2NoNode)
					{
						tA.m_uNeighbor[e] = tile.m_uNodeBase + uint32_t(j);
						tB.m_uNeighbor[size_t(ej)] = tile.m_uNodeBase + uint32_t(i);
					}
				}
			}
		}
	}
}

void CNavEngineV2::BuildSeamAdjacency(std::vector<NavV2Link_t>* jumps)
{
	struct SeamEdge_t
	{
		uint32_t m_uTile = 0;
		uint32_t m_uTri = 0;
		uint32_t m_uEdge = 0;
		float m_flLo = 0.f;
		float m_flHi = 0.f;
		float m_flZAtLo = 0.f;
		float m_flZAtHi = 0.f;
		std::vector<std::pair<float, float>> occupied;
	};
	// Key = boundary grid line index; tile right edge at line (tx+1), left edge at line tx.
	std::unordered_map<int, std::vector<SeamEdge_t>> mRight, mLeft, mTop, mBottom;
	constexpr float kTol = 2.5f;
	for (uint32_t ti = 0; ti < uint32_t(m_vTiles.size()); ++ti)
	{
		const auto& tile = m_vTiles[ti];
		if (tile.m_iTx >= kAttachedPadTileTx)
			continue;
		const float flMinX = float(tile.m_iTx) * kTileWorld;
		const float flMaxX = float(tile.m_iTx + 1) * kTileWorld;
		const float flMinY = float(tile.m_iTy) * kTileWorld;
		const float flMaxY = float(tile.m_iTy + 1) * kTileWorld;
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			const auto& tr = tile.m_vTris[i];
			const auto& edge = m_vEdges[tile.m_uNodeBase + i];
			for (uint32_t e = 0; e < 3; ++e)
			{
				if (edge.m_uNeighbor[e] != kNavV2NoNode)
					continue;
				const Vector& a = e == 0 ? tr.m_vA : (e == 1 ? tr.m_vB : tr.m_vC);
				const Vector& b = e == 0 ? tr.m_vB : (e == 1 ? tr.m_vC : tr.m_vA);
				// Vertical X seam (edge along Y at constant X).
				if (std::fabs(a.x - b.x) <= kTol)
				{
					if (std::fabs(a.x - flMaxX) <= kTol)
					{
						SeamEdge_t se;
						se.m_uTile = ti; se.m_uTri = i; se.m_uEdge = e;
						se.m_flLo = std::min(a.y, b.y); se.m_flHi = std::max(a.y, b.y);
						if (a.y <= b.y) { se.m_flZAtLo = a.z; se.m_flZAtHi = b.z; }
						else { se.m_flZAtLo = b.z; se.m_flZAtHi = a.z; }
						if (se.m_flHi - se.m_flLo > 1.f)
							mRight[tile.m_iTx + 1].push_back(se);
					}
					if (std::fabs(a.x - flMinX) <= kTol)
					{
						SeamEdge_t se;
						se.m_uTile = ti; se.m_uTri = i; se.m_uEdge = e;
						se.m_flLo = std::min(a.y, b.y); se.m_flHi = std::max(a.y, b.y);
						if (a.y <= b.y) { se.m_flZAtLo = a.z; se.m_flZAtHi = b.z; }
						else { se.m_flZAtLo = b.z; se.m_flZAtHi = a.z; }
						if (se.m_flHi - se.m_flLo > 1.f)
							mLeft[tile.m_iTx].push_back(se);
					}
				}
				// Horizontal Y seam (edge along X at constant Y).
				if (std::fabs(a.y - b.y) <= kTol)
				{
					if (std::fabs(a.y - flMaxY) <= kTol)
					{
						SeamEdge_t se;
						se.m_uTile = ti; se.m_uTri = i; se.m_uEdge = e;
						se.m_flLo = std::min(a.x, b.x); se.m_flHi = std::max(a.x, b.x);
						if (a.x <= b.x) { se.m_flZAtLo = a.z; se.m_flZAtHi = b.z; }
						else { se.m_flZAtLo = b.z; se.m_flZAtHi = a.z; }
						if (se.m_flHi - se.m_flLo > 1.f)
							mTop[tile.m_iTy + 1].push_back(se);
					}
					if (std::fabs(a.y - flMinY) <= kTol)
					{
						SeamEdge_t se;
						se.m_uTile = ti; se.m_uTri = i; se.m_uEdge = e;
						se.m_flLo = std::min(a.x, b.x); se.m_flHi = std::max(a.x, b.x);
						if (a.x <= b.x) { se.m_flZAtLo = a.z; se.m_flZAtHi = b.z; }
						else { se.m_flZAtLo = b.z; se.m_flZAtHi = a.z; }
						if (se.m_flHi - se.m_flLo > 1.f)
							mBottom[tile.m_iTy].push_back(se);
					}
				}
			}
		}
	}

	auto fMatch = [&](std::vector<SeamEdge_t>& vA, std::vector<SeamEdge_t>& vB, int axis)
	{
		const float fStepLimit = m_flStepHeight + kCellHeight;
		struct Cand_t { int a; int b; float lo, hi; };
		auto height = [](const SeamEdge_t& e, float x)
		{
			return std::lerp(e.m_flZAtLo, e.m_flZAtHi, (x - e.m_flLo) / (e.m_flHi - e.m_flLo));
		};
		std::vector<Cand_t> vCands;
		for (int ia = 0; ia < int(vA.size()); ++ia)
		{
			const auto& ea = vA[size_t(ia)];
			for (int ib = 0; ib < int(vB.size()); ++ib)
			{
				const auto& eb = vB[size_t(ib)];
				const float lo = std::max(ea.m_flLo, eb.m_flLo);
				const float hi = std::min(ea.m_flHi, eb.m_flHi);
				const float ov = hi - lo;
				// Portals already describe eroded player-center space; one voxel can be a valid doorway half.
				if (ov < kCellSize)
					continue;
				// Height difference is linear. Clip both signs, including crossing ramps.
				const float d0 = height(ea, lo) - height(eb, lo);
				const float d1 = height(ea, hi) - height(eb, hi);
				float start = lo, end = hi;
				for (float limit : { kDropThreshold, fStepLimit })
				{
					if (std::min(d0, d1) > limit || std::max(d0, d1) < -limit)
					{
						end = start;
						break;
					}
					if (std::fabs(d0) > limit)
						start = lo + ov * ((std::copysign(limit, d0) - d0) / (d1 - d0));
					if (std::fabs(d1) > limit)
						end = lo + ov * ((std::copysign(limit, d1) - d0) / (d1 - d0));
					if (jumps && limit == kDropThreshold && end - start >= 8.f)
					{
						// For a jump-only seam, probe inside both triangles at the centre
						// of the reachable interval. A walk portal takes priority below.
						const float mid = (start + end) * 0.5f;
						if (std::fabs(height(ea, mid) - height(eb, mid)) <= fStepLimit)
							continue;
						auto sample = [&](const SeamEdge_t& edge, float offset)
						{
							const auto& tri = m_vTiles[edge.m_uTile].m_vTris[edge.m_uTri];
							Vector q = edge.m_uEdge == 0 ? tri.m_vA : (edge.m_uEdge == 1 ? tri.m_vB : tri.m_vC);
							q[axis] = mid;
							q[1 - axis] += offset;
							const auto p = ClosestPointOnTriangleXY(tri, q.x, q.y);
							return Vector(p.m_flX, p.m_flY, p.m_flZ);
						};
						jumps->push_back({ m_vTiles[ea.m_uTile].m_uNodeBase + ea.m_uTri,
							m_vTiles[eb.m_uTile].m_uNodeBase + eb.m_uTri, sample(ea, -12.f), sample(eb, 12.f), kNavV2LinkJump });
					}
				}
				if (end - start >= kCellSize)
					vCands.push_back({ ia, ib, start, end });
			}
		}
		std::sort(vCands.begin(), vCands.end(), [](const Cand_t& x, const Cand_t& y)
		{
			if (x.hi - x.lo != y.hi - y.lo) return x.hi - x.lo > y.hi - y.lo;
			return std::tie(x.a, x.b, x.lo, x.hi) < std::tie(y.a, y.b, y.lo, y.hi);
		});
		for (const auto& c : vCands)
		{
			auto& ea = vA[size_t(c.a)];
			auto& eb = vB[size_t(c.b)];
			std::vector<std::pair<float, float>> available{ {c.lo, c.hi} };
			for (const auto* edge : { &ea, &eb })
				for (const auto& [lo, hi] : edge->occupied)
				{
					std::vector<std::pair<float, float>> remaining;
					for (const auto& [a, b] : available)
					{
						if (hi <= a || lo >= b) remaining.emplace_back(a, b);
						else
						{
							if (lo - a >= kCellSize) remaining.emplace_back(a, lo);
							if (b - hi >= kCellSize) remaining.emplace_back(hi, b);
						}
					}
					available = std::move(remaining);
				}
			for (const auto& [lo, hi] : available)
			{
				ea.occupied.emplace_back(lo, hi);
				eb.occupied.emplace_back(lo, hi);
				for (const auto* edge : { &ea, &eb })
				{
					const auto& tri = m_vTiles[edge->m_uTile].m_vTris[edge->m_uTri];
					const uint32_t from = m_vTiles[edge->m_uTile].m_uNodeBase + edge->m_uTri;
					const auto& other = edge == &ea ? eb : ea;
					const uint32_t to = m_vTiles[other.m_uTile].m_uNodeBase + other.m_uTri;
					auto& edgeData = m_vEdges[from];
					const Vector* verts[] = { &tri.m_vA, &tri.m_vB, &tri.m_vC };
					const auto e = edge->m_uEdge;
					const float a = (*verts[e])[axis], b = (*verts[(e + 1) % 3])[axis];
					auto fQuantize = [](float flFraction)
					{
						return uint16_t(std::lround(std::clamp(flFraction, 0.f, 1.f) * 65535.f));
					};
					const uint16_t start = fQuantize(((a < b ? lo : hi) - a) / (b - a));
					const uint16_t end = fQuantize(((a < b ? hi : lo) - a) / (b - a));
					if (edgeData.m_uNeighbor[e] == kNavV2NoNode)
					{
						edgeData.m_uNeighbor[e] = to;
						edgeData.m_uPortalStart[e] = start;
						edgeData.m_uPortalEnd[e] = end;
					}
					else m_vExtraWalkPortals.push_back({ from, to, uint8_t(e), start, end });
				}
			}
		}
	};

	for (auto& [line, vR] : mRight)
	{
		auto it = mLeft.find(line);
		if (it != mLeft.end())
			fMatch(vR, it->second, 1);
	}
	for (auto& [line, vT] : mTop)
	{
		auto it = mBottom.find(line);
		if (it != mBottom.end())
			fMatch(vT, it->second, 0);
	}
	std::sort(m_vExtraWalkPortals.begin(), m_vExtraWalkPortals.end(), [](const WalkPortal_t& a, const WalkPortal_t& b)
	{
		return std::tie(a.from, a.edge, a.start, a.end, a.to) < std::tie(b.from, b.edge, b.start, b.end, b.to);
	});
}

void CNavEngineV2::BuildSpatialGrid()
{
	if (m_uNodeCount == 0)
		return;
	float flMinX = FLT_MAX, flMinY = FLT_MAX, flMaxX = -FLT_MAX, flMaxY = -FLT_MAX;
	for (const auto& tile : m_vTiles)
	{
		if (tile.m_iTx >= kAttachedPadTileTx)
			continue;
		for (const auto& tr : tile.m_vTris)
		{
			flMinX = std::min({ flMinX, tr.m_vA.x, tr.m_vB.x, tr.m_vC.x });
			flMinY = std::min({ flMinY, tr.m_vA.y, tr.m_vB.y, tr.m_vC.y });
			flMaxX = std::max({ flMaxX, tr.m_vA.x, tr.m_vB.x, tr.m_vC.x });
			flMaxY = std::max({ flMaxY, tr.m_vA.y, tr.m_vB.y, tr.m_vC.y });
		}
	}
	if (flMaxX < flMinX)
		return;
	m_flSpatialMinX = flMinX - 1.f;
	m_flSpatialMinY = flMinY - 1.f;
	m_iSpatialW = std::max(1, int(std::floor((flMaxX - m_flSpatialMinX) / kSpatialCell)) + 1);
	m_iSpatialH = std::max(1, int(std::floor((flMaxY - m_flSpatialMinY) / kSpatialCell)) + 1);
	if (m_iSpatialW > 2048 || m_iSpatialH > 2048)
		return;
	const size_t uCells = size_t(m_iSpatialW) * size_t(m_iSpatialH);
	m_vSpatialOffsets.assign(uCells + 1, 0);
	auto fCellRange = [&](const NavV2Tri_t& tr, int& x0, int& y0, int& x1, int& y1)
	{
		const float flTMinX = std::min({ tr.m_vA.x, tr.m_vB.x, tr.m_vC.x });
		const float flTMaxX = std::max({ tr.m_vA.x, tr.m_vB.x, tr.m_vC.x });
		const float flTMinY = std::min({ tr.m_vA.y, tr.m_vB.y, tr.m_vC.y });
		const float flTMaxY = std::max({ tr.m_vA.y, tr.m_vB.y, tr.m_vC.y });
		x0 = std::clamp(int(std::floor((flTMinX - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		y0 = std::clamp(int(std::floor((flTMinY - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
		x1 = std::clamp(int(std::floor((flTMaxX - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		y1 = std::clamp(int(std::floor((flTMaxY - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
	};
	for (const auto& tile : m_vTiles)
	{
		if (tile.m_iTx >= kAttachedPadTileTx)
			continue;
		for (const auto& tr : tile.m_vTris)
		{
			int x0, y0, x1, y1;
			fCellRange(tr, x0, y0, x1, y1);
			for (int y = y0; y <= y1; ++y)
				for (int x = x0; x <= x1; ++x)
					m_vSpatialOffsets[size_t(y) * m_iSpatialW + size_t(x) + 1]++;
		}
	}
	for (size_t i = 0; i < uCells; ++i)
		m_vSpatialOffsets[i + 1] += m_vSpatialOffsets[i];
	m_vSpatialNodes.assign(m_vSpatialOffsets[uCells], kNavV2NoNode);
	std::vector<uint32_t> vCursor(m_vSpatialOffsets.begin(), m_vSpatialOffsets.end() - 1);
	for (uint32_t ti = 0; ti < uint32_t(m_vTiles.size()); ++ti)
	{
		const auto& tile = m_vTiles[ti];
		if (tile.m_iTx >= kAttachedPadTileTx)
			continue;
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			int x0, y0, x1, y1;
			fCellRange(tile.m_vTris[i], x0, y0, x1, y1);
			const uint32_t uNode = tile.m_uNodeBase + i;
			for (int y = y0; y <= y1; ++y)
				for (int x = x0; x <= x1; ++x)
				{
					const size_t uCell = size_t(y) * m_iSpatialW + size_t(x);
					m_vSpatialNodes[vCursor[uCell]++] = uNode;
				}
		}
	}
}

bool CNavEngineV2::QueryNearestSurface(float flX, float flY, float flMinZ, float flMaxZ, float flRadiusXY,
	uint32_t uIgnoreNode, uint32_t& uOutNode, Vector& vOutPoint, float& flOutDistXY,
	std::span<const NavV2Floor_t> floors, bool bOnlyKept) const
{
	const auto* pAttached = m_pAttachedRuntime.get();
	const bool bHasAttached = pAttached && !pAttached->m_vPads.empty();
	if ((m_iSpatialW <= 0 || m_iSpatialH <= 0 || m_vSpatialOffsets.empty()) && !bHasAttached)
		return false;
	const float flR2 = flRadiusXY * flRadiusXY;
	const float flIdealZ = (flMinZ + flMaxZ) * 0.5f;
	float flBest2 = flR2 + 1.f;
	float flBestDz = FLT_MAX;
	bool bFound = false;
	auto fIsAttachedNode = [&](uint32_t uNode) -> bool
	{
		if (!bHasAttached)
			return false;
		for (const auto& pad : pAttached->m_vPads)
			if (uNode >= pad.m_uNodeBase && uNode < pad.m_uNodeBase + pad.m_uNodeCount)
				return true;
		return false;
	};
	auto fConsider = [&](uint32_t uNode)
	{
		if (uNode == uIgnoreNode || uNode >= m_vNodeTile.size())
			return;
		if ((bOnlyKept || fIsAttachedNode(uNode)) && (uNode >= m_vNodeKeep.size() || !m_vNodeKeep[uNode]))
			return;
		const uint32_t uTile = m_vNodeTile[uNode];
		const uint32_t uTri = m_vNodeTri[uNode];
		if (uTile >= m_vTiles.size() || uTri >= m_vTiles[uTile].m_vTris.size())
			return;
		const ClosestPoint_t cp = ClosestPointOnTriangleXY(m_vTiles[uTile].m_vTris[uTri], flX, flY);
		if (cp.m_flZ > flMaxZ)
			return;
		Vector point{ cp.m_flX, cp.m_flY, cp.m_flZ };
		if (!floors.empty()) point.z = NavV2FloorHeight(point, floors);
		if (point.z < flMinZ || point.z > flMaxZ)
			return;
		const float flDz = std::fabs(point.z - flIdealZ);
		const float flEps = 1e-3f;
		const bool bBetter = cp.m_flDist2 < flBest2 - flEps
			|| (std::fabs(cp.m_flDist2 - flBest2) <= flEps && flDz < flBestDz - flEps);
		if (!bBetter)
			return;
		flBest2 = cp.m_flDist2;
		flBestDz = flDz;
		uOutNode = uNode;
		vOutPoint = point;
		bFound = true;
	};
	if (bHasAttached)
	{
		for (const auto& pad : pAttached->m_vPads)
			for (uint32_t n = pad.m_uNodeBase; n < pad.m_uNodeBase + pad.m_uNodeCount; ++n)
				fConsider(n);
	}
	if (m_iSpatialW > 0 && m_iSpatialH > 0 && !m_vSpatialOffsets.empty())
	{
		const int x0 = std::clamp(int(std::floor((flX - flRadiusXY - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		const int x1 = std::clamp(int(std::floor((flX + flRadiusXY - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		const int y0 = std::clamp(int(std::floor((flY - flRadiusXY - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
		const int y1 = std::clamp(int(std::floor((flY + flRadiusXY - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
		for (int y = y0; y <= y1; ++y)
		{
			for (int x = x0; x <= x1; ++x)
			{
				const size_t uCell = size_t(y) * m_iSpatialW + size_t(x);
				const uint32_t uBeg = m_vSpatialOffsets[uCell];
				const uint32_t uEnd = m_vSpatialOffsets[uCell + 1];
				for (uint32_t k = uBeg; k < uEnd; ++k)
					fConsider(m_vSpatialNodes[k]);
			}
		}
	}
	if (bFound)
		flOutDistXY = std::sqrt(std::max(0.f, flBest2));
	return bFound;
}

bool CNavEngineV2::IsDirectNeighbor(uint32_t uFrom, uint32_t uTo) const
{
	if (uFrom >= m_vNodeTile.size() || uTo >= m_vNodeTile.size() || uFrom >= m_vEdges.size())
		return false;
	bool found = false;
	ForEachWalkPortal(uFrom, [&](uint32_t to, uint8_t, uint16_t, uint16_t) { found |= to == uTo; });
	return found;
}

void CNavEngineV2::GenerateOffMeshLinks(const std::vector<NavV2Link_t>& seamJumps)
{
	m_vLinks.clear();
	if (m_uNodeCount == 0)
		return;
	std::unordered_set<uint64_t> setLinks;
	setLinks.reserve(8192);

	// The engine's static trace excludes brush entities. Sweep the player hull
	// separately against the same fixed panels used in the heightfield.
	auto hitsPane = [&](const Vector& a, const Vector& b)
	{
		for (const auto& pane : m_vPanes)
		{
			const Vector lo = pane.mins - Vector(24.f, 24.f, 62.f);
			const Vector hi = pane.maxs + Vector(24.f, 24.f, 0.f);
			float enter = 0.f, leave = 1.f;
			for (int axis = 0; axis < 3 && enter <= leave; ++axis)
			{
				const float delta = b[axis] - a[axis];
				if (std::fabs(delta) < 1e-6f)
				{
					if (a[axis] <= lo[axis] || a[axis] >= hi[axis])
						leave = -1.f;
					continue;
				}
				const float t0 = (lo[axis] - a[axis]) / delta, t1 = (hi[axis] - a[axis]) / delta;
				enter = std::max(enter, std::min(t0, t1));
				leave = std::min(leave, std::max(t0, t1));
			}
			if (enter < leave)
				return true;
		}
		return false;
	};
	auto hitsStaticSolid = [&](const Vector& a, const Vector& b)
	{
		if (!m_pBake)
			return false;
		for (const auto& solid : m_pBake->m_vStaticSolids)
		{
			const Vector lo = solid.mins - Vector(24.f, 24.f, 62.f);
			const Vector hi = solid.maxs + Vector(24.f, 24.f, 0.f);
			float enter = 0.f, leave = 1.f;
			for (int axis = 0; axis < 3 && enter <= leave; ++axis)
			{
				const float delta = b[axis] - a[axis];
				if (std::fabs(delta) < 1e-6f)
				{
					if (a[axis] <= lo[axis] || a[axis] >= hi[axis])
						leave = -1.f;
					continue;
				}
				const float t0 = (lo[axis] - a[axis]) / delta, t1 = (hi[axis] - a[axis]) / delta;
				enter = std::max(enter, std::min(t0, t1));
				leave = std::min(leave, std::max(t0, t1));
			}
			if (enter < leave)
				return true;
		}
		return false;
	};
	auto fWants = [&](uint32_t uFrom, uint32_t uTo, uint8_t uType, const Vector& a, const Vector& b) -> bool
	{
		if (uFrom == uTo || uFrom >= m_uNodeCount || uTo >= m_uNodeCount || IsDirectNeighbor(uFrom, uTo))
			return false;
		if (m_vLinks.size() >= kMaxLinks)
			return false;
		const uint64_t uKey = (uint64_t(uFrom) << 32) | uint64_t(uTo);
		if (setLinks.contains(uKey))
			return false;
		if (uType == kNavV2LinkDrop)
		{
			const Vector corner(b.x, b.y, a.z);
			return !hitsPane(a, corner) && !hitsPane(corner, b)
				&& !hitsStaticSolid(a, corner) && !hitsStaticSolid(corner, b);
		}
		return !hitsPane(a, b) && !hitsPane(a + Vector(0,0,24), b + Vector(0,0,24))
			&& !hitsStaticSolid(a, b) && !hitsStaticSolid(a + Vector(0,0,24), b + Vector(0,0,24));
	};
	#include "NavV2Spans.inl"
	auto fCommit = [&](uint32_t uFrom, uint32_t uTo, uint8_t uType, const Vector& a, const Vector& b)
	{
		NavV2Link_t l;
		l.m_uFrom = uFrom;
		l.m_uTo = uTo;
		l.m_iType = uType;
		l.m_vFrom = a;
		l.m_vTo = b;
		if (!buildSpan(l)) return;
		setLinks.insert((uint64_t(uFrom) << 32) | uint64_t(uTo));
		m_vLinks.push_back(l);
	};

	for (const auto& link : seamJumps)
	{
		const auto& a = link.m_vFrom;
		const auto& b = link.m_vTo;
		const float rise = std::fabs(a.z - b.z);
		const float gap = std::hypot(a.x - b.x, a.y - b.y);
		if (rise <= m_flStepHeight + kCellHeight || rise > TFGame::CROUCH_JUMP_REACH + .01f || gap < 4.f
			|| IsDirectNeighbor(link.m_uFrom, link.m_uTo))
			continue;
		const float z = std::max(a.z, b.z);
		const Vector topA(a.x, a.y, z), topB(b.x, b.y, z);
		if (hitsPane(topA, topB) || hitsStaticSolid(topA, topB) || (a.z < z && !NavV2TraceClear(a, topA))
			|| !NavV2TraceClear(topA, topB) || (b.z < z && !NavV2TraceClear(topB, b)))
			continue;
		if (fWants(link.m_uFrom, link.m_uTo, kNavV2LinkJump, a, b))
			fCommit(link.m_uFrom, link.m_uTo, kNavV2LinkJump, a, b);
		if (fWants(link.m_uTo, link.m_uFrom, kNavV2LinkJump, b, a))
			fCommit(link.m_uTo, link.m_uFrom, kNavV2LinkJump, b, a);
	}
	static constexpr float s_aProbeDists[] = { 18.f, 32.f, 48.f, 68.f, 92.f, 120.f, 152.f, 188.f, 228.f, 272.f, 320.f, 370.f };

	for (uint32_t ti = 0; ti < uint32_t(m_vTiles.size()); ++ti)
	{
		const auto& tile = m_vTiles[ti];
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			const auto& tr = tile.m_vTris[i];
			const uint32_t uFrom = tile.m_uNodeBase + i;
			const Vector vCentroid = (tr.m_vA + tr.m_vB + tr.m_vC) / 3.f;
			for (int e = 0; e < 3; ++e)
			{
				ForEachUncoveredEdgeFragment(uFrom, uint8_t(e), [&](const Vector& va, const Vector& vb)
				{
					const float flDX = vb.x - va.x, flDY = vb.y - va.y;
					const float flLen = std::sqrt(flDX * flDX + flDY * flDY);
					if (flLen < 4.f)
						return;
					const Vector vMid = (va + vb) * 0.5f;
					// True edge outward normal: perpendicular to the edge, pointing away
					// from the triangle centroid (vMid - vCentroid is not perpendicular
					// on long skinny triangles).
					float flOutX = -flDY, flOutY = flDX;
					if ((vMid.x - vCentroid.x) * flOutX + (vMid.y - vCentroid.y) * flOutY < 0.f)
					{
						flOutX = -flOutX;
						flOutY = -flOutY;
					}
					flOutX /= flLen;
					flOutY /= flLen;
					const int iSamples = std::max(1, int(std::ceil(flLen / 24.f)));
					for (int s = 0; s < iSamples; ++s)
					{
						const float t = (float(s) + 0.5f) / float(iSamples);
						const Vector p = va + (vb - va) * t;
						for (float flDist : s_aProbeDists)
						{
							const float qx = p.x + flOutX * flDist;
							const float qy = p.y + flOutY * flDist;
							uint32_t uTo = kNavV2NoNode;
							Vector vHit = {};
							float flHitDist = 0.f;
							if (!QueryNearestSurface(qx, qy, p.z - kMaxDrop, p.z + kDropThreshold + 8.f, 24.f, uFrom, uTo, vHit, flHitDist))
								continue;
							if (IsDirectNeighbor(uFrom, uTo))
								break;
							const float flDrop = p.z - vHit.z;
							const float flGap = std::sqrt((vHit.x - p.x) * (vHit.x - p.x) + (vHit.y - p.y) * (vHit.y - p.y));
							if (flDrop > kDropThreshold)
							{
								// A walking drop only carries horizontal momentum for the fall
								// time. Longer gaps are pits/chasms, not drop links: the hull
								// would fall into the hole instead of reaching the landing.
								const float flMaxReach = kLinkRunSpeed * std::sqrt(2.f * flDrop / TFGame::GRAVITY) + 48.f;
								if (flGap > flMaxReach)
									continue;
								if (fWants(uFrom, uTo, kNavV2LinkDrop, p, vHit) && NavV2TraceClearDrop(p, vHit))
								{
									// Drops land on a point of the lower surface; no target
									// boundary-edge overlap is required.
									NavV2Link_t l;
									l.m_uFrom = uFrom;
									l.m_uTo = uTo;
									l.m_iType = kNavV2LinkDrop;
									// Keep the exact departure tested above; the rest of the edge is unvalidated.
									l.m_vFrom = p;
									l.m_vTo = vHit;
									l.fromHalf = {};
									l.toHalf = {};
									setLinks.insert((uint64_t(uFrom) << 32) | uint64_t(uTo));
									m_vLinks.push_back(l);
									break;
								}
								// Rim hull overlaps the upper floor at short probes; try
								// further out over the opening instead of stopping here.
								continue;
							}
							if (flDrop >= -TFGame::CROUCH_JUMP_REACH && flDrop <= TFGame::CROUCH_JUMP_REACH && flGap >= 8.f && flDist <= 152.f)
							{
								const bool bFwd = fWants(uFrom, uTo, kNavV2LinkJump, p, vHit);
								const bool bRev = fWants(uTo, uFrom, kNavV2LinkJump, vHit, p);
								if (bFwd || bRev)
								{
									if (bFwd) fCommit(uFrom, uTo, kNavV2LinkJump, p, vHit);
									if (bRev) fCommit(uTo, uFrom, kNavV2LinkJump, vHit, p);
								}
								break;
							}
							// Hit higher geometry or a non-jumpable ledge: stop probing outward.
							break;
						}
					}
				});
			}
		}
	}
}

void CNavEngineV2::PruneComponents()
{
	m_vNodeComp.assign(m_uNodeCount, 0);
	m_vCompKeep.clear();
	m_vCompArea.clear();
	m_uComponentCount = 0;
	m_uKeptComponents = 0;
	m_uKeptNodes = 0;
	m_iKeptTris = 0;
	m_iKeptDrops = 0;
	m_iKeptJumps = 0;
	if (m_uNodeCount == 0)
		return;

	Dsu_t dsu(m_uNodeCount);
	size_t portalCursor = 0;
	for (const auto& tile : m_vTiles)
	{
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			const uint32_t uNode = tile.m_uNodeBase + i;
			ForEachWalkPortal(uNode, [&](uint32_t uN, uint8_t, uint16_t, uint16_t)
			{
				if (uN != kNavV2NoNode && uN < m_uNodeCount)
					dsu.Unite(uNode, uN);
			}, &portalCursor);
		}
	}
	for (const auto& l : m_vLinks)
	{
		// Undirected for component IDs: drop-accessible roofs belong to the main arena.
		if (l.m_uFrom < m_uNodeCount && l.m_uTo < m_uNodeCount)
			dsu.Unite(l.m_uFrom, l.m_uTo);
	}

	std::unordered_map<uint32_t, uint32_t> mRootToComp;
	mRootToComp.reserve(m_uNodeCount);
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		const uint32_t r = dsu.Find(n);
		auto [it, bInserted] = mRootToComp.emplace(r, uint32_t(mRootToComp.size()));
		m_vNodeComp[n] = it->second;
	}
	m_uComponentCount = uint32_t(mRootToComp.size());
	std::vector<double> vArea(size_t(m_uComponentCount), 0.0);
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		const uint32_t uTile = m_vNodeTile[n];
		vArea[m_vNodeComp[n]] += double(TriAreaXY(m_vTiles[uTile].m_vTris[m_vNodeTri[n]]));
	}
	m_vCompArea.resize(size_t(m_uComponentCount));
	for (size_t c = 0; c < m_uComponentCount; ++c)
		m_vCompArea[c] = uint32_t(std::min(double(UINT32_MAX), vArea[c]));

	std::vector<int> vScore(size_t(m_uComponentCount), 0);
	std::vector<uint32_t> vSeedNodes;
	vSeedNodes.reserve(m_vSpawns.size() + m_vAnchors.size());
	int iTotalScore = 0;
	int iAnchorsSnapped = 0;
	auto fSnapNode = [&](const Vector& pos, uint32_t& uNode) -> bool
	{
		Vector vPoint = {};
		float flDist = 0.f;
		return QueryNearestSurface(pos.x, pos.y, pos.z - 96.f, pos.z + 48.f, 64.f, kNavV2NoNode, uNode, vPoint, flDist)
			&& uNode < m_vNodeComp.size();
	};
	for (const auto& anchor : m_vAnchors)
	{
		uint32_t uNode = kNavV2NoNode;
		if (!fSnapNode(anchor.m_vPos, uNode))
			continue;
		const uint32_t uComp = m_vNodeComp[uNode];
		if (uComp >= m_uComponentCount)
			continue;
		vScore[uComp] += anchor.m_iWeight;
		iTotalScore += anchor.m_iWeight;
		iAnchorsSnapped++;
	}
	// Walking seeds are team spawns, not item/flag/player anchors: an item
	// sitting on a jump-only crate must not paint that crate walkable.
	for (const auto& spawn : m_vSpawns)
	{
		uint32_t uNode = kNavV2NoNode;
		if (fSnapNode(spawn, uNode) && m_vNodeComp[uNode] < m_uComponentCount)
			vSeedNodes.push_back(uNode);
	}
	if (vSeedNodes.empty())
		for (const auto& anchor : m_vAnchors)
		{
			uint32_t uNode = kNavV2NoNode;
			if (fSnapNode(anchor.m_vPos, uNode) && m_vNodeComp[uNode] < m_uComponentCount)
				vSeedNodes.push_back(uNode);
		}

	// Directed forward reachability from gameplay anchors: walk edges are
	// undirected, Jump links are stored in both directions, Drop links are
	// one-way (high -> low). A decorative prop top / no-clip observation room
	// that can only drop down onto the arena (no way up from any anchor) is
	// therefore NOT kept.
	struct AdjEdge { uint32_t to; uint8_t tier; };
	std::vector<std::vector<AdjEdge>> vAdj;
	std::vector<std::vector<uint32_t>> vRevAdj;
	vAdj.resize(size_t(m_uNodeCount));
	vRevAdj.resize(size_t(m_uNodeCount));
	portalCursor = 0;
	for (const auto& tile : m_vTiles)
	{
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			const uint32_t uNode = tile.m_uNodeBase + i;
			ForEachWalkPortal(uNode, [&](uint32_t uN, uint8_t, uint16_t, uint16_t)
			{
				if (uN != kNavV2NoNode && uN < m_uNodeCount)
				{
					vAdj[uNode].push_back({ uN, 0 });
					vRevAdj[uN].push_back(uNode);
				}
			}, &portalCursor);
		}
	}
	for (const auto& l : m_vLinks)
	{
		if (l.m_uFrom < m_uNodeCount && l.m_uTo < m_uNodeCount)
		{
			const uint8_t tier = l.m_iType == kNavV2LinkJump ? 1 : l.m_iType == kNavV2LinkDuckJump ? 2 : 3;
			vAdj[l.m_uFrom].push_back({ l.m_uTo, tier }); // directed: Drop only high -> low
			vRevAdj[l.m_uTo].push_back(l.m_uFrom);
		}
	}
	m_vNodeKeep.assign(m_uNodeCount, 0);
	m_vCompKeep.assign(size_t(m_uComponentCount), 0);
	m_vNodeTier.assign(m_uNodeCount, 3);
	if (!vSeedNodes.empty())
	{
		std::vector<uint32_t> vStack;
		vStack.reserve(m_uNodeCount);
		for (uint32_t uSeed : vSeedNodes)
		{
			if (uSeed < m_uNodeCount && !m_vNodeKeep[uSeed])
			{
				m_vNodeKeep[uSeed] = 1;
				vStack.push_back(uSeed);
			}
		}
		while (!vStack.empty())
		{
			const uint32_t u = vStack.back();
			vStack.pop_back();
			for (const auto& e : vAdj[u])
			{
				if (!m_vNodeKeep[e.to])
				{
					m_vNodeKeep[e.to] = 1;
					vStack.push_back(e.to);
				}
			}
		}
		// A walk/jump-connected surface that can return to a team spawn or
		// gameplay objective is always kept (jump-up crate + drop back).
		// One-way drop descendants are kept only as a legacy fallback when the
		// map exposes no objective anchor; otherwise kill-floor/out-of-bounds
		// areas become reachable but cannot return to gameplay.
		std::vector<uint32_t> vReturnSeeds = vSeedNodes;
		std::vector<uint8_t> vCompObjective(size_t(m_uComponentCount), 0);
		for (const auto& anchor : m_vAnchors)
		{
			if (anchor.m_iWeight < 3)
				continue;
			uint32_t uNode = kNavV2NoNode;
			if (!fSnapNode(anchor.m_vPos, uNode) || uNode >= m_uNodeCount || !m_vNodeKeep[uNode])
				continue;
			bool bSpawn = false;
			for (const auto& spawn : m_vSpawns)
			{
				if (spawn.DistToSqr(anchor.m_vPos) <= 1.f)
				{
					bSpawn = true;
					break;
				}
			}
			if (!bSpawn && m_vNodeComp[uNode] < m_uComponentCount)
				vCompObjective[m_vNodeComp[uNode]] = 1;
			vReturnSeeds.push_back(uNode);
		}
		std::vector<uint8_t> vCanReturn(size_t(m_uNodeCount), 0);
		for (uint32_t uSeed : vReturnSeeds)
		{
			if (uSeed < m_uNodeCount && !vCanReturn[uSeed])
			{
				vCanReturn[uSeed] = 1;
				vStack.push_back(uSeed);
			}
		}
		while (!vStack.empty())
		{
			const uint32_t u = vStack.back();
			vStack.pop_back();
			for (uint32_t uPrev : vRevAdj[u])
			{
				if (!vCanReturn[uPrev])
				{
					vCanReturn[uPrev] = 1;
					vStack.push_back(uPrev);
				}
			}
		}
		std::vector<uint8_t> vNoDrop(size_t(m_uNodeCount), 0);
		for (uint32_t uSeed : vSeedNodes)
		{
			if (uSeed < m_uNodeCount && !vNoDrop[uSeed])
			{
				vNoDrop[uSeed] = 1;
				vStack.push_back(uSeed);
			}
		}
		while (!vStack.empty())
		{
			const uint32_t u = vStack.back();
			vStack.pop_back();
			for (const auto& e : vAdj[u])
			{
				if (e.tier == 3 || !m_vNodeKeep[e.to] || vNoDrop[e.to])
					continue;
				vNoDrop[e.to] = 1;
				vStack.push_back(e.to);
			}
		}
		std::vector<uint8_t> vDropReach(size_t(m_uNodeCount), 0);
		for (uint32_t u = 0; u < m_uNodeCount; ++u)
		{
			if (!vNoDrop[u] || vCompObjective[m_vNodeComp[u]])
				continue;
			for (const auto& e : vAdj[u])
			{
				if (e.tier == 3 && m_vNodeKeep[e.to] && !vDropReach[e.to])
				{
					vDropReach[e.to] = 1;
					vStack.push_back(e.to);
				}
			}
		}
		while (!vStack.empty())
		{
			const uint32_t u = vStack.back();
			vStack.pop_back();
			for (const auto& e : vAdj[u])
			{
				if (m_vNodeKeep[e.to] && !vDropReach[e.to])
				{
					vDropReach[e.to] = 1;
					vStack.push_back(e.to);
				}
			}
		}
		for (uint32_t n = 0; n < m_uNodeCount; ++n)
			if (m_vNodeKeep[n] && !vCanReturn[n] && !vDropReach[n])
				m_vNodeKeep[n] = 0;
		// Traversal tier = minimum over routes of their most demanding action:
		// 0 walk, 1 jump, 2 duck-jump, 3 drop-only. Drives overlay colouring.
		std::vector<uint8_t> vTier(size_t(m_uNodeCount), 4);
		using TierEntry_t = std::pair<uint8_t, uint32_t>;
		std::priority_queue<TierEntry_t, std::vector<TierEntry_t>, std::greater<TierEntry_t>> vQueue;
		for (uint32_t uSeed : vSeedNodes)
		{
			if (m_vNodeKeep[uSeed] && vTier[uSeed] > 0)
			{
				vTier[uSeed] = 0;
				vQueue.push({ 0, uSeed });
			}
		}
		while (!vQueue.empty())
		{
			const auto [t, u] = vQueue.top();
			vQueue.pop();
			if (t != vTier[u])
				continue;
			for (const auto& e : vAdj[u])
			{
				if (!m_vNodeKeep[e.to])
					continue;
				const uint8_t nt = std::max(t, e.tier);
				if (nt < vTier[e.to])
				{
					vTier[e.to] = nt;
					vQueue.push({ nt, e.to });
				}
			}
		}
		for (uint32_t n = 0; n < m_uNodeCount; ++n)
			if (m_vNodeKeep[n])
				m_vNodeTier[n] = vTier[n] < 4 ? vTier[n] : 3;
	}
	else
	{
		uint32_t uBest = 0;
		double flBestArea = -1.0;
		for (uint32_t c = 0; c < m_uComponentCount; ++c)
		{
			if (vArea[c] > flBestArea)
			{
				flBestArea = vArea[c];
				uBest = c;
			}
		}
		for (uint32_t n = 0; n < m_uNodeCount; ++n)
			if (m_vNodeComp[n] == uBest)
			{
				m_vNodeKeep[n] = 1;
				m_vNodeTier[n] = 0;
			}
	}
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		if (!m_vNodeKeep[n])
			continue;
		m_vCompKeep[m_vNodeComp[n]] = 1;
		m_uKeptNodes++;
		m_iKeptTris++;
	}
	for (const auto& l : m_vLinks)
	{
		if (l.m_uFrom >= m_uNodeCount || l.m_uTo >= m_uNodeCount)
			continue;
		if (!m_vNodeKeep[l.m_uFrom] || !m_vNodeKeep[l.m_uTo])
			continue;
		if (l.m_iType == kNavV2LinkDrop)
			m_iKeptDrops++;
		else if (l.m_iType == kNavV2LinkJump || l.m_iType == kNavV2LinkDuckJump)
			m_iKeptJumps++;
	}
	std::vector<uint32_t> vCompNodes(size_t(m_uComponentCount), 0);
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
		vCompNodes[m_vNodeComp[n]]++;
	for (uint32_t c = 0; c < m_uComponentCount; ++c)
		if (m_vCompKeep[c])
			m_uKeptComponents++;
	int iTierCount[4] = {};
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
		if (m_vNodeKeep[n] && n < m_vNodeTier.size())
			iTierCount[std::min<uint8_t>(m_vNodeTier[n], 3)]++;
	try
	{
		std::ofstream f = OpenNavDiagFile("navv2_comps.txt", false);
		if (f)
		{
			f << std::format("anchors={} snapped={} totalScore={} spawns={} tiers={}/{}/{}/{}\n",
				m_vAnchors.size(), iAnchorsSnapped, iTotalScore, m_vSpawns.size(),
				iTierCount[0], iTierCount[1], iTierCount[2], iTierCount[3]);
			for (uint32_t c = 0; c < m_uComponentCount; ++c)
				f << std::format("comp={} keep={} score={} nodes={} area={:.0f}\n", c, int(m_vCompKeep[c]), vScore[c], vCompNodes[c], vArea[c]);
		}
	}
	catch (...) {}
}

#include "NavV2Routing.inl"

// A low prop sitting on continuous walkable ground doesn't change connectivity.
// Classify it once per pose, before clipping the floor or generating a top.
bool CNavEngineV2::IsLowFloorProp(const Vector& mins, const Vector& maxs, CBaseEntity* ent, float& topZ) const
{
	const Vector size = maxs - mins;
	constexpr float half = TFGame::HULL_HALF_WIDTH;
	if (!I::EngineTrace || size.z > m_flStepHeight || size.x > kTileWorld || size.y > kTileWorld)
		return false;

	const Vector hullMin(-half, -half, 0.f), hullMax(half, half, TFGame::HULL_HEIGHT);
	// Model bounds can extend above the collision surface. Measure once per pose.
	const Vector center = (mins + maxs) * 0.5f;
	Ray_t probe;
	probe.Init({ center.x, center.y, maxs.z + 1.f }, { center.x, center.y, mins.z - 1.f }, hullMin, hullMax);
	trace_t surface{};
	I::EngineTrace->ClipRayToEntity(probe, MASK_PLAYERSOLID, ent, &surface);
	if (surface.startsolid || surface.allsolid || surface.fraction >= 1.f || surface.plane.normal.z < TFGame::MIN_FLOOR_NORMAL_Z
		|| !std::isfinite(surface.endpos.z))
		return false;
	topZ = surface.endpos.z;
	CTraceFilterWorldAndPropsOnly filter;
	uint32_t component = kNavV2NoNode;
	// Probe the center and inner ring only: bounding boxes of round or beveled
	// props (e.g. control-point plates) extend past their real footprint, so
	// sampling bbox corners would reject valid walkable tops.
	constexpr int kProbeGrid = 3;
	const float stepX = size.x * 0.25f, stepY = size.y * 0.25f;
	const Vector centerXY = (mins + maxs) * 0.5f;
	for (int y = 0; y < kProbeGrid; ++y)
	{
		for (int x = 0; x < kProbeGrid; ++x)
		{
			const Vector p(centerXY.x + float(x - 1) * stepX, centerXY.y + float(y - 1) * stepY, topZ);
			uint32_t node = kNavV2NoNode;
			Vector floor{};
			float distance = 0.f;
			if (!QueryNearestSurface(p.x, p.y, p.z - m_flStepHeight, p.z + kCellHeight * 2.f,
				1.f, kNavV2NoNode, node, floor, distance) || !m_vNodeKeep[node]
				|| (component != kNavV2NoNode && component != m_vNodeComp[node]))
				return false;
			component = m_vNodeComp[node];
			// Check real support beneath each probe despite voxel rounding.
			Ray_t ray;
			ray.Init(p + Vector(0, 0, 0.25f), p - Vector(0, 0, m_flStepHeight + 0.25f),
				Vector(-1.f, -1.f, 0.f), Vector(1.f, 1.f, TFGame::HULL_HEIGHT));
			trace_t hit{};
			I::EngineTrace->TraceRay(ray, MASK_PLAYERSOLID, &filter, &hit);
			if (hit.startsolid || hit.allsolid || hit.fraction >= 1.f || hit.plane.normal.z < TFGame::MIN_FLOOR_NORMAL_Z
				|| p.z - hit.endpos.z > m_flStepHeight)
				return false;
		}
	}
	return true;
}

// Dynamic cut graphs can also add temporary walkable tops for solid objects.
#include "NavV2Cuts.inl"

bool CNavEngineV2::RefreshDynamicCutEntity(int iIndex, int team, bool& bFloorsChanged)
{
	bool bChanged = false;
	auto fRemove = [&]()
	{
		const auto it = m_trackedCutEnts.find(iIndex);
		if (it == m_trackedCutEnts.end())
			return;
		if (it->second.m_bWalkableFloor)
			bFloorsChanged = true;
		m_trackedCutEnts.erase(it);
		bChanged = true;
	};
	if (iIndex <= 0 || iIndex >= 4096 || !I::ClientEntityList)
	{
		fRemove();
		return bChanged;
	}
	auto* ent = reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(iIndex));
	if (!ent || m_mScriptEntToObstacle.contains(iIndex))
	{
		fRemove();
		return bChanged;
	}
	const auto id = ent->GetClassID();
	auto fDoorProp = [](CBaseEntity* pEnt) -> bool
	{
		if (!pEnt || !I::ModelInfoClient || !pEnt->GetModel())
			return false;
		const char* s = I::ModelInfoClient->GetModelName(pEnt->GetModel());
		for (; s && *s; ++s)
			if ((s[0] == 'd' || s[0] == 'D') && (s[1] == 'o' || s[1] == 'O')
				&& (s[2] == 'o' || s[2] == 'O') && (s[3] == 'r' || s[3] == 'R'))
				return true;
		return false;
	};
	auto fParentedDoorVisual = [](CBaseEntity* pEnt) -> bool
	{
		if (!pEnt || !I::ModelInfoClient || !pEnt->GetModel() || g_vParentedDoorVisuals.empty())
			return false;
		const char* szModel = I::ModelInfoClient->GetModelName(pEnt->GetModel());
		if (!szModel || !*szModel)
			return false;
		const Vector vOrigin = pEnt->GetAbsOrigin();
		for (const auto& vis : g_vParentedDoorVisuals)
			if (vis.m_sModel == szModel && vOrigin.DistToSqr(vis.m_vOrigin) <= 512.f * 512.f)
				return true;
		return false;
	};
	if (id == ETFClassID::CDynamicProp && I::ModelInfoClient && ent->GetModel())
	{
		const char* szBakedModel = I::ModelInfoClient->GetModelName(ent->GetModel());
		const Vector vBakedOrigin = ent->GetAbsOrigin();
		for (const auto& bp : g_vStaticDynamicProps)
			if (bp.m_sModel == szBakedModel && bp.m_vOrigin.DistToSqr(vBakedOrigin) <= 16.f)
			{
				fRemove();
				return bChanged;
			}
	}
	if (ent->IsDormant())
	{
		const auto it = m_trackedCutEnts.find(iIndex);
		if (it != m_trackedCutEnts.end() && it->second.m_iClass == int(id) && it->second.m_iTeam == team
			&& it->second.m_uHandle == uint32_t(ent->GetRefEHandle().ToInt()))
			return false;
		fRemove();
		return bChanged;
	}
	bool bSolidProp = false;
	bool bAllowTop = false;
	if (id == ETFClassID::CObjectSentrygun || id == ETFClassID::CObjectDispenser || id == ETFClassID::CObjectTeleporter)
	{
		auto* obj = ent->As<CBaseObject>();
		if (!obj || obj->m_bCarried() || obj->m_bPlacing())
		{
			fRemove();
			return bChanged;
		}
		if (team >= 2 && obj->m_iTeamNum() == team)
		{
			const int iBuilder = obj->m_hBuilder().GetEntryIndex();
			CTFPlayer* local = H::Entities.GetLocal();
			if (iBuilder != (local ? local->entindex() : -1))
			{
				fRemove();
				return bChanged;
			}
		}
		bAllowTop = true;
	}
	else if (id == ETFClassID::CFuncRespawnRoomVisualizer)
	{
		if (ent->m_iTeamNum() < 2 || ent->m_iTeamNum() == team)
		{
			fRemove();
			return bChanged;
		}
	}
	else if (id == ETFClassID::CBaseDoor || id == ETFClassID::CBasePropDoor || IsMoveLinearEntity(ent))
	{
		if (const auto it = m_mScriptEntToObstacle.find(iIndex); it != m_mScriptEntToObstacle.end()
			&& m_vScriptObstacles[size_t(it->second)].m_bDoor)
		{
			fRemove();
			return bChanged;
		}
		if (std::find(m_closedDoors.begin(), m_closedDoors.end(), iIndex) == m_closedDoors.end())
		{
			fRemove();
			return bChanged;
		}
	}
	else if (id == ETFClassID::CPhysicsProp || id == ETFClassID::CPhysicsPropMultiplayer
		|| id == ETFClassID::CPhysBox || id == ETFClassID::CPhysBoxMultiplayer
		|| id == ETFClassID::CDynamicProp || id == ETFClassID::CBreakableProp)
	{
		bSolidProp = true;
		bAllowTop = true;
	}
	else
	{
		fRemove();
		return bChanged;
	}
	if (bSolidProp)
	{
		if (fDoorProp(ent) || fParentedDoorVisual(ent))
		{
			fRemove();
			return bChanged;
		}
		const int iGroup = ent->m_CollisionGroup();
		if (iGroup == COLLISION_GROUP_DEBRIS || iGroup == COLLISION_GROUP_DEBRIS_TRIGGER
			|| iGroup == COLLISION_GROUP_INTERACTIVE_DEBRIS || iGroup == COLLISION_GROUP_PASSABLE_DOOR
			|| iGroup == COLLISION_GROUP_DISSOLVING || iGroup == COLLISION_GROUP_WEAPON
			|| iGroup == COLLISION_GROUP_PROJECTILE || iGroup == COLLISION_GROUP_IN_VEHICLE
			|| iGroup == COLLISION_GROUP_VEHICLE_CLIP || iGroup == COLLISION_GROUP_PUSHAWAY)
		{
			fRemove();
			return bChanged;
		}
	}
	ICollideable* pCol = ent->GetCollideable();
	if (!pCol || !pCol->IsSolid() || (pCol->GetSolidFlags() & FSOLID_TRIGGER))
	{
		fRemove();
		return bChanged;
	}
	matrix3x4 mat{};
	Vector lmins = {}, lmaxs = {};
	bool bHaveBounds = false;
	if (pCol)
	{
		const Vector a = pCol->OBBMins(), b = pCol->OBBMaxs();
		if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z)
			&& std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z)
			&& b.x > a.x + 0.05f && b.y > a.y + 0.05f && b.z > a.z + 0.05f)
		{
			lmins = a; lmaxs = b;
			std::memcpy(mat, &pCol->CollisionToWorldTransform(), sizeof(mat));
			bHaveBounds = true;
		}
	}
	if (!bHaveBounds)
	{
		lmins = ent->m_vecMins(); lmaxs = ent->m_vecMaxs();
		if (!(lmaxs.x > lmins.x + 0.05f && lmaxs.y > lmins.y + 0.05f && lmaxs.z > lmins.z + 0.05f))
		{
			fRemove();
			return bChanged;
		}
		const Vector origin = ent->GetAbsOrigin();
		Math::AngleMatrix(ent->GetAbsAngles(), mat, true);
		mat[0][3] = origin.x; mat[1][3] = origin.y; mat[2][3] = origin.z;
	}
	if (bSolidProp && (lmaxs.x - lmins.x < 2.f || lmaxs.y - lmins.y < 2.f || lmaxs.z - lmins.z < 2.f))
	{
		fRemove();
		return bChanged;
	}
	if (bSolidProp && ent->GetMoveParent())
	{
		CBaseEntity* pRootParent = ent->GetRootMoveParent();
		CBaseEntity* pParent = ent->GetMoveParent();
		if ((pRootParent && pRootParent->GetClassID() == ETFClassID::CFuncTrackTrain)
			|| (pParent && pParent->GetClassID() == ETFClassID::CFuncTrackTrain)
			|| (pParent && (pParent->GetClassID() == ETFClassID::CBaseDoor
				|| pParent->GetClassID() == ETFClassID::CBasePropDoor))
			|| (pRootParent && (pRootParent->GetClassID() == ETFClassID::CBaseDoor
				|| pRootParent->GetClassID() == ETFClassID::CBasePropDoor)))
		{
			fRemove();
			return bChanged;
		}
		const Vector size = lmaxs - lmins;
		if (!(mat[2][2] > 0.94f && size.x >= 64.f && size.y >= 64.f))
		{
			fRemove();
			return bChanged;
		}
	}
	const uint32_t uHandle = uint32_t(ent->GetRefEHandle().ToInt());
	auto fTransform = [&](const Vector& local)
	{
		return Vector{
			mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
			mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
			mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
		};
	};
	Vector wmin = { FLT_MAX, FLT_MAX, FLT_MAX }, wmax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
	bool bFinite = true;
	for (int c = 0; c < 8; ++c)
	{
		const Vector local = { (c & 1) ? lmaxs.x : lmins.x, (c & 2) ? lmaxs.y : lmins.y, (c & 4) ? lmaxs.z : lmins.z };
		const Vector p = fTransform(local);
		if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
		{
			bFinite = false;
			break;
		}
		wmin.x = std::min(wmin.x, p.x); wmin.y = std::min(wmin.y, p.y); wmin.z = std::min(wmin.z, p.z);
		wmax.x = std::max(wmax.x, p.x); wmax.y = std::max(wmax.y, p.y); wmax.z = std::max(wmax.z, p.z);
	}
	if (!bFinite)
	{
		fRemove();
		return bChanged;
	}
	const auto itOld = m_trackedCutEnts.find(iIndex);
	TrackedCutEnt_t next = itOld != m_trackedCutEnts.end() ? itOld->second : TrackedCutEnt_t{};
	const bool bHadEntry = itOld != m_trackedCutEnts.end();
	const bool bOldFloor = bHadEntry && itOld->second.m_bWalkableFloor;
	next.m_uHandle = uHandle;
	next.m_iClass = int(id);
	next.m_iTeam = team;
	next.m_vMins = lmins;
	next.m_vMaxs = lmaxs;
	std::memcpy(next.m_tTransform, mat, sizeof(mat));
	next.m_tCut = { wmin - Vector(24, 24, 62), wmax + Vector(24, 24, 0) };
	next.m_tTop.m_iArea = 0;
	next.m_bWalkableFloor = false;
	float topZ = 0.f;
	if (bSolidProp && mat[2][2] > 0.999f && IsLowFloorProp(wmin, wmax, ent, topZ))
	{
		next.m_bWalkableFloor = true;
		next.m_tCut.maxs.z = topZ;
	}
	else if (bAllowTop && mat[2][2] > 0.94f)
	{
		const float flWidth = lmaxs.x - lmins.x;
		const float flDepth = lmaxs.y - lmins.y;
		if (flWidth >= 10.f && flDepth >= 10.f)
		{
			const float flInset = std::min(6.f, 0.15f * std::min(flWidth, flDepth));
			const float x0 = lmins.x + flInset, x1 = lmaxs.x - flInset;
			const float y0 = lmins.y + flInset, y1 = lmaxs.y - flInset;
			if (x1 - x0 >= 4.f && y1 - y0 >= 4.f)
			{
				const Vector localCorners[4] = {
					{ x0, y0, lmaxs.z }, { x1, y0, lmaxs.z },
					{ x1, y1, lmaxs.z }, { x0, y1, lmaxs.z }
				};
				Vector corners[4];
				bool bTopFinite = true;
				for (int c = 0; c < 4; ++c)
				{
					corners[c] = fTransform(localCorners[c]);
					if (!std::isfinite(corners[c].x) || !std::isfinite(corners[c].y) || !std::isfinite(corners[c].z))
						bTopFinite = false;
				}
				if (bTopFinite)
				{
					const float flTopZ = (corners[0].z + corners[1].z + corners[2].z + corners[3].z) * 0.25f;
					Vector vCenter = (corners[0] + corners[1] + corners[2] + corners[3]) * 0.25f;
					const Vector vProbeA = { vCenter.x, vCenter.y, flTopZ + 1.f };
					const Vector vProbeB = { vCenter.x, vCenter.y, flTopZ + 2.f };
					uint8_t uArea = 0;
					if (NavV2TraceClear(vProbeA, vProbeB, TFGame::HULL_HEIGHT))
						uArea = kNavV2AreaStand;
					else if (NavV2TraceClear(vProbeA, vProbeB, TFGame::HULL_DUCK_HEIGHT))
						uArea = kNavV2AreaCrouch;
					if (uArea)
					{
						double flArea = 0.0;
						for (int c = 0; c < 4; ++c)
							flArea += double(corners[c].x) * corners[(c + 1) % 4].y - double(corners[(c + 1) % 4].x) * corners[c].y;
						if (flArea < 0.0)
							std::reverse(std::begin(corners), std::end(corners));
						DynamicTop_t tTop;
						for (int c = 0; c < 4; ++c)
							tTop.m_vCorners[c] = corners[c];
						tTop.m_iArea = uArea;
						next.m_tTop = tTop;
					}
				}
			}
		}
	}
	auto fSameEnt = [](const TrackedCutEnt_t& a, const TrackedCutEnt_t& b)
	{
		if (a.m_iClass != b.m_iClass || a.m_iTeam != b.m_iTeam || a.m_uHandle != b.m_uHandle
			|| a.m_bWalkableFloor != b.m_bWalkableFloor)
			return false;
		if (a.m_vMins.x != b.m_vMins.x || a.m_vMins.y != b.m_vMins.y || a.m_vMins.z != b.m_vMins.z
			|| a.m_vMaxs.x != b.m_vMaxs.x || a.m_vMaxs.y != b.m_vMaxs.y || a.m_vMaxs.z != b.m_vMaxs.z)
			return false;
		if (std::memcmp(a.m_tTransform, b.m_tTransform, sizeof(a.m_tTransform)) != 0)
			return false;
		if (a.m_tCut.mins.x != b.m_tCut.mins.x || a.m_tCut.mins.y != b.m_tCut.mins.y || a.m_tCut.mins.z != b.m_tCut.mins.z
			|| a.m_tCut.maxs.x != b.m_tCut.maxs.x || a.m_tCut.maxs.y != b.m_tCut.maxs.y || a.m_tCut.maxs.z != b.m_tCut.maxs.z)
			return false;
		if (a.m_tTop.m_iArea != b.m_tTop.m_iArea)
			return false;
		for (int c = 0; c < 4; ++c)
			if (a.m_tTop.m_vCorners[c].x != b.m_tTop.m_vCorners[c].x
				|| a.m_tTop.m_vCorners[c].y != b.m_tTop.m_vCorners[c].y
				|| a.m_tTop.m_vCorners[c].z != b.m_tTop.m_vCorners[c].z)
				return false;
		return true;
	};
	if (bHadEntry && fSameEnt(itOld->second, next))
		return false;
	m_trackedCutEnts[iIndex] = next;
	if (bOldFloor || next.m_bWalkableFloor)
		bFloorsChanged = true;
	bChanged = true;
	return bChanged;
}

bool CNavEngineV2::RefreshDynamicMeshTopEntity(int iIndex, bool& bMeshTopsChanged)
{
	bool bChanged = false;
	auto fDeactivate = [&]()
	{
		g_mDynamicMeshTops.erase(iIndex);
		if (iIndex > 0 && iIndex < 4096 && m_aMeshTopActive[size_t(iIndex)])
		{
			m_aMeshTopActive[size_t(iIndex)] = 0;
			bMeshTopsChanged = true;
			bChanged = true;
		}
	};
	if (iIndex <= 0 || iIndex >= 4096 || !I::ClientEntityList)
	{
		fDeactivate();
		return bChanged;
	}
	auto* ent = reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(iIndex));
	if (!ent)
	{
		fDeactivate();
		return bChanged;
	}
	const auto id = ent->GetClassID();
	auto fDoorProp = [](CBaseEntity* pEnt) -> bool
	{
		if (!pEnt || !I::ModelInfoClient || !pEnt->GetModel())
			return false;
		const char* s = I::ModelInfoClient->GetModelName(pEnt->GetModel());
		for (; s && *s; ++s)
			if ((s[0] == 'd' || s[0] == 'D') && (s[1] == 'o' || s[1] == 'O')
				&& (s[2] == 'o' || s[2] == 'O') && (s[3] == 'r' || s[3] == 'R'))
				return true;
		return false;
	};
	auto fParentedDoorVisual = [](CBaseEntity* pEnt) -> bool
	{
		if (!pEnt || !I::ModelInfoClient || !pEnt->GetModel() || g_vParentedDoorVisuals.empty())
			return false;
		const char* szModel = I::ModelInfoClient->GetModelName(pEnt->GetModel());
		if (!szModel || !*szModel)
			return false;
		const Vector vOrigin = pEnt->GetAbsOrigin();
		for (const auto& vis : g_vParentedDoorVisuals)
			if (vis.m_sModel == szModel && vOrigin.DistToSqr(vis.m_vOrigin) <= 512.f * 512.f)
				return true;
		return false;
	};
	const bool bDoorLike = id == ETFClassID::CBaseDoor || id == ETFClassID::CBasePropDoor || IsMoveLinearEntity(ent);
	if (bDoorLike)
		if (const auto it = m_mScriptEntToObstacle.find(iIndex); it != m_mScriptEntToObstacle.end()
			&& m_vScriptObstacles[size_t(it->second)].m_bSeparator)
		{
			fDeactivate();
			return bChanged;
		}
	const bool bDoorProp = id == ETFClassID::CDynamicProp && !ent->IsDormant() && (fDoorProp(ent) || fParentedDoorVisual(ent));
	if (!bDoorLike && !bDoorProp)
	{
		fDeactivate();
		return bChanged;
	}
	if (ent->IsDormant())
	{
		const auto it = g_mDynamicMeshTops.find(iIndex);
		if (it != g_mDynamicMeshTops.end())
		{
			if (!m_aMeshTopActive[size_t(iIndex)])
			{
				m_aMeshTopActive[size_t(iIndex)] = 1;
				bMeshTopsChanged = true;
				bChanged = true;
			}
			return bChanged;
		}
		fDeactivate();
		return bChanged;
	}
	ICollideable* pCol = ent->GetCollideable();
	if (!pCol || !pCol->IsSolid() || (pCol->GetSolidFlags() & FSOLID_TRIGGER))
	{
		fDeactivate();
		return bChanged;
	}
	const Vector a = pCol->OBBMins(), b = pCol->OBBMaxs();
	if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z)
		|| !std::isfinite(b.x) || !std::isfinite(b.y) || !std::isfinite(b.z)
		|| b.x <= a.x + 0.05f || b.y <= a.y + 0.05f || b.z <= a.z + 0.05f)
	{
		fDeactivate();
		return bChanged;
	}
	const matrix3x4& mat = pCol->CollisionToWorldTransform();
	const uint32_t uHandle = uint32_t(ent->GetRefEHandle().ToInt());
	const model_t* pModel = pCol->GetCollisionModel();
	if (!pModel)
		pModel = ent->GetModel();
	auto& cache = g_mDynamicMeshTops[iIndex];
	const bool bSamePose = cache.m_uHandle == uHandle && cache.m_pModel == pModel
		&& std::memcmp(cache.m_tTransform, mat, sizeof(matrix3x4)) == 0;
	if (!bSamePose)
	{
		cache.m_uHandle = uHandle;
		cache.m_pModel = pModel;
		std::memcpy(cache.m_tTransform, mat, sizeof(matrix3x4));
		cache.m_vTops.clear();
		if (!NavV2AppendMeshTops(mat, pModel, cache.m_vTops) && bDoorLike)
			NavV2AppendBoxTop(mat, a, b, cache.m_vTops);
		bMeshTopsChanged = true;
		bChanged = true;
	}
	if (!m_aMeshTopActive[size_t(iIndex)])
	{
		m_aMeshTopActive[size_t(iIndex)] = 1;
		bMeshTopsChanged = true;
		bChanged = true;
	}
	return bChanged;
}

void CNavEngineV2::FinalizeTiles(bool bGenerateLinks)
{
	const auto t0 = std::chrono::steady_clock::now();
	AssignNodeIds();
	BuildNodeLookup();
	BuildIntraTileAdjacency();
	std::vector<NavV2Link_t> seamJumps;
	BuildSeamAdjacency(bGenerateLinks ? &seamJumps : nullptr);
	BuildSpatialGrid();
	if (bGenerateLinks)
		GenerateOffMeshLinks(seamJumps);
	PruneComponents();
	BuildRoutingGraph();
	++m_revision;
	m_ePhase = EPhase::Ready;
	m_flFinalizeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

// -----------------------------------------------------------------------------
// Render snapshot + overlay
// -----------------------------------------------------------------------------
// Split only the debug triangles. A vertex remembers the original edges it
// lies on, so the new step perimeter never gets drawn as a blocking wall.
static void LiftFloorTriangles(std::vector<NavV2RenderTri_t>& tris, const NavV2Floor_t& floor)
{
	struct Vertex { Vector p; int edges; };
	const float rx = std::fabs(floor.cosYaw) * floor.halfX + std::fabs(floor.sinYaw) * floor.halfY;
	const float ry = std::fabs(floor.sinYaw) * floor.halfX + std::fabs(floor.cosYaw) * floor.halfY;
	const auto& c = floor.top;
	for (size_t i = 0, n = tris.size(); i < n; ++i)
	{
		const auto& t = tris[i];
		const auto& a = t.m_vA; const auto& b = t.m_vB; const auto& d = t.m_vC;
		if (std::min({a.z,b.z,d.z}) >= c.z || std::max({a.z,b.z,d.z}) < floor.minZ
			|| std::max({a.x,b.x,d.x}) <= c.x - rx || std::min({a.x,b.x,d.x}) >= c.x + rx
			|| std::max({a.y,b.y,d.y}) <= c.y - ry || std::min({a.y,b.y,d.y}) >= c.y + ry) continue;

		// A convex triangle gains at most one vertex per clipping plane.
		Vertex poly[9] = {{a,5},{b,3},{d,6}}, inside[9], outside[9];
		int count = 3;
		const size_t start = tris.size();
		const auto area = t.m_iArea, boundary = t.m_iBoundary;
		auto emit = [&](Vertex* v, int size)
		{
			for (int j = 2; j < size; ++j)
			{
				const auto& u = v[0]; const auto& w = v[j-1]; const auto& z = v[j];
				const uint8_t mask = ((u.edges & w.edges & boundary) ? 1 : 0)
					| ((w.edges & z.edges & boundary) ? 2 : 0) | ((z.edges & u.edges & boundary) ? 4 : 0);
				tris.push_back({u.p, w.p, z.p, area, mask});
			}
		};
		for (int plane = 0; plane < 6 && count >= 3; ++plane)
		{
			auto distance = [&](const Vector& p)
			{
				const Vector delta = p - c;
				if (plane < 2) return floor.halfX + (plane ? -1.f : 1.f) * (delta.x * floor.cosYaw + delta.y * floor.sinYaw);
				if (plane < 4) return floor.halfY + (plane == 3 ? -1.f : 1.f) * (delta.y * floor.cosYaw - delta.x * floor.sinYaw);
				return plane == 4 ? p.z - floor.minZ : -delta.z;
			};
			int in = 0, out = 0;
			bool split = false;
			for (int j = 0; j < count; ++j)
			{
				const auto& u = poly[j]; const auto& v = poly[(j+1) % count];
				const float du = distance(u.p), dv = distance(v.p);
				split |= du < 0;
				if (du >= 0) inside[in++] = u;
				if (du <= 0) outside[out++] = u;
				if ((du < 0 && dv > 0) || (du > 0 && dv < 0))
					inside[in++] = outside[out++] = {u.p + (v.p - u.p) * (du / (du - dv)), u.edges & v.edges};
			}
			if (!split) continue;
			if (in < 3) { count = 0; break; }
			emit(outside, out);
			std::copy_n(inside, in, poly);
			count = in;
		}
		if (count < 3) { tris.resize(start); continue; }
		for (int j = 0; j < count; ++j) poly[j].p.z = c.z;
		emit(poly, count);
		tris[i] = tris.back();
		tris.pop_back();
	}
}

static uint8_t NavV2VisualStyle(uint8_t uArea, uint8_t uTier)
{
	if (uArea == kNavV2AreaCrouch)
		return kNavV2AreaCrouch;
	if (uArea == kNavV2AreaSlope)
		return kNavV2AreaSlope;
	if (uArea == kNavV2AreaStand)
	{
		if (uTier >= 1 && uTier <= 2)
			return kRenderJump;
		if (uTier >= 3)
			return kRenderDrop;
	}
	return kNavV2AreaStand;
}

static Vector NavV2TriangleBarycentricXY(const NavV2Tri_t& t, float px, float py)
{
	const float v0x = t.m_vB.x - t.m_vA.x, v0y = t.m_vB.y - t.m_vA.y;
	const float v1x = t.m_vC.x - t.m_vA.x, v1y = t.m_vC.y - t.m_vA.y;
	const float den = v0x * v1y - v0y * v1x;
	if (!std::isfinite(den) || std::fabs(den) < 1e-6f)
		return { 1.f / 3.f, 1.f / 3.f, 1.f / 3.f };
	const float v2x = px - t.m_vA.x, v2y = py - t.m_vA.y;
	float u = (v2x * v1y - v2y * v1x) / den;
	float v = (v0x * v2y - v0y * v2x) / den;
	float w = 1.f - u - v;
	w = std::max(0.f, w); u = std::max(0.f, u); v = std::max(0.f, v);
	const float sum = w + u + v;
	if (!(sum > 1e-6f))
		return { 1.f / 3.f, 1.f / 3.f, 1.f / 3.f };
	return { w / sum, u / sum, v / sum };
}

void CNavEngineV2::ClearVisualEntries()
{
	if (!m_pVisualCache)
		return;
	auto& c = *m_pVisualCache;
	c.m_mEntries.clear();
	c.m_vSelection.clear();
	c.m_vLinkEdges.clear();
	c.m_vLinkLookup.clear();
	c.m_bLinkLookupValid = false;
	c.m_bLinksDirty = true;
	c.m_vCachedGhosts.clear();
	c.m_bGhostCacheValid = false;
	c.m_bNeedPublish = true;
	c.m_dSnapLostSince = 0.0;
}

void CNavEngineV2::ClearVisualCache()
{
	if (m_pVisualCache)
	{
		auto& c = *m_pVisualCache;
		ClearVisualEntries();
		c.m_pGraph = nullptr;
		c.m_uRevision = 0;
		c.m_uSourceNode = kNavV2NoNode;
		c.m_vSourcePoint = {};
		c.m_uHardHazardRevision = 0;
		c.m_iHazardTeam = 0;
		c.m_flDrawDistance = -1.f;
		c.m_bInitialized = false;
		c.m_bNeedFlood = true;
		c.m_vSelection.clear();
	}
	{
		std::lock_guard<std::mutex> lock(m_tSnapshotMutex);
		m_pRenderSnapshot.reset();
	}
	m_bVisualOverlayDirty = false;
}

void CNavEngineV2::BuildVisualSelection(const CNavEngineV2& graph, uint32_t uSourceNode,
	const Vector& vSourcePoint, float flDrawDistance)
{
	if (!m_pVisualCache)
		return;
	auto& c = *m_pVisualCache;
	constexpr uint32_t kMaxVisualNodes = 12000;
	const size_t uStates = graph.m_arcs.size() + 1;
	if (c.m_vStateDist.size() < uStates)
	{
		const size_t uOld = c.m_vStateStamp.size();
		c.m_vStateDist.resize(uStates, 0.f);
		c.m_vStateStamp.resize(uStates, 0u);
		std::fill(c.m_vStateStamp.begin() + ptrdiff_t(uOld), c.m_vStateStamp.end(), 0u);
	}
	if (c.m_vNodeDist.size() < graph.m_uNodeCount)
	{
		const size_t uOld = c.m_vNodeStamp.size();
		c.m_vNodeDist.resize(graph.m_uNodeCount, 0.f);
		c.m_vNodeStamp.resize(graph.m_uNodeCount, 0u);
		std::fill(c.m_vNodeStamp.begin() + ptrdiff_t(uOld), c.m_vNodeStamp.end(), 0u);
	}
	if (++c.m_uFloodGeneration == 0)
	{
		std::fill(c.m_vStateStamp.begin(), c.m_vStateStamp.end(), 0u);
		std::fill(c.m_vNodeStamp.begin(), c.m_vNodeStamp.end(), 0u);
		c.m_uFloodGeneration = 1;
	}
	const uint32_t uGen = c.m_uFloodGeneration;
	c.m_vSelection.clear();
	c.m_vSelection.reserve(std::min<size_t>(graph.m_uNodeCount, kMaxVisualNodes));
	c.m_vHeap.clear();
	++c.m_uFloods;

	if (uSourceNode >= graph.m_uNodeCount || graph.m_vNodeKeep.size() <= uSourceNode || !graph.m_vNodeKeep[uSourceNode])
	{
		c.m_uSelectedNodes = 0;
		return;
	}
	const uint32_t uRootState = uint32_t(graph.m_arcs.size());
	const bool bHasHazards = !m_vStaticHazards.empty() || !m_vDynamicHazards.empty();
	auto fCmp = [](const VisualCache_t::HeapItem_t& a, const VisualCache_t::HeapItem_t& b)
	{
		return a.m_flDistance > b.m_flDistance;
	};
	auto fPush = [&](float flDistance, uint32_t uState)
	{
		c.m_vHeap.push_back({ flDistance, uState });
		std::push_heap(c.m_vHeap.begin(), c.m_vHeap.end(), fCmp);
	};
	c.m_vStateStamp[uRootState] = uGen;
	c.m_vStateDist[uRootState] = 0.f;
	fPush(0.f, uRootState);

	auto fPivotBary = [&](uint32_t uNode, uint32_t uState) -> Vector
	{
		const uint32_t ti = graph.m_vNodeTile[uNode];
		const uint32_t triI = graph.m_vNodeTri[uNode];
		if (ti >= graph.m_vTiles.size() || triI >= graph.m_vTiles[ti].m_vTris.size())
			return { 1.f / 3.f, 1.f / 3.f, 1.f / 3.f };
		Vector target = vSourcePoint;
		if (uState != uRootState && uState < graph.m_arcs.size())
		{
			const auto& arc = graph.m_arcs[uState];
			target = arc.action ? arc.right : (arc.left + arc.right) * 0.5f;
		}
		const auto& tri = graph.m_vTiles[ti].m_vTris[triI];
		const ClosestPoint_t cp = ClosestPointOnTriangleXY(tri, target.x, target.y);
		return NavV2TriangleBarycentricXY(tri, cp.m_flX, cp.m_flY);
	};

	while (!c.m_vHeap.empty())
	{
		std::pop_heap(c.m_vHeap.begin(), c.m_vHeap.end(), fCmp);
		const auto item = c.m_vHeap.back();
		c.m_vHeap.pop_back();
		const uint32_t uState = item.m_uState;
		if (uState >= c.m_vStateStamp.size() || c.m_vStateStamp[uState] != uGen
			|| item.m_flDistance != c.m_vStateDist[uState])
			continue;
		const float flDistance = item.m_flDistance;
		if (flDrawDistance > 0.f && flDistance > flDrawDistance + 1e-3f)
			break;
		++c.m_uVisitedStates;
		uint32_t uNode = uSourceNode;
		Vector vPoint = vSourcePoint;
		if (uState != uRootState && uState < graph.m_arcs.size())
		{
			const auto& arc = graph.m_arcs[uState];
			uNode = arc.to;
			vPoint = arc.action ? arc.right : (arc.left + arc.right) * 0.5f;
		}
		if (uNode >= graph.m_uNodeCount)
			continue;
		if (c.m_vNodeStamp[uNode] != uGen)
		{
			if (c.m_vSelection.size() >= kMaxVisualNodes)
			{
				++c.m_uBudgetHit;
				break;
			}
			c.m_vNodeStamp[uNode] = uGen;
			c.m_vNodeDist[uNode] = flDistance;
			VisualCache_t::Selection_t sel;
			sel.m_uNode = uNode;
			sel.m_flDistance = flDistance;
			sel.m_vPivotBary = fPivotBary(uNode, uState);
			c.m_vSelection.push_back(sel);
		}
		NavV2ForEachOutgoingArc(uNode, graph.m_uNodeCount, graph.m_offsets, graph.m_arcs,
			graph.m_pAttachedRuntime.get(), [&](uint32_t uArcId, const Arc& arc) -> bool
			{
				++c.m_uVisitedArcs;
				if (arc.to >= graph.m_uNodeCount || arc.to >= graph.m_vNodeKeep.size() || !graph.m_vNodeKeep[arc.to])
					return true;
				if (!graph.DoorArcAllowed(arc, m_doorAccess))
					return true;
				if (arc.to >= graph.m_vNodeTile.size() || arc.to >= graph.m_vNodeTri.size())
					return true;
				const Vector enter = arc.action ? arc.left : (arc.left + arc.right) * 0.5f;
				const Vector exit = arc.action ? arc.right : enter;
				const float flStep = arc.action ? (exit - enter).Length() : 0.f;
				const float flNext = flDistance + (vPoint - enter).Length() + flStep;
				if (!std::isfinite(flNext) || (flDrawDistance > 0.f && flNext > flDrawDistance + 1e-3f))
					return true;
				if (uArcId >= c.m_vStateStamp.size())
					return true;
				if (c.m_vStateStamp[uArcId] == uGen && flNext >= c.m_vStateDist[uArcId])
					return true;
				if (bHasHazards)
				{
					const uint32_t uToTile = graph.m_vNodeTile[arc.to];
					const uint32_t uToTri = graph.m_vNodeTri[arc.to];
					if (uToTile >= graph.m_vTiles.size() || uToTri >= graph.m_vTiles[uToTile].m_vTris.size())
						return true;
					const auto& tDest = graph.m_vTiles[uToTile].m_vTris[uToTri];
					const Vector vDestCenter = (tDest.m_vA + tDest.m_vB + tDest.m_vC) / 3.f;
					if (!std::isfinite(NavV2HazardCost(m_vStaticHazards, m_vDynamicHazards, m_iLocalTeam, vDestCenter)))
						return true;
				}
				c.m_vStateStamp[uArcId] = uGen;
				c.m_vStateDist[uArcId] = flNext;
				fPush(flNext, uArcId);
				return true;
			});
	}
	c.m_uSelectedNodes = c.m_vSelection.size();
}

void CNavEngineV2::UpdateVisualCache(const CNavEngineV2& graph, CTFPlayer* local)
{
	if (!local)
	{
		ClearVisualCache();
		return;
	}
	if (!m_pVisualCache)
		m_pVisualCache = std::make_unique<VisualCache_t>();
	auto& c = *m_pVisualCache;
	const bool bAnimate = Vars::Misc::Movement::NavEngineV2::Animate.Value;
	const float flDrawDistance = Vars::Misc::Movement::NavEngineV2::DrawDistance.Value;
	const bool bFilter = Vars::Misc::Movement::NavEngineV2::FilterPlayable.Value;
	const auto tNow = std::chrono::steady_clock::now();
	const double dNow = std::chrono::duration<double>(tNow.time_since_epoch()).count();

	if (!DoorTopologyUsable())
	{
		ClearVisualCache();
		return;
	}
	if (!c.m_bInitialized || c.m_pGraph != &graph || c.m_uRevision != m_revision)
	{
		ClearVisualEntries();
		c.m_pGraph = &graph;
		c.m_uRevision = m_revision;
		c.m_uHardHazardRevision = m_uHardHazardRevision;
		c.m_iHazardTeam = m_iLocalTeam;
		c.m_bInitialized = true;
		c.m_uSourceNode = kNavV2NoNode;
		c.m_vSourcePoint = {};
		c.m_flDrawDistance = -1.f;
		c.m_bFiltered = bFilter;
		c.m_bNeedFlood = true;
		c.m_bNeedPublish = true;
		c.m_dSnapLostSince = 0.0;
	}
	else if (c.m_uHardHazardRevision != m_uHardHazardRevision || c.m_iHazardTeam != m_iLocalTeam)
	{
		ClearVisualEntries();
		c.m_uHardHazardRevision = m_uHardHazardRevision;
		c.m_iHazardTeam = m_iLocalTeam;
		c.m_bNeedFlood = true;
	}
	const bool bOverlayDirty = m_bVisualOverlayDirty;
	m_bVisualOverlayDirty = false;
	if (bOverlayDirty)
	{
		c.m_bNeedFlood = true;
		c.m_bGhostCacheValid = false;
	}

	uint32_t uSourceNode = kNavV2NoNode;
	Vector vSourcePoint{};
	const Vector vPlayer = local->GetAbsOrigin();
	const bool bSnapped = graph.SnapToRoutingSurface(vPlayer, uSourceNode, vSourcePoint, 72.f);
	if (!bSnapped)
	{
		if (c.m_dSnapLostSince <= 0.0)
			c.m_dSnapLostSince = dNow;
		if (c.m_uSourceNode == kNavV2NoNode || dNow - c.m_dSnapLostSince > 0.25)
		{
			ClearVisualCache();
			return;
		}
	}
	else
	{
		c.m_dSnapLostSince = 0.0;
		const bool bMovedFar = c.m_uSourceNode != uSourceNode
			|| (vSourcePoint - c.m_vSourcePoint).LengthSqr() > 24.f * 24.f;
		if (c.m_bNeedFlood || bMovedFar || c.m_flDrawDistance != flDrawDistance || c.m_bFiltered != bFilter)
		{
			BuildVisualSelection(graph, uSourceNode, vSourcePoint, flDrawDistance);
			c.m_uSourceNode = uSourceNode;
			c.m_vSourcePoint = vSourcePoint;
			c.m_flDrawDistance = flDrawDistance;
			c.m_bFiltered = bFilter;
			c.m_bNeedFlood = false;
			c.m_bLinksDirty = true;
			c.m_bNeedPublish = true;

			for (auto& [uNode, e] : c.m_mEntries)
				e.m_bSelected = false;
			const double dMaxDist = flDrawDistance > 0.f ? double(flDrawDistance) : 1.0;
			for (const auto& sel : c.m_vSelection)
			{
				auto [it, bInserted] = c.m_mEntries.try_emplace(sel.m_uNode);
				auto& e = it->second;
				e.m_bSelected = true;
				if (bInserted)
				{
					e.m_tBase = {};
					e.m_vPivotBary = sel.m_vPivotBary;
					e.m_flDistance = sel.m_flDistance;
					e.m_flProgress = 0.f;
					e.m_flTarget = 1.f;
					e.m_flDelay = bAnimate
						? float(0.14 * std::clamp(double(sel.m_flDistance) / dMaxDist, 0.0, 1.0)) : 0.f;
				}
				else
				{
					e.m_flDistance = sel.m_flDistance;
					if (e.m_flTarget < 1.f)
					{
						e.m_flTarget = 1.f;
						e.m_flDelay = 0.f;
					}
				}
				const uint32_t uNode = sel.m_uNode;
				const uint32_t uTile = uNode < graph.m_vNodeTile.size() ? graph.m_vNodeTile[uNode] : kNavV2NoIndex;
				const uint32_t uTri = uNode < graph.m_vNodeTri.size() ? graph.m_vNodeTri[uNode] : kNavV2NoIndex;
				if (uTile < graph.m_vTiles.size() && uTri < graph.m_vTiles[uTile].m_vTris.size())
				{
					const auto& tri = graph.m_vTiles[uTile].m_vTris[uTri];
					e.m_tBase = tri;
					const uint8_t uTier = uNode < graph.m_vNodeTier.size() ? graph.m_vNodeTier[uNode] : 0;
					e.m_iStyle = NavV2VisualStyle(tri.m_iArea, uTier);
					uint8_t uBoundary = 0;
					if (uNode < graph.m_vEdges.size())
					{
						const auto& ed = graph.m_vEdges[uNode];
						for (int edge = 0; edge < 3; ++edge)
						{
							const uint32_t uNb = ed.m_uNeighbor[edge];
							bool bBoundary = uNb == kNavV2NoNode;
							if (!bBoundary)
							{
								if (uNb >= c.m_vNodeStamp.size() || c.m_vNodeStamp[uNb] != c.m_uFloodGeneration)
									bBoundary = true;
								else
								{
									uint16_t s = ed.m_uPortalStart[edge], t = ed.m_uPortalEnd[edge];
									if (s > t) std::swap(s, t);
									if (s > 0 || t < 65535)
										bBoundary = true;
								}
							}
							if (bBoundary)
								uBoundary |= uint8_t(1u << edge);
						}
					}
					else
						uBoundary = 7;
					e.m_iBoundary = uBoundary;
				}
			}
			for (auto it = c.m_mEntries.begin(); it != c.m_mEntries.end();)
			{
				auto& e = it->second;
				if (e.m_bSelected)
				{
					++it;
					continue;
				}
				if (!bAnimate || e.m_flProgress <= 0.f)
				{
					it = c.m_mEntries.erase(it);
					c.m_bNeedPublish = true;
					continue;
				}
				if (e.m_flTarget != 0.f)
				{
					e.m_flTarget = 0.f;
					e.m_flDelay = 0.f;
					c.m_bNeedPublish = true;
				}
				++it;
			}
		}
	}

	double dt = 0.0;
	if (c.m_dLastUpdateTime > 0.0)
		dt = std::clamp(dNow - c.m_dLastUpdateTime, 0.0, 0.05);
	c.m_dLastUpdateTime = dNow;
	bool bAnimating = false;
	for (auto it = c.m_mEntries.begin(); it != c.m_mEntries.end();)
	{
		auto& e = it->second;
		if (!bAnimate)
		{
			if (e.m_flProgress != e.m_flTarget)
			{
				e.m_flProgress = e.m_flTarget;
				c.m_bNeedPublish = true;
			}
			e.m_flDelay = 0.f;
		}
		else
		{
			if (e.m_flDelay > 0.f)
			{
				e.m_flDelay = std::max(0.f, e.m_flDelay - float(dt));
				if (e.m_flDelay > 0.f)
					bAnimating = true;
			}
			if (e.m_flDelay <= 0.f)
			{
				if (e.m_flProgress < e.m_flTarget)
				{
					e.m_flProgress = std::min(e.m_flTarget, e.m_flProgress + float(dt) / 0.16f);
					c.m_bNeedPublish = true;
					bAnimating = e.m_flProgress < e.m_flTarget;
				}
				else if (e.m_flProgress > e.m_flTarget)
				{
					e.m_flProgress = std::max(e.m_flTarget, e.m_flProgress - float(dt) / 0.20f);
					c.m_bNeedPublish = true;
					bAnimating = e.m_flProgress > e.m_flTarget;
				}
			}
		}
		if (e.m_flProgress <= 0.f && e.m_flTarget <= 0.f)
		{
			it = c.m_mEntries.erase(it);
			c.m_bNeedPublish = true;
			continue;
		}
		++it;
	}
	// If any animation is still in flight, publish each simulation update so
	// prepared interpolated vertices advance smoothly.
	if (bAnimating)
		c.m_bNeedPublish = true;
	if (c.m_bNeedPublish)
	{
		PublishVisualSnapshot(graph);
		c.m_bNeedPublish = false;
	}
}

void CNavEngineV2::PublishVisualSnapshot(const CNavEngineV2& graph)
{
	if (!m_pVisualCache)
		return;
	auto& c = *m_pVisualCache;
	auto pSnap = std::make_shared<NavV2RenderSnapshot_t>();
	const bool bAnimate = Vars::Misc::Movement::NavEngineV2::Animate.Value;
	std::vector<NavV2RenderTri_t> tris;
	tris.reserve(c.m_mEntries.size());
	for (const auto& [uNode, e] : c.m_mEntries)
	{
		if (e.m_flProgress <= 0.f)
			continue;
		const float t = bAnimate ? std::clamp(e.m_flProgress, 0.f, 1.f) : 1.f;
		const float s = t * t * (3.f - 2.f * t);
		const auto& b = e.m_tBase;
		const Vector vPivot = b.m_vA * e.m_vPivotBary.x + b.m_vB * e.m_vPivotBary.y + b.m_vC * e.m_vPivotBary.z;
		NavV2RenderTri_t rt;
		rt.m_vA = vPivot + (b.m_vA - vPivot) * s;
		rt.m_vB = vPivot + (b.m_vB - vPivot) * s;
		rt.m_vC = vPivot + (b.m_vC - vPivot) * s;
		rt.m_iArea = e.m_iStyle;
		rt.m_iBoundary = e.m_iBoundary;
		tris.push_back(rt);
	}
	for (const auto& floor : m_floors)
		LiftFloorTriangles(tris, floor);

	// Local ghosts: only base triangles near the selected neighbourhood are
	// tested against active cuts. Memoize by (cutGraph, revision, cuts, base
	// selection AABB) so animation ticks do not rerun Clipper2 every frame.
	if (m_cutGraph && !m_cuts.empty() && !tris.empty())
	{
		float flMinX = FLT_MAX, flMinY = FLT_MAX, flMinZ = FLT_MAX;
		float flMaxX = -FLT_MAX, flMaxY = -FLT_MAX, flMaxZ = -FLT_MAX;
		for (const auto& [uNode, e] : c.m_mEntries)
		{
			if (e.m_flProgress <= 0.f && e.m_flTarget <= 0.f)
				continue;
			const auto& b = e.m_tBase;
			flMinX = std::min({ flMinX, b.m_vA.x, b.m_vB.x, b.m_vC.x });
			flMaxX = std::max({ flMaxX, b.m_vA.x, b.m_vB.x, b.m_vC.x });
			flMinY = std::min({ flMinY, b.m_vA.y, b.m_vB.y, b.m_vC.y });
			flMaxY = std::max({ flMaxY, b.m_vA.y, b.m_vB.y, b.m_vC.y });
			flMinZ = std::min({ flMinZ, b.m_vA.z, b.m_vB.z, b.m_vC.z });
			flMaxZ = std::max({ flMaxZ, b.m_vA.z, b.m_vB.z, b.m_vC.z });
		}
		if (flMinX <= flMaxX)
		{
			constexpr float kGhostMargin = 384.f;
			flMinX -= kGhostMargin; flMaxX += kGhostMargin;
			flMinY -= kGhostMargin; flMaxY += kGhostMargin;
			flMinZ -= kGhostMargin; flMaxZ += kGhostMargin;
			const Vector vGhostMin{ flMinX, flMinY, flMinZ };
			const Vector vGhostMax{ flMaxX, flMaxY, flMaxZ };
			uint64_t uCutsHash = 1469598103934665603ull;
			for (const auto& cut : m_cuts)
			{
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.mins.x));
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.mins.y));
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.mins.z));
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.maxs.x));
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.maxs.y));
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.maxs.z));
			}
			const bool bCacheHit = c.m_bGhostCacheValid
				&& c.m_pGhostCutGraph == m_cutGraph.get()
				&& c.m_uGhostRevision == m_revision
				&& c.m_uGhostCutCount == m_cuts.size()
				&& c.m_uGhostCutsHash == uCutsHash
				&& c.m_vGhostMin.x == vGhostMin.x && c.m_vGhostMin.y == vGhostMin.y && c.m_vGhostMin.z == vGhostMin.z
				&& c.m_vGhostMax.x == vGhostMax.x && c.m_vGhostMax.y == vGhostMax.y && c.m_vGhostMax.z == vGhostMax.z;
			if (!bCacheHit)
			{
				c.m_vCachedGhosts.clear();
				std::vector<const Pane_t*> vLocalCuts;
				for (const auto& cut : m_cuts)
				{
					if (flMaxX <= cut.mins.x || flMinX >= cut.maxs.x
						|| flMaxY <= cut.mins.y || flMinY >= cut.maxs.y
						|| flMaxZ <= cut.mins.z || flMinZ >= cut.maxs.z)
						continue;
					vLocalCuts.push_back(&cut);
				}
				if (!vLocalCuts.empty())
				{
					using namespace Clipper2Lib;
					constexpr double scale = 64.;
					auto point = [](const Vector& p) { return Point64(std::llround(p.x * scale), std::llround(p.y * scale)); };
					for (const auto& tile : m_vTiles)
					{
						if (tile.m_iTx >= kAttachedPadTileTx)
							continue;
						const float flTileMinX = float(tile.m_iTx) * kTileWorld, flTileMaxX = float(tile.m_iTx + 1) * kTileWorld;
						const float flTileMinY = float(tile.m_iTy) * kTileWorld, flTileMaxY = float(tile.m_iTy + 1) * kTileWorld;
						if (flTileMaxX < flMinX || flTileMinX > flMaxX || flTileMaxY < flMinY || flTileMinY > flMaxY)
							continue;
						for (const auto& t : tile.m_vTris)
						{
							const Vector& a = t.m_vA; const Vector& b = t.m_vB; const Vector& cc = t.m_vC;
							const float flTriMinX = std::min({ a.x, b.x, cc.x }), flTriMaxX = std::max({ a.x, b.x, cc.x });
							const float flTriMinY = std::min({ a.y, b.y, cc.y }), flTriMaxY = std::max({ a.y, b.y, cc.y });
							const float flTriMinZ = std::min({ a.z, b.z, cc.z }), flTriMaxZ = std::max({ a.z, b.z, cc.z });
							if (flTriMaxX < flMinX || flTriMinX > flMaxX || flTriMaxY < flMinY || flTriMinY > flMaxY
								|| flTriMaxZ < flMinZ || flTriMinZ > flMaxZ)
								continue;
							Paths64 clips;
							for (const Pane_t* pCut : vLocalCuts)
							{
								const auto& cut = *pCut;
								if (flTriMaxX <= cut.mins.x || flTriMinX >= cut.maxs.x
									|| flTriMaxY <= cut.mins.y || flTriMinY >= cut.maxs.y
									|| flTriMaxZ <= cut.mins.z || flTriMinZ >= cut.maxs.z)
									continue;
								const auto l = point(cut.mins), h = point(cut.maxs);
								clips.push_back({ l, Point64(h.x, l.y), h, Point64(l.x, h.y) });
							}
							if (clips.empty())
								continue;
							const Paths64 overlap = Intersect(Paths64{ { point(a), point(b), point(cc) } }, clips, FillRule::NonZero);
							if (overlap.empty())
								continue;
							Paths64 faces;
							if (Triangulate(overlap, faces) != TriangulateResult::success)
								continue;
							const Vector normal = (b - a).Cross(cc - a);
							if (std::fabs(normal.z) < 1e-5f)
								continue;
							auto lift = [&](const Point64& p)
							{
								const float x = float(p.x / scale), y = float(p.y / scale);
								return Vector{ x, y, a.z - (normal.x * (x - a.x) + normal.y * (y - a.y)) / normal.z };
							};
							for (const auto& face : faces)
							{
								if (face.size() != 3)
									continue;
								c.m_vCachedGhosts.push_back({ lift(face[0]), lift(face[1]), lift(face[2]), 7 });
							}
						}
					}
					if (!m_floors.empty() && !c.m_vCachedGhosts.empty())
					{
						std::vector<NavV2RenderTri_t> lifted;
						lifted.reserve(c.m_vCachedGhosts.size());
						for (const auto& gt : c.m_vCachedGhosts)
							lifted.push_back({ gt.m_vA, gt.m_vB, gt.m_vC, kRenderCutGhost, gt.m_iBoundary });
						for (const auto& floor : m_floors)
							LiftFloorTriangles(lifted, floor);
						c.m_vCachedGhosts.clear();
						c.m_vCachedGhosts.reserve(lifted.size());
						for (const auto& rt : lifted)
							c.m_vCachedGhosts.push_back({ rt.m_vA, rt.m_vB, rt.m_vC, rt.m_iBoundary });
					}
				}
				c.m_pGhostCutGraph = m_cutGraph.get();
				c.m_uGhostRevision = m_revision;
				c.m_uGhostCutCount = m_cuts.size();
				c.m_uGhostCutsHash = uCutsHash;
				c.m_vGhostMin = vGhostMin;
				c.m_vGhostMax = vGhostMax;
				c.m_bGhostCacheValid = true;
			}
			tris.reserve(tris.size() + c.m_vCachedGhosts.size());
			for (const auto& gt : c.m_vCachedGhosts)
				tris.push_back({ gt.m_vA, gt.m_vB, gt.m_vC, kRenderCutGhost, gt.m_iBoundary });
		}
	}
	else if (c.m_bGhostCacheValid)
	{
		c.m_vCachedGhosts.clear();
		c.m_bGhostCacheValid = false;
	}

	pSnap->m_vTris = std::move(tris);
	pSnap->m_uSurfaceCount = pSnap->m_vTris.size();
	pSnap->m_bFiltered = c.m_bFiltered;

	if (c.m_bLinksDirty)
	{
		c.m_vLinkEdges.clear();
		if (!c.m_bLinkLookupValid)
		{
			c.m_vLinkLookup.clear();
			c.m_vLinkLookup.reserve(graph.m_vLinks.size());
			for (uint32_t i = 0; i < uint32_t(graph.m_vLinks.size()); ++i)
				c.m_vLinkLookup.emplace_back(graph.m_vLinks[i].m_uFrom, i);
			std::sort(c.m_vLinkLookup.begin(), c.m_vLinkLookup.end());
			c.m_bLinkLookupValid = true;
		}
		auto fIsSelected = [&](uint32_t uNode) -> bool
		{
			return uNode < c.m_vNodeStamp.size() && c.m_vNodeStamp[uNode] == c.m_uFloodGeneration;
		};
		constexpr size_t kMaxLinkSpans = 4000;
		for (const auto& sel : c.m_vSelection)
		{
			const uint32_t uNode = sel.m_uNode;
			auto it = std::lower_bound(c.m_vLinkLookup.begin(), c.m_vLinkLookup.end(),
				std::pair<uint32_t, uint32_t>{ uNode, 0u });
			for (; it != c.m_vLinkLookup.end() && it->first == uNode; ++it)
			{
				const auto& l = graph.m_vLinks[it->second];
				if (c.m_vLinkEdges.size() + 2 <= kMaxLinkSpans)
					c.m_vLinkEdges.emplace_back(l.m_vFrom + l.fromHalf, l.m_vFrom - l.fromHalf);
				if (l.m_uTo < graph.m_uNodeCount && fIsSelected(l.m_uTo) && c.m_vLinkEdges.size() + 2 <= kMaxLinkSpans)
					c.m_vLinkEdges.emplace_back(l.m_vTo + l.toHalf, l.m_vTo - l.toHalf);
			}
		}
		c.m_bLinksDirty = false;
	}
	pSnap->m_vLinkEdges = c.m_vLinkEdges;
	pSnap->m_uGeneration = ++c.m_uSnapshotGeneration;
	c.m_uPublishedTris = pSnap->m_vTris.size();
	c.m_uPublishedLinks = pSnap->m_vLinkEdges.size();
	const std::string sStageDir = NavStage::DirForCache(m_sCachePath);
	if (!sStageDir.empty())
		NavStage::WriteRenderSnapshot(NavStage::File(sStageDir, "snapshot.bin"), *pSnap);
	{
		std::lock_guard<std::mutex> lock(m_tSnapshotMutex);
		m_pRenderSnapshot = std::move(pSnap);
	}
}

void CNavEngineV2::RenderImGui(ImDrawList* pDrawList)
{
	if (!pDrawList || !Vars::Misc::Movement::NavEngineV2::Enabled.Value || !Vars::Misc::Movement::NavEngineV2::Draw.Value)
		return;
	if (!I::EngineClient || !I::EngineClient->IsInGame())
		return;

	std::shared_ptr<const NavV2RenderSnapshot_t> pSnapshot;
	{
		std::lock_guard<std::mutex> lock(m_tSnapshotMutex);
		pSnapshot = m_pRenderSnapshot;
	}
	if (!pSnapshot || pSnapshot->m_vTris.empty())
		return;

	const ImVec2 vDisplay = ImGui::GetIO().DisplaySize;
	if (vDisplay.x <= 0.f || vDisplay.y <= 0.f)
		return;
	const float flScrW = float(H::Draw.m_nScreenW > 0 ? H::Draw.m_nScreenW : int(vDisplay.x));
	const float flScrH = float(H::Draw.m_nScreenH > 0 ? H::Draw.m_nScreenH : int(vDisplay.y));
	const auto& m = H::Draw.m_mWorldToProjection;

	struct ClipV_t { float x, y, z, w; };
	auto fClip = [&](const Vector& v) -> ClipV_t
	{
		return {
			m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z + m[0][3],
			m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z + m[1][3],
			m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z + m[2][3],
			m[3][0] * v.x + m[3][1] * v.y + m[3][2] * v.z + m[3][3]
		};
	};
	auto fToScreen = [&](const ClipV_t& c, ImVec2& out)
	{
		const float flInv = 1.f / c.w;
		out.x = (c.x * flInv * 0.5f + 0.5f) * flScrW;
		out.y = (0.5f - c.y * flInv * 0.5f) * flScrH;
	};
	auto fClipTri = [&](const Vector& wa, const Vector& wb, const Vector& wc, ImVec2* pOut, int& iOut) -> bool
	{
		constexpr float kNearW = 0.01f;
		const ClipV_t in[3] = { fClip(wa), fClip(wb), fClip(wc) };
		ClipV_t outC[4];
		int n = 0;
		for (int i = 0; i < 3; ++i)
		{
			const ClipV_t& p = in[i];
			const ClipV_t& q = in[(i + 1) % 3];
			const bool bPIn = p.w >= kNearW;
			const bool bQIn = q.w >= kNearW;
			if (bPIn)
				outC[n++] = p;
			if (bPIn != bQIn)
			{
				const float t = (kNearW - p.w) / (q.w - p.w);
				outC[n++] = { p.x + (q.x - p.x) * t, p.y + (q.y - p.y) * t, p.z + (q.z - p.z) * t, kNearW };
			}
		}
		if (n < 3)
			return false;
		ImVec2 vProj[4];
		for (int i = 0; i < n; ++i)
			fToScreen(outC[i], vProj[i]);
		ImVec2 vA[10], vB[10];
		for (int i = 0; i < n; ++i)
			vA[i] = vProj[i];
		int nCur = n;
		for (int edge = 0; edge < 4 && nCur > 0; ++edge)
		{
			int nNext = 0;
			for (int i = 0; i < nCur; ++i)
			{
				const ImVec2 p = vA[i], q = vA[(i + 1) % nCur];
				bool bP = false, bQ = false;
				switch (edge)
				{
				case 0: bP = p.x >= 0.f; bQ = q.x >= 0.f; break;
				case 1: bP = p.x <= flScrW; bQ = q.x <= flScrW; break;
				case 2: bP = p.y >= 0.f; bQ = q.y >= 0.f; break;
				default: bP = p.y <= flScrH; bQ = q.y <= flScrH; break;
				}
				if (bP)
					vB[nNext++] = p;
				if (bP != bQ)
				{
					if (edge < 2)
					{
						const float flX = edge == 0 ? 0.f : flScrW;
						const float t = (flX - p.x) / (q.x - p.x);
						vB[nNext++] = { flX, p.y + (q.y - p.y) * t };
					}
					else
					{
						const float flY = edge == 2 ? 0.f : flScrH;
						const float t = (flY - p.y) / (q.y - p.y);
						vB[nNext++] = { p.x + (q.x - p.x) * t, flY };
					}
				}
			}
			for (int i = 0; i < nNext; ++i)
				vA[i] = vB[i];
			nCur = nNext;
		}
		if (nCur < 3)
			return false;
		for (int i = 0; i < nCur; ++i)
			pOut[i] = vA[i];
		iOut = nCur;
		return true;
	};
	auto fClipEdge = [&](const Vector& w0, const Vector& w1, ImVec2& s0, ImVec2& s1) -> bool
	{
		Vec3 v0 = {}, v1 = {};
		if (!SDK::ClipSegmentToScreen(w0, w1, v0, v1))
			return false;
		s0.x = v0.x; s0.y = v0.y; s1.x = v1.x; s1.y = v1.y;
		const float flDx = s1.x - s0.x, flDy = s1.y - s0.y;
		float flT0 = 0.f, flT1 = 1.f;
		auto fClip2 = [&](float flP, float flQ) -> bool
		{
			if (std::fabs(flP) < 1e-8f)
				return flQ >= 0.f;
			const float r = flQ / flP;
			if (flP < 0.f)
			{
				if (r > flT1) return false;
				if (r > flT0) flT0 = r;
			}
			else
			{
				if (r < flT0) return false;
				if (r < flT1) flT1 = r;
			}
			return true;
		};
		if (!fClip2(-flDx, s0.x) || !fClip2(flDx, flScrW - s0.x)
			|| !fClip2(-flDy, s0.y) || !fClip2(flDy, flScrH - s0.y))
			return false;
		const ImVec2 a = { s0.x + flT0 * flDx, s0.y + flT0 * flDy };
		const ImVec2 b = { s0.x + flT1 * flDx, s0.y + flT1 * flDy };
		s0 = a; s1 = b;
		return true;
	};

	auto fColor = [](const Color_t& color, int iOpacity) -> ImU32
	{
		const float flA = std::clamp(float(color.a) * float(std::clamp(iOpacity, 0, 100)) / 100.f, 0.f, 255.f);
		return IM_COL32(int(color.r), int(color.g), int(color.b), int(std::lround(flA)));
	};
	using namespace Vars::Misc::Movement;
	int iFillOpacity = std::clamp(NavEngineV2::FillOpacity.Value, 0, 100);
	int iBoundaryOpacity = std::clamp(NavEngineV2::BoundaryOpacity.Value, 0, 100);
	int iInternalOpacity = std::clamp(NavEngineV2::InternalOpacity.Value, 0, 100);
	const int iLinkOpacity = std::clamp(NavEngineV2::LinkOpacity.Value, 0, 100);
	if (iFillOpacity > 0 && iBoundaryOpacity == 0)
		iBoundaryOpacity = 25;
	ImU32 uFill[8] = {}, uBoundary[8] = {}, uInternal[8] = {};
	const std::pair<const Color_t*, int> aStyles[8] = {
		{ nullptr, 1 },
		{ &NavEngineV2::StandardColor.Value, kNavV2AreaStand },
		{ &NavEngineV2::CrouchColor.Value, kNavV2AreaCrouch },
		{ &NavEngineV2::SlopeColor.Value, kNavV2AreaSlope },
		{ &NavEngineV2::JumpColor.Value, kRenderJump },
		{ &NavEngineV2::JumpColor.Value, kRenderDuckJump },
		{ &NavEngineV2::DropColor.Value, kRenderDrop },
		{ &NavEngineV2::CutGhostColor.Value, kRenderCutGhost }
	};
	for (int i = 0; i < 8; ++i)
	{
		if (!aStyles[i].first)
			continue;
		uFill[i] = fColor(*aStyles[i].first, iFillOpacity);
		uBoundary[i] = fColor(*aStyles[i].first, iBoundaryOpacity);
		uInternal[i] = fColor(*aStyles[i].first, iInternalOpacity);
	}
	const ImU32 uLink = fColor(NavEngineV2::LinkColor.Value, iLinkOpacity);
	const bool bDrawLinks = NavEngineV2::DrawLinks.Value;

	struct Admitted_t
	{
		ImVec2 m_vPoly[10];
		int m_iCount = 0;
		uint8_t m_iStyle = 1;
		uint8_t m_iBoundary = 0;
		bool m_bSeg[3] = {};
		ImVec2 m_vSegA[3] = {};
		ImVec2 m_vSegB[3] = {};
	};
	constexpr size_t kMaxTris = 12000;
	static thread_local std::vector<Admitted_t> vAdmitted;
	vAdmitted.clear();
	const size_t uNeedReserve = std::min(pSnapshot->m_vTris.size(), kMaxTris);
	if (vAdmitted.capacity() < uNeedReserve)
		vAdmitted.reserve(uNeedReserve);
	for (const auto& tr : pSnapshot->m_vTris)
	{
		if (vAdmitted.size() >= kMaxTris)
			break;
		Admitted_t a{};
		if (!fClipTri(tr.m_vA, tr.m_vB, tr.m_vC, a.m_vPoly, a.m_iCount))
			continue;
		// Reject degenerate projected polygons as one unit (fill + edges).
		float flArea2 = 0.f;
		for (int i = 0; i < a.m_iCount; ++i)
		{
			const ImVec2& p = a.m_vPoly[i];
			const ImVec2& q = a.m_vPoly[(i + 1) % a.m_iCount];
			flArea2 += p.x * q.y - q.x * p.y;
		}
		if (std::fabs(flArea2) < 0.5f)
			continue;
		const Vector* v0[3] = { &tr.m_vA, &tr.m_vB, &tr.m_vC };
		const Vector* v1[3] = { &tr.m_vB, &tr.m_vC, &tr.m_vA };
		for (int edge = 0; edge < 3; ++edge)
			a.m_bSeg[edge] = fClipEdge(*v0[edge], *v1[edge], a.m_vSegA[edge], a.m_vSegB[edge]);
		a.m_iStyle = std::min<uint8_t>(tr.m_iArea, 7);
		a.m_iBoundary = tr.m_iBoundary;
		vAdmitted.push_back(a);
	}

	if (iFillOpacity > 0)
	{
		for (const auto& a : vAdmitted)
			pDrawList->AddConvexPolyFilled(a.m_vPoly, a.m_iCount, uFill[a.m_iStyle]);
	}
	for (const auto& a : vAdmitted)
	{
		if (!a.m_iBoundary)
			continue;
		for (int edge = 0; edge < 3; ++edge)
		{
			if (!a.m_bSeg[edge] || !(a.m_iBoundary & (1u << edge)))
				continue;
			pDrawList->AddLine(a.m_vSegA[edge], a.m_vSegB[edge], uBoundary[a.m_iStyle], 1.6f);
		}
	}
	if (iInternalOpacity > 0)
	{
		for (const auto& a : vAdmitted)
		{
			for (int edge = 0; edge < 3; ++edge)
			{
				if (!a.m_bSeg[edge] || (a.m_iBoundary & (1u << edge)))
					continue;
				pDrawList->AddLine(a.m_vSegA[edge], a.m_vSegB[edge], uInternal[a.m_iStyle], 1.0f);
			}
		}
	}
	if (bDrawLinks && iLinkOpacity > 0)
	{
		for (const auto& [w0, w1] : pSnapshot->m_vLinkEdges)
		{
			ImVec2 s0, s1;
			if (!fClipEdge(w0, w1, s0, s1))
				continue;
			if (w0.DistToSqr(w1) < 0.01f)
				pDrawList->AddCircleFilled(s0, 2.5f, uLink);
			else
				pDrawList->AddLine(s0, s1, uLink, 2.4f);
		}
	}
}

// -----------------------------------------------------------------------------
// Main thread tick
// -----------------------------------------------------------------------------
void CNavEngineV2::Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	if (!Vars::Misc::Movement::NavEngineV2::Enabled.Value)
		return;

	// Secondary engine: only one navigation engine may run at once.
	if (Vars::Misc::Movement::NavEngine::Enabled.Value)
		Vars::Misc::Movement::NavEngine::Enabled.Value = false;

	if (!I::EngineClient || !I::EngineClient->IsInGame())
	{
		if (m_ePhase != EPhase::Idle || !m_sMapName.empty())
			Reset();
		return;
	}

	const char* szLevelName = I::EngineClient->GetLevelName();
	if (!szLevelName || !*szLevelName)
		return;
	static auto steps = H::ConVars.FindVar("sv_stepsize");
	const float rawStep = steps ? steps->GetFloat() : TFGame::STEP_HEIGHT;
	const float step = std::isfinite(rawStep) && rawStep >= 0.f ? std::min(rawStep, kDropThreshold) : TFGame::STEP_HEIGHT;
	if (m_sMapName != szLevelName || (m_flStepHeight != step && m_ePhase != EPhase::Baking))
	{
		m_flStepHeight = step;
		ResetMap(szLevelName);
	}

	if (pLocal)
		m_vLastOrigin = pLocal->GetAbsOrigin();

	if (m_ePhase == EPhase::Idle)
		BeginMapLoad();
	else if (m_ePhase == EPhase::Baking && m_pBake)
	{
		const size_t uTotal = m_pBake->m_vTileTx.size();
		if (m_pBake->m_uCompleted.load(std::memory_order_acquire) >= uTotal)
			OnBakeComplete();
	}
	else if (m_ePhase == EPhase::Ready)
	{
		UpdateCuts(pLocal);
		if (!Vars::Misc::Movement::NavEngineV2::Draw.Value || !pLocal)
		{
			ClearVisualCache();
			return;
		}
		const CNavEngineV2& activeGraph = m_cutGraph ? *m_cutGraph : *this;
		UpdateVisualCache(activeGraph, pLocal);
	}
}

void CNavEngineV2::WriteDiag(const char* szStage) const
{
	try
	{
		std::ofstream f = OpenNavDiagFile("navv2_diag.txt", true);
		if (!f)
			return;
		f << std::format("map={} stage={} cache={} tiles={} ({}x{}) tris={} nodes={} links={} drop={} jump={} comps={} keptComps={} keptNodes={} keptTris={} keptDrop={} keptJump={} anchors={} inputTris={} walkableInput={} geoMs={:.2f} bakeMs={:.2f} finalizeMs={:.2f} cacheMs={:.2f} cachePath={}\n",
			m_sMapStem, szStage, m_bCacheHit ? 1 : 0, m_vTiles.size(), m_iTileCountX, m_iTileCountY,
			m_iKeptTris, m_uNodeCount, m_vLinks.size(), m_iKeptDrops, m_iKeptJumps, m_uComponentCount, m_uKeptComponents,
			m_uKeptNodes, m_iKeptTris, m_iKeptDrops, m_iKeptJumps, m_vAnchors.size(),
			m_iGeoInputTris, m_iWalkableInputTris, m_flGeoMs, m_flBakeMs, m_flFinalizeMs, m_flCacheMs, m_sCachePath);
	}
	catch (...) {}
}
