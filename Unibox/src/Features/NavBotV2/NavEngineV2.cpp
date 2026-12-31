#include "NavEngineV2.h"
#include "NavV2Geometry.h"
#include "../../Utils/NetVars/NetVars.h"
#include "../../Utils/Hooks/Hooks.h"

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

// The graph module also includes routing, cuts and traversal spans.
#include "NavV2Mailboxes.inl"
#include "NavV2VisualState.inl"
#include "NavV2Helpers.inl"
#include "NavV2Bake.inl"
#include "NavV2PathWorker.inl"
#include "NavV2MapEvents.inl"
#include "NavV2Hazards.inl"
#include "NavV2Cache.inl"
#include "NavV2Graph.inl"
#include "NavV2Visuals.inl"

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
	m_pBspPvs.reset();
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
	m_sStageDir.clear();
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

	// Keep the V2 cache beside the map, separate from installed .nav files.
	std::filesystem::path tCacheDir = tGameDir / "maps";
	if (std::filesystem::is_regular_file(tBspPath, ec))
		tCacheDir = tBspPath.parent_path();
	m_sCachePath = (tCacheDir / (m_sMapStem + ".navc")).string();
	// Resolve capture settings once per map, outside the animation loop.
	m_sStageDir = NavStage::DirForCache(m_sCachePath);
	if (!m_sStageDir.empty())
	{
		std::filesystem::create_directories(std::filesystem::path(m_sStageDir) / "spans", ec);
		if (ec)
			m_sStageDir.clear();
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
