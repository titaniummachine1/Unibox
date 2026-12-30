#include "NavEngine.h"
#include "CornerRoute.h"
#include "PathFunnel.h"
#include "NavPathOptions.h"
#include "NavCheckpoint.h"
#include "NavSteering.h"
#include "NavDoorWake.h"
#include "../NavBotV2/NavEngineV2.h"
#include "PathWorker.h"
#include "Hazards.h"
#include "Jobs/NavBotJobs.h"
#include "Objectives.h"
#include "NavBotCore.h"
#include "../Configs/Configs.h"
#include "../Ticks/Ticks.h"
#include "../Misc/Misc.h"
#include "BotUtils.h"
#include "Generator/NavAutogen.h"
#include "../FollowBot/FollowBot.h"
#include "../Simulation/MovementSimulation/MovementSimulation.h"
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <numeric>
#include <unordered_map>

static uint32_t s_v2RouteRevision = 0;

namespace
{
	struct DoorPoseCache_t
	{
		Vector m_vOrigin = {};
		Vector m_vAngles = {};
	};
	std::unordered_map<int, DoorPoseCache_t> s_tDoorPoseCache;
	bool s_bDoorWake = false;
	struct DestinationTickState_t
	{
		int m_iLastUpdateTick = 0;
		int m_iPendingTick = 0;
		int m_iBeforePendingTick = 0;
		float m_flReuseScale = 1.f;
		bool m_bForceRepath = false;
	};
	DestinationTickState_t s_tDestinationTicks;
}

namespace NavDoorWake
{
	void Notify()
	{
		s_bDoorWake = true;
	}
}

namespace NavPathOptions
{
	void SetReuseScale(float flScale)
	{
		if (std::isfinite(flScale))
			s_tDestinationTicks.m_flReuseScale = std::clamp(flScale, 0.f, 4.f);
	}

	float GetReuseScale()
	{
		return s_tDestinationTicks.m_flReuseScale;
	}

	bool NavTo(const Vector& vDestination, PriorityListEnum::PriorityListEnum ePriority,
		bool bShouldRepath, bool bIgnoreTraces, bool bForceRepath, float flReuseScale)
	{
		struct Restore_t
		{
			DestinationTickState_t& m_state;
			float m_flScale = 0.f;
			bool m_bForce = false;
			Restore_t(DestinationTickState_t& state) : m_state(state), m_flScale(state.m_flReuseScale), m_bForce(state.m_bForceRepath) {}
			~Restore_t()
			{
				m_state.m_flReuseScale = m_flScale;
				m_state.m_bForceRepath = m_bForce;
			}
		} restore(s_tDestinationTicks);
		if (std::isfinite(flReuseScale) && flReuseScale >= 0.f)
			s_tDestinationTicks.m_flReuseScale = std::clamp(flReuseScale, 0.f, 4.f);
		s_tDestinationTicks.m_bForceRepath = bForceRepath;
		return F::NavEngine.NavTo(vDestination, ePriority, bShouldRepath, bIgnoreTraces);
	}
}

static uint32_t GetSeededValue(uint64_t uSeed, uint32_t uDomain)
{
	uint64_t uValue = uSeed ^ (static_cast<uint64_t>(uDomain) * 0x9e3779b97f4a7c15ull);
	uValue ^= uValue >> 30;
	uValue *= 0xbf58476d1ce4e5b9ull;
	uValue ^= uValue >> 27;
	uValue *= 0x94d049bb133111ebull;
	uValue ^= uValue >> 31;
	return static_cast<uint32_t>(uValue);
}

static int GetTransientVischeckExpireTick()
{
	const float flSeconds = std::clamp(static_cast<float>(Vars::Misc::Movement::NavEngine::VischeckCacheTime.Value), 10.f, 500.f);
	return TICKCOUNT_TIMESTAMP(flSeconds);
}

// Shrinking-circle destination hysteresis: immediately after planning the
// route stays reusable while a moving target stays inside 96hu; the radius
// shrinks linearly to 2hu over 2s, so slow/stationary targets are not replanned
// every tick while fast movers cross it and replan as fast as needed.
static float GetDestinationReuseRadius(int iNow, int iLastUpdateTick)
{
	const float flScale = std::isfinite(s_tDestinationTicks.m_flReuseScale)
		? std::clamp(s_tDestinationTicks.m_flReuseScale, 0.f, 4.f) : 1.f;
	if (flScale <= 0.f)
		return 0.f;
	const float flElapsed = (iLastUpdateTick > 0 && I::GlobalVars)
		? std::max(0.f, float(iNow - iLastUpdateTick) * I::GlobalVars->interval_per_tick)
		: 2.f;
	return (96.f + (2.f - 96.f) * std::clamp(flElapsed / 2.f, 0.f, 1.f)) * flScale;
}

static bool IsDoorEntity(CBaseEntity* pEntity)
{
	if (!pEntity)
		return false;

	const auto nClassID = pEntity->GetClassID();
	if (nClassID == ETFClassID::CBaseDoor || nClassID == ETFClassID::CBasePropDoor)
		return true;
	// Some campaign/event maps use func_movelinear brush gates.
	return F::NavEngineV2.IsMoveLinearEntity(pEntity);
}

static bool ComputeDoorProbe(CBaseEntity* pDoor, const Vector& vClosedOrigin, const Vector& vClosedAngles,
	Vector& vCenter, Vector& vNormal, float& flHalfThick, float& flFloorZ)
{
	if (!pDoor)
		return false;
	Vector vMins = {}, vMaxs = {};
	bool bHaveBounds = false;
	if (ICollideable* pCol = pDoor->GetCollideable())
	{
		const Vector a = pCol->OBBMins();
		const Vector b = pCol->OBBMaxs();
		if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z)
			&& std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z)
			&& b.x > a.x + 0.05f && b.y > a.y + 0.05f && b.z > a.z + 0.05f)
		{
			vMins = a;
			vMaxs = b;
			bHaveBounds = true;
		}
	}
	if (!bHaveBounds)
	{
		vMins = pDoor->m_vecMins();
		vMaxs = pDoor->m_vecMaxs();
		if (!(vMaxs.x > vMins.x + 0.05f && vMaxs.y > vMins.y + 0.05f && vMaxs.z > vMins.z + 0.05f))
			return false;
	}
	matrix3x4 tMat{};
	Math::AngleMatrix(vClosedAngles, tMat, true);
	tMat[0][3] = vClosedOrigin.x;
	tMat[1][3] = vClosedOrigin.y;
	tMat[2][3] = vClosedOrigin.z;

	const float flDx = vMaxs.x - vMins.x;
	const float flDy = vMaxs.y - vMins.y;
	const int iAxis = flDx <= flDy ? 0 : 1;
	vNormal = { tMat[0][iAxis], tMat[1][iAxis], 0.f };
	const float flLen = std::sqrt(vNormal.x * vNormal.x + vNormal.y * vNormal.y);
	if (flLen < 0.5f)
		return false;
	vNormal.x /= flLen;
	vNormal.y /= flLen;

	const Vector vLCenter{ (vMins.x + vMaxs.x) * 0.5f, (vMins.y + vMaxs.y) * 0.5f, (vMins.z + vMaxs.z) * 0.5f };
	vCenter = {
		tMat[0][0] * vLCenter.x + tMat[0][1] * vLCenter.y + tMat[0][2] * vLCenter.z + tMat[0][3],
		tMat[1][0] * vLCenter.x + tMat[1][1] * vLCenter.y + tMat[1][2] * vLCenter.z + tMat[1][3],
		tMat[2][0] * vLCenter.x + tMat[2][1] * vLCenter.y + tMat[2][2] * vLCenter.z + tMat[2][3]
	};
	float flMinZ = FLT_MAX;
	bool bFinite = true;
	for (int c = 0; c < 8; ++c)
	{
		const Vector local = {
			(c & 1) ? vMaxs.x : vMins.x,
			(c & 2) ? vMaxs.y : vMins.y,
			(c & 4) ? vMaxs.z : vMins.z
		};
		const float z = tMat[2][0] * local.x + tMat[2][1] * local.y + tMat[2][2] * local.z + tMat[2][3];
		if (!std::isfinite(z))
		{
			bFinite = false;
			break;
		}
		flMinZ = std::min(flMinZ, z);
	}
	if (!bFinite || !std::isfinite(vCenter.x) || !std::isfinite(vCenter.y) || !std::isfinite(vCenter.z))
		return false;
	vCenter.z = flMinZ;
	flHalfThick = 0.5f * (iAxis == 0 ? flDx : flDy);
	flFloorZ = flMinZ;
	return true;
}

static bool DoorPassableByHull(CTFPlayer* pLocal, CBaseEntity* pDoor, const BlockedDoor_t& tDoor)
{
	if (!I::EngineTrace)
		return true;
	Vector vCenter{}, vNormal{};
	float flHalfThick = 0.f, flFloorZ = 0.f;
	if (!ComputeDoorProbe(pDoor, tDoor.m_vClosedOrigin, tDoor.m_vClosedAngles, vCenter, vNormal, flHalfThick, flFloorZ))
		return true;
	Vector vBase = vCenter;
	vBase.z += 1.f;
	const float flReach = flHalfThick + 64.f;
	const Vector vA = vBase - vNormal * flReach;
	const Vector vB = vBase + vNormal * flReach;
	// Ignore low floor/step lips near the threshold while keeping the top at
	// standing height; a closed slab still intersects this core hull.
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

struct GroundMotion_t
{
	Vector drift;
	float friction, stopSpeed, accel, surface, dt;
};

static GroundMotion_t GroundMotion(CTFPlayer* pLocal)
{
	static auto sv_friction = H::ConVars.FindVar("sv_friction");
	static auto sv_stopspeed = H::ConVars.FindVar("sv_stopspeed");
	static auto sv_accelerate = H::ConVars.FindVar("sv_accelerate");
	const float dt = I::GlobalVars->interval_per_tick;
	const float surface = pLocal->m_surfaceFriction();
	const float friction = sv_friction ? sv_friction->GetFloat() : 4.f;
	const float stopSpeed = sv_stopspeed ? sv_stopspeed->GetFloat() : 100.f;
	const float accel = sv_accelerate ? sv_accelerate->GetFloat() : 10.f;
	return { NavSteering::GroundVelocity(pLocal->m_vecVelocity(), friction * surface, stopSpeed, dt),
		friction, stopSpeed, accel, surface, dt };
}

static Vector AccurateWalkDirection(CTFPlayer* pLocal, const Vector& vDelta, float flScale, bool bJump,
	const Vector& vTargetVelocity)
{
	const float flDt = I::GlobalVars->interval_per_tick;
	const float flSurface = pLocal->m_surfaceFriction();
	const float flWish = std::min(450.f * flScale, pLocal->m_flMaxspeed());
	if (flWish <= 0.f || flSurface <= 0.f || flDt <= 0.f)
		return vDelta.Normalized2D();
	const Vector vVelocity = pLocal->m_vecVelocity();
	// Solve in the target frame without changing Source's player-relative speed cap.
	const Vector vBase = pLocal->m_vecBaseVelocity() - vTargetVelocity;
	if (pLocal->m_nWaterLevel() >= 2)
	{
		// WaterMove limits gain by remaining swim speed, not by projection.
		static auto sv_friction = H::ConVars.FindVar("sv_friction");
		static auto sv_accelerate = H::ConVars.FindVar("sv_accelerate");
		const float flFriction = sv_friction ? sv_friction->GetFloat() : 4.f;
		const float flAccel = sv_accelerate ? sv_accelerate->GetFloat() : 10.f;
		const Vector vDrift = vVelocity * std::max(0.f, 1.f - flFriction * flSurface * flDt);
		const float flSwim = flWish * 0.8f;
		const float flGain = std::min(flAccel * flSwim * flDt * flSurface, flSwim - vDrift.Length());
		return NavSteering::Align(vDelta, vDrift, flGain, FLT_MAX, vBase);
	}
	if (bJump || !pLocal->IsOnGround())
	{
		static auto sv_airaccelerate = H::ConVars.FindVar("sv_airaccelerate");
		static auto tf_movement_aircurrent_aircontrol_mult = H::ConVars.FindVar("tf_movement_aircurrent_aircontrol_mult");
		float flAirAccel = sv_airaccelerate ? sv_airaccelerate->GetFloat() : 10.f;
		if (tf_movement_aircurrent_aircontrol_mult && pLocal->InCond(TF_COND_AIR_CURRENT))
			flAirAccel *= tf_movement_aircurrent_aircontrol_mult->GetFloat();
		const float flCap = std::min(flWish, CMovementSimulation::GetAirSpeedCap(pLocal));
		return NavSteering::Align(vDelta, vVelocity, flAirAccel * flWish * flDt * flSurface, flCap, vBase);
	}
	auto motion = GroundMotion(pLocal);
	const float flSpeed = pLocal->IsDucking() ? flWish / 3.f : flWish;
	if (motion.accel > 0.f && flSpeed * motion.accel < 100.f * motion.friction)
		motion.accel = std::max(motion.drift.Length2D(), motion.stopSpeed) * motion.friction / flSpeed + 1.f;
	return NavSteering::Align(vDelta, motion.drift, motion.accel * flSpeed * flDt * flSurface, flSpeed, vBase);
}

static void WalkToAccurate(CUserCmd* pCmd, CTFPlayer* pLocal, const Vector& vOrigin, const Vector& vTo,
	float flScale = 1.f, const Vector& vTargetVelocity = {})
{
	if (!Vars::Misc::Movement::NavEngine::AccurateMovement.Value)
		return SDK::WalkTo(pCmd, pLocal, vOrigin, vTo, flScale);
	const Vector vWish = AccurateWalkDirection(pLocal, vTo - vOrigin, flScale, (pCmd->buttons & IN_JUMP) != 0, vTargetVelocity);
	SDK::WalkTo(pCmd, pLocal, Vector{}, vWish, flScale);
}

static bool BrakeAtDestination(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	const auto motion = GroundMotion(pLocal);
	const float crop = pLocal->IsDucking() ? 1.f / 3.f : 1.f;
	const float maxWish = std::min(450.f, pLocal->m_flMaxspeed()) * crop;
	const float wish = NavSteering::BrakeInput(motion.drift.Length2D(), maxWish, motion.accel, motion.surface, motion.friction, motion.dt);
	pCmd->forwardmove = pCmd->sidemove = 0.f;
	if (wish <= 0.f)
		return false;
	SDK::WalkTo(pCmd, pLocal, Vector{}, -motion.drift, wish / (450.f * crop));
	return true;
}

static constexpr const char* kDestinationBlacklisted = "Destination blacklisted";

static int GetNativeBlockExpireTick(CBaseEntity* pBlocker)
{
	if (!pBlocker || IsDoorEntity(pBlocker))
		return TICKCOUNT_TIMESTAMP(2.f);

	return TICKCOUNT_TIMESTAMP(0.4f);
}

static int GetHullBlockExpireTick(CBaseEntity* pBlocker, bool bGap)
{
	if (!bGap && pBlocker && pBlocker->entindex() > 0)
		return GetNativeBlockExpireTick(pBlocker);

	return GetTransientVischeckExpireTick();
}

static void MarkConnection(CMap& tMap, CNavArea* pFrom, CNavArea* pTo, bool bPassable, int iExpireTick, bool bStuckBlacklist = false)
{
	auto& tEntry = tMap.m_mVischeckCache[AreaPair_t(pFrom, pTo)];
	tEntry.m_iExpireTick = iExpireTick;
	tEntry.m_eVischeckState = bPassable ? VischeckStateEnum::Visible : VischeckStateEnum::NotVisible;
	tEntry.m_bPassable = bPassable;
	tEntry.m_bStuckBlacklist = bStuckBlacklist;
	tEntry.m_flReachSpeed = 0.f;
	if (!bPassable)
		tEntry.m_flCachedCost = std::numeric_limits<float>::max();
}

class CTraceFilterDoors : public ITraceFilter
{
public:
	bool ShouldHitEntity(IHandleEntity* pHandleEntity, int) override
	{
		return IsDoorEntity(reinterpret_cast<CBaseEntity*>(pHandleEntity));
	}
	TraceType_t GetTraceType() const override { return TRACE_EVERYTHING; }
};

static Crumb_t ToCrumb(const CachedPathCrumb_t& tCached)
{
	Crumb_t tCrumb{};
	tCrumb.m_pNavArea = tCached.m_pNavArea;
	tCrumb.m_pTargetArea = tCached.m_pTargetArea;
	tCrumb.m_vPos = tCached.m_vPos;
	tCrumb.m_vApproachDir = tCached.m_vApproachDir;
	tCrumb.m_vLanding = tCached.m_vLanding;
	tCrumb.m_bRequiresDrop = tCached.m_bRequiresDrop;
	tCrumb.m_bRequiresJump = tCached.m_bRequiresJump;
	tCrumb.m_bRequiresCrouch = tCached.m_bRequiresCrouch;
	tCrumb.m_bCompactDrop = tCached.m_bCompactDrop;
	tCrumb.m_flDropHeight = tCached.m_flDropHeight;
	tCrumb.m_flJumpHeight = tCached.m_flJumpHeight;
	tCrumb.m_flApproachDistance = tCached.m_flApproachDistance;
	return tCrumb;
}

bool CNavEngine::IsCompactDropCrumb(const Crumb_t& tCrumb) const
{
	if (!tCrumb.m_bRequiresDrop)
		return false;
	if (tCrumb.m_bCompactDrop)
		return true;
	if (m_pMap && m_pMap->IsAreaValid(tCrumb.m_pTargetArea))
	{
		const CNavArea* pTargetArea = tCrumb.m_pTargetArea;
		if (std::min(pTargetArea->m_vSeCorner.x - pTargetArea->m_vNwCorner.x,
			pTargetArea->m_vSeCorner.y - pTargetArea->m_vNwCorner.y) <= 160.f)
			return true;
	}
	return false;
}

bool CNavEngine::IsPayloadEscortPaceState(CTFPlayer* pLocal, const Vector& vLocalOrigin)
{
	if (!pLocal || F::GameObjectiveController.m_eGameMode != TF_GAMETYPE_ESCORT)
		return false;
	if (m_eCurrentPriority != PriorityListEnum::Capture)
		return false;

	auto pPayload = F::PLController.GetClosestPayload(vLocalOrigin, pLocal->m_iTeamNum());
	if (!pPayload) return false;

	constexpr float flEscortRadius = 120.0f;
	constexpr float flMaxHeight = PLAYER_JUMP_HEIGHT + 24.0f;
	constexpr float flMoveThreshold = 4.0f;
	constexpr float flMoveGrace = 0.35f;

	Vector vPayloadPos = pPayload->GetAbsOrigin();
	if (std::fabs(vPayloadPos.z - vLocalOrigin.z) > flMaxHeight) return false;
	if (vPayloadPos.DistTo2DSqr(vLocalOrigin) > flEscortRadius * flEscortRadius) return false;

	const int iIdx = pLocal->m_iTeamNum() - TF_TEAM_RED;
	if (iIdx < 0 || iIdx >= static_cast<int>(m_aPayloadPos.size())) return false;

	if (m_aSeenPayload[iIdx])
	{
		if (vPayloadPos.DistToSqr(m_aPayloadPos[iIdx]) >= flMoveThreshold * flMoveThreshold)
			m_aPayloadMoveTime[iIdx] = I::GlobalVars->curtime;
	}
	else
	{
		m_aSeenPayload[iIdx] = true;
	}
	m_aPayloadPos[iIdx] = vPayloadPos;

	return I::GlobalVars->curtime - m_aPayloadMoveTime[iIdx] <= flMoveGrace;
}

CNavEngine::CNavEngine()
	: m_pPathWorker(std::make_unique<PathWorker::CPathWorker>())
{
}

CNavEngine::~CNavEngine() = default;

bool CNavEngine::IsSetupTime()
{
	if (Vars::Misc::Movement::NavEngine::PathInSetup.Value)
		return false;

	if (!m_tSetupCheck.Run(0.5f))
		return m_bSetupTime;

	const auto pGameRules = I::TFGameRules();
	if (!pGameRules || pGameRules->m_bPlayingMannVsMachine())
	{
		m_bSetupTime = false;
		return false;
	}

	const bool bSetupState = pGameRules->m_bInSetup()
		|| pGameRules->m_iRoundState() == GR_STATE_PREROUND;
	if (!bSetupState)
	{
		m_bSetupTime = false;
		return false;
	}

	const auto pLocal = H::Entities.GetLocal();
	const int iTeam = pLocal ? pLocal->m_iTeamNum() : 0;
	if (iTeam != TF_TEAM_BLUE && iTeam != TF_TEAM_RED)
	{
		m_bSetupTime = false;
		return false;
	}

	const bool bHasOwnGate = iTeam == TF_TEAM_BLUE ? m_bMapHasBlueSetupGate
		: m_bMapHasRedSetupGate;
	m_bSetupTime = pGameRules->m_iRoundState() == GR_STATE_PREROUND || bHasOwnGate;
	return m_bSetupTime;
}

bool CNavEngine::IsVectorVisibleNavigation(const Vector vFrom, const Vector vTo, unsigned int nMask)
{
	CGameTrace trace = {};
	CTraceFilterNavigation filter;
	SDK::Trace(vFrom, vTo, nMask, &filter, &trace);
	return trace.fraction == 1.0f;
}

bool CNavEngine::IsPlayerPassableNavigation(CTFPlayer* pLocal, const Vector vFrom, Vector vTo,
	unsigned int nMask, bool* pbNeedsCrouch, CBaseEntity** ppBlocker)
{
	if (!pLocal) return false;
	if (pbNeedsCrouch) *pbNeedsCrouch = false;
	if (ppBlocker) *ppBlocker = nullptr;

	const Vector vDelta = vTo - vFrom;
	if (vDelta.LengthSqr() < 64.f) return true;
	if (vTo.z - vFrom.z > PLAYER_JUMP_HEIGHT) return false;

	CTraceFilterNavigation tFilter(pLocal);
	PathHullSegment_t tSegment{};
	bool bCrouch = false;
	CBaseEntity* pHit = nullptr;
	if (NavHull::WalkHull(&tFilter, vFrom, vTo, HALF_PLAYER_WIDTH, true, bCrouch, tSegment, pHit))
	{
		if (pbNeedsCrouch) *pbNeedsCrouch = bCrouch;
		return true;
	}
	if (ppBlocker)
		*ppBlocker = pHit;
	return false;
}

bool CNavEngine::HasDirectRoute(CTFPlayer* pLocal, const Vector& vFrom, const Vector& vTo)
{
	CTraceFilterNavigation tFilter(pLocal);
	PathHullSegment_t tSegment{};
	bool bCrouch = false;
	CBaseEntity* pHit = nullptr;
	return NavHull::WalkHull(&tFilter, vFrom, vTo, HALF_PLAYER_WIDTH, false, bCrouch, tSegment, pHit);
}

static void RefreshCrumbTransition(Crumb_t& c, CTFPlayer* pLocal)
{
	c.m_vApproachDir = c.m_vLanding - c.m_vPos;
	c.m_flJumpHeight = std::max(0.f, c.m_vApproachDir.z);
	c.m_flDropHeight = std::max(0.f, -c.m_vApproachDir.z);
	if (!c.m_bRequiresJump)
		return;

	// Distance travelled before the front of the hull reaches the landing lip.
	const float rise = c.m_flJumpHeight > TFGame::JUMP_APEX
		? std::max(0.f, c.m_flJumpHeight - TFGame::DUCK_LIFT) : c.m_flJumpHeight;
	const float disc = TFGame::JUMP_SPEED * TFGame::JUMP_SPEED - 2.f * TFGame::GRAVITY * rise;
	const float time = (TFGame::JUMP_SPEED - std::sqrt(std::max(0.f, disc))) / TFGame::GRAVITY;
	const float speed = pLocal->m_flMaxspeed();
	c.m_flJumpLead = TFGame::HULL_HALF_WIDTH + std::clamp(speed > 0.f ? speed : 300.f, 200.f, 520.f) * time
		+ TFGame::TAKEOFF_EARLY_MARGIN;
}

bool CNavEngine::NavTo(const Vector& vDestination, PriorityListEnum::PriorityListEnum ePriority, bool bShouldRepath, bool bIgnoreTraces)
{
	if ((!m_pMap && !Vars::Misc::Movement::NavEngineV2::Enabled.Value) || !m_pPathWorker) return false;

	auto pLocal = H::Entities.GetLocal();
	if (!pLocal) return false;

	const auto Fail = [this](const char* sReason)
	{
		m_sLastFailureReason = sReason;
		return false;
	};
	if (F::Ticks.m_bWarp || F::Ticks.m_bDoubletap)
		return Fail("Warping/Doubletapping");
	if (!pLocal->IsAlive())
		return Fail("Not alive");
	if (NavRuntime::IsMovementLocked(pLocal))
		return Fail("Movement locked");
	if (!IsReady())
		return Fail("Not ready");
	if (!IsPriorityAllowed(ePriority))
	{
		m_sLastFailureReason = "Priority too low";
		return false;
	}
	constexpr float flReuseRadiusSq = 160.f * 160.f;
	const int iNowTick = NavRuntime::CurrentTick();
	const float flRepathRadius = PathFunnel::GetRepathRadius(pLocal->GetAbsOrigin().DistTo(vDestination));
	const bool bV2Reuse = Vars::Misc::Movement::NavEngineV2::Enabled.Value;
	if (!m_bBypassFailedDestination
		&& m_iFailedDestinationTick > iNowTick
		&& m_vFailedDestination.DistToSqr(vDestination) <= flReuseRadiusSq)
	{
		m_sLastFailureReason = "No solution found";
		return false;
	}

	const bool bForceRepath = s_tDestinationTicks.m_bForceRepath;
	const float flPendingReuseRadius = GetDestinationReuseRadius(iNowTick, s_tDestinationTicks.m_iPendingTick);
	const bool bSamePending = !bForceRepath
		&& m_uPendingRequestId != 0
		&& ePriority == m_ePendingPriority
		&& bIgnoreTraces == m_bPendingIgnoreTraces
		&& (bV2Reuse
			? m_vPendingDestination.DistToSqr(vDestination) <= flPendingReuseRadius * flPendingReuseRadius
			: m_vPendingDestination.DistTo(vDestination) <= flRepathRadius);
	if (bSamePending)
	{
		m_bPendingRepathOnFail = bShouldRepath;
		return true;
	}

	const float flDestinationReuseRadius = GetDestinationReuseRadius(iNowTick, s_tDestinationTicks.m_iLastUpdateTick);
	const bool bMatchesActiveDest = !bForceRepath
		&& IsPathing()
		&& !m_bRepathRequested
		&& !m_bBypassFailedDestination
		&& m_uPendingRequestId == 0
		&& ePriority == m_eCurrentPriority
		&& bIgnoreTraces == m_bIgnoreTraces
		&& (bV2Reuse
			? m_vLastDestination.DistToSqr(vDestination) <= flDestinationReuseRadius * flDestinationReuseRadius
			: m_vLastDestination.DistTo(vDestination) <= flRepathRadius);
	bool bV2CorridorCurrent = !Vars::Misc::Movement::NavEngineV2::Enabled.Value
		|| s_v2RouteRevision == F::NavEngineV2.Revision();
	if (bMatchesActiveDest && !bV2CorridorCurrent && pLocal->OnSolid())
	{
		static thread_local std::vector<NavV2Waypoint_t> vRemaining;
		vRemaining.clear();
		vRemaining.reserve(m_vCrumbs.size());
		for (const auto& c : m_vCrumbs)
		{
			NavV2Waypoint_t wp{};
			wp.pos = c.m_vPos;
			wp.landing = c.m_vLanding;
			wp.action = uint8_t(c.m_iLinkType);
			wp.crouch = c.m_bRequiresCrouch;
			wp.m_uPosHandle = c.m_uPosHandle;
			wp.m_uLandingHandle = c.m_uLandingHandle;
			vRemaining.push_back(wp);
		}
		if (F::NavEngineV2.ValidateCorridor(pLocal->GetAbsOrigin(), vRemaining))
		{
			s_v2RouteRevision = F::NavEngineV2.Revision();
			bV2CorridorCurrent = true;
		}
	}
	const bool bCanReuse = bMatchesActiveDest && bV2CorridorCurrent;
	if (bCanReuse)
	{
		m_bRepathOnFail = bShouldRepath;
		m_sLastFailureReason.clear();
		return true;
	}

	if (Vars::Misc::Movement::NavEngineV2::Enabled.Value)
	{
		const Vector vStart = pLocal->GetAbsOrigin();
		if (!F::NavEngineV2.HasActiveAttachedPads())
		{
			const bool bHadActive = !m_vCrumbs.empty();
			const uint64_t uRequestId = (++m_uNextRequestId == 0) ? ++m_uNextRequestId : m_uNextRequestId;
			if (!F::NavEngineV2.SubmitPath(uRequestId, m_uWorldGeneration, vStart, vDestination,
				static_cast<int>(ePriority), bShouldRepath, bIgnoreTraces))
				return Fail("V2 path worker unavailable");
			m_bHadActivePathBeforePending = bHadActive;
			m_ePriorityBeforePending = m_eCurrentPriority;
			m_bRepathBeforePending = m_bRepathOnFail;
			m_bIgnoreTracesBeforePending = m_bIgnoreTraces;
			m_vDestinationBeforePending = m_vLastDestination;
			s_tDestinationTicks.m_iBeforePendingTick = s_tDestinationTicks.m_iLastUpdateTick;
			m_uPendingRequestId = uRequestId;
			m_ePendingPriority = ePriority;
			m_vPendingDestination = vDestination;
			m_bPendingRepathOnFail = bShouldRepath;
			m_bPendingIgnoreTraces = bIgnoreTraces;
			s_tDestinationTicks.m_iPendingTick = iNowTick;
			m_sLastFailureReason.clear();
			return true;
		}
		std::vector<NavV2Waypoint_t> route;
		if (!F::NavEngineV2.FindPath(vStart, vDestination, route) || route.empty())
			return Fail("No reachable V2 corridor");
		std::deque<Crumb_t> crumbs;
		uint32_t uAnchoredWaypoints = 0;
		for (const auto& point : route)
		{
			Crumb_t c;
			c.m_vPos = point.pos;
			c.m_uPosHandle = point.m_uPosHandle;
			c.m_vPosLocal = point.m_vPosLocal;
			c.m_uLandingHandle = point.m_uLandingHandle;
			c.m_vLandingLocal = point.m_vLandingLocal;
			if (c.m_uPosHandle || c.m_uLandingHandle)
				++uAnchoredWaypoints;
			// Legacy .nav metadata is optional (maps without a .nav must still
			// navigate through V2); null area means default job/hazard metadata.
			// A stationary area beneath a pad does not describe its occupants.
			c.m_pNavArea = c.m_uPosHandle ? nullptr : FindClosestNavArea(point.pos, false);
			c.m_iLinkType = point.action;
			c.m_bRequiresJump = point.action == kNavV2LinkJump || point.action == kNavV2LinkDuckJump;
			c.m_bRequiresDrop = point.action == kNavV2LinkDrop;
			// FollowCrumbs ducks after takeoff. Crouching on approach suppresses jumping.
			c.m_bRequiresCrouch = point.crouch && !c.m_bRequiresJump;
			if (point.action)
			{
				c.m_vLanding = point.landing;
				c.m_pTargetArea = c.m_uLandingHandle ? nullptr : FindClosestNavArea(point.landing, false);
				RefreshCrumbTransition(c, pLocal);
			}
			crumbs.push_back(c);
		}
		// Replacing an active route (moving target / forced repath) must not
		// erase physical movement progress or a door-wait timer. Otherwise
		// continuous replanning can postpone stuck detection and BlockDoor
		// indefinitely.
		const bool bKeepProgress = !m_vCrumbs.empty() && ePriority == m_eCurrentPriority;
		const int iSavedDoorWaitStart = m_iDoorWaitStartTick;
		const int iSavedDoorWaitEnt = m_iDoorWaitEntIndex;
		const Vector vSavedDoorOrigin = m_vDoorWaitLastOrigin;
		const Vector vSavedDoorAngles = m_vDoorWaitLastAngles;
		const Vector vSavedStuckPos = m_vLastStuckSamplePos;
		const float flSavedLastDist = m_flLastDistToCrumb;
		CNavArea* pSavedProgressArea = m_pLastProgressArea;
		const int iSavedStuckJumps = m_iStuckJumps;
		const Timer tSavedStuckTimer = m_tStuckSampleTimer;
		const Timer tSavedProgressTimer = m_tLastProgressTimer;
		ClearPathState();
		if (bKeepProgress)
		{
			m_iDoorWaitStartTick = iSavedDoorWaitStart;
			m_iDoorWaitEntIndex = iSavedDoorWaitEnt;
			m_vDoorWaitLastOrigin = vSavedDoorOrigin;
			m_vDoorWaitLastAngles = vSavedDoorAngles;
			m_vLastStuckSamplePos = vSavedStuckPos;
			m_flLastDistToCrumb = flSavedLastDist;
			m_pLastProgressArea = pSavedProgressArea;
			m_iStuckJumps = iSavedStuckJumps;
			m_tStuckSampleTimer = tSavedStuckTimer;
			m_tLastProgressTimer = tSavedProgressTimer;
		}
		m_vCrumbs.swap(crumbs);
		m_uDestinationAnchorHandle = m_vCrumbs.back().m_uPosHandle;
		m_vDestinationAnchorLocal = m_vCrumbs.back().m_vPosLocal;
		m_uAnchoredWaypointCount = uAnchoredWaypoints;
		m_tLastCrumb.m_vPos = m_vLastFollowOrigin = vStart;
		s_v2RouteRevision = F::NavEngineV2.Revision();
		m_uPendingRequestId = 0;
		m_bRepathRequested = false;
		m_bRepathOnFail = bShouldRepath;
		m_bIgnoreTraces = bIgnoreTraces;
		m_vLastDestination = m_uDestinationAnchorHandle ? m_vCrumbs.back().m_vPos : vDestination;
		s_tDestinationTicks.m_iLastUpdateTick = iNowTick;
		m_eCurrentPriority = ePriority;
		m_sLastFailureReason.clear();
		return true;
	}

	CNavArea* pStartArea = GetPathStartArea(pLocal, pLocal->GetAbsOrigin());
	if (!pStartArea) { m_sLastFailureReason = "No local nav area"; return false; }

	CNavArea* pDestArea = FindClosestNavArea(vDestination, false);
	if (!pDestArea) { m_sLastFailureReason = "No destination nav area"; return false; }

	int iDestBlockExpire = 0;
	if (pDestArea != pStartArea)
	{
		std::lock_guard lock(m_pMap->m_mutex);
		if (m_pMap->IsAreaBlocked(pDestArea, I::GlobalVars->tickcount))
		{
			if (const auto it = m_pMap->m_mVischeckCache.find(AreaPair_t(pDestArea, pDestArea)); it != m_pMap->m_mVischeckCache.end())
				iDestBlockExpire = it->second.m_iExpireTick;
		}
	}
	if (iDestBlockExpire)
	{
		m_sLastFailureReason = kDestinationBlacklisted;
		if (m_vFailedDestination.DistToSqr(vDestination) > flReuseRadiusSq)
			m_iNoSolutionCount = 0;
		m_vFailedDestination = vDestination;
		m_iFailedDestinationTick = iDestBlockExpire;
		return false;
	}

	m_sLastFailureReason.clear();

	PathWorker::PathRequest tReq{};
	tReq.m_uRequestId = ++m_uNextRequestId;
	tReq.m_uWorldGeneration = m_uWorldGeneration;
	tReq.m_pStartArea = pStartArea;
	tReq.m_pDestArea = pDestArea;
	tReq.m_vStart = pLocal->GetAbsOrigin();
	tReq.m_vDestination = vDestination;
	tReq.m_ePriority = ePriority;
	tReq.m_tCtx = CMap::BuildSolveContext(bIgnoreTraces);

	if (m_uPendingRequestId == 0)
	{
		m_ePriorityBeforePending = m_eCurrentPriority;
		m_bRepathBeforePending = m_bRepathOnFail;
		m_bIgnoreTracesBeforePending = m_bIgnoreTraces;
		m_vDestinationBeforePending = m_vLastDestination;
		s_tDestinationTicks.m_iBeforePendingTick = s_tDestinationTicks.m_iLastUpdateTick;
		m_bHadActivePathBeforePending = !m_vCrumbs.empty();
	}
	m_bRecoveryRetryUsed = m_bBypassFailedDestination;
	if (!m_pPathWorker->Submit(std::move(tReq)))
	{
		m_sLastFailureReason = "Path worker unavailable";
		return false;
	}
	m_tStats.m_iSubmitted++;
	m_eCurrentPriority = ePriority;
	m_uPendingRequestId = m_uNextRequestId;
	m_vPendingDestination = vDestination;
	s_tDestinationTicks.m_iPendingTick = iNowTick;
	m_ePendingPriority = ePriority;
	m_bPendingRepathOnFail = bShouldRepath;
	m_bPendingIgnoreTraces = bIgnoreTraces;
	m_bRepathRequested = false;
	return true;
}

bool CNavEngine::StoreValidatedCrumbs(const std::vector<CachedPathCrumb_t>& vCrumbs, CTFPlayer* pLocal)
{
	m_bHullRejected = false;
	if (vCrumbs.empty()) return false;

	std::deque<Crumb_t> vValidated;
	for (const auto& tCached : vCrumbs)
	{
		if (!tCached.m_pNavArea || !m_pMap->IsAreaValid(tCached.m_pNavArea)
			|| (tCached.m_pTargetArea && !m_pMap->IsAreaValid(tCached.m_pTargetArea)))
		{
			m_sLastFailureReason = "Crumb graph contains an invalid area";
			return false;
		}

		vValidated.push_back(ToCrumb(tCached));
	}

	auto pWeaponEntity = pLocal ? pLocal->m_hActiveWeapon().Get() : nullptr;
	if (pLocal && pLocal->OnSolid() && !vValidated.front().m_bRequiresJump
		&& NavRuntime::CanUseNavJump(pLocal, pWeaponEntity ? pWeaponEntity->As<CTFWeaponBase>() : nullptr))
	{
		const Vector vLocalOrigin = pLocal->GetAbsOrigin();
		const Crumb_t& tFirst = vValidated.front();
		const float flRise = tFirst.m_pNavArea->GetNearestPoint(Vector2D(vLocalOrigin.x, vLocalOrigin.y)).z - vLocalOrigin.z;
		if (flRise > PLAYER_STEP_HEIGHT && flRise <= TFGame::CROUCH_JUMP_REACH)
		{
			Crumb_t tJump{};
			tJump.m_pNavArea = m_pMap->IsAreaValid(m_pLocalArea) ? m_pLocalArea : tFirst.m_pNavArea;
			tJump.m_vPos = vLocalOrigin;
			tJump.m_vLanding = tFirst.m_vPos;
			tJump.m_bRequiresJump = true;
			tJump.m_flJumpHeight = flRise;
			tJump.m_vApproachDir = tFirst.m_vPos - vLocalOrigin;
			tJump.m_vApproachDir.z = 0.f;
			tJump.m_vApproachDir.Normalize();
			vValidated.insert(vValidated.begin(), tJump);
		}
	}

	const bool bHullCheck = Vars::Misc::Movement::NavEngine::HullCheck.Value;
	if (!m_bPendingIgnoreTraces && !vValidated.empty())
	{
		const int iExpire = GetTransientVischeckExpireTick();
		std::lock_guard lock(m_pMap->m_mutex);
		bool bValid = true;
		int iTraced = 0;

		for (size_t i = 0; i + 1 < vValidated.size() && iTraced < 128; ++i)
		{
			bool bTraced = false;
			if (!CheckCrumbLink(pLocal, vValidated[i], vValidated[i + 1], bHullCheck, iExpire, bTraced))
			{
				bValid = false;
				break;
			}
			iTraced += bTraced;
		}

		if (!bValid)
		{
			m_sLastFailureReason = "Path blocked by traces";
			return false;
		}
	}

	size_t iFailedDrop = 0;
	if (!FitDropCrumbs(pLocal, vValidated, iFailedDrop) && bHullCheck && !m_bPendingIgnoreTraces)
	{
		std::lock_guard lock(m_pMap->m_mutex);
		if (BlockHullFailure(vValidated, iFailedDrop, true, nullptr))
		{
			m_bHullRejected = true;
			m_sLastFailureReason = "Drop blocked";
			return false;
		}
	}

	if (bHullCheck && pLocal)
		StartFromPlayer(pLocal, vValidated);
	KeepCrumbsOffWalls(pLocal, vValidated, 8);

	if (bHullCheck && !m_bPendingIgnoreTraces)
	{
		size_t iFailed = 0;
		bool bGap = false;
		CBaseEntity* pBlocker = nullptr;
		if (!HullCheckCrumbs(pLocal, vValidated, FLT_MAX, iFailed, bGap, pBlocker))
		{
			std::lock_guard lock(m_pMap->m_mutex);
			if (BlockHullFailure(vValidated, iFailed, bGap, pBlocker))
			{
				m_bHullRejected = true;
				m_sLastFailureReason = bGap ? "Gap in path" : "Hull blocked";
				return false;
			}
		}
		if (pLocal)
			StraightenCrumbs(pLocal, vValidated);
	}
	else
		m_vHullDebug.clear();

	ResetFollowVariation();
	m_tLastCrumb = {};
	m_vCrumbs = std::move(vValidated);
	m_uDestinationAnchorHandle = m_uAnchoredWaypointCount = 0;
	return true;
}

void CNavEngine::PollPathWorker(CTFPlayer* pLocal)
{
	if (Vars::Misc::Movement::NavEngineV2::Enabled.Value)
	{
		CNavEngineV2::V2PathResult_t tRes;
		while (F::NavEngineV2.PollPath(tRes))
		{
			if (tRes.m_uWorldGeneration != m_uWorldGeneration) continue;
			if (tRes.m_uRequestId != m_uPendingRequestId) continue;
			m_uPendingRequestId = 0;
			m_ePendingPriority = PriorityListEnum::None;

			auto RestoreV2Pending = [&]()
			{
				if (!m_bHadActivePathBeforePending)
				{
					m_eCurrentPriority = PriorityListEnum::None;
					m_bRepathOnFail = false;
					m_bIgnoreTraces = false;
					return;
				}
				m_eCurrentPriority = m_ePriorityBeforePending;
				m_bRepathOnFail = m_bRepathBeforePending;
				m_bIgnoreTraces = m_bIgnoreTracesBeforePending;
				m_vLastDestination = m_vDestinationBeforePending;
				s_tDestinationTicks.m_iLastUpdateTick = s_tDestinationTicks.m_iBeforePendingTick;
			};

			if (tRes.m_bCancelled)
			{
				m_sLastFailureReason = "Path cancelled";
				RestoreV2Pending();
				m_bHadActivePathBeforePending = false;
				continue;
			}
			if (tRes.m_uRevision != F::NavEngineV2.Revision())
			{
				RestoreV2Pending();
				m_bHadActivePathBeforePending = false;
				m_vLastDestination = tRes.m_vDestination;
				m_eCurrentPriority = static_cast<PriorityListEnum::PriorityListEnum>(tRes.m_iPriority);
				m_bRepathOnFail = tRes.m_bRepathOnFail;
				m_bIgnoreTraces = tRes.m_bIgnoreTraces;
				m_bRepathRequested = true;
				m_iNextRepathTick = 0;
				continue;
			}
			if (!tRes.m_bOk || tRes.m_vPath.empty())
			{
				m_sLastFailureReason = "No reachable V2 corridor";
				m_iNoSolutionCount = m_vFailedDestination.DistToSqr(tRes.m_vDestination) <= 160.f * 160.f ? m_iNoSolutionCount + 1 : 1;
				const float flCooldown = std::min(0.25f * static_cast<float>(1 << std::min(m_iNoSolutionCount - 1, 5)), 5.f);
				m_iFailedDestinationTick = TICKCOUNT_TIMESTAMP(flCooldown);
				m_vFailedDestination = tRes.m_vDestination;
				RestoreV2Pending();
				if (!m_bHadActivePathBeforePending)
					ClearPathState();
				m_bHadActivePathBeforePending = false;
				continue;
			}
			std::deque<Crumb_t> crumbs;
			uint32_t uAnchoredWaypoints = 0;
			for (const auto& point : tRes.m_vPath)
			{
				Crumb_t c;
				c.m_vPos = point.pos;
				c.m_uPosHandle = point.m_uPosHandle;
				c.m_vPosLocal = point.m_vPosLocal;
				c.m_uLandingHandle = point.m_uLandingHandle;
				c.m_vLandingLocal = point.m_vLandingLocal;
				if (c.m_uPosHandle || c.m_uLandingHandle)
					++uAnchoredWaypoints;
				c.m_pNavArea = c.m_uPosHandle ? nullptr : FindClosestNavArea(point.pos, false);
				c.m_iLinkType = point.action;
				c.m_bRequiresJump = point.action == kNavV2LinkJump || point.action == kNavV2LinkDuckJump;
				c.m_bRequiresDrop = point.action == kNavV2LinkDrop;
				c.m_bRequiresCrouch = point.crouch && !c.m_bRequiresJump;
				if (point.action)
				{
					c.m_vLanding = point.landing;
					c.m_pTargetArea = c.m_uLandingHandle ? nullptr : FindClosestNavArea(point.landing, false);
					RefreshCrumbTransition(c, pLocal);
				}
				crumbs.push_back(c);
			}
			const auto ePriority = static_cast<PriorityListEnum::PriorityListEnum>(tRes.m_iPriority);
			const bool bKeepProgress = !m_vCrumbs.empty() && ePriority == m_eCurrentPriority;
			const int iSavedDoorWaitStart = m_iDoorWaitStartTick;
			const int iSavedDoorWaitEnt = m_iDoorWaitEntIndex;
			const Vector vSavedDoorOrigin = m_vDoorWaitLastOrigin;
			const Vector vSavedDoorAngles = m_vDoorWaitLastAngles;
			const Vector vSavedStuckPos = m_vLastStuckSamplePos;
			const float flSavedLastDist = m_flLastDistToCrumb;
			CNavArea* pSavedProgressArea = m_pLastProgressArea;
			const int iSavedStuckJumps = m_iStuckJumps;
			const Timer tSavedStuckTimer = m_tStuckSampleTimer;
			const Timer tSavedProgressTimer = m_tLastProgressTimer;
			ClearPathState();
			if (bKeepProgress)
			{
				m_iDoorWaitStartTick = iSavedDoorWaitStart;
				m_iDoorWaitEntIndex = iSavedDoorWaitEnt;
				m_vDoorWaitLastOrigin = vSavedDoorOrigin;
				m_vDoorWaitLastAngles = vSavedDoorAngles;
				m_vLastStuckSamplePos = vSavedStuckPos;
				m_flLastDistToCrumb = flSavedLastDist;
				m_pLastProgressArea = pSavedProgressArea;
				m_iStuckJumps = iSavedStuckJumps;
				m_tStuckSampleTimer = tSavedStuckTimer;
				m_tLastProgressTimer = tSavedProgressTimer;
			}
			m_vCrumbs.swap(crumbs);
			m_uDestinationAnchorHandle = m_vCrumbs.back().m_uPosHandle;
			m_vDestinationAnchorLocal = m_vCrumbs.back().m_vPosLocal;
			m_uAnchoredWaypointCount = uAnchoredWaypoints;
			m_tLastCrumb.m_vPos = m_vLastFollowOrigin = pLocal ? pLocal->GetAbsOrigin() : tRes.m_vStart;
			s_v2RouteRevision = tRes.m_uRevision;
			m_bRepathRequested = false;
			m_bRepathOnFail = tRes.m_bRepathOnFail;
			m_bIgnoreTraces = tRes.m_bIgnoreTraces;
			m_vLastDestination = m_uDestinationAnchorHandle ? m_vCrumbs.back().m_vPos : tRes.m_vDestination;
			s_tDestinationTicks.m_iLastUpdateTick = s_tDestinationTicks.m_iPendingTick ? s_tDestinationTicks.m_iPendingTick : NavRuntime::CurrentTick();
			m_eCurrentPriority = ePriority;
			m_bHadActivePathBeforePending = false;
			m_sLastFailureReason.clear();
		}
		return;
	}
	if (!m_pPathWorker) return;

	auto RestorePendingState = [&]()
		{
			if (!m_bHadActivePathBeforePending) return;
			m_eCurrentPriority = m_ePriorityBeforePending;
			m_bRepathOnFail = m_bRepathBeforePending;
			m_bIgnoreTraces = m_bIgnoreTracesBeforePending;
			m_vLastDestination = m_vDestinationBeforePending;
			s_tDestinationTicks.m_iLastUpdateTick = s_tDestinationTicks.m_iBeforePendingTick;
			m_bRepathRequested = false;
		};
	auto FinalizeFailure = [&](const char* sReason, const Vector& vDestination, bool bNoSolution, int iExpireTick)
		{
			m_sLastFailureReason = sReason;
			if (iExpireTick)
				m_iFailedDestinationTick = iExpireTick;
			else if (bNoSolution)
			{
				m_iNoSolutionCount = m_vFailedDestination.DistToSqr(vDestination) <= 160.f * 160.f ? m_iNoSolutionCount + 1 : 1;
				const float flCooldown = std::min(0.25f * static_cast<float>(1 << std::min(m_iNoSolutionCount - 1, 5)), 5.f);
				m_iFailedDestinationTick = TICKCOUNT_TIMESTAMP(flCooldown);
			}
			else
				m_iFailedDestinationTick = TICKCOUNT_TIMESTAMP(0.25f);
			m_vFailedDestination = vDestination;
			RestorePendingState();
			if (!m_bHadActivePathBeforePending)
			{
				ClearPathState();
				m_eCurrentPriority = PriorityListEnum::None;
				m_bRepathOnFail = false;
				m_bIgnoreTraces = false;
			}
			m_bHadActivePathBeforePending = false;
			m_bRecoveryRetryUsed = false;
		};
	auto RetryFailure = [&](const char* sReason, const Vector& vDestination,
			PriorityListEnum::PriorityListEnum ePriority, bool bShouldRepath, bool bIgnoreTraces, bool bClearTransientCache)
		{
			if (!m_bRecoveryRetryUsed)
			{
				if (bClearTransientCache)
				{
					EnsureLocalExit();
					std::lock_guard lock(m_pMap->m_mutex);
					for (auto it = m_pMap->m_mVischeckCache.begin(); it != m_pMap->m_mVischeckCache.end();)
					{
						if (it->second.m_eVischeckState == VischeckStateEnum::NotVisible && !it->second.m_bStuckBlacklist)
							it = m_pMap->m_mVischeckCache.erase(it);
						else
							++it;
					}
				}

				RestorePendingState();
				m_bRecoveryRetryUsed = true;
				m_bBypassFailedDestination = true;
				const bool bSubmitted = NavTo(vDestination, ePriority, bShouldRepath, bIgnoreTraces);
				m_bBypassFailedDestination = false;
				if (bSubmitted) return true;
				if (m_sLastFailureReason == kDestinationBlacklisted)
				{
					FinalizeFailure(kDestinationBlacklisted, vDestination, false, m_iFailedDestinationTick);
					return false;
				}
			}

			FinalizeFailure(sReason, vDestination, bClearTransientCache, 0);
			return false;
		};

	while (auto oResult = m_pPathWorker->Poll())
	{
		const auto& tResult = *oResult;

		if (tResult.m_uWorldGeneration != m_uWorldGeneration) continue;
		if (tResult.m_uRequestId != m_uPendingRequestId)      continue;
		m_uPendingRequestId = 0;
		m_ePendingPriority = PriorityListEnum::None;

		if (tResult.m_bCancelled)
		{
			m_sLastFailureReason = "Path cancelled";
			RestorePendingState();
			if (!m_bHadActivePathBeforePending)
				m_eCurrentPriority = PriorityListEnum::None;
			m_bHadActivePathBeforePending = false;
			continue;
		}

		if (tResult.m_iSolveResult == 1 || tResult.m_iSolveResult == 2)
		{
			const char* sReason = tResult.m_iSolveResult == 1 ? "No solution found" : "Pathing engine error";
			RetryFailure(sReason, m_vPendingDestination, tResult.m_ePriority,
				m_bPendingRepathOnFail, m_bPendingIgnoreTraces, true);
			continue;
		}

		if (!StoreValidatedCrumbs(tResult.m_vCrumbs, pLocal))
		{
			if (m_bHullRejected)
			{
				const std::string sReason = m_sLastFailureReason;
				RestorePendingState();
				m_bBypassFailedDestination = true;
				const bool bSubmitted = NavTo(m_vPendingDestination, tResult.m_ePriority, m_bPendingRepathOnFail, m_bPendingIgnoreTraces);
				m_bBypassFailedDestination = false;
				if (bSubmitted)
				{
					m_bRecoveryRetryUsed = false;
					continue;
				}
				m_sLastFailureReason = sReason;
			}
			RetryFailure("Path blocked by traces", m_vPendingDestination, tResult.m_ePriority,
				m_bPendingRepathOnFail, m_bPendingIgnoreTraces, false);
			continue;
		}

		if (m_pHazardAbandonArea)
		{
			if (std::ranges::find(m_vCrumbs, m_pHazardAbandonArea, &Crumb_t::m_pNavArea) != m_vCrumbs.end())
			{
				m_pAcceptedHazardArea = m_pHazardAbandonArea;
				m_iAcceptedHazardExpireTick = TICKCOUNT_TIMESTAMP(5.f);
			}
			m_pHazardAbandonArea = nullptr;
		}
		m_vLastDestination = m_vPendingDestination;
		s_tDestinationTicks.m_iLastUpdateTick = s_tDestinationTicks.m_iPendingTick ? s_tDestinationTicks.m_iPendingTick : NavRuntime::CurrentTick();
		m_bRepathOnFail = m_bPendingRepathOnFail;
		m_bIgnoreTraces = m_bPendingIgnoreTraces;
		m_bHadActivePathBeforePending = false;
		m_bRecoveryRetryUsed = false;
		if (m_vFailedDestination.DistToSqr(m_vPendingDestination) <= 160.f * 160.f)
		{
			ClearFailedDestination();
		}
		m_eCurrentPriority = tResult.m_ePriority;
	}
}

NavHidingSpotView CNavEngine::GetHidingSpots(const CNavArea* pArea) const
{
	NavHidingSpotView view{};
	if (!pArea || !m_pMap)
		return view;
	const auto& areas = m_pMap->m_navfile.m_vAreas;
	if (pArea < areas.data() || pArea >= areas.data() + areas.size())
		return view;
	const size_t uIndex = size_t(pArea - areas.data());
	const auto& stored = m_pMap->m_navfile.m_vAreaHidingSpots;
	if (uIndex < stored.size() && !stored[uIndex].empty())
	{
		view.m_pSpots = stored[uIndex].begin();
		view.m_nCount = stored[uIndex].size();
		return view;
	}
	if (m_bV2SyntheticMap)
	{
		view.m_tSingle.m_uId = pArea->m_uId;
		view.m_tSingle.m_vPos = pArea->m_vCenter;
		view.m_tSingle.m_fFlags = CHidingSpot::IN_COVER;
		view.m_nCount = 1;
	}
	return view;
}

float CNavEngine::GetPathCost(CNavArea* pStartArea, CNavArea* pDestinationArea)
{
	if (!m_pMap || !pStartArea || !pDestinationArea) return FLT_MAX;
	const SolveContext tCtx = CMap::BuildSolveContext();
	std::lock_guard lock(m_pMap->m_mutex);
	std::vector<CNavArea*> vPath;
	float flCost = FLT_MAX;
	const int iResult = m_pMap->Solve(pStartArea, pDestinationArea, tCtx, vPath, &flCost);
	return iResult == 0 || iResult == 3 ? flCost : FLT_MAX;
}

bool CNavEngine::GetPathAreas(CNavArea* pStartArea, CNavArea* pDestinationArea, std::vector<CNavArea*>& vOutAreas)
{
	vOutAreas.clear();
	if (!m_pMap || !pStartArea || !pDestinationArea)
		return false;
	const SolveContext tCtx = CMap::BuildSolveContext();
	std::lock_guard lock(m_pMap->m_mutex);
	const int iResult = m_pMap->Solve(pStartArea, pDestinationArea, tCtx, vOutAreas, nullptr);
	return iResult == 0 || iResult == 3;
}

float CNavEngine::GetPathCost(const Vector& vStart, const Vector& vDestination, bool bLocal)
{
	if (!IsNavMeshLoaded()) return FLT_MAX;
	CNavArea* pStart = bLocal ? GetLocalNavArea(vStart) : FindClosestNavArea(vStart, false);
	if (!pStart) return FLT_MAX;
	return GetPathCost(pStart, FindClosestNavArea(vDestination, false));
}

bool CNavEngine::GetPathCostField(CNavArea* pStartArea, std::vector<float>& vOutCost, float flMaxCost, const std::vector<CNavArea*>* pTargets)
{
	vOutCost.clear();
	if (!m_pMap || !m_pMap->IsAreaValid(pStartArea))
		return false;
	const SolveContext tCtx = CMap::BuildSolveContext();
	std::lock_guard lock(m_pMap->m_mutex);
	m_pMap->SolveCostField(pStartArea, tCtx, vOutCost, flMaxCost, pTargets);
	return true;
}

float CNavEngine::GetFieldCost(const std::vector<float>& vCost, CNavArea* pArea) const
{
	if (!m_pMap || !m_pMap->IsAreaValid(pArea))
		return FLT_MAX;
	const size_t uIdx = m_pMap->GetAreaIndex(pArea);
	return uIdx < vCost.size() ? vCost[uIdx] : FLT_MAX;
}

CNavArea* CNavEngine::GetLocalNavArea(const Vector& vLocalOrigin)
{
	if (!m_pMap)
	{
		m_pLocalArea = nullptr;
		return nullptr;
	}

	const bool bAreaInvalid = !m_pMap->IsAreaValid(m_pLocalArea);
	if (bAreaInvalid && m_bLocalAreaSearchFailed && !m_tNoAreaRetry.Check(0.10f))
	{
		m_pLocalArea = nullptr;
		return nullptr;
	}

	auto pLocal = H::Entities.GetLocal();
	const bool bOnGround = !pLocal || pLocal->OnSolid();
	auto IsBeneath = [&](CNavArea* pArea, float flOverlap)
		{
			if (!pArea->IsOverlapping(vLocalOrigin, flOverlap))
				return false;
			const float flSurface = pArea->GetNearestPoint(Vector2D(vLocalOrigin.x, vLocalOrigin.y)).z;
			if (flSurface > vLocalOrigin.z + PLAYER_STEP_HEIGHT)
				return false;
			return !bOnGround || flSurface >= vLocalOrigin.z - PLAYER_STEP_HEIGHT * 2.f;
		};

	if (!bAreaInvalid && IsBeneath(m_pLocalArea, 4.f))
		return m_pLocalArea;

	CNavArea* pPrevious = bAreaInvalid ? nullptr : m_pLocalArea;
	m_pLocalArea = FindClosestNavArea(vLocalOrigin, true);
	if (!m_pLocalArea && pPrevious && IsBeneath(pPrevious, HALF_PLAYER_WIDTH))
		m_pLocalArea = pPrevious;
	m_bLocalAreaSearchFailed = !m_pLocalArea;
	if (m_bLocalAreaSearchFailed)
		m_tNoAreaRetry.Update();
	return m_pLocalArea;
}

static float PlayerReach(ITraceFilter* pFilter, const Vector& vFrom, const Vector& vTo, float flHalfWidth, bool bCrouch)
{
	const float flLength = CornerRoute::PlanarDistance(vFrom, vTo);
	PathHullSegment_t tSegment{};
	CBaseEntity* pHit = nullptr;
	if (NavHull::WalkHull(pFilter, vFrom, vTo, flHalfWidth, false, bCrouch, tSegment, pHit))
		return flLength;
	return std::min(CornerRoute::PlanarDistance(vFrom, tSegment.m_vHit), std::max(flLength - 1.f, 0.f));
}

static bool PlayerFits(ITraceFilter* pFilter, const Vector& vPoint, float flHalfWidth, bool bCrouch, Vector& vFloor)
{
	const Vector vRaised = vPoint + Vector(0.f, 0.f, PLAYER_STEP_HEIGHT);
	return NavHull::DropHullToFloor(pFilter, vRaised, flHalfWidth, bCrouch ? NavHull::kHullDuckTop : NavHull::kHullStandTop, vPoint.z - NavHull::kHullSurfaceTolerance, vFloor);
}

bool CNavEngine::IsWalkBlocked(CTFPlayer* pLocal, const Vector& vFrom, const Vector& vTo, bool bCrouch)
{
	constexpr float flProbe = 96.f;
	const float flLength = CornerRoute::PlanarDistance(vFrom, vTo);
	if (flLength < 1.f)
		return false;

	CTraceFilterNavigation tFilter(pLocal);
	PathHullSegment_t tSegment{};
	CBaseEntity* pHit = nullptr;
	NavHull::WalkHull(&tFilter, vFrom, vFrom + (vTo - vFrom) * std::min(flProbe / flLength, 1.f), HALF_PLAYER_WIDTH, false, bCrouch, tSegment, pHit);
	return tSegment.m_bBlocked;
}

void CNavEngine::StartFromPlayer(CTFPlayer* pLocal, std::deque<Crumb_t>& vCrumbs)
{
	constexpr float flMaxDrift = 256.f;
	Crumb_t& tFirst = vCrumbs.front();
	const Vector vOrigin = pLocal->GetAbsOrigin();
	if (!pLocal->OnSolid() || tFirst.IsTransition() || std::fabs(tFirst.m_vPos.z - vOrigin.z) > PLAYER_STEP_HEIGHT * 2.f || CornerRoute::PlanarDistance(tFirst.m_vPos, vOrigin) > flMaxDrift)
		return;

	CTraceFilterNavigation tFilter(pLocal);
	tFirst.m_vPos = vOrigin;
	tFirst.m_vApproachDir = {};
	tFirst.m_bWallChecked = true;
	tFirst.m_bWidthChecked = true;
	while (vCrumbs.size() > 2)
	{
		const Crumb_t& tSkipped = vCrumbs[1];
		const Crumb_t& tNext = vCrumbs[2];
		const float flRemaining = CornerRoute::PlanarDistance(vOrigin, tNext.m_vPos);
		if (tSkipped.IsTransition() || tNext.IsTransition() || flRemaining >= CornerRoute::PlanarDistance(tSkipped.m_vPos, tNext.m_vPos)
			|| PlayerReach(&tFilter, vOrigin, tNext.m_vPos, HALF_PLAYER_WIDTH, tNext.m_bRequiresCrouch) < flRemaining - CornerRoute::CLEAR_TOLERANCE)
			break;
		vCrumbs.erase(vCrumbs.begin() + 1);
	}
}

void CNavEngine::StraightenCrumbs(CTFPlayer* pLocal, std::deque<Crumb_t>& vCrumbs)
{
	constexpr float flMaxDistance = 1600.f;
	CTraceFilterNavigation tFilter(pLocal);
	auto IsClear = [&](const Vector& vFrom, const Vector& vTo, bool bCrouch)
		{
			return PlayerReach(&tFilter, vFrom, vTo, CornerRoute::HULL_HALF_WIDTHS[0], bCrouch) >= CornerRoute::PlanarDistance(vFrom, vTo) - CornerRoute::CLEAR_TOLERANCE;
		};

	float flTravelled = 0.f;
	for (size_t i = 1; i + 1 < vCrumbs.size() && flTravelled <= flMaxDistance; ++i)
	{
		const Crumb_t& tPrevious = vCrumbs[i - 1];
		const Crumb_t& tNext = vCrumbs[i + 1];
		Crumb_t& tCrumb = vCrumbs[i];
		flTravelled += CornerRoute::PlanarDistance(tPrevious.m_vPos, tCrumb.m_vPos);
		if (tPrevious.IsTransition() || tCrumb.IsTransition() || tNext.IsTransition() || !tCrumb.m_pNavArea)
			continue;

		Vector vMoved = CornerRoute::StraightenPoint(tPrevious.m_vPos, tCrumb.m_vPos, tNext.m_vPos);
		if (CornerRoute::PlanarDistance(vMoved, tCrumb.m_vPos) < 2.f || !tCrumb.m_pNavArea->IsOverlapping(vMoved))
			continue;
		vMoved.z = tCrumb.m_pNavArea->GetZ(vMoved.x, vMoved.y);
		if (!IsClear(tPrevious.m_vPos, vMoved, tCrumb.m_bRequiresCrouch) || !IsClear(vMoved, tNext.m_vPos, tNext.m_bRequiresCrouch))
			continue;
		tCrumb.m_vPos = vMoved;
		tCrumb.m_bWallChecked = true;
	}
}

bool CNavEngine::FitSegmentToPlayer(ITraceFilter* pFilter, std::deque<Crumb_t>& vCrumbs, size_t iIndex, bool bCrouch)
{
	const Vector vStepUp = { 0.f, 0.f, PLAYER_STEP_HEIGHT };
	const Vector vFrom = vCrumbs[iIndex].m_vPos;
	const Vector vTarget = vCrumbs[iIndex + 1].m_vPos;
	vCrumbs[iIndex + 1].m_bWidthChecked = true;

	CGameTrace tTrace{};
	if (NavHull::SweepHull(pFilter, vFrom + vStepUp, vTarget + vStepUp, CornerRoute::HULL_HALF_WIDTHS[0], bCrouch ? NavHull::kHullDuckTop : NavHull::kHullStandTop, tTrace))
		return false;

	for (const float flHalfWidth : CornerRoute::HULL_HALF_WIDTHS)
	{
		Vector vFloor{};
		Vector vTo = vTarget;
		auto Fits = [&](const Vector& vPoint) { return PlayerFits(pFilter, vPoint, flHalfWidth, bCrouch, vFloor); };
		auto Reach = [&](const Vector& vStart, const Vector& vEnd) { return PlayerReach(pFilter, vStart, vEnd, flHalfWidth, bCrouch); };
		if (!CornerRoute::Settle(vTo, Fits))
			continue;

		const float flCleared = Reach(vFrom, vTo);
		CornerRoute::Bypass_t<Vector> tBypass{};
		if (flCleared < CornerRoute::PlanarDistance(vFrom, vTo) - CornerRoute::CLEAR_TOLERANCE)
		{
			tBypass = CornerRoute::FindBypass(vFrom, vTo, flCleared, Reach);
			if (!tBypass.m_bFound || !Fits(tBypass.m_vPoint))
				continue;
			tBypass.m_vPoint.z = vFloor.z;
		}

		if (iIndex + 2 < vCrumbs.size() && vTo != vTarget)
		{
			vCrumbs[iIndex + 1].m_vPos = vTo;
			vCrumbs[iIndex + 1].m_bWallChecked = true;
			vCrumbs[iIndex + 2].m_bWidthChecked = false;
		}
		if (!tBypass.m_bFound)
			return false;

		Crumb_t tCrumb = vCrumbs[iIndex + 1];
		if (vCrumbs[iIndex].m_pNavArea && vCrumbs[iIndex].m_pNavArea->IsOverlapping(tBypass.m_vPoint))
			tCrumb.m_pNavArea = vCrumbs[iIndex].m_pNavArea;
		tCrumb.m_vPos = tBypass.m_vPoint;
		tCrumb.m_vApproachDir = tBypass.m_vPoint - vFrom;
		tCrumb.m_vApproachDir.Normalize2D();
		tCrumb.m_bWallChecked = true;
		Vector vOnward = vCrumbs[iIndex + 1].m_vPos - tBypass.m_vPoint;
		if (vOnward.Normalize2D() > 0.01f)
			vCrumbs[iIndex + 1].m_vApproachDir = vOnward;
		vCrumbs[iIndex + 1].m_bWidthChecked = tBypass.m_bComplete;
		vCrumbs.insert(vCrumbs.begin() + static_cast<std::ptrdiff_t>(iIndex) + 1, tCrumb);
		return true;
	}
	return false;
}

bool CNavEngine::HullCheckCrumbs(CTFPlayer* pLocal, std::deque<Crumb_t>& vCrumbs, float flMaxDistance, size_t& iFailed, bool& bGap, CBaseEntity*& pBlocker)
{
	m_vHullDebug.clear();
	iFailed = 0;
	bGap = false;
	pBlocker = nullptr;
	if (!pLocal || vCrumbs.size() < 2)
		return true;

	const Vector vStepUp = { 0.f, 0.f, PLAYER_STEP_HEIGHT };
	constexpr float flRepairDistance = 1600.f;
	int iRepairs = 16;
	const Vector vMins = { -HALF_PLAYER_WIDTH, -HALF_PLAYER_WIDTH, 0.f };
	CTraceFilterNavigation tFilter(pLocal);

	if (Crumb_t& tFirst = vCrumbs.front(); !tFirst.m_bWidthChecked && !tFirst.IsTransition())
	{
		tFirst.m_bWidthChecked = true;
		Vector vFloor{};
		CornerRoute::Settle(tFirst.m_vPos, [&](const Vector& vPoint) { return PlayerFits(&tFilter, vPoint, CornerRoute::HULL_HALF_WIDTHS[2], tFirst.m_bRequiresCrouch, vFloor); });
	}

	m_vHullDebug.reserve(vCrumbs.size() - 1);
	float flTravelled = 0.f;
	for (size_t i = 0; i + 1 < vCrumbs.size() && flTravelled <= flMaxDistance; ++i)
	{
		const Crumb_t& a = vCrumbs[i];
		Crumb_t& b = vCrumbs[i + 1];
		flTravelled += a.m_vPos.DistTo(b.m_vPos);

		PathHullSegment_t tSegment{};
		tSegment.m_vStart = a.m_vPos + vStepUp;
		tSegment.m_vEnd = b.m_vPos + vStepUp;
		tSegment.m_vMins = vMins;
		tSegment.m_vMaxs = { HALF_PLAYER_WIDTH, HALF_PLAYER_WIDTH, b.m_bRequiresCrouch ? NavHull::kHullDuckTop : NavHull::kHullStandTop };
		if (a.IsTransition() || b.IsTransition())
		{
			tSegment.m_bSkipped = true;
			m_vHullDebug.push_back(std::move(tSegment));
			continue;
		}

		bool bCrouch = b.m_bRequiresCrouch;
		CBaseEntity* pHullBlocker = nullptr;
		if (WalkPathSegment(&tFilter, a.m_vPos, b.m_vPos, bCrouch, tSegment, pHullBlocker))
		{
			b.m_bRequiresCrouch = bCrouch;
			const float flTop = bCrouch ? NavHull::kHullDuckTop : NavHull::kHullStandTop;
			tSegment.m_vMaxs.z = flTop;

			if (iRepairs > 0 && flTravelled <= flRepairDistance && !b.m_bWidthChecked && FitSegmentToPlayer(&tFilter, vCrumbs, i, bCrouch))
			{
				iRepairs--;
				tSegment.m_vEnd = vCrumbs[i + 1].m_vPos + vStepUp;
				tSegment.m_bAdjusted = true;
				m_vHullDebug.push_back(std::move(tSegment));
				continue;
			}
			tSegment.m_vEnd = b.m_vPos + vStepUp;

			CGameTrace tFullTrace{};
			if (!NavHull::SweepHull(&tFilter, tSegment.m_vStart, tSegment.m_vEnd, HALF_PLAYER_WIDTH, flTop, tFullTrace))
			{
				tSegment.m_vHit = tFullTrace.endpos;
				tSegment.m_bTight = true;
			}
		}

		const bool bCrossArea = a.m_pNavArea != b.m_pNavArea;
		const bool bFail = (tSegment.m_bBlocked && bCrossArea) || tSegment.m_bGap;
		m_vHullDebug.push_back(std::move(tSegment));
		if (bFail)
		{
			iFailed = i;
			bGap = !(m_vHullDebug.back().m_bBlocked && bCrossArea);
			pBlocker = bGap ? nullptr : pHullBlocker;
			return false;
		}
	}

	return true;
}

bool CNavEngine::CheckCrumbLink(CTFPlayer* pLocal, const Crumb_t& a, Crumb_t& b, bool bHullCheck, int iExpire, bool& bTraced)
{
	bTraced = false;
	if (a.IsTransition() || b.IsTransition() || (a.m_pNavArea && a.m_pNavArea == b.m_pNavArea))
		return true;

	const bool bNative = a.m_pNavArea && b.m_pNavArea && m_pMap->HasDirectConnection(a.m_pNavArea, b.m_pNavArea);
	const auto it = m_pMap->m_mVischeckCache.find(AreaPair_t(a.m_pNavArea, b.m_pNavArea));
	if (it != m_pMap->m_mVischeckCache.end() && it->second.m_iExpireTick > I::GlobalVars->tickcount
		&& it->second.m_eVischeckState != VischeckStateEnum::NotChecked)
		return bNative || it->second.m_eVischeckState != VischeckStateEnum::NotVisible;
	if (bHullCheck)
		return true;

	bTraced = true;
	bool bNeedsCrouch = false;
	CBaseEntity* pBlocker = nullptr;
	const bool bPassable = IsPlayerPassableNavigation(pLocal, a.m_vPos, b.m_vPos, MASK_PLAYERSOLID, &bNeedsCrouch, &pBlocker);
	if (bNeedsCrouch)
		b.m_bRequiresCrouch = true;

	MarkConnection(*m_pMap, a.m_pNavArea, b.m_pNavArea, bPassable, bNative ? GetNativeBlockExpireTick(pBlocker) : iExpire);
	return bPassable || bNative;
}

bool CNavEngine::WalkPathSegment(ITraceFilter* pFilter, const Vector& vFrom, const Vector& vTo, bool& bCrouch, PathHullSegment_t& tSegment, CBaseEntity*& pHit)
{
	const HullWalkKey_t tKey = {
		{ static_cast<int>(std::lround(vFrom.x)), static_cast<int>(std::lround(vFrom.y)), static_cast<int>(std::lround(vFrom.z)),
		  static_cast<int>(std::lround(vTo.x)), static_cast<int>(std::lround(vTo.y)), static_cast<int>(std::lround(vTo.z)) },
		bCrouch };
	const int iNow = I::GlobalVars->tickcount;
	if (const auto it = m_mHullWalkCache.find(tKey); it != m_mHullWalkCache.end() && it->second.m_iExpireTick > iNow)
	{
		bCrouch = it->second.m_bCrouch;
		return true;
	}

	if (!NavHull::WalkHull(pFilter, vFrom, vTo, HALF_PLAYER_WIDTH, true, bCrouch, tSegment, pHit))
		return false;

	// Keep this cache tiny and profile-free: old 4096-entry profile vectors
	// cost several MB of heap and allocation churn for no correctness gain.
	if (m_mHullWalkCache.size() >= 1024)
		std::erase_if(m_mHullWalkCache, [iNow](const auto& tPair) { return tPair.second.m_iExpireTick <= iNow; });
	if (m_mHullWalkCache.size() >= 1024)
		m_mHullWalkCache.clear();
	m_mHullWalkCache[tKey] = { TICKCOUNT_TIMESTAMP(0.5f), bCrouch };
	return true;
}

bool CNavEngine::BlockHullFailure(const std::deque<Crumb_t>& vCrumbs, size_t iFailed, bool bGap, CBaseEntity* pBlocker)
{
	if (iFailed + 1 >= vCrumbs.size())
		return false;

	size_t iEdge = iFailed;
	CNavArea* pTo = vCrumbs[iFailed + 1].m_pNavArea;
	while (vCrumbs[iEdge].m_pNavArea == pTo)
	{
		if (iEdge == 0)
			return false;
		--iEdge;
	}

	CNavArea* pFrom = vCrumbs[iEdge].m_pNavArea;
	if (!pFrom || !pTo || !m_pMap->IsAreaValid(pFrom) || !m_pMap->IsAreaValid(pTo) || !ConsumeHullReject())
		return false;

	MarkConnection(*m_pMap, pFrom, pTo, false, GetHullBlockExpireTick(pBlocker, bGap));
	m_tStats.m_iHullRejects++;
	if (Vars::Debug::Logging.Value)
		SDK::Output("NavEngine", std::format("Hull {} at segment {}: blocked {} -> {}", bGap ? "gap" : "block", iFailed, pFrom->m_uId, pTo->m_uId).c_str(), { 255, 200, 50 }, OUTPUT_CONSOLE | OUTPUT_DEBUG);
	return true;
}

bool CNavEngine::FitDropCrumbs(CTFPlayer* pLocal, std::deque<Crumb_t>& vCrumbs, size_t& iFailed)
{
	if (!pLocal)
		return true;

	bool bFits = true;
	CTraceFilterNavigation tFilter(pLocal);
	for (size_t i = 0; i + 1 < vCrumbs.size(); ++i)
	{
		Crumb_t& tDrop = vCrumbs[i];
		if (!tDrop.m_bRequiresDrop || !tDrop.m_pTargetArea || !tDrop.m_pTargetArea->IsOverlapping(tDrop.m_vPos, PLAYER_WIDTH))
			continue;

		const Vector vFrom = i > 0 ? vCrumbs[i - 1].m_vPos : pLocal->GetAbsOrigin();
		Vector vLanding{};
		bool bMoved = false;
		if (!NavHull::FitDrop(&tFilter, vFrom, tDrop.m_vPos, *tDrop.m_pTargetArea, tDrop.m_bRequiresCrouch, vLanding, bMoved))
		{
			if (bFits)
				iFailed = i;
			bFits = false;
			continue;
		}
		if (!bMoved)
			continue;

		tDrop.m_vPos = { vLanding.x, vLanding.y, tDrop.m_vPos.z };
		tDrop.m_vLanding = vLanding;
		tDrop.m_bCompactDrop = true;
		Vector vApproachDir = vLanding - vFrom;
		if (vApproachDir.Normalize2D() > 0.01f)
			tDrop.m_vApproachDir = vApproachDir;
		vCrumbs[i + 1].m_vPos = GetSafePointOnArea(tDrop.m_pTargetArea, vLanding);
	}
	return bFits;
}

void CNavEngine::KeepCrumbsOffWalls(CTFPlayer* pLocal, std::deque<Crumb_t>& vCrumbs, int iBudget)
{
	if (!Vars::Misc::Movement::NavEngine::HullCheck.Value || !pLocal || vCrumbs.size() < 2 || F::Ticks.m_bWarp || F::Ticks.m_bDoubletap)
		return;

	constexpr size_t nWindow = 16;
	constexpr int nProbes = 8;
	constexpr float flReach = HALF_PLAYER_WIDTH + NAV_WALL_CLEARANCE;
	constexpr float flMaxPush = flReach - NAV_GEN_HALF_WIDTH;
	const Vector vStepUp = { 0.f, 0.f, PLAYER_STEP_HEIGHT };
	const Vector vProbeMins = { -1.f, -1.f, 0.f };
	const Vector vProbeMaxs = { 1.f, 1.f, PLAYER_DUCK_HEIGHT - PLAYER_STEP_HEIGHT };
	CTraceFilterNavigation tFilter(pLocal);

	auto HullClear = [&](const Vector& vFrom, const Vector& vTo, float flHalfWidth, bool bCrouch)
		{
			CGameTrace tTrace{};
			return NavHull::SweepHull(&tFilter, vFrom + vStepUp, vTo + vStepUp, flHalfWidth, bCrouch ? NavHull::kHullDuckTop : NavHull::kHullStandTop, tTrace);
		};

	const size_t nEnd = std::min(vCrumbs.size() - 1, nWindow);
	for (size_t i = 0; i < nEnd && iBudget > 0; ++i)
	{
		Crumb_t& tCrumb = vCrumbs[i];
		if (tCrumb.m_bWallChecked)
			continue;

		tCrumb.m_bWallChecked = true;
		if (!tCrumb.m_pNavArea || tCrumb.IsTransition() || (i > 0 && vCrumbs[i - 1].IsTransition()))
			continue;

		iBudget--;
		const Vector vBase = tCrumb.m_vPos + vStepUp;
		Vector vPushDir = {};
		float flDepth = 0.f;
		for (int iProbe = 0; iProbe < nProbes; ++iProbe)
		{
			const float flYaw = static_cast<float>(iProbe) * (2.f * std::numbers::pi_v<float> / nProbes);
			const Vector vDir = { std::cos(flYaw), std::sin(flYaw), 0.f };

			CGameTrace tTrace{};
			SDK::TraceHull(vBase, vBase + vDir * flReach, vProbeMins, vProbeMaxs, MASK_PLAYERSOLID, &tFilter, &tTrace);
			if (tTrace.startsolid || tTrace.allsolid || tTrace.fraction >= 1.f)
				continue;

			const float flPenetration = flReach * (1.f - tTrace.fraction);
			vPushDir -= vDir * flPenetration;
			flDepth = std::max(flDepth, flPenetration);
		}

		if (vPushDir.Normalize() < 1.f || flDepth < 1.f)
			continue;

		CNavArea* pArea = tCrumb.m_pNavArea;
		Vector vMoved = tCrumb.m_vPos + vPushDir * std::min(flDepth, flMaxPush);
		vMoved.x = std::clamp(vMoved.x, pArea->m_vNwCorner.x, pArea->m_vSeCorner.x);
		vMoved.y = std::clamp(vMoved.y, pArea->m_vNwCorner.y, pArea->m_vSeCorner.y);
		vMoved.z = pArea->GetZ(vMoved.x, vMoved.y);
		if (vMoved.DistTo2DSqr(tCrumb.m_vPos) < 1.f)
			continue;

		const Vector vPrev = i > 0 ? vCrumbs[i - 1].m_vPos : pLocal->GetAbsOrigin();
		const Crumb_t& tNext = vCrumbs[i + 1];
		auto RouteClear = [&](const Vector& vPoint, float flHalfWidth)
			{
				return HullClear(vPrev, vPoint, flHalfWidth, tCrumb.m_bRequiresCrouch)
					&& (tNext.IsTransition() || HullClear(vPoint, tNext.m_vPos, flHalfWidth, tNext.m_bRequiresCrouch));
			};
		if (RouteClear(vMoved, RouteClear(tCrumb.m_vPos, HALF_PLAYER_WIDTH) ? HALF_PLAYER_WIDTH : NAV_GEN_HALF_WIDTH))
			tCrumb.m_vPos = vMoved;
	}
}

bool CNavEngine::ConsumeHullReject()
{
	const int iNow = I::GlobalVars->tickcount;
	if (m_iHullRejectExpireTick <= iNow || m_iHullRejectExpireTick > TICKCOUNT_TIMESTAMP(8.f))
		m_iHullRejects = 0;
	if (m_iHullRejects >= 6)
		return false;

	m_iHullRejects++;
	m_iHullRejectExpireTick = TICKCOUNT_TIMESTAMP(8.f);
	return true;
}

void CNavEngine::VischeckPath()
{
	if (!Vars::Misc::Movement::NavEngine::HullCheck.Value)
		m_vHullDebug.clear();
	if (m_vCrumbs.size() < 2 || m_bIgnoreTraces) return;

	auto pLocal = H::Entities.GetLocal();
	if (!pLocal) return;

	const float flInterval = std::clamp(Vars::Misc::Movement::NavEngine::VischeckTime.Value, 0.5f, 3.f);
	if (!m_tVischeck.Check(flInterval)) return;

	std::unique_lock lock(m_pMap->m_mutex, std::try_to_lock);
	if (!lock) return;
	m_tVischeck.Update();

	const bool bHullCheck = Vars::Misc::Movement::NavEngine::HullCheck.Value;
	const int iExpire = GetTransientVischeckExpireTick();
	const size_t nMax = std::min<size_t>(m_vCrumbs.size() - 1, 14);
	for (size_t i = 0; i < nMax; ++i)
	{
		bool bTraced = false;
		if (!CheckCrumbLink(pLocal, m_vCrumbs[i], m_vCrumbs[i + 1], bHullCheck, iExpire, bTraced))
		{
			AbandonPath("Traceline blocked");
			return;
		}
	}

	if (!bHullCheck)
		return;

	lock.unlock();
	size_t iFailed = 0;
	bool bGap = false;
	CBaseEntity* pBlocker = nullptr;
	constexpr float flRecheckDistance = 1600.f;
	if (HullCheckCrumbs(pLocal, m_vCrumbs, flRecheckDistance, iFailed, bGap, pBlocker)
		|| !lock.try_lock()
		|| !BlockHullFailure(m_vCrumbs, iFailed, bGap, pBlocker))
		return;

	auto vHullDebug = std::move(m_vHullDebug);
	AbandonPath(bGap ? "Gap in path" : "Hull blocked");
	if (m_vHullDebug.empty())
		m_vHullDebug = std::move(vHullDebug);
}

static float HazardAbandonThreshold(HazardKind eKind, bool bCapture, bool bSafeCapping)
{
	switch (eKind)
	{
	case HazardKind::Sentry: return 2500.f;
	case HazardKind::EnemyInvuln: return 1200.f;
	case HazardKind::Sticky: return (bCapture && !bSafeCapping) ? 2500.f : 900.f;
	case HazardKind::SentryMedium: return (bCapture && !bSafeCapping) ? 2500.f : 700.f;
	default: return std::numeric_limits<float>::infinity();
	}
}

void CNavEngine::CheckBlacklist(CTFPlayer* pLocal)
{
	const bool bCapture = m_eCurrentPriority == PriorityListEnum::Capture;
	const bool bSafeCapping = NavJobUtils::HasPreference(Vars::Misc::Movement::NavBot::PreferencesEnum::SafeCapping);
	F::Hazards.SetIgnoreSentries(m_eCurrentPriority == PriorityListEnum::SnipeSentry || (bCapture && !bSafeCapping));

	if (!m_tBlacklistCheck.Run(0.5f) || m_bIgnoreTraces) return;

	F::Hazards.UpdateBotStanding(m_pLocalArea);
	if (F::Hazards.BotStandingOnHazard() || pLocal->IsInvulnerable())
		return;

	const int iNow = I::GlobalVars->tickcount;
	if (iNow - m_iLastBlacklistAbandonTick < TIME_TO_TICKS(0.4f))
		return;

	std::unique_lock lock(m_pMap->m_mutex, std::try_to_lock);
	if (!lock) return;

	const Vector vLocalOrigin = pLocal->GetAbsOrigin();
	for (size_t i = 0; i < m_vCrumbs.size() && i < 20; ++i)
	{
		const auto& tCrumb = m_vCrumbs[i];
		Vector vAhead = tCrumb.m_vPos - vLocalOrigin; vAhead.z = 0.f;
		if (vAhead.LengthSqr() > 1800.f * 1800.f) break;

		if (!tCrumb.m_pNavArea) continue;
		const float flHazard = F::Hazards.GetCost(tCrumb.m_pNavArea);
		const Hazard_t* pHazard = F::Hazards.GetHazard(tCrumb.m_pNavArea);
		const float flThreshold = pHazard ? HazardAbandonThreshold(pHazard->m_eKind, bCapture, bSafeCapping) : (bCapture ? 4000.f : 2500.f);

		const bool bAcceptedHazard = tCrumb.m_pNavArea == m_pAcceptedHazardArea && iNow < m_iAcceptedHazardExpireTick;
		const char* sReason = nullptr;
		if (!std::isfinite(flHazard))
			sReason = "Hard-blocked area ahead";
		else if (flHazard >= flThreshold && !bAcceptedHazard)
		{
			sReason = "Hazardous area ahead";
			m_pHazardAbandonArea = tCrumb.m_pNavArea;
		}
		else if (tCrumb.m_pNavArea && tCrumb.m_pNavArea != m_pLocalArea
			&& m_pMap->IsAreaBlocked(tCrumb.m_pNavArea, iNow))
			sReason = "Area blacklisted (stuck)";

		if (sReason)
		{
			m_iLastBlacklistAbandonTick = iNow;
			AbandonPath(sReason);
			return;
		}
	}
}

void CNavEngine::Reset(bool bForced)
{
	CancelPath();
	ClearStuckDestination();
	m_bIgnoreTraces = false;
	m_iNextRepathTick = 0;
	m_iLastBlacklistAbandonTick = 0;
	m_pHazardAbandonArea = nullptr;
	m_pAcceptedHazardArea = nullptr;
	m_iAcceptedHazardExpireTick = 0;
	m_pLocalArea = nullptr;
	m_pStartAreaCache = nullptr;
	m_bStartAreaCacheValid = false;
	m_vHullDebug.clear();
	m_mHullWalkCache.clear();
	m_tStats = {};
	m_uAnchorResolveFailures = m_uLostBoardingReplans = 0;
	for (auto& tDoor : m_vBlockedDoors)
	{
		if (tDoor.m_bActive)
			ReleaseBlockedDoor(tDoor);
	}
	m_vBlockedDoors.clear();
	s_tDoorPoseCache.clear();
	s_bDoorWake = false;
	m_tDoorUpdateTimer.Update();
	m_bLocalAreaSearchFailed = false;
	m_tOffMeshTimer.Update();
	m_vOffMeshTarget = {};
	m_tNoAreaRetry.Update();
	m_tVischeck.Update();
	m_tBlacklistCheck.Update();
	m_tSetupCheck.Update();
	m_bSetupTime = false;
	m_aPayloadPos = {};
	m_aPayloadMoveTime = {};
	m_aSeenPayload = {};

	m_uWorldGeneration++;
	if (m_pPathWorker) m_pPathWorker->CancelAll();
	F::NavEngineV2.CancelPathQueries();
	NavPolicy::Reset();

	if (m_pMap) m_pMap->Reset();
	EnsureMapLoaded(bForced);
}

bool CNavEngine::EnsureMapLoaded(bool bForced)
{
	const char* szLevelName = I::EngineClient ? I::EngineClient->GetLevelName() : nullptr;
	const std::string_view sLevelName = szLevelName ? szLevelName : "";
	if (sLevelName.empty())
		return false;

	if (Vars::Misc::Movement::NavEngineV2::Enabled.Value)
	{
		// V2 never reads .nav files: synthesize the area query layer from the
		// V2 base mesh once it is ready so jobs/hazards/goal queries work.
		if (sLevelName != m_sNavLevel)
		{
			if (m_pPathWorker) m_pPathWorker->Stop();
			m_pMap.reset();
			m_vRespawnRoomExitAreas.clear();
			m_bUpdatedRespawnRooms = false;
			m_bNavLoadAttempted = false;
			m_bV2SyntheticMap = false;
			m_sNavLevel = std::string(sLevelName);
		}
		if (m_pMap && m_pMap->m_eState == NavStateEnum::Active && m_bV2SyntheticMap)
		{
			if (m_pPathWorker && m_pPathWorker->IsRunning())
				return true;
			if (m_pPathWorker && m_pPathWorker->Start(m_pMap.get()))
				return true;
			return false;
		}
		if (!F::NavEngineV2.IsReady())
			return false;
		auto pMap = std::make_unique<CMap>();
		pMap->m_sMapName = std::string(sLevelName);
		F::NavEngineV2.BuildLegacyNavFile(pMap->m_navfile);
		pMap->m_navfile.m_sMapName = std::string(sLevelName);
		pMap->m_eState = pMap->m_navfile.m_vAreas.empty() ? NavStateEnum::Unavailable : NavStateEnum::Active;
		if (pMap->m_eState != NavStateEnum::Active)
			return false;
		if (m_pPathWorker) m_pPathWorker->Stop();
		m_pMap = std::move(pMap);
		m_bV2SyntheticMap = true;
		m_vRespawnRoomExitAreas.clear();
		m_bUpdatedRespawnRooms = false;
		m_bNavLoadAttempted = true;
		F::Hazards.Reset();
		if (!m_pPathWorker || !m_pPathWorker->Start(m_pMap.get()))
		{
			m_sLastFailureReason = "Path worker failed to start";
			m_pMap.reset();
			m_bV2SyntheticMap = false;
			return false;
		}
		m_sLastFailureReason.clear();
		return true;
	}

	const bool bLevelChanged = sLevelName != m_sNavLevel || m_bV2SyntheticMap;
	if (bLevelChanged)
	{
		NavAutogen::Cancel();
		m_bManualNavGeneration = false;
	}
	if (m_bV2SyntheticMap)
	{
		if (m_pPathWorker) m_pPathWorker->Stop();
		m_pMap.reset();
		m_bV2SyntheticMap = false;
	}
	if (!Vars::Misc::Movement::NavEngine::Generate.Value && !m_bManualNavGeneration && NavAutogen::IsPending())
		NavAutogen::Cancel(false);
	const bool bGenerated = NavAutogen::TakeResult();
	if (NavAutogen::IsPending())
	{
		m_sLastFailureReason = "Generating navmesh";
		return false;
	}
	m_bManualNavGeneration = false;
	if (!bLevelChanged)
	{
		if (m_pMap && m_pMap->m_eState == NavStateEnum::Active)
		{
			if (m_pPathWorker && m_pPathWorker->IsRunning())
				return true;
			if (!bForced && m_bNavLoadAttempted && !m_tNavRetry.Check(1.f))
				return false;
			if (m_pPathWorker && m_pPathWorker->Start(m_pMap.get()))
			{
				m_tNavRetry.Update();
				m_sLastFailureReason.clear();
				return true;
			}
			m_sLastFailureReason = "Path worker failed to start";
			m_pMap.reset();
			m_tNavRetry.Update();
			return false;
		}
		if (!bGenerated && !bForced && m_bNavLoadAttempted && !m_tNavRetry.Check(1.f))
			return false;
	}

	m_sNavLevel = sLevelName;

	std::string sNormalizedLevel(sLevelName);
	std::replace(sNormalizedLevel.begin(), sNormalizedLevel.end(), '\\', '/');

	std::filesystem::path tLevelPath(sNormalizedLevel);
	std::string sMapName = tLevelPath.filename().replace_extension().string();
	if (sMapName.empty())
		return false;

	std::string sBaseMapName = sMapName;
	if (const size_t uUgcPos = sBaseMapName.find(".ugc"); uUgcPos != std::string::npos && uUgcPos > 0)
		sBaseMapName.resize(uUgcPos);

	const std::filesystem::path tWorkingDirectory = std::filesystem::current_path();
	std::filesystem::path tGameDirectory = I::EngineClient->GetGameDirectory() ? I::EngineClient->GetGameDirectory() : "tf";
	if (tGameDirectory.empty())
		tGameDirectory = "tf";
	if (tGameDirectory.is_relative())
		tGameDirectory = tWorkingDirectory / tGameDirectory;
	tGameDirectory = tGameDirectory.lexically_normal();

	const std::filesystem::path tInstallPath = (tGameDirectory / "maps" / (sMapName + ".nav")).lexically_normal();
	m_sNavInstallPath = tInstallPath.string();

	std::vector<std::filesystem::path> vCandidates;
	std::unordered_set<std::string> setSeenCandidates;
	auto AddCandidate = [&](std::filesystem::path tCandidate)
	{
		if (tCandidate.empty())
			return;
		tCandidate.replace_extension(".nav");
		if (!tCandidate.has_extension())
			return;
		tCandidate = tCandidate.lexically_normal();
		if (setSeenCandidates.insert(tCandidate.string()).second)
			vCandidates.push_back(std::move(tCandidate));
	};

	auto AddNameCandidates = [&](const std::string& sName)
	{
		const std::string sFile = sName + ".nav";
		AddCandidate(tGameDirectory / "maps" / sFile);
		AddCandidate(tGameDirectory / "download" / "maps" / sFile);
		AddCandidate(tGameDirectory / "maps" / "workshop" / sFile);
		AddCandidate(tGameDirectory / "download" / "maps" / "workshop" / sFile);
		AddCandidate(tWorkingDirectory / "tf" / "maps" / sFile);
		AddCandidate(tWorkingDirectory / "tf" / "download" / "maps" / sFile);
		AddCandidate(tWorkingDirectory / "tf" / "maps" / "workshop" / sFile);
		AddCandidate(tWorkingDirectory / "tf" / "download" / "maps" / "workshop" / sFile);
		AddCandidate(tWorkingDirectory / "maps" / sFile);
		AddCandidate(tWorkingDirectory / "tf" / sFile);
		AddCandidate(tWorkingDirectory / "unibox" / "Nav" / sFile);
		AddCandidate(tWorkingDirectory / "Unibox" / "Nav" / sFile);
	};

	AddNameCandidates(sMapName);
	AddCandidate(tGameDirectory / sNormalizedLevel);
	AddCandidate(tWorkingDirectory / "tf" / sNormalizedLevel);
	if (sBaseMapName != sMapName)
		AddNameCandidates(sBaseMapName);

	std::error_code tError;
	auto AddCustomDirCandidates = [&](const std::filesystem::path& tCustomRoot)
	{
		if (!std::filesystem::is_directory(tCustomRoot, tError))
			return;
		for (const auto& tEntry : std::filesystem::directory_iterator(tCustomRoot, tError))
		{
			if (tError || !tEntry.is_directory(tError))
				continue;
			const auto& tPackDir = tEntry.path();
			AddCandidate(tPackDir / "maps" / (sMapName + ".nav"));
			AddCandidate(tPackDir / "maps" / "workshop" / (sMapName + ".nav"));
			if (sBaseMapName != sMapName)
			{
				AddCandidate(tPackDir / "maps" / (sBaseMapName + ".nav"));
				AddCandidate(tPackDir / "maps" / "workshop" / (sBaseMapName + ".nav"));
			}
		}
	};

	AddCustomDirCandidates(tGameDirectory / "custom");
	const std::filesystem::path tWorkCustom = (tWorkingDirectory / "tf" / "custom").lexically_normal();
	if (tWorkCustom != (tGameDirectory / "custom").lexically_normal())
		AddCustomDirCandidates(tWorkCustom);

	if (m_pPathWorker) m_pPathWorker->Stop();
	if (m_pMap && m_pMap->m_eState == NavStateEnum::Active)
	{
		F::NavBotDanger.ResetSpawn();
		F::Hazards.Reset();
	}

	m_pMap.reset();
	m_vRespawnRoomExitAreas.clear();
	m_bUpdatedRespawnRooms = false;
	m_bMapHasBlueSetupGate = false;
	m_bMapHasRedSetupGate = false;
	bool bTriedAnyFile = false;
	const unsigned uBspSize = NavAutogen::MapSize(std::string(sLevelName));
	auto LoadGenerated = [&]()
	{
		const std::string sPath = NavAutogen::FilePath(std::string(sLevelName));
		if (!std::filesystem::is_regular_file(sPath, tError)) return;
		auto pGenerated = std::make_unique<CMap>(sPath.c_str());
		if (NavAutogen::IsCurrent(pGenerated->m_navfile, uBspSize))
			m_pMap = std::move(pGenerated);
	};
	if (bGenerated || Vars::Misc::Movement::NavEngine::PreferGenerated.Value)
		LoadGenerated();

	for (const auto& tCandidate : vCandidates)
	{
		if (m_pMap) break;
		if (!std::filesystem::is_regular_file(tCandidate, tError))
			continue;

		bTriedAnyFile = true;
		const std::string sCandidate = tCandidate.string();
		auto pCandidateMap = std::make_unique<CMap>(sCandidate.c_str());
		if (pCandidateMap->m_eState == NavStateEnum::Active)
		{
			m_pMap = std::move(pCandidateMap);
			if (Vars::Debug::Logging.Value)
				SDK::Output("NavEngine", std::format("Nav File location: {}", sCandidate).c_str(), { 50, 255, 50 }, OUTPUT_CONSOLE | OUTPUT_DEBUG | OUTPUT_TOAST | OUTPUT_MENU);
			break;
		}
	}

	if (!m_pMap && I::FileSystem)
	{
		std::vector<std::string> vFsCandidates;
		std::unordered_set<std::string> setSeenFs;
		auto AddFsCandidate = [&](std::string sRel)
		{
			if (sRel.empty())
				return;
			std::replace(sRel.begin(), sRel.end(), '\\', '/');
			if (setSeenFs.insert(sRel).second)
				vFsCandidates.push_back(std::move(sRel));
		};

		if (sNormalizedLevel.find('/') != std::string::npos)
		{
			std::filesystem::path tRelPath(sNormalizedLevel);
			tRelPath.replace_extension(".nav");
			AddFsCandidate(tRelPath.generic_string());
		}
		AddFsCandidate("maps/" + sMapName + ".nav");
		AddFsCandidate("maps/workshop/" + sMapName + ".nav");
		if (sBaseMapName != sMapName)
		{
			AddFsCandidate("maps/" + sBaseMapName + ".nav");
			AddFsCandidate("maps/workshop/" + sBaseMapName + ".nav");
		}

		constexpr const char* aPathIds[] = { "GAME", "BSP", nullptr };
		for (const auto& sRelPath : vFsCandidates)
		{
			for (const char* szPathId : aPathIds)
			{
				const FileHandle_t hFile = I::FileSystem->Open(sRelPath.c_str(), "rb", szPathId);
				if (!hFile)
					continue;

				const unsigned uSize = I::FileSystem->Size(hFile);
				if (uSize >= 16 && uSize <= 512u * 1024u * 1024u)
				{
					std::vector<uint8_t> vData(uSize);
					const int iRead = I::FileSystem->Read(vData.data(), static_cast<int>(uSize), hFile);
					I::FileSystem->Close(hFile);
					if (iRead == static_cast<int>(uSize))
					{
						bTriedAnyFile = true;
						const std::string sVirtualPath = std::format("[FS:{}] {}", szPathId ? szPathId : "DEFAULT", sRelPath);
						auto pCandidateMap = std::make_unique<CMap>(sVirtualPath.c_str(), vData.data(), vData.size());
						if (pCandidateMap->m_eState == NavStateEnum::Active)
						{
							m_pMap = std::move(pCandidateMap);
							if (Vars::Debug::Logging.Value)
								SDK::Output("NavEngine", std::format("Nav File location: {}", sVirtualPath).c_str(), { 50, 255, 50 }, OUTPUT_CONSOLE | OUTPUT_DEBUG | OUTPUT_TOAST | OUTPUT_MENU);
							break;
						}
					}
				}
				else
				{
					I::FileSystem->Close(hFile);
				}
			}
			if (m_pMap)
				break;
		}
	}

	if (!m_pMap && !bGenerated && !Vars::Misc::Movement::NavEngine::PreferGenerated.Value)
		LoadGenerated();
	if (!m_pMap && Vars::Misc::Movement::NavEngine::Generate.Value
		&& (Vars::Misc::Movement::NavEngine::Enabled.Value || Vars::Misc::Movement::FollowBot::UseNav.Value))
		NavAutogen::Start(std::string(sLevelName));

	if (m_pMap && m_pMap->m_eState == NavStateEnum::Active)
	{
		for (const auto& tArea : m_pMap->m_navfile.m_vAreas)
		{
			m_bMapHasBlueSetupGate |= (tArea.m_iTFAttributeFlags & TF_NAV_BLUE_SETUP_GATE) != 0;
			m_bMapHasRedSetupGate |= (tArea.m_iTFAttributeFlags & TF_NAV_RED_SETUP_GATE) != 0;
			if (m_bMapHasBlueSetupGate && m_bMapHasRedSetupGate) break;
		}
		if (!m_pPathWorker || !m_pPathWorker->Start(m_pMap.get()))
		{
			m_sLastFailureReason = "Path worker failed to start";
			m_pMap.reset();
		}
		else
			m_sLastFailureReason.clear();
	}
	else
	{
		m_sLastFailureReason = NavAutogen::IsPending() ? "Generating navmesh"
			: bTriedAnyFile ? "Invalid or unsupported navmesh file" : "Navmesh file not found";
	}

	m_sNavLevel = sLevelName;
	m_bNavLoadAttempted = true;
	m_tNavRetry.Update();
	return m_pMap && m_pMap->m_eState == NavStateEnum::Active && m_pPathWorker && m_pPathWorker->IsRunning();
}

std::string CNavEngine::GetNavInstallPath()
{
	if (m_sNavInstallPath.empty())
	{
		const char* szLevelName = I::EngineClient ? I::EngineClient->GetLevelName() : nullptr;
		std::filesystem::path tMapName = std::filesystem::path(szLevelName ? szLevelName : "").filename();
		std::filesystem::path tGameDirectory = I::EngineClient && I::EngineClient->GetGameDirectory() ? I::EngineClient->GetGameDirectory() : "tf";
		if (tGameDirectory.is_relative())
			tGameDirectory = std::filesystem::current_path() / tGameDirectory;
		tMapName.replace_extension(".nav");
		m_sNavInstallPath = (tGameDirectory / "maps" / tMapName).lexically_normal().string();
	}
	return m_sNavInstallPath;
}

void CNavEngine::Shutdown()
{
	NavAutogen::Cancel();
	CancelPath();
	if (m_pPathWorker) m_pPathWorker->Stop();
	++m_uWorldGeneration;
	F::NavBotDanger.ResetSpawn();
	F::Hazards.Reset();
	m_pMap.reset();
	m_sNavLevel.clear();
	m_sNavInstallPath.clear();
	m_bNavLoadAttempted = false;
	m_bManualNavGeneration = false;
	m_bWasEnabled = false;
	m_pLocalArea = nullptr;
	m_pStartAreaCache = nullptr;
	m_bStartAreaCacheValid = false;
	m_vRespawnRoomExitAreas.clear();
	m_bUpdatedRespawnRooms = false;
	m_vBlockedDoors.clear();
	m_pHazardAbandonArea = nullptr;
	m_pAcceptedHazardArea = nullptr;
	m_mHullWalkCache.clear();
	m_bMapHasBlueSetupGate = false;
	m_bMapHasRedSetupGate = false;
}

bool CNavEngine::IsGeneratingNavMesh() const
{
	return NavAutogen::IsPending();
}

void CNavEngine::ServiceNavGeneration()
{
	if (NavAutogen::IsPending() && I::EngineClient && I::EngineClient->IsInGame())
		EnsureMapLoaded();
}

bool CNavEngine::GenerateNavMesh()
{
	if (!I::EngineClient || !I::EngineClient->IsInGame()) return false;
	const char* szLevel = I::EngineClient->GetLevelName();
	if (!szLevel || !*szLevel) return false;
	const std::string sLevel = szLevel;
	// Manual regeneration invalidates area pointers without a level-init event.
	F::NavBotCore.Reset();
	F::GameObjectiveController.Reset();
	Shutdown();
	m_sNavLevel = sLevel;
	m_bManualNavGeneration = NavAutogen::Start(sLevel);
	return m_bManualNavGeneration;
}

void CNavEngine::CancelNavGeneration()
{
	NavAutogen::Cancel(false);
	m_bManualNavGeneration = false;
}

bool CNavEngine::IsNavMeshLoaded() const
{
	return m_pMap && m_pMap->m_eState == NavStateEnum::Active && m_pPathWorker && m_pPathWorker->IsRunning();
}

bool CNavEngine::IsReady()
{
	if (Vars::Misc::Movement::NavEngineV2::Enabled.Value)
		return I::EngineClient && I::EngineClient->IsInGame() && F::NavEngineV2.IsReady();
	if (!Vars::Misc::Movement::NavEngine::Enabled.Value) { m_tRestartTimer.Update(); return false; }
	if (!m_tRestartTimer.Check(0.5f))                       return false;
	if (!I::EngineClient || !I::EngineClient->IsInGame())   return false;
	return IsNavMeshLoaded();
}

std::string CNavEngine::RunNavBenchmark(int iIterations)
{
	const bool bCompareV1 = iIterations < 0;
	iIterations = std::clamp(std::abs(iIterations), 1, 20);
	const bool bV2 = Vars::Misc::Movement::NavEngineV2::Enabled.Value;

	auto fLegacyBenchmark = [&]() -> std::string
	{
		if (!m_pMap || m_pMap->m_eState != NavStateEnum::Active)
			return "V1 not ready";
		auto& vAreas = m_pMap->m_navfile.m_vAreas;
		if (vAreas.size() < 4)
			return "V1 too few areas";
		const int iPairs = std::min<int>(128, int(vAreas.size()));
		std::vector<std::pair<CNavArea*, CNavArea*>> pairs;
		pairs.reserve(size_t(iPairs));
		uint64_t uSeed = 0x9e3779b97f4a7c15ull;
		auto fNext = [&]() -> uint32_t
		{
			uSeed = uSeed * 6364136223846793005ull + 1442695040888963407ull;
			return uint32_t(uSeed >> 32);
		};
		for (int i = 0; i < iPairs; ++i)
		{
			CNavArea* pA = &vAreas[fNext() % uint32_t(vAreas.size())];
			CNavArea* pB = &vAreas[fNext() % uint32_t(vAreas.size())];
			if (pB == pA)
				pB = &vAreas[(size_t(pB - vAreas.data()) + 1) % vAreas.size()];
			pairs.emplace_back(pA, pB);
		}
		const SolveContext tCtx = CMap::BuildSolveContext(true);
		std::vector<CNavArea*> vPath;
		vPath.reserve(64);
		std::lock_guard lock(m_pMap->m_mutex);
		for (int i = 0; i < std::min<int>(16, iPairs); ++i)
			m_pMap->Solve(pairs[size_t(i)].first, pairs[size_t(i)].second, tCtx, vPath, nullptr);
		std::vector<double> times;
		times.reserve(pairs.size() * size_t(iIterations));
		size_t nSuccess = 0, nWaypoints = 0;
		const auto tStart = std::chrono::steady_clock::now();
		for (int it = 0; it < iIterations; ++it)
		{
			for (const auto& [pA, pB] : pairs)
			{
				const auto t0 = std::chrono::steady_clock::now();
				const int iResult = m_pMap->Solve(pA, pB, tCtx, vPath, nullptr);
				const auto t1 = std::chrono::steady_clock::now();
				times.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
				if (iResult == 0 || iResult == 3)
				{
					++nSuccess;
					nWaypoints += vPath.size();
				}
			}
		}
		const auto tEnd = std::chrono::steady_clock::now();
		std::sort(times.begin(), times.end());
		auto fPct = [&](double flPct) -> double
		{
			if (times.empty()) return 0.0;
			const size_t uIdx = std::min(times.size() - 1, size_t(flPct * double(times.size() - 1)));
			return times[uIdx];
		};
		const double flMean = !times.empty() ? std::accumulate(times.begin(), times.end(), 0.0) / double(times.size()) : 0.0;
		const size_t nBytes = vAreas.size() * sizeof(CNavArea)
			+ m_pMap->m_navfile.m_vTailData.size();
		return std::format("V1 map={} areas={} graphKB={:.1f} paths={} iters={} ok={} avgWaypoints={:.1f} totalMs={:.2f} meanUs={:.1f} p50Us={:.1f} p95Us={:.1f}",
			m_pMap->m_sMapName, vAreas.size(), double(nBytes) / 1024.0,
			int(times.size()), iIterations, nSuccess,
			nSuccess ? double(nWaypoints) / double(nSuccess) : 0.0,
			std::chrono::duration<double, std::milli>(tEnd - tStart).count(),
			flMean, fPct(0.50), fPct(0.95));
	};

	std::string sResult = "not ready";
	if (bV2)
	{
		EnsureMapLoaded();
		sResult = F::NavEngineV2.RunBenchmark(iIterations);
		if (bCompareV1)
		{
			const std::string sLegacy = fLegacyBenchmark();
			if (sLegacy.starts_with("V1 map="))
				sResult += " " + sLegacy;
		}
	}
	else
		sResult = fLegacyBenchmark();

	const size_t nSynthAreas = m_pMap ? m_pMap->m_navfile.m_vAreas.size() : 0;
	size_t nSynthHeapBytes = 0;
	if (m_pMap)
	{
		for (const auto& area : m_pMap->m_navfile.m_vAreas)
		{
			nSynthHeapBytes += area.m_vConnections.capacity() * sizeof(NavConnect_t);
		}
		for (const auto& spots : m_pMap->m_navfile.m_vAreaHidingSpots)
		{
			nSynthHeapBytes += spots.HeapBytes();
		}
	}
	sResult += std::format(" engine={} synthAreas={} synthAreaKB={:.1f} synthHeapKB={:.1f} stats(sub={},rej={},aband={},stuck={},short={})",
		bV2 ? "v2" : "v1", nSynthAreas, double(nSynthAreas * sizeof(CNavArea)) / 1024.0,
		double(nSynthHeapBytes) / 1024.0,
		m_tStats.m_iSubmitted, m_tStats.m_iHullRejects, m_tStats.m_iAbandons, m_tStats.m_iStuck, m_tStats.m_iShortcuts);

	if (const char* szDir = std::getenv("UNIBOX_NAV_DIAG_DIR"); szDir && *szDir)
	{
		std::error_code tError;
		const std::filesystem::path tDir(szDir);
		std::filesystem::create_directories(tDir, tError);
		std::ofstream tFile(tDir / "navbench.txt", std::ios::app);
		if (tFile)
			tFile << sResult << '\n';
	}
	return sResult;
}

uint32_t CNavEngine::ActiveDestinationHandle() const
{
	if (!Vars::Misc::Movement::NavEngineV2::Enabled.Value || m_vCrumbs.empty() || m_bRepathRequested
		|| m_uPendingRequestId || s_v2RouteRevision != F::NavEngineV2.Revision())
		return 0;
	return m_vCrumbs.back().m_uPosHandle;
}

bool CNavEngine::ResolveActiveDestinationAnchor()
{
	if (!m_uDestinationAnchorHandle)
		return true;
	Vector goal{};
	if (!F::NavEngineV2.ResolveAttachedPoint(m_uDestinationAnchorHandle, m_vDestinationAnchorLocal, goal))
	{
		++m_uAnchorResolveFailures;
		CancelPath();
		m_sLastFailureReason = "Moving destination lost";
		return false;
	}
	m_vLastDestination = goal;
	return true;
}

bool CNavEngine::HasGroundSupport(CTFPlayer* pLocal, uint32_t handle)
{
	if (!pLocal || !pLocal->OnSolid()) return false;
	auto* ground = pLocal->m_hGroundEntity().Get();
	if (!ground) return false;
	for (auto* ent = ground; ent; ent = ent->GetMoveParent())
	{
		if (ent->entindex() == 0) return !handle;
		if (handle && uint32_t(ent->GetRefEHandle().ToInt()) == handle) return true;
		if (!handle && (ent->GetClassID() == ETFClassID::CFuncTrackTrain || uint8_t(ent->movetype()) != MOVETYPE_NONE))
			return false;
	}
	return !handle;
}

static bool IsMovingStep(const Crumb_t& c)
{
	return c.m_iLinkType == kNavV2LinkStep && c.IsMovingBoundary();
}

static bool ReachedMovingLanding(CTFPlayer* pLocal, const Crumb_t& boundary)
{
	const Vector origin = pLocal->GetAbsOrigin();
	return origin.DistTo2DSqr(boundary.m_vLanding) <= NavCheckpoint::HalfWidth * NavCheckpoint::HalfWidth
		&& std::fabs(origin.z - boundary.m_vLanding.z) <= TFGame::STEP_HEIGHT
		&& CNavEngine::HasGroundSupport(pLocal, boundary.m_uLandingHandle);
}

bool CNavEngine::RefreshV2MovingCrumbs(CTFPlayer* pLocal)
{
	const bool pendingLanding = m_tLastCrumb.IsMovingBoundary();
	if (m_vCrumbs.empty() || (!m_uAnchoredWaypointCount && !pendingLanding))
		return true;
	auto resolve = [&](uint32_t handle, const Vector& local, Vector& world)
	{
		if (!handle || F::NavEngineV2.ResolveAttachedPoint(handle, local, world))
			return true;
		++m_uAnchorResolveFailures;
		return false;
	};
	auto refresh = [&](Crumb_t& c, bool active, bool committed)
	{
		if (!c.m_uPosHandle && !c.m_uLandingHandle)
			return true;
		if (!resolve(c.m_uLandingHandle, c.m_vLandingLocal, c.m_vLanding))
			return false;
		// The source can retreat or disappear on the tick we land.
		if (active && c.IsMovingBoundary() && (IsMovingStep(c) || committed) && ReachedMovingLanding(pLocal, c))
			return true;
		if (committed && (&c == &m_tLastCrumb || !pLocal->OnSolid()))
			return true;
		if (!resolve(c.m_uPosHandle, c.m_vPosLocal, c.m_vPos))
			return false;
		if (c.m_iLinkType)
			RefreshCrumbTransition(c, pLocal);
		return !c.IsMovingBoundary() || F::NavEngineV2.ValidateAttachedTransition(
			c.m_iLinkType, c.m_uPosHandle, c.m_vPos, c.m_uLandingHandle, c.m_vLanding);
	};

	// A step still needs its arc until the arrival waypoint is consumed. After
	// takeoff, only the landing waypoint matters; the old lip can move away.
	bool valid = refresh(m_tLastCrumb, true, m_tLastCrumb.IsTransition());
	for (auto& c : m_vCrumbs)
	{
		if (!valid) break;
		const bool active = &c == &m_vCrumbs.front() && !pendingLanding;
		const bool committed = active && (c.m_bDropCommitted || (c.m_bRequiresJump && m_iJumpStartTick));
		valid = refresh(c, active, committed);
	}
	if (valid)
	{
		if (pendingLanding && (IsMovingStep(m_tLastCrumb) || pLocal->OnSolid())
			&& F::NavEngineV2.CrossesDoor(pLocal->GetAbsOrigin(), m_tLastCrumb.m_vLanding))
			valid = false;
		// A consumed door entry still authorizes only its recorded exit approach.
		const bool pendingDoorExit = m_tLastCrumb.m_iLinkType == kNavV2LinkDoor
			&& m_vCrumbs.front().m_uPosHandle == m_tLastCrumb.m_uLandingHandle
			&& (m_vCrumbs.front().m_vPos - m_tLastCrumb.m_vLanding).LengthSqr() < 1.f;
		Vector previous = pendingLanding || pendingDoorExit ? m_tLastCrumb.m_vLanding : pLocal->GetAbsOrigin();
		for (const auto& c : m_vCrumbs)
		{
			// A committed airborne jump/drop keeps its landing, not its old lip.
			if (&c == &m_vCrumbs.front() && !pendingLanding && !pLocal->OnSolid()
				&& (c.m_bDropCommitted || (c.m_bRequiresJump && m_iJumpStartTick)))
			{
				previous = c.m_vLanding;
				continue;
			}
			if (F::NavEngineV2.CrossesDoor(previous, c.m_vPos)
				|| (c.m_iLinkType && c.m_iLinkType != kNavV2LinkDoor && F::NavEngineV2.CrossesDoor(c.m_vPos, c.m_vLanding)))
			{
				valid = false;
				break;
			}
			previous = c.m_iLinkType ? c.m_vLanding : c.m_vPos;
		}
	}
	if (valid)
	{
		if (m_uDestinationAnchorHandle)
			m_vLastDestination = m_vCrumbs.back().m_vPos;
		return true;
	}
	++m_uLostBoardingReplans;
	if (m_eCurrentPriority == PriorityListEnum::Capture)
		CancelPath(); // Let the job reacquire the current platform.
	else
	{
		ClearPathState(true);
		m_bRepathRequested = true;
		m_iNextRepathTick = 0;
	}
	m_sLastFailureReason = "Moving platform connection lost";
	return false;
}

void CNavEngine::ClearPathState(bool keepDestination)
{
	if (!keepDestination)
	{
		m_uDestinationAnchorHandle = 0;
		m_vDestinationAnchorLocal = {};
	}
	m_vCrumbs.clear();
	m_uAnchoredWaypointCount = 0;
	m_iLastFollowTick = -1;
	m_tCurrentCrumb = {};
	m_tLastCrumb = {};
	m_vCurrentPathDir = {};
	m_vLastLookTarget = {};
	m_iRecentFallSpeedIndex = 0;
	m_nRecentFallSpeedCount = 0;
	m_vLastStuckSamplePos = {};
	m_flLastDistToCrumb = FLT_MAX;
	m_vLastShortcutCheck = {};
	m_pLastProgressArea = nullptr;
	m_iStuckJumps = 0;
	m_iJumpStartTick = 0;
	m_iDoorWaitStartTick = 0;
	m_iDoorWaitEntIndex = 0;
	m_bHoldingCrouch = false;
	m_vOffMeshTarget = {};
	ResetFollowVariation();
	m_vHullDebug.clear();
	m_tStuckSampleTimer.Update();
	m_tLastProgressTimer.Update();
}

void CNavEngine::AbandonPath(const char* sReason, bool bStuck)
{
	if (!m_pMap) return;

	m_sLastFailureReason = sReason;
	m_tStats.m_iAbandons++;
	m_tStats.m_sLastAbandon = sReason;
	m_tStats.m_flLastAbandonTime = I::GlobalVars ? I::GlobalVars->curtime : 0.f;
	bool bGiveUp = false;
	if (bStuck)
	{
		m_tStats.m_iStuck++;
		RecordStuckFailure();

		const int iNow = NavRuntime::CurrentTick();
		if (m_iStuckDestinationCount > 0 && m_iStuckDestinationExpireTick > iNow
			&& m_vStuckDestination.DistToSqr(m_vLastDestination) <= 160.f * 160.f)
			m_iStuckDestinationCount++;
		else
		{
			m_iStuckDestinationCount = 1;
			m_vStuckDestination = m_vLastDestination;
		}
		m_iStuckDestinationExpireTick = TICKCOUNT_TIMESTAMP(std::max(Vars::Misc::Movement::NavEngine::StuckExpireTime.Value, 1)
			+ std::max(Vars::Misc::Movement::NavEngine::StuckBlacklistTime.Value, 1) * std::min(m_iStuckDestinationCount, 5));
		bGiveUp = m_iStuckDestinationCount >= 4;
	}
	ClearPathState(!bGiveUp && (bStuck || m_bRepathOnFail));
	m_uPendingRequestId = 0;
	if (m_pPathWorker) m_pPathWorker->CancelAll();
	F::NavEngineV2.CancelPathQueries();
	if (bGiveUp)
	{
		m_sLastFailureReason = "Repeated stuck failures";
		m_vFailedDestination = m_vLastDestination;
		m_iFailedDestinationTick = TICKCOUNT_TIMESTAMP(std::min(2.5f * (m_iStuckDestinationCount - 3), 15.f));
		m_bRepathRequested = false;
		m_bRepathOnFail = false;
		m_eCurrentPriority = PriorityListEnum::None;
	}
	else if (bStuck || m_bRepathOnFail)
	{
		m_bRepathRequested = true;
		m_iNextRepathTick = std::max(m_iNextRepathTick, TICKCOUNT_TIMESTAMP(bStuck ? 0.1f : 0.2f));
	}
	else
	{
		m_eCurrentPriority = PriorityListEnum::None;
	}
}

CNavArea* CNavEngine::GetPathStartArea(CTFPlayer* pLocal, const Vector& vLocalOrigin)
{
	if (!m_pMap || !pLocal)
		return m_pLocalArea;

	const bool bLocalValid = m_pMap->IsAreaValid(m_pLocalArea);
	if (bLocalValid)
	{
		const float flLocalRise = m_pLocalArea->GetNearestPoint(Vector2D(vLocalOrigin.x, vLocalOrigin.y)).z - vLocalOrigin.z;
		if (!pLocal->OnSolid() || (flLocalRise <= PLAYER_STEP_HEIGHT && m_pLocalArea->IsOverlapping(vLocalOrigin, HALF_PLAYER_WIDTH)))
		{
			m_bStartAreaCacheValid = false;
			return m_pLocalArea;
		}
	}
	else if (!pLocal->OnSolid())
		return nullptr;

	const int iNow = I::GlobalVars->tickcount;
	if (m_bStartAreaCacheValid && (!m_pStartAreaCache || m_pMap->IsAreaValid(m_pStartAreaCache))
		&& (iNow == m_iStartAreaCacheTick
			|| (iNow > m_iStartAreaCacheTick && iNow - m_iStartAreaCacheTick <= TIME_TO_TICKS(0.2f)
				&& m_vStartAreaCacheOrigin.DistToSqr(vLocalOrigin) <= 16.f * 16.f)))
		return m_pStartAreaCache;

	const float flTakeoffSpeed = std::max(pLocal->GetAbsVelocity().Length2D(), TFGame::AIR_SPEED_CAP);
	const Vector vMins = pLocal->m_vecMins();
	const Vector vMaxs = pLocal->m_vecMaxs();
	CTraceFilterNavigation filter(pLocal);

	std::lock_guard lock(m_pMap->m_mutex);
	std::vector<CNavArea*> vCandidates;
	m_pMap->CollectAreasAround(vLocalOrigin, 325.f, vCandidates);
	if (bLocalValid && std::find(vCandidates.begin(), vCandidates.end(), m_pLocalArea) == vCandidates.end())
		vCandidates.push_back(m_pLocalArea);

	struct StartCandidate_t { float m_flScore; CNavArea* m_pArea; Vector m_vNearest; };
	std::vector<StartCandidate_t> vScored;
	vScored.reserve(vCandidates.size());
	for (auto* pCand : vCandidates)
	{
		if (!pCand || m_pMap->IsAreaBlocked(pCand, iNow))
			continue;

		const Vector vNearest = pCand->GetNearestPoint(Vector2D(vLocalOrigin.x, vLocalOrigin.y));
		const float flRise = vNearest.z - vLocalOrigin.z;
		if (flRise > TFGame::CROUCH_JUMP_REACH || flRise < -PLAYER_JUMP_HEIGHT)
			continue;

		const float flPlanar = vNearest.DistTo2D(vLocalOrigin);
		if (flRise > PLAYER_STEP_HEIGHT && !TFGame::CanJumpAcross(flPlanar, flRise, flTakeoffSpeed / TFGame::TAKEOFF_SPEED_SCALE))
			continue;

		const float flUp = std::max(flRise, 0.f);
		float flScore = flPlanar * flPlanar + flRise * flRise * 8.f + flUp * flUp * 4.f;
		if (pCand == m_pLocalArea) flScore *= 0.9f;
		vScored.push_back({ flScore, pCand, vNearest });
	}

	constexpr size_t nMaxTraced = 12;
	const size_t nTraced = std::min(vScored.size(), nMaxTraced);
	std::partial_sort(vScored.begin(), vScored.begin() + nTraced, vScored.end(),
		[](const StartCandidate_t& a, const StartCandidate_t& b) { return a.m_flScore < b.m_flScore; });

	CNavArea* pResult = m_pLocalArea;
	for (size_t i = 0; i < nTraced; ++i)
	{
		const Vector& vNearest = vScored[i].m_vNearest;
		const float flTopZ = std::max(vLocalOrigin.z, vNearest.z) + PLAYER_STEP_HEIGHT;
		const Vector vRaised = { vLocalOrigin.x, vLocalOrigin.y, flTopZ };
		const Vector vAbove = { vNearest.x, vNearest.y, flTopZ };

		CGameTrace trace{};
		SDK::TraceHull(vLocalOrigin + Vector(0.f, 0.f, 1.f), vRaised, vMins, vMaxs, MASK_PLAYERSOLID, &filter, &trace);
		if (trace.startsolid || trace.allsolid || trace.fraction < 1.f)
			continue;

		if (vNearest.DistTo2D(vLocalOrigin) > 1.f)
		{
			SDK::TraceHull(vRaised, vAbove, vMins, vMaxs, MASK_PLAYERSOLID, &filter, &trace);
			if (trace.startsolid || trace.allsolid
				|| (trace.fraction < 1.f && trace.endpos.DistTo2DSqr(vAbove) > HALF_PLAYER_WIDTH * HALF_PLAYER_WIDTH * 0.25f))
				continue;
		}

		pResult = vScored[i].m_pArea;
		break;
	}

	m_pStartAreaCache = pResult;
	m_vStartAreaCacheOrigin = vLocalOrigin;
	m_iStartAreaCacheTick = iNow;
	m_bStartAreaCacheValid = true;
	return pResult;
}

void CNavEngine::RecordStuckFailure()
{
	if (!m_pMap) return;

	std::lock_guard lock(m_pMap->m_mutex);
	auto IsValid = [&](CNavArea* pArea) { return pArea && m_pMap->IsAreaValid(pArea); };

	const bool bTransitionActive = !m_vCrumbs.empty() && IsValid(m_vCrumbs.front().m_pNavArea)
		&& m_vCrumbs.front().IsTransition();

	CNavArea* pFrom = nullptr;
	if (bTransitionActive)
		pFrom = m_vCrumbs.front().m_pNavArea;
	else if (IsValid(m_tLastCrumb.m_pNavArea))
		pFrom = m_tLastCrumb.m_pNavArea;
	else if (IsValid(m_pLocalArea))
		pFrom = m_pLocalArea;
	else if (!m_vCrumbs.empty() && IsValid(m_vCrumbs.front().m_pNavArea))
		pFrom = m_vCrumbs.front().m_pNavArea;
	if (!pFrom) return;

	size_t iScanStart = 0;
	if (!bTransitionActive && IsValid(m_pLocalArea) && m_pLocalArea != pFrom)
	{
		if (const auto it = std::ranges::find(m_vCrumbs, m_pLocalArea, &Crumb_t::m_pNavArea); it != m_vCrumbs.end())
		{
			pFrom = m_pLocalArea;
			iScanStart = static_cast<size_t>(std::distance(m_vCrumbs.begin(), it));
		}
	}

	CNavArea* pTo = nullptr;
	bool bNearTransition = true;
	for (size_t i = iScanStart; i < m_vCrumbs.size() && !pTo; ++i)
	{
		if (IsValid(m_vCrumbs[i].m_pNavArea) && m_vCrumbs[i].m_pNavArea != pFrom)
		{
			pTo = m_vCrumbs[i].m_pNavArea;
			if (!bTransitionActive)
			{
				auto pLocal = H::Entities.GetLocal();
				const bool bHasTransitionPos = i > 0 || IsValid(m_tLastCrumb.m_pNavArea);
				const Vector& vTransitionPos = i > 0 ? m_vCrumbs[i - 1].m_vPos : m_tLastCrumb.m_vPos;
				bNearTransition = !pLocal || !bHasTransitionPos
					|| pLocal->GetAbsOrigin().DistTo2DSqr(vTransitionPos) <= 128.f * 128.f;
			}
		}
	}
	if (!pTo && IsValid(m_tCurrentCrumb.m_pNavArea) && m_tCurrentCrumb.m_pNavArea != pFrom)
	{
		pTo = m_tCurrentCrumb.m_pNavArea;
		bNearTransition = true;
	}

	const int iNow = NavRuntime::CurrentTick();
	const int iExpireTime = std::max(Vars::Misc::Movement::NavEngine::StuckExpireTime.Value, 1);
	const int iBlacklistTime = std::max(Vars::Misc::Movement::NavEngine::StuckBlacklistTime.Value, 1);
	auto Strike = [&](CachedStucktime_t& tStuck)
		{
			if (tStuck.m_iExpireTick != 0 && tStuck.m_iExpireTick <= iNow)
				tStuck.m_iTimeStuck = 0;
			tStuck.m_iTimeStuck++;
			tStuck.m_iExpireTick = TICKCOUNT_TIMESTAMP(iExpireTime);
			return tStuck.m_iTimeStuck;
		};

	if (!pTo)
	{
		Strike(m_pMap->m_mConnectionStuckTime[AreaPair_t(pFrom, pFrom)]);
		EnsureLocalExit();
		return;
	}

	auto& tEdgeStuck = m_pMap->m_mConnectionStuckTime[AreaPair_t(pFrom, pTo)];
	const int iEdgeStrikes = Strike(tEdgeStuck);
	if (!bNearTransition)
	{
		EnsureLocalExit();
		return;
	}

	const int iEdgeBlacklist = iBlacklistTime * std::min(iEdgeStrikes, 5);
	tEdgeStuck.m_iExpireTick = TICKCOUNT_TIMESTAMP(iEdgeBlacklist + iExpireTime);
	MarkConnection(*m_pMap, pFrom, pTo, false, TICKCOUNT_TIMESTAMP(iEdgeBlacklist), true);

	auto& tAreaStuck = m_pMap->m_mAreaStuckTime[pTo];
	const int iAreaStrikes = Strike(tAreaStuck);
	const int iAreaBlacklist = iBlacklistTime * std::min(iAreaStrikes, 5);
	tAreaStuck.m_iExpireTick = TICKCOUNT_TIMESTAMP(iAreaBlacklist + iExpireTime);
	if (iAreaStrikes >= 2 && pTo != m_pLocalArea)
		MarkConnection(*m_pMap, pTo, pTo, false, TICKCOUNT_TIMESTAMP(iAreaBlacklist), true);
	EnsureLocalExit();
}

void CNavEngine::EnsureLocalExit()
{
	if (!m_pMap || !m_pMap->IsAreaValid(m_pLocalArea)) return;

	std::lock_guard lock(m_pMap->m_mutex);
	if (!m_pMap->HasUsableExit(m_pLocalArea, I::GlobalVars->tickcount))
		m_pMap->ShortenExitBlocks(m_pLocalArea, TICKCOUNT_TIMESTAMP(5.f));
}

bool CNavEngine::ShouldWaitForDoor(CTFPlayer* pLocal, const Vector& vCrumbTarget)
{
	Vector vOrigin = pLocal->GetAbsOrigin();
	Vector vDir = vCrumbTarget - vOrigin; vDir.z = 0.f;
	if (vDir.Normalize() < 1.f)
	{
		m_iDoorWaitStartTick = 0;
		m_iDoorWaitEntIndex = 0;
		return false;
	}

	CTraceFilterDoors tFilter;
	CGameTrace tTrace{};
	SDK::TraceHull(vOrigin, vOrigin + vDir * 64.f, pLocal->m_vecMins(), pLocal->m_vecMaxs(), MASK_PLAYERSOLID, &tFilter, &tTrace);
	if (!tTrace.DidHit())
	{
		m_iDoorWaitStartTick = 0;
		m_iDoorWaitEntIndex = 0;
		return false;
	}

	const int iNow = I::GlobalVars->tickcount;
	const int iDoorEntIndex = tTrace.m_pEnt ? tTrace.m_pEnt->entindex() : 0;
	const Vector vDoorOrigin = tTrace.m_pEnt ? tTrace.m_pEnt->GetAbsOrigin() : Vector();
	const Vector vDoorAngles = tTrace.m_pEnt ? tTrace.m_pEnt->GetAbsAngles() : Vector();
	if (iDoorEntIndex != m_iDoorWaitEntIndex || !m_iDoorWaitStartTick)
	{
		m_iDoorWaitStartTick = iNow;
		m_iDoorWaitEntIndex = iDoorEntIndex;
		m_vDoorWaitLastOrigin = vDoorOrigin;
		m_vDoorWaitLastAngles = vDoorAngles;
	}
	const bool bDoorMoving = vDoorOrigin.DistToSqr(m_vDoorWaitLastOrigin) > 0.01f || vDoorAngles.DistToSqr(m_vDoorWaitLastAngles) > 0.01f;
	m_vDoorWaitLastOrigin = vDoorOrigin;
	m_vDoorWaitLastAngles = vDoorAngles;
	if (tTrace.m_pEnt && bDoorMoving
		&& iNow - m_iDoorWaitStartTick < TIME_TO_TICKS(8.f))
		return true;
	if (iNow - m_iDoorWaitStartTick < TIME_TO_TICKS(4.f))
		return true;

	BlockDoor(tTrace.m_pEnt);
	return false;
}

void CNavEngine::BlockDoor(CBaseEntity* pDoor)
{
	if (!m_pMap || !pDoor)
		return;

	const int iIndex = pDoor->entindex();
	auto it = std::ranges::find(m_vBlockedDoors, iIndex, &BlockedDoor_t::m_iEntIndex);
	if (it == m_vBlockedDoors.end())
	{
		m_vBlockedDoors.emplace_back();
		it = m_vBlockedDoors.end() - 1;
		it->m_iEntIndex = iIndex;
	}
	if (it->m_bActive)
		return;

	const Vector vOrigin = pDoor->GetAbsOrigin();
	const Vector vMins = vOrigin + pDoor->m_vecMins() - Vector(12.f, 12.f, 0.f);
	const Vector vMaxs = vOrigin + pDoor->m_vecMaxs() + Vector(12.f, 12.f, 0.f);

	std::lock_guard lock(m_pMap->m_mutex);

	std::vector<CNavArea*> vCandidates;
	const Vector vCenter = (vMins + vMaxs) * 0.5f;
	m_pMap->m_navfile.QueryOverlapping(vCenter, (vMaxs - vMins).Length() * 0.5f + 64.f, vCandidates);

	it->m_vAreas.clear();
	const bool bFirstBlock = it->m_iStrikes == 0;
	it->m_iStrikes++;
	if (bFirstBlock)
	{
		// Keep the original closed doorway reference; a re-cut can trigger
		// while a sliding door is still finishing its closing animation.
		it->m_vClosedOrigin = vOrigin;
		it->m_vClosedAngles = pDoor->GetAbsAngles();
	}
	it->m_iExpireTick = TICKCOUNT_TIMESTAMP(30.f * std::min(it->m_iStrikes, 6));
	it->m_bActive = true;
	s_tDoorPoseCache[iIndex] = { vOrigin, pDoor->GetAbsAngles() };
	F::NavEngineV2.SetDoorBlocked(iIndex, true);

	for (auto pArea : vCandidates)
	{
		const float flMinX = std::min(pArea->m_vNwCorner.x, pArea->m_vSeCorner.x), flMaxX = std::max(pArea->m_vNwCorner.x, pArea->m_vSeCorner.x);
		const float flMinY = std::min(pArea->m_vNwCorner.y, pArea->m_vSeCorner.y), flMaxY = std::max(pArea->m_vNwCorner.y, pArea->m_vSeCorner.y);
		if (flMaxX < vMins.x || flMinX > vMaxs.x || flMaxY < vMins.y || flMinY > vMaxs.y
			|| pArea->m_flMaxZ < vMins.z || pArea->m_flMinZ > vMaxs.z)
			continue;

		it->m_vAreas.push_back(pArea);
		MarkConnection(*m_pMap, pArea, pArea, false, it->m_iExpireTick, true);
	}

	if (Vars::Debug::Logging.Value)
		SDK::Output("NavEngine", std::format("Blocked closed door #{} ({} areas)", iIndex, it->m_vAreas.size()).c_str(), { 255, 200, 50 }, OUTPUT_CONSOLE | OUTPUT_DEBUG);
}

void CNavEngine::ReleaseBlockedDoor(BlockedDoor_t& tDoor)
{
	F::NavEngineV2.SetDoorBlocked(tDoor.m_iEntIndex, false);
	tDoor.m_bActive = false;
	if (!m_pMap)
		return;

	std::lock_guard lock(m_pMap->m_mutex);
	for (auto pArea : tDoor.m_vAreas)
	{
		const auto it = m_pMap->m_mVischeckCache.find(AreaPair_t(pArea, pArea));
		if (it != m_pMap->m_mVischeckCache.end() && it->second.m_bStuckBlacklist && !it->second.m_bPassable)
			m_pMap->m_mVischeckCache.erase(it);
	}
	tDoor.m_vAreas.clear();
}

void CNavEngine::UpdateBlockedDoors()
{
	if (m_vBlockedDoors.empty() || !I::ClientEntityList)
	{
		s_bDoorWake = false;
		return;
	}
	// Game events (round/capture/payload/flag changes) wake the small set of
	// known door blockers immediately; otherwise only their cached pose is
	// compared at 4 Hz. A hull sweep runs only after that pose changes or on a
	// wake event, never continuously for a stationary door.
	const bool bWake = s_bDoorWake;
	s_bDoorWake = false;
	if (!bWake && !m_tDoorUpdateTimer.Run(0.25f))
		return;
	if (bWake)
		m_tDoorUpdateTimer.Update();

	CTFPlayer* pLocal = H::Entities.GetLocal();
	const int iNow = I::GlobalVars ? I::GlobalVars->tickcount : 0;
	for (auto it = m_vBlockedDoors.begin(); it != m_vBlockedDoors.end();)
	{
		auto& tDoor = *it;
		auto* pEntity = I::ClientEntityList->GetClientEntity(tDoor.m_iEntIndex);
		auto* pDoor = pEntity ? pEntity->As<CBaseEntity>() : nullptr;
		if (!pDoor || !IsDoorEntity(pDoor))
		{
			if (tDoor.m_bActive)
				ReleaseBlockedDoor(tDoor);
			s_tDoorPoseCache.erase(tDoor.m_iEntIndex);
			it = m_vBlockedDoors.erase(it);
			continue;
		}
		if (pDoor->IsDormant() || !pLocal)
		{
			++it;
			continue;
		}

		auto& tPose = s_tDoorPoseCache[tDoor.m_iEntIndex];
		const Vector vOrigin = pDoor->GetAbsOrigin();
		const Vector vAngles = pDoor->GetAbsAngles();
		const bool bPoseChanged = vOrigin.DistToSqr(tPose.m_vOrigin) > 0.01f
			|| vAngles.DistToSqr(tPose.m_vAngles) > 0.01f;
		if (!bWake && !bPoseChanged)
		{
			if (tDoor.m_bActive && iNow >= tDoor.m_iExpireTick)
				tDoor.m_iExpireTick = TICKCOUNT_TIMESTAMP(30.f * std::min(tDoor.m_iStrikes, 6));
			++it;
			continue;
		}
		tPose.m_vOrigin = vOrigin;
		tPose.m_vAngles = vAngles;

		const bool bPassable = DoorPassableByHull(pLocal, pDoor, tDoor);
		if (!bPassable && !tDoor.m_bActive)
			BlockDoor(pDoor);
		else if (bPassable && tDoor.m_bActive)
			ReleaseBlockedDoor(tDoor);
		else if (tDoor.m_bActive && iNow >= tDoor.m_iExpireTick)
		{
			// Keep the live cut fresh for long-lived blockers; expiry only gates
			// the legacy nav-area blacklist.
			tDoor.m_iExpireTick = TICKCOUNT_TIMESTAMP(30.f * std::min(tDoor.m_iStrikes, 6));
		}
		++it;
	}
}

void CNavEngine::ResetStuckProgress(const Vector& vLocalOrigin, const Vector& vCrumbTarget)
{
	m_vLastStuckSamplePos = vLocalOrigin;
	m_flLastDistToCrumb = (vCrumbTarget - vLocalOrigin).Length();
	m_pLastProgressArea = m_pLocalArea;
	m_iStuckJumps = 0;
	m_iDoorWaitStartTick = 0;
	m_tLastProgressTimer.Update();
}

void CNavEngine::CancelPath()
{
	ClearPathState();
	m_eCurrentPriority = PriorityListEnum::None;
	m_bIgnoreTraces = false;
	F::Hazards.SetIgnoreSentries(false);
	m_iNextRepathTick = 0;
	m_bRepathRequested = false;
	m_bRepathOnFail = false;
	m_uPendingRequestId = 0;
	m_vPendingDestination = {};
	s_tDestinationTicks.m_iPendingTick = 0;
	s_tDestinationTicks.m_iLastUpdateTick = 0;
	s_tDestinationTicks.m_iBeforePendingTick = 0;
	m_ePendingPriority = PriorityListEnum::None;
	m_bPendingRepathOnFail = false;
	m_bPendingIgnoreTraces = false;
	m_ePriorityBeforePending = PriorityListEnum::None;
	m_bHadActivePathBeforePending = false;
	m_bRecoveryRetryUsed = false;
	m_bBypassFailedDestination = false;
	ClearFailedDestination();
	m_bStartAreaCacheValid = false;
	if (m_pPathWorker) m_pPathWorker->CancelAll();
	F::NavEngineV2.CancelPathQueries();
}

void CNavEngine::UpdateRespawnRooms()
{
	if (!m_pMap) return;

	auto IsAreaInRespawnRoom = [](const TriggerData_t& tRoom, const CNavArea& tArea) -> bool
		{
			constexpr float flSampleSpacing = 32.0f;
			const float flWidth = std::fabs(tArea.m_vSeCorner.x - tArea.m_vNwCorner.x);
			const float flHeight = std::fabs(tArea.m_vSeCorner.y - tArea.m_vNwCorner.y);
			const int iXSamples = std::max(static_cast<int>(std::ceil(flWidth / flSampleSpacing)), 1);
			const int iYSamples = std::max(static_cast<int>(std::ceil(flHeight / flSampleSpacing)), 1);

			for (int iX = 0; iX <= iXSamples; ++iX)
			{
				const float flX = std::lerp(tArea.m_vNwCorner.x, tArea.m_vSeCorner.x, static_cast<float>(iX) / iXSamples);
				for (int iY = 0; iY <= iYSamples; ++iY)
				{
					const float flY = std::lerp(tArea.m_vNwCorner.y, tArea.m_vSeCorner.y, static_cast<float>(iY) / iYSamples);
					if (tRoom.PointIsWithin({ flX, flY, tArea.GetZ(flX, flY) + 18.0f }))
						return true;
				}
			}

			return false;
		};

	std::lock_guard lock(m_pMap->m_mutex);
	m_vRespawnRoomExitAreas.clear();
	for (auto& tArea : m_pMap->m_navfile.m_vAreas)
		tArea.m_iTFAttributeFlags &= ~TF_NAV_SPAWN_ROOM_EXIT;

	std::unordered_set<CNavArea*> setSpawnAreas;
	for (const auto& tRoom : m_vRespawnRooms)
	{
		if (!tRoom.tData.m_pModel) continue;

		for (auto& tArea : m_pMap->m_navfile.m_vAreas)
		{
			if (IsAreaInRespawnRoom(tRoom.tData, tArea))
			{
				setSpawnAreas.insert(&tArea);
				const uint32_t uFlags = tRoom.m_iTeam == 0
					? TF_NAV_SPAWN_ROOM_ANY
					: (tRoom.m_iTeam == TF_TEAM_BLUE ? TF_NAV_SPAWN_ROOM_BLUE : TF_NAV_SPAWN_ROOM_RED);
				tArea.m_iTFAttributeFlags |= uFlags;
			}
		}
	}

	for (auto& tArea : m_pMap->m_navfile.m_vAreas)
		if (tArea.m_iTFAttributeFlags & TF_NAV_SPAWN_ROOM_ANY)
			setSpawnAreas.insert(&tArea);

	BridgeSpawnIslands(H::Entities.GetLocal());

	std::unordered_set<CNavArea*> setExitAreas;
	for (auto pArea : setSpawnAreas)
		for (auto& tConn : pArea->m_vConnections)
			if (tConn.m_pArea
				&& !(tConn.m_pArea->m_iTFAttributeFlags & TF_NAV_SPAWN_ROOM_ANY))
			{
				tConn.m_pArea->m_iTFAttributeFlags |= TF_NAV_SPAWN_ROOM_EXIT;
				if (setExitAreas.insert(tConn.m_pArea).second)
					m_vRespawnRoomExitAreas.push_back(tConn.m_pArea);
			}

	m_pMap->m_mVischeckCache.clear();
	m_pMap->m_mConnectionStuckTime.clear();
	m_pMap->m_mAreaStuckTime.clear();
	m_bUpdatedRespawnRooms = true;
}

void CNavEngine::BridgeSpawnIslands(CTFPlayer* pLocal)
{
	auto& vAreas = m_pMap->m_navfile.m_vAreas;
	const size_t nAreas = vAreas.size();
	if (!pLocal || !nAreas)
		return;

	constexpr float flMaxGap = 160.f;
	constexpr int iMaxPasses = 3;
	const CNavArea* pFirst = vAreas.data();
	auto IndexOf = [&](const CNavArea* pArea) { return static_cast<size_t>(pArea - pFirst); };

	auto Connect = [](CNavArea* pFrom, CNavArea* pTo)
		{
			if (std::ranges::any_of(pFrom->m_vConnections, [&](const NavConnect_t& tConn) { return tConn.m_pArea == pTo; }))
				return;

			NavConnect_t tConn{};
			tConn.m_uId = pTo->m_uId;
			tConn.m_pArea = pTo;
			const Vector vDelta = pTo->m_vCenter - pFrom->m_vCenter;
			tConn.m_iDir = static_cast<unsigned char>(std::fabs(vDelta.x) > std::fabs(vDelta.y) ? (vDelta.x > 0.f ? 1 : 3) : (vDelta.y > 0.f ? 2 : 0));
			pFrom->m_vConnections.push_back(tConn);
		};

	CTraceFilterNavigation tFloorFilter(pLocal);
	auto HasFloor = [&](const Vector& vFrom, const Vector& vTo)
		{
			const int iSamples = std::max(static_cast<int>(std::ceil((vTo - vFrom).Length2D() / 16.f)), 1);
			for (int iSample = 0; iSample <= iSamples; ++iSample)
			{
				const Vector vPoint = vFrom + (vTo - vFrom) * (static_cast<float>(iSample) / iSamples);
				CGameTrace tTrace{};
				SDK::Trace(vPoint + Vector(0.f, 0.f, PLAYER_STEP_HEIGHT), vPoint - Vector(0.f, 0.f, PLAYER_STEP_HEIGHT * 2.f),
					MASK_PLAYERSOLID, &tFloorFilter, &tTrace);
				if (tTrace.startsolid || tTrace.fraction >= 1.f || tTrace.endpos.z < vPoint.z - PLAYER_STEP_HEIGHT)
					return false;
			}
			return true;
		};

	int iBridges = 0;
	for (int iPass = 0; iPass < iMaxPasses; ++iPass)
	{
		std::vector<size_t> vParent(nAreas);
		std::iota(vParent.begin(), vParent.end(), size_t{ 0 });
		auto Find = [&](size_t i)
			{
				while (vParent[i] != i)
					i = vParent[i] = vParent[vParent[i]];
				return i;
			};

		for (size_t i = 0; i < nAreas; ++i)
			for (const auto& tConn : vAreas[i].m_vConnections)
				if (tConn.m_pArea && tConn.m_pArea >= pFirst && tConn.m_pArea < pFirst + nAreas)
					vParent[Find(i)] = Find(IndexOf(tConn.m_pArea));

		std::vector<size_t> vSize(nAreas, 0);
		std::vector<char> vSpawn(nAreas, 0);
		for (size_t i = 0; i < nAreas; ++i)
		{
			const size_t uRoot = Find(i);
			vSize[uRoot]++;
			if (vAreas[i].m_iTFAttributeFlags & TF_NAV_SPAWN_ROOM_ANY)
				vSpawn[uRoot] = 1;
		}

		struct Bridge_t { CNavArea* m_pFrom = nullptr; CNavArea* m_pTo = nullptr; float m_flScore = FLT_MAX; Vector m_vFrom = {}; Vector m_vTo = {}; };
		std::unordered_map<size_t, std::unordered_map<size_t, Bridge_t>> mBridges;

		std::vector<CNavArea*> vNear;
		for (size_t i = 0; i < nAreas; ++i)
		{
			CNavArea* pArea = &vAreas[i];
			const size_t uRoot = Find(i);
			if (!vSpawn[uRoot])
				continue;

			const float flHalfDiag = (pArea->m_vSeCorner - pArea->m_vNwCorner).Length2D() * 0.5f;
			m_pMap->m_navfile.QueryOverlapping(pArea->m_vCenter, flHalfDiag + flMaxGap + 64.f, vNear);
			for (auto pOther : vNear)
			{
				const size_t uOtherRoot = Find(IndexOf(pOther));
				if (uOtherRoot == uRoot || vSize[uOtherRoot] <= vSize[uRoot])
					continue;

				Vector vFrom = pArea->GetNearestPoint(Vector2D(pOther->m_vCenter.x, pOther->m_vCenter.y));
				const Vector vTo = pOther->GetNearestPoint(Vector2D(vFrom.x, vFrom.y));
				vFrom = pArea->GetNearestPoint(Vector2D(vTo.x, vTo.y));

				const float flGap = (vFrom - vTo).Length2D();
				const float flDeltaZ = std::fabs(vFrom.z - vTo.z);
				if (flGap > flMaxGap || flDeltaZ > PLAYER_JUMP_HEIGHT)
					continue;

				const float flScore = flGap + flDeltaZ * 2.f;
				auto& tBest = mBridges[uRoot][uOtherRoot];
				if (flScore >= tBest.m_flScore || !IsPlayerPassableNavigation(pLocal, vFrom, vTo))
					continue;

				tBest = { pArea, pOther, flScore, vFrom, vTo };
			}
		}

		int iPassBridges = 0;
		for (auto& [uRoot, mTargets] : mBridges)
		{
			std::vector<Bridge_t> vBest;
			for (auto& [uTarget, tBridge] : mTargets)
				if (tBridge.m_pFrom)
					vBest.push_back(tBridge);
			std::ranges::sort(vBest, {}, &Bridge_t::m_flScore);

			for (size_t i = 0; i < vBest.size() && i < 2; ++i)
			{
				Connect(vBest[i].m_pFrom, vBest[i].m_pTo);
				Connect(vBest[i].m_pTo, vBest[i].m_pFrom);
				if (HasFloor(vBest[i].m_vFrom, vBest[i].m_vTo))
				{
					m_pMap->m_setWalkableBridges.emplace(vBest[i].m_pFrom, vBest[i].m_pTo);
					m_pMap->m_setWalkableBridges.emplace(vBest[i].m_pTo, vBest[i].m_pFrom);
				}
				iPassBridges++;
			}
		}

		iBridges += iPassBridges;
		if (!iPassBridges)
			break;
	}

	if (iBridges && Vars::Debug::Logging.Value)
		SDK::Output("NavEngine", std::format("Bridged {} isolated spawn connections", iBridges).c_str(), { 50, 255, 50 }, OUTPUT_CONSOLE | OUTPUT_DEBUG);
}

void CNavEngine::RecoverOffMesh(CTFPlayer* pLocal, CNavArea* pArea, const Vector& vLocalOrigin)
{
	if (!m_pMap) return;
	if (!m_tOffMeshRecoverTimer.Run(0.25f)) return;

	std::vector<CNavArea*> vCandidates;
	m_pMap->CollectAreasAround(vLocalOrigin, 325.0f, vCandidates);
	if (pArea && std::find(vCandidates.begin(), vCandidates.end(), pArea) == vCandidates.end())
		vCandidates.push_back(pArea);

	CNavArea* pRecovery = nullptr;
	Vector vTarget = {};
	float flBest = FLT_MAX;
	CTraceFilterNavigation filter(pLocal);

	for (auto* pCand : vCandidates)
	{
		if (!pCand) continue;
		Vector vCandTarget = pCand->GetNearestPoint(Vector2D(vLocalOrigin.x, vLocalOrigin.y));
		const float flOutside = pCand->GetVerticalOutside(vLocalOrigin);
		const float flSurfaceDelta = std::fabs(vCandTarget.z - vLocalOrigin.z);
		if (flOutside > PLAYER_CROUCHED_JUMP_HEIGHT && flSurfaceDelta > PLAYER_HEIGHT + 24.0f)
			continue;

		CGameTrace trace;
		SDK::Trace(vLocalOrigin, vCandTarget, MASK_PLAYERSOLID, &filter, &trace);
		Vector vResolved = trace.fraction >= 1.0f ? vCandTarget : trace.endpos;
		if (trace.fraction <= 0.05f || vResolved.DistToSqr(vLocalOrigin) < 16.0f * 16.0f)
			continue;

		Vector vPlanar = vCandTarget - vLocalOrigin; vPlanar.z = 0.0f;
		float flScore = vPlanar.LengthSqr() + flSurfaceDelta * flSurfaceDelta * 8.0f + flOutside * flOutside * 12.0f;
		if (pCand == pArea) flScore *= 0.9f;

		if (flScore < flBest) { flBest = flScore; pRecovery = pCand; vTarget = vResolved; }
	}

	if (pRecovery)
	{
		m_vOffMeshTarget = vTarget;
		std::vector<CachedPathCrumb_t> vRecoveryCrumbs;
		if (!pArea)
		{
			CachedPathCrumb_t tStart{};
			tStart.m_pNavArea = pRecovery;
			tStart.m_vPos = vLocalOrigin;
			vRecoveryCrumbs.push_back(tStart);

			CachedPathCrumb_t tEnd{};
			tEnd.m_pNavArea = pRecovery;
			tEnd.m_vPos = vTarget;
			vRecoveryCrumbs.push_back(tEnd);
		}
		else
		{
			const SolveContext tContext = CMap::BuildSolveContext();
			std::lock_guard lock(m_pMap->m_mutex);
			m_pMap->SolveCrumbs(vLocalOrigin, pArea, vTarget, pRecovery, tContext, vRecoveryCrumbs, nullptr);
		}
		if (vRecoveryCrumbs.empty())
			return;

		m_vCrumbs.clear();
		m_uDestinationAnchorHandle = m_uAnchoredWaypointCount = 0;
		for (const auto& tCached : vRecoveryCrumbs)
			m_vCrumbs.push_back(ToCrumb(tCached));
		m_vLastDestination = vTarget;
		s_tDestinationTicks.m_iLastUpdateTick = NavRuntime::CurrentTick();
		m_eCurrentPriority = PriorityListEnum::Patrol;
		m_tOffMeshTimer.Update();
	}
}

void CNavEngine::Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	m_bUnstucking = false;
	if (Vars::Misc::Movement::NavEngineV2::Enabled.Value && Vars::Misc::Movement::NavEngine::Enabled.Value)
		Vars::Misc::Movement::NavEngine::Enabled.Value = false;
	const bool v2 = Vars::Misc::Movement::NavEngineV2::Enabled.Value;
	static bool wasV2 = false;
	if (wasV2 != v2)
	{
		CancelPath();
		wasV2 = v2;
	}
	if (!Vars::Misc::Movement::NavEngine::Enabled.Value && !v2)
	{
		m_bWasEnabled = false;
		if (IsPathing())
			CancelPath();
		return;
	}
	if (I::EngineClient->IsInGame()) EnsureMapLoaded();

	auto IsExternalPriority = [](PriorityListEnum::PriorityListEnum ePriority)
		{
			return ePriority == PriorityListEnum::Followbot
				|| ePriority == PriorityListEnum::BuyBot
				|| ePriority == PriorityListEnum::Forced;
		};
	const bool bNavBotEnabled = Vars::Misc::Movement::NavBot::Enabled.Value;
	// NavEngine only prepares map/path data while no navigation consumer owns
	// the path. A stale NavBot path must not keep driving the player after
	// NavBot is disabled (Followbot/BuyBot/nav-command paths stay alive).
	if (!bNavBotEnabled && !IsExternalPriority(m_eCurrentPriority)
		&& (IsPathing() || m_eCurrentPriority != PriorityListEnum::None || !m_vOffMeshTarget.IsZero()))
	{
		CancelPath();
		m_vLastLookTarget = {};
		F::BotUtils.InvalidateLLAP();
	}
	NavPolicy::Update();
	if (const uint32_t uEpoch = NavPolicy::GetEpoch(); uEpoch != m_uPolicyEpoch)
	{
		m_uPolicyEpoch = uEpoch;
		if (m_pMap) m_pMap->ClearDynamicBlocks();
		// Door blockers are physical facts, not round policy: keep tracking them
		// across setup/round/capture transitions so an opening or closing door
		// updates its cut immediately instead of waiting for another stuck cycle.
		ClearFailedDestination();
		ClearStuckDestination();
		if (IsPathing())
			CancelPath();
	}
	if (!pLocal)
	{
		CancelPath();
		return;
	}
	const uint64_t uRouteSeed = CMap::GetRouteSeed(pLocal);
	if (uRouteSeed != m_uRouteSeed)
	{
		m_uRouteSeed = uRouteSeed;
		ResetFollowVariation();
	}

	if (!Vars::Misc::Movement::NavEngine::Enabled.Value && !v2) m_bWasEnabled = false;
	else if (I::EngineClient->IsInGame() && !m_bWasEnabled)
	{
		m_bWasEnabled = true;
		Reset(true);
	}

	if (!m_bUpdatedRespawnRooms) UpdateRespawnRooms();

	UpdateBlockedDoors();
	PollPathWorker(pLocal);

	if (!pLocal->IsAlive() || F::FollowBot.m_bActive)
	{
		CancelPath();
		return;
	}

	if (NavRuntime::IsMovementLocked(pLocal))
	{
		CancelPath();
		return;
	}

	if (v2 && !m_vCrumbs.empty() && s_v2RouteRevision != F::NavEngineV2.Revision() && pLocal->OnSolid())
	{
		// Only invalidate the active route when a door/cut/hard-hazard actually
		// affects the remaining corridor; ignore unrelated map-wide revision bumps.
		static thread_local std::vector<NavV2Waypoint_t> vRemaining;
		vRemaining.clear();
		vRemaining.reserve(m_vCrumbs.size());
		for (const auto& c : m_vCrumbs)
		{
			NavV2Waypoint_t wp{};
			wp.pos = c.m_vPos;
			wp.landing = c.m_vLanding;
			wp.action = uint8_t(c.m_iLinkType);
			wp.crouch = c.m_bRequiresCrouch;
			wp.m_uPosHandle = c.m_uPosHandle;
			wp.m_uLandingHandle = c.m_uLandingHandle;
			vRemaining.push_back(wp);
		}
		if (F::NavEngineV2.ValidateCorridor(pLocal->GetAbsOrigin(), vRemaining))
			s_v2RouteRevision = F::NavEngineV2.Revision();
		else
		{
			ClearPathState(true);
			m_bRepathRequested = true;
			m_iNextRepathTick = 0;
		}
	}
	if (v2 && !RefreshV2MovingCrumbs(pLocal))
		return;
	if (m_bRepathRequested && I::GlobalVars->tickcount >= m_iNextRepathTick)
	{
		if (v2 && !ResolveActiveDestinationAnchor())
			return;
		m_bRepathRequested = false;
		const Vector destination = m_vLastDestination;
		if (!NavTo(destination, m_eCurrentPriority, m_bRepathOnFail, m_bIgnoreTraces))
		{
			m_bRepathRequested = m_sLastFailureReason == "Path worker unavailable" || m_sLastFailureReason == "Not ready"
				|| m_sLastFailureReason == "Warping/Doubletapping";
			if (m_bRepathRequested)
				m_iNextRepathTick = TICKCOUNT_TIMESTAMP(0.25f);
			else if (m_uDestinationAnchorHandle)
				CancelPath();
		}
	}

	const bool bShouldCancelPath = (m_eCurrentPriority == PriorityListEnum::Engineer
		&& !F::NavBotEngineer.IsEngieMode(pLocal))
		|| (m_eCurrentPriority == PriorityListEnum::Capture
		&& !NavJobUtils::HasPreference(Vars::Misc::Movement::NavBot::PreferencesEnum::CaptureObjectives))
		|| (m_eCurrentPriority == PriorityListEnum::EscapeSpawn
		&& !Vars::Misc::Movement::NavBot::EscapeSpawn.Value);
	if (bShouldCancelPath)
	{
		CancelPath();
		return;
	}

	if (!pCmd
		|| (pCmd->buttons & (IN_FORWARD | IN_BACK | IN_MOVERIGHT | IN_MOVELEFT) && !F::Misc.m_bAntiAFK)
		|| !IsReady())
	{
		if (pCmd && (pCmd->buttons & (IN_FORWARD | IN_BACK | IN_MOVERIGHT | IN_MOVELEFT))
			&& !F::Misc.m_bAntiAFK && IsPathing())
			CancelPath(); // drop the pre-override route so releasing input repaths from the new position immediately
		return;
	}

	// Only an active consumer (Navbot, Followbot or a nav command) may steer
	// the player or change view angles. NavEngine alone must never call WalkTo
	// or DoLookAtPath until something actually asks it to navigate.
	if (!bNavBotEnabled && !IsExternalPriority(m_eCurrentPriority))
	{
		if (IsPathing() || m_eCurrentPriority != PriorityListEnum::None || !m_vOffMeshTarget.IsZero())
			CancelPath();
		m_vLastLookTarget = {};
		F::BotUtils.InvalidateLLAP();
		return;
	}

	const Vector vLocalOrigin = pLocal->GetAbsOrigin();
	CNavArea* pArea = GetLocalNavArea(vLocalOrigin);
	const float flAreaSurface = pArea ? pArea->GetNearestPoint(Vector2D(vLocalOrigin.x, vLocalOrigin.y)).z : 0.f;
	const bool bOnLegacyMesh = pArea
		&& pArea->IsOverlapping(vLocalOrigin)
		&& flAreaSurface <= vLocalOrigin.z + PLAYER_STEP_HEIGHT
		&& (!pLocal->OnSolid() || flAreaSurface >= vLocalOrigin.z - PLAYER_STEP_HEIGHT * 2.f);
	const bool bOnNavMesh = (v2 && F::NavEngineV2.IsReady())
		? F::NavEngineV2.HasNavmeshNear(vLocalOrigin)
		: bOnLegacyMesh;

	if (bOnNavMesh || IsPathing())
		m_tOffMeshTimer.Update();
	else
		RecoverOffMesh(pLocal, pArea, vLocalOrigin);

	if (!v2 && Vars::Misc::Movement::NavEngine::VischeckEnabled.Value && !F::Ticks.m_bWarp && !F::Ticks.m_bDoubletap)
		VischeckPath();

	if (!v2) KeepCrumbsOffWalls(pLocal, m_vCrumbs, 2);
	FollowCrumbs(pLocal, pWeapon, pCmd);
	// CheckBlacklist uses legacy nav-area metadata; V2 crumbs carry it when a .nav
	// is loaded, so keep runtime hazard/stuck abandonment active for V2 there too.
	if (!v2 || m_pMap)
		CheckBlacklist(pLocal);
}

void CNavEngine::SampleFallSpeed(float flVerticalVelocity)
{
	m_flRecentFallSpeeds[m_iRecentFallSpeedIndex] = flVerticalVelocity;
	m_iRecentFallSpeedIndex = (m_iRecentFallSpeedIndex + 1) % m_flRecentFallSpeeds.size();
	m_nRecentFallSpeedCount = std::min(m_nRecentFallSpeedCount + 1, m_flRecentFallSpeeds.size());
}

bool CNavEngine::RecentlyAtRest() const
{
	if (m_nRecentFallSpeedCount == 0) return false;
	for (size_t i = 0; i < m_nRecentFallSpeedCount; ++i)
		if (m_flRecentFallSpeeds[i] > 0.01f || m_flRecentFallSpeeds[i] < -0.01f)
			return false;
	return true;
}

StuckPhase CNavEngine::TickStuckSample(const Vector& vLocalOrigin, const Vector& vCrumbTarget)
{
	auto pLocal = H::Entities.GetLocal();
	if (!pLocal)
		return StuckPhase::Idle;

	if (pLocal->m_flMaxspeed() <= 1.f)
	{
		m_vLastStuckSamplePos = vLocalOrigin;
		m_flLastDistToCrumb = (vCrumbTarget - vLocalOrigin).Length();
		m_iStuckJumps = 0;
		m_tStuckSampleTimer.Update();
		m_tLastProgressTimer.Update();
		return StuckPhase::Idle;
	}

	if (!pLocal->OnSolid())
	{
		m_vLastStuckSamplePos = vLocalOrigin;
		m_flLastDistToCrumb = std::min(m_flLastDistToCrumb, (vCrumbTarget - vLocalOrigin).Length());
		m_tLastProgressTimer.Update();
		return StuckPhase::Idle;
	}

	const float flSampleTime = std::clamp(Vars::Misc::Movement::NavEngine::StuckTime.Value, 0.1f, 0.9f);
	if (m_tStuckSampleTimer.Check(flSampleTime))
	{
		m_tStuckSampleTimer.Update();

		const float flDistToCrumb = (vCrumbTarget - vLocalOrigin).Length();
		const float flSpeed = pLocal->GetAbsVelocity().Length2D();
		bool bAreaAdvanced = false;
		if (m_pLocalArea && m_pLastProgressArea && m_pLocalArea != m_pLastProgressArea)
		{
			const size_t nScan = std::min<size_t>(m_vCrumbs.size(), 8);
			const auto itBegin = m_vCrumbs.begin();
			const auto itEnd = itBegin + nScan;
			const auto itLocal = std::find_if(itBegin, itEnd, [&](const Crumb_t& tCrumb) { return tCrumb.m_pNavArea == m_pLocalArea; });
			const auto itLast = std::find_if(itBegin, itEnd, [&](const Crumb_t& tCrumb) { return tCrumb.m_pNavArea == m_pLastProgressArea; });
			bAreaAdvanced = itLocal != itEnd && (itLast == itEnd || itLocal > itLast);
		}
		const bool bFirstSample = m_flLastDistToCrumb == FLT_MAX || m_vLastStuckSamplePos.IsZero();
		const bool bCloser = flDistToCrumb < m_flLastDistToCrumb - std::max(12.f, flSpeed * flSampleTime * 0.35f);
		const bool bProgress = bFirstSample || bAreaAdvanced || bCloser;

		m_vLastStuckSamplePos = vLocalOrigin;
		if (bFirstSample || bCloser || bAreaAdvanced)
			m_flLastDistToCrumb = flDistToCrumb;

		if (bProgress)
		{
			m_iStuckJumps = 0;
			m_pLastProgressArea = m_pLocalArea;
			m_tLastProgressTimer.Update();
			return StuckPhase::Idle;
		}
	}

	const float flDetectTime = std::max(Vars::Misc::Movement::NavEngine::StuckDetectTime.Value, flSampleTime);
	if (m_iStuckJumps > 0)
		return m_tLastProgressTimer.Check(std::max(flDetectTime * 0.5f, 0.2f)) ? StuckPhase::Fail : StuckPhase::Idle;
	if (!m_tLastProgressTimer.Check(flDetectTime)) return StuckPhase::Idle;
	if (!m_tLastProgressTimer.Check(flDetectTime + 0.25f)) return StuckPhase::Jump;
	return StuckPhase::Fail;
}

void CNavEngine::DoLookAtPath(CTFPlayer* pLocal, CUserCmd* pCmd, const Vector& vMoveTarget, bool bHaveTarget)
{
	if (G::Attacking == 1)
	{
		m_vLastLookTarget = {};
		return;
	}
	if (F::BotUtils.IsLegitAimActive())
	{
		m_vLastLookTarget = {};
		return;
	}

	const auto eLook = Vars::Misc::Movement::NavEngine::LookAtPath.Value;
	const bool bSilent = eLook == Vars::Misc::Movement::NavEngine::LookAtPathEnum::Silent
		|| eLook == Vars::Misc::Movement::NavEngine::LookAtPathEnum::LegitSilent;
	const bool bLegit = eLook == Vars::Misc::Movement::NavEngine::LookAtPathEnum::Legit
		|| eLook == Vars::Misc::Movement::NavEngine::LookAtPathEnum::LegitSilent;

	if (eLook == Vars::Misc::Movement::NavEngine::LookAtPathEnum::Off
		|| (bSilent && G::AntiAim))
	{
		m_vLastLookTarget = {};
		F::BotUtils.InvalidateLLAP();
		return;
	}

	if (!bHaveTarget)
	{
		// No path target means no view steering. Leaving the look state empty
		// also stops Legit-mode idle scanning from rotating the camera when
		// there is no active path.
		m_vLastLookTarget = {};
		F::BotUtils.InvalidateLLAP();
		return;
	}

	Vector vLookTarget = vMoveTarget;
	Vector vPathDirection = vMoveTarget - pLocal->GetAbsOrigin();
	vPathDirection.z = 0.f;
	const bool bHasPathDirection = vPathDirection.Length2D() > 24.f;
	if (bHasPathDirection)
		vPathDirection.Normalize();
	if (!m_vLastLookTarget.IsZero())
	{
		Vector vLastDirection = m_vLastLookTarget - pLocal->GetAbsOrigin();
		vLastDirection.z = 0.f;
		const bool bHasLastDirection = vLastDirection.Length2D() > 24.f;
		if (bHasLastDirection)
			vLastDirection.Normalize();
		const bool bLastForward = !bHasPathDirection || !bHasLastDirection || vPathDirection.Dot(vLastDirection) >= 0.2f;
		if (bLastForward)
		{
			const float flBlend = std::clamp(I::GlobalVars->interval_per_tick * 15.f, 0.f, 1.f);
			vLookTarget = m_vLastLookTarget.Lerp(vLookTarget, flBlend);

			Vector vBlendedDirection = vLookTarget - pLocal->GetAbsOrigin();
			vBlendedDirection.z = 0.f;
			if (bHasPathDirection && vBlendedDirection.Length2D() > 24.f && vPathDirection.Dot(vBlendedDirection.Normalized()) < 0.2f)
				vLookTarget = vMoveTarget;
		}
		else
			m_vLastLookTarget = {};
	}
	m_vLastLookTarget = vLookTarget;

	if (bLegit)
	{
		F::BotUtils.LookLegit(pLocal, pCmd, vLookTarget, bSilent);
	}
	else
	{
		F::BotUtils.InvalidateLLAP();
		const Vec3 vEye = pLocal->GetEyePosition();
		F::BotUtils.LookAtPath(pCmd, Vec2(vLookTarget.x, vLookTarget.y), vEye, bSilent);
	}
}

void CNavEngine::ClearStuckDestination()
{
	m_vStuckDestination = {};
	m_iStuckDestinationCount = 0;
	m_iStuckDestinationExpireTick = 0;
}

void CNavEngine::ClearFailedDestination()
{
	m_vFailedDestination = {};
	m_iFailedDestinationTick = 0;
	m_iNoSolutionCount = 0;
}

void CNavEngine::ResetFollowVariation()
{
	m_pVariationArea = nullptr;
	m_vVariationBase = {};
	m_vVariationDir = {};
	m_vVariationTarget = {};
	m_flVariationApplied = -1.f;
	m_iVariationRetryTick = 0;
	m_bVariationTargetValid = false;
}

void CNavEngine::ApplyFollowVariation(CTFPlayer* pLocal, const Crumb_t& tCrumb, const Crumb_t* pNext, const Vector& vLocalOrigin, Vector& vMoveTarget)
{
	const float flVariation = Vars::Misc::Movement::NavBot::Enabled.Value
		? std::clamp(Vars::Misc::Movement::NavBot::MovementVariation.Value / 100.f, 0.f, 1.f)
		: 0.f;
	if (!pLocal || !tCrumb.m_pNavArea || !m_pMap || flVariation <= 0.f)
		return;

	Vector vDirection = tCrumb.m_vApproachDir;
	vDirection.z = 0.f;
	if (vDirection.Normalize() <= 0.01f)
		return;

	const int iNow = I::GlobalVars->tickcount;
	const bool bSameKey = m_pVariationArea == tCrumb.m_pNavArea
		&& m_vVariationBase.DistToSqr(tCrumb.m_vPos) < 1.f
		&& std::fabs(m_flVariationApplied - flVariation) < 0.001f
		&& m_vVariationDir.Dot(vDirection) >= 0.995f;
	if (bSameKey && m_bVariationTargetValid)
	{
		vMoveTarget = m_vVariationTarget;
		return;
	}
	if (bSameKey && iNow < m_iVariationRetryTick)
		return;

	m_pVariationArea = tCrumb.m_pNavArea;
	m_vVariationBase = tCrumb.m_vPos;
	m_vVariationDir = vDirection;
	m_flVariationApplied = flVariation;
	m_bVariationTargetValid = false;

	const uint32_t uArea = tCrumb.m_pNavArea->m_uId
		? tCrumb.m_pNavArea->m_uId
		: static_cast<uint32_t>(m_pMap->GetAreaIndex(tCrumb.m_pNavArea));
	const uint32_t uHash = GetSeededValue(m_uRouteSeed, uArea);
	float flLateral = static_cast<float>(uHash & 0xffffu) / 32767.5f - 1.f;
	flLateral *= 12.f * flVariation;

	const Vector vSide = { -vDirection.y, vDirection.x, 0.f };
	const Vector vTarget = GetSafePointOnArea(tCrumb.m_pNavArea, tCrumb.m_vPos + vSide * flLateral);

	bool bNeedsCrouch = false;
	const bool bIncomingClear = vTarget.DistTo2DSqr(tCrumb.m_vPos) >= 1.f
		&& IsPlayerPassableNavigation(pLocal, vLocalOrigin, vTarget, MASK_PLAYERSOLID, &bNeedsCrouch)
		&& !bNeedsCrouch;
	bool bOutgoingClear = true;
	if (pNext)
	{
		bNeedsCrouch = false;
		bOutgoingClear = IsPlayerPassableNavigation(pLocal, vTarget, pNext->m_vPos, MASK_PLAYERSOLID, &bNeedsCrouch)
			&& !bNeedsCrouch;
	}
	if (!bIncomingClear || !bOutgoingClear)
	{
		m_iVariationRetryTick = iNow + TIME_TO_TICKS(0.25f);
		return;
	}

	m_iVariationRetryTick = 0;
	m_vVariationTarget = vTarget;
	m_bVariationTargetValid = true;
	vMoveTarget = vTarget;
}

void CNavEngine::PressJump(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	if (G::LastUserCmd && F::Misc.CanGroundJump(pLocal))
		pCmd->buttons |= IN_JUMP;
}

void CNavEngine::UpdateLandingCrouch(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	if (m_iNavJumpTick && !pLocal->OnSolid())
	{
		pCmd->buttons |= IN_DUCK;
		m_bHoldingCrouch = true;
		return;
	}

	m_iNavJumpTick = 0;
	if (m_bHoldingCrouch)
	{
		pCmd->buttons &= ~IN_DUCK;
		m_bHoldingCrouch = false;
	}
}

void CNavEngine::FollowWithoutCrumbs(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	UpdateLandingCrouch(pLocal, pCmd);

	if (m_uPendingRequestId != 0 || m_bRepathRequested)
	{
		DoLookAtPath(pLocal, pCmd, {}, false);
		return;
	}

	if (!m_tOffMeshTimer.Check(6.0f) || m_vOffMeshTarget.IsZero())
	{
		ClearPathState();
		m_bRepathOnFail = false;
		m_eCurrentPriority = PriorityListEnum::None;
		DoLookAtPath(pLocal, pCmd, {}, false);
		return;
	}

	m_eCurrentPriority = PriorityListEnum::Patrol;
	if (!IsPayloadEscortPaceState(pLocal, pLocal->GetAbsOrigin())
		&& pLocal->OnSolid()
		&& NavRuntime::CanIssueNavJump(pWeapon, pCmd))
	{
		pCmd->buttons &= ~IN_DUCK;
		PressJump(pLocal, pCmd);
		m_iNavJumpTick = I::GlobalVars->tickcount;
		m_bUnstucking = true;
	}
	WalkToAccurate(pCmd, pLocal, pLocal->GetAbsOrigin(), m_vOffMeshTarget);
}

void CNavEngine::FollowCrumbs(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	m_bUnstucking = false;

	if (m_vCrumbs.empty())
	{
		FollowWithoutCrumbs(pLocal, pWeapon, pCmd);
		return;
	}

	const Vector vLocalOrigin = pLocal->GetAbsOrigin();
	const Vector vLocalVelocity = pLocal->GetAbsVelocity();
	const bool bPayloadEscortPace = !m_uAnchoredWaypointCount && !m_tLastCrumb.IsMovingBoundary()
		&& IsPayloadEscortPaceState(pLocal, vLocalOrigin);

	SampleFallSpeed(vLocalVelocity.z);

	bool bResetHeight = RecentlyAtRest();
	if (bResetHeight && !F::Ticks.m_bWarp && !F::Ticks.m_bDoubletap)
	{
		bResetHeight = false;
		Vector vEnd = vLocalOrigin; vEnd.z -= 100.0f;
		CGameTrace trace;
		CTraceFilterNavigation filter(pLocal);
		filter.m_iObject = OBJECT_DEFAULT;
		SDK::TraceHull(vLocalOrigin, vEnd, pLocal->m_vecMins(), pLocal->m_vecMaxs(), MASK_PLAYERSOLID, &filter, &trace);
		if (trace.DidHit() && trace.m_pEnt && trace.m_pEnt->IsBuilding())
			bResetHeight = true;
	}

	constexpr float kReachRadius = 40.f;
	constexpr float kArrivedRadius = 14.f;
	const bool bV2 = Vars::Misc::Movement::NavEngineV2::Enabled.Value;
	Vector vSweepStart = m_vLastFollowOrigin;
	if (bV2) m_vLastFollowOrigin = vLocalOrigin;
	const bool bAccurate = Vars::Misc::Movement::NavEngine::AccurateMovement.Value;
	// Pickups, patrol, capture and following are through-routes. Only stop
	// for jobs that need a stationary endpoint, never on a boarding transition.
	const bool bStopAtGoal = bAccurate && !m_uPendingRequestId && !m_bRepathRequested && !F::Ticks.m_bWarp && !F::Ticks.m_bDoubletap
		&& (m_eCurrentPriority == PriorityListEnum::Forced || m_eCurrentPriority == PriorityListEnum::Engineer
			|| m_eCurrentPriority == PriorityListEnum::MVMSniper || m_eCurrentPriority == PriorityListEnum::BuyBot);
	bool bBraking = false;
	const int iTick = NavRuntime::CurrentTick();
	const bool bPreviousTick = m_iLastFollowTick >= 0 && m_iLastFollowTick == iTick - 1;
	m_iLastFollowTick = iTick;
	Vector vTargetVelocity{};
	bool bApproachingGate = false;
	constexpr float kMaxShortcutLength = 512.f;
	constexpr int kMaxShortcutsPerTick = 4;
	int nShortcuts = 0;
	constexpr float kJumpReachRadius = HALF_PLAYER_WIDTH;

	Vector vCrumbTarget{};
	Vector vMoveTarget{};
	Vector vLookTarget{};
	Vector vMoveDir{};
	bool bDropCrumb = false;
	bool bJumpCrumb = false;
	size_t nConsumed = 0;
	int iLoopLimit = 32;

	constexpr size_t kSkipAheadScan = 6;
	if (!Vars::Misc::Movement::NavEngineV2::Enabled.Value && m_pLocalArea && pLocal->OnSolid() && m_tLastCrumb.m_bRequiresJump && m_tLastCrumb.m_pNavArea == m_pLocalArea
		&& !m_vCrumbs.empty() && m_vCrumbs.front().m_pNavArea != m_pLocalArea && !m_vCrumbs.front().IsTransition())
	{
		m_vCrumbs.push_front(m_tLastCrumb);
		m_tLastCrumb = {};
	}
	else if (!Vars::Misc::Movement::NavEngineV2::Enabled.Value && m_pLocalArea && pLocal->OnSolid())
	{
		for (size_t i = std::min(m_vCrumbs.size(), kSkipAheadScan); i-- > 1;)
		{
			if (m_vCrumbs[i].m_pNavArea == m_pLocalArea && m_vCrumbs[i - 1].m_pNavArea != m_pLocalArea
				&& std::fabs(vLocalOrigin.z - m_vCrumbs[i].m_vPos.z) <= PLAYER_STEP_HEIGHT * 2.5f)
			{
				bool bSafeSkip = true;
				for (size_t k = 0; k < i; ++k)
				{
					if (m_vCrumbs[k].IsTransition()
						&& std::fabs(vLocalOrigin.z - m_vCrumbs[k].m_vPos.z) <= PLAYER_STEP_HEIGHT)
					{
						bSafeSkip = false;
						break;
					}
				}
				if (!bSafeSkip || !HasDirectRoute(pLocal, vLocalOrigin, m_vCrumbs[i].m_vPos))
					continue;
				m_tLastCrumb = m_vCrumbs[i - 1];
				nConsumed = i;
				break;
			}
		}
	}

	while (iLoopLimit-- > 0)
	{
		const size_t uRemaining = m_vCrumbs.size() - nConsumed;
		if (uRemaining == 0) break;

		auto& tActive = m_vCrumbs[nConsumed];
		vTargetVelocity = {};
		if (bAccurate && bPreviousTick && !nConsumed && tActive.m_uPosHandle
			&& tActive.m_uPosHandle == m_tCurrentCrumb.m_uPosHandle && tActive.m_vPosLocal == m_tCurrentCrumb.m_vPosLocal
			&& !HasGroundSupport(pLocal, tActive.m_uPosHandle))
		{
			vTargetVelocity = NavSteering::AnchorVelocity(tActive.m_vPos - m_tCurrentCrumb.m_vPos, I::GlobalVars->interval_per_tick);
		}
		const bool bCrumbChanged = m_tCurrentCrumb.m_uPosHandle != tActive.m_uPosHandle
			|| (tActive.m_uPosHandle ? m_tCurrentCrumb.m_vPosLocal.DistToSqr(tActive.m_vPosLocal) > 1.f
				: m_tCurrentCrumb.m_pNavArea != tActive.m_pNavArea || m_tCurrentCrumb.m_vPos.DistToSqr(tActive.m_vPos) > 1.f);
		m_tCurrentCrumb = tActive;

		bDropCrumb = tActive.m_bRequiresDrop;
		bJumpCrumb = tActive.m_bRequiresJump;
		vMoveTarget = vCrumbTarget = tActive.m_vPos;
		vLookTarget = vMoveTarget;
		if (bCrumbChanged)
			ResetStuckProgress(vLocalOrigin, vCrumbTarget);

		if (bResetHeight)
			vMoveTarget.z = vLocalOrigin.z;

		if (bV2 && m_tLastCrumb.IsMovingBoundary())
		{
			if (!ReachedMovingLanding(pLocal, m_tLastCrumb))
			{
				// Walk through a step lip, but aim at the landing during flight.
				if (IsMovingStep(m_tLastCrumb))
				{
					Vector dir = m_tLastCrumb.m_vApproachDir.To2D();
					if (dir.LengthSqr() < 0.01f && uRemaining > 1)
						dir = (m_vCrumbs[nConsumed + 1].m_vPos - tActive.m_vPos).To2D();
					if (dir.LengthSqr() < 0.01f) dir = m_vCurrentPathDir.To2D();
					if (dir.LengthSqr() < 0.01f) dir = (tActive.m_vPos - vLocalOrigin).To2D();
					if (dir.LengthSqr() < 0.01f)
					{
						CancelPath();
						m_sLastFailureReason = "No moving step direction";
						return;
					}
					m_vCurrentPathDir = dir.Normalized2D();
					vLookTarget = vMoveTarget = tActive.m_vPos + m_vCurrentPathDir * NavCheckpoint::HalfWidth;
				}
				else
					m_vCurrentPathDir = (tActive.m_vPos - vLocalOrigin).Normalized2D();
				bApproachingGate = true;
				bDropCrumb = bJumpCrumb = false;
				m_tCurrentCrumb.m_bRequiresJump = m_tCurrentCrumb.m_bRequiresDrop = false;
				break;
			}
			// A landing can double as the departure for the next action.
			m_tLastCrumb = {};
			m_tLastCrumb.m_vPos = tActive.m_vPos;
			if (!tActive.m_iLinkType)
			{
				m_tLastCrumb = tActive;
				++nConsumed;
				continue;
			}
		}

		// Keep takeoff, landing and final arrival handling separate from turns.
		const bool movingStep = IsMovingStep(tActive);
		if (bV2 && !bJumpCrumb && !tActive.m_bDropCommitted
			&& (movingStep || tActive.m_iLinkType == kNavV2LinkDoor || bDropCrumb || (uRemaining > 1 && !m_tLastCrumb.IsTransition())))
		{
			if (!(movingStep && ReachedMovingLanding(pLocal, tActive))
				&& !NavCheckpoint::Crossed(m_tLastCrumb.m_vPos, tActive.m_vPos, vSweepStart, vLocalOrigin))
			{
				bApproachingGate = true;
				vMoveTarget = NavCheckpoint::Aim(m_tLastCrumb.m_vPos, tActive.m_vPos, vLocalOrigin);
				m_vCurrentPathDir = (vMoveTarget - vLocalOrigin).Normalized2D();
				break;
			}
			if (!bDropCrumb)
			{
				m_tLastCrumb = tActive;
				++nConsumed;
				continue;
			}
			// Only steer toward the landing after crossing the lip. Keep this
			// latched while airborne so we never turn back to the takeoff point.
			tActive.m_bDropCommitted = m_tCurrentCrumb.m_bDropCommitted = true;
		}

		vMoveDir = tActive.m_vApproachDir; vMoveDir.z = 0.f;
		float flDirLen = vMoveDir.Length();
		if (flDirLen < 0.01f && uRemaining > 1)
		{
			vMoveDir = m_vCrumbs[nConsumed + 1].m_vPos - tActive.m_vPos;
			vMoveDir.z = 0.f;
			flDirLen = vMoveDir.Length();
		}
		if (flDirLen < 0.01f && bDropCrumb && !m_vCurrentPathDir.IsZero())
		{
			vMoveDir = m_vCurrentPathDir; vMoveDir.z = 0.f;
			flDirLen = vMoveDir.Length();
		}
		if (flDirLen < 0.01f)
		{
			vMoveDir = tActive.m_vPos - vLocalOrigin; vMoveDir.z = 0.f;
			flDirLen = vMoveDir.Length();
		}

		if (flDirLen > 0.01f)
			vMoveDir /= flDirLen;
		else
		{
			vMoveDir = {};
		}
		m_vCurrentPathDir = vMoveDir;

		if (bJumpCrumb)
		{
			const bool bReachedLanding = !Vars::Misc::Movement::NavEngineV2::Enabled.Value && uRemaining > 1 && m_pLocalArea
				&& m_vCrumbs[nConsumed + 1].m_pNavArea == m_pLocalArea
				&& vLocalOrigin.z >= m_pLocalArea->GetNearestPoint(Vector2D(vLocalOrigin.x, vLocalOrigin.y)).z - PLAYER_STEP_HEIGHT;
			if ((!pLocal->OnSolid() && (!tActive.IsMovingBoundary() || m_iJumpStartTick)) || bReachedLanding
				|| (tActive.IsMovingBoundary() && m_iJumpStartTick && ReachedMovingLanding(pLocal, tActive)))
			{
				m_tLastCrumb = tActive;
				m_iJumpStartTick = 0;
				nConsumed++;
				continue;
			}
		}

		const bool bStopHere = bStopAtGoal && uRemaining == 1 && !tActive.m_iLinkType && !tActive.m_uPosHandle
			&& !bDropCrumb && !bJumpCrumb && !(pCmd->buttons & IN_JUMP) && pLocal->m_nWaterLevel() < 2
			&& !pLocal->InCond(TF_COND_SHIELD_CHARGE) && pLocal->m_flMaxspeed() > 1.f
			&& pLocal->m_vecBaseVelocity().Length2DSqr() < 1.f && HasGroundSupport(pLocal, 0);
		if (!bDropCrumb && !bJumpCrumb && vLocalOrigin.DistToSqr(tActive.m_vPos) < kReachRadius * kReachRadius
			&& (!bStopHere || vLocalOrigin.DistTo2DSqr(tActive.m_vPos) <= kArrivedRadius * kArrivedRadius)
			&& (uRemaining == 1 || m_vCrumbs[nConsumed + 1].IsTransition() || vLocalOrigin.DistTo2D(tActive.m_vPos) <= kArrivedRadius
				|| CornerRoute::HasPassed(vLocalOrigin, tActive.m_vPos, tActive.m_vApproachDir)
				|| !IsWalkBlocked(pLocal, vLocalOrigin, m_vCrumbs[nConsumed + 1].m_vPos, pLocal->IsDucking() || m_vCrumbs[nConsumed + 1].m_bRequiresCrouch)))
		{
			if (bStopHere && BrakeAtDestination(pLocal, pCmd))
			{
				bBraking = true;
				break;
			}
			m_tLastCrumb = tActive;
			nConsumed++;
			continue;
		}

		if (!Vars::Misc::Movement::NavEngineV2::Enabled.Value && !bDropCrumb && !bJumpCrumb && uRemaining > 1 && pLocal->OnSolid() && nShortcuts < kMaxShortcutsPerTick)
		{
			const Crumb_t& tNext = m_vCrumbs[nConsumed + 1];
			if (!tNext.IsTransition() && !tNext.m_bRequiresCrouch
				&& tNext.m_vPos.z <= vLocalOrigin.z + PLAYER_STEP_HEIGHT
				&& vLocalOrigin.DistToSqr(tNext.m_vPos) <= kMaxShortcutLength * kMaxShortcutLength
				&& (m_vLastShortcutCheck.IsZero() || vLocalOrigin.DistTo2DSqr(m_vLastShortcutCheck) >= 16.f * 16.f))
			{
				if (HasDirectRoute(pLocal, vLocalOrigin, tNext.m_vPos))
				{
					m_vLastShortcutCheck = {};
					m_tLastCrumb = tActive;
					nConsumed++;
					nShortcuts++;
					m_tStats.m_iShortcuts++;
					continue;
				}
				m_vLastShortcutCheck = vLocalOrigin;
			}
		}

		if (bDropCrumb)
		{
			bool bReachedDrop = false;
			if (IsCompactDropCrumb(tActive) && !tActive.m_vLanding.IsZero())
			{
				const bool bInTarget = m_pMap && m_pMap->IsAreaValid(tActive.m_pTargetArea)
					&& (m_pLocalArea == tActive.m_pTargetArea || tActive.m_pTargetArea->IsOverlapping(vLocalOrigin, HALF_PLAYER_WIDTH));
				const bool bNearLanding = vLocalOrigin.DistTo2D(tActive.m_vLanding) <= kReachRadius || bInTarget;
				bReachedDrop = (vLocalOrigin.z <= tActive.m_vLanding.z + PLAYER_STEP_HEIGHT * 2.f && bNearLanding)
					|| (pLocal->OnSolid() && vLocalOrigin.z < tActive.m_vPos.z - PLAYER_JUMP_HEIGHT);
			}
			else
			{
				const bool bFallen = vLocalOrigin.z <= tActive.m_vPos.z - PLAYER_STEP_HEIGHT;
				const bool bLandedBelow = !tActive.m_vLanding.IsZero() && m_pLocalArea && tActive.m_pNavArea
					&& m_pLocalArea != tActive.m_pNavArea
					&& vLocalOrigin.z <= tActive.m_vLanding.z + 24.f
					&& (pLocal->OnSolid() || vLocalOrigin.z < tActive.m_pNavArea->m_flMinZ - 8.f);
				bReachedDrop = bFallen || bLandedBelow;
			}
			if (bReachedDrop || (tActive.IsMovingBoundary() && tActive.m_bDropCommitted && ReachedMovingLanding(pLocal, tActive)))
			{
				m_tLastCrumb = tActive;
				nConsumed++;
				continue;
			}
		}

		if (bJumpCrumb && !tActive.m_vLanding.IsZero()
			&& (vLocalOrigin.DistTo2D(tActive.m_vPos) <= kJumpReachRadius
				|| (tActive.m_flJumpLead > 0.f && vLocalOrigin.DistTo2D(tActive.m_vLanding) <= tActive.m_flJumpLead)))
		{
			Vector vToLanding = tActive.m_vLanding - vLocalOrigin;
			vToLanding.z = 0.f;
			if (vToLanding.LengthSqr() > 1.f)
			{
				m_vCurrentPathDir = vToLanding.Normalized();
				vMoveTarget = { tActive.m_vLanding.x, tActive.m_vLanding.y, vLocalOrigin.z };
				vTargetVelocity = {}; // The takeoff point no longer owns this target.
				vLookTarget = vMoveTarget;
			}
		}

		break;
	}

	if (nConsumed)
	{
		for (size_t i = 0; i < nConsumed; ++i)
		{
			if (m_uAnchoredWaypointCount && (m_vCrumbs.front().m_uPosHandle || m_vCrumbs.front().m_uLandingHandle))
				--m_uAnchoredWaypointCount;
			m_vCrumbs.pop_front();
		}

		if (m_vCrumbs.empty())
		{
			m_uDestinationAnchorHandle = 0;
			ClearStuckDestination();
			UpdateLandingCrouch(pLocal, pCmd);
			m_vOffMeshTarget = {};
			DoLookAtPath(pLocal, pCmd, {}, false);
			return;
		}
	}

	if (bBraking)
		return;

	StuckPhase ePhase = StuckPhase::Idle;
	if (bPayloadEscortPace)
	{
		ResetStuckProgress(vLocalOrigin, vCrumbTarget);
	}
	else
	{
		ePhase = TickStuckSample(vLocalOrigin, vCrumbTarget);
	}
	m_bUnstucking = ePhase != StuckPhase::Idle;

	const Crumb_t* pNextCrumb = m_vCrumbs.size() > 1 ? &m_vCrumbs[1] : nullptr;
	const bool bNextIsDrop = pNextCrumb && pNextCrumb->m_bRequiresDrop;
	bool bJumpIssued = false;
	if (ePhase == StuckPhase::Jump && !bDropCrumb && !bNextIsDrop && NavRuntime::CanIssueNavJump(pWeapon, pCmd))
	{
		m_iStuckJumps++;
		m_tLastProgressTimer.Update();
		m_tStuckSampleTimer.Update();
		m_flLastDistToCrumb = (vCrumbTarget - vLocalOrigin).Length();
		if (pLocal->OnSolid())
		{
			PressJump(pLocal, pCmd);
			bJumpIssued = true;
		}
	}

	if (ePhase == StuckPhase::Fail && ShouldWaitForDoor(pLocal, vCrumbTarget))
	{
		m_tLastProgressTimer.Update();
		m_bUnstucking = false;
		ePhase = StuckPhase::Idle;
	}

	if (ePhase == StuckPhase::Fail)
	{
		AbandonPath(bDropCrumb ? "Stuck on drop" : "Stuck (no progress)", true);
		return;
	}

	const int iNow = I::GlobalVars->tickcount;
	if (m_iNavJumpTick && pLocal->OnSolid()
		&& (iNow < m_iNavJumpTick || iNow - m_iNavJumpTick > TIME_TO_TICKS(0.1f)))
		m_iNavJumpTick = 0;

	const bool bCrouchArea = m_tCurrentCrumb.m_bRequiresCrouch
		|| (m_pLocalArea && (m_pLocalArea->m_iAttributeFlags & NAV_MESH_CROUCH));
	const bool bJumpDuck = m_iNavJumpTick && !pLocal->OnSolid();
	if (bCrouchArea || bJumpDuck)
	{
		pCmd->buttons |= IN_DUCK;
		m_bHoldingCrouch = true;
	}
	else if (m_bHoldingCrouch && !m_bUnstucking)
	{
		pCmd->buttons &= ~IN_DUCK;
		m_bHoldingCrouch = false;
	}

	constexpr float kJumpPrepareRadius = 96.f;
	if (m_tCurrentCrumb.m_bRequiresJump && pLocal->OnSolid() && !bCrouchArea
		&& vLocalOrigin.DistTo2D(m_tCurrentCrumb.m_vPos) <= kJumpPrepareRadius)
	{
		pCmd->buttons &= ~IN_DUCK;
		m_bUnstucking = true;
	}

	bool bJumpAhead = false;
	if (m_tCurrentCrumb.m_bRequiresJump && m_tCurrentCrumb.m_flJumpLead > 0.f && !m_tCurrentCrumb.m_vLanding.IsZero())
	{
		Vector vJumpDir = m_tCurrentCrumb.m_vLanding - vLocalOrigin;
		vJumpDir.z = 0.f;
		const float flJumpDirLen = vJumpDir.Length();
		bJumpAhead = flJumpDirLen > 1.f
			&& vLocalOrigin.DistTo2D(m_tCurrentCrumb.m_vLanding) <= m_tCurrentCrumb.m_flJumpLead
			&& m_vCurrentPathDir.Dot(vJumpDir / flJumpDirLen) >= 0.5f;
	}
	if (m_tCurrentCrumb.m_bRequiresJump && pLocal->OnSolid()
		&& NavRuntime::CanIssueNavJump(pWeapon, pCmd) && NavRuntime::CanUseNavJump(pLocal, pWeapon)
		&& (vLocalOrigin.DistTo2D(m_tCurrentCrumb.m_vPos) <= kJumpReachRadius || bJumpAhead))
	{
		if (!m_iJumpStartTick)
			m_iJumpStartTick = iNow;
		else if (iNow - m_iJumpStartTick > TIME_TO_TICKS(0.35f))
		{
			AbandonPath("Jump failed", true);
			return;
		}

		PressJump(pLocal, pCmd);
		bJumpIssued = true;
		m_bUnstucking = true;
	}
	else if (!m_tCurrentCrumb.m_bRequiresJump)
		m_iJumpStartTick = 0;

	if (bJumpIssued)
	{
		m_iNavJumpTick = iNow;
		if (!(bCrouchArea && pLocal->IsDucking()))
			pCmd->buttons &= ~IN_DUCK;
	}

	bool bCustomMove = false;
	Vector vCustomMoveDir{};
	float flCustomMoveSpeed = 450.f;
	float flMoveSpeedCap = 450.f;
	if (bApproachingGate)
	{
		DoLookAtPath(pLocal, pCmd, vLookTarget, true);
		WalkToAccurate(pCmd, pLocal, vLocalOrigin, vMoveTarget, 1.f, vTargetVelocity);
		return;
	}
	if (bDropCrumb)
	{
		if (IsCompactDropCrumb(m_tCurrentCrumb))
		{
			const Vector vHole = !m_tCurrentCrumb.m_vLanding.IsZero() ? m_tCurrentCrumb.m_vLanding : m_tCurrentCrumb.m_vPos;
			const float flDistHole = vLocalOrigin.DistTo2D(vHole);
			const Vector vNetVel = pLocal->m_vecVelocity();
			const Vector vVel2D = std::isfinite(vNetVel.x) && std::isfinite(vNetVel.y)
				? Vector(vNetVel.x, vNetVel.y, 0.f) : Vector{};
			const float flSpeed2D = vVel2D.Length2D();
			vMoveTarget = { vHole.x, vHole.y, vLocalOrigin.z };
			vLookTarget = vHole;
			if (pLocal->OnSolid() && vLocalOrigin.z > vHole.z + PLAYER_STEP_HEIGHT)
			{
				Vector vToHole = vMoveDir;
				if (flDistHole > 4.f)
				{
					vToHole = vHole - vLocalOrigin;
					if (vToHole.Normalize2D() <= 0.001f)
						vToHole = vMoveDir;
				}
				if (flDistHole < 80.f)
				{
					const float flDesiredSpeed = std::clamp(flDistHole * 3.f, 80.f, 240.f);
					if (flSpeed2D > flDesiredSpeed + 40.f)
					{
						const Vector vSteer = vToHole * flDesiredSpeed - vVel2D;
						const float flSteerLen = vSteer.Length2D();
						if (flSteerLen > 1.f)
						{
							bCustomMove = true;
							vCustomMoveDir = vSteer / flSteerLen;
							flCustomMoveSpeed = std::clamp(flSteerLen * 2.f, 120.f, 450.f);
						}
					}
					else
					{
						bCustomMove = true;
						vCustomMoveDir = vToHole;
						flCustomMoveSpeed = std::clamp(flDistHole * 4.5f, 110.f, 360.f);
					}
				}
			}
			else if (!pLocal->OnSolid())
			{
				if (flDistHole <= 12.f && flSpeed2D > 20.f)
				{
					bCustomMove = true;
					vCustomMoveDir = vVel2D * (-1.f / flSpeed2D);
					flCustomMoveSpeed = std::clamp(flSpeed2D * 2.f, 80.f, 300.f);
				}
				else
					flMoveSpeedCap = std::clamp(flDistHole * 5.f, 60.f, 260.f);
			}
		}
		else
		{
			float flPush = 64.f;
			if (!m_tCurrentCrumb.m_vLanding.IsZero())
			{
				const float flLandingDist = (m_tCurrentCrumb.m_vLanding - vLocalOrigin).Length2D();
				flPush = std::clamp(flLandingDist + 16.f, 32.f, 64.f);
			}
			vMoveTarget = vLocalOrigin + vMoveDir * flPush;
			vMoveTarget.z = vLocalOrigin.z;
		}
	}
	else if (!bJumpCrumb && pLocal->OnSolid() && pNextCrumb && IsCompactDropCrumb(*pNextCrumb))
	{
		const float flDistApproach = vLocalOrigin.DistTo2D(m_tCurrentCrumb.m_vPos);
		if (flDistApproach < 80.f)
			flMoveSpeedCap = std::clamp(180.f + flDistApproach * 2.f, 180.f, 340.f);
	}

	const bool bNextSpecial = pNextCrumb
		&& (pNextCrumb->IsTransition() || pNextCrumb->IsMovingBoundary() || pNextCrumb->m_bRequiresCrouch
			|| pNextCrumb->m_iLinkType == kNavV2LinkDoor);
	const bool bSpecialFollow = bDropCrumb || bJumpCrumb || bCrouchArea || bNextSpecial
		|| m_tCurrentCrumb.IsMovingBoundary() || m_tLastCrumb.IsMovingBoundary()
		|| m_tCurrentCrumb.m_iLinkType == kNavV2LinkDoor || m_tLastCrumb.m_iLinkType == kNavV2LinkDoor;
	if (!bSpecialFollow && !m_bUnstucking && !bPayloadEscortPace && !bResetHeight)
		ApplyFollowVariation(pLocal, m_tCurrentCrumb, pNextCrumb, vLocalOrigin, vMoveTarget);

	DoLookAtPath(pLocal, pCmd, vLookTarget, true);
	// Compact drops already supply a velocity-corrected direction.
	if (bCustomMove)
		SDK::WalkTo(pCmd, pLocal, vLocalOrigin, vLocalOrigin + vCustomMoveDir * 100.f, std::clamp(flCustomMoveSpeed, 0.f, 450.f) / 450.f);
	else
		WalkToAccurate(pCmd, pLocal, vLocalOrigin, vMoveTarget, std::clamp(flMoveSpeedCap, 0.f, 450.f) / 450.f, vTargetVelocity);
}
