#include "NavBotJobs.h"
#include "../../NavBotV2/NavEngineV2.h"
#include "../../Players/PlayerUtils.h"
#include "../../Aimbot/AimbotProjectile/AimbotProjectile.h"
#include "../Objectives.h"
#include "../NavPathOptions.h"
#include "../WorldTracker.h"
#include "../TFConstants.h"
#include "../../Misc/NamedPipe/NamedPipe.h"

static CCaptureFlag* FindClosestWorldFlag(const Vector& vLocalOrigin)
{
	CCaptureFlag* pBestFlag = nullptr;
	float flBestDist = FLT_MAX;
	for (auto pEntity : H::Entities.GetGroup(EntityEnum::WorldObjective))
	{
		if (!pEntity || !pEntity->IsCaptureFlag())
			continue;

		auto pFlag = pEntity->As<CCaptureFlag>();
		const float flDist = vLocalOrigin.DistToSqr(pFlag->GetAbsOrigin());
		if (flDist >= flBestDist)
			continue;

		flBestDist = flDist;
		pBestFlag = pFlag;
	}

	return pBestFlag;
}

static const TriggerData_t* FindCaptureTrigger(const Vector& vPoint)
{
	constexpr float flMaxMatchDist = 256.f;
	const TriggerData_t* pBest = nullptr;
	float flBestDistSqr = flMaxMatchDist * flMaxMatchDist;
	for (const auto& tTrigger : G::TriggerStorage)
	{
		if (tTrigger.m_eType != TriggerTypeEnum::CaptureArea || !tTrigger.m_pModel)
			continue;

		const Vector vClamped = { std::clamp(vPoint.x, tTrigger.m_vMins.x, tTrigger.m_vMaxs.x),
			std::clamp(vPoint.y, tTrigger.m_vMins.y, tTrigger.m_vMaxs.y),
			std::clamp(vPoint.z, tTrigger.m_vMins.z, tTrigger.m_vMaxs.z) };
		const float flDistSqr = vClamped.DistToSqr(vPoint);
		if (flDistSqr < flBestDistSqr)
		{
			flBestDistSqr = flDistSqr;
			pBest = &tTrigger;
		}
	}
	return pBest;
}

static bool IsInsideCaptureTrigger(const TriggerData_t* pTrigger, const Vector& vFeet)
{
	if (!pTrigger)
		return true;

	const Vector vBody = vFeet + Vector(0.f, 0.f, TFGame::HULL_HEIGHT * 0.5f);
	if (vBody.x < pTrigger->m_vMins.x || vBody.x > pTrigger->m_vMaxs.x
		|| vBody.y < pTrigger->m_vMins.y || vBody.y > pTrigger->m_vMaxs.y
		|| vBody.z < pTrigger->m_vMins.z || vBody.z > pTrigger->m_vMaxs.z)
		return false;
	return pTrigger->PointIsWithin(vBody);
}

static bool NextEntityToken(const char*& p, std::string& sOut)
{
	if (!p)
		return false;
	while (*p && (unsigned char(*p) <= ' ' || *p == '\r' || *p == '\n'))
		p++;
	if (!*p)
		return false;
	if (*p == '"')
	{
		p++;
		const char* pStart = p;
		while (*p && *p != '"')
			p++;
		sOut.assign(pStart, size_t(p - pStart));
		if (*p == '"')
			p++;
		return true;
	}
	if (*p == '{' || *p == '}')
	{
		sOut.assign(1, *p++);
		return true;
	}
	const char* pStart = p;
	while (*p && (unsigned char(*p) > ' ' && *p != '{' && *p != '}' && *p != '"'))
		p++;
	if (p == pStart)
	{
		p++;
		return false;
	}
	sOut.assign(pStart, size_t(p - pStart));
	return true;
}

static Vector PayloadWorldToLocal(const matrix3x4& mat, const Vector& p)
{
	const float dx = p.x - mat[0][3];
	const float dy = p.y - mat[1][3];
	const float dz = p.z - mat[2][3];
	return {
		mat[0][0] * dx + mat[1][0] * dy + mat[2][0] * dz,
		mat[0][1] * dx + mat[1][1] * dy + mat[2][1] * dz,
		mat[0][2] * dx + mat[1][2] * dy + mat[2][2] * dz
	};
}

static Vector PayloadLocalToWorld(const matrix3x4& mat, const Vector& local)
{
	return {
		mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
		mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
		mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
	};
}

// Map models of func_tracktrain entities that are the parent of an objective
// capture area (payload cart or a separate flatcar platform). Only these are
// part of the payload capture geometry; other tracktrains are moving scenery.
static const std::vector<std::string>& GetPayloadCaptureTrainModels()
{
	static std::string sCachedMap;
	static std::vector<std::string> sCachedModels;
	const char* szLevel = I::EngineClient ? I::EngineClient->GetLevelName() : nullptr;
	const std::string sLevel = szLevel ? szLevel : "";
	if (sCachedMap == sLevel)
		return sCachedModels;
	sCachedMap = sLevel;
	sCachedModels.clear();
	const char* pEnts = I::EngineClient ? I::EngineClient->GetMapEntitiesString() : nullptr;
	if (!pEnts || !*pEnts)
		return sCachedModels;

	struct EntFields_t
	{
		std::string m_sClass, m_sTarget, m_sModel, m_sParent;
	};
	std::vector<EntFields_t> vEnts;
	const char* p = pEnts;
	std::string sTok;
	while (NextEntityToken(p, sTok))
	{
		if (sTok != "{")
			continue;
		EntFields_t tEnt;
		while (NextEntityToken(p, sTok) && sTok != "}")
		{
			if (sTok == "{")
				continue;
			const std::string sKey = sTok;
			std::string sVal;
			if (!NextEntityToken(p, sVal))
				break;
			if (sKey == "classname") tEnt.m_sClass = sVal;
			else if (sKey == "targetname") tEnt.m_sTarget = sVal;
			else if (sKey == "model") tEnt.m_sModel = sVal;
			else if (sKey == "parentname") tEnt.m_sParent = sVal;
		}
		if (!tEnt.m_sClass.empty())
			vEnts.push_back(std::move(tEnt));
	}
	auto fLower = [](std::string s)
	{
		for (char& c : s) c = char(std::tolower(static_cast<unsigned char>(c)));
		return s;
	};
	std::vector<std::string> vCaptureParents;
	for (const auto& tEnt : vEnts)
		if (tEnt.m_sClass == "trigger_capture_area" && !tEnt.m_sParent.empty())
			vCaptureParents.push_back(fLower(tEnt.m_sParent));
	for (const auto& tEnt : vEnts)
	{
		if (tEnt.m_sClass != "func_tracktrain" || tEnt.m_sTarget.empty() || tEnt.m_sModel.empty())
			continue;
		const std::string sTarget = fLower(tEnt.m_sTarget);
		if (std::find(vCaptureParents.begin(), vCaptureParents.end(), sTarget) != vCaptureParents.end())
			sCachedModels.push_back(tEnt.m_sModel);
	}
	return sCachedModels;
}

static Vector AdjustCaptureCandidateToNav(Vector vCandidate)
{
	// V2 routing snaps the goal against the live cut graph (which can include
	// moving bridges/platform tops absent from the legacy base-mesh CNavFile).
	// Snapping through legacy areas would relocate candidates onto stale lower
	// floors outside the capture trigger.
	if (Vars::Misc::Movement::NavEngineV2::Enabled.Value && F::NavEngineV2.IsReady())
		return vCandidate;
	if (!F::NavEngine.IsNavMeshLoaded())
		return vCandidate;

	// Elevated control point origins (cap pedestals/roofs) and ring offsets
	// around them often sit far above the floor nav area that is actually
	// walkable inside the capture trigger. Try the local hull lookup first,
	// then fall back to a vertical-tolerant global search.
	CNavArea* pArea = F::NavEngine.FindClosestNavArea(vCandidate);
	if (!pArea)
		pArea = F::NavEngine.FindClosestNavArea(vCandidate, false);

	if (pArea)
	{
		Vector vCorrected = pArea->GetNearestPoint(vCandidate.Get2D());
		vCorrected.z = pArea->GetZ(vCorrected.x, vCorrected.y);
		return vCorrected;
	}

	return vCandidate;
}

bool CNavBotCapture::CanCaptureObjective()
{
	if (!NavJobUtils::HasPreference(Vars::Misc::Movement::NavBot::PreferencesEnum::CaptureObjectives))
		return false;

	const auto pGameRules = I::TFGameRules();
	if (!pGameRules)
		return true;

	const int iRoundState = pGameRules->m_iRoundState();
	if ((iRoundState != GR_STATE_RND_RUNNING && iRoundState != GR_STATE_STALEMATE) || pGameRules->m_bInWaitingForPlayers())
		return false;

	return !pGameRules->m_bPlayingSpecialDeliveryMode() || F::GameObjectiveController.m_bDoomsday;
}

bool CNavBotCapture::IsThreatPlayer(int iIndex)
{
#ifdef TEXTMODE
	if (auto pResource = H::Entities.GetResource(); pResource && F::NamedPipe.IsLocalBot(pResource->m_iAccountID(iIndex)))
		return false;
#endif

	return !F::PlayerUtils.IsIgnored(iIndex);
}

bool CNavBotCapture::GetCtfGoal(CTFPlayer* pLocal, int iOurTeam, int iEnemyTeam, Vector& vOut)
{
	m_sCaptureStatus = L"";
	if (F::GameObjectiveController.m_bHaarp)
	{
		if (iOurTeam == TF_TEAM_BLUE)
		{
			if (F::HaarpController.GetCapturePos(vOut))
			{
				m_sCaptureStatus = F::HaarpController.m_sHaarpStatus;
				return true;
			}
			if (auto pBestFlag = FindClosestWorldFlag(pLocal->GetAbsOrigin()))
			{
				m_sCaptureStatus = L"Flag";
				vOut = pBestFlag->GetAbsOrigin();
				return true;
			}
		}
		else if (F::HaarpController.GetDefensePos(vOut))
		{
			m_sCaptureStatus = F::HaarpController.m_sHaarpStatus;
			return true;
		}
	}

	Vector vPosition;
	bool bNeutralFlag = false;
	if (!F::FlagController.GetPosition(iEnemyTeam, vPosition))
	{
		if (!F::FlagController.GetPosition(TEAM_UNASSIGNED, vPosition))
			return false;
		iEnemyTeam = TEAM_UNASSIGNED;
		bNeutralFlag = true;
	}

	const int iStatus = F::FlagController.GetStatus(iEnemyTeam);
	const int iCarrierIdx = F::FlagController.GetCarrier(iEnemyTeam);

	if (iStatus != TF_FLAGINFO_STOLEN)
	{
		m_sCaptureStatus = L"Flag";
		vOut = vPosition;
		return true;
	}

	if (iCarrierIdx == pLocal->entindex())
	{
		if (!F::FlagController.GetSpawnPosition(iOurTeam, vOut))
		{
			bool bFoundZone = false;
			for (const auto& tZone : F::WorldTracker.GetCaptureZones())
			{
				if (tZone.m_iTeam == iOurTeam && !tZone.m_vCenter.IsZero())
				{
					vOut = tZone.m_vCenter;
					bFoundZone = true;
					break;
				}
			}
			if (!bFoundZone)
				return false;
		}

		m_sCaptureStatus = L"CP";
		return true;
	}

	if (iCarrierIdx <= 0)
		return false;

	if (F::BotUtils.ShouldAssist(pLocal, iCarrierIdx))
	{
		if (!NavJobUtils::HasPreference(Vars::Misc::Movement::NavBot::PreferencesEnum::HelpCaptureObjectives))
			return false;

		m_sCaptureStatus = L"Assist";
		vOut = vPosition - Vector(40.f, 40.f, 0.f);
		return true;
	}

	const auto* pCarrierRec = F::WorldTracker.GetPlayer(iCarrierIdx);
	if (bNeutralFlag && pCarrierRec && pCarrierRec->m_iTeam != iOurTeam)
	{
		m_sCaptureStatus = L"Carrier";
		vOut = vPosition;
		return true;
	}

	return false;
}

void CNavBotCapture::ResetPayloadRideController()
{
	m_tPayloadRide.m_bSupported = false;
	m_tPayloadRide.m_bSeeded = false;
	m_tPayloadRide.m_bLongActive = false;
	m_tPayloadRide.m_bLatActive = false;
	m_tPayloadRide.m_flPrevErrX = 0.f;
	m_tPayloadRide.m_flPrevErrY = 0.f;
	m_tPayloadRide.m_flErrRateX = 0.f;
	m_tPayloadRide.m_flErrRateY = 0.f;
	m_tPayloadRide.m_flErrX = 0.f;
	m_tPayloadRide.m_flErrY = 0.f;
	m_tPayloadRide.m_flCommandSpeed = 0.f;
	m_tPayloadRide.m_iDirX = 0;
	m_tPayloadRide.m_iDirY = 0;
}

void CNavBotCapture::UpdatePayloadTravel(const Vector& center)
{
	auto& ride = m_tPayloadRide;
	const int tick = I::GlobalVars->tickcount;
	const float dt = I::GlobalVars->interval_per_tick;
	if (ride.m_iTravelTick >= 0 && (tick - ride.m_iTravelTick) * dt > 0.5f)
	{
		ride.m_vTravel = {};
		ride.m_bReversing = false;
		ride.m_iTravelTick = -1;
	}
	// Accumulate enough motion to separate direction from sub-unit pose noise.
	if (ride.m_iSampleTick >= 0 && (tick - ride.m_iSampleTick) * dt < 0.075f)
		return;
	Vector delta = (center - ride.m_vSampleCenter).To2D();
	const bool seed = ride.m_iSampleTick < 0;
	ride.m_vSampleCenter = center;
	ride.m_iSampleTick = tick;
	if (seed) return;
	const float distance = delta.Length2D();
	if (distance > 64.f)
	{
		ride.m_vTravel = {};
		ride.m_bReversing = false;
		ride.m_iTravelTick = -1;
		ResetPayloadRideController();
		return;
	}
	if (distance < 0.5f)
	{
		ride.m_bReversing = false;
		return;
	}
	delta /= distance;
	const bool reverse = delta.Dot(ride.m_vTravel) < -0.5f;
	if (reverse && !ride.m_bReversing)
	{
		ride.m_bReversing = true;
		return;
	}
	ride.m_bReversing = false;
	ride.m_vTravel = reverse ? delta : (ride.m_vTravel + delta).Normalized();
	ride.m_iTravelTick = tick;
}

std::string CNavBotCapture::GetPayloadRideTelemetry() const
{
	const auto& r = m_tPayloadRide;
	return std::format(" rideTick={} platform={} rideSup={} rideLong={:.1f} rideLat={:.1f} rideSpeed={:.1f} rideRev={} travel={:.3f},{:.3f} rideYaw={:.1f}",
		r.m_iLastTick, r.m_uPlatformHandle, int(r.m_bSupported), r.m_flErrX, r.m_flErrY,
		r.m_flCommandSpeed, r.m_iReversals, r.m_vTravel.x, r.m_vTravel.y, r.m_flViewYaw);
}

bool CNavBotCapture::GetPayloadGoal(const CHandle<CTFPlayer> hLocal, const Vector vLocalOrigin, int iOurTeam, Vector& vOut, CBaseEntity*& pPlatform)
{
	m_sCaptureStatus = L"Payload";
	const char* szStateLevel = I::EngineClient ? I::EngineClient->GetLevelName() : nullptr;
	const std::string sStateLevel = szStateLevel ? szStateLevel : "";

	CObjectCartDispenser* pPayload = nullptr;
	Vector vOrigin = {};
	if (!F::PLController.GetClosestPayloadPos(vLocalOrigin, iOurTeam, vOrigin, &pPayload))
		return false;

	// A separate capture platform can own the goal only for this command.
	{
		CBaseEntity* pBestTrain = nullptr;
		const Vector vPayloadBase = vOrigin;
		float flBestDistSqr = FLT_MAX;
		float flBestHeight = FLT_MAX;
		float flBestArea = -1.f;
		const auto& vCaptureModels = GetPayloadCaptureTrainModels();
		for (auto pEntity : H::Entities.GetGroup(EntityEnum::WorldObjective))
		{
			if (!pEntity || pEntity->GetClassID() != ETFClassID::CFuncTrackTrain)
				continue;
			auto* pTrain = pEntity->As<CBaseEntity>();
			ICollideable* pCol = pTrain ? pTrain->GetCollideable() : nullptr;
			if (!pCol || !I::ModelLoader)
				continue;
			const model_t* pModel = pTrain->GetModel();
			if (!pModel || vCaptureModels.empty())
				continue;
			bool bCaptureTrain = false;
			for (const auto& sModel : vCaptureModels)
			{
				if (I::ModelLoader->FindModel(sModel.c_str()) == pModel)
				{
					bCaptureTrain = true;
					break;
				}
			}
			if (!bCaptureTrain)
				continue;
			// Normal payload maps keep the capture trigger on the cart itself;
			// only switch targets when the capture surface is a separate platform.
			if (pPayload && pTrain == pPayload->GetRootMoveParent())
				continue;
			const Vector vMins = pCol->OBBMins();
			const Vector vMaxs = pCol->OBBMaxs();
			if (!std::isfinite(vMins.x) || !std::isfinite(vMins.y) || !std::isfinite(vMins.z)
				|| !std::isfinite(vMaxs.x) || !std::isfinite(vMaxs.y) || !std::isfinite(vMaxs.z))
				continue;
			const Vector size = vMaxs - vMins;
			if (size.x < 32.f || size.y < 32.f || size.z <= 0.f)
				continue;
			const float flDistSqr = (pCol->GetCollisionOrigin() - vPayloadBase).LengthSqr();
			if (flDistSqr > 512.f * 512.f)
				continue;
			const float flArea = size.x * size.y;
			const bool bCloser = flDistSqr < flBestDistSqr - 64.f * 64.f;
			const bool bSamePlace = std::fabs(flDistSqr - flBestDistSqr) <= 64.f * 64.f;
			if (!pBestTrain || bCloser
				|| (bSamePlace && (size.z < flBestHeight - 0.5f
					|| (std::fabs(size.z - flBestHeight) <= 0.5f && flArea > flBestArea))))
			{
				flBestDistSqr = flDistSqr;
				flBestHeight = size.z;
				flBestArea = flArea;
				pBestTrain = pTrain;
			}
		}
		if (pBestTrain)
		{
			ICollideable* pCol = pBestTrain->GetCollideable();
			const Vector vMins = pCol->OBBMins();
			const Vector vMaxs = pCol->OBBMaxs();
			const matrix3x4& mat = pCol->CollisionToWorldTransform();
			const Vector vLocalTop = { (vMins.x + vMaxs.x) * 0.5f, (vMins.y + vMaxs.y) * 0.5f, vMaxs.z };
			const Vector vTop = PayloadLocalToWorld(mat, vLocalTop);
			if (!std::isfinite(vTop.x) || !std::isfinite(vTop.y) || !std::isfinite(vTop.z) || vTop.IsZero())
				return false;

			const uint32_t uHandle = uint32_t(pBestTrain->GetRefEHandle().ToInt());
			const int iOwner = pPayload ? pPayload->m_iTeamNum() : 0;
			if (m_tPayloadRide.m_uPlatformHandle != uHandle
				|| m_tPayloadRide.m_sMap != sStateLevel
				|| m_tPayloadRide.m_iTeam != iOurTeam
				|| m_tPayloadRide.m_iOwner != iOwner)
			{
				if (F::NavEngine.IsPathingFor(PriorityListEnum::Capture))
					F::NavEngine.CancelPath();
				m_tPayloadRide = {};
				m_tPayloadRide.m_uPlatformHandle = uHandle;
				m_tPayloadRide.m_sMap = sStateLevel;
				m_tPayloadRide.m_iTeam = iOurTeam;
				m_tPayloadRide.m_iOwner = iOwner;
			}
			pPlatform = pBestTrain;
			m_tPayloadRide.m_iLastTick = I::GlobalVars->tickcount;
			UpdatePayloadTravel(vTop);

			const bool bSupported = CNavEngine::HasGroundSupport(hLocal.Get(), uHandle);
			if (!bSupported && m_tPayloadRide.m_bSupported)
				ResetPayloadRideController();
			m_tPayloadRide.m_bSupported = bSupported;
			vOut = vTop;
			m_bOverwriteCapture = bSupported;
			return true;
		}
	}

	// No separate moving capture platform (ordinary payload cart modes).
	if (vLocalOrigin.DistTo(vOrigin) <= 200.f)
	{
		m_bOverwriteCapture = true;
		// Being inside the cart's healing aura is not enough: keep walking up
		// to the cart (collision stops the player) so the push trigger fires.
		m_bWalkTo = vLocalOrigin.DistTo2D(vOrigin) > 72.f
			|| !pPayload || !pPayload->m_hHealingTargets().HasElement(hLocal);
	}
	vOut = vOrigin;
	return true;
}

bool CNavBotCapture::GetTugOfWarGoal(CTFPlayer* pLocal, int iOurTeam, Vector& vOut)
{
	constexpr float flBoardDistance = 200.f;
	constexpr float flOnCartDistance = 56.f;
	constexpr int iMaxPushers = 4;

	const Vector vLocalOrigin = pLocal->GetAbsOrigin();
	Vector vOrigin = {};
	if (!F::PLController.GetClosestPayloadPos(vLocalOrigin, iOurTeam, vOrigin))
		return false;

	const int iOwner = F::PLController.GetTugOwner();
	const float flDist2D = vLocalOrigin.DistTo2D(vOrigin);
	const bool bOnCart = flDist2D <= flOnCartDistance && fabsf(vLocalOrigin.z - vOrigin.z) <= PLAYER_JUMP_HEIGHT * 2.f;
	const bool bGuard = iOwner == iOurTeam && !bOnCart && F::PLController.GetTugPushers(iOurTeam) >= iMaxPushers;

	m_sCaptureStatus = bGuard ? L"Guard" : iOwner == iOurTeam ? L"Push" : iOwner == TEAM_UNASSIGNED ? L"Claim" : L"Contest";
	vOut = vOrigin;
	if (vLocalOrigin.DistTo(vOrigin) <= flBoardDistance)
	{
		m_bOverwriteCapture = true;
		m_bWalkTo = !bGuard && !bOnCart;
	}
	return true;
}

bool CNavBotCapture::FindCoverNearPoint(const Vector& vPoint, float flRadius, Vector& vOut) const
{
	auto pNavFile = F::NavEngine.GetNavFile();
	if (!pNavFile)
		return false;

	bool bFound = false;
	float flBestDistSqr = flRadius * flRadius;
	std::vector<CNavArea*> vAreas;
	pNavFile->QueryOverlapping(vPoint, flRadius, vAreas);
	for (CNavArea* pArea : vAreas)
	{
		if (!pArea)
			continue;

		const auto tHidingSpots = F::NavEngine.GetHidingSpots(pArea);
		for (const auto& tHidingSpot : tHidingSpots)
		{
			if (!tHidingSpot.HasGoodCover())
				continue;

			const float flDistSqr = tHidingSpot.m_vPos.DistToSqr(vPoint);
			if (flDistSqr > flBestDistSqr)
				continue;

			flBestDistSqr = flDistSqr;
			vOut = tHidingSpot.m_vPos;
			bFound = true;
		}
	}
	return bFound;
}

bool CNavBotCapture::GetControlPointGoal(const Vector vLocalOrigin, int iOurTeam, Vector& vOut)
{
	m_sCaptureStatus = L"CP";
	std::pair<int, Vector> tControlPointInfo;
	if (!F::CPController.GetClosestControlPointInfo(vLocalOrigin, iOurTeam, tControlPointInfo))
	{
		m_vCurrentCaptureSpot.reset();
		m_vCurrentCaptureCenter.reset();
		ReleaseCaptureSpotClaim();
		return false;
	}

	const Vector vPosition = tControlPointInfo.second;
	const int iControlPointIdx = tControlPointInfo.first;

	if (!m_vCurrentCaptureCenter.has_value() || m_vCurrentCaptureCenter->DistToSqr(vPosition) > 1.0f)
	{
		m_vCurrentCaptureCenter = vPosition;
		m_vCurrentCaptureSpot.reset();
	}

	constexpr float flCapRadius = 100.0f;
	constexpr float flThreatRadius = 800.0f;
	constexpr float flOccupancyRadius = 28.0f;
	constexpr float flOccupancyRadiusSq = flOccupancyRadius * flOccupancyRadius;
	const int iLocalIndex = I::EngineClient->GetLocalPlayer();

	std::vector<Vector> vTeammatePositions;
	vTeammatePositions.reserve(8);
	int iTeammatesOnPoint = 0;

	for (auto pEntity : H::Entities.GetGroup(EntityEnum::PlayerTeam))
	{
		if (pEntity->IsDormant() || pEntity->entindex() == iLocalIndex)
			continue;

		auto pTeammate = pEntity->As<CTFPlayer>();
		if (!pTeammate->IsAlive())
			continue;

		const Vector vTeammateOrigin = pTeammate->GetAbsOrigin();
		vTeammatePositions.push_back(vTeammateOrigin);

		if (vTeammateOrigin.DistTo(vPosition) <= flCapRadius)
			iTeammatesOnPoint++;
	}

	bool bEnemiesNear = false;
	for (auto pEntity : H::Entities.GetGroup(EntityEnum::PlayerEnemy))
	{
		if (pEntity->IsDormant())
			continue;

		auto pEnemy = pEntity->As<CTFPlayer>();
		if (!pEnemy->IsAlive() || !IsThreatPlayer(pEnemy->entindex()))
			continue;

		if (pEnemy->GetAbsOrigin().DistTo(vPosition) <= flThreatRadius)
		{
			bEnemiesNear = true;
			break;
		}
	}

#ifdef TEXTMODE
	const std::vector<Vector> vReservedSpots = F::NamedPipe.GetReservedCaptureSpots(SDK::GetLevelName(), iControlPointIdx, H::Entities.GetLocalAccountID());
#endif

	auto SpotTakenByOther = [&](const Vector& vSpot) -> bool
		{
#ifdef TEXTMODE
			for (const auto& vReserved : vReservedSpots)
			{
				if (vReserved.DistTo2DSqr(vSpot) <= flOccupancyRadiusSq)
					return true;
			}
#else
			for (const auto& vTeammatePos : vTeammatePositions)
			{
				if (vTeammatePos.DistTo2DSqr(vSpot) <= flOccupancyRadiusSq)
					return true;
			}
#endif
			return false;
		};

	auto ClosestTeammateDistance = [&](const Vector& vSpot) -> float
		{
			float flBest = FLT_MAX;
			for (const auto& vTeammatePos : vTeammatePositions)
				flBest = std::min(flBest, vTeammatePos.DistTo2DSqr(vSpot));
			return flBest;
		};

	Vector vAdjustedPos = vPosition;
	const TriggerData_t* pCaptureTrigger = FindCaptureTrigger(vPosition);

	bool bUsingCover = false;
	if (bEnemiesNear && !F::CPController.IsCapturing(iControlPointIdx, iOurTeam))
	{
		Vector vCover = vPosition;
		if (FindCoverNearPoint(vPosition, flCapRadius, vCover)
			&& IsInsideCaptureTrigger(pCaptureTrigger, vCover))
		{
			m_vCurrentCaptureSpot.reset();
			vAdjustedPos = vCover;
			bUsingCover = true;
		}
	}
	if (!bUsingCover)
	{
		if (m_vCurrentCaptureSpot && SpotTakenByOther(*m_vCurrentCaptureSpot))
			m_vCurrentCaptureSpot.reset();

		if (!m_vCurrentCaptureSpot)
		{
			const int iSlots = std::clamp(iTeammatesOnPoint + 1, 1, 8);
			const float flBaseRadius = iSlots == 1 ? 0.0f : std::min(flCapRadius - 12.0f, 45.0f + 12.0f * static_cast<float>(iSlots - 1));
			const int iPreferredSlot = iLocalIndex % iSlots;

			std::vector<Vector> vFallbackCandidates;
			vFallbackCandidates.reserve(iSlots + 12);

			auto TryCandidate = [&](float flAngle, float flRadius) -> bool
				{
					Vector vCandidate = vPosition;
					if (flRadius > 1.0f)
					{
						vCandidate.x += cos(flAngle) * flRadius;
						vCandidate.y += sin(flAngle) * flRadius;
					}

					vCandidate = AdjustCaptureCandidateToNav(vCandidate);
					if (!IsInsideCaptureTrigger(pCaptureTrigger, vCandidate))
						return false;

					vFallbackCandidates.push_back(vCandidate);
					if (SpotTakenByOther(vCandidate))
						return false;

					m_vCurrentCaptureSpot = vCandidate;
					return true;
				};

			for (int iOffset = 0; iOffset < iSlots && !m_vCurrentCaptureSpot; ++iOffset)
			{
				const int iSlotIndex = (iPreferredSlot + iOffset) % iSlots;
				TryCandidate(static_cast<float>(iSlotIndex) / static_cast<float>(iSlots) * Math::PI * 2.0f, flBaseRadius);
			}

			for (int iRing = 1; iRing <= 2 && !m_vCurrentCaptureSpot; ++iRing)
			{
				const float flRingRadius = std::min(flCapRadius - 12.0f, flBaseRadius + 14.0f * static_cast<float>(iRing));
				const int iMaxSegments = std::max(6, iSlots + iRing * 2);
				for (int iSeg = 0; iSeg < iMaxSegments && !m_vCurrentCaptureSpot; ++iSeg)
					TryCandidate(static_cast<float>(iSeg) / static_cast<float>(iMaxSegments) * Math::PI * 2.0f, flRingRadius);
			}

			if (!m_vCurrentCaptureSpot)
			{
				vFallbackCandidates.push_back(AdjustCaptureCandidateToNav(vPosition));

				Vector vBestCandidate = vPosition;
				float flBestScore = -1.0f;
				for (const auto& vCandidate : vFallbackCandidates)
				{
					const float flScore = ClosestTeammateDistance(vCandidate);
					if (flScore > flBestScore)
					{
						flBestScore = flScore;
						vBestCandidate = vCandidate;
					}
				}
				m_vCurrentCaptureSpot = vBestCandidate;
			}
		}

		vAdjustedPos = *m_vCurrentCaptureSpot;
	}

	if (m_vCurrentCaptureSpot)
		ClaimCaptureSpot(*m_vCurrentCaptureSpot, iControlPointIdx);
	else
		ReleaseCaptureSpotClaim();

	if (vLocalOrigin.DistTo(vAdjustedPos) <= 150.0f
		&& std::fabs(vAdjustedPos.z - vLocalOrigin.z) <= 48.0f)
		vAdjustedPos.z = vLocalOrigin.z;

	const bool bVerticallyReached = pCaptureTrigger
		? IsInsideCaptureTrigger(pCaptureTrigger, vLocalOrigin)
		: std::fabs(vAdjustedPos.z - vLocalOrigin.z) <= 72.0f;
	constexpr float flArrivedDistSq = 45.0f * 45.0f;
	if (bVerticallyReached
		&& Vector2D(vAdjustedPos.x - vLocalOrigin.x, vAdjustedPos.y - vLocalOrigin.y).LengthSqr() <= flArrivedDistSq)
	{
		std::pair<int, Vector> tVerify;
		if (!F::CPController.GetClosestControlPointInfo(vLocalOrigin, iOurTeam, tVerify) || tVerify.first != iControlPointIdx)
		{
			m_vCurrentCaptureSpot.reset();
			ReleaseCaptureSpotClaim();
			return false;
		}

		m_bOverwriteCapture = true;
		return false;
	}

	vOut = vAdjustedPos;
	return true;
}

bool CNavBotCapture::GetStagedPointGoal(CTFPlayer* pLocal, int iOurTeam, Vector& vOut)
{
	const Vector vLocalOrigin = pLocal->GetAbsOrigin();
	std::pair<int, Vector> tPoint;
	if (!F::CPController.GetClosestControlPointInfo(vLocalOrigin, iOurTeam, tPoint, true))
		return false;

	if (F::CPController.IsPointUseable(tPoint.first, iOurTeam))
		return GetControlPointGoal(vLocalOrigin, iOurTeam, vOut);

	m_sCaptureStatus = L"Wait";
	constexpr float flStageDistance = 350.f;
	Vector vStage = tPoint.second;
	Vector vSpawn;
	if (ObjectiveUtils::GetTeamSpawnCenter(iOurTeam, vSpawn))
	{
		Vector vDir = vSpawn - tPoint.second;
		vDir.z = 0.f;
		if (vDir.Length() > 1.f)
		{
			vDir.Normalize();
			vStage += vDir * flStageDistance;
		}
	}
	vStage = ObjectiveUtils::AdjustPosToNav(vStage);

	if (vLocalOrigin.DistTo2D(vStage) <= 120.f
		&& std::fabs(vStage.z - vLocalOrigin.z) <= 96.f)
	{
		m_bOverwriteCapture = true;
		m_bWalkTo = false;
		return false;
	}

	vOut = vStage;
	return true;
}

bool CNavBotCapture::GetPlayerDestructionGoal(CTFPlayer* pLocal, Vector& vOut)
{
	PDGoal_t tGoal;
	if (!F::PDController.GetGoal(pLocal, true, tGoal))
		return false;

	vOut = tGoal.m_vPos;
	const Vector vLocalOrigin = pLocal->GetAbsOrigin();
	switch (tGoal.m_eKind)
	{
	case PDGoalEnum::Deliver:
		m_sCaptureStatus = L"Deliver";
		if (F::PDController.GetZoneAt(vLocalOrigin, pLocal->m_iTeamNum()))
		{
			m_bOverwriteCapture = true;
			m_bWalkTo = true;
		}
		break;
	case PDGoalEnum::Collect:
		m_sCaptureStatus = L"Collect";
		break;
	case PDGoalEnum::Hunt:
		m_sCaptureStatus = L"Leader";
		break;
	default:
		m_sCaptureStatus = L"Escort";
		if (vLocalOrigin.DistTo(vOut) <= 250.f)
		{
			m_bOverwriteCapture = true;
			m_bWalkTo = false;
		}
		break;
	}
	return true;
}

bool CNavBotCapture::GetRobotDestructionGoal(CTFPlayer* pLocal, Vector& vOut)
{
	RDGoal_t tGoal;
	if (!F::RDController.GetGoal(pLocal, true, tGoal))
		return false;

	vOut = tGoal.m_vPos;
	const Vector vLocalOrigin = pLocal->GetAbsOrigin();
	switch (tGoal.m_eKind)
	{
	case RDGoalEnum::Deliver:
		m_sCaptureStatus = L"Deliver";
		if (F::RDController.GetZoneAt(vLocalOrigin, pLocal->m_iTeamNum()))
		{
			m_bOverwriteCapture = true;
			m_bWalkTo = true;
		}
		break;
	case RDGoalEnum::Collect:
		m_sCaptureStatus = L"Collect";
		break;
	default:
		m_sCaptureStatus = L"Robot";
		if (vLocalOrigin.DistTo(vOut) <= 300.f)
		{
			m_bOverwriteCapture = true;
			m_bWalkTo = false;
		}
		break;
	}
	return true;
}

bool CNavBotCapture::GetDoomsdayGoal(CTFPlayer* pLocal, Vector& vOut)
{
	if (!F::DoomsdayController.GetGoal(vOut))
		return false;

	m_sCaptureStatus = F::DoomsdayController.m_sDoomsdayStatus;
	if (m_sCaptureStatus == L"Rocket")
	{
		Vector vZoneCenter{};
		for (auto pEntity : H::Entities.GetGroup(EntityEnum::WorldObjective))
		{
			if (!pEntity || !pEntity->IsCaptureZone())
				continue;

			const Vector vOrigin = pEntity->GetAbsOrigin();
			const Vector vMins = vOrigin + pEntity->m_vecMins();
			const Vector vMaxs = vOrigin + pEntity->m_vecMaxs();
			if (vMaxs.x <= vMins.x + 1.f || vMaxs.y <= vMins.y + 1.f)
				continue;
			vZoneCenter = (vMins + vMaxs) * 0.5f;
			break;
		}

		if (!vZoneCenter.IsZero())
		{
			const Vector vLocal = pLocal->GetAbsOrigin();
			const float flDistToZone = Vector2D(vLocal.x - vZoneCenter.x, vLocal.y - vZoneCenter.y).Length();

			Vector vApproach{};
			if (auto pArea = F::NavEngine.FindClosestNavArea(Vector(vZoneCenter.x, vZoneCenter.y, vLocal.z), false))
			{
				vApproach = pArea->GetNearestPoint(vZoneCenter.Get2D());
				vApproach.z = pArea->GetZ(vApproach.x, vApproach.y);
			}
			const float flDistToApproach = vApproach.IsZero() ? FLT_MAX
				: Vector2D(vLocal.x - vApproach.x, vLocal.y - vApproach.y).Length();

			// The rocket lift is not part of the static nav mesh. Approach the
			// nearest walkable edge, then walk directly onto the capture footprint
			// and hold there while the elevator rises.
			if (flDistToZone <= 100.f || flDistToApproach <= 56.f)
			{
				vOut = { vZoneCenter.x, vZoneCenter.y, vLocal.z };
				m_bOverwriteCapture = true;
				m_bWalkTo = flDistToZone > 20.f;
				return true;
			}
			if (!vApproach.IsZero())
			{
				vOut = vApproach;
				return true;
			}
		}
	}
	if (m_sCaptureStatus != L"Assist")
		return true;

	auto pFlag = F::DoomsdayController.GetFlag();
	const int iCarrierIdx = pFlag ? F::FlagController.GetCarrier(pFlag) : -1;
	if (iCarrierIdx == -1 || !F::BotUtils.ShouldAssist(pLocal, iCarrierIdx))
		return false;

	auto pCarrier = I::ClientEntityList->GetClientEntity(iCarrierIdx);
	if (!pCarrier || pCarrier->IsDormant())
		return false;

	const Vector vCarrierPos = pCarrier->GetAbsOrigin();
	Vector vRocket;
	if (!F::DoomsdayController.GetCapturePos(vRocket))
	{
		vOut = vCarrierPos - Vector(40.f, 40.f, 0.f);
		return true;
	}

	Vector vCarrierToRocket = vRocket - vCarrierPos;
	if (const float flLength = vCarrierToRocket.Length(); flLength > 0.001f)
		vCarrierToRocket /= flLength;

	Vector vSide = vCarrierToRocket.Cross(Vector(0, 0, 1));
	if (const float flLength = vSide.Length(); flLength > 0.001f)
		vSide /= flLength;

	vOut = vCarrierPos + vCarrierToRocket * -80.0f - vSide * 60.0f;
	return true;
}

bool CNavBotCapture::GetPasstimeGoal(CTFPlayer* pLocal, int iOurTeam, int iEnemyTeam, Vector& vOut)
{
	m_sCaptureStatus = L"";

	if (!F::PasstimeController.GetBall())
		return false;

	const int iCarrierIdx = F::PasstimeController.GetCarrier();
	if (pLocal->m_bHasPasstimeBall() || iCarrierIdx == pLocal->entindex())
	{
		PasstimeGoalInfo tGoal = {};
		if (!F::PasstimeController.GetGoalInfo(iOurTeam, pLocal->GetAbsOrigin(), tGoal) || !F::PasstimeController.IsEndzoneGoal(tGoal.m_iGoalType))
			return false;

		m_sCaptureStatus = L"Goal";
		vOut = tGoal.m_vOrigin;
		if (F::PasstimeController.IsPointInGoal(tGoal, pLocal->GetAbsOrigin()))
		{
			m_bOverwriteCapture = true;
			m_bWalkTo = true;
		}
		return true;
	}

	if (iCarrierIdx > 0)
	{
		auto pCarrierEnt = I::ClientEntityList->GetClientEntity(iCarrierIdx);
		auto pCarrier = pCarrierEnt ? pCarrierEnt->As<CTFPlayer>() : nullptr;
		if (!pCarrier || pCarrier->IsDormant() || !pCarrier->IsAlive())
			return false;

		const Vector vCarrierPos = pCarrier->GetAbsOrigin();
		if (pCarrier->m_iTeamNum() == iOurTeam)
		{
			if (!F::BotUtils.ShouldAssist(pLocal, iCarrierIdx))
				return false;

			Vector vGoalPos = {};
			Vector vDir = {};
			if (!F::PasstimeController.GetGoalPos(iOurTeam, vCarrierPos, vGoalPos) || (vDir = vGoalPos - vCarrierPos).Normalize() <= 0.01f)
			{
				m_sCaptureStatus = L"Assist";
				vOut = vCarrierPos;
				return true;
			}

			Vector vSide = vDir.Cross(Vector(0, 0, 1));
			vSide.Normalize();

			const bool bTargetedForPass = pLocal->m_bIsTargetedForPasstimePass();
			float flForward = bTargetedForPass ? 180.f : -70.f;
			const float flSide = bTargetedForPass ? 60.f : 85.f;
			const float flMaxPassRange = F::PasstimeController.GetMaxPassRange();
			if (flForward > 0.f && flMaxPassRange != FLT_MAX)
				flForward = std::min(flForward, flMaxPassRange * 0.65f);

			m_sCaptureStatus = bTargetedForPass ? L"Pass" : L"Assist";
			vOut = vCarrierPos + vDir * flForward + vSide * flSide;
			return true;
		}

		Vector vEnemyGoal = {};
		if (F::PasstimeController.GetGoalPos(iEnemyTeam, vCarrierPos, vEnemyGoal) && vCarrierPos.DistTo(vEnemyGoal) <= 850.f)
		{
			m_sCaptureStatus = L"Defend";
			vOut = vEnemyGoal;
			return true;
		}

		m_sCaptureStatus = L"Carrier";
		vOut = vCarrierPos;
		return true;
	}

	if (!F::PasstimeController.GetBallPos(vOut))
		return false;

	m_sCaptureStatus = L"Ball";
	return true;
}

void CNavBotCapture::ClaimCaptureSpot(const Vector& vSpot, int iPointIdx)
{
#ifdef TEXTMODE
	const std::optional<int> oPreviousIndex = m_iCurrentCapturePointIdx;
	if (iPointIdx >= 0)
	{
		const bool bChangedPoint = !oPreviousIndex || *oPreviousIndex != iPointIdx;
		const bool bChangedSpot = !m_vLastClaimedCaptureSpot || m_vLastClaimedCaptureSpot->DistToSqr(vSpot) > 1.0f;
		if (bChangedPoint && oPreviousIndex)
			F::NamedPipe.AnnounceCaptureSpotRelease(SDK::GetLevelName(), *oPreviousIndex);
		if (bChangedPoint || bChangedSpot || m_tCaptureClaimRefresh.Run(0.6f))
		{
			F::NamedPipe.AnnounceCaptureSpotClaim(SDK::GetLevelName(), iPointIdx, vSpot, 1.5f);
			m_tCaptureClaimRefresh.Update();
		}
	}
#endif
	m_vLastClaimedCaptureSpot = vSpot;
	m_iCurrentCapturePointIdx = iPointIdx;
}

void CNavBotCapture::ReleaseCaptureSpotClaim()
{
	const bool bHadClaim = m_iCurrentCapturePointIdx.has_value() || m_vLastClaimedCaptureSpot.has_value();
#ifdef TEXTMODE
	if (m_iCurrentCapturePointIdx)
		F::NamedPipe.AnnounceCaptureSpotRelease(SDK::GetLevelName(), *m_iCurrentCapturePointIdx);
#endif
	m_vLastClaimedCaptureSpot.reset();
	m_iCurrentCapturePointIdx.reset();
	if (bHadClaim)
		m_tCaptureClaimRefresh -= 10.f;
}

bool CNavBotCapture::GetCachedGoal(CTFPlayer* pLocal, bool (CNavBotCapture::*pfnGoal)(CTFPlayer*, Vector&), Vector& vOut)
{
	if (m_tPlanRefresh.Run(0.5f))
	{
		Vector vTarget = {};
		m_tCachedPlan = {};
		m_tCachedPlan.m_bGotTarget = (this->*pfnGoal)(pLocal, vTarget);
		m_tCachedPlan.m_vTarget = vTarget;
		m_tCachedPlan.m_bOverwrite = m_bOverwriteCapture;
		m_tCachedPlan.m_bWalkTo = m_bWalkTo;
		m_tCachedPlan.m_sStatus = m_sCaptureStatus;
	}
	else
	{
		m_bOverwriteCapture = m_tCachedPlan.m_bOverwrite;
		m_bWalkTo = m_tCachedPlan.m_bWalkTo;
		m_sCaptureStatus = m_tCachedPlan.m_sStatus;
	}

	vOut = m_tCachedPlan.m_vTarget;
	return m_tCachedPlan.m_bGotTarget;
}

bool CNavBotCapture::GetObjectiveGoal(CTFPlayer* pLocal, int iOurTeam, int iEnemyTeam, Vector& vOut, CBaseEntity*& pPlatform)
{
	const Vector vLocalOrigin = pLocal->GetAbsOrigin();
	const auto& tObjectives = F::GameObjectiveController;

	if (tObjectives.m_bZombieInfection)
		return GetZombieInfectionGoal(vOut);

	switch (tObjectives.m_eGameMode)
	{
	case TF_GAMETYPE_CTF:
		return GetCtfGoal(pLocal, iOurTeam, iEnemyTeam, vOut);
	case TF_GAMETYPE_CP:
	case TF_GAMETYPE_ARENA:
		return GetStagedPointGoal(pLocal, iOurTeam, vOut);
	case TF_GAMETYPE_ESCORT:
		if (tObjectives.m_bTugOfWar)
			return GetTugOfWarGoal(pLocal, iOurTeam, vOut);
		if (tObjectives.m_bPayloadHybrid)
		{
			if (GetStagedPointGoal(pLocal, iOurTeam, vOut) || m_bOverwriteCapture)
				return true;
		}
		return GetPayloadGoal(pLocal->GetRefEHandle(), vLocalOrigin, iOurTeam, vOut, pPlatform)
			|| (!F::PLController.HasPayloads() && GetControlPointGoal(vLocalOrigin, iOurTeam, vOut));
	case TF_GAMETYPE_PASSTIME:
		return GetPasstimeGoal(pLocal, iOurTeam, iEnemyTeam, vOut);
	case TF_GAMETYPE_PD:
		return GetCachedGoal(pLocal, &CNavBotCapture::GetPlayerDestructionGoal, vOut)
			|| GetControlPointGoal(vLocalOrigin, iOurTeam, vOut);
	case TF_GAMETYPE_RD:
		return GetCachedGoal(pLocal, &CNavBotCapture::GetRobotDestructionGoal, vOut);
	default:
		return tObjectives.m_bDoomsday ? GetDoomsdayGoal(pLocal, vOut)
			: GetControlPointGoal(vLocalOrigin, iOurTeam, vOut);
	}
}

void CNavBotCapture::LookAtObjective(CUserCmd* pCmd, CTFPlayer* pLocal, const Vec3& vTarget, bool bTargetValid)
{
	if (G::Attacking == 1)
		return;

	const auto eLook = Vars::Misc::Movement::NavEngine::LookAtPath.Value;
	const bool bSilent = eLook == Vars::Misc::Movement::NavEngine::LookAtPathEnum::Silent || eLook == Vars::Misc::Movement::NavEngine::LookAtPathEnum::LegitSilent;
	const bool bLegit = eLook == Vars::Misc::Movement::NavEngine::LookAtPathEnum::Legit || eLook == Vars::Misc::Movement::NavEngine::LookAtPathEnum::LegitSilent;

	if (eLook == Vars::Misc::Movement::NavEngine::LookAtPathEnum::Off || (bSilent && G::AntiAim))
	{
		F::BotUtils.InvalidateLLAP();
		return;
	}

	if (bLegit)
		F::BotUtils.LookLegit(pLocal, pCmd, bTargetValid ? vTarget : Vec3{}, bSilent);
	else if (bTargetValid)
	{
		F::BotUtils.InvalidateLLAP();
		F::BotUtils.LookAtPath(pCmd, Vec2(vTarget.x, vTarget.y), pLocal->GetEyePosition(), bSilent);
	}
	else
		F::BotUtils.InvalidateLLAP();
}

void CNavBotCapture::HoldObjective(CUserCmd* pCmd, CTFPlayer* pLocal, const Vector& vTarget)
{
	if (F::NavEngine.IsPathing())
		F::NavEngine.CancelPath();

	if (m_bWalkTo)
	{
		LookAtObjective(pCmd, pLocal, vTarget, true);
		SDK::WalkTo(pCmd, pLocal, vTarget);
	}
	else
		LookAtObjective(pCmd, pLocal, {}, false);
}

void CNavBotCapture::SteerPayloadRide(CUserCmd* pCmd, CTFPlayer* pLocal, CBaseEntity* pPlatform)
{
	ICollideable* pCol = pPlatform->GetCollideable();
	if (!pCol)
	{
		ResetPayloadRideController();
		pCmd->forwardmove = 0;
		pCmd->sidemove = 0;
		return;
	}

	const matrix3x4& mat = pCol->CollisionToWorldTransform();
	const Vector vMins = pCol->OBBMins();
	const Vector vMaxs = pCol->OBBMaxs();
	const Vector vLocal = PayloadWorldToLocal(mat, pLocal->GetAbsOrigin());
	const float flTargetX = (vMins.x + vMaxs.x) * 0.5f;
	const float flTargetY = (vMins.y + vMaxs.y) * 0.5f;
	const float flErrX = flTargetX - vLocal.x;
	const float flErrY = flTargetY - vLocal.y;

	constexpr float kDeadStart = 8.f;
	constexpr float kDeadStop = 2.5f;
	if (!m_tPayloadRide.m_bLongActive && std::fabs(flErrX) > kDeadStart)
		m_tPayloadRide.m_bLongActive = true;
	else if (m_tPayloadRide.m_bLongActive && std::fabs(flErrX) < kDeadStop)
		m_tPayloadRide.m_bLongActive = false;
	if (!m_tPayloadRide.m_bLatActive && std::fabs(flErrY) > kDeadStart)
		m_tPayloadRide.m_bLatActive = true;
	else if (m_tPayloadRide.m_bLatActive && std::fabs(flErrY) < kDeadStop)
		m_tPayloadRide.m_bLatActive = false;

	const float flDt = std::max(I::GlobalVars ? I::GlobalVars->interval_per_tick : 0.015f, 0.001f);
	float flRawRateX = 0.f, flRawRateY = 0.f;
	if (m_tPayloadRide.m_bSeeded)
	{
		flRawRateX = (flErrX - m_tPayloadRide.m_flPrevErrX) / flDt;
		flRawRateY = (flErrY - m_tPayloadRide.m_flPrevErrY) / flDt;
	}
	m_tPayloadRide.m_bSeeded = true;
	const float flAlpha = std::clamp(flDt / 0.06f, 0.12f, 1.f);
	m_tPayloadRide.m_flErrRateX += (flRawRateX - m_tPayloadRide.m_flErrRateX) * flAlpha;
	m_tPayloadRide.m_flErrRateY += (flRawRateY - m_tPayloadRide.m_flErrRateY) * flAlpha;
	m_tPayloadRide.m_flPrevErrX = flErrX;
	m_tPayloadRide.m_flPrevErrY = flErrY;
	m_tPayloadRide.m_flErrX = flErrX;
	m_tPayloadRide.m_flErrY = flErrY;

	constexpr float kP = 1.8f;
	constexpr float kD = 0.16f;
	constexpr float kMaxCorrectionSpeed = 160.f;
	constexpr float kMinCorrectionSpeed = 10.f;
	float flCmdX = m_tPayloadRide.m_bLongActive
		? std::clamp(kP * flErrX + kD * m_tPayloadRide.m_flErrRateX, -kMaxCorrectionSpeed, kMaxCorrectionSpeed) : 0.f;
	float flCmdY = m_tPayloadRide.m_bLatActive
		? std::clamp(kP * flErrY + kD * m_tPayloadRide.m_flErrRateY, -kMaxCorrectionSpeed, kMaxCorrectionSpeed) : 0.f;
	if (std::fabs(flCmdX) < kMinCorrectionSpeed) flCmdX = 0.f;
	if (std::fabs(flCmdY) < kMinCorrectionSpeed) flCmdY = 0.f;

	auto fTrackDirection = [](float flCmd, int& iDir, int& iReversals)
	{
		const int iSign = flCmd > 5.f ? 1 : (flCmd < -5.f ? -1 : 0);
		if (!iSign)
			return;
		if (iDir && iSign != iDir)
			++iReversals;
		iDir = iSign;
	};
	fTrackDirection(flCmdX, m_tPayloadRide.m_iDirX, m_tPayloadRide.m_iReversals);
	fTrackDirection(flCmdY, m_tPayloadRide.m_iDirY, m_tPayloadRide.m_iReversals);

	Vector vAxisX = { mat[0][0], mat[1][0], 0.f };
	Vector vAxisY = { mat[0][1], mat[1][1], 0.f };
	auto fNormalize2D = [](Vector& v)
	{
		const float flLen = v.Length2D();
		if (flLen > 1e-4f)
			v /= flLen;
		else
			v = {};
	};
	fNormalize2D(vAxisX);
	fNormalize2D(vAxisY);
	Vector vWorld = vAxisX * flCmdX + vAxisY * flCmdY;
	float flSpeed = vWorld.Length2D();
	if (flSpeed > kMaxCorrectionSpeed)
	{
		vWorld *= kMaxCorrectionSpeed / flSpeed;
		flSpeed = kMaxCorrectionSpeed;
	}
	// Travel owns optional path-facing; lateral corrections never set the view.
	if (!m_tPayloadRide.m_vTravel.IsZero() && !F::BotUtils.IsLegitAimActive() && !G::AntiAim && !G::Attacking)
		LookAtObjective(pCmd, pLocal, pLocal->GetEyePosition() + m_tPayloadRide.m_vTravel * 256.f, true);
	m_tPayloadRide.m_flViewYaw = pCmd->viewangles.y;
	m_tPayloadRide.m_flCommandSpeed = flSpeed < kMinCorrectionSpeed ? 0.f : flSpeed;
	if (flSpeed < kMinCorrectionSpeed)
	{
		pCmd->forwardmove = 0;
		pCmd->sidemove = 0;
		return;
	}

	Vec3 vForward{}, vRight{};
	Math::AngleVectors(Vec3{ 0.f, pCmd->viewangles.y, 0.f }, &vForward, &vRight, nullptr);
	pCmd->forwardmove = std::clamp(float(vWorld.Dot(vForward)), -450.f, 450.f);
	pCmd->sidemove = std::clamp(float(vWorld.Dot(vRight)), -450.f, 450.f);
}

bool CNavBotCapture::Run(CUserCmd* pCmd, CTFPlayer* pLocal, CTFWeaponBase* pWeapon)
{
	if (!pCmd || !pLocal || !pLocal->IsAlive() || !CanCaptureObjective() || !m_tCaptureTimer.Check(2.f)
		|| F::NavEngine.m_eCurrentPriority > PriorityListEnum::Capture)
	{
		m_tPayloadRide = {};
		return false;
	}
	if (m_tPayloadRide.m_uPlatformHandle && m_tPayloadRide.m_iLastTick != I::GlobalVars->tickcount - 1
		&& m_tPayloadRide.m_iLastTick != I::GlobalVars->tickcount)
		m_tPayloadRide = {};

	const int iOurTeam = pLocal->m_iTeamNum();
	const int iEnemyTeam = iOurTeam == TF_TEAM_BLUE ? TF_TEAM_RED : TF_TEAM_BLUE;
	m_bOverwriteCapture = false;
	m_bWalkTo = false;

	Vector vTarget = {};
	CBaseEntity* pPlatform = nullptr;
	const bool bGotTarget = GetObjectiveGoal(pLocal, iOurTeam, iEnemyTeam, vTarget, pPlatform);
	if (!pPlatform && m_tPayloadRide.m_uPlatformHandle)
	{
		m_tPayloadRide = {};
		F::NavEngine.CancelPathIf(PriorityListEnum::Capture);
	}
	if (pPlatform && m_tPayloadRide.m_bSupported)
	{
		if (F::NavEngine.IsPathing()) F::NavEngine.CancelPath();
		SteerPayloadRide(pCmd, pLocal, pPlatform);
		return true;
	}

	if (m_bOverwriteCapture)
	{
		HoldObjective(pCmd, pLocal, vTarget);
		return true;
	}

	if (!bGotTarget)
	{
		m_tCaptureTimer.Update();
		return false;
	}

	m_vDebugTarget = vTarget;
	m_flDebugTargetExpire = I::GlobalVars->curtime + 2.1f;

	const bool bPasstimeCarrier = F::GameObjectiveController.m_eGameMode == TF_GAMETYPE_PASSTIME && pLocal->m_bHasPasstimeBall();
	if (bPasstimeCarrier && pWeapon && pWeapon->GetWeaponID() == TF_WEAPON_PASSTIME_GUN
		&& F::AimbotProjectile.AimPasstimePass(pLocal, pWeapon, pCmd))
	{
		if (F::NavEngine.IsPathing())
			F::NavEngine.CancelPath();
		return true;
	}

	const bool capturing = F::NavEngine.IsPathingFor(PriorityListEnum::Capture);
	if (capturing)
	{
		// A fallback to ground near a cart must still retarget as the cart moves.
		if (pPlatform && F::NavEngine.ActiveDestinationHandle() == m_tPayloadRide.m_uPlatformHandle)
			return true;
		const float threshold = bPasstimeCarrier ? 180.f : 16.f;
		if (vTarget.DistToSqr(m_vPreviousTarget) <= threshold * threshold)
			return true;
	}
	if (!NavPathOptions::NavTo(vTarget, PriorityListEnum::Capture, true, false, pPlatform && capturing))
	{
		if (Vars::Debug::Logging.Value)
			SDK::Output("NavBotCapture", std::format("NavTo failed for capture target ({})", SDK::ConvertWideToUTF8(m_sCaptureStatus)).c_str(), { 255, 100, 100 }, OUTPUT_CONSOLE | OUTPUT_DEBUG);
		m_tCaptureTimer.Update();
		return false;
	}

	m_vPreviousTarget = vTarget;
	return true;
}

void CNavBotCapture::Reset()
{
	m_vCurrentCaptureSpot.reset();
	m_vCurrentCaptureCenter.reset();
	ReleaseCaptureSpotClaim();
	m_tCachedPlan = {};
	m_vPreviousTarget = {};
	m_vDebugTarget = {};
	m_flDebugTargetExpire = 0.f;
	m_tPlanRefresh -= 10.f;
	m_tPayloadRide = {};
}
