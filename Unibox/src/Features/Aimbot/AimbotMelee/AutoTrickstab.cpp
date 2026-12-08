#include "AutoTrickstab.h"
#include "AimbotMelee.h"
#include "CombatTelemetry.h"
#include "../../../Utils/Profiler/Profiler.h"

#include "../AimbotGlobal/AimbotGlobal.h"
#include "../../Simulation/MovementSimulation/MovementSimulation.h"
#include "../../Ticks/Ticks.h"
#include "../../Misc/Misc.h"
#include "../../Backtrack/Backtrack.h"
#include "../../AntiCheatCompatibility/AntiCheatCompatibility.h"

#define TRICKSTAB_SCORE_DIST 120.f
#define TRICKSTAB_YAW_W 0.7f
#define TRICKSTAB_DIST_W 0.3f
#define TRICKSTAB_EXTENSION 450.f
#define TRICKSTAB_STAIRSTAB_H 82.f
#define TRICKSTAB_MANUAL_THRESH 100.f
#define TRICKSTAB_ACQUIRE_RANGE 500.f
#define TRICKSTAB_MINK_PAD 1.f
#define TRICKSTAB_DEG2RAD 0.0174532925f
#define TRICKSTAB_RAD2DEG 57.29578f
#define TRICKSTAB_MOVE_SPEED 450.f
#define TRICKSTAB_PLAN_FLOOR 14
#define TRICKSTAB_HIST_DEPTH 4

static float TrickstabYaw(const Vec3& vFrom, const Vec3& vTo)
{
	return atan2f(vTo.y - vFrom.y, vTo.x - vFrom.x) * TRICKSTAB_RAD2DEG;
}

static float TrickstabNorm(float flAngle)
{
	while (flAngle > 180.f) flAngle -= 360.f;
	while (flAngle < -180.f) flAngle += 360.f;
	return flAngle;
}

static Vec3 TrickstabCoastProbe(const MoveStorage& tStorage)
{
	MoveStorage tProbe = tStorage;
	tProbe.m_MoveData.m_flForwardMove = 0.f;
	tProbe.m_MoveData.m_flSideMove = 0.f;
	tProbe.m_MoveData.m_flUpMove = 0.f;
	F::MoveSim.RunTick(tProbe, false);
	return tProbe.m_MoveData.m_vecAbsOrigin;
}

static Vec3 TrickstabSteerDir(const Vec3& vCoastPos, const Vec3& vDest, const Vec3& vFoe, float flR, int iSide, float flSpeed, Vec3& vLastDir, int& iTanSide)
{
	Vec3 vAimD = vDest - vCoastPos;
	vAimD.z = 0.f;
	const float flDL = vAimD.Length2D();
	Vec3 vBase = (flDL >= 1.f) ? vAimD * (1.f / flDL) : vLastDir;
	if (vBase.Length2D() >= 0.5f && flDL >= 1.f)
		vLastDir = vBase;

	const float flRS = flR + flSpeed * 0.06f;
	Vec3 vCF = vFoe - vCoastPos;
	vCF.z = 0.f;
	const float flD = vCF.Length2D();
	bool bCut = false;
	if (flDL >= 1.f && flD > 1.f)
	{
		const float flT = std::clamp((vCF.x * vAimD.x + vCF.y * vAimD.y) / (flDL * flDL), 0.f, 1.f);
		const float flCX = vCoastPos.x + vAimD.x * flT - vFoe.x;
		const float flCY = vCoastPos.y + vAimD.y * flT - vFoe.y;
		bCut = (flCX * flCX + flCY * flCY) < flRS * flRS;
	}

	Vec3 vAim = vDest + vBase * TRICKSTAB_EXTENSION;
	if (flD <= flR && flD >= 1.f)
	{
		const Vec3 vOut = vCF * (-1.f / flD);
		vLastDir = vOut;
		vAim = vCoastPos + vOut * TRICKSTAB_EXTENSION;
	}
	else if (bCut && flD > flRS)
	{
		const Vec3 vU = vCF * (1.f / flD);
		const float flA = asinf(std::clamp(flRS / flD, 0.f, 1.f));
		const float flC = cosf(flA), flS = sinf(flA);
		const Vec3 vT1 = { vU.x * flC - vU.y * flS, vU.x * flS + vU.y * flC, 0.f };
		const Vec3 vT2 = { vU.x * flC + vU.y * flS, -vU.x * flS + vU.y * flC, 0.f };
		const float flL = sqrtf(std::max(flD * flD - flRS * flRS, 1.f));
		const Vec3 vP1 = vCoastPos + vT1 * flL;
		const Vec3 vP2 = vCoastPos + vT2 * flL;
		int iWant = iSide;
		if (iWant == 0)
		{
			const float flCross = (vAimD.x * vCF.y - vAimD.y * vCF.x) / std::max(flDL * flD, 1.f);
			if (fabsf(flCross) > 0.05f || iTanSide == 0)
				iWant = (flCross >= 0.f) ? 1 : -1;
			else
				iWant = iTanSide;
		}
		iTanSide = iWant;
		const bool bTake1 = (((vP1.y - vFoe.y) < 0.f) ? -1 : 1) == iWant;
		const Vec3 vTDir = bTake1 ? vT1 : vT2;
		const Vec3 vTP = bTake1 ? vP1 : vP2;
		vLastDir = vTDir;
		vAim = vTP + vTDir * TRICKSTAB_EXTENSION;
	}

	Vec3 vOut = vAim - vCoastPos;
	vOut.z = 0.f;
	const float flL = vOut.Length2D();
	if (flL < 1.f)
		return vLastDir;
	return vOut * (1.f / flL);
}

static bool SimWalkTick(CTFPlayer* pLocal, CTFPlayer* pFoe, int iSide, const Vec3& vBackOff, const Vec3& vFarC,
	int iTicks, const std::vector<Vec3>& vFoePath, float flFoeYaw, float flFoeYawLive, bool bBreakHull, bool bDirect,
	const Vec3& vOMin, const Vec3& vOMax, const Vec3& vTMin, const Vec3& vTMax,
	std::vector<Vec3>& vPathOut, Vec3& vEndOut, Vec3& vLastDirOut)
{
	vPathOut.clear();
	vEndOut = {};
	vLastDirOut = {};
	if (!pLocal || iTicks <= 0 || vFoePath.empty())
		return false;

	MoveStorage tStorage = {};
	if (!F::MoveSim.Initialize(pLocal, tStorage, false, false, false))
		return false;

	const bool bPoseFoe = (pFoe != nullptr);
	const Vec3 vFoeOrgSave = bPoseFoe ? pFoe->m_vecOrigin() : Vec3{};

	auto& mv = tStorage.m_MoveData;
	const int iFoeN = int(vFoePath.size());
	Vec3 vFoeFwd = {};
	Math::AngleVectors({ 0.f, flFoeYaw, 0.f }, &vFoeFwd);
	vFoeFwd.Normalize2D();
	Vec3 vFoeFwdLive = {};
	Math::AngleVectors({ 0.f, flFoeYawLive, 0.f }, &vFoeFwdLive);
	vFoeFwdLive.Normalize2D();

	const float flFlankW = vOMax.y + vTMax.y + TRICKSTAB_MINK_PAD + 1.f;
	const float flClear = (vTMax.x - vOMin.x) + TRICKSTAB_MINK_PAD;
	const auto bHullIn = [&](const Vec3& vP, const Vec3& vFoeK) -> bool
	{
		const Vec3 vEMin = vFoeK + (vTMin - vOMax);
		const Vec3 vEMax = vFoeK + (vTMax - vOMin);
		return vP.x > vEMin.x && vP.x < vEMax.x
			&& vP.y > vEMin.y && vP.y < vEMax.y
			&& vP.z > vEMin.z && vP.z < vEMax.z;
	};

	const Vec3 vLocalOrgSave = pLocal->m_vecOrigin();
	if (bPoseFoe)
	{
		const int iUnstickCount = bDirect ? 1 : 2;
		for (int iF = 0; iF < iUnstickCount; iF++)
		{
			const Vec3 vFC = (iF == 0) ? pFoe->m_vecOrigin() : vFoePath[0];
			Vec3 vP = mv.m_vecAbsOrigin;
			const float flHX = (vTMax.x - vOMin.x) + TRICKSTAB_MINK_PAD + 2.f;
			const float flHY = (vTMax.y - vOMin.y) + TRICKSTAB_MINK_PAD + 2.f;
			const float flPenMinX = vP.x - (vFC.x - flHX);
			const float flPenMaxX = (vFC.x + flHX) - vP.x;
			const float flPenMinY = vP.y - (vFC.y - flHY);
			const float flPenMaxY = (vFC.y + flHY) - vP.y;
			if (flPenMinX <= 0.f || flPenMaxX <= 0.f || flPenMinY <= 0.f || flPenMaxY <= 0.f)
				continue;

			const float flEMinZ = vFC.z + (vTMin.z - vOMax.z);
			const float flEMaxZ = vFC.z + (vTMax.z - vOMin.z);
			if (vP.z <= flEMinZ || vP.z >= flEMaxZ)
				continue;

			if (flPenMinX <= flPenMaxX && flPenMinX <= flPenMinY && flPenMinX <= flPenMaxY)
				vP.x = vFC.x - flHX;
			else if (flPenMaxX <= flPenMinY && flPenMaxX <= flPenMaxY)
				vP.x = vFC.x + flHX;
			else if (flPenMinY <= flPenMaxY)
				vP.y = vFC.y - flHY;
			else
				vP.y = vFC.y + flHY;

			mv.m_vecAbsOrigin = vP;
			pLocal->SetAbsOrigin(pLocal->m_vecOrigin() = vP);
		}
	}

	bool bOut = !bHullIn(mv.m_vecAbsOrigin, vFoePath[0]);
	bool bOrbited = false;
	int iTanSide = 0;

	for (int i = 0; i < iTicks; i++)
	{
		if (tStorage.m_bFailed)
			break;

		const Vec3 vFoeK = (i < iFoeN) ? vFoePath[i] : vFoePath[iFoeN - 1];
		if (bPoseFoe && !bDirect)
			pFoe->SetAbsOrigin(pFoe->m_vecOrigin() = vFoeK);

		Vec3 vDest = vFoeK + vBackOff;
		{
			Vec3 vToFoe = vFoeK - mv.m_vecAbsOrigin;
			vToFoe.z = 0.f;
			const float flToLen = vToFoe.Length2D();
			const bool bHigh = fabsf(mv.m_vecAbsOrigin.z - vFoeK.z) >= TRICKSTAB_STAIRSTAB_H;
			bool bFrontal = false;
			if (iSide != 0 && !bHigh && flToLen > 1.f)
			{
				const Vec3 vAppN = vToFoe * (1.f / flToLen);
				if (vAppN.Dot(vFoeFwd) < -0.3f || vAppN.Dot(vFoeFwdLive) < -0.3f)
				{
					bFrontal = true;
					const Vec3 vRight = Vec3(vAppN.y, -vAppN.x, 0.f);
					vDest = vFoeK + vRight * (float(iSide) * flFlankW);
				}
			}

			if (!bFrontal && !bDirect && iSide != 0)
			{
				if (!bOrbited && (vDest - mv.m_vecAbsOrigin).Length2D() < 20.f)
					bOrbited = true;
				if (bOrbited)
					vDest = vFoeK + vFarC;
			}
		}

		const Vec3 vCoastPos = TrickstabCoastProbe(tStorage);
		Vec3 vDir = TrickstabSteerDir(vCoastPos, vDest, vFoeK, flClear, iSide, mv.m_vecVelocity.Length2D(), vLastDirOut, iTanSide);
		if (vDir.Length2D() < 0.5f)
			break;

		const float flYaw = atan2f(vDir.y, vDir.x) * TRICKSTAB_RAD2DEG;
		tStorage.m_flViewYaw = flYaw;
		mv.m_vecViewAngles = { 0.f, flYaw, 0.f };
		mv.m_flForwardMove = TRICKSTAB_MOVE_SPEED;
		mv.m_flSideMove = 0.f;
		mv.m_flUpMove = 0.f;

		if (Vars::Misc::Movement::AutoStrafe.Value == Vars::Misc::Movement::AutoStrafeEnum::WASD
			&& !tStorage.m_pPlayer->m_hGroundEntity() && mv.m_vecVelocity.Length2D() >= 1.f)
		{
			static auto sv_airaccelerate = H::ConVars.FindVar("sv_airaccelerate");
			const float flSpeed = mv.m_vecVelocity.Length2D();
			constexpr float flAirCap = 30.f;
			const float flAccel = sv_airaccelerate->GetFloat() * std::min(450.f, pLocal->m_flMaxspeed()) * TICK_INTERVAL * pLocal->m_surfaceFriction();
			if (flAccel > 0.f)
			{
				auto fTurnRate = [&](float flAngle)
				{
					const float flRad = Math::Deg2Rad(flAngle);
					const float flAdd = std::clamp(flAirCap - flSpeed * cosf(flRad), 0.f, flAccel);
					return Math::Rad2Deg(atan2f(flAdd * sinf(flRad), flSpeed + flAdd * cosf(flRad)));
				};
				const float flGainAngle = Math::Rad2Deg(acosf(std::clamp(std::max(flAirCap - flAccel, 0.f) / flSpeed, 0.f, 1.f)));
				const float flTurnAngle = Math::Rad2Deg(acosf(std::clamp(-flAccel / flSpeed, -1.f, 1.f)));
				const float flVelocityYaw = Math::Rad2Deg(atan2f(mv.m_vecVelocity.y, mv.m_vecVelocity.x));
				const float flDelta = Math::NormalizeAngle(flYaw - flVelocityYaw);

				float flAngle = flGainAngle;
				if (fabsf(flDelta) > fTurnRate(flGainAngle))
				{
					const float flRetrack = flGainAngle + (flTurnAngle - flGainAngle) * Vars::Misc::Movement::AutoStrafeRetrack.Value / 100.f;
					if (fTurnRate(flRetrack) <= fabsf(flDelta))
						flAngle = flRetrack;
				}
				const float flMove = Math::Deg2Rad(Math::NormalizeAngle(flVelocityYaw + (flDelta < 0.f ? -flAngle : flAngle) - flYaw));
				mv.m_flForwardMove = 450.f * cosf(flMove);
				mv.m_flSideMove = -450.f * sinf(flMove);
			}
		}

		F::MoveSim.RunTick(tStorage, true);
		if (bBreakHull)
		{
			if (bHullIn(mv.m_vecAbsOrigin, vFoeK))
			{
				if (bOut)
					break;
			}
			else
				bOut = true;
		}
	}

	pLocal->SetAbsOrigin(pLocal->m_vecOrigin() = vLocalOrgSave);
	if (bPoseFoe)
		pFoe->SetAbsOrigin(pFoe->m_vecOrigin() = vFoeOrgSave);

	vEndOut = mv.m_vecAbsOrigin;
	vPathOut = tStorage.m_vPath;
	return !tStorage.m_bFailed && int(vPathOut.size()) >= 2;
}

static bool SimWalkGhost(CTFPlayer* pLocal, const Vec3& vGoal, int iTicks, std::vector<Vec3>& vPathOut, Vec3& vEndOut, Vec3& vLastDirOut)
{
	vPathOut.clear();
	vEndOut = {};
	vLastDirOut = {};
	if (!pLocal || iTicks <= 0)
		return false;

	MoveStorage tStorage = {};
	if (!F::MoveSim.Initialize(pLocal, tStorage, false, false, false))
		return false;

	auto& mv = tStorage.m_MoveData;
	Vec3 vHoldDir = { 1.f, 0.f, 0.f };
	{
		Vec3 vInit = vGoal - mv.m_vecAbsOrigin;
		vInit.z = 0.f;
		const float flInitL = vInit.Length2D();
		if (flInitL >= 1.f)
			vHoldDir = vInit * (1.f / flInitL);
	}

	for (int i = 0; i < iTicks; i++)
	{
		if (tStorage.m_bFailed)
			break;

		Vec3 vTo = vGoal - mv.m_vecAbsOrigin;
		vTo.z = 0.f;
		const float flL = vTo.Length2D();
		const Vec3 vDir = (flL >= 1.f) ? (vTo * (1.f / flL)) : vHoldDir;
		vHoldDir = vDir;
		vLastDirOut = vDir;

		const float flYaw = atan2f(vDir.y, vDir.x) * TRICKSTAB_RAD2DEG;
		tStorage.m_flViewYaw = flYaw;
		mv.m_vecViewAngles = { 0.f, flYaw, 0.f };
		mv.m_flForwardMove = TRICKSTAB_MOVE_SPEED;
		mv.m_flSideMove = 0.f;
		mv.m_flUpMove = 0.f;

		F::MoveSim.RunTick(tStorage, true);
	}

	vEndOut = mv.m_vecAbsOrigin;
	vPathOut = tStorage.m_vPath;
	return !tStorage.m_bFailed && int(vPathOut.size()) >= 2;
}

bool CAutoTrickstab::SimDir(CTFPlayer* pLocal, float flYawDeg, int iTicks, const Vec3& vLeadPos, const Vec3& vOMin, const Vec3& vOMax, const Vec3& vTMin, const Vec3& vTMax, DirResult_t& tOut)
{
	tOut = DirResult_t();
	if (!pLocal || iTicks <= 0)
		return false;

	tOut.vDir = { cosf(flYawDeg * TRICKSTAB_DEG2RAD), sinf(flYawDeg * TRICKSTAB_DEG2RAD), 0.f };
	MoveStorage tStorage = {};
	if (!F::MoveSim.Initialize(pLocal, tStorage, false, false, false))
		return false;

	auto& mv = tStorage.m_MoveData;
	tStorage.m_flViewYaw = flYawDeg;
	mv.m_vecViewAngles = { 0.f, flYawDeg, 0.f };
	mv.m_flForwardMove = TRICKSTAB_MOVE_SPEED;
	mv.m_flSideMove = 0.f;
	mv.m_flUpMove = 0.f;

	const Vec3 vEMin = vLeadPos + (vTMin - vOMax);
	const Vec3 vEMax = vLeadPos + (vTMax - vOMin);
	for (int i = 0; i < iTicks; i++)
	{
		if (tStorage.m_bFailed)
			break;
		F::MoveSim.RunTick(tStorage);
		const Vec3& vP = mv.m_vecAbsOrigin;
		if (vP.x > vEMin.x && vP.x < vEMax.x
			&& vP.y > vEMin.y && vP.y < vEMax.y
			&& vP.z > vEMin.z && vP.z < vEMax.z)
			break;
	}

	tOut.vEnd = mv.m_vecAbsOrigin;
	tOut.vPath = tStorage.m_vPath;
	tOut.bValid = !tStorage.m_bFailed && int(tOut.vPath.size()) >= 2;
	return tOut.bValid;
}

bool CAutoTrickstab::ResolveNeutral(CTFPlayer* pLocal, int iTicks, Vec3& vOut)
{
	vOut = pLocal->m_vecOrigin();
	if (!pLocal || iTicks <= 0)
		return false;

	MoveStorage tStorage = {};
	if (!F::MoveSim.Initialize(pLocal, tStorage, false, false, false))
		return false;

	auto& mv = tStorage.m_MoveData;
	mv.m_flForwardMove = 0.f;
	mv.m_flSideMove = 0.f;
	mv.m_flUpMove = 0.f;
	for (int i = 0; i < iTicks; i++)
	{
		if (tStorage.m_bFailed)
			break;
		F::MoveSim.RunTick(tStorage);
	}

	vOut = mv.m_vecAbsOrigin;
	return !tStorage.m_bFailed;
}

float CAutoTrickstab::Wishdir(const Vec3& vResolved, const Vec3& vMyPos, const Vec3& vLeadPos, const Vec3& vCorner)
{
	Vec3 vTo = (vLeadPos + vCorner) - vMyPos;
	vTo.z = 0.f;
	const float flToLen = vTo.Length2D();
	const Vec3 vExt = (flToLen > 1.f) ? vTo * (1.f / flToLen) : Vec3(1.f, 0.f, 0.f);
	const Vec3 vD = (vLeadPos + vCorner) + vExt * TRICKSTAB_EXTENSION;
	const Vec3 vR = vD - vResolved;
	if (vR.Length2D() < 1.f)
		return TrickstabYaw(vMyPos, vLeadPos + vCorner);
	return atan2f(vR.y, vR.x) * TRICKSTAB_RAD2DEG;
}

bool CAutoTrickstab::StabAt(const Vec3& vSimEye, const Vec3& vFoePos, float flFoeYaw, float flFoeDeltaYaw, float flRange, const Vec3& vSwingMins, const Vec3& vSwingMaxs, CTFPlayer* pLocal, CTFPlayer* pTarget)
{
	const Vec3 vLocalCenter = vSimEye - pLocal->m_vecViewOffset() + (pLocal->m_vecMins() + pLocal->m_vecMaxs()) * 0.5f;
	const Vec3 vTargetCenter = vFoePos + (pTarget->m_vecMins() + pTarget->m_vecMaxs()) * 0.5f;
	Vec3 vToTarget = (vTargetCenter - vLocalCenter).To2D();
	const float flDist = vToTarget.Normalize2D();
	if (!std::isfinite(flDist) || flDist < 0.2974f)
		return false;

	const float flCompDist = PLAYER_ORIGIN_COMPRESSION / 2.f;
	const float flExtra = 2.f * flCompDist / flDist;

	const Vec3 vBoxMins = vFoePos + pTarget->m_vecMins();
	const Vec3 vBoxMaxs = vFoePos + pTarget->m_vecMaxs();
	const Vec3 vEpsilon = { 0.03125f, 0.03125f, 0.03125f };
	const Vec3 vClosestExp = vSimEye.Clamp(vBoxMins - vSwingMaxs + vEpsilon, vBoxMaxs - vSwingMins - vEpsilon);
	if ((vSimEye - vClosestExp).Length() > flRange)
		return false;

	const Vec3 vClosestBody = vSimEye.Clamp(vBoxMins, vBoxMaxs);
	const Vec3 vAimPoints[3] = { vTargetCenter, vClosestBody, vClosestExp };

	auto fTestAim = [&](const Vec3& vAimPos) -> bool
	{
		const Vec3 vAimAng = Math::CalcAngle(vSimEye, vAimPos);
		Vec3 vOwnerF;
		Math::AngleVectors(vAimAng, &vOwnerF);
		vOwnerF.Normalize2D();

		auto fTestYaw = [&](float flYawTest) -> bool
		{
			Vec3 vFoeF;
			Math::AngleVectors({ 0.f, flYawTest, 0.f }, &vFoeF);
			vFoeF.Normalize2D();
			return vToTarget.Dot(vFoeF) > 0.f + 0.0031f + flExtra
				&& vToTarget.Dot(vOwnerF) > 0.5f + flExtra
				&& vFoeF.Dot(vOwnerF) > -0.3f + 0.0031f;
		};

		if (!(Vars::Aimbot::Melee::BackstabFlags.Value & Vars::Aimbot::Melee::BackstabFlagsEnum::AccountPing))
		{
			if (!fTestYaw(flFoeYaw))
				return false;
		}
		else
		{
			if (Vars::Aimbot::Melee::BackstabFlags.Value & Vars::Aimbot::Melee::BackstabFlagsEnum::DoubleTest && !fTestYaw(flFoeYaw))
				return false;
			if (!fTestYaw(flFoeYaw + flFoeDeltaYaw))
				return false;
		}

		Vec3 vForward;
		Math::AngleVectors(vAimAng, &vForward);
		const Vec3 vTraceEnd = vSimEye + vForward * flRange;

		CTraceFilterHitscan filter(pLocal);
		CGameTrace trace = {};
		SDK::TraceHull(vSimEye, vTraceEnd, {}, {}, MASK_SOLID, &filter, &trace);
		if (trace.fraction < 1.f && trace.m_pEnt != pTarget)
		{
			SDK::TraceHull(vSimEye, vTraceEnd, vSwingMins, vSwingMaxs, MASK_SOLID, &filter, &trace);
			if (trace.fraction < 1.f && trace.m_pEnt != pTarget)
				return false;
		}
		return true;
	};

	const bool bCenterClose = (vSimEye - vClosestBody).Length() <= flRange;
	if (bCenterClose && fTestAim(vAimPoints[0]))
		return true;
	if (vClosestBody != vTargetCenter && (vSimEye - vClosestBody).Length() <= flRange && fTestAim(vAimPoints[1]))
		return true;
	if (vClosestExp != vClosestBody && fTestAim(vAimPoints[2]))
		return true;
	return false;
}

static bool TrickstabSegBlocked(const Vec3& vA, const Vec3& vB, const Vec3& vMin, const Vec3& vMax)
{
	if (vA.x > vMin.x && vA.x < vMax.x && vA.y > vMin.y && vA.y < vMax.y)
		return false;
	const Vec3 vD = vB - vA;
	float flT0 = 0.f, flT1 = 1.f;
	for (int iAxis = 0; iAxis < 2; iAxis++)
	{
		const float flO = (iAxis == 0) ? vA.x : vA.y;
		const float flD = (iAxis == 0) ? vD.x : vD.y;
		const float flMn = (iAxis == 0) ? vMin.x : vMin.y;
		const float flMx = (iAxis == 0) ? vMax.x : vMax.y;
		if (fabsf(flD) < 1e-8f)
		{
			if (flO <= flMn || flO >= flMx)
				return false;
		}
		else
		{
			float flTA = (flMn - flO) / flD, flTB = (flMx - flO) / flD;
			if (flTA > flTB)
				std::swap(flTA, flTB);
			flT0 = std::max(flT0, flTA);
			flT1 = std::min(flT1, flTB);
			if (flT0 > flT1)
				return false;
		}
	}
	return true;
}

static float TrickstabBehind(const Vec3& vHitPos, const Vec3& vHitFoe, float flFoeYaw)
{
	Vec3 vF;
	Math::AngleVectors({ 0.f, flFoeYaw, 0.f }, &vF);
	vF.Normalize2D();
	Vec3 vT = vHitFoe - vHitPos;
	vT.z = 0.f;
	const float flL = vT.Length2D();
	return (flL > 1.f) ? (vT * (1.f / flL)).Dot(vF) : -1.f;
}

float CAutoTrickstab::ScorePath(CTFPlayer* pLocal, CTFPlayer* pTarget, const std::vector<Vec3>& vPath, const std::vector<Vec3>& vFoePath,
	const Vec3& vLeadPos, const Vec3& vLeadEye, float flFoeYaw, float flFoeDeltaYaw, float flRange, const Vec3& vSwingMins, const Vec3& vSwingMaxs,
	Vec3& vHitPosOut, Vec3& vHitEyeOut, Vec3& vHitFoeOut, int& iHitTickOut, int& iHitCountOut, std::vector<char>& vHitsOut)
{
	float flBest = -1.f;
	vHitPosOut = {};
	vHitEyeOut = {};
	vHitFoeOut = {};
	iHitTickOut = -1;
	iHitCountOut = 0;
	vHitsOut.assign(vPath.size(), 0);
	const Vec3 vLocalEye = pLocal->m_vecViewOffset();

	for (size_t k = 0; k < vPath.size(); k++)
	{
		const Vec3 vEye = vPath[k] + vLocalEye;
		const Vec3 vFoe = (k < vFoePath.size()) ? vFoePath[k] : vPath[k];
		if (!StabAt(vEye, vFoe, flFoeYaw, flFoeDeltaYaw, flRange, vSwingMins, vSwingMaxs, pLocal, pTarget))
			continue;
		if (TrickstabBehind(vPath[k], vFoe, flFoeYaw) < 0.5f)
			continue;

		vHitsOut[k] = 1;
		iHitCountOut = 1;
		const float flSpyYaw = TrickstabYaw(vEye, vLeadEye);
		const float flYawDiff = fabsf(TrickstabNorm(flSpyYaw - flFoeYaw));
		const float flYawComp = std::max(0.f, 1.f - flYawDiff / 90.f);
		const float flDistComp = std::max(0.f, 1.f - (vPath[k] - vFoe).Length() / TRICKSTAB_SCORE_DIST);
		flBest = TRICKSTAB_YAW_W * flYawComp + TRICKSTAB_DIST_W * flDistComp;
		vHitPosOut = vPath[k];
		vHitEyeOut = vEye;
		vHitFoeOut = vFoe;
		iHitTickOut = int(k);
		break;
	}
	return flBest;
}

void CAutoTrickstab::PlantMoves(CTFPlayer* pLocal, CUserCmd* pCmd, const Vec3& vWishDir)
{
	if (!pLocal || !pCmd)
		return;

	const float flYaw = pCmd->viewangles.y * TRICKSTAB_DEG2RAD;
	const float flC = cosf(flYaw), flS = sinf(flYaw);
	const float flFwd = vWishDir.x * flC + vWishDir.y * flS;
	const float flSide = vWishDir.x * flS - vWishDir.y * flC;
	pCmd->forwardmove = std::clamp(flFwd * TRICKSTAB_MOVE_SPEED, -TRICKSTAB_MOVE_SPEED, TRICKSTAB_MOVE_SPEED);
	pCmd->sidemove = std::clamp(flSide * TRICKSTAB_MOVE_SPEED, -TRICKSTAB_MOVE_SPEED, TRICKSTAB_MOVE_SPEED);
	pCmd->buttons |= IN_FORWARD;

	if (Vars::Misc::Movement::AutoStrafe.Value != Vars::Misc::Movement::AutoStrafeEnum::Off)
		F::Misc.AutoStrafe(pLocal, pCmd);
}

void CAutoTrickstab::PlantStrafeOnly(CTFPlayer* pLocal, CUserCmd* pCmd, const Vec3& vWishDir)
{
	if (!pLocal || !pCmd)
		return;

	const float flYaw = pCmd->viewangles.y * TRICKSTAB_DEG2RAD;
	const float flC = cosf(flYaw), flS = sinf(flYaw);
	const float flSide = vWishDir.x * flS - vWishDir.y * flC;
	pCmd->sidemove = std::clamp(flSide * TRICKSTAB_MOVE_SPEED, -TRICKSTAB_MOVE_SPEED, TRICKSTAB_MOVE_SPEED);

	if (Vars::Misc::Movement::AutoStrafe.Value != Vars::Misc::Movement::AutoStrafeEnum::Off)
		F::Misc.AutoStrafe(pLocal, pCmd);
}

void CAutoTrickstab::Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	PERF_SCOPE("Melee.AutoTrickstab");
	m_bHasBest = false;
	m_bBestHittable = false;
	m_iTotalPoints = 0;
	m_iMinTicks = -1;

	if (!pLocal || !pWeapon || !pCmd || !pLocal->IsAlive()
		|| pWeapon->GetWeaponID() != TF_WEAPON_KNIFE
		|| !Vars::Aimbot::Melee::AutoTrickstab.Value
		|| F::AntiCheatCompatibility.Active())
	{
		m_bCommitting = false;
		m_iCommitLeft = 0;
		m_iBonusLeft = 0;
		return;
	}

	static int s_iCommitEnt = -1;
	static std::vector<Vec3> s_vCommitPath;
	static int s_iCommitLen = 0;
	static bool s_bCommitOld = false;
	static Vec3 s_vCommitFoe = {};
	static Vec3 s_vLastDir = { 1.f, 0.f, 0.f };

	std::vector<CTFPlayer*> vCands;
	for (auto pEntity : H::Entities.GetGroup(EntityEnum::PlayerEnemy))
	{
		if (!pEntity || pEntity->IsDormant())
			continue;
		auto pEnemy = pEntity->As<CTFPlayer>();
		if (!pEnemy || !pEnemy->IsAlive())
			continue;
		if (F::AimbotGlobal.ShouldIgnore(pEntity, pLocal, pWeapon))
			continue;
		vCands.push_back(pEnemy);
	}

	const Vec3 vMyPos0 = pLocal->m_vecOrigin();
	std::sort(vCands.begin(), vCands.end(), [&](CTFPlayer* a, CTFPlayer* b)
	{
		return vMyPos0.DistToSqr(a->m_vecOrigin()) < vMyPos0.DistToSqr(b->m_vecOrigin());
	});
	if (int(vCands.size()) > Vars::Aimbot::General::MaxTargets.Value)
		vCands.resize(size_t(Vars::Aimbot::General::MaxTargets.Value));
	while (!vCands.empty() && vMyPos0.DistToSqr(vCands.back()->m_vecOrigin()) > TRICKSTAB_ACQUIRE_RANGE * TRICKSTAB_ACQUIRE_RANGE)
		vCands.pop_back();

	auto fnCancelCommit = [&]()
	{
		m_bCommitting = false;
		m_bCommitOld = false;
		m_iCommitLeft = 0;
		m_iBonusLeft = 0;
		s_iCommitEnt = -1;
		s_vCommitPath.clear();
		s_bCommitOld = false;
		F::Ticks.m_bWarp = false;
		F::Ticks.m_iShiftedGoal = F::Ticks.m_iShiftedTicks;
	};

	CTFPlayer* pExec = nullptr;
	if ((m_bCommitting || m_iBonusLeft > 0) && s_iCommitEnt >= 0)
	{
		if (auto pE = I::ClientEntityList->GetClientEntity(s_iCommitEnt))
		{
			if (auto pC = pE->As<CTFPlayer>(); pC && !pC->IsDormant() && pC->IsAlive())
				pExec = pC;
		}
		if (!pExec)
			fnCancelCommit();
	}
	if (!pExec && !vCands.empty())
		pExec = vCands.front();
	if (!pExec)
	{
		s_iCommitEnt = -1;
		s_vCommitPath.clear();
		s_bCommitOld = false;
		return;
	}

	auto fnHasRazorback = [](CTFPlayer* pTarget) -> bool
	{
		if (!Vars::Aimbot::Melee::IgnoreRazorback.Value)
			return false;
		CUtlVector<CBaseEntity*> itemList;
		int iShield = SDK::AttribHookValue(0, "set_blockbackstab_once", pTarget, &itemList);
		if (iShield && itemList.Count())
		{
			if (CBaseEntity* pEntity = itemList.Element(0))
				return pEntity->ShouldDraw();
		}
		return false;
	};

	if (fnHasRazorback(pExec))
	{
		if (m_bCommitting)
			fnCancelCommit();
		return;
	}

	Vec3 vLeadX = pExec->m_vecOrigin();
	Vec3 vLeadEyeX = vLeadX + pExec->m_vecViewOffset();
	Vec3 vFoeVelX = pExec->m_vecVelocity();
	float flFoeYawX = H::Entities.GetEyeAngles(pExec->entindex()).y;
	if (auto* pRecX = F::Backtrack.GetFirstValidRecord(pExec); pRecX && !pRecX->m_bInvalid)
	{
		vLeadX = pRecX->m_vOrigin;
		vLeadEyeX = pRecX->m_bHasAngles ? pRecX->m_vEyePos : (pRecX->m_vOrigin + pExec->m_vecViewOffset());
		vFoeVelX = pRecX->m_vVelocity;
		if (pRecX->m_bHasAngles)
			flFoeYawX = pRecX->m_vEyeAngles.y;
	}
	if (auto pNetChanX = I::EngineClient->GetNetChannelInfo())
	{
		const float flLeadTX = (std::max(pNetChanX->GetLatency(FLOW_OUTGOING), 0.f) + std::max(pNetChanX->GetLatency(FLOW_INCOMING), 0.f)) * 0.5f
			+ H::Entities.GetChoke(pExec->entindex()) * TICK_INTERVAL;
		vLeadX = vLeadX + vFoeVelX * flLeadTX;
		vLeadEyeX = vLeadEyeX + vFoeVelX * flLeadTX;
	}

	const int iBank = F::Ticks.m_iShiftedTicks;
	const int iDrain = std::max(I::ClientState->chokedcommands - F::Ticks.m_iShiftedTicks, 0);

	float flRange = SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon);
	float flHull = SDK::AttribHookValue(18, "melee_bounds_multiplier", pWeapon);
	if (pLocal->m_flModelScale() > 1.0f)
	{
		flRange *= pLocal->m_flModelScale();
		flHull *= pLocal->m_flModelScale();
	}
	const Vec3 vSwingMins = { -flHull, -flHull, -flHull };
	const Vec3 vSwingMaxs = { flHull, flHull, flHull };

	const float flWarpReach = float(iBank) * SDK::MaxSpeed(pLocal) * TICK_INTERVAL;
	const float flStabReach = flRange + flHull * 1.7320508f + 10.f;
	const float flMaxReach = flWarpReach + flStabReach;
	const Vec3 vMyPos = pLocal->m_vecOrigin();

	if (m_bCommitting)
	{
		m_iCommitAge++;
		if (!F::Ticks.m_bWarp || m_iCommitAge > 90)
		{
			m_bCommitting = false;
			m_iCommitLeft = 0;
			m_iBonusLeft = 3;
		}
		else if (m_iCommitLeft > 0)
			m_iCommitLeft--;
	}

	const bool bBonusTick = (!m_bCommitting && m_iBonusLeft > 0);
	if (bBonusTick)
	{
		const float flBackRadB = (flFoeYawX + 180.f) * TRICKSTAB_DEG2RAD;
		const float flHxb = pLocal->m_vecMaxs().x + pExec->m_vecMaxs().x;
		Vec3 vBack = (vLeadX + Vec3(cosf(flBackRadB), sinf(flBackRadB), 0.f) * flHxb) - vMyPos;
		vBack.z = 0.f;
		if (vBack.Length2D() >= 1.f)
			s_vLastDir = vBack * (1.f / vBack.Length2D());
		PlantMoves(pLocal, pCmd, s_vLastDir);
		m_iBonusLeft--;
	}

	const int iTicks = std::max(iBank, TRICKSTAB_PLAN_FLOOR);

	CTFPlayer* pBestEnt = nullptr;
	float flBestScoreG = -1.f;
	int iBestTickG = INT_MAX;
	bool bMargG = false;
	bool bOldG = false;
	Vec3 vBestHitPosG = {}, vBestHitEyeG = {}, vBestHitFoeG = {}, vBestDestG = {};
	std::vector<Vec3> vAssistPathL, vAssistPathR;
	float flAssistAngL = -2.f, flAssistAngR = -2.f;
	Vec3 vLeadB = {}, vLeadEyeB = {};
	Vec3 vCornersB[4] = {};
	float flFoeYawB = 0.f;
	float flFoeDeltaB = 0.f;
	int iBestMinTG = -1;
	std::vector<Vec3> vBestPathG;

	if (m_bCommitting)
	{
		if (Vars::Aimbot::Melee::TrickstabDraw.Value && s_vCommitPath.size() >= 2)
		{
			const float flUntilTC = I::GlobalVars->curtime + TICK_INTERVAL;
			for (size_t k = 0; k + 1 < s_vCommitPath.size(); k++)
				G::LineStorage.emplace_back(std::pair<Vec3, Vec3>(s_vCommitPath[k], s_vCommitPath[k + 1]), flUntilTC, Color_t(0, 255, 0), true);
			const Vec3 vMarkC = s_vCommitPath.back();
			G::LineStorage.emplace_back(std::pair<Vec3, Vec3>(vMarkC, vMarkC + Vec3(0, 0, 8)), flUntilTC, Color_t(0, 255, 0), true);
		}
	}
	else
	{
		for (CTFPlayer* pTarget : vCands)
		{
			if (fnHasRazorback(pTarget))
				continue;

			float flFoeYaw = H::Entities.GetEyeAngles(pTarget->entindex()).y;
			float flFoeDeltaYaw = H::Entities.GetDeltaAngles(pTarget->entindex()).y;
			Vec3 vLead = pTarget->m_vecOrigin();
			Vec3 vLeadEye = vLead + pTarget->m_vecViewOffset();

			static thread_local std::vector<TickRecord*> vRawRecsT;
			static thread_local std::vector<TickRecord*> vValidRecsT;
			vRawRecsT.clear();
			vValidRecsT.clear();
			if (F::Backtrack.GetRecords(pTarget, vRawRecsT))
			{
				F::Backtrack.GetValidRecords(vRawRecsT, vValidRecsT);
				if (!vValidRecsT.empty() && !vValidRecsT.front()->m_bInvalid)
				{
					const TickRecord* pFront = vValidRecsT.front();
					vLead = pFront->m_vOrigin;
					vLeadEye = pFront->m_bHasAngles ? pFront->m_vEyePos : (vLead + pTarget->m_vecViewOffset());
					if (pFront->m_bHasAngles)
					{
						flFoeYaw = pFront->m_vEyeAngles.y;
						flFoeDeltaYaw = pFront->m_vDeltaAngles.y;
					}
				}
			}

			const Vec3 vEyeInit = vMyPos + pLocal->m_vecViewOffset();
			const Vec3 vLeadExpClosest = vEyeInit.Clamp(vLead + pTarget->m_vecMins() - vSwingMaxs, vLead + pTarget->m_vecMaxs() - vSwingMins);
			if ((vEyeInit - vLeadExpClosest).Length() > flWarpReach + flRange + 2.f && (vMyPos - vLead).Length2D() > flMaxReach)
				continue;

			struct RecWalk_t { Vec3 vPos, vEye; float flYaw, flDeltaYaw; };
			RecWalk_t aRW[TRICKSTAB_HIST_DEPTH] = {};
			int nRW = 0;
			aRW[nRW++] = { vLead, vLeadEye, flFoeYaw, flFoeDeltaYaw };
			if (!vValidRecsT.empty())
			{
				const bool bFrontUsed = !vValidRecsT.front()->m_bInvalid;
				const float flBaseT = bFrontUsed ? vValidRecsT.front()->m_flSimTime : I::GlobalVars->curtime;
				const float flGap = 3.f * TICK_INTERVAL;
				const size_t nStart = bFrontUsed ? 1u : 0u;
				for (size_t i = nStart; i < vValidRecsT.size() && nRW < TRICKSTAB_HIST_DEPTH; i++)
				{
					const TickRecord* pR = vValidRecsT[i];
					if (!pR || pR->m_bInvalid || flBaseT - pR->m_flSimTime < flGap)
						continue;
					const float flGhostBudget = 0.12f - float(iDrain) * TICK_INTERVAL;
					if (flGhostBudget <= 0.02f || I::GlobalVars->curtime - pR->m_flSimTime > flGhostBudget)
						continue;
					const Vec3 vREye = pR->m_bHasAngles ? pR->m_vEyePos : (pR->m_vOrigin + pTarget->m_vecViewOffset());
					const float flRYaw = pR->m_bHasAngles ? pR->m_vEyeAngles.y : flFoeYaw;
					const float flRDelta = pR->m_bHasAngles ? pR->m_vDeltaAngles.y : flFoeDeltaYaw;
					aRW[nRW++] = { pR->m_vOrigin, vREye, flRYaw, flRDelta };
				}
			}

			const Vec3 vOMin = pLocal->m_vecMins(), vOMax = pLocal->m_vecMaxs();
			const Vec3 vTMin = pTarget->m_vecMins(), vTMax = pTarget->m_vecMaxs();
			const float flHx = vOMax.x + vTMax.x + TRICKSTAB_MINK_PAD;
			const float flHy = vOMax.y + vTMax.y + TRICKSTAB_MINK_PAD;
			const Vec3 vCorners[4] = {
				{ -flHx, flHy, 0.f }, { flHx, flHy, 0.f },
				{ -flHx, -flHy, 0.f }, { flHx, -flHy, 0.f }
			};

			for (int iRW = 0; iRW < nRW; iRW++)
			{
				const bool bHist = (iRW > 0);
				const float flWalkYaw = aRW[iRW].flYaw;
				const float flWalkDelta = aRW[iRW].flDeltaYaw;
				if (bHist)
				{
					vLead = aRW[iRW].vPos;
					vLeadEye = aRW[iRW].vEye;
					Vec3 vBF = {};
					Math::AngleVectors({ 0.f, flWalkYaw, 0.f }, &vBF);
					vBF.Normalize2D();
					const Vec3 vSpotH = vLead + Vec3(-vBF.x, -vBF.y, 0.f) * (vOMax.x + vTMax.x + TRICKSTAB_MINK_PAD + 1.f);

					const Vec3 vLiveH = pTarget->m_vecOrigin();
					const Vec3 vLiveMin = vLiveH + vTMin;
					const Vec3 vLiveMax = vLiveH + vTMax;
					if (vMyPos.z < vLiveMax.z - vOMin.z && vMyPos.z > vLiveMin.z - vOMax.z)
					{
						const Vec3 vGhostClosest = vMyPos.Clamp(vLead + vTMin, vLead + vTMax);
						const bool bWest = vMyPos.x < vLiveMin.x, bEast = vMyPos.x > vLiveMax.x;
						const bool bSouth = vMyPos.y < vLiveMin.y, bNorth = vMyPos.y > vLiveMax.y;
						const bool bBehindX = (bWest && vGhostClosest.x >= vLiveMin.x) || (bEast && vGhostClosest.x <= vLiveMax.x);
						const bool bBehindY = (bSouth && vGhostClosest.y >= vLiveMin.y) || (bNorth && vGhostClosest.y <= vLiveMax.y);
						const bool bTwoWalls = (bWest || bEast) && (bSouth || bNorth);
						if (bTwoWalls
							? (bBehindX && bBehindY)
							: ((bBehindX && vGhostClosest.y >= vLiveMin.y && vGhostClosest.y <= vLiveMax.y)
								|| (bBehindY && vGhostClosest.x >= vLiveMin.x && vGhostClosest.x <= vLiveMax.x)))
							continue;
					}

					const int iGhostBudgetTicks = (iBestTickG < INT_MAX) ? std::min(iTicks, iBestTickG + 1) : iTicks;
					const float flMaxGhostWalk = float(std::max(iGhostBudgetTicks - 1, 0)) * SDK::MaxSpeed(pLocal) * TICK_INTERVAL;
					const float flMaxGhostKnife = flRange + vSwingMaxs.Length() + 4.f;

					// Signed distance in front of the ghost's facing plane (positive = in front of ghost).
					const Vec3 vDelta2D = { vMyPos.x - vLead.x, vMyPos.y - vLead.y, 0.f };
					const float flFrontDepth = vDelta2D.Dot(vBF);
					if (flFrontDepth >= 0.f)
					{
						// Ghost isn't facing away: dash must strictly exceed front depth to cross behind him.
						if (flMaxGhostWalk <= flFrontDepth + 1.f)
							continue;
						if ((vMyPos - vSpotH).Length2D() > flMaxGhostWalk + flMaxGhostKnife)
							continue;
					}
					else
					{
						// Already behind ghost: exact 3D expanded dynamic swing-AABB closest-point reach check.
						const Vec3 vEyeNow = vMyPos + pLocal->m_vecViewOffset();
						const Vec3 vExpClosest = vEyeNow.Clamp(vLead + vTMin - vSwingMaxs, vLead + vTMax - vSwingMins);
						if ((vEyeNow - vExpClosest).Length() > flMaxGhostWalk + flRange + 2.f)
							continue;
					}

					if (TrickstabSegBlocked(vMyPos, vSpotH, vLiveH + (vTMin - vOMax), vLiveH + (vTMax - vOMin)))
						continue;
				}

				Vec3 vFoeFwdT = {};
				Math::AngleVectors({ 0.f, flWalkYaw, 0.f }, &vFoeFwdT);
				vFoeFwdT.Normalize2D();
				const Vec3 vBackOff = Vec3(-vFoeFwdT.x, -vFoeFwdT.y, 0.f) * (vOMax.x + vTMax.x + TRICKSTAB_MINK_PAD + 1.f);

				Vec3 vApp = vLead - vMyPos;
				vApp.z = 0.f;
				const float flAppL = vApp.Length2D();
				const Vec3 vAppN = (flAppL >= 1.f) ? vApp * (1.f / flAppL) : Vec3(1.f, 0.f, 0.f);
				const Vec3 vSideR = Vec3(vAppN.y, -vAppN.x, 0.f);
				const Vec3 vD = vMyPos - vLead;
				const auto EntryIndex = [&](const Vec3& vDir) -> int
				{
					const int sx = (vDir.x > 0.001f) ? 1 : ((vDir.x < -0.001f) ? -1 : ((vD.x >= 0.f) ? 1 : -1));
					const int sy = (vDir.y > 0.001f) ? 1 : ((vDir.y < -0.001f) ? -1 : ((vD.y >= 0.f) ? 1 : -1));
					return (sx > 0 ? 1 : 0) + (sy > 0 ? 0 : 2);
				};
				const int iEntryL = EntryIndex(Vec3(-vSideR.x, -vSideR.y, 0.f));
				const int iEntryR = EntryIndex(vSideR);
				const bool bStairstab = fabsf(vMyPos.z - vLead.z) >= TRICKSTAB_STAIRSTAB_H;

				std::vector<Vec3> vFoePath(size_t(iTicks) + 1, vLead);
				struct SimTarget_t { bool bCenter; int iCorner; int iSide; };
				SimTarget_t aTargets[3] = {};
				int iTargets = 0;

				const bool bBehindCone = fabsf(TrickstabNorm(TrickstabYaw(vLead, vMyPos) - (flWalkYaw + 180.f))) <= 90.f;
				if (bHist || bStairstab)
					aTargets[iTargets++] = { true, -1, 0 };
				else
				{
					aTargets[iTargets++] = { false, iEntryL, -1 };
					aTargets[iTargets++] = { false, iEntryR, 1 };
					if (bBehindCone)
						aTargets[iTargets++] = { true, -1, 0 };
				}

				DirResult_t aRes[3] = {};
				int iDirs = 0;
				float flBestScore = -1.f;
				int iBestTick = INT_MAX;
				int iBest = -1;
				Vec3 vBestDest = {};
				int iHor = iBestTickG < INT_MAX ? std::min(iTicks, iBestTickG + 1) : iTicks;

				for (int i = 0; i < iTargets && iDirs < 3; i++)
				{
					const SimTarget_t& t = aTargets[i];
					const int iSide = t.iSide;
					const float flFoeYawLive = bHist ? flWalkYaw : flFoeYaw;
					const Vec3 vFarC = t.bCenter ? vCorners[0] : vCorners[t.iCorner ^ 3];
					DirResult_t& r = aRes[iDirs];

					const bool bWalkOk = bHist
						? SimWalkGhost(pLocal, vLead + vBackOff, iHor, r.vPath, r.vEnd, r.vDir)
						: SimWalkTick(pLocal, pTarget, iSide, vBackOff, vFarC, iHor, vFoePath, flWalkYaw, flFoeYawLive, true, false, vOMin, vOMax, vTMin, vTMax, r.vPath, r.vEnd, r.vDir);
					if (!bWalkOk || r.vPath.empty())
						continue;

					r.flScore = ScorePath(pLocal, pTarget, r.vPath, vFoePath, vLead, vLeadEye, flWalkYaw, flWalkDelta, flRange, vSwingMins, vSwingMaxs, r.vHitPos, r.vHitEye, r.vHitFoe, r.iHitTick, r.iHitCount, r.vHits);
					r.bHittable = r.flScore >= 0.f;
					r.bValid = true;

					if (!bHist && r.bHittable && !r.vPath.empty())
					{
						const size_t nN = r.vPath.size();
						std::vector<char> vIn(nN, 0);
						for (size_t k = 0; k < nN; k++)
						{
							const Vec3 vEMin = vFoePath[k] + (vTMin - vOMax);
							const Vec3 vEMax = vFoePath[k] + (vTMax - vOMin);
							const Vec3& vP = r.vPath[k];
							vIn[k] = (vP.x > vEMin.x && vP.x < vEMax.x && vP.y > vEMin.y && vP.y < vEMax.y && vP.z > vEMin.z && vP.z < vEMax.z) ? 1 : 0;
						}
						if (vIn[0])
						{
							size_t nExit = nN;
							for (size_t k = 1; k < nN; k++)
							{
								if (!vIn[k]) { nExit = k; break; }
							}
							if (nExit >= nN || nExit >= vFoePath.size())
							{
								r.bHittable = false; r.flScore = -1.f; r.iHitCount = 0; r.iHitTick = -1; r.vHits.assign(nN, 0);
							}
							else
							{
								std::vector<Vec3> vPT(r.vPath.begin() + nExit, r.vPath.end());
								std::vector<Vec3> vFT(vFoePath.begin() + nExit, vFoePath.end());
								r.flScore = ScorePath(pLocal, pTarget, vPT, vFT, vLead, vLeadEye, flWalkYaw, flWalkDelta, flRange, vSwingMins, vSwingMaxs, r.vHitPos, r.vHitEye, r.vHitFoe, r.iHitTick, r.iHitCount, r.vHits);
								r.bHittable = r.flScore >= 0.f;
								if (r.bHittable)
									r.iHitTick += int(nExit);
							}
						}
						else
						{
							int iEntry = -1;
							for (size_t k = 1; k < nN; k++)
							{
								if (vIn[k]) { iEntry = int(k); break; }
							}
							if (iEntry > 0)
							{
								if (iEntry < 2)
								{
									r.bHittable = false; r.flScore = -1.f; r.iHitCount = 0; r.iHitTick = -1; r.vHits.assign(nN, 0);
								}
								else
								{
									std::vector<Vec3> vPT(r.vPath.begin(), r.vPath.begin() + iEntry);
									std::vector<Vec3> vFT(vFoePath.begin(), vFoePath.begin() + std::min(size_t(iEntry), vFoePath.size()));
									r.flScore = ScorePath(pLocal, pTarget, vPT, vFT, vLead, vLeadEye, flWalkYaw, flWalkDelta, flRange, vSwingMins, vSwingMaxs, r.vHitPos, r.vHitEye, r.vHitFoe, r.iHitTick, r.iHitCount, r.vHits);
									r.bHittable = r.flScore >= 0.f;
								}
							}
						}
					}

					m_iTotalPoints += r.iHitCount;
					const int iIdx = iDirs++;
					if (r.bValid && r.bHittable && (r.iHitTick < iBestTick || (r.iHitTick == iBestTick && r.flScore > flBestScore + 1e-6f)))
					{
						flBestScore = r.flScore;
						iBestTick = r.iHitTick;
						iBest = iIdx;
						vBestDest = r.vHitPos;
					}
				}

				if (iBest >= 0)
				{
					const bool bMargT = TrickstabBehind(aRes[iBest].vHitPos, aRes[iBest].vHitFoe, flWalkYaw) >= 0.5f;
					if ((bMargT && !bMargG) || (bMargT == bMargG && (iBestTick < iBestTickG || (iBestTick == iBestTickG && flBestScore > flBestScoreG + 1e-6f))))
					{
						bMargG = bMargT;
						bOldG = bHist;
						flBestScoreG = flBestScore;
						iBestTickG = iBestTick;
						pBestEnt = pTarget;
						vBestHitPosG = aRes[iBest].vHitPos;
						vBestHitEyeG = aRes[iBest].vHitEye;
						vBestHitFoeG = aRes[iBest].vHitFoe;
						vBestDestG = vBestDest;
						iBestMinTG = aRes[iBest].iHitTick + 1;
						vBestPathG = aRes[iBest].vPath;
						vAssistPathL.clear();
						vAssistPathR.clear();
						flAssistAngL = flAssistAngR = -2.f;

						const float flYawCap = bHist ? flWalkYaw : flFoeYaw;
						const Vec3 vFoeLiveCap = bHist ? vLead : pTarget->m_vecOrigin();
						for (int k = 0; k < iDirs; k++)
						{
							const int iSk = aTargets[k].iSide;
							if (iSk == 0 || aRes[k].vPath.empty())
								continue;
							float flAngK = -2.f;
							for (const Vec3& vWP : aRes[k].vPath)
							{
								const float flD = fabsf(TrickstabNorm(TrickstabYaw(vFoeLiveCap, vWP) - flYawCap));
								if (flD > flAngK)
									flAngK = flD;
							}
							if (iSk < 0) { vAssistPathL = aRes[k].vPath; flAssistAngL = flAngK; }
							else { vAssistPathR = aRes[k].vPath; flAssistAngR = flAngK; }
						}

						vLeadB = vLead;
						vLeadEyeB = vLeadEye;
						for (int i = 0; i < 4; i++)
							vCornersB[i] = vCorners[i];
						flFoeYawB = flWalkYaw;
						flFoeDeltaB = flWalkDelta;
					}
				}

				if (Vars::Aimbot::Melee::TrickstabDraw.Value)
				{
					const float flUntilT = I::GlobalVars->curtime + TICK_INTERVAL;
					for (int i = 0; i < iDirs; i++)
					{
						if (aRes[i].vPath.empty())
							continue;
						size_t nDraw = aRes[i].vPath.size();
						if (aRes[i].bHittable && aRes[i].iHitTick >= 0)
							nDraw = std::min(nDraw, size_t(aRes[i].iHitTick) + 2);
						Color_t tColT = !aRes[i].bValid ? Color_t(255, 255, 255, 55)
							: aRes[i].bHittable ? Color_t(0, 255, 0) : Color_t(255, 70, 70);
						for (size_t k = 0; k + 1 < nDraw; k++)
							G::LineStorage.emplace_back(std::pair<Vec3, Vec3>(aRes[i].vPath[k], aRes[i].vPath[k + 1]), flUntilT, tColT, true);
						const Vec3 vMarkT = aRes[i].bHittable ? aRes[i].vHitPos : aRes[i].vEnd;
						G::LineStorage.emplace_back(std::pair<Vec3, Vec3>(vMarkT, vMarkT + Vec3(0, 0, 8)), flUntilT, tColT, true);
					}
				}

				if (iBest >= 0)
					break;
			}
		}

		if (pBestEnt)
		{
			m_bHasBest = true;
			Vec3 vDirBest = vBestDestG - vMyPos;
			vDirBest.z = 0.f;
			const float flLenBest = vDirBest.Length2D();
			m_vBestDir = (flLenBest >= 1.f) ? vDirBest * (1.f / flLenBest) : Vec3(1.f, 0.f, 0.f);
			m_bBestHittable = true;
			m_iMinTicks = iBestMinTG;
		}
		else
		{
			m_bHasBest = (m_iTotalPoints > 0);
			m_bBestHittable = false;
			m_iMinTicks = -1;
			vBestDestG = vLeadX;
		}
	}

	const bool bAssist = Vars::Aimbot::Melee::TrickstabAssist.Value;
	if (m_bCommitting)
	{
		const Vec3 vAimEye = s_bCommitOld ? (s_vCommitFoe + pExec->m_vecViewOffset()) : vLeadEyeX;
		const Vec3 vAim = Math::CalcAngle(pLocal->GetShootPos(), vAimEye);
		pCmd->viewangles.x = vAim.x;
		pCmd->viewangles.y = vAim.y;

		bool bAbortFace = false;
		if (auto pCliEnt = I::ClientEntityList->GetClientEntity(s_iCommitEnt))
		{
			if (auto pFoeLive = pCliEnt->As<CBaseEntity>())
			{
				const float flLiveYaw = H::Entities.GetEyeAngles(s_iCommitEnt).y;
				Vec3 vFoeLiveF = {};
				Math::AngleVectors({ 0.f, flLiveYaw, 0.f }, &vFoeLiveF);
				vFoeLiveF.Normalize2D();
				Vec3 vFoeToMe = vMyPos - pFoeLive->m_vecOrigin();
				vFoeToMe.z = 0.f;
				const float flToMeL = vFoeToMe.Length2D();
				if (flToMeL >= 1.f && flToMeL < 120.f)
				{
					const float flFaceDot = (vFoeToMe * (1.f / flToMeL)).Dot(vFoeLiveF);
					const float flLim = s_bCommitOld ? 0.7f : 0.3f;
					bAbortFace = flFaceDot > flLim;
				}
			}
		}

		if (bAbortFace)
			fnCancelCommit();
		else if (m_iCommitLeft == 0 && (m_vCommitDir - vMyPos).Length2D() < 16.f)
		{
			// Final stopped-time stab tick at arrival: hold position cleanly so ProcessMovement doesn't overshoot.
			pCmd->forwardmove = 0.f;
			pCmd->sidemove = 0.f;
			pCmd->buttons &= ~(IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT);
		}
		else
		{
			if (s_vCommitPath.size() >= 2)
			{
				const int iWp = std::clamp(s_iCommitLen - m_iCommitLeft + 1, 1, int(s_vCommitPath.size()) - 1);
				Vec3 vWp = s_vCommitPath[size_t(iWp)] - vMyPos;
				vWp.z = 0.f;
				if (vWp.Length2D() >= 1.f)
					s_vLastDir = vWp * (1.f / vWp.Length2D());
			}
			PlantMoves(pLocal, pCmd, s_vLastDir);
		}
	}
	else if (bAssist && !bBonusTick)
	{
		const bool bAsInRange = pBestEnt
			? ((vMyPos - vBestHitPosG).Length2D() <= flMaxReach)
			: (pExec && (vMyPos - vLeadX).Length2D() <= flMaxReach);
		if (bAsInRange)
		{
			Vec3 vAsDest = vBestDestG;
			const float flSM = G::OriginalCmd.sidemove;
			const bool bMan = Vars::Aimbot::Melee::TrickstabSide.Value == Vars::Aimbot::Melee::TrickstabSideEnum::Manual
				&& fabsf(flSM) >= TRICKSTAB_MANUAL_THRESH;

			if (pBestEnt)
			{
				const std::vector<Vec3>* pFol = nullptr;
				bool bRotDone = false;
				if (bMan && flSM < -TRICKSTAB_MANUAL_THRESH && !vAssistPathL.empty())
					pFol = &vAssistPathL;
				else if (bMan && flSM > TRICKSTAB_MANUAL_THRESH && !vAssistPathR.empty())
					pFol = &vAssistPathR;
				else
				{
					const Vec3 vFoeR = bOldG ? vLeadB : pBestEnt->m_vecOrigin();
					const float flYawR = bOldG ? flFoeYawB : H::Entities.GetEyeAngles(pBestEnt->entindex()).y;
					Vec3 vOffR = vMyPos - vFoeR; vOffR.z = 0.f;
					const float flRR = vOffR.Length2D();
					if (flRR >= 1.f)
					{
						const float flDR = TrickstabNorm((flYawR + 180.f) - TrickstabYaw(vFoeR, vMyPos));
						const float flStepR = std::clamp(flDR, -25.f, 25.f) * TRICKSTAB_DEG2RAD;
						const float flCR = cosf(flStepR), flSR = sinf(flStepR);
						Vec3 vRotR = { vOffR.x * flCR - vOffR.y * flSR, vOffR.x * flSR + vOffR.y * flCR, 0.f };
						const float flRTgt = std::min(flRR, std::max(55.f, flRR - 25.f));
						if (vRotR.Length2D() >= 1.f)
						{
							vAsDest = vFoeR + vRotR * (flRTgt / vRotR.Length2D());
							bRotDone = true;
						}
					}
				}

				if (pFol && pFol->size() >= 2)
				{
					size_t iWp = 0;
					float flBestD = 1e30f;
					for (size_t w = 0; w < pFol->size(); w++)
					{
						const float flD = ((*pFol)[w] - vMyPos).Length2D();
						if (flD < flBestD) { flBestD = flD; iWp = w; }
					}
					const size_t iTgt = (iWp + 1 < pFol->size()) ? iWp + 1 : pFol->size() - 1;
					vAsDest = (*pFol)[iTgt];
				}
				else if (!bRotDone)
				{
					Vec3 vAsApp = vLeadB - vMyPos; vAsApp.z = 0.f;
					const float flAsL = vAsApp.Length2D();
					const Vec3 vAsN = (flAsL >= 1.f) ? vAsApp * (1.f / flAsL) : Vec3(1.f, 0.f, 0.f);
					const Vec3 vAsR = Vec3(vAsN.y, -vAsN.x, 0.f);
					const Vec3 vAsD = vMyPos - vLeadB;
					auto fnIdx = [&](const Vec3& vDir) -> int
					{
						const int sx = (vDir.x > 0.001f) ? 1 : ((vDir.x < -0.001f) ? -1 : ((vAsD.x >= 0.f) ? 1 : -1));
						const int sy = (vDir.y > 0.001f) ? 1 : ((vDir.y < -0.001f) ? -1 : ((vAsD.y >= 0.f) ? 1 : -1));
						return (sx > 0 ? 1 : 0) + (sy > 0 ? 0 : 2);
					};
					const int iAsL = fnIdx(Vec3(-vAsR.x, -vAsR.y, 0.f)), iAsR = fnIdx(vAsR);
					const bool bLeftAs = bMan ? (flSM < 0.f) : ((vLeadB + vCornersB[iAsL] - vMyPos).Length2D() < (vLeadB + vCornersB[iAsR] - vMyPos).Length2D());
					vAsDest = vLeadB + vCornersB[bLeftAs ? iAsL : iAsR];
				}
			}

			Vec3 vDir = vAsDest - vMyPos;
			vDir.z = 0.f;
			const float flLen = vDir.Length2D();
			bool bContactHold = false;
			const int iHoldEnt = pBestEnt ? pBestEnt->entindex() : pExec->entindex();
			if (iHoldEnt > 0 && flLen >= 1.f)
			{
				if (auto pHoldCli = I::ClientEntityList->GetClientEntity(iHoldEnt))
				{
					if (auto pHoldFoe = pHoldCli->As<CBaseEntity>())
					{
						Vec3 vToFoeH = pHoldFoe->m_vecOrigin() - vMyPos;
						vToFoeH.z = 0.f;
						const float flToFoeHL = vToFoeH.Length2D();
						if (flToFoeHL >= 1.f && flToFoeHL < 55.f
							&& (vDir * (1.f / flLen)).Dot(vToFoeH * (1.f / flToFoeHL)) > 0.7f)
							bContactHold = true;
					}
				}
			}

			if (!bContactHold)
			{
				if (flLen >= 1.f)
					s_vLastDir = vDir * (1.f / flLen);
				PlantMoves(pLocal, pCmd, s_vLastDir);
			}
		}
	}

	const int iMaxPacket = std::max(std::min({
		iBank,
		F::Ticks.m_iMaxUsrCmdProcessTicks - I::ClientState->chokedcommands - 1,
		MAX_COMMANDS - I::ClientState->chokedcommands - 1 }), 0);

	if (!m_bCommitting && m_bBestHittable && m_iMinTicks >= 2 && iBestTickG >= 1 && pBestEnt
		&& G::CanPrimaryAttack && pWeapon->m_flSmackTime() < 0.f
		&& !F::Ticks.m_bWarp && !F::Ticks.m_bDoubletap
		&& m_iTotalPoints >= 1 && iMaxPacket >= m_iMinTicks)
	{
		const float flBehind = TrickstabBehind(vBestHitPosG, vBestHitFoeG, flFoeYawB);
		if (flBehind >= 0.5f && StabAt(vBestHitEyeG, vBestHitFoeG, flFoeYawB, flFoeDeltaB, flRange, vSwingMins, vSwingMaxs, pLocal, pBestEnt))
		{
			m_bCommitting = true;
			m_bCommitOld = bOldG;
			m_vCommitDir = vBestDestG;
			m_iClaimTick = I::GlobalVars->tickcount;
			m_iCommitLeft = m_iMinTicks;
			s_iCommitLen = m_iMinTicks;
			m_iCommitAge = 0;
			s_iCommitEnt = pBestEnt->entindex();
			s_vCommitPath = vBestPathG;
			s_bCommitOld = bOldG;
			s_vCommitFoe = vBestHitFoeG;

			F::Ticks.m_bWarp = true;
			F::Ticks.m_iShiftedGoal = std::max(F::Ticks.m_iShiftedTicks - m_iMinTicks + 1, 0);

			g_CombatTelemetry.Trigger("TRICKSTAB_CLAIM", std::format(
				"{{\"ent\":{},\"old\":{},\"bestTick\":{},\"minT\":{},\"bank\":{},\"behind\":{:.3f},\"yaw\":{:.2f},\"dest\":[{:.1f},{:.1f},{:.1f}],\"foe\":[{:.1f},{:.1f},{:.1f}]}}",
				s_iCommitEnt, bOldG ? 1 : 0, iBestTickG, m_iMinTicks, iBank, flBehind, flFoeYawB,
				vBestDestG.x, vBestDestG.y, vBestDestG.z, vBestHitFoeG.x, vBestHitFoeG.y, vBestHitFoeG.z
			));

			// Claim tick immediately steers toward the first step so tick 0 isn't unsteered.
			const Vec3 vClaimTarget = s_vCommitPath.size() >= 2 ? s_vCommitPath[1] : vBestDestG;
			Vec3 vClaimDir = vClaimTarget - vMyPos;
			vClaimDir.z = 0.f;
			if (vClaimDir.Length2D() >= 1.f)
				s_vLastDir = vClaimDir * (1.f / vClaimDir.Length2D());
			PlantMoves(pLocal, pCmd, s_vLastDir);
		}
	}
}
