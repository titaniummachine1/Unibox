#include "AimbotMelee.h"
#include "AutoTrickstab.h"
#include "CombatTelemetry.h"
#include "../../../Utils/Profiler/Profiler.h"

#include "../Aimbot.h"
#include "../AutoRocketJump/AutoRocketJump.h"
#include "../../Misc/Misc.h"
#include "../../Simulation/MovementSimulation/MovementSimulation.h"
#include "../../EnginePrediction/EnginePrediction.h"
#include "../../Ticks/Ticks.h"
#include "../../PacketManip/PacketBuffer/PacketBuffer.h"
#include "../../Visuals/Visuals.h"
#include "../../NavBot/BotUtils.h"
#include "../../AntiCheatCompatibility/AntiCheatCompatibility.h"

static constexpr float kChargeReachDistance = 128.f;

static inline bool AimFriendlyBuilding(CTFPlayer* pLocal, CBaseObject* pBuilding)
{
	int iCurrMetal = pLocal->m_iMetalCount();

	bool bShouldRepair = false;
	switch (pBuilding->GetClassID())
	{
	case ETFClassID::CObjectSentrygun:
		if (Vars::Aimbot::AutoEngie::AutoRepair.Value & Vars::Aimbot::AutoEngie::AutoRepairEnum::Sentry)
		{
			int iShells, iMaxShells, iRockets, iMaxRockets; pBuilding->As<CObjectSentrygun>()->GetAmmoCount(iShells, iMaxShells, iRockets, iMaxRockets);
			if (iCurrMetal && (iShells < iMaxShells || iRockets < iMaxRockets))
				return true;
			bShouldRepair = true;
		}
		break;
	case ETFClassID::CObjectDispenser:
		if (Vars::Aimbot::AutoEngie::AutoRepair.Value & Vars::Aimbot::AutoEngie::AutoRepairEnum::Dispenser)
			bShouldRepair = true;
		break;
	case ETFClassID::CObjectTeleporter:
		if (Vars::Aimbot::AutoEngie::AutoRepair.Value & Vars::Aimbot::AutoEngie::AutoRepairEnum::Teleporter)
			bShouldRepair = true;
		break;
	default:
		break;
	}

	if (bShouldRepair && ((iCurrMetal && pBuilding->m_iHealth() != pBuilding->m_iMaxHealth()) || pBuilding->m_bHasSapper() || pBuilding->m_bBuilding()))
		return true;

	if (iCurrMetal && Vars::Aimbot::AutoEngie::AutoUpgrade.Value && !pBuilding->m_bMiniBuilding())
	{
		int iUpgradeLevel = pBuilding->m_iUpgradeLevel();

		int iMaxLevel = 0;
		switch (pBuilding->GetClassID())
		{
		case ETFClassID::CObjectSentrygun:
			if (!(Vars::Aimbot::AutoEngie::AutoUpgrade.Value & Vars::Aimbot::AutoEngie::AutoUpgradeEnum::Sentry))
				return false;
			iMaxLevel = Vars::Aimbot::AutoEngie::AutoUpgradeSentryLVL.Value;
			break;
		case ETFClassID::CObjectDispenser:
			if (!(Vars::Aimbot::AutoEngie::AutoUpgrade.Value & Vars::Aimbot::AutoEngie::AutoUpgradeEnum::Dispenser))
				return false;
			iMaxLevel = Vars::Aimbot::AutoEngie::AutoUpgradeDispenserLVL.Value;
			break;
		case ETFClassID::CObjectTeleporter:
			if (!(Vars::Aimbot::AutoEngie::AutoUpgrade.Value & Vars::Aimbot::AutoEngie::AutoUpgradeEnum::Teleporter))
				return false;
			iMaxLevel = Vars::Aimbot::AutoEngie::AutoUpgradeTeleporterLVL.Value;
			break;
		default:
			break;
		}

		if (iUpgradeLevel < iMaxLevel)
			return true;
	}
	return false;
}

static inline std::vector<Target_t> GetTargets(CTFPlayer* pLocal, CTFWeaponBase* pWeapon)
{
	std::vector<Target_t> vTargets;

	const Vec3 vLocalPos = F::Ticks.GetShootPos();
	const Vec3 vLocalAngles = I::EngineClient->GetViewAngles();

	if (Vars::Aimbot::General::Target.Value & Vars::Aimbot::General::TargetEnum::Players)
	{
		auto eGroup = !SDK::FriendlyFire() || Vars::Aimbot::General::Ignore.Value & Vars::Aimbot::General::IgnoreEnum::Team ? EntityEnum::PlayerEnemy : EntityEnum::PlayerAll;
		if (Vars::Aimbot::Melee::WhipTeam.Value &&
			!SDK::FriendlyFire() && SDK::AttribHookValue(0, "speed_buff_ally", pWeapon) > 0)
			eGroup = EntityEnum::PlayerAll;

		for (auto pEntity : H::Entities.GetGroup(eGroup))
		{
			if (F::AimbotGlobal.ShouldIgnore(pEntity, pLocal, pWeapon))
				continue;

			float flFOVTo; Vec3 vPos, vAngleTo;
			if (!F::AimbotGlobal.PlayerBoneInFOV(pEntity->As<CTFPlayer>(), vLocalPos, vLocalAngles, flFOVTo, vPos, vAngleTo))
				continue;

			float flDistTo = vLocalPos.DistToSqr(vPos);
			bool bTeam = pEntity->m_iTeamNum() == pLocal->m_iTeamNum();
			int iPriority = F::AimbotGlobal.GetPriority(pEntity->entindex());
			if (bTeam && !SDK::FriendlyFire())
				iPriority = 0;
			vTargets.emplace_back(pEntity, TargetEnum::Player, vPos, vAngleTo, flFOVTo, flDistTo, iPriority);
		}
	}

	{
		auto eGroup = EntityEnum::Invalid;
		if (Vars::Aimbot::General::Target.Value & Vars::Aimbot::General::TargetEnum::Building)
			eGroup = EntityEnum::BuildingEnemy;
		bool bWrench = pWeapon->GetWeaponID() == TF_WEAPON_WRENCH, bSapper = SDK::AttribHookValue(0, "set_dmg_apply_to_sapper", pWeapon);
		if ((Vars::Aimbot::AutoEngie::AutoUpgrade.Value || Vars::Aimbot::AutoEngie::AutoRepair.Value) && (bWrench || bSapper))
			eGroup = eGroup != EntityEnum::Invalid ? EntityEnum::BuildingAll : EntityEnum::BuildingTeam;
		for (auto pEntity : H::Entities.GetGroup(eGroup))
		{
			if (F::AimbotGlobal.ShouldIgnore(pEntity, pLocal, pWeapon))
				continue;

			bool bTeam = pEntity->m_iTeamNum() == pLocal->m_iTeamNum();
			if (bTeam && (bWrench && !AimFriendlyBuilding(pLocal, pEntity->As<CBaseObject>()) || bSapper && !pEntity->As<CBaseObject>()->m_bHasSapper()))
				continue;

			float flFOVTo; Vec3 vPos, vAngleTo;
			if (!F::AimbotGlobal.EntityCenterInFOV(pEntity, vLocalPos, vLocalAngles, flFOVTo, vPos, vAngleTo))
				continue;

			int iPriority = 0;
			if (bTeam)
			{
				int iOwner = pEntity->As<CBaseObject>()->m_hBuilder().GetEntryIndex();
				switch (Vars::Aimbot::Healing::HealPriority.Value)
				{
				case Vars::Aimbot::Healing::HealPriorityEnum::PrioritizeFriends:
					if (iOwner == I::EngineClient->GetLocalPlayer() || H::Entities.IsFriend(iOwner))
						iPriority = std::numeric_limits<int>::max();
					break;
				case Vars::Aimbot::Healing::HealPriorityEnum::PrioritizeParty:
					if (H::Entities.InParty(iOwner))
						iPriority = std::numeric_limits<int>::max();
					break;
				case Vars::Aimbot::Healing::HealPriorityEnum::PrioritizeTeam:
					iPriority = std::numeric_limits<int>::max();
				}
			}

			float flDistTo = vLocalPos.DistToSqr(vPos);
			vTargets.emplace_back(pEntity, pEntity->IsSentrygun() ? TargetEnum::Sentry : pEntity->IsDispenser() ? TargetEnum::Dispenser : TargetEnum::Teleporter, vPos, vAngleTo, flFOVTo, flDistTo, iPriority);
		}
	}

	if (Vars::Aimbot::General::Target.Value & Vars::Aimbot::General::TargetEnum::NPCs)
	{
		for (auto pEntity : H::Entities.GetGroup(EntityEnum::WorldNPC))
		{
			if (F::AimbotGlobal.ShouldIgnore(pEntity, pLocal, pWeapon))
				continue;

			float flFOVTo; Vec3 vPos, vAngleTo;
			if (!F::AimbotGlobal.EntityCenterInFOV(pEntity, vLocalPos, vLocalAngles, flFOVTo, vPos, vAngleTo))
				continue;

			float flDistTo = vLocalPos.DistToSqr(vPos);
			vTargets.emplace_back(pEntity, TargetEnum::NPC, vPos, vAngleTo, flFOVTo, flDistTo);
		}
	}

	return vTargets;
}

static inline Vec3 GetLastNetworkedOrigin(CBaseEntity* pEntity)
{
	if (pEntity->m_iv_vecOrigin().m_LastNetworkedValue)
		return *pEntity->m_iv_vecOrigin().m_LastNetworkedValue;
	return pEntity->m_vecOrigin();
}

std::vector<int> CAimbotMelee::GetTimeMods()
{
	std::vector<int> vTimeMods = {};
	switch (Vars::Aimbot::Melee::SwingValidateMode.Value)
	{
	case Vars::Aimbot::Melee::SwingValidateModeEnum::Both:
		if (m_iSimulatedTicks != m_iSwingTicks)
			vTimeMods.push_back(m_iSimulatedTicks);
		[[fallthrough]];
	case Vars::Aimbot::Melee::SwingValidateModeEnum::Swing:
		vTimeMods.push_back(m_iSwingTicks);
		break;
	case Vars::Aimbot::Melee::SwingValidateModeEnum::Simulated:
		vTimeMods.push_back(m_iSimulatedTicks);
		break;
	}
	return vTimeMods;
}

static inline int GetSwingTime(CTFWeaponBase* pWeapon, bool bVar = true)
{
	return pWeapon->GetWeaponID() == TF_WEAPON_KNIFE ? 0
		: bVar ? Vars::Aimbot::Melee::SwingTicks.Value
		: ceilf(pWeapon->GetSmackDelay() / TICK_INTERVAL);
}

void CAimbotMelee::UpdateInfo(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd, const std::vector<Target_t>& vTargets)
{
	m_mRecordMap.clear(); m_mPaths.clear();
	m_vEyePos = pLocal->GetShootPos();
	m_flRange = pWeapon->GetSwingRange();

	const bool bLateChargeIdle = Vars::Aimbot::Melee::ChargeReach.Value
		&& pLocal->m_iClass() == TF_CLASS_DEMOMAN
		&& pLocal->m_flChargeMeter() >= 100.f
		&& !Vars::Aimbot::Melee::AutoWarp.Value
		&& Vars::Aimbot::Melee::ChargeTiming.Value == Vars::Aimbot::Melee::ChargeTimingEnum::Late
		&& Vars::Aimbot::General::AutoShoot.Value;

	if (bLateChargeIdle
		|| (Vars::Aimbot::Melee::ChargeReach.Value
		&& pLocal->m_iClass() == TF_CLASS_DEMOMAN
		&& (pLocal->InCond(TF_COND_SHIELD_CHARGE)
		|| (m_bChargeFired && pLocal->m_flChargeMeter() > 0.f)
		|| (m_eChargeState != ChargeState::Idle && pLocal->m_flChargeMeter() > 0.f))))
	{
		m_flRange = kChargeReachDistance;
	}
	if (pWeapon->m_flSmackTime() > 0.f && F::Ticks.m_bDoubletap)
		m_flRange = std::max(m_flRange, m_flPressRange);

	m_iSimulatedTicks = GetSwingTime(pWeapon), m_iSwingTicks = GetSwingTime(pWeapon, false);
	m_iDoubletapTicks = F::Ticks.GetTicks(pWeapon);

	const bool bChargeTrackingSwing = Vars::Aimbot::Melee::ChargeReach.Value
		&& pLocal->m_iClass() == TF_CLASS_DEMOMAN
		&& m_eChargeState == ChargeState::Tracking
		&& pWeapon->m_flSmackTime() > 0.f;
	if (bChargeTrackingSwing)
	{
		auto pNetChan = I::EngineClient->GetNetChannelInfo();
		const int iOutLatencyTicks = pNetChan ? std::max(TIME_TO_TICKS(std::max(pNetChan->GetLatency(FLOW_OUTGOING), 0.f)), 0) : 0;
		const int iChokeMargin = std::max(I::ClientState ? I::ClientState->chokedcommands : 0, 1);
		const int iChargeWindow = std::max(iOutLatencyTicks + iChokeMargin, 2);
		const int iTicksToSmack = TIME_TO_TICKS(std::max(pWeapon->m_flSmackTime() - I::GlobalVars->curtime, 0.f));
		m_iSimulatedTicks = std::max(iTicksToSmack, 1);
		m_iSwingTicks = std::max(iTicksToSmack - iChargeWindow, 1);
	}

	const int iSmackLeft = pWeapon->m_flSmackTime() > 0.f
		? TIME_TO_TICKS(std::max(pWeapon->m_flSmackTime() - I::GlobalVars->curtime, 0.f))
		: m_iSwingTicks;
	m_iSimulatedTicks = std::min(m_iSimulatedTicks, iSmackLeft);

	m_bShouldSwing = m_iDoubletapTicks <= m_iSwingTicks || Vars::Doubletap::AntiWarp.Value && pLocal->m_hGroundEntity();
	m_bSimulatedLocal = false;

	if ((!Vars::Aimbot::Melee::SwingPrediction.Value || !m_iSimulatedTicks) && !m_iDoubletapTicks || !G::CanPrimaryAttack || (pWeapon->m_flSmackTime() > 0.f && !bChargeTrackingSwing))
	{
		m_iSimulatedTicks = m_iSwingTicks = 0;
		return;
	}

	const bool bAccountPing = Vars::Aimbot::Melee::SwingAccountPing.Value;
	std::unordered_map<int, MoveStorage> mMoveStorage;
	std::unordered_map<int, int> mTargetTicks;

	const bool bCharging = pLocal->m_iClass() == TF_CLASS_DEMOMAN
		&& (pLocal->InCond(TF_COND_SHIELD_CHARGE)
		|| (m_bChargeFired && pLocal->m_flChargeMeter() > 0.f));
	F::MoveSim.Initialize(pLocal, mMoveStorage[pLocal->entindex()], false, !m_iDoubletapTicks && !bCharging, false);
	if (bCharging)
	{
		auto& tLocalStorage = mMoveStorage[pLocal->entindex()];
		tLocalStorage.m_bCharging = true;
		tLocalStorage.m_tGround.m_iModel = MoveModelEnum::Charge;
		tLocalStorage.m_flViewYaw = pCmd->viewangles.y;
		tLocalStorage.m_MoveData.m_vecViewAngles = { 0.f, pCmd->viewangles.y, 0.f };
		tLocalStorage.m_MoveData.m_flForwardMove = 450.f;
		tLocalStorage.m_MoveData.m_flSideMove = 0.f;
		tLocalStorage.m_MoveData.m_flUpMove = 0.f;
	}
	for (auto& tTarget : vTargets)
	{
		const bool bNetworked = bAccountPing && tTarget.m_pEntity->IsPlayer();
		const Vec3 vTargetOrigin = bNetworked ? GetLastNetworkedOrigin(tTarget.m_pEntity) : tTarget.m_pEntity->m_vecOrigin();
		const bool bPredict = !tTarget.m_pEntity->IsPlayer() || bAccountPing;
		F::MoveSim.Initialize(tTarget.m_pEntity, mMoveStorage[tTarget.m_pEntity->entindex()], false, true, bPredict, bNetworked ? &vTargetOrigin : nullptr);
	}

	auto fStepTarget = [&](const Target_t& tTarget)
	{
		const int iIndex = tTarget.m_pEntity->entindex();
		auto& tMoveStorage = mMoveStorage[iIndex];
		if (tMoveStorage.m_bFailed)
			return;

		F::MoveSim.RunTick(tMoveStorage);
		const int iTick = ++mTargetTicks[iIndex];
		if (Vars::Aimbot::Melee::SwingPredictLag.Value && !tMoveStorage.m_bPredictNetworked)
			return;

		Vec3 vOrigin = Vars::Aimbot::Melee::SwingPredictLag.Value ? tMoveStorage.m_vPredictedOrigin : tMoveStorage.m_MoveData.m_vecAbsOrigin;
		auto& tRecord = m_mRecordMap[iIndex].emplace_front();
		tRecord.m_flSimTime = tTarget.m_pEntity->m_flSimulationTime() + TICKS_TO_TIME(iTick);
		tRecord.m_nTick = TIME_TO_TICKS(tRecord.m_flSimTime);
		tRecord.m_vOrigin = vOrigin;
		tRecord.m_vMins = tTarget.m_pEntity->m_vecMins();
		tRecord.m_vMaxs = tTarget.m_pEntity->m_vecMaxs();
		tRecord.m_bHasAngles = tTarget.m_pEntity->IsPlayer();
		if (tRecord.m_bHasAngles)
		{
			tRecord.m_vEyePos = vOrigin + tTarget.m_pEntity->As<CTFPlayer>()->m_vecViewOffset();
			tRecord.m_vEyeAngles = H::Entities.GetEyeAngles(iIndex);
			tRecord.m_vDeltaAngles = H::Entities.GetDeltaAngles(iIndex);
		}
		tRecord.m_flModelScale = tTarget.m_pEntity->As<CBaseAnimating>()->m_flModelScale();
	};

	int iMax = std::max(m_iSimulatedTicks, m_iDoubletapTicks), iTicks = iMax; bool bSwung = false;
	Vec3 vLocalOrigin = mMoveStorage[pLocal->entindex()].m_MoveData.m_vecAbsOrigin;
	const int iResolveAt = std::clamp(iSmackLeft, 0, iMax);
	Vec3 vResolveOrigin = vLocalOrigin;
	for (int i = 0; i < iTicks; i++)
	{
		{
			auto& tMoveStorage = mMoveStorage[pLocal->entindex()];
			if (!bSwung && (!m_iDoubletapTicks || Vars::Doubletap::AntiWarp.Value && pLocal->m_hGroundEntity() || iMax - i <= m_iSwingTicks))
			{
				iTicks = std::min(i + m_iSwingTicks, iMax), bSwung = true;
				if (!m_iSwingTicks)
					break;

				if (tMoveStorage.m_bCharging && !Vars::Aimbot::Melee::ChargeReach.Value)
				{
					tMoveStorage.m_bCharging = false;
					if (tMoveStorage.m_tGround.m_iModel == MoveModelEnum::Charge)
						tMoveStorage.m_tGround.m_iModel = MoveModelEnum::View;
					tMoveStorage.m_MoveData.m_flMaxSpeed = tMoveStorage.m_MoveData.m_flClientMaxSpeed = pLocal->CalculateMaxSpeed();
				}
			}
			const bool bSimAntiWarp = Vars::Doubletap::AntiWarp.Value && pLocal->m_hGroundEntity()
				&& !F::Ticks.m_bWarp && !IsChargeBusy() && !pLocal->InCond(TF_COND_SHIELD_CHARGE);
			if (m_iDoubletapTicks && bSimAntiWarp)
				F::Ticks.AntiWarp(pLocal, pCmd->viewangles.y, tMoveStorage.m_MoveData.m_flForwardMove, tMoveStorage.m_MoveData.m_flSideMove, iMax - i - 1);

			F::MoveSim.RunTick(tMoveStorage);

			vLocalOrigin = tMoveStorage.m_MoveData.m_vecAbsOrigin;
			if (i + 1 == iResolveAt)
				vResolveOrigin = vLocalOrigin;
			m_bSimulatedLocal = true;
		}

		if (i < m_iSimulatedTicks - m_iDoubletapTicks)
		{
			for (auto& tTarget : vTargets)
				fStepTarget(tTarget);
		}
	}

	if (bAccountPing)
	{
		const auto vTimeMods = GetTimeMods();
		const int iMaxExtra = TIME_TO_TICKS(0.2f);
		for (auto& tTarget : vTargets)
		{
			if (!tTarget.m_pEntity->IsPlayer())
				continue;

			const int iRewound = TIME_TO_TICKS(tTarget.m_pEntity->m_flSimulationTime()) + mTargetTicks[tTarget.m_pEntity->entindex()];
			int iExtra = 0;
			for (int iTimeMod : vTimeMods)
				iExtra = std::max(iExtra, F::Backtrack.GetRewindTick(-TICKS_TO_TIME(iTimeMod)) - iRewound);

			for (int i = 0; i < std::min(iExtra, iMaxExtra); i++)
				fStepTarget(tTarget);
		}
	}
	m_vEyePos = vResolveOrigin + pLocal->m_vecViewOffset();
	if (!Vars::Aimbot::Melee::ChargeReach.Value
		|| pLocal->m_iClass() != TF_CLASS_DEMOMAN
		|| !(bLateChargeIdle || pLocal->InCond(TF_COND_SHIELD_CHARGE) || (m_bChargeFired && pLocal->m_flChargeMeter() > 0.f) || (m_eChargeState != ChargeState::Idle && pLocal->m_flChargeMeter() > 0.f)))
	{
		m_flRange = pWeapon->GetSwingRange();
	}

	if (Vars::Visuals::Prediction::SwingLines.Value && Vars::Visuals::Prediction::PlayerPath.Value)
	{
		for (auto& [iIndex, tMoveStorage] : mMoveStorage)
			m_mPaths[iIndex] = tMoveStorage.m_vPath;

		const bool bAlwaysDraw = !Vars::Aimbot::General::AutoShoot.Value || Vars::Debug::Info.Value;
		if (bAlwaysDraw)
		{
			G::LineStorage.clear();
			G::BoxStorage.clear();
			G::PathStorage.clear();

			for (auto& vPath : m_mPaths | std::views::values)
			{
				float flDuration = Vars::Visuals::Prediction::PlayerDrawDuration.Value;
				if (Vars::Colors::PlayerPathIgnoreZ.Value.a)
					G::PathStorage.emplace_back(vPath, !flDuration ? -int(vPath.size()) : I::GlobalVars->curtime + flDuration, Vars::Colors::PlayerPathIgnoreZ.Value, Vars::Visuals::Prediction::PlayerPath.Value);
				if (Vars::Colors::PlayerPath.Value.a)
					G::PathStorage.emplace_back(vPath, !flDuration ? -int(vPath.size()) : I::GlobalVars->curtime + flDuration, Vars::Colors::PlayerPath.Value, Vars::Visuals::Prediction::PlayerPath.Value, true);
			}
		}
	}
}

bool CAimbotMelee::CanBackstab(CBaseEntity* pTarget, CTFPlayer* pLocal, CTFWeaponBase* pWeapon, Vec3 vEyeAngles, const TickRecord* pRecord)
{
	if (!pTarget->IsPlayer() || pTarget->m_iTeamNum() == pLocal->m_iTeamNum())
		return false;

	auto pPlayer = pTarget->As<CTFPlayer>();
	if (SDK::AttribHookValue(0, "cannot_be_backstabbed", pPlayer))
		return false;

	if (Vars::Aimbot::Melee::IgnoreRazorback.Value)
	{
		CUtlVector<CBaseEntity*> itemList;
		int iBackstabShield = SDK::AttribHookValue(0, "set_blockbackstab_once", pTarget, &itemList);
		if (iBackstabShield && itemList.Count())
		{
			CBaseEntity* pEntity = itemList.Element(0);
			if (pEntity && pEntity->ShouldDraw())
				return false;
		}
	}

	auto pGameRules = I::TFGameRules();
	if (pGameRules && pGameRules->m_bPowerupMode())
	{
		if (pLocal->InCond(TF_COND_GRAPPLED_TO_PLAYER) || pLocal->InCond(TF_COND_GRAPPLED_BY_PLAYER))
			return false;
		if (!pPlayer->m_hGroundEntity() && pPlayer->m_hGrapplingHookTarget() && pPlayer->GetAbsVelocity().LengthSqr() > 400.f * 400.f)
			return false;
	}

	if (pGameRules && pGameRules->m_bPlayingMannVsMachine() && pTarget->m_iTeamNum() == TF_TEAM_PVE_INVADERS)
	{
		if (pPlayer->InCond(TF_COND_MVM_BOT_STUN_RADIOWAVE) || (pPlayer->InCond(TF_COND_SAPPED) && !pPlayer->m_bIsMiniBoss()))
			return true;
	}

	auto pKnife = pWeapon ? pWeapon->As<CTFKnife>() : nullptr;
	if (!pKnife || !pKnife->m_bKnifeExists())
		return false;

	Vec3 vEyePos = m_vEyePos;
	if (auto pCmd = G::CurrentUserCmd;
		!m_bSimulatedLocal && pCmd->viewangles != vEyeAngles && G::CanPrimaryAttack)
	{
		CUserCmd tOldCmd = *pCmd;
		Vec3 vOldAngles = I::EngineClient->GetViewAngles();
		int iOldAttacking = G::Attacking;
		bool bOldSilent = G::PSilentAngles;
		F::EnginePrediction.End(pLocal, pCmd);

		G::Attacking = true;
		Aim(pCmd, vEyeAngles, Vars::Aimbot::General::AimTypeEnum::Plain);
		SDK::FixMovement(pCmd, pCmd->viewangles);
		F::Ticks.Start(pLocal, pCmd);
		vEyeAngles = pCmd->viewangles;
		vEyePos = pLocal->GetShootPos();
		F::EnginePrediction.End(pLocal, pCmd);

		*pCmd = tOldCmd;
		I::EngineClient->SetViewAngles(vOldAngles);
		G::Attacking = iOldAttacking;
		G::PSilentAngles = bOldSilent;
		F::Ticks.Start(pLocal, pCmd);
	}

	const Vec3 vLocalCenter = vEyePos - pLocal->m_vecViewOffset() + (pLocal->m_vecMins() + pLocal->m_vecMaxs()) / 2;
	const Vec3 vTargetCenter = pTarget->GetAbsOrigin() + (pTarget->m_vecMins() + pTarget->m_vecMaxs()) / 2;
	Vec3 vToTarget = (vTargetCenter - vLocalCenter).To2D();
	if (!std::isfinite(vToTarget.Normalize2D()) || vToTarget.IsZero())
		return false;

	auto fTestDots = [&](Vec3 vTargetAngles)
	{
		Vec3 vOwnerForward; Math::AngleVectors(vEyeAngles, &vOwnerForward);
		vOwnerForward.Normalize2D();

		Vec3 vTargetForward; Math::AngleVectors(vTargetAngles, &vTargetForward);
		vTargetForward.Normalize2D();

		const float flPosVsTargetViewDot = vToTarget.Dot(vTargetForward);
		const float flPosVsOwnerViewDot = vToTarget.Dot(vOwnerForward);
		const float flViewAnglesDot = vTargetForward.Dot(vOwnerForward);

		return flPosVsTargetViewDot > 0.0031f && flPosVsOwnerViewDot > 0.5f && flViewAnglesDot > -0.3f + 0.0031f;
	};

	const Vec3 vLiveEyeAngles = { 0.f, H::Entities.GetEyeAngles(pTarget->entindex()).y, 0.f };
	const bool bUseRecordAngles = pRecord && pRecord->m_bHasAngles;
	Vec3 vTargetAngles = bUseRecordAngles ? Vec3{ 0.f, pRecord->m_vEyeAngles.y, 0.f } : vLiveEyeAngles;
	if (!(Vars::Aimbot::Melee::BackstabFlags.Value & Vars::Aimbot::Melee::BackstabFlagsEnum::AccountPing))
	{
		if (!fTestDots(vTargetAngles))
			return false;
	}
	else
	{
		if (Vars::Aimbot::Melee::BackstabFlags.Value & Vars::Aimbot::Melee::BackstabFlagsEnum::DoubleTest && !fTestDots(vTargetAngles))
			return false;

		vTargetAngles.y += bUseRecordAngles ? pRecord->m_vDeltaAngles.y : H::Entities.GetDeltaAngles(pTarget->entindex()).y;
		if (!fTestDots(vTargetAngles))
			return false;
	}
	// TF2 server lag compensation does not rewind m_angEyeAngles (EyeAngles()); verify current live yaw too on past records.
	if (bUseRecordAngles && !fTestDots(vLiveEyeAngles))
		return false;

	return true;
}

int CAimbotMelee::CanHit(Target_t& tTarget, CTFPlayer* pLocal, CTFWeaponBase* pWeapon)
{
	PERF_SCOPE("Melee.CanHit");
	if (Vars::Aimbot::General::Ignore.Value & Vars::Aimbot::General::IgnoreEnum::Unsimulated && H::Entities.GetChoke(tTarget.m_pEntity->entindex()) > Vars::Aimbot::General::TickTolerance.Value)
		return false;

	float flRange = SDK::AttribHookValue(m_flRange, "melee_range_multiplier", pWeapon);
	float flHull = SDK::AttribHookValue(18, "melee_bounds_multiplier", pWeapon);
	if (pLocal->m_flModelScale() > 1.0f)
	{
		flRange *= pLocal->m_flModelScale();
		flHull *= pLocal->m_flModelScale();
	}
	if (pWeapon->GetWeaponID() == TF_WEAPON_WRENCH && tTarget.m_pEntity->m_iTeamNum() == pLocal->m_iTeamNum())
	{
		flRange = 70;
		flHull = 18;
	}
	Vec3 vSwingMins = { -flHull, -flHull, -flHull };
	Vec3 vSwingMaxs = { flHull, flHull, flHull };
	auto& vSimRecords = m_mRecordMap[tTarget.m_pEntity->entindex()];

	static thread_local std::vector<TickRecord*> vRawRecords = {};
	static thread_local std::vector<TickRecord*> vRecords = {};
	vRawRecords.clear();
	vRecords.clear();
	const bool bBackstab = Vars::Aimbot::Melee::AutoBackstab.Value && pWeapon->GetWeaponID() == TF_WEAPON_KNIFE;
	if (F::Backtrack.GetRecords(tTarget.m_pEntity, vRawRecords))
	{
		const auto vTimeMods = GetTimeMods();

		for (auto& tRecord : vSimRecords)
			vRawRecords.push_back(&tRecord);
		for (auto iTimeMod : vTimeMods)
		{
			F::Backtrack.GetValidRecords(vRawRecords, vRecords, pLocal, !(bBackstab && F::AutoTrickstab.IsCommitting() && !F::AutoTrickstab.IsOldCommit()), -TICKS_TO_TIME(iTimeMod));
			vRawRecords.swap(vRecords);
		}
		vRecords.swap(vRawRecords);
		if (vRecords.empty())
			return false;
		if (bBackstab && F::AutoTrickstab.IsCommitting() && !F::AutoTrickstab.IsOldCommit() && vRecords.size() > 1)
			vRecords.resize(1);
	}
	else
	{
		F::Backtrack.m_tRecord.m_flSimTime = tTarget.m_pEntity->m_flSimulationTime();
		F::Backtrack.m_tRecord.m_nTick = TIME_TO_TICKS(tTarget.m_pEntity->m_flSimulationTime());
		F::Backtrack.m_tRecord.m_vOrigin = tTarget.m_pEntity->m_vecOrigin();
		F::Backtrack.m_tRecord.m_vMins = tTarget.m_pEntity->m_vecMins();
		F::Backtrack.m_tRecord.m_vMaxs = tTarget.m_pEntity->m_vecMaxs();
		F::Backtrack.m_tRecord.m_bOnShot = false;
		F::Backtrack.m_tRecord.m_bInvalid = false;
		F::Backtrack.m_tRecord.m_bHasAngles = tTarget.m_pEntity->IsPlayer();
		F::Backtrack.m_tRecord.m_vEyePos = tTarget.m_pEntity->m_vecOrigin();
		F::Backtrack.m_tRecord.m_vEyeAngles = {};
		F::Backtrack.m_tRecord.m_vDeltaAngles = {};
		F::Backtrack.m_tRecord.m_flModelScale = tTarget.m_pEntity->As<CBaseAnimating>()->m_flModelScale();
		F::Backtrack.m_tRecord.m_pRenderBones.reset();
		if (tTarget.m_pEntity->IsPlayer())
		{
			F::Backtrack.m_tRecord.m_vEyePos += tTarget.m_pEntity->As<CTFPlayer>()->m_vecViewOffset();
			F::Backtrack.m_tRecord.m_vEyeAngles = H::Entities.GetEyeAngles(tTarget.m_pEntity->entindex());
			F::Backtrack.m_tRecord.m_vDeltaAngles = H::Entities.GetDeltaAngles(tTarget.m_pEntity->entindex());
			F::Backtrack.SetSettingUpBones(true);
			const bool bSetup = tTarget.m_pEntity->As<CBaseAnimating>()->SetupAimBones(F::Backtrack.m_tRecord.m_aBones, MAXSTUDIOBONES, BONE_USED_BY_HITBOX, tTarget.m_pEntity->m_flSimulationTime());
			F::Backtrack.SetSettingUpBones(false);
			if (!bSetup)
				return false;
		}

		vRecords.push_back(&F::Backtrack.m_tRecord);
	}

	CGameTrace trace = {};
	CTraceFilterHitscan filter(pLocal);
	for (auto pRecord : vRecords)
	{
		const Vec3 vBoxMins = pRecord->m_vOrigin + pRecord->m_vMins, vBoxMaxs = pRecord->m_vOrigin + pRecord->m_vMaxs;
		const Vec3 vBodyClosest = m_vEyePos.Clamp(vBoxMins, vBoxMaxs);
		const Vec3 vEpsilon = { 0.03125f, 0.03125f, 0.03125f };
		const Vec3 vExpClosest = m_vEyePos.Clamp(vBoxMins - vSwingMaxs + vEpsilon, vBoxMaxs - vSwingMins - vEpsilon);

		Vec3 vPoints[3] = { vBodyClosest, {}, {} };
		int iPoints = 1;
		if (bBackstab)
		{
			vPoints[0].x = pRecord->m_vOrigin.x;
			vPoints[0].y = pRecord->m_vOrigin.y;
			if (vBodyClosest != vPoints[0])
				vPoints[iPoints++] = vBodyClosest;
		}
		if (vExpClosest != vPoints[0] && (iPoints < 2 || vExpClosest != vPoints[1]))
			vPoints[iPoints++] = vExpClosest;

		Vec3 vRestoreOrigin = tTarget.m_pEntity->GetAbsOrigin();
		Vec3 vRestoreMins = tTarget.m_pEntity->m_vecMins();
		Vec3 vRestoreMaxs = tTarget.m_pEntity->m_vecMaxs();

		tTarget.m_pEntity->SetAbsOrigin(pRecord->m_vOrigin);
		tTarget.m_pEntity->m_vecMins() = pRecord->m_vMins + PLAYER_ORIGIN_COMPRESSION;
		tTarget.m_pEntity->m_vecMaxs() = pRecord->m_vMaxs - PLAYER_ORIGIN_COMPRESSION;

		bool bReturn = false, bAimable = false;
		Vec3 vForward, vTraceEnd;
		for (int i = 0; i < iPoints && !bReturn; i++)
		{
			tTarget.m_vPos = vPoints[i];
			Aim(G::CurrentUserCmd->viewangles, Math::CalcAngle(m_vEyePos, tTarget.m_vPos), tTarget.m_vAngleTo,
				m_bWarpSolving ? Vars::Aimbot::General::AimTypeEnum::Silent : Vars::Aimbot::General::AimType.Value);
			if (!m_bWarpSolving && !F::AimbotGlobal.ShouldAimAtAngle(tTarget.m_vAngleTo))
				continue;
			bAimable = true;

			Math::AngleVectors(tTarget.m_vAngleTo, &vForward);
			vTraceEnd = m_vEyePos + vForward * flRange;

			SDK::TraceHull(m_vEyePos, vTraceEnd, {}, {}, MASK_SOLID, &filter, &trace);
			bReturn = trace.m_pEnt == tTarget.m_pEntity;
			if (!bReturn)
			{
				SDK::TraceHull(m_vEyePos, vTraceEnd, vSwingMins, vSwingMaxs, MASK_SOLID, &filter, &trace);
				bReturn = trace.m_pEnt == tTarget.m_pEntity;
			}

			if (bReturn && bBackstab)
				bReturn = CanBackstab(tTarget.m_pEntity, pLocal, pWeapon, tTarget.m_vAngleTo, pRecord);
		}

		tTarget.m_pEntity->SetAbsOrigin(vRestoreOrigin);
		tTarget.m_pEntity->m_vecMins() = vRestoreMins;
		tTarget.m_pEntity->m_vecMaxs() = vRestoreMaxs;

		if (!bAimable)
			continue;

		if (bReturn)
		{
			tTarget.m_pRecord = pRecord;
			tTarget.m_bBacktrack = tTarget.m_iTargetType == TargetEnum::Player;

			return true;
		}
		else switch (Vars::Aimbot::General::AimType.Value)
		{
		case Vars::Aimbot::General::AimTypeEnum::Smooth:
		case Vars::Aimbot::General::AimTypeEnum::SmoothVelocity:
		case Vars::Aimbot::General::AimTypeEnum::Assistive:
		case Vars::Aimbot::General::AimTypeEnum::LegitForBots:
		{
			tTarget.m_vPos = vPoints[0];
			auto vAngle = Math::CalcAngle(m_vEyePos, tTarget.m_vPos);
			Aim(G::CurrentUserCmd->viewangles, vAngle, tTarget.m_vAngleTo);

			Math::AngleVectors(vAngle, &vForward);
			vTraceEnd = m_vEyePos + vForward * flRange;

			SDK::TraceHull(m_vEyePos, vTraceEnd, vSwingMins, vSwingMaxs, MASK_SOLID, &filter, &trace);
			if (trace.m_pEnt == tTarget.m_pEntity)
				return 2;
		}
		}
	}

	return false;
}

bool CAimbotMelee::Aim(const Vec3& vCurAngle, const Vec3& vToAngle, Vec3& vOut, int iMethod)
{
	return F::AimbotGlobal.CalculateAimAngle(vCurAngle, vToAngle, vOut, iMethod,
		iMethod != Vars::Aimbot::General::AimTypeEnum::Silent || F::AntiCheatCompatibility.Active());
}

void CAimbotMelee::Aim(CUserCmd* pCmd, Vec3& vAngles, int iMethod)
{
	bool bUnsure = F::Ticks.IsTimingUnsure();
	switch (iMethod)
	{
	case Vars::Aimbot::General::AimTypeEnum::Plain:
		if (G::Attacking != 1 && !bUnsure)
			break;
		[[fallthrough]];
	case Vars::Aimbot::General::AimTypeEnum::Smooth:
	case Vars::Aimbot::General::AimTypeEnum::SmoothVelocity:
	case Vars::Aimbot::General::AimTypeEnum::Assistive:
		pCmd->viewangles = vAngles;
		I::EngineClient->SetViewAngles(vAngles);
		break;
	case Vars::Aimbot::General::AimTypeEnum::Silent:
		if (G::Attacking == 1 || bUnsure)
		{
			SDK::FixMovement(pCmd, vAngles);
			pCmd->viewangles = vAngles;
			G::PSilentAngles = true;
		}
		break;
	case Vars::Aimbot::General::AimTypeEnum::LegitForBots:
	{
		auto pLocal = H::Entities.GetLocal();
		if (pLocal && G::AimTarget.m_iEntIndex)
		{
			F::BotUtils.AimLegit(pLocal, pCmd, G::AimTarget.m_iEntIndex, vAngles);
			vAngles = pCmd->viewangles;
			if (G::AimbotSteering)
				return;
			Vec3 vOldView = I::EngineClient->GetViewAngles();
			Vec3 vDelta = vAngles.DeltaAngle(vOldView);
			if (std::fabs(vDelta.x) > 0.01f || std::fabs(vDelta.y) > 0.01f || std::fabs(vDelta.z) > 0.01f)
				G::AimbotSteering = true;
		}
		break;
	}
	case Vars::Aimbot::General::AimTypeEnum::Locking:
		SDK::FixMovement(pCmd, vAngles);
		pCmd->viewangles = vAngles;
		G::SilentAngles = true;
	}
}

static inline void DrawVisuals(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd, Target_t& tTarget, std::unordered_map<int, std::vector<Vec3>>& mPaths)
{
	G::AimTarget = { tTarget.m_pEntity->entindex(), I::GlobalVars->tickcount };
	G::AimPoint = { tTarget.m_vPos, I::GlobalVars->tickcount };

	bool bPath = Vars::Visuals::Prediction::SwingLines.Value && Vars::Visuals::Prediction::PlayerPath.Value;

	bool bBoxes = Vars::Visuals::Hitbox::BonesEnabled.Value & Vars::Visuals::Hitbox::BonesEnabledEnum::OnShot;
	bool bRealPath = Vars::Visuals::Prediction::RealPath.Value;
	if (bPath   || bBoxes || bRealPath)
	{
		if (pCmd->buttons & IN_ATTACK && G::CanPrimaryAttack && pWeapon->m_flSmackTime() < 0.f)
		{
			G::LineStorage.clear();
			G::BoxStorage.clear();
			G::PathStorage.clear();

			if (bPath)
			{
				float flDuration = Vars::Visuals::Prediction::PlayerDrawDuration.Value;
				if (Vars::Colors::PlayerPathIgnoreZ.Value.a)
				{
					G::PathStorage.emplace_back(mPaths[pLocal->entindex()], !flDuration ? -int(mPaths[pLocal->entindex()].size()) : I::GlobalVars->curtime + flDuration, Vars::Colors::PlayerPathIgnoreZ.Value, Vars::Visuals::Prediction::PlayerPath.Value);
					G::PathStorage.emplace_back(mPaths[tTarget.m_pEntity->entindex()], !flDuration ? -int(mPaths[tTarget.m_pEntity->entindex()].size()) : I::GlobalVars->curtime + flDuration, Vars::Colors::PlayerPathIgnoreZ.Value, Vars::Visuals::Prediction::PlayerPath.Value);
				}
				if (Vars::Colors::PlayerPath.Value.a)
				{
					G::PathStorage.emplace_back(mPaths[pLocal->entindex()], !flDuration ? -int(mPaths[pLocal->entindex()].size()) : I::GlobalVars->curtime + flDuration, Vars::Colors::PlayerPath.Value, Vars::Visuals::Prediction::PlayerPath.Value, true);
					G::PathStorage.emplace_back(mPaths[tTarget.m_pEntity->entindex()], !flDuration ? -int(mPaths[tTarget.m_pEntity->entindex()].size()) : I::GlobalVars->curtime + flDuration, Vars::Colors::PlayerPath.Value, Vars::Visuals::Prediction::PlayerPath.Value, true);
				}
			}
			if (int iSwingTime = GetSwingTime(pWeapon, false); bRealPath && iSwingTime)
			{
				F::Aimbot.Store(pLocal, iSwingTime);
				F::Aimbot.Store(tTarget.m_pEntity, iSwingTime);
			}
		}
		if (G::Attacking == 1)
		{

			if (bBoxes)
			{
				auto vBoxes = F::Visuals.GetHitboxes(tTarget.m_pRecord->m_aBones, tTarget.m_pEntity->As<CBaseAnimating>());
				G::BoxStorage.insert(G::BoxStorage.end(), vBoxes.begin(), vBoxes.end());

			}
		}
	}
}

void CAimbotMelee::BacktrackToCrosshair(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	const Vec3 vShootPos = F::Ticks.GetShootPos();
	Vec3 vForward;
	Math::AngleVectors(pCmd->viewangles, &vForward);

	float flRange = SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon);
	if (pLocal->m_flModelScale() > 1.f)
		flRange *= pLocal->m_flModelScale();

	CrosshairRecord_t tBest = {};
	static thread_local std::vector<TickRecord*> vRecords;
	for (auto pEntity : H::Entities.GetGroup(EntityEnum::PlayerEnemy))
	{
		const auto pPlayer = pEntity->As<CTFPlayer>();
		if (!pPlayer->IsAlive()
			|| pPlayer->IsAGhost()
			|| pPlayer->IsInvulnerable())
			continue;

		F::Backtrack.GetValidRecords(pEntity, vRecords);
		if (vRecords.empty())
			continue;

		const CrosshairRecord_t tRecord = F::AimbotGlobal.GetCrosshairRecord(pLocal, pEntity, vShootPos, vForward, flRange, vRecords);
		if (tRecord.m_flSimTime != -1.f && tRecord.m_flDist < tBest.m_flDist)
			tBest = tRecord;
	}

	if (tBest.m_flSimTime == -1.f)
		return;

	pCmd->tick_count = TIME_TO_TICKS(tBest.m_flSimTime) + TIME_TO_TICKS(F::Backtrack.GetFakeInterp());
}

bool CAimbotMelee::SolveWarpAim(Target_t& tTarget, CTFPlayer* pLocal, CTFWeaponBase* pWeapon, const Vec3& vEye, float flRangeOverride)
{
	m_mRecordMap.clear();
	m_vEyePos = vEye;
	m_flRange = flRangeOverride >= 0.f ? flRangeOverride : pWeapon->GetSwingRange();
	m_iSimulatedTicks = m_iSwingTicks = GetSwingTime(pWeapon);
	m_iDoubletapTicks = 0;
	m_bWarpSolving = true;
	const int iResult = CanHit(tTarget, pLocal, pWeapon);
	m_bWarpSolving = false;
	return iResult == 1;
}

static float CalcChargeTurnCap(CTFPlayer* pLocal)
{
	float flOrig = I::GlobalVars->frametime;
	I::GlobalVars->frametime = TICK_INTERVAL;
	float flCap = S::CTFPlayerShared_CalculateChargeCap.Call<float>(pLocal->m_Shared()) * 2.5f;
	I::GlobalVars->frametime = flOrig;
	return std::max(flCap, 0.1f);
}

void CAimbotMelee::ResetWarp()
{
	m_bWarpCommitting = false;
	m_iWarpEnt = -1;
	m_iWarpStep = 0;
	m_iWarpPressAt = 0;
	m_vWarpDest = {};
	m_vWarpAim = {};
	m_flWarpSimTime = 0.f;
	m_bWarpBacktrack = false;
	m_bWarpSwung = false;
	m_flWarpSmackTime = -1.f;
	m_bWarpSmacked = false;
	m_flChargeLockYaw = 0.f;
	m_bChargeLockActive = false;
}

void CAimbotMelee::TryArmChargeReach(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd, int iTargetEnt)
{
	if ((pCmd->buttons & IN_ATTACK) && G::CanPrimaryAttack && pWeapon->m_flSmackTime() < 0.f
		&& Vars::Aimbot::Melee::ChargeReach.Value
		&& pLocal->m_iClass() == TF_CLASS_DEMOMAN
		&& pLocal->m_flChargeMeter() >= 100.f
		&& !pLocal->InCond(TF_COND_SHIELD_CHARGE)
		&& m_eChargeState == ChargeState::Idle)
	{
		m_eChargeState = ChargeState::Tracking;
		m_iChargeTicks = 0;
		m_iChargeTarget = iTargetEnt;
		m_vChargeAim = pCmd->viewangles;
		if (iTargetEnt > 0)
		{
			if (auto pE = I::ClientEntityList->GetClientEntity(iTargetEnt); pE && !pE->IsDormant())
			{
				if (auto pFoe = pE->As<CTFPlayer>(); pFoe && pFoe->IsAlive() && pFoe->m_iTeamNum() != pLocal->m_iTeamNum())
					m_vChargeAim = Math::CalcAngle(pLocal->GetShootPos(), pFoe->GetCenter());
			}
		}
		const char* szTag = "CHARGEREACH_ARM";
		g_CombatTelemetry.Trigger(szTag, std::format(
			"{{\"ent\":{},\"timing\":{},\"warp\":{},\"camYaw\":{:.2f},\"aimYaw\":{:.2f}}}",
			iTargetEnt, int(Vars::Aimbot::Melee::ChargeTiming.Value), F::Ticks.m_bWarp ? 1 : 0,
			G::OriginalCmd.viewangles.y, m_vChargeAim.y
		));
	}
}

static void PlantWarpMoveTo(CTFPlayer* pLocal, CUserCmd* pCmd, const Vec3& vDest)
{
	Vec3 vTo = vDest - pLocal->m_vecOrigin();
	vTo.z = 0.f;
	const float flDist = vTo.Length2D();

	Vec3 vWish = {};
	float flSpeed = 450.f;
	if (flDist >= 1.f)
		vWish = vTo * (1.f / flDist);
	else
	{
		Vec3 vVel = pLocal->m_vecVelocity();
		vVel.z = 0.f;
		const float flVel = vVel.Length2D();
		if (flVel < 5.f)
		{
			pCmd->forwardmove = 0.f;
			pCmd->sidemove = 0.f;
			pCmd->buttons &= ~(IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT);
			return;
		}
		vWish = vVel * (-1.f / flVel);
		flSpeed = std::min(flVel, 450.f);
	}

	const float flYaw = Math::Deg2Rad(pCmd->viewangles.y);
	const float flC = cosf(flYaw), flS = sinf(flYaw);
	const float flFwd = vWish.x * flC + vWish.y * flS;
	const float flSide = vWish.x * flS - vWish.y * flC;
	pCmd->forwardmove = std::clamp(flFwd * flSpeed, -450.f, 450.f);
	pCmd->sidemove = std::clamp(flSide * flSpeed, -450.f, 450.f);
	pCmd->buttons &= ~(IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT);
	if (pCmd->forwardmove > 1.f) pCmd->buttons |= IN_FORWARD;
	else if (pCmd->forwardmove < -1.f) pCmd->buttons |= IN_BACK;
	if (pCmd->sidemove > 1.f) pCmd->buttons |= IN_MOVERIGHT;
	else if (pCmd->sidemove < -1.f) pCmd->buttons |= IN_MOVELEFT;

	if (Vars::Misc::Movement::AutoStrafe.Value != Vars::Misc::Movement::AutoStrafeEnum::Off)
		F::Misc.AutoStrafe(pLocal, pCmd);
}

static bool WarpHitAt(const Vec3& vEye, CTFPlayer* pTarget, const Vec3& vFeet,
	const Vec3& vMin, const Vec3& vMax, float flRange, const Vec3& vSwingMins,
	const Vec3& vSwingMaxs, CTFPlayer* pLocal)
{
	Vec3 vRestoreOrigin = pTarget->GetAbsOrigin();
	Vec3 vRestoreMins = pTarget->m_vecMins();
	Vec3 vRestoreMaxs = pTarget->m_vecMaxs();

	pTarget->SetAbsOrigin(vFeet);
	pTarget->m_vecMins() = vMin + PLAYER_ORIGIN_COMPRESSION;
	pTarget->m_vecMaxs() = vMax - PLAYER_ORIGIN_COMPRESSION;

	const Vec3 vEpsilon = { 0.03125f, 0.03125f, 0.03125f };
	const Vec3 vClamp = vEye.Clamp(vFeet + vMin, vFeet + vMax);
	const Vec3 vExpClamp = vEye.Clamp(vFeet + vMin - vSwingMaxs + vEpsilon, vFeet + vMax - vSwingMins - vEpsilon);
	const Vec3 vTestPoints[2] = { vClamp, vExpClamp };
	const int nTestPoints = (vExpClamp != vClamp) ? 2 : 1;

	bool bHit = false;
	CGameTrace trace = {};
	CTraceFilterHitscan filter(pLocal);
	for (int i = 0; i < nTestPoints && !bHit; i++)
	{
		Vec3 vForward; Math::AngleVectors(Math::CalcAngle(vEye, vTestPoints[i]), &vForward);
		const Vec3 vTraceEnd = vEye + vForward * flRange;

		SDK::TraceHull(vEye, vTraceEnd, {}, {}, MASK_SOLID, &filter, &trace);
		bHit = trace.m_pEnt == pTarget;
		if (!bHit)
		{
			SDK::TraceHull(vEye, vTraceEnd, vSwingMins, vSwingMaxs, MASK_SOLID, &filter, &trace);
			bHit = trace.m_pEnt == pTarget;
		}
	}

	pTarget->SetAbsOrigin(vRestoreOrigin);
	pTarget->m_vecMins() = vRestoreMins;
	pTarget->m_vecMaxs() = vRestoreMaxs;
	return bHit;
}

bool CAimbotMelee::RunAutoWarp(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd, const std::vector<Target_t>& vTargets)
{
	if (!Vars::Aimbot::Melee::AutoWarp.Value || pWeapon->GetWeaponID() == TF_WEAPON_KNIFE)
	{
		if (m_bWarpCommitting)
			ResetWarp();
		return false;
	}

	if (m_bWarpCommitting)
	{
		if (pWeapon->m_flSmackTime() > 0.f)
		{
			m_bWarpSwung = true;
			m_flWarpSmackTime = pWeapon->m_flSmackTime();
		}
		const bool bSmackTickGrace = m_bWarpSwung && pWeapon->m_flSmackTime() < 0.f
			&& !m_bWarpSmacked && m_flWarpSmackTime > 0.f
			&& I::GlobalVars->curtime <= m_flWarpSmackTime + TICK_INTERVAL + 1e-4f;
		if (!F::Ticks.m_bWarp || ++m_iWarpStep > 64 || (m_bWarpSwung && pWeapon->m_flSmackTime() < 0.f && !bSmackTickGrace))
		{
			g_CombatTelemetry.LogEvent("AUTOWARP_END", std::format(
				"{{\"step\":{},\"swung\":{},\"smacked\":{},\"tw\":{}}}",
				m_iWarpStep, m_bWarpSwung ? 1 : 0, m_bWarpSmacked ? 1 : 0, F::Ticks.m_bWarp ? 1 : 0
			));
			ResetWarp();
			return false;
		}

		auto pEntity = I::ClientEntityList->GetClientEntity(m_iWarpEnt);
		auto pTarget = pEntity && !pEntity->IsDormant() ? pEntity->As<CTFPlayer>() : nullptr;
		if (!pTarget || !pTarget->IsAlive())
		{
			ResetWarp();
			return false;
		}

		if (m_iWarpStep < m_iWarpPressAt && pWeapon->m_flSmackTime() < 0.f && !bSmackTickGrace)
			pCmd->buttons &= ~IN_ATTACK;

		const bool bChargingNow = pLocal->InCond(TF_COND_SHIELD_CHARGE);
		const bool bChargePress = (pCmd->buttons & IN_ATTACK2) && m_bChargeFired;
		if (!bChargingNow && !bChargePress)
			PlantWarpMoveTo(pLocal, pCmd, m_vWarpDest);

		const bool bShouldPress = m_iWarpStep >= m_iWarpPressAt && G::CanPrimaryAttack && pWeapon->m_flSmackTime() < 0.f && !m_bWarpSwung;
		const bool bInSwing = pWeapon->m_flSmackTime() > 0.f || bSmackTickGrace;
		if (bShouldPress || bInSwing)
		{
			Vec3 vAim = m_vWarpAim;
			float flSimTime = m_flWarpSimTime;
			bool bBacktrack = m_bWarpBacktrack;

			const Vec3 vEyeNow = pLocal->GetShootPos();
			const bool bChargeReachLive = Vars::Aimbot::Melee::ChargeReach.Value
				&& pLocal->m_iClass() == TF_CLASS_DEMOMAN
				&& (pLocal->m_flChargeMeter() >= 100.f || IsChargeBusy() || bChargingNow);
			const float flLiveRange = bChargeReachLive
				? std::max(SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon), kChargeReachDistance)
				: -1.f;
			Target_t tLive{ pTarget, TargetEnum::Player, pTarget->GetCenter(), Math::CalcAngle(vEyeNow, pTarget->GetCenter()), 0.f, 0.f, 0 };
			const bool bSolvedLive = SolveWarpAim(tLive, pLocal, pWeapon, vEyeNow, flLiveRange);
			if (bSolvedLive)
			{
				vAim = tLive.m_vAngleTo;
				bBacktrack = tLive.m_bBacktrack && tLive.m_pRecord != nullptr;
				if (bBacktrack)
					flSimTime = tLive.m_pRecord->m_flSimTime;
			}

			if (bShouldPress)
			{
				pCmd->buttons |= IN_ATTACK;
				m_bAimbotSwing = true;
				m_flPressRange = flLiveRange >= 0.f ? flLiveRange : m_flRange;
				G::AimTarget = { m_iWarpEnt, I::GlobalVars->tickcount, 0 };
				G::AimPoint = { m_vWarpDest + pLocal->m_vecViewOffset(), I::GlobalVars->tickcount };
				TryArmChargeReach(pLocal, pWeapon, pCmd, m_iWarpEnt);
			}

			if (G::Attacking = SDK::IsAttacking(pLocal, pWeapon, pCmd, true))
				F::Aimbot.m_eRanType = EWeaponType::MELEE;

			const float flSmackRef = pWeapon->m_flSmackTime() > 0.f ? pWeapon->m_flSmackTime() : m_flWarpSmackTime;
			const bool bSmackNow = bSmackTickGrace || (flSmackRef > 0.f && (I::GlobalVars->curtime + 1e-4f > flSmackRef));
			if (bSmackNow)
				m_bWarpSmacked = true;

			if (bChargePress)
			{
				// Pre-charge IN_ATTACK2 tick in frozen time: silently lock client & server eye yaw toward target (0 turn restriction).
				SDK::FixMovement(pCmd, m_vChargeAim);
				pCmd->viewangles = m_vChargeAim;
				G::PSilentAngles = true;
				m_flChargeLockYaw = m_vChargeAim.y;
				m_bChargeLockActive = true;
			}
			else if (bChargingNow)
			{
				// Active shield charge in frozen time: NEVER let viewangles jump back to mouse camera (triggers tf_playermove.cpp SnapEyeAngles).
				const float flTurnCap = CalcChargeTurnCap(pLocal) * 0.95f;
				if (!m_bChargeLockActive)
				{
					m_flChargeLockYaw = m_vChargeAim.y;
					m_bChargeLockActive = true;
				}
				const Vec3 vC = pTarget->GetAbsOrigin() + (pTarget->m_vecMins() + pTarget->m_vecMaxs()) * 0.5f;
				const float flLeadT = std::clamp(vEyeNow.DistTo(vC) / 750.f, 0.f, 0.25f);
				const Vec3 vWant = Math::CalcAngle(vEyeNow, vC + pTarget->m_vecVelocity() * flLeadT);
				const float flDesiredYaw = (bSmackNow && bSolvedLive) ? vAim.y : vWant.y;
				m_flChargeLockYaw = Math::NormalizeAngle(m_flChargeLockYaw + std::clamp(Math::DeltaAngle(flDesiredYaw, m_flChargeLockYaw), -flTurnCap, flTurnCap));

				Vec3 vCmdAng = pCmd->viewangles;
				vCmdAng.y = m_flChargeLockYaw;
				if (bSmackNow && bSolvedLive)
				{
					vCmdAng.x = vAim.x;
					if (fabsf(Math::DeltaAngle(vAim.y, m_flChargeLockYaw)) <= flTurnCap)
						vCmdAng.y = vAim.y;
					if (bBacktrack)
						pCmd->tick_count = TIME_TO_TICKS(flSimTime) + TIME_TO_TICKS(F::Backtrack.GetFakeInterp());
				}
				SDK::FixMovement(pCmd, vCmdAng);
				pCmd->viewangles = vCmdAng;
				G::PSilentAngles = true;
			}
			else
			{
				if ((bShouldPress || G::Attacking == 1 || bSmackNow) && bBacktrack)
					pCmd->tick_count = TIME_TO_TICKS(flSimTime) + TIME_TO_TICKS(F::Backtrack.GetFakeInterp());

				SDK::FixMovement(pCmd, vAim);
				pCmd->viewangles = vAim;
				G::PSilentAngles = true;
			}
		}
		else if (bChargingNow)
		{
			const float flTurnCap = CalcChargeTurnCap(pLocal) * 0.95f;
			if (!m_bChargeLockActive)
			{
				m_flChargeLockYaw = m_vChargeAim.y;
				m_bChargeLockActive = true;
			}
			const Vec3 vEyeNow = pLocal->GetShootPos();
			const Vec3 vC = pTarget->GetAbsOrigin() + (pTarget->m_vecMins() + pTarget->m_vecMaxs()) * 0.5f;
			const float flLeadT = std::clamp(vEyeNow.DistTo(vC) / 750.f, 0.f, 0.25f);
			const float flWantYaw = Math::CalcAngle(vEyeNow, vC + pTarget->m_vecVelocity() * flLeadT).y;
			m_flChargeLockYaw = Math::NormalizeAngle(m_flChargeLockYaw + std::clamp(Math::DeltaAngle(flWantYaw, m_flChargeLockYaw), -flTurnCap, flTurnCap));
			Vec3 vCmdAng = pCmd->viewangles;
			vCmdAng.y = m_flChargeLockYaw;
			SDK::FixMovement(pCmd, vCmdAng);
			pCmd->viewangles = vCmdAng;
			G::PSilentAngles = true;
		}
		else if (!bChargePress)
		{
			SDK::FixMovement(pCmd, m_vWarpAim);
			pCmd->viewangles = m_vWarpAim;
			G::PSilentAngles = true;
		}
		return true;
	}

	if (F::Ticks.m_bWarp || F::Ticks.m_bDoubletap || IsChargeBusy()
		|| pLocal->InCond(TF_COND_SHIELD_CHARGE) || pLocal->InCond(TF_COND_HALLOWEEN_KART) || F::AutoRocketJump.IsRunning())
		return false;
	if (pWeapon->m_flSmackTime() >= 0.f || !G::CanPrimaryAttack)
		return false;

	const int iMaxPacket = std::max(std::min({
		F::Ticks.m_iShiftedTicks,
		F::Ticks.m_iMaxUsrCmdProcessTicks - I::ClientState->chokedcommands - 1,
		MAX_COMMANDS - I::ClientState->chokedcommands - 1 }), 0);
	const int iSmackTicks = std::max(int(floorf((pWeapon->GetSmackDelay() + 1e-4f) / TICK_INTERVAL)) + 1, 2);
	if (iMaxPacket < iSmackTicks + 1)
		return false;

	const bool bFull = Vars::Aimbot::Melee::AutoWarpMode.Value == Vars::Aimbot::Melee::AutoWarpModeEnum::Full;
	const int iWindow = bFull ? std::max(iMaxPacket - iSmackTicks - 1, 0) : iSmackTicks;

	float flRange = SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon);
	float flHull = SDK::AttribHookValue(18, "melee_bounds_multiplier", pWeapon);
	if (pLocal->m_flModelScale() > 1.0f)
	{
		flRange *= pLocal->m_flModelScale();
		flHull *= pLocal->m_flModelScale();
	}
	const bool bChargeReachReady = Vars::Aimbot::Melee::ChargeReach.Value
		&& pLocal->m_iClass() == TF_CLASS_DEMOMAN
		&& pLocal->m_flChargeMeter() >= 100.f
		&& !pLocal->InCond(TF_COND_SHIELD_CHARGE);
	const bool bEarlyCharge = bChargeReachReady
		&& Vars::Aimbot::Melee::ChargeTiming.Value == Vars::Aimbot::Melee::ChargeTimingEnum::Early;
	const float flUseRange = bChargeReachReady ? std::max(flRange, kChargeReachDistance) : flRange;
	const Vec3 vSwingMins = { -flHull, -flHull, -flHull };
	const Vec3 vSwingMaxs = { flHull, flHull, flHull };
	const Vec3 vEyeOff = pLocal->m_vecViewOffset();
	const Vec3 vMyPos = pLocal->m_vecOrigin();

	const float flSimTurnCap = bEarlyCharge ? CalcChargeTurnCap(pLocal) * 0.95f : 360.f;
	auto fStepToward = [&](MoveStorage& tS, CTFPlayer* pTarget, bool bCharge) -> bool
	{
		const Vec3 vPrev = tS.m_MoveData.m_vecAbsOrigin;
		Vec3 vTo = pTarget->m_vecOrigin() - vPrev;
		vTo.z = 0.f;
		if (vTo.Length2D() < 1.f)
			return false;

		float flYaw = Math::Rad2Deg(atan2f(vTo.y, vTo.x));
		if (bCharge)
			flYaw = Math::NormalizeAngle(tS.m_flViewYaw + std::clamp(Math::DeltaAngle(flYaw, tS.m_flViewYaw), -flSimTurnCap, flSimTurnCap));
		tS.m_flViewYaw = flYaw;
		tS.m_MoveData.m_vecViewAngles = { 0.f, flYaw, 0.f };
		tS.m_MoveData.m_flForwardMove = 450.f;
		tS.m_MoveData.m_flSideMove = 0.f;
		tS.m_MoveData.m_flUpMove = 0.f;
		F::MoveSim.RunTick(tS);
		return bCharge || (tS.m_MoveData.m_vecAbsOrigin - vPrev).Length2D() >= 0.5f;
	};

	auto fStartChargeSim = [&](MoveStorage& tCharge)
	{
		static auto tf_demoman_charge_drain_time = H::ConVars.FindVar("tf_demoman_charge_drain_time");
		const float flDuration = SDK::AttribHookValue(tf_demoman_charge_drain_time ? tf_demoman_charge_drain_time->GetFloat() : 1.5f, "mod_charge_time", pLocal);
		tCharge.m_iCacheSlot = -1;
		tCharge.m_bCharging = true;
		tCharge.m_tGround = tCharge.m_tAir = { MoveModelEnum::Charge };
		tCharge.m_flChargeMeter = std::max(pLocal->m_flChargeMeter(), 0.f);
		tCharge.m_flChargeDrain = flDuration > 0.f ? 100.f / flDuration * TICK_INTERVAL : 100.f;
		tCharge.m_flChargeExitSpeed = pLocal->CalculateMaxSpeed(true);
		tCharge.m_flChargeExitCap = tCharge.m_tPhysics.m_flAirCap;
		tCharge.m_tPhysics.m_flAirCap = tCharge.m_tPhysics.m_flChargeSpeed;
		tCharge.m_MoveData.m_flMaxSpeed = tCharge.m_MoveData.m_flClientMaxSpeed = tCharge.m_tPhysics.m_flChargeSpeed;
	};

	CTFPlayer* pBestEnt = nullptr;
	Vec3 vBestDest = {};
	Vec3 vSolvedAngle = {};
	int iBestLen = -1;
	float flBestSimTime = 0.f;
	bool bBestBacktrack = false;
	bool bFound = false;

	for (const auto& tTarget : vTargets)
	{
		if (tTarget.m_iTargetType != TargetEnum::Player || !tTarget.m_pEntity)
			continue;
		auto pTarget = tTarget.m_pEntity->As<CTFPlayer>();
		if (!pTarget || !pTarget->IsAlive() || pTarget->IsDormant() || pTarget->m_iTeamNum() == pLocal->m_iTeamNum())
			continue;

		const Vec3 vTMin = pTarget->m_vecMins(), vTMax = pTarget->m_vecMaxs();
		const TickRecord* pRec = F::Backtrack.GetFirstValidRecord(pTarget);

		auto fTryHit = [&](const Vec3& vSimPos, int iCandidateLen) -> bool
		{
			const Vec3 vEye = vSimPos + vEyeOff;
			bool bHit = WarpHitAt(vEye, pTarget, pTarget->m_vecOrigin(), vTMin, vTMax, flUseRange, vSwingMins, vSwingMaxs, pLocal);
			if (!bHit && pRec)
				bHit = WarpHitAt(vEye, pTarget, pRec->m_vOrigin, pRec->m_vMins, pRec->m_vMaxs, flUseRange, vSwingMins, vSwingMaxs, pLocal);
			if (!bHit)
				return false;

			const Vec3 vCenter = pTarget->GetCenter();
			Target_t tCand{ pTarget, TargetEnum::Player, vCenter, Math::CalcAngle(vEye, vCenter), 0.f, vEye.DistToSqr(vCenter), 0 };
			if (!SolveWarpAim(tCand, pLocal, pWeapon, vEye, flUseRange))
				return false;

			bFound = true;
			pBestEnt = pTarget;
			iBestLen = iCandidateLen;
			bBestBacktrack = tCand.m_bBacktrack && tCand.m_pRecord != nullptr;
			flBestSimTime = bBestBacktrack ? tCand.m_pRecord->m_flSimTime : pTarget->m_flSimulationTime();
			vSolvedAngle = tCand.m_vAngleTo;
			vBestDest = vSimPos;
			return true;
		};

		MoveStorage tLS = {};
		F::MoveSim.Initialize(pLocal, tLS, false, false, false);
		Vec3 vSim = tLS.m_MoveData.m_vecAbsOrigin;

		if (bEarlyCharge)
		{
			// Early ChargeReach: swing on C_0 -> IN_ATTACK2 on C_1 (2 walk ticks C_0..C_1) -> Charge ticks C_2..C_S -> Smack on C_S
			auto fTryEarlyFrom = [&](const MoveStorage& tPreSwing, int iPreTicks) -> bool
			{
				MoveStorage tCharge = tPreSwing;
				tCharge.m_iCacheSlot = -1;
				for (int k = 0; k < 2; k++)
					fStepToward(tCharge, pTarget, false);
				Vec3 vToC = pTarget->m_vecOrigin() - tCharge.m_MoveData.m_vecAbsOrigin;
				vToC.z = 0.f;
				if (vToC.Length2D() >= 1.f)
				{
					const float flLaunchYaw = Math::Rad2Deg(atan2f(vToC.y, vToC.x));
					tCharge.m_flViewYaw = flLaunchYaw;
					tCharge.m_MoveData.m_vecViewAngles = { 0.f, flLaunchYaw, 0.f };
				}
				fStartChargeSim(tCharge);
				for (int k = 2; k <= iSmackTicks; k++)
					fStepToward(tCharge, pTarget, true);
				return fTryHit(tCharge.m_MoveData.m_vecAbsOrigin, iPreTicks);
			};

			if (fTryEarlyFrom(tLS, 0))
				break;

			if (bFull)
			{
				for (int p = 1; p <= iWindow && !bFound; p++)
				{
					const bool bMoved = fStepToward(tLS, pTarget, false);
					if (fTryEarlyFrom(tLS, p))
						break;
					if (!bMoved)
						break;
				}
			}
		}
		else
		{
			// Normal AutoWarp or Late ChargeReach: calm walk until 128u reach (charge triggers right before smack)
			if (fTryHit(vSim, 0))
				break;

			for (int t = 1; t <= iWindow && !bFound; t++)
			{
				const bool bMoved = fStepToward(tLS, pTarget, false);
				if (fTryHit(tLS.m_MoveData.m_vecAbsOrigin, t))
					break;
				if (!bMoved)
					break;
			}
		}
		if (bFound)
			break;
	}

	if (!bFound || iBestLen < 0 || !pBestEnt)
		return false;

	const int iSwingSim = bFull ? iBestLen : 0;
	const int iLen = iSwingSim + iSmackTicks + 1;
	if (iLen <= 0 || iLen > iMaxPacket)
		return false;

	m_bWarpCommitting = true;
	m_iWarpEnt = pBestEnt->entindex();
	m_iWarpStep = 0;
	m_iWarpPressAt = iSwingSim;
	m_vWarpDest = vBestDest;
	m_vWarpAim = vSolvedAngle;
	m_flWarpSimTime = flBestSimTime;
	m_bWarpBacktrack = bBestBacktrack;
	m_bWarpSwung = pWeapon->m_flSmackTime() > 0.f;
	m_flWarpSmackTime = pWeapon->m_flSmackTime();
	m_bWarpSmacked = false;

	F::Ticks.m_bWarp = true;
	F::Ticks.m_iShiftedGoal = std::max(F::Ticks.m_iShiftedTicks - iLen + 1, 0);

	g_CombatTelemetry.Trigger("AUTOWARP_COMMIT", std::format(
		"{{\"ent\":{},\"bestLen\":{},\"len\":{},\"smackT\":{},\"full\":{},\"early\":{},\"chgReady\":{},\"range\":{:.1f},\"dest\":[{:.1f},{:.1f},{:.1f}],\"pos\":[{:.1f},{:.1f},{:.1f}]}}",
		m_iWarpEnt, iBestLen, iLen, iSmackTicks, bFull ? 1 : 0, bEarlyCharge ? 1 : 0, bChargeReachReady ? 1 : 0, flUseRange,
		m_vWarpDest.x, m_vWarpDest.y, m_vWarpDest.z, vMyPos.x, vMyPos.y, vMyPos.z
	));

	if (iBestLen > 0)
		PlantWarpMoveTo(pLocal, pCmd, m_vWarpDest);

	if (m_iWarpStep >= m_iWarpPressAt)
	{
		pCmd->buttons |= IN_ATTACK;
		m_bAimbotSwing = true;
		m_flPressRange = flUseRange;
		G::AimTarget = { m_iWarpEnt, I::GlobalVars->tickcount, 0 };
		G::AimPoint = { m_vWarpDest + vEyeOff, I::GlobalVars->tickcount };
		TryArmChargeReach(pLocal, pWeapon, pCmd, m_iWarpEnt);
		if (G::Attacking = SDK::IsAttacking(pLocal, pWeapon, pCmd, true))
			F::Aimbot.m_eRanType = EWeaponType::MELEE;
	}
	if (m_bWarpBacktrack)
		pCmd->tick_count = TIME_TO_TICKS(m_flWarpSimTime) + TIME_TO_TICKS(F::Backtrack.GetFakeInterp());

	SDK::FixMovement(pCmd, m_vWarpAim);
	pCmd->viewangles = m_vWarpAim;
	if (m_iWarpStep >= m_iWarpPressAt)
		G::PSilentAngles = true;
	return true;
}

void CAimbotMelee::Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	m_bFiringSolution = false;
	if (!pWeapon || pWeapon->m_flSmackTime() <= 0.f)
		m_bAimbotSwing = false;

	if (F::Ticks.m_bDoubletap)
		F::Ticks.m_bAntiWarp = Vars::Doubletap::AntiWarp.Value && pLocal->m_hGroundEntity() && !pLocal->InCond(TF_COND_SHIELD_CHARGE);

	if (Vars::Aimbot::Melee::ChargeBot.Value
		&& pLocal->m_iClass() == TF_CLASS_DEMOMAN
		&& pLocal->InCond(TF_COND_SHIELD_CHARGE)
		&& !m_bWarpCommitting)
	{
		CBaseEntity* pFoe = nullptr;
		auto fValidFoe = [&](IClientEntity* pE) -> CBaseEntity*
		{
			if (!pE || pE->IsDormant())
				return nullptr;
			auto pP = pE->As<CTFPlayer>();
			if (!pP || !pP->IsAlive() || pP->m_iTeamNum() == pLocal->m_iTeamNum())
				return nullptr;
			return pP;
		};
		if (m_iChargeTarget > 0)
		{
			if (auto pE = I::ClientEntityList->GetClientEntity(m_iChargeTarget))
				pFoe = fValidFoe(pE);
		}
		if (!pFoe && G::AimTarget.m_iEntIndex > 0 && I::GlobalVars->tickcount - G::AimTarget.m_iTickCount <= 66)
		{
			if (auto pE = I::ClientEntityList->GetClientEntity(G::AimTarget.m_iEntIndex))
				pFoe = fValidFoe(pE);
		}
		if (pFoe)
		{
			const Vec3 vC = pFoe->GetAbsOrigin() + (pFoe->m_vecMins() + pFoe->m_vecMaxs()) * 0.5f;
			const Vec3 vEyeNow = pLocal->GetShootPos();
			const float flDist = vEyeNow.DistTo(vC);
			const float flLeadT = std::clamp(flDist / 750.f, 0.f, 0.5f);
			Vec3 vAimAt = vC + pFoe->As<CTFPlayer>()->m_vecVelocity() * flLeadT;
			const Vec3 vWant = Math::CalcAngle(vEyeNow, vAimAt);
			const float flRefYaw = m_bChargeLockActive ? m_flChargeLockYaw : pCmd->viewangles.y;
			if (fabsf(Math::DeltaAngle(vWant.y, pCmd->viewangles.y)) <= Vars::Aimbot::Melee::ChargeBotFOV.Value
				|| m_bChargeLockActive)
			{
				const float flTurnCap = CalcChargeTurnCap(pLocal) * 0.95f;
				const float flNewYaw = Math::NormalizeAngle(flRefYaw + std::clamp(Math::DeltaAngle(vWant.y, flRefYaw), -flTurnCap, flTurnCap));
				m_flChargeLockYaw = flNewYaw;
				m_bChargeLockActive = true;
				pCmd->viewangles.y = flNewYaw;
			}
		}
	}
	else if (!pLocal->InCond(TF_COND_SHIELD_CHARGE) && m_eChargeState == ChargeState::Idle && !m_bWarpCommitting)
	{
		m_bChargeLockActive = false;
	}

	if (Vars::Aimbot::Melee::ChargeReach.Value
		&& pLocal->m_iClass() == TF_CLASS_DEMOMAN && pWeapon->m_flSmackTime() > 0.f)
	{
		switch (m_eChargeState)
		{
		case ChargeState::Tracking:
			if (pLocal->InCond(TF_COND_SHIELD_CHARGE) || pLocal->m_flChargeMeter() < 100.f)
			{
				m_eChargeState = ChargeState::Idle;
				m_iChargeTarget = -1;
			}
			else
			{
				if (m_iChargeTarget > 0)
				{
					if (auto pE = I::ClientEntityList->GetClientEntity(m_iChargeTarget); pE && !pE->IsDormant())
					{
						if (auto pFoe = pE->As<CTFPlayer>(); pFoe && pFoe->IsAlive() && pFoe->m_iTeamNum() != pLocal->m_iTeamNum())
						{
							const Vec3 vC = pFoe->GetCenter();
							const Vec3 vEyeNow = pLocal->GetShootPos();
							const float flRem = std::max(pWeapon->m_flSmackTime() - I::GlobalVars->curtime, 0.f);
							const float flLeadT = std::clamp(vEyeNow.DistTo(vC) / 750.f, 0.f, std::max(flRem, TICK_INTERVAL));
							m_vChargeAim = Math::CalcAngle(vEyeNow, vC + pFoe->m_vecVelocity() * flLeadT);
						}
					}
				}
				if (m_flLastSmackTime != pWeapon->m_flSmackTime())
					m_iChargeTicks = 0;
				m_iChargeTicks++;
				const bool bEarly = Vars::Aimbot::Melee::ChargeTiming.Value == Vars::Aimbot::Melee::ChargeTimingEnum::Early;
				const float flCurTime = I::GlobalVars->curtime;
				// Exact TF2 ItemPostFrame ordering:
				// - Early: press IN_ATTACK2 on C_1 (1 tick after IN_ATTACK so PrimaryAttack/EndClassSpecialSkill never cancels charge).
				// - Late: press IN_ATTACK2 on C_{S-1} (exact tick before curtime > m_flSmackTime so Smack() runs on C_S with TF_COND_SHIELD_CHARGE).
				const bool bNextTickSmacks = (flCurTime + TICK_INTERVAL - 1e-4f) > pWeapon->m_flSmackTime();
				const bool bTriggerCharge = bEarly ? (m_iChargeTicks >= 1) : bNextTickSmacks;
				m_flLastSmackTime = pWeapon->m_flSmackTime();
				m_iLastSmackTicks = TIME_TO_TICKS(std::max(pWeapon->m_flSmackTime() - flCurTime, 0.f));
				if (bTriggerCharge)
				{
					bool bBaseAlreadyHits = false;
					if (!bEarly && m_iChargeTarget > 0)
					{
						if (auto pE = I::ClientEntityList->GetClientEntity(m_iChargeTarget); pE && !pE->IsDormant())
						{
							if (auto pFoe = pE->As<CTFPlayer>(); pFoe && pFoe->IsAlive())
							{
								float flBaseR = SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon);
								float flHullR = SDK::AttribHookValue(18, "melee_bounds_multiplier", pWeapon);
								if (pLocal->m_flModelScale() > 1.f) { flBaseR *= pLocal->m_flModelScale(); flHullR *= pLocal->m_flModelScale(); }
								bBaseAlreadyHits = WarpHitAt(pLocal->GetShootPos(), pFoe, pFoe->m_vecOrigin(), pFoe->m_vecMins(), pFoe->m_vecMaxs(),
									flBaseR, { -flHullR, -flHullR, -flHullR }, { flHullR, flHullR, flHullR }, pLocal);
							}
						}
					}

					if (!bBaseAlreadyHits)
					{
						SDK::FixMovement(pCmd, m_vChargeAim);
						pCmd->viewangles.x = m_vChargeAim.x;
						pCmd->viewangles.y = m_vChargeAim.y;
						pCmd->buttons |= IN_ATTACK2;
						m_bChargeFired = true;
						m_flChargeLockYaw = m_vChargeAim.y;
						m_bChargeLockActive = true;
						G::PSilentAngles = true;
						if (!F::Ticks.m_bDoubletap && !F::Ticks.m_bWarp)
							G::SendPacket = true;
						if (F::Ticks.m_bDoubletap && F::Ticks.GetTicks(pWeapon) > 0)
						{
							F::Ticks.m_bDoubletap = true;
							F::Ticks.m_iShiftedGoal = std::min(F::Ticks.m_iShiftedGoal, std::max(F::Ticks.m_iShiftedTicks - std::max(m_iLastSmackTicks, 1), 0));
						}
					}
					g_CombatTelemetry.LogEvent("CHARGEREACH_TRIGGER", std::format(
						"{{\"early\":{},\"skipBase\":{},\"ct\":{:.4f},\"smack\":{:.4f},\"cTicks\":{},\"yaw\":{:.2f},\"warp\":{}}}",
						bEarly ? 1 : 0, bBaseAlreadyHits ? 1 : 0, flCurTime, pWeapon->m_flSmackTime(),
						m_iChargeTicks, m_vChargeAim.y, F::Ticks.m_bWarp ? 1 : 0
					));
					m_iChargeTarget = -1;
					m_eChargeState = ChargeState::Idle;
				}
				else if (m_iChargeTicks > 30)
				{
					m_eChargeState = ChargeState::Idle;
					m_iChargeTarget = -1;
				}
			}
			break;
		case ChargeState::Aim:
			if (pWeapon->m_flSmackTime() <= 0.f)
			{
				m_eChargeState = ChargeState::Idle;
				m_iChargeTarget = -1;
			}
			else
			{
				pCmd->viewangles.x = m_vChargeAim.x;
				pCmd->viewangles.y = m_vChargeAim.y;
				pCmd->buttons |= IN_ATTACK2;
				m_bChargeFired = true;
				if (!F::Ticks.m_bDoubletap && !F::Ticks.m_bWarp)
					G::SendPacket = true;
				if (F::Ticks.m_bDoubletap && F::Ticks.GetTicks(pWeapon) > 0)
				{
					const int iTicksToSmack = TIME_TO_TICKS(std::max(pWeapon->m_flSmackTime() - I::GlobalVars->curtime, 0.f));
					F::Ticks.m_bDoubletap = true;
					F::Ticks.m_iShiftedGoal = std::min(F::Ticks.m_iShiftedGoal, std::max(F::Ticks.m_iShiftedTicks - std::max(iTicksToSmack, 1), 0));
				}
				m_iChargeTarget = -1;
				m_eChargeState = ChargeState::Idle;
			}
			break;
		default:
			break;
		}
	}
	else if (pWeapon->m_flSmackTime() <= 0.f
		|| !Vars::Aimbot::Melee::ChargeReach.Value
		|| pLocal->m_iClass() != TF_CLASS_DEMOMAN)
	{
		m_eChargeState = ChargeState::Idle;
		m_iChargeTarget = -1;
		m_bChargeFired = false;
	}

	static int iStaticAimType = Vars::Aimbot::General::AimType.Value;
	const int iLastAimType = iStaticAimType;
	const int iRealAimType = Vars::Aimbot::General::AimType.Value;

	if (pWeapon->m_flSmackTime() > 0.f && !iRealAimType && iLastAimType)
		Vars::Aimbot::General::AimType.Value = iLastAimType;
	iStaticAimType = Vars::Aimbot::General::AimType.Value;

	if (F::AimbotGlobal.ShouldHoldAttack(pWeapon))
		pCmd->buttons |= IN_ATTACK;
	if (!Vars::Aimbot::General::AimType.Value
		|| !F::AimbotGlobal.ShouldAim() && pWeapon->m_flSmackTime() < 0.f)
		return;

	m_mRecordMap.clear(); m_mPaths.clear();
	m_iDoubletapTicks = F::Ticks.GetTicks(pWeapon);

	if (RunSapper(pLocal, pWeapon, pCmd))
		return;

	std::vector<Target_t> vTargets;
	{ PERF_SCOPE("Melee.ManageTargets"); vTargets = F::AimbotGlobal.ManageTargets(GetTargets, pLocal, pWeapon, Vars::Aimbot::General::TargetSelectionMelee.Value); }

	if (m_bWarpCommitting && RunAutoWarp(pLocal, pWeapon, pCmd, vTargets))
		return;

	if (vTargets.empty())
		return;

	int iSwingOffset = 0;
	if (!m_iDoubletapTicks && Vars::Aimbot::General::AutoShoot.Value
		&& F::PacketBuffer.CanMeleeBufferSwing(pLocal, pWeapon, iSwingOffset))
	{
		m_mRecordMap.clear(); m_mPaths.clear();
		m_vEyePos = pLocal->GetShootPos();
		m_flRange = pWeapon->GetSwingRange();
		m_iSimulatedTicks = m_iSwingTicks = 0;

		for (auto& tTarget : vTargets)
		{
			if (CanHit(tTarget, pLocal, pWeapon) != 1)
				continue;

			if (Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::LegitForBots
				&& !F::BotUtils.IsLegitAimReady(tTarget.m_pEntity->entindex()))
				continue;

			pCmd->buttons &= ~IN_ATTACK;
			if (tTarget.m_bBacktrack && tTarget.m_pRecord)
				pCmd->tick_count = TIME_TO_TICKS(tTarget.m_pRecord->m_flSimTime) + TIME_TO_TICKS(F::Backtrack.GetFakeInterp());

			Aim(pCmd, tTarget.m_vAngleTo);
			if (Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::Silent
				|| Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::Locking)
			{
				SDK::FixMovement(pCmd, tTarget.m_vAngleTo);
				pCmd->viewangles = tTarget.m_vAngleTo;
				G::PSilentAngles = true;
			}

			G::AimTarget = { tTarget.m_pEntity->entindex(), I::GlobalVars->tickcount, 0 };
			G::AimPoint = { tTarget.m_vPos, I::GlobalVars->tickcount };
			DrawVisuals(pLocal, pWeapon, pCmd, tTarget, m_mPaths);
			F::PacketBuffer.RequestMeleeSwing(pCmd->command_number - iSwingOffset);
			G::SendPacket = true;
			return;
		}
	}

	UpdateInfo(pLocal, pWeapon, pCmd, vTargets);
	bool bHitAny = false;
	for (auto& tTarget : vTargets)
	{
		const auto iResult = CanHit(tTarget, pLocal, pWeapon);
		if (!iResult) continue;
		bHitAny = true;
		m_bFiringSolution = true;
		G::AimTarget = { tTarget.m_pEntity->entindex(), I::GlobalVars->tickcount, 0 };
		if (iResult == 2)
		{
			G::AimPoint = { tTarget.m_vPos, I::GlobalVars->tickcount };
			Aim(pCmd, tTarget.m_vAngleTo);
			TryArmChargeReach(pLocal, pWeapon, pCmd, tTarget.m_pEntity->entindex());
			break;
		}

		if (Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::LegitForBots)
		{
			G::AimTarget = { tTarget.m_pEntity->entindex(), I::GlobalVars->tickcount, 0 };
			G::AimPoint = { tTarget.m_vPos, I::GlobalVars->tickcount };
			Aim(pCmd, tTarget.m_vAngleTo);
		}

		if (Vars::Aimbot::General::AutoShoot.Value && pWeapon->m_flSmackTime() < 0.f && G::CanPrimaryAttack)
		{
			const int iBank = F::Ticks.m_iShiftedTicks;
			const bool bPress = m_bShouldSwing || iBank >= m_iSwingTicks;
			if (bPress && (Vars::Aimbot::General::AimType.Value != Vars::Aimbot::General::AimTypeEnum::LegitForBots
				|| F::BotUtils.IsLegitAimReady(tTarget.m_pEntity->entindex())))
			{
				pCmd->buttons |= IN_ATTACK;
				m_bAimbotSwing = true;
				m_flPressRange = m_flRange;
				G::AimTarget = { tTarget.m_pEntity->entindex(), I::GlobalVars->tickcount, 0 };
			}
			const bool bDumpUsable = Vars::Doubletap::Doubletap.Value && !F::Ticks.m_bWarp && !F::AutoRocketJump.IsRunning();
			const bool bDumpReady = m_iDoubletapTicks > 0 || (bDumpUsable && iBank >= m_iSwingTicks);
			if (bDumpReady && !IsChargeBusy() && !F::Ticks.m_bDoubletap)
			{
				F::Ticks.m_bDoubletap = true;
				F::Ticks.m_iShiftedGoal = std::min(F::Ticks.m_iShiftedGoal, std::max(iBank - std::max(m_iSwingTicks, 1), 0));
			}
		}

		if (Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::LegitForBots
			&& pWeapon->m_flSmackTime() < 0.f && G::CanPrimaryAttack && pCmd->buttons & IN_ATTACK)
			F::BotUtils.LockLegitAim(tTarget.m_pEntity->entindex(), std::max(int(TIME_TO_TICKS(pWeapon->GetSmackDelay())), 1));

		if (G::Attacking = SDK::IsAttacking(pLocal, pWeapon, pCmd, true))
			F::Aimbot.m_eRanType = EWeaponType::MELEE;
		TryArmChargeReach(pLocal, pWeapon, pCmd, tTarget.m_pEntity->entindex());
		if (G::Attacking == 1)
		{
			if (tTarget.m_bBacktrack)
				pCmd->tick_count = TIME_TO_TICKS(tTarget.m_pRecord->m_flSimTime) + TIME_TO_TICKS(F::Backtrack.GetFakeInterp());
			if (pWeapon->GetWeaponID() == TF_WEAPON_KNIFE && (F::AutoTrickstab.IsCommitting() || Vars::Aimbot::Melee::AutoBackstab.Value))
			{
				const Vec3 vPEye = tTarget.m_pEntity->IsPlayer() ? H::Entities.GetEyeAngles(tTarget.m_pEntity->entindex()) : Vec3{};
				const Vec3 vPO = tTarget.m_pRecord ? tTarget.m_pRecord->m_vOrigin : tTarget.m_pEntity->m_vecOrigin();
				const Vec3 vPE = tTarget.m_pEntity->m_vecOrigin();
				g_CombatTelemetry.LogEvent("KNIFE_ATTACK", std::format(
					"{{\"ent\":{},\"cmd\":{},\"ctc\":{},\"bt\":{},\"recSim\":{:.4f},\"liveSim\":{:.4f},\"lerp\":{:.4f},\"recAng\":{:.2f},\"liveAng\":{:.2f},\"aim\":[{:.2f},{:.2f}],\"myEye\":[{:.1f},{:.1f},{:.1f}],\"recPos\":[{:.1f},{:.1f},{:.1f}],\"livePos\":[{:.1f},{:.1f},{:.1f}],\"tcommit\":{}}}",
					tTarget.m_pEntity->entindex(), pCmd->command_number, pCmd->tick_count, tTarget.m_bBacktrack ? 1 : 0,
					tTarget.m_pRecord ? tTarget.m_pRecord->m_flSimTime : 0.f, tTarget.m_pEntity->m_flSimulationTime(),
					F::Backtrack.GetFakeInterp(),
					tTarget.m_pRecord ? tTarget.m_pRecord->m_vEyeAngles.y : vPEye.y, vPEye.y,
					tTarget.m_vAngleTo.x, tTarget.m_vAngleTo.y,
					m_vEyePos.x, m_vEyePos.y, m_vEyePos.z,
					vPO.x, vPO.y, vPO.z, vPE.x, vPE.y, vPE.z,
					F::AutoTrickstab.IsCommitting() ? 1 : 0
				));
			}
		}
		else
		{
			m_vEyePos = pLocal->GetShootPos();
			Aim(G::CurrentUserCmd->viewangles, Math::CalcAngle(m_vEyePos, tTarget.m_vPos), tTarget.m_vAngleTo);
		}
		DrawVisuals(pLocal, pWeapon, pCmd, tTarget, m_mPaths);

		Aim(pCmd, tTarget.m_vAngleTo);
		if (pWeapon->m_flSmackTime() > 0.f
			&& (Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::Silent
			|| Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::Locking))
		{
			SDK::FixMovement(pCmd, tTarget.m_vAngleTo);
			pCmd->viewangles = tTarget.m_vAngleTo;
			G::PSilentAngles = true;
		}
		break;
	}

	if (!bHitAny && (pCmd->buttons & IN_ATTACK) && G::CanPrimaryAttack && pWeapon->m_flSmackTime() < 0.f)
	{
		for (const auto& tTarget : vTargets)
		{
			if (tTarget.m_iTargetType == TargetEnum::Player && tTarget.m_pEntity
				&& pLocal->m_vecOrigin().DistToSqr(tTarget.m_pEntity->m_vecOrigin()) <= 450.f * 450.f)
			{
				TryArmChargeReach(pLocal, pWeapon, pCmd, tTarget.m_pEntity->entindex());
				break;
			}
		}
	}

	if (!bHitAny && Vars::Aimbot::General::AutoShoot.Value)
		RunAutoWarp(pLocal, pWeapon, pCmd, vTargets);
}

static inline int GetAttachment(CBaseObject* pBuilding, int i)
{
	int iAttachment = pBuilding->GetBuildPointAttachmentIndex(i);
	if (pBuilding->IsSentrygun() && pBuilding->m_iUpgradeLevel() > 1)
		iAttachment = 3;
	return iAttachment;
}

bool CAimbotMelee::FindNearestBuildPoint(CBaseObject* pBuilding, CTFPlayer* pLocal, Vec3& vPoint)
{
	bool bFoundPoint = false;

	m_vEyePos = pLocal->GetShootPos();
	static auto tf_obj_max_attach_dist = H::ConVars.FindVar("tf_obj_max_attach_dist");
	float flNearestPoint = tf_obj_max_attach_dist->GetFloat();

	for (int i = 0; i < pBuilding->GetNumBuildPoints(); i++)
	{
		Vector vOrigin;
		if (pBuilding->GetAttachment(GetAttachment(pBuilding, i), vOrigin))
		{
			if (!SDK::VisPos(pLocal, pBuilding, m_vEyePos, vOrigin))
				continue;

			float flDist = (vOrigin - pLocal->m_vecOrigin()).Length();
			if (flDist < flNearestPoint)
			{
				flNearestPoint = flDist;
				vPoint = vOrigin;
				bFoundPoint = true;
			}
		}
	}

	return bFoundPoint;
}

bool CAimbotMelee::RunSapper(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	PERF_SCOPE("Melee.RunSapper");
	if (pWeapon->GetWeaponID() != TF_WEAPON_BUILDER || SDK::AttribHookValue(0, "set_dmg_apply_to_sapper", pWeapon) <= 0)
		return false;

	const Vec3 vLocalPos = F::Ticks.GetShootPos();
	const Vec3 vLocalAngles = I::EngineClient->GetViewAngles();

	std::vector<Target_t> vTargets;
	for (auto pEntity : H::Entities.GetGroup(EntityEnum::BuildingEnemy))
	{
		if (F::AimbotGlobal.ShouldIgnore(pEntity, pLocal, pWeapon))
			continue;

		auto pBuilding = pEntity->As<CBaseObject>();
		if (pBuilding->m_bHasSapper() || !pBuilding->IsInValidTeam())
			continue;

		Vec3 vPoint;
		if (!FindNearestBuildPoint(pBuilding, pLocal, vPoint))
			continue;

		Vec3 vAngleTo = Math::CalcAngle(vLocalPos, vPoint);
		const float flFOVTo = Math::CalcFov(vLocalAngles, vAngleTo);
		const float flDistTo = vLocalPos.DistToSqr(vPoint);
		if (!F::AimbotGlobal.InAimFOV(flFOVTo))
			continue;

		vTargets.emplace_back(pBuilding, TargetEnum::Unknown, vPoint, vAngleTo, flFOVTo, flDistTo);
	}
	F::AimbotGlobal.SortTargetsPre(vTargets, Vars::Aimbot::General::TargetSelectionMeleeEnum::Distance);
	if (vTargets.empty())
		return true;

	auto& tTarget = vTargets.front();

	bool bShouldAim = true;
	if (Vars::Aimbot::General::AutoShoot.Value)
		pCmd->buttons |= IN_ATTACK;
	else
		bShouldAim = pCmd->buttons & IN_ATTACK;
	if (Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::Silent)
		bShouldAim &= !I::ClientState->chokedcommands && F::Ticks.CanChoke(true);

	if (bShouldAim)
	{
		G::AimTarget = { tTarget.m_pEntity->entindex(), I::GlobalVars->tickcount };
		G::AimPoint = { tTarget.m_vPos, I::GlobalVars->tickcount };

		G::Attacking = true;

		Aim(pCmd->viewangles, Math::CalcAngle(m_vEyePos, tTarget.m_vPos), tTarget.m_vAngleTo);
		tTarget.m_vAngleTo.x = pCmd->viewangles.x;
		Aim(pCmd, tTarget.m_vAngleTo);
	}

	return true;
}
