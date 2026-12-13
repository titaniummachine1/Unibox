#include "AimbotMelee.h"
#include "AutoTrickstab.h"
#include "MeleeSwingTrace.h"
#include "MeleeReach.h"
#include "MeleeTiming.h"
#include "CombatTelemetry.h"
#include "MeleePlanPolicy.h"
#include "MeleePlanningCapture.h"
#include "MeleePreview.h"
#include "../../../Utils/Profiler/Profiler.h"

// Backstab dot epsilon (TF2 behind-plane test; Rijin uses the same value).
constexpr float MELEE_BEHIND_EPS = 0.0031f;
// Range at which the non-warp charge press may arm (HU).
constexpr float MELEE_CHARGE_ARM_DIST = 450.f;

#include "../Aimbot.h"
#include "../AutoRocketJump/AutoRocketJump.h"
#include "../../Misc/Misc.h"
#include "../../Simulation/MovementSimulation/MovementSimulation.h"
#include "../../EnginePrediction/EnginePrediction.h"
#include "../../Ticks/Ticks.h"
#include "../../PacketManip/PacketBuffer/PacketBuffer.h"
#include "../../PacketManip/PacketTiming.h"
#include "../../Createmove/CommandMovement.h"
#include "../../Visuals/Visuals.h"
#include "../../NavBot/BotUtils.h"
#include "../../AntiCheatCompatibility/AntiCheatCompatibility.h"

static constexpr float kChargeReachDistance = 128.f;

// Real game-movement sim (Rijin), shared with AutoTrickstab: SetupMove -> ProcessMovement ->
// FinishMove on a deep-copied player state. The warp plan uses this so the simulated charge
// arrival equals the server's exactly (no approximated physics).
bool MeleeEngineBegin(CTFPlayer* pLocal, int iSequence);
void MeleeEngineEnd(CTFPlayer* pLocal);
bool MeleeEngineStep(CTFPlayer* pLocal, MoveStorage& tStorage, int iSequence, int iStep, bool bPath, int iButtonsOverride = -1);

namespace
{
	MoveStorage s_tMeleePlanningState = {};
	int s_iMeleePlanningSequence = 0;
}

void CaptureMeleePlanningState(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, int iSequence)
{
	s_iMeleePlanningSequence = 0;
	if (!pLocal || !pWeapon || !pLocal->IsAlive() || iSequence <= 0
		|| G::PrimaryWeaponType != EWeaponType::MELEE
		|| ((F::Ticks.m_bWarp || F::Ticks.m_bDoubletap) && !g_CombatTelemetry.IsCapturing())
		|| !(Vars::Aimbot::Melee::AutoWarp.Value || Vars::Aimbot::Melee::AutoTrickstab.Value))
		return;
	MoveStorage tState = {};
	if (!F::MoveSim.Initialize(pLocal, tState, false, false, false) || tState.m_bFailed)
		return;
	s_tMeleePlanningState = std::move(tState);
	s_iMeleePlanningSequence = iSequence;
}

bool GetMeleePlanningState(CTFPlayer* pLocal, int iSequence, MoveStorage& tOut)
{
	if (iSequence <= 0 || iSequence != s_iMeleePlanningSequence
		|| s_tMeleePlanningState.m_pPlayer != pLocal || s_tMeleePlanningState.m_bFailed)
		return false;
	tOut = s_tMeleePlanningState;
	tOut.m_iCacheSlot = -1;
	return true;
}

static constexpr bool ShouldTryMeleeHull(bool bLineHitTarget, float flLineFraction)
{
	return !bLineHitTarget && MeleeNeedsHullFallback(flLineFraction);
}
static_assert(ShouldTryMeleeHull(false, 1.f));
static_assert(!ShouldTryMeleeHull(false, 0.5f));
static_assert(!ShouldTryMeleeHull(true, 0.5f));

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

			// Theoretical melee reach sphere: if the closest point of his AABB is
			// further than any sequence can ever cover, the model is not acquired at
			// all - no record pass, no swing trace, no warp solve.
			if (!MeleeReach::Within(pLocal, pWeapon, pEntity, vLocalPos))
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

// Closest point of a world box to the eye, for aiming. When the eye is INSIDE
// the box the closest point is the eye itself and CalcAngle(eye, eye) yields
// {0,0,0} - the swing then traces world-east regardless of where the foe is
// (telemetry: smack-tick aim [0.00, 0.00] on point-blank warp arrivals).
// Degenerate case aims at the box centre instead.
// Swing/hit aiming is ALWAYS the closest point on the target AABB
// (user rule): never center or forecast-center aims. The only
// exception is the degenerate eye-inside-box case below, where the
// closest point is the eye itself and the center is the sole
// non-degenerate aim.
static inline Vec3 MeleeAimPoint(const Vec3& vEye, const Vec3& vBoxMins, const Vec3& vBoxMaxs)
{
	const Vec3 vClosest = vEye.Clamp(vBoxMins, vBoxMaxs);
	if (vEye.DistTo(vClosest) < 1.f)
		return (vBoxMins + vBoxMaxs) * 0.5f;
	return vClosest;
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

// One source (MeleeTiming), two named horizons: sim = 13 (how far ahead we simulate),
// resolve = 14 (the command the smack processes on). bVar selects which.
// The knife used to hard-return 0 here, which zeroed m_iSimulatedTicks and made the
// whole prediction path early-return for spy: no movement simulation, no paths, and the
// swing only ever fired once the target was already in range. The knife has the same
// m_flSmackDelay as every other melee (CTFWeaponBase::GetSmackDelay reads weapon data),
// so it gets the same horizons; backstab validity is still gated by CanBackstab.
static inline int GetSwingTime(CTFWeaponBase* pWeapon, bool bVar = true)
{
	const auto tTiming = MeleeTiming::GetSwingTiming(pWeapon);
	return bVar ? tTiming.m_iSimTicks : tTiming.m_iResolveTicks;
}

static bool SwingCancelsShieldCharge(CTFPlayer* pLocal)
{
	auto& vWearables = pLocal->m_hMyWearables();
	for (int i = 0; i < vWearables.Count(); ++i)
	{
		auto pWearable = vWearables[i].Get();
		if (pWearable && pWearable->GetClassID() == ETFClassID::CTFWearableDemoShield)
			return SDK::AttribHookValue(0, "attack_not_cancel_charge", pWearable) <= 0;
	}
	return true;
}

// Dedicated melee press-tick predicate (user): SDK::IsAttacking for
// non-knife melee is smack-tick equality (m_flSmackTime == tickBase-1) -
// true only when the smack RESOLVES, never when the swing initiates.
// Press-side logic (tick planting, swing truth) needs initiation truth:
// attack button down, weapon ready, no swing already in flight.
static bool IsMeleeAttacking(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, const CUserCmd* pCmd)
{
	if (!pLocal || !pWeapon || !pCmd || pCmd->weaponselect)
		return false;
	if (pWeapon->GetSlot() != SLOT_MELEE)
		return false;
	return G::CanPrimaryAttack && (pCmd->buttons & IN_ATTACK) && pWeapon->m_flSmackTime() < 0.f;
}

void CAimbotMelee::PlantAttackTick(CUserCmd* pCmd, float flSimTime)
{
	const int iTick = TIME_TO_TICKS(flSimTime) + TIME_TO_TICKS(F::Backtrack.GetFakeInterp());
	pCmd->tick_count = iTick;
}

// Potential doubletap shift for swing prediction: the bank that COULD be spent
// this tick, independent of whether this CreateMove happens to be a send tick.
// CTicks::GetTicks gates on CanShift (m_bFinalTick && CanSendMove), which made the
// predicted DT length flicker frame-to-frame. Prediction needs the stable potential;
// the actual shift is still armed only on the true swing tick at the press site.
static int MeleeAvailableShiftTicks(CTFWeaponBase* pWeapon)
{
	if (F::Ticks.m_bDoubletap && F::Ticks.m_iShiftedGoal < F::Ticks.m_iShiftedTicks)
		return F::Ticks.m_iShiftedTicks - F::Ticks.m_iShiftedGoal;
	if (!Vars::Doubletap::Doubletap.Value || F::Ticks.m_iWait || F::Ticks.m_bWarp
		|| F::Ticks.m_bRecharge || F::AutoRocketJump.IsRunning())
		return 0;
	const int iChoked = I::ClientState ? I::ClientState->chokedcommands : 0;
	return std::max(std::min({ Vars::Doubletap::TickLimit.Value - 1, F::Ticks.m_iShiftedTicks,
		F::Ticks.m_iMaxShift, F::Ticks.m_iMaxUsrCmdProcessTicks - iChoked - 1,
		MAX_COMMANDS - iChoked - 1 }), 0);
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

	// Swing prediction is the fallback tier BELOW the RC stamp, so it must run
	// whenever the stamp did not fire this tick. The stamp block already ran
	// (with sim ticks zeroed, real records only) and returns on a successful
	// stamp; reaching UpdateInfo means RC could not stamp - window still
	// filling, buffer gate refused, backdated slot in cooldown, or no
	// stampable (server-known) record - and the forecast sim is exactly what
	// the fallbacks below need. Zeroing prediction merely because RC toggles
	// are on deleted the fallback entirely and left the aimbot unable to
	// swing at all in those states.
	m_iSimulatedTicks = GetSwingTime(pWeapon), m_iSwingTicks = GetSwingTime(pWeapon, false);
	m_iDoubletapTicks = MeleeAvailableShiftTicks(pWeapon);

	// The current command's movement has already been predicted. PrimaryAttack
	// ends an ordinary shield charge before the subsequent swing-delay ticks.
	// Server rule (user): ONLY swing initiation cancels charge - the moment
	// PrimaryAttack runs, EndSpecialAction kills the cond + zeroes meter
	// (unless the shield carries attack_not_cancel_charge). Decision
	// forecasts therefore drop BOTH movement (tick-0 / burst-tick cancel)
	// and range to base at swing initiation; DT potential never defers it.
	const bool bSwingCancelsCharge = pWeapon->m_flSmackTime() < 0.f
		&& pLocal->m_iClass() == TF_CLASS_DEMOMAN && pLocal->InCond(TF_COND_SHIELD_CHARGE)
		&& SwingCancelsShieldCharge(pLocal);
	if (bSwingCancelsCharge)
		m_flRange = SDK::AttribHookValue(0, "is_a_sword", pWeapon) ? 72.f : 48.f;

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
		const int iTicksToSmack = MeleeTiming::RemainingTicks(pWeapon);
		m_iSimulatedTicks = std::max(iTicksToSmack, 1);
		m_iSwingTicks = std::max(iTicksToSmack - iChargeWindow, 1);
	}

	const int iSmackLeft = pWeapon->m_flSmackTime() > 0.f
		? MeleeTiming::RemainingTicks(pWeapon)
		: m_iSwingTicks;
	m_iSimulatedTicks = std::min(m_iSimulatedTicks, iSmackLeft);

	m_bShouldSwing = m_iDoubletapTicks <= m_iSwingTicks || Vars::Doubletap::AntiWarp.Value && pLocal->m_hGroundEntity();
	m_bSimulatedLocal = false;

	if ((!Vars::Aimbot::Melee::SwingPrediction.Value || !m_iSimulatedTicks) && !m_iDoubletapTicks || !G::CanPrimaryAttack || (pWeapon->m_flSmackTime() > 0.f && !bChargeTrackingSwing))
	{
		m_iSimulatedTicks = m_iSwingTicks = 0;
		m_bWillArmDT = false; // no fresh press this tick: stale arm truth must not validate
		return;
	}

	const bool bAccountPing = Vars::Aimbot::Melee::SwingAccountPing.Value;
	std::unordered_map<int, MoveStorage> mMoveStorage;
	std::unordered_map<int, int> mTargetTicks;

	// Input honesty (user): forecast charge movement only under the LIVE
	// cond at forecast start - the same state the execution inputs start
	// from, stepped by the same engine code. The old
	// `m_bChargeFired && meter>0` term stayed true permanently after the
	// first charge ever fired, so swing-prediction forecast charged at
	// 750hu/s while the ordinary press sent only IN_ATTACK: phantom
	// closure whiffed every engagement press at 200-260hu gaps.
	// Tracking an in-flight swing (smackTime>=0) keeps the armed terms:
	// those charge inputs were really sent. When the sim swing initiates,
	// charge stops that same tick (server rule, modeled at line ~494).
	const bool bCharging = pLocal->m_iClass() == TF_CLASS_DEMOMAN
		&& (pLocal->InCond(TF_COND_SHIELD_CHARGE)
		|| (pWeapon->m_flSmackTime() >= 0.f && m_bChargeFired && pLocal->m_flChargeMeter() > 0.f));
	// Will DT actually arm on a press this tick? Mirror of the press-site
	// arm gate (bank potential + vars + not charge-busy + charge cannot
	// legally initiate + no warp/rocketjump). Forecasts key off the ACTUAL
	// execution path, never potential: unshifted presses cancel charge at
	// tick 0 and take margins; only armable presses forecast the burst.
	// Mirror on RAW bank (press site arms on m_iShiftedTicks>0): capped
	// potential (m_iDoubletapTicks) zeroed this while DT still armed,
	// validating vs sim+14 while the server posed press+4 (ent10 B).
	m_bWillArmDT = F::Ticks.m_iShiftedTicks > 0 && pWeapon->m_flSmackTime() < 0.f && G::CanPrimaryAttack
		&& Vars::Doubletap::Doubletap.Value
		&& !IsChargeBusy() && !F::Ticks.m_bDoubletap && !F::Ticks.m_bWarp && !F::AutoRocketJump.IsRunning()
		&& !(Vars::Aimbot::Melee::ChargeReach.Value && pLocal->m_iClass() == TF_CLASS_DEMOMAN
			&& pLocal->m_flChargeMeter() >= 100.f && pLocal->m_bShieldEquipped()
			&& !pLocal->InCond(TF_COND_SHIELD_CHARGE));
	// 200ms lagcomp guard (player_lagcompensation.cpp:388-395): burst cmds
	// are generated 1/tick, so a bank-N burst arrives ~N ticks after its
	// frozen tick_count. Age = N + lerp exceeds the 200ms budget for
	// N >= ~15: the server DISCARDS the planted tick and poses the foe at
	// processing time (arrival - correct). Validate those presses against
	// the foe forecast at the processing tick, not the planted record
	// (ent16: record posed, server posed ~24 ticks later, foe walked out).
	m_iDTGuardFoeOff = -1;
	m_iDTPlannedSpend = 0;
	if (m_bWillArmDT && F::Ticks.m_iShiftedTicks > 0)
	{
		const int iLerpTicks = TIME_TO_TICKS(F::Backtrack.GetFakeInterp());
		int iCorrectTicks = iLerpTicks;
		if (auto pNci = I::EngineClient->GetNetChannelInfo())
			iCorrectTicks += std::max(TIME_TO_TICKS(std::max(pNci->GetLatency(FLOW_OUTGOING), 0.f)), 0);
		// Transport accuracy (measured): spend only as deep as the lagcomp
		// budget allows (age - correct <= 13 ticks).
		// A deeper burst is stale on arrival: the server discards the
		// planted tick and poses the foe at processing time, forcing a
		// multi-tick extrapolation (ent11: 20-tick, 43hu error vs 41hu
		// slack). Capped spend validates against a near-present record.
		const int iMaxSpend = 13 + (iCorrectTicks - iLerpTicks);
		m_iDTPlannedSpend = std::min(F::Ticks.m_iShiftedTicks, iMaxSpend);
		const int iFoeOffPre = std::max(0, MeleeTiming::ResolveCommands(pWeapon) - m_iDTPlannedSpend + 1) - iLerpTicks;
		const int iAgeTicks = m_iDTPlannedSpend - iFoeOffPre;
		if ((iAgeTicks - iCorrectTicks) * TICK_INTERVAL > 0.2f)
			m_iDTGuardFoeOff = m_iDTPlannedSpend - iCorrectTicks;
	}
	F::MoveSim.Initialize(pLocal, mMoveStorage[pLocal->entindex()], false, !m_iDoubletapTicks && !bCharging, false);
	// Jump this tick must be visible to the sim: engine steps below read
	// m_bBunnyHop for their jump drive, and MoveSim's ground-accel forecast
	// from a grounded capture is exactly what whiffs on jump ticks (real
	// player goes airborne, sim keeps ground acceleration).
	if (pCmd->buttons & IN_JUMP)
		mMoveStorage[pLocal->entindex()].m_bBunnyHop = true;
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
		// Charge direction = LOCKED aim yaw (user): execution locks yaw at
		// the target >=1 tick before charge and never adjusts; the forecast
		// must charge along that same locked yaw, not the steering yaw at
		// capture (ent8: steering 144deg vs aim 180deg from live eye ->
		// ~88hu eye divergence over charge travel -> whiff).
		if (!vTargets.empty())
		{
			const Vec3 vEyeC = pLocal->GetShootPos();
			float flBestC = 1e30f;
			for (auto& tT : vTargets)
			{
				const float flDC = vEyeC.DistTo(tT.m_pEntity->m_vecOrigin());
				if (flDC < flBestC)
				{
					flBestC = flDC;
					tLocalStorage.m_flViewYaw = Math::CalcAngle(vEyeC, tT.m_pEntity->m_vecOrigin()).y;
				}
			}
			tLocalStorage.m_MoveData.m_vecViewAngles = { 0.f, tLocalStorage.m_flViewYaw, 0.f };
		}
	}
	// Continuation wishdir the forecast will step (world space): replay
	// captures THIS at press, so execution continues on the exact inputs
	// the press was proven on - press-tick cmd move can be 0 (player
	// stopped) while the forecast charges/decays at 450 (ent12: forecast
	// travel 99.5hu vs actual 7.6hu with cmd-move replay).
	{
		const auto& tLS0 = mMoveStorage[pLocal->entindex()];
		const float flYawW = Math::Deg2Rad(tLS0.m_flViewYaw);
		const float flCW = cosf(flYawW), flSW = sinf(flYawW);
		m_vForecastWishWorld = { tLS0.m_MoveData.m_flForwardMove * flCW + tLS0.m_MoveData.m_flSideMove * flSW,
			tLS0.m_MoveData.m_flForwardMove * flSW - tLS0.m_MoveData.m_flSideMove * flCW, 0.f };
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

	// Local-player forecast ticks run the game's own movement (same rule as
	// the planner/primer): ground accel, air control, friction and the jump
	// edge-lock match the server tick-for-tick. Charge ticks engine-step with the cond forced (same shared ChargeMove). Target sims stay
	// on MoveSim (engine step is local-player only).
	struct SwingPredEngineGuard_t
	{
		CTFPlayer* p;
		bool bOn;
		~SwingPredEngineGuard_t() { if (bOn) MeleeEngineEnd(p); }
	};
	const int iSwingPredSeq = I::ClientState ? I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1 : 0;
	SwingPredEngineGuard_t tSwingPredGuard{ pLocal, iSwingPredSeq > 0 && MeleeEngineBegin(pLocal, iSwingPredSeq) };
	if (!tSwingPredGuard.bOn)
	{
		static int s_iNoGuardTick = -1;
		if (I::GlobalVars && I::GlobalVars->tickcount != s_iNoGuardTick)
		{
			s_iNoGuardTick = I::GlobalVars->tickcount;
			g_CombatTelemetry.LogEventNow("FORECAST_NOGUARD", std::format(
				"{{\"seq\":{},\"tick\":{},\"pMap\":{},\"pred\":{},\"move\":{}}}",
				iSwingPredSeq, I::GlobalVars ? I::GlobalVars->tickcount : -1,
				pLocal && pLocal->GetPredDescMap() ? 1 : 0,
				I::Prediction ? 1 : 0, I::GameMovement ? 1 : 0));
		}
	}

	// Server-state init (ent14 warp): MoveSim.Initialize above copied the
	// prediction-replayed entity, whose velocity diverges from the server
	// by whole accel steps across the unacked window (prediction vel
	// (29.8,49.9) vs server (13.2,27.6) at the press cmd - 7.1hu eye error,
	// hull-edge whiff). Restore the captured server snapshot via the game's
	// own pred-copy transfer and engine-replay the unacked sent cmds with
	// their real buttons: movement/friction/ground all emerge from
	// ProcessMovement; the only manual input is cond at weapon-tick
	// boundaries (attack2 edge -> charge next tick, swing initiation ->
	// off next tick), which movement-only steps cannot run themselves.
	if (tSwingPredGuard.bOn)
	{
		// Freshness in seq space: snapshot state at its ack is fixed server
		// truth and replaying ring cmds ack+1..seq-1 reproduces the server
		// path exactly while the ack stays in the ring window. Capture
		// tickcount lags Createmove tickcount by a constant under DT shift
		// (measured 5), so tick equality/windows are unreliable; seq-ack
		// bounds the replay (warp choke 21 + ack lag 2 -> <=32) and the
		// 16-tick capture window excludes previous-engagement snapshots.
		// Replay bound = the real command being built. iSwingPredSeq
		// (lastoutgoing+choked+1) lags it under DT/warp choke manipulation
		// (ent11 charge: bound stopped ~6 cmds early, seed end origin 62hu
		// behind server press origin at equal velocity).
		const int iPressSeq = pCmd->command_number;
		const auto& tSnap = MeleeGetServerSnapshot();
		const int iLastAck = I::ClientState ? I::ClientState->last_command_ack : -1;
		if (tSnap.m_bValid && tSnap.m_iTick >= I::GlobalVars->tickcount - 16 && iPressSeq > 0 && tSnap.m_iAckSeq < iPressSeq
			&& iPressSeq - tSnap.m_iAckSeq <= 32
			&& MeleeRestoreServerSnapshot(pLocal))
		{
			auto& tLS = mMoveStorage[pLocal->entindex()];
			auto& tMv = tLS.m_MoveData;
			const float flSaveFwd = tMv.m_flForwardMove, flSaveSide = tMv.m_flSideMove;
			const Vec3 vSaveAngles = tMv.m_vecViewAngles;
			const int iSaveButtons = tMv.m_nButtons;
			tMv.m_vecAbsOrigin = pLocal->GetAbsOrigin();
			tMv.m_vecVelocity = pLocal->GetAbsVelocity();
			bool bCondOn = pLocal->InCond(TF_COND_SHIELD_CHARGE);
			float flMeter = tSnap.m_flChargeMeter;
			static auto pDrainCvar = H::ConVars.FindVar("tf_demoman_charge_drain_time");
			const float flMeterPerTick = 100.f / std::max(SDK::AttribHookValue(pDrainCvar ? pDrainCvar->GetFloat() : 1.5f, "mod_charge_time", pLocal), 0.01f) * TICK_INTERVAL;
			int iPrevBtn = I::Input->m_pCommands[tSnap.m_iAckSeq % MULTIPLAYER_BACKUP].buttons;
			// CMoveData carry-over: engine prediction keeps a persistent
			// CMoveData across cmds; m_nOldButtons entering the first replay
			// step = ack cmd's buttons. Storage Initialize copied the
			// prediction-era value (jump latched) -> replay jump blocked
			// (gamemovement.cpp:2407) -> grounded forecast eye 45hu low on
			// jump presses (ent8 warp press3: vel_z 0 vs actual 259).
			tMv.m_nOldButtons = iPrevBtn;
			for (int k = tSnap.m_iAckSeq + 1; k < iPressSeq; k++)
			{
				const auto& tRealCmd = I::Input->m_pCommands[k % MULTIPLAYER_BACKUP];
				tMv.m_flForwardMove = tRealCmd.forwardmove;
				tMv.m_flSideMove = tRealCmd.sidemove;
				tMv.m_vecViewAngles = tRealCmd.viewangles;
				if (pLocal->InCond(TF_COND_SHIELD_CHARGE) != bCondOn)
				{
					if (bCondOn)
					{
						pLocal->m_nPlayerCond() |= (1 << TF_COND_SHIELD_CHARGE);
						pLocal->_condition_bits() |= (1 << TF_COND_SHIELD_CHARGE);
					}
					else
					{
						pLocal->m_nPlayerCond() &= ~(1 << TF_COND_SHIELD_CHARGE);
						pLocal->_condition_bits() &= ~(1 << TF_COND_SHIELD_CHARGE);
					}
					pLocal->m_flMaxspeed() = pLocal->CalculateMaxSpeed();
				}
				MeleeEngineStep(pLocal, tLS, k, 0, false, tRealCmd.buttons);
				if ((tRealCmd.buttons & IN_ATTACK2) && !(iPrevBtn & IN_ATTACK2))
				{
					if (!bCondOn)
						flMeter = 100.f;
					bCondOn = true;
				}
				if ((tRealCmd.buttons & IN_ATTACK) && !(iPrevBtn & IN_ATTACK) && SwingCancelsShieldCharge(pLocal))
					bCondOn = false;
				iPrevBtn = tRealCmd.buttons;
				// Meter drain (tf_player_shared UpdateChargeMeter): cond
				// expires when the meter empties - replay must expire too
				// (ent6: replay held 750 while server charge stalled at 308).
				if (bCondOn)
				{
					flMeter -= flMeterPerTick;
					if (flMeter <= 0.f)
					{
						bCondOn = false;
						flMeter = 0.f;
					}
				}
			}
			tLS.m_bCharging = bCondOn;
			if (bCondOn)
				tLS.m_tGround.m_iModel = MoveModelEnum::Charge;
			g_CombatTelemetry.LogEventNow("SNAPSHOT_SEED", std::format(
				"{{\"ack\":{},\"seq\":{},\"steps\":{},\"org\":[{:.1f},{:.1f},{:.1f}],\"vel\":[{:.1f},{:.1f},{:.1f}],\"cond\":{}}}",
				tSnap.m_iAckSeq, iPressSeq, iPressSeq - tSnap.m_iAckSeq - 1,
				tMv.m_vecAbsOrigin.x, tMv.m_vecAbsOrigin.y, tMv.m_vecAbsOrigin.z,
				tMv.m_vecVelocity.x, tMv.m_vecVelocity.y, tMv.m_vecVelocity.z, bCondOn ? 1 : 0));
			tMv.m_flForwardMove = flSaveFwd;
			tMv.m_flSideMove = flSaveSide;
			tMv.m_vecViewAngles = vSaveAngles;
			tMv.m_nButtons = iSaveButtons;
		}
		else
		{
			static int s_iSnapSkipTick = -1;
			if (I::GlobalVars->tickcount != s_iSnapSkipTick)
			{
				s_iSnapSkipTick = I::GlobalVars->tickcount;
				g_CombatTelemetry.LogEventNow("SNAPSHOT_SKIP", std::format(
					"{{\"ack\":{},\"lastAck\":{},\"seq\":{},\"valid\":{},\"tick\":{},\"snapTick\":{}}}",
					tSnap.m_iAckSeq, iLastAck, iPressSeq, tSnap.m_bValid ? 1 : 0, I::GlobalVars->tickcount, tSnap.m_iTick));
			}
		}
	}

	m_vForecastStartOrigin = mMoveStorage[pLocal->entindex()].m_MoveData.m_vecAbsOrigin;
	m_vForecastStartVel = mMoveStorage[pLocal->entindex()].m_MoveData.m_vecVelocity;
	m_iForecastSeq = iSwingPredSeq;
	m_vForecastPackets.clear();
	m_vForecastPath.clear();
	int iMax = std::max({ m_iSimulatedTicks, m_iDoubletapTicks, MeleeTiming::ResolveCommands(pWeapon) + 1 }), iTicks = iMax; bool bSwung = false;
	Vec3 vLocalOrigin = mMoveStorage[pLocal->entindex()].m_MoveData.m_vecAbsOrigin;
	// Eye captures AFTER the smack cmd's movement (server traces in
	// PostThink): iSmackLeft steps reach the smack cmd, +1 applies its
	// movement. Was one step short (~7-11hu eye error on thin traces).
	const int iResolveAt = std::clamp(iSmackLeft + 1, 0, iMax);
	const int iTargetSteps = std::max(iResolveAt, m_iDTGuardFoeOff + 4); // guard presses validate vs processing-time foe
	Vec3 vResolveOrigin = vLocalOrigin;
	for (int i = 0; i < iTicks; i++)
	{
		{
			auto& tMoveStorage = mMoveStorage[pLocal->entindex()];
			if (i == 0 && pWeapon->m_flSmackTime() < 0.f && tMoveStorage.m_bCharging && SwingCancelsShieldCharge(pLocal)) // always: swing initiation cancels - DT burst eye can only be ahead of this forecast
			{
				// Unshifted press executes THIS tick: server stops charge at the
				// press (user rule) - cancel at forecast tick 0, not at the DT
				// horizon swing tick the burst would have used.
				tMoveStorage.m_bCharging = false;
				tMoveStorage.m_tGround = tMoveStorage.m_tAir = { MoveModelEnum::Input };
				tMoveStorage.m_MoveData.m_flForwardMove = pCmd->forwardmove;
				tMoveStorage.m_MoveData.m_flSideMove = pCmd->sidemove;
				tMoveStorage.m_MoveData.m_flMaxSpeed = tMoveStorage.m_MoveData.m_flClientMaxSpeed = pLocal->CalculateMaxSpeed(true);
				if (tMoveStorage.m_flChargeExitSpeed > 0.f)
					tMoveStorage.m_tPhysics.m_flAirCap = tMoveStorage.m_flChargeExitCap;
			}
			if (!bSwung && (!m_iDoubletapTicks || Vars::Doubletap::AntiWarp.Value && pLocal->m_hGroundEntity() || iMax - i <= m_iSwingTicks))
			{
				iTicks = std::min(std::max(i + m_iSwingTicks, MeleeTiming::ResolveCommands(pWeapon) + 1), iMax), bSwung = true;
				if (!m_iSwingTicks)
					break;

				if (tMoveStorage.m_bCharging && (bSwingCancelsCharge || (pWeapon->m_flSmackTime() < 0.f && SwingCancelsShieldCharge(pLocal)))) // swing initiation stops charge THIS tick (server rule) - DT ticks must not defer the cancel
				{
					tMoveStorage.m_bCharging = false;
					tMoveStorage.m_tGround = tMoveStorage.m_tAir = { MoveModelEnum::Input };
					tMoveStorage.m_MoveData.m_flForwardMove = pCmd->forwardmove;
					tMoveStorage.m_MoveData.m_flSideMove = pCmd->sidemove;
					tMoveStorage.m_MoveData.m_flMaxSpeed = tMoveStorage.m_MoveData.m_flClientMaxSpeed = pLocal->CalculateMaxSpeed(true);
					if (tMoveStorage.m_flChargeExitSpeed > 0.f)
						tMoveStorage.m_tPhysics.m_flAirCap = tMoveStorage.m_flChargeExitCap;
				}
				else if (m_iDoubletapTicks && tMoveStorage.m_bCharging && !Vars::Aimbot::Melee::ChargeReach.Value)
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

			// Packet capture (user): the exact cmd fields this tick steps with.
			m_vForecastPackets.push_back({ tMoveStorage.m_MoveData.m_flForwardMove, tMoveStorage.m_MoveData.m_flSideMove,
				tMoveStorage.m_flViewYaw, tMoveStorage.m_MoveData.m_vecViewAngles.x, tMoveStorage.m_MoveData.m_nButtons });

			if (tSwingPredGuard.bOn)
			{
				// Engine-step charge ticks too (cond forced per tick, restored
				// after): same shared ChargeMove the server runs, not the
				// custom MoveSim charge approximation.
				// After swing-initiation cancel (storage no longer charging)
				// the entity cond must be CLEARED for the step: SetupMove
				// derives maxspeed from cond (charge 825 vs post-cancel
				// 238, tf_player_shared.cpp:10422) and the forecast raced
				// ahead at charge wish-speed (ent4 airborne: forecast avg
				// 483 hu/s vs live 220; packet replay proven bit-identical).
				const bool bWantCharge = tMoveStorage.m_bCharging;
				const bool bLiveCharge = pLocal->InCond(TF_COND_SHIELD_CHARGE);
				const bool bCondPose = bWantCharge != bLiveCharge;
				const int iCondSave = bCondPose ? pLocal->m_nPlayerCond() : 0;
				const int iBitsSave = bCondPose ? pLocal->_condition_bits() : 0;
				const float flMaxSave = bCondPose && !bWantCharge ? pLocal->m_flMaxspeed() : 0.f;
				if (bCondPose)
				{
					if (bWantCharge)
					{
						pLocal->m_nPlayerCond() |= (1 << TF_COND_SHIELD_CHARGE);
						pLocal->_condition_bits() |= (1 << TF_COND_SHIELD_CHARGE);
					}
					else
					{
						pLocal->m_nPlayerCond() &= ~(1 << TF_COND_SHIELD_CHARGE);
						pLocal->_condition_bits() &= ~(1 << TF_COND_SHIELD_CHARGE);
						pLocal->m_flMaxspeed() = tMoveStorage.m_MoveData.m_flMaxSpeed;
					}
				}
				MeleeEngineStep(pLocal, tMoveStorage, iSwingPredSeq, i, false);
				if (bCondPose)
				{
					pLocal->m_nPlayerCond() = iCondSave;
					pLocal->_condition_bits() = iBitsSave;
					if (!bWantCharge)
						pLocal->m_flMaxspeed() = flMaxSave;
				}
			}
			else
				F::MoveSim.RunTick(tMoveStorage);

			vLocalOrigin = tMoveStorage.m_MoveData.m_vecAbsOrigin;
			m_vForecastPath.push_back(vLocalOrigin);
			if (i + 1 == iResolveAt - 1)
				m_vForecastOriginPrev = vLocalOrigin;
			if (i + 1 == iResolveAt)
			{
				vResolveOrigin = vLocalOrigin;
				m_iForecastResolveIdx = i;
				m_vForecastOriginNext = vLocalOrigin; // overwritten at resolve+1 if stepped
			}
			if (i + 1 == iResolveAt + 1)
				m_vForecastOriginNext = vLocalOrigin;
			m_bSimulatedLocal = true;
		}

		// Step targets to the same tick the eye is captured at (iResolveAt): the
		// sim record and the eye must describe the same tick. Gating on
		// m_iSimulatedTicks - m_iDoubletapTicks shrank the target horizon as the
		// bank grew, silently disabling the forecast record at full bank.
		if (i < iTargetSteps)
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
	// View-offset netvar reads (0,0,0) in some charge-prediction states
	// (EYE_FORM probe): fall back to the Initialize-captured offset, then
	// the class stand height. Tracing from the origin instead of the eye
	// guaranteed charge-tier whiffs (wire aim solved 68hu too low).
	Vec3 vEyeOff710 = pLocal->m_vecViewOffset();
	if (vEyeOff710.LengthSqr() < 1.f)
	{
		vEyeOff710 = mMoveStorage[pLocal->entindex()].m_vViewOffset;
		if (vEyeOff710.LengthSqr() < 1.f)
			vEyeOff710 = { 0.f, 0.f, 68.f };
	}
	m_vEyePos = vResolveOrigin + vEyeOff710;
	// EYE_FORM anomaly probe: forecast eye missing its view offset on
	// grounded charge presses (fEye == origin). Log only when vo != 68.
	if (std::abs(pLocal->m_vecViewOffset().z - 68.f) > 1.f || std::abs(pLocal->m_vecViewOffset().x) > 1.f || std::abs(pLocal->m_vecViewOffset().y) > 1.f)
	{
		g_CombatTelemetry.LogEventNow("EYE_FORM", std::format(
			"{{\"vo\":[{:.1f},{:.1f},{:.1f}],\"flags\":{},\"cond\":{},\"ground\":{},\"eye\":[{:.1f},{:.1f},{:.1f}]}}",
			pLocal->m_vecViewOffset().x, pLocal->m_vecViewOffset().y, pLocal->m_vecViewOffset().z,
			pLocal->m_fFlags(), pLocal->InCond(TF_COND_SHIELD_CHARGE) ? 1 : 0,
			pLocal->m_hGroundEntity().Get() ? pLocal->m_hGroundEntity().Get()->entindex() : -1,
			m_vEyePos.x, m_vEyePos.y, m_vEyePos.z));
	}
	// Range honesty mirrors movement honesty (see bCharging above):
	// 128-range only under the live cond at decision time; armed-charge
	// terms only while tracking a swing whose inputs were really sent.
	// 128-range iff cond is alive AT THE SMACK. Decision context: live cond
	// that SURVIVES swing initiation (shield without the cancel attrib -
	// ordinary forecasts contain no post-press attack2 re-initiation, and
	// a manually-charging player's swing-pred press must cancel properly
	// in plan prediction: movement AND range). Tracking context keeps the
	// armed terms: those charge inputs were really sent (ChargeReach
	// exploit = full uncanceled charge + extended range, legally reached
	// by press -> attack2 edge at meter==100, never by forcing).
	const bool bChargeRangeArmed = pLocal->m_iClass() == TF_CLASS_DEMOMAN
		&& ((pWeapon->m_flSmackTime() < 0.f && pLocal->InCond(TF_COND_SHIELD_CHARGE) && !SwingCancelsShieldCharge(pLocal))
			|| (pWeapon->m_flSmackTime() >= 0.f && (pLocal->InCond(TF_COND_SHIELD_CHARGE) || bLateChargeIdle || (m_bChargeFired && pLocal->m_flChargeMeter() > 0.f) || (m_eChargeState != ChargeState::Idle && pLocal->m_flChargeMeter() > 0.f))));
	if (!bSwingCancelsCharge && (!Vars::Aimbot::Melee::ChargeReach.Value
		|| pLocal->m_iClass() != TF_CLASS_DEMOMAN || !bChargeRangeArmed))
	{
		m_flRange = pWeapon->GetSwingRange();
	}

	// Melee movement simulation, drawn exactly like the projectile aimbot's: same
	// G::PathStorage, same colours, same duration, gated only by
	// Visuals -> Prediction -> Player path. It previously also required Swing lines
	// AND auto-shoot to be idle, so a prediction that was running every tick drew
	// nothing at all. Populate m_mPaths unconditionally (real path uses it too),
	// then emit both our path and every simulated target path.
	for (auto& [iIndex, tMoveStorage] : mMoveStorage)
		m_mPaths[iIndex] = tMoveStorage.m_vPath;

	if (Vars::Visuals::Prediction::PlayerPath.Value && !m_mPaths.empty())
	{
		G::PathStorage.clear();

		for (auto& vPath : m_mPaths | std::views::values)
		{
			if (vPath.empty())
				continue;

			float flDuration = Vars::Visuals::Prediction::PlayerDrawDuration.Value;
			if (Vars::Colors::PlayerPathIgnoreZ.Value.a)
				G::PathStorage.emplace_back(vPath, !flDuration ? -int(vPath.size()) : I::GlobalVars->curtime + flDuration, Vars::Colors::PlayerPathIgnoreZ.Value, Vars::Visuals::Prediction::PlayerPath.Value);
			if (Vars::Colors::PlayerPath.Value.a)
				G::PathStorage.emplace_back(vPath, !flDuration ? -int(vPath.size()) : I::GlobalVars->curtime + flDuration, Vars::Colors::PlayerPath.Value, Vars::Visuals::Prediction::PlayerPath.Value, true);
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

		return flPosVsTargetViewDot > MELEE_BEHIND_EPS && flPosVsOwnerViewDot > 0.5f && flViewAnglesDot > -0.3f + MELEE_BEHIND_EPS;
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

int CAimbotMelee::CanHit(Target_t& tTarget, CTFPlayer* pLocal, CTFWeaponBase* pWeapon, bool bStampContext)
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
	// First-try margin is applied PER RECORD below (forecast records
	// only): real backtrack records are server-exact poses and need the
	// full range ONLY when the press plants tick_count to the record
	// (RC stamp / warp solve / DT-shifted press; bStampContext or DT ticks
	// available): the server then poses the foe exactly at the record.
	// An unshifted ordinary press resolves against the resolve-time pose,
	// so real records need the margin too - telemetry: full-range
	// real-record presses at ~127/128hu whiffed on interp/ping pose error.
	// Future sim records always carry extrapolation error: 70%.
	// Tick-planted presses (stamp / warp solve / DT shift that will really
	// arm - arm conditions mirrored from the press site: bank potential AND
	// vars AND not charge-busy AND charge cannot legally initiate) resolve
	// against the record pose server-side: full range is server-exact. All
	// other presses resolve vs the resolve-time pose: margins apply.
	// Tick-planted = resolving cmd's tick_count is planted/shifted by construction
	// (stamp/warp plants, or a DT burst already executing). DT-ARMABLE does NOT
	// count: burst spend is bank-reserve (~13 cmds < 14 resolve offset), so the
	// smack resolves on the first NATURAL cmd after the burst at the resolve-
	// time pose - telemetry: burst ctc frozen 12 cmds (ent8), resolving cmd
	// natural -> every pred0 DT press whiffed, every pred1 press hit.
	// DT transport foe tick (user: target = what lag comp rewinds to):
	// burst cmds freeze tick_count at the press tick; natural cmds after
	// the burst resume +1 each. Resolving cmd tick = press - lerp +
	// max(0, resolve - spend + 1). Full spend (bank > resolve): frozen,
	// foe at press-lerp record. Partial (bank <= resolve): foe at a
	// near-present record - validating it against the +14 sim pose was
	// off by (bank+lerp) ticks of foe travel (ent13 whiff, bank 10).
	// Press site always drains the bank, so spend == bank here.
	const int iDTBank = m_iDTPlannedSpend > 0 ? m_iDTPlannedSpend : F::Ticks.m_iShiftedTicks;
	const bool bDTTransport = m_bWillArmDT && iDTBank > 0;
	const int iDTFoeLag = bDTTransport
		? std::max(0, MeleeTiming::ResolveCommands(pWeapon) - iDTBank + 1) : 0;
	const bool bDTFullSpend = bDTTransport && iDTFoeLag == 0;
	const bool bDTGuard = m_iDTGuardFoeOff >= 0;
	// Set when validation used a real record the smack cmd will plant
	// tick_count to (exact server pose). Cleared otherwise.
	m_bExactRewind = false;
	const bool bTickPlanted = bStampContext || F::Ticks.m_bDoubletap || bDTTransport; // DT burst: tick_count frozen for spend cmds, so the resolving cmd rewinds near the press tick
	Vec3 vSwingMins = { -flHull, -flHull, -flHull };
	Vec3 vSwingMaxs = { flHull, flHull, flHull };
	auto& vSimRecords = m_mRecordMap[tTarget.m_pEntity->entindex()];

	static thread_local std::vector<TickRecord*> vRawRecords = {};
	static thread_local std::vector<TickRecord*> vRecords = {};
	vRawRecords.clear();
	vRecords.clear();
	const bool bBackstab = (Vars::Aimbot::Melee::AutoBackstab.Value || F::AutoTrickstab.IsCommitting())
		&& pWeapon->GetWeaponID() == TF_WEAPON_KNIFE;
	// A trickstab commit resolves via BACKTRACK: the sim verifies against the
	// record foe and the press rewinds tick_count to that record's tick, so the
	// server resolves the foe at exactly the verified state (100% fidelity, no
	// prediction). Live and ghost commits alike use records; the live commit
	// takes the newest one (resize below), ghosts keep their historical walk.
	const bool bLiveCommit = F::AutoTrickstab.IsCommitting() && !F::AutoTrickstab.IsOldCommit()
		&& tTarget.m_pEntity && tTarget.m_pEntity->entindex() == F::AutoTrickstab.GetCommitTarget();
	// Resolution-cond validation (user): an ordinary press initiating the
	// swing while charging cancels the charge server-side at initiation, so
	// the smack resolves at BASE range - validate with the game's swing
	// trace under that post-cancel cond state. Warp solving excluded: its
	// plans re-initiate charge after the press (cond alive at smack by
	// construction). Knife commits have no charge to cancel.
	const bool bResolveCancelsCharge = !m_bWarpSolving && !bLiveCommit
		&& pLocal->InCond(TF_COND_SHIELD_CHARGE) && SwingCancelsShieldCharge(pLocal);
	if (F::Backtrack.GetRecords(tTarget.m_pEntity, vRawRecords))
	{
		const auto vTimeMods = GetTimeMods();

		// Simulated records are FUTURE-dated by construction: they are where the
		// target will be on the tick the smack resolves. Feeding them through the
		// lag-comp window filter dropped every one of them (future tick, has angles),
		// so swing prediction never contributed a single hit and the aimbot only ever
		// saw records the server already had - i.e. targets already in range.
		// They are appended AFTER the window filter instead: a predicted position is
		// not a lag-comp record, it is a forecast, and the swing trace validates it
		// exactly like any other (the trace is run from the simulated eye + aim).
		for (auto iTimeMod : vTimeMods)
		{
			F::Backtrack.GetValidRecords(vRawRecords, vRecords, pLocal, !(bBackstab && F::AutoTrickstab.IsCommitting() && !F::AutoTrickstab.IsOldCommit()), -TICKS_TO_TIME(iTimeMod));
			vRawRecords.swap(vRecords);
		}
		vRecords.swap(vRawRecords);
		// Lagcomp alignment (user): target equals what you lag comp TO. The
		// server rewinds the foe to resolvingCmd.tick_count - lerpTicks
		// (player_lagcompensation.cpp:385, 200ms clamp fallback). Only
		// tick-planted presses (stamp/warp/DT burst) resolve against a
		// backtrack record; an unshifted press resolves 14 ticks later
		// against the resolve-time pose - the forecast record. Real-record
		// traces for unshifted presses verified poses the server never
		// uses (ent6 err 43.25hu = bot travel record->resolve, whiff).
		// Exact-rewind melee (Rijin): the smack cmd writes tick_count =
		// recordTick + lerp, so the server poses the foe exactly at the
		// record we trace - no forecast, no fractional margin. Keep the
		// newest real record (index 0) for ordinary presses; drop the rest
		// so validation can never fall back to a predicted pose.
		if ((!bTickPlanted || bDTTransport) && !bDTGuard && !bLiveCommit && pWeapon->GetWeaponID() != TF_WEAPON_KNIFE
			&& !vRecords.empty())
		{
			if (vRecords.size() > 1)
				vRecords.resize(1);
			m_bExactRewind = true;
		}
		else if (!bTickPlanted && !bLiveCommit && pWeapon->GetWeaponID() != TF_WEAPON_KNIFE)
			vRecords.clear();
		// Full-spend DT: burst freezes tick_count at the press tick, so the
		// server poses the foe at (pressTick - lerpTicks) - select THAT record
		// by tick, never closest-by-distance (target equals what you lag
		// comp to): a closest old record traces a pose the burst never uses.
		if (bDTTransport && !bDTGuard && !m_bExactRewind && !vRecords.empty())
		{
			const int iTargetTick = (G::CurrentUserCmd ? G::CurrentUserCmd->tick_count : TIME_TO_TICKS(tTarget.m_pEntity->m_flSimulationTime()))
				- TIME_TO_TICKS(F::Backtrack.GetFakeInterp()) + iDTFoeLag;
			TickRecord* pBestT = nullptr;
			for (auto pR : vRecords)
			{
				if (!pR || pR->m_bInvalid)
					continue;
				if (!pBestT || std::abs(pR->m_nTick - iTargetTick) < std::abs(pBestT->m_nTick - iTargetTick))
					pBestT = pR;
			}
			vRecords.clear();
			if (pBestT)
				vRecords.push_back(pBestT);
				m_bExactRewind = true; // tick-selected record == server pose (no guard)
		}
		// Guard-fired DT: server poses the foe at processing time - validate
		// against the sim record at that tick (future-dated -> pred margin).
		if (bDTGuard && !vSimRecords.empty())
		{
			const int iTargetTick = (G::CurrentUserCmd ? G::CurrentUserCmd->tick_count : TIME_TO_TICKS(tTarget.m_pEntity->m_flSimulationTime())) + m_iDTGuardFoeOff;
			TickRecord* pBestG = nullptr;
			for (auto& tR : vSimRecords)
			{
				if (tR.m_bInvalid)
					continue;
				if (!pBestG || std::abs(tR.m_nTick - iTargetTick) < std::abs(pBestG->m_nTick - iTargetTick))
					pBestG = &tR;
			}
			vRecords.clear();
			if (pBestG)
				vRecords.push_back(pBestG);
		}
		if (vRecords.empty() && vSimRecords.empty())
			return false;
		if (bBackstab && F::AutoTrickstab.IsCommitting() && !F::AutoTrickstab.IsOldCommit() && vRecords.size() > 1)
			vRecords.resize(1);
		// Predicted positions last: a real record the server can resolve beats a
		// forecast when both hit, so ordering stays "server-truth first".
		// Pair the swing with the tick it actually resolves on: the LAST simulated
		// step (step 13, the tick the smack processes) tested from the eye that was
		// simulated at that same step (m_vEyePos = vResolveOrigin). Appending every
		// step paired 13 different future positions with one eye, i.e. mixed times,
		// which is why the predicted hit never validated. One tick, both actors.
		else if (!bDTTransport && !bDTGuard && !m_bExactRewind && !vSimRecords.empty())
		{
			auto& tResolveRecord = vSimRecords.front(); // emplace_front: newest = last step
			if (!tResolveRecord.m_bInvalid)
				vRecords.push_back(&tResolveRecord);
		}
	}
	else
	{
		// Live commit: the server resolves at the CURRENT command tick. The entity
		// origin is interpolated render data; the authoritative base is the latest
		// network record, extrapolated by its velocity/yaw rate to the command tick
		// (~interp ahead of the newest snapshot even at 0 ping on a local server).
		const int iCmdTick = G::CurrentUserCmd ? G::CurrentUserCmd->tick_count : TIME_TO_TICKS(tTarget.m_pEntity->m_flSimulationTime());
		// During a trickstab warp only OUR commands shift ticks: the foe stays at
		// its natural position. The server resolves against the foe at ~the claim
		// command tick (warp start), NOT the press command's shifted tick - freeze
		// there so replayed commands don't run the foe ahead of the resolution.
		const int iFoeTick = (bLiveCommit && F::AutoTrickstab.GetClaimCmdTick() > 0)
			? std::min(iCmdTick, F::AutoTrickstab.GetClaimCmdTick()) : iCmdTick;
		Vec3 vBaseOrg = tTarget.m_pEntity->m_vecOrigin();
		Vec3 vBaseVel = tTarget.m_pEntity->IsPlayer() ? tTarget.m_pEntity->As<CTFPlayer>()->m_vecVelocity() : Vec3{};
		Vec3 vBaseEye = vBaseOrg;
		Vec3 vBaseAng = {}, vBaseDelta = {};
		float flBaseSim = tTarget.m_pEntity->m_flSimulationTime();
		if (tTarget.m_pEntity->IsPlayer())
		{
			vBaseEye += tTarget.m_pEntity->As<CTFPlayer>()->m_vecViewOffset();
			vBaseAng = H::Entities.GetEyeAngles(tTarget.m_pEntity->entindex());
			vBaseDelta = H::Entities.GetDeltaAngles(tTarget.m_pEntity->entindex());
		}
		if (auto pLatest = F::Backtrack.GetLatestRecord(tTarget.m_pEntity); pLatest && !pLatest->m_bInvalid)
		{
			vBaseOrg = pLatest->m_vOrigin;
			vBaseVel = pLatest->m_vVelocity;
			vBaseEye = pLatest->m_bHasAngles ? pLatest->m_vEyePos : (vBaseOrg + (tTarget.m_pEntity->IsPlayer() ? tTarget.m_pEntity->As<CTFPlayer>()->m_vecViewOffset() : Vec3{}));
			flBaseSim = pLatest->m_flSimTime;
			if (pLatest->m_bHasAngles)
			{
				vBaseAng = pLatest->m_vEyeAngles;
				vBaseDelta = pLatest->m_vDeltaAngles;
			}
		}
		const float flLead = std::clamp(TICKS_TO_TIME(iFoeTick - TIME_TO_TICKS(flBaseSim)), 0.f, 0.25f);
		F::Backtrack.m_tRecord.m_flSimTime = TICKS_TO_TIME(iFoeTick);
		F::Backtrack.m_tRecord.m_nTick = iFoeTick;
		F::Backtrack.m_tRecord.m_vOrigin = vBaseOrg + vBaseVel * flLead;
		F::Backtrack.m_tRecord.m_vMins = tTarget.m_pEntity->m_vecMins();
		F::Backtrack.m_tRecord.m_vMaxs = tTarget.m_pEntity->m_vecMaxs();
		F::Backtrack.m_tRecord.m_bOnShot = false;
		F::Backtrack.m_tRecord.m_bInvalid = false;
		F::Backtrack.m_tRecord.m_bHasAngles = tTarget.m_pEntity->IsPlayer();
		F::Backtrack.m_tRecord.m_vEyePos = vBaseEye + vBaseVel * flLead;
		F::Backtrack.m_tRecord.m_vEyeAngles = vBaseAng + vBaseDelta * flLead;
		F::Backtrack.m_tRecord.m_vDeltaAngles = vBaseDelta;
		F::Backtrack.m_tRecord.m_flModelScale = tTarget.m_pEntity->As<CBaseAnimating>()->m_flModelScale();
		F::Backtrack.m_tRecord.m_pRenderBones.reset();
		if (tTarget.m_pEntity->IsPlayer())
		{
			F::Backtrack.SetSettingUpBones(true);
			const bool bSetup = tTarget.m_pEntity->As<CBaseAnimating>()->SetupAimBones(F::Backtrack.m_tRecord.m_aBones, MAXSTUDIOBONES, BONE_USED_BY_HITBOX, tTarget.m_pEntity->m_flSimulationTime());
			F::Backtrack.SetSettingUpBones(false);
			if (!bSetup)
				return false;
		}

		vRecords.push_back(&F::Backtrack.m_tRecord);
	}

	// Ordinary exact presses plant tick_count on the smack cmd (Rijin):
	// target = recTick (K=0). Validation poses the foe AT the record to
	// match (see vRecOrigin below).
	const bool bPlantExact = m_bExactRewind;
	for (auto pRecord : vRecords)
	{
		// Adaptive plant offset: K = clamp(recAge-1, 0, 3) puts guard age
		// (14 + recAge - K ticks vs correct=lerp+latency; latency cancels
		// in the delta) at 15 (accepted, delta -0.195; tickcounts lockstep
		// on listen so this is deterministic) with the foe pose tick at
		// press-1: a SEEN tick posed from records exactly (recAge<=1 =>
		// pose is the record itself, 0.0 error - aligned means 0.0).
		// Extrapolation only ever covers unseen ticks (recAge>=2).
		int iExactK = 3;
		// Stamp context poses the foe at record+K too (same adaptive offset as
		// exact-rewind presses): K=clamp(recAge-1,0,3) puts the pose at most
		// 3 ticks past the record - unseen ticks only, seen ticks record-exact.
		if (bPlantExact || bStampContext)
		{
			const int iLatTicks = I::EngineClient->GetNetChannelInfo()
				? std::max(TIME_TO_TICKS(std::max(I::EngineClient->GetNetChannelInfo()->GetLatency(FLOW_OUTGOING), 0.f)), 0) : 0;
			const int iRecAge = std::max(0, I::GlobalVars->tickcount - pRecord->m_nTick - iLatTicks);
			iExactK = std::clamp(iRecAge - 1, 0, 3); // age = 14+recAge-K = 15 ticks (accepted on listen, delta -0.195 deterministic); pose tick = press-1 (seen => record-exact)
			m_iExactK = iExactK;
		}
		// Foe pose at rec+K: velocity + acceleration terms from the record
		// trajectory (prev record by simtime). Turns/jump onsets inside the
		// extrapolation window are the residual (ent11 plain whiff).
		Vec3 vAccel = {};
		if (bPlantExact || bStampContext)
		{
			const TickRecord* pPrevRec = nullptr;
			for (const auto pR : vRecords)
			{
				if (pR->m_flSimTime < pRecord->m_flSimTime - 1e-4f && (!pPrevRec || pR->m_flSimTime > pPrevRec->m_flSimTime))
					pPrevRec = pR;
			}
			if (pPrevRec && pRecord->m_flSimTime > pPrevRec->m_flSimTime)
			{
				vAccel = (pRecord->m_vVelocity - pPrevRec->m_vVelocity) / (pRecord->m_flSimTime - pPrevRec->m_flSimTime);
				const float flALen = vAccel.Length();
				if (flALen > 8000.f)
					vAccel *= 8000.f / flALen;
			}
		}
		const float flKT = float((bPlantExact || bStampContext) ? iExactK : 0) * TICK_INTERVAL;
		Vec3 vRecOrigin = pRecord->m_vOrigin + pRecord->m_vVelocity * flKT + vAccel * (0.5f * flKT * flKT);
		if (bPlantExact)
			m_vExactPose = vRecOrigin;
		const Vec3 vBoxMins = vRecOrigin + pRecord->m_vMins, vBoxMaxs = vRecOrigin + pRecord->m_vMaxs;
		const Vec3 vBodyClosest = m_vEyePos.Clamp(vBoxMins, vBoxMaxs);
		const Vec3 vEpsilon = { 0.03125f, 0.03125f, 0.03125f };
		const Vec3 vExpClosest = m_vEyePos.Clamp(vBoxMins - vSwingMaxs + vEpsilon, vBoxMaxs - vSwingMins - vEpsilon);
		// Wall-blind reachability: the swing hull has to be able to touch this record
		// inside the whole sequence a warp may simulate. Anything further is impossible
		// for every plan, so it never earns a swing trace or a record pose swap.
		{
			const float flSeqReach = float(std::min(F::Ticks.m_iMaxUsrCmdProcessTicks, MAX_COMMANDS))
				* SDK::MaxSpeed(pLocal) * TICK_INTERVAL;
			if ((m_vEyePos - vExpClosest).Length() > flSeqReach + flRange + 2.f)
				continue;
		}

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
		// Eye inside the box: closest-point aim degenerates to 0,0 (see
		// MeleeAimPoint). Retarget degenerate points at the box centre.
		for (int i = 0; i < iPoints; i++)
		{
			if (m_vEyePos.DistTo(vPoints[i]) < 1.f)
				vPoints[i] = (vBoxMins + vBoxMaxs) * 0.5f;
		}

		Vec3 vRestoreOrigin = tTarget.m_pEntity->GetAbsOrigin();
		Vec3 vRestoreMins = tTarget.m_pEntity->m_vecMins();
		Vec3 vRestoreMaxs = tTarget.m_pEntity->m_vecMaxs();

		tTarget.m_pEntity->SetAbsOrigin(vRecOrigin);
		tTarget.m_pEntity->m_vecMins() = pRecord->m_vMins + PLAYER_ORIGIN_COMPRESSION;
		tTarget.m_pEntity->m_vecMaxs() = pRecord->m_vMaxs - PLAYER_ORIGIN_COMPRESSION;

		bool bReturn = false, bAimable = false;
		for (int i = 0; i < iPoints && !bReturn; i++)
		{
			tTarget.m_vPos = vPoints[i];
			Aim(G::CurrentUserCmd->viewangles, Math::CalcAngle(m_vEyePos, tTarget.m_vPos), tTarget.m_vAngleTo,
				m_bWarpSolving ? Vars::Aimbot::General::AimTypeEnum::Silent : Vars::Aimbot::General::AimType.Value);
			const bool bCommittedTrickTarget = F::AutoTrickstab.IsCommitting()
				&& tTarget.m_pEntity->entindex() == F::AutoTrickstab.GetCommitTarget();
			if (!m_bWarpSolving && !bCommittedTrickTarget && !F::AimbotGlobal.ShouldAimAtAngle(tTarget.m_vAngleTo))
				continue;
			bAimable = true;

			// The game's own DoSwingTrace (vtable 460, per Rijin) on the posed local
			// player: 100% fidelity melee hit check, shared by the general melee
			// aimbot, AutoWarp (SolveWarpAim) and charge reach. Target is already
			// posed to the record above; the helper poses/restores the local player.
			const bool bPredRec = pRecord->m_flSimTime > tTarget.m_pEntity->m_flSimulationTime() + 1e-4f;
			// Exact pose (real record + tick plant) -> full range, exactly the
			// server's swing. Forecasts use the same exact trace: NO slack,
			// NO margins (user rule) - validation is the game's own swing
			// trace at full range against the posed target, nothing else.
			const float flTraceRange = flRange;
			bReturn = MeleeGameSwingTrace(pWeapon, pLocal, tTarget.m_pEntity, m_vEyePos, tTarget.m_vAngleTo, flTraceRange, false, bResolveCancelsCharge);
			if (bReturn && m_bExactRewind)
			{
				CGameTrace trV{};
				MeleeGameSwingTraceRaw(pWeapon, pLocal, m_vEyePos, tTarget.m_vAngleTo, trV, bResolveCancelsCharge);
				m_flLastValidFrac = trV.fraction;
				m_flLastValidDist = trV.startpos.DistTo(trV.endpos);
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
			// Backtrack rewind: the press command's tick_count resolves the foe at
			// this record's tick - exactly the state the sim/trace verified. The
			// foe does not ride our warp; lag compensation makes the record exact.
			// A record dated in the FUTURE is our own forecast, not lag comp: there
			// is nothing to rewind to (you cannot rewind forward, and the server
			// would clamp it). The press stays on its own tick and the foe simply
			// walks into the predicted position during the smack windup.
			const float flLiveSim = tTarget.m_pEntity->m_flSimulationTime();
			const bool bPredicted = pRecord->m_flSimTime > flLiveSim + 1e-4f;
			tTarget.m_bBacktrack = !bPredicted && tTarget.m_iTargetType == TargetEnum::Player;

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

			const bool bPredRec2 = pRecord->m_flSimTime > tTarget.m_pEntity->m_flSimulationTime() + 1e-4f;
				const float flTraceRange2 = flRange;
			if (MeleeGameSwingTrace(pWeapon, pLocal, tTarget.m_pEntity, m_vEyePos, tTarget.m_vAngleTo, flTraceRange2, false, bResolveCancelsCharge))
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
			// Angles only, but the movement basis has to be preserved: pCmd->viewangles
			// is the frame forwardmove/sidemove are measured in, so overwriting it without
			// FixMovement turns a held W into "walk at the aim point" while the camera
			// stays put. FixMovement re-expresses the same world-space wish in the new
			// frame - it never rewrites where the player wanted to go.
			const Vec3 vCmdAngles = pCmd->viewangles;
			pCmd->viewangles = vAngles;
			SDK::FixMovement(pCmd, vCmdAngles, pCmd->viewangles);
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
		// Angles only; movement is never rewritten by the aim (see Silent above).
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

	PlantAttackTick(pCmd, tBest.m_flSimTime);
}

bool CAimbotMelee::SolveWarpAim(Target_t& tTarget, CTFPlayer* pLocal, CTFWeaponBase* pWeapon, const Vec3& vEye, float flRangeOverride)
{
	m_mRecordMap.clear();
	m_vEyePos = vEye;
	m_flRange = flRangeOverride >= 0.f ? flRangeOverride : pWeapon->GetSwingRange();
	// Validate against CURRENT lag-comp records, not shifted ones: GetTimeMods
	// rewinds the valid window by m_iSwingTicks, so setting 13 here tested the
	// arrival eye against where the foe was ~13 ticks ago - ~90hu stale for a
	// running target, which refused most warp plans outright (solveFail) and,
	// when it did pass, selected a record the arrival eye was never aimed at.
	// The commit plants the chosen record's own tick, so the server resolves
	// exactly the pose this trace verified - newest-valid is the consistent pick.
	m_iSimulatedTicks = m_iSwingTicks = 0;
	m_iDoubletapTicks = 0;
	m_bWarpSolving = true;
	const int iResult = CanHit(tTarget, pLocal, pWeapon, true); // warp solve plants the record tick at commit - server-exact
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
	// Correction accounting: re-aims + held presses during this commit.
	// First-try perfect = a commit that ends with both at zero and hit.
	if (m_bWarpCommitting && (m_iWarpReaims > 0 || m_iWarpPressHolds > 0 || m_bWarpSwung))
		g_CombatTelemetry.LogEventNow("AUTOWARP_CORRECTION", std::format(
			"ent:{} step:{} reaims:{} holds:{} swung:{} smacked:{} charge:{}",
			m_iWarpEnt, m_iWarpStep, m_iWarpReaims, m_iWarpPressHolds,
			m_bWarpSwung ? 1 : 0, m_bWarpSmacked ? 1 : 0, m_bWarpUsesCharge ? 1 : 0));
	// Drop the client-side charge prediction we forced for the warp so it does not leak into
	// repositioning (the real server cond reconciles on its own). Only if this warp used charge.
	if (m_bWarpUsesCharge)
	{
		if (auto pL = H::Entities.GetLocal())
		{
			pL->m_nPlayerCond() &= ~(1 << TF_COND_SHIELD_CHARGE);
			pL->_condition_bits() &= ~(1 << TF_COND_SHIELD_CHARGE);
		}
	}
	m_bWarpCommitting = false;
	m_iWarpEnt = -1;
	m_iWarpStep = 0;
	m_iWarpPressAt = 0;
	m_vWarpDest = {};
	m_vWarpAim = {};
	m_vWarpPlanMoves.clear();
	m_vWarpPlanPositions.clear();
	m_vWarpPlanYaws.clear();
	m_vWarpPlanCmds.clear();
	m_bWarpUsesCharge = false;
	m_flWarpLaunchYaw = 0.f;
	m_iWarpChargePressStep = 0;
	m_iWarpChargeFiredStep = -1;
	m_bWarpChargePlanted = false;
	m_iWarpReaims = 0;
	m_iWarpPressHolds = 0;
	m_iWarpPlanSequence = 0;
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
		&& (!m_bWarpCommitting || m_bWarpUsesCharge)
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
					m_vChargeAim = Math::CalcAngle(pLocal->GetShootPos(), MeleeAimPoint(pLocal->GetShootPos(), pFoe->m_vecOrigin() + pFoe->m_vecMins(), pFoe->m_vecOrigin() + pFoe->m_vecMaxs()));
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

	// No AutoStrafe here: a committed warp goes straight at the target. The plan
	// was simulated with forward-only input, so strafing would desync the verified
	// path and bend the arrival away from the swing's aim point.
}

// Inputs are saved as world vectors during simulation. This projection is
// repeated after final aiming so command-yaw changes cannot rotate the path.
static void PlantWarpRecorded(CUserCmd* pCmd, const Vec3& vWorldMove)
{
	const auto vMove = MeleeWorldToCommand(pCmd->viewangles.y, vWorldMove.x, vWorldMove.y);
	SetCommandMovement(pCmd, { vMove[0], vMove[1] });
}

void CAimbotMelee::FinalizePlannedMovement(CUserCmd* pCmd)
{
	if (!pCmd || !I::ClientState)
		return;
	// Exact-rewind plant (Rijin), packet-independent (plain phase runs no
	// forecast packets - the plant must not live inside that branch).
	// Gate = server rule verbatim: smack resolves when curtime passes
	// m_flSmackTime (strict >). Written on every such cmd until the swing
	// resolves (prediction clears smackTime), so playback compression
	// cannot skip the resolving cmd.
	if (m_iMeleePlantRecordTick > 0 && I::GlobalVars)
	{
		if (auto pWpn0 = H::Entities.GetWeapon())
		{
			const float flSmack0 = pWpn0->m_flSmackTime();
			if (flSmack0 > 0.f && I::GlobalVars->curtime > flSmack0)
			{
				pCmd->tick_count = m_iMeleePlantRecordTick + TIME_TO_TICKS(std::max(F::Backtrack.GetWishLerp(), TICK_INTERVAL)) + m_iExactK; // adaptive K: guard age <=13t (K=0 age ~16 trips the 200ms discard)
				g_CombatTelemetry.LogEventNow("PLANT_WRITE", std::format(
					"{{\"cmd\":{},\"ctc\":{},\"rec\":{}}}",
					pCmd->command_number, pCmd->tick_count, m_iMeleePlantRecordTick));
			}
		}
	}
	const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
	const bool bWarpOwned = m_iWarpPlanSequence && iSequence == m_iWarpPlanSequence;
	if (bWarpOwned)
	{
		PlantWarpRecorded(pCmd, m_vWarpCurrentMove);
		// Warp tick plant PHYSICALLY here (precedence = last tick_count writer):
		// same value the execution-time PlantAttackTick sites registered for
		// the deleted push latch. Written from smack-now on, exactly the cmds
		// the server resolves lagcomp on.
		if (m_bWarpBacktrack && m_bWarpSmacked)
			pCmd->tick_count = TIME_TO_TICKS(m_flWarpSimTime) + TIME_TO_TICKS(F::Backtrack.GetFakeInterp());
	}
	else if (m_iPressReplayIdx < int(m_vPressPlanPackets.size()))
	{
		// Packet-verbatim execution (user): send the exact cmd fields the
		// plan simulation stepped - no reconstruction. IN_ATTACK stays
		// owned by press logic; plan attack2/jump pass through.
		const auto& tPk = m_vPressPlanPackets[size_t(m_iPressReplayIdx++)];
		pCmd->forwardmove = tPk.m_flFwd;
		pCmd->sidemove = tPk.m_flSide;
		pCmd->viewangles.y = tPk.m_flYaw;
		pCmd->viewangles.x = tPk.m_flPitch;
		pCmd->buttons = (pCmd->buttons & IN_ATTACK) | (tPk.m_iButtons & ~IN_ATTACK);
		g_CombatTelemetry.LogEventNow("PKT_WRITE", std::format(
			"{{\"idx\":{},\"cmd\":{},\"ctc\":{},\"fwd\":{:.0f},\"side\":{:.0f},\"yaw\":{:.1f},\"pitch\":{:.2f},\"btn\":{}}}",
			m_iPressReplayIdx - 1, pCmd->command_number, pCmd->tick_count, pCmd->forwardmove, pCmd->sidemove, pCmd->viewangles.y, pCmd->viewangles.x, pCmd->buttons));
	}
	if (!bWarpOwned)
		return;
	if (g_CombatTelemetry.IsCapturing())
	{
		MoveStorage tObserved = {};
		const bool bPreCapture = GetMeleePlanningState(H::Entities.GetLocal(), iSequence, tObserved);
		const Vec3 vPre = bPreCapture ? tObserved.m_MoveData.m_vecAbsOrigin : Vec3{};
		const Vec3 vVelocity = bPreCapture ? tObserved.m_MoveData.m_vecVelocity : Vec3{};
		const Vec3 vCoast = bPreCapture ? MeleeRcsCoastNoCollision(tObserved) : Vec3{};
		const auto iStep = static_cast<std::size_t>(std::max(m_iWarpStep, 0));
		const Vec3 vBefore = iStep < m_vWarpPlanPositions.size() ? m_vWarpPlanPositions[iStep] : Vec3{};
		const Vec3 vAfter = iStep + 1 < m_vWarpPlanPositions.size() ? m_vWarpPlanPositions[iStep + 1] : Vec3{};
		g_CombatTelemetry.LogEvent("AUTOWARP_COMMAND_FINAL", std::format(
			"{{\"seq\":{},\"cmd\":{},\"step\":{},\"preCapture\":{},\"pre\":[{:.2f},{:.2f},{:.2f}],\"preVel\":[{:.2f},{:.2f},{:.2f}],\"coast\":[{:.2f},{:.2f},{:.2f}],\"probeCharge\":{},\"planBefore\":[{:.2f},{:.2f},{:.2f}],\"planAfter\":[{:.2f},{:.2f},{:.2f}],\"world\":[{:.2f},{:.2f}],\"yaw\":{:.2f},\"move\":[{:.2f},{:.2f}],\"buttons\":{}}}",
			iSequence, pCmd->command_number, m_iWarpStep, bPreCapture ? 1 : 0, vPre.x, vPre.y, vPre.z,
			vVelocity.x, vVelocity.y, vVelocity.z, vCoast.x, vCoast.y, vCoast.z,
			bPreCapture && tObserved.m_bCharging ? 1 : 0,
			vBefore.x, vBefore.y, vBefore.z, vAfter.x, vAfter.y, vAfter.z, m_vWarpCurrentMove.x, m_vWarpCurrentMove.y,
			pCmd->viewangles.y, pCmd->forwardmove, pCmd->sidemove, pCmd->buttons));
	}
}

// Step one simulated tick toward the target. Reusable across projects: pure
// function of (target, turn cap, state) - no class state, no globals.
// RCS pass one resolves a neutral tick without collision, aims at the closest
// AABB point; pass two runs the real tick with the recorded world direction.
static bool MeleeStepToward(CTFPlayer* pLocal, CTFPlayer* pTarget, float flSimTurnCap, MoveStorage& tS, bool bCharge,
	std::vector<Vec3>& vPath, std::vector<Vec3>& vMoves, std::vector<float>& vYaws, int iSequence, bool bEngine)
{
	const Vec3 vCoast = MeleeRcsCoastNoCollision(tS);
	const Vec3 vFeet = pTarget->m_vecOrigin();
	const Vec3 vClosest = vCoast.Clamp(vFeet + pTarget->m_vecMins(), vFeet + pTarget->m_vecMaxs());
	Vec3 vTo = vClosest - vCoast;
	vTo.z = 0.f;
	const bool bMove = vTo.Length2D() >= 1.f;
	float flYaw = bMove ? Math::Rad2Deg(atan2f(vTo.y, vTo.x)) : tS.m_flViewYaw;
	if (bCharge)
		flYaw = tS.m_flViewYaw; // yaw LOCKED at launch (user): set >=1 tick before charge initiation, never adjusted during the plan - execution replays it verbatim
	tS.m_flViewYaw = flYaw;
	tS.m_MoveData.m_vecViewAngles = { 0.f, flYaw, 0.f };
	tS.m_MoveData.m_flForwardMove = bMove ? 450.f : 0.f;
	tS.m_MoveData.m_flSideMove = 0.f;
	tS.m_MoveData.m_flUpMove = 0.f;
	const float flRadians = Math::Deg2Rad(flYaw);
	const int iStep = int(vMoves.size());
	vMoves.push_back({ cosf(flRadians) * tS.m_MoveData.m_flForwardMove,
		sinf(flRadians) * tS.m_MoveData.m_flForwardMove, 0.f });
	vYaws.push_back(flYaw);
	// All ticks run the game's own movement (SetupMove -> ProcessMovement ->
	// FinishMove) so airborne/accel/friction match the server exactly.
	// Charge ticks force TF_COND_SHIELD_CHARGE for the tick: client
	// ChargeMove is the same shared code the server runs (forced 750
	// forward along view yaw), so charge arrival is server-identical.
	// Yaw was already capped to the server charge cap above. The cond is
	// restored after every step so forcing can never leak into real state.
	bool bOk = true;
	if (bEngine)
	{
		const int iCondSave = bCharge ? pLocal->m_nPlayerCond() : 0;
		const int iBitsSave = bCharge ? pLocal->_condition_bits() : 0;
		if (bCharge)
		{
			pLocal->m_nPlayerCond() |= (1 << TF_COND_SHIELD_CHARGE);
			pLocal->_condition_bits() |= (1 << TF_COND_SHIELD_CHARGE);
		}
		bOk = MeleeEngineStep(pLocal, tS, iSequence, iStep, false);
		if (bCharge)
		{
			pLocal->m_nPlayerCond() = iCondSave;
			pLocal->_condition_bits() = iBitsSave;
		}
	}
	else
		F::MoveSim.RunTick(tS);
	vPath.push_back(tS.m_MoveData.m_vecAbsOrigin);
	return bOk && !tS.m_bFailed;
}

// Start the shield-charge movement model on a sim state (Demo only).
static void MeleeStartChargeSim(CTFPlayer* pLocal, MoveStorage& tCharge)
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
}

static bool WarpHitAt(const Vec3& vEye, CTFPlayer* pTarget, const Vec3& vFeet,
	const Vec3& vMin, const Vec3& vMax, float flRange, const Vec3& vSwingMins,
	const Vec3& vSwingMaxs, CTFPlayer* pLocal, const Vec3* pAimOverride = nullptr, Vec3* pAimOut = nullptr)
{
	Vec3 vRestoreOrigin = pTarget->GetAbsOrigin();
	Vec3 vRestoreMins = pTarget->m_vecMins();
	Vec3 vRestoreMaxs = pTarget->m_vecMaxs();

	pTarget->SetAbsOrigin(vFeet);
	pTarget->m_vecMins() = vMin + PLAYER_ORIGIN_COMPRESSION;
	pTarget->m_vecMaxs() = vMax - PLAYER_ORIGIN_COMPRESSION;

	const Vec3 vEpsilon = { 0.03125f, 0.03125f, 0.03125f };
	Vec3 vClamp = MeleeAimPoint(vEye, vFeet + vMin, vFeet + vMax);
	Vec3 vExpClamp = vEye.Clamp(vFeet + vMin - vSwingMaxs + vEpsilon, vFeet + vMax - vSwingMins - vEpsilon);
	if (vEye.DistTo(vExpClamp) < 1.f)
		vExpClamp = (vFeet + vMin + vFeet + vMax) * 0.5f;
	const Vec3 vTestPoints[2] = { vClamp, vExpClamp };
	// pAimOut requests the EXCLUSIVE closest-AABB aim (Rijin, same as trickstab): test only the
	// closest point, no center/expanded fallback, and hand back the exact verified aim.
	const int nTestPoints = pAimOverride ? 1 : pAimOut ? 1 : (vExpClamp != vClamp) ? 2 : 1;

	// Game's own DoSwingTrace (vtable 460) at the closest AABB aim point: 100%
	// fidelity melee hit check for AutoWarp / charge reach, same as the trickstab.
	bool bHit = false;
	auto pWeapon = H::Entities.GetWeapon();
	for (int i = 0; i < nTestPoints && !bHit; i++)
	{
		const Vec3 vAim = pAimOverride ? *pAimOverride : Math::CalcAngle(vEye, vTestPoints[i]);
		bHit = MeleeGameSwingTrace(pWeapon, pLocal, pTarget, vEye, vAim, flRange, false);
		if (bHit && pAimOut)
			*pAimOut = vAim;
	}

	pTarget->SetAbsOrigin(vRestoreOrigin);
	pTarget->m_vecMins() = vRestoreMins;
	pTarget->m_vecMaxs() = vRestoreMaxs;
	return bHit;
}

// ── Reusable warp planner boundary (stage 3A) ──────────────────────────────
// PlanMeleeWarp() owns ONLY the search: engine/MoveSim ticks, swing-trace
// verification and candidate bookkeeping. Preview and telemetry stay in the
// caller. Inputs are explicit; the returned plan is pure data.
struct MeleeWarpParams_t
{
    int iMaxPacket = 0;      // choke budget (commands)
    int iSmackTicks = 0;     // windup length from the weapon smack delay
    float flRange = 0.f;     // base swing range
    float flHull = 18.f;     // swing hull half-extent
    bool bChargeReady = false; // ChargeReach enabled + meter ready
    bool bEarly = false;       // Early (max reach) vs Late charge timing
    bool bChargeFirst = false; // charge-preferred planning mode
    bool bPlainPass = true;    // allow the plain pass this tick
    int iCooldownTicks = 0;    // remaining swing cooldown: plan head steps simulate the wait
};

struct MeleeWarpPlan_t
{
    bool bFound = false;
    CTFPlayer* pBestEnt = nullptr;
    Vec3 vBestDest{};
    Vec3 vSolvedAngle{};
    Vec3 vBestTargetOrigin{};
    float flPlannedLaunchYaw = 0.f, flPlannedImpactYaw = 0.f;
    std::vector<Vec3> vBestPlanPath, vBestPlanMoves;
    std::vector<float> vBestPlanYaws;
    int iBestLen = -1;
    float flBestSimTime = 0.f, flBestRange = 0.f;
    bool bBestBacktrack = false, bBestPreCapture = false, bBestCharge = false, bBestEarly = false;
    // NOPLAN diagnostics: why the search failed, when it did.
    float flNoPlanDist = -1.f;   // closest arrival-eye -> target-centre over all candidates
    int iNoPlanSolveFail = 0;    // SolveWarpAim refused every candidate
    int iNoPlanHitFail = 0;      // WarpHitAt (closest-AABB trace) refused every candidate
    int iNoPlanStepFail = 0;     // movement sim failed (collision/blocked) before a candidate existed
    MoveStorage tBestInit{};
    int iBestSeq = 0, iBestPre = 0;
    bool bHasBestInit = false;
    std::vector<Vec3> vPreviewPath; // last evaluated path (caller draws it)
};

static MeleeWarpPlan_t PlanMeleeWarp(CTFPlayer* pLocal, CTFWeaponBase* pWeapon,
    const std::vector<Target_t>& vTargets, const MeleeWarpParams_t& tP)
{
    MeleeWarpPlan_t tPlan;
    const int iMaxPacket = tP.iMaxPacket;
    const int iCooldownTicks = tP.iCooldownTicks;
    const int iSmackTicks = tP.iSmackTicks;
    const float flRange = tP.flRange;
    const float flHull = tP.flHull;
    const bool bChargeReachReady = tP.bChargeReady;
    const bool bEarlyCharge = tP.bEarly;
    const bool bChargeFirst = tP.bChargeFirst;
    const bool bPlainPass = tP.bPlainPass;
    float flUseRange = flRange;
    bool bPlanCharge = false;
    bool bBestCharge = false, bBestEarly = false;
    float flBestRange = flRange;
    const Vec3 vSwingMins = { -flHull, -flHull, -flHull };
    const Vec3 vSwingMaxs = { flHull, flHull, flHull };
    const Vec3 vEyeOff = pLocal->m_vecViewOffset();
    const bool bDrawWarp = Vars::Aimbot::Melee::WarpDraw.Value;
    std::vector<Vec3> vPreviewPath;

    float flSimTurnCap = 360.f;
    int iPlanSequence = 0;
    bool bPlanEngine = false;
    auto fStepToward = [&](MoveStorage& tS, CTFPlayer* pTarget, bool bCharge,
        std::vector<Vec3>& vPath, std::vector<Vec3>& vMoves, std::vector<float>& vYaws) -> bool
    {
        return MeleeStepToward(pLocal, pTarget, flSimTurnCap, tS, bCharge, vPath, vMoves, vYaws, iPlanSequence, bPlanEngine);
    };

    auto fStartChargeSim = [&](MoveStorage& tCharge)
    {
        MeleeStartChargeSim(pLocal, tCharge);
    };

    CTFPlayer* pBestEnt = nullptr;
    Vec3 vBestDest = {};
    Vec3 vSolvedAngle = {};
    Vec3 vBestTargetOrigin = {};
    float flPlannedLaunchYaw = 0.f, flPlannedImpactYaw = 0.f;
    std::vector<Vec3> vBestPlanPath, vBestPlanMoves;
    std::vector<float> vBestPlanYaws;
    int iBestLen = -1;
    float flBestSimTime = 0.f;
    bool bBestBacktrack = false;
    bool bBestPreCapture = false;
    bool bFound = false;
    MoveStorage tBestInit = {};
    int iBestSeq = 0, iBestPre = 0;
    bool bHasBestInit = false;

    CTFPlayer* pFbEnt = nullptr;
    Vec3 vFbDest = {}, vFbAim = {}, vFbTgtOrg = {};
    float flFbLaunchYaw = 0.f, flFbImpactYaw = 0.f, flFbSimTime = 0.f, flFbDist = 1e9f;
    std::vector<Vec3> vFbPath, vFbMoves;
    std::vector<float> vFbYaws;
    int iFbLen = -1;
    bool bFbBacktrack = false, bFbPreCapture = false;
    bool bFbCharge = false, bFbEarly = false;
    float flFbRange = flRange;
    int iSolveFail = 0, iHitFail = 0, iStepFail = 0;

    // Phase 2 (charge-first only): full-budget plain fallback when no charge
    // plan validates - the documented last fallback (RunAutoWarp comment).
    const int iPhases = bChargeFirst ? 3 : 2;
    for (int iPhase = 0; iPhase < iPhases && !bFound; ++iPhase)
    {
        bPlanCharge = (iPhase == 1) && bChargeReachReady;
        if (iPhase == 1 && !bChargeReachReady)
            continue;
        if (iPhase == 0 && bChargeFirst && !bPlainPass)
            continue;
        flUseRange = bPlanCharge ? std::max(flRange, kChargeReachDistance) : flRange;
        // Charge sim turns at the SERVER's charge yaw cap (~1.16 deg/cmd,
        // tf_playermove.cpp SetupMove clamp), never instantly: a plan that
        // steers faster than the server allows arrives somewhere the
        // verification never traced.
        flSimTurnCap = bPlanCharge ? CalcChargeTurnCap(pLocal) * 0.95f : 360.f;
    for (const auto& tTarget : vTargets)
    {
        if (tTarget.m_iTargetType != TargetEnum::Player || !tTarget.m_pEntity)
            continue;
        auto pTarget = tTarget.m_pEntity->As<CTFPlayer>();
        if (!pTarget || !pTarget->IsAlive() || pTarget->IsDormant() || pTarget->m_iTeamNum() == pLocal->m_iTeamNum())
            continue;

        const Vec3 vTMin = pTarget->m_vecMins(), vTMax = pTarget->m_vecMaxs();
        const TickRecord* pRec = F::Backtrack.GetFirstValidRecord(pTarget);

        bool bPreCapture = false;
        auto fTryHit = [&](const Vec3& vSimPos, int iCandidateLen,
            const std::vector<Vec3>& vPath, const std::vector<Vec3>& vMoves,
            const std::vector<float>& vYaws) -> bool
        {
            if (bDrawWarp)
                vPreviewPath = vPath;
            const Vec3 vEye = vSimPos + vEyeOff;
            const Vec3 vCenter = pTarget->GetCenter();
            Target_t tCand{ pTarget, TargetEnum::Player, vCenter, Math::CalcAngle(vEye, vCenter), 0.f, vEye.DistToSqr(vCenter), 0 };
            // Closest-approach tracking BEFORE the solve gate, so NOPLAN
            // diagnostics name a distance even when every solve refuses.
            {
                const float flApproachPre = vEye.DistTo(MeleeAimPoint(vEye, pTarget->m_vecOrigin() + pTarget->m_vecMins(), pTarget->m_vecOrigin() + pTarget->m_vecMaxs()));
                if (flApproachPre < flFbDist)
                {
                    flFbDist = flApproachPre;
                    pFbEnt = pTarget;
                    vFbDest = vSimPos;
                    vFbAim = tCand.m_vAngleTo;
                    vFbTgtOrg = pTarget->m_vecOrigin();
                    flFbLaunchYaw = flPlannedLaunchYaw;
                    flFbImpactYaw = flPlannedImpactYaw;
                    flFbSimTime = pTarget->m_flSimulationTime();
                    bFbBacktrack = false;
                    bFbPreCapture = bPreCapture;
                    vFbPath = vPath;
                    vFbMoves = vMoves;
                    vFbYaws = vYaws;
                    iFbLen = iCandidateLen;
                    bFbCharge = bPlanCharge;
                    bFbEarly = bPlanCharge && bEarlyCharge;
                    flFbRange = flUseRange;
                }
            }
            if (!F::AimbotMelee.SolveWarpAimPub(tCand, pLocal, pWeapon, vEye, flUseRange))
            {
                iSolveFail++;
                return false;
            }
            const TickRecord* pHitRec = tCand.m_bBacktrack ? tCand.m_pRecord : nullptr;
            // Lag-comp tick alignment: the server discards planted ticks older
            // than ~200ms past latency-corrected time (player_lagcompensation.cpp
            // :388 deltaTime guard) and substitutes processing-time pose. A warp
            // burst is almost always older than that (plan length + ping), so
            // verifying against the plan-start record posed a foe the server
            // never used. Verify against the foe FORECAST at processing time
            // (record age + candidate length + outgoing ping): both server
            // paths (planted tick accepted, or guard override) then pose the
            // foe at the verified forecast.
            float flPingSec = 0.f;
            if (auto pNC = I::EngineClient->GetNetChannelInfo())
                flPingSec = std::max(pNC->GetLatency(FLOW_OUTGOING), 0.f);
            const float flRecAge = pHitRec ? std::max(I::GlobalVars->curtime - pHitRec->m_flSimTime, 0.f) : 0.f;
            const float flLead = flRecAge + TICKS_TO_TIME(iCandidateLen) + flPingSec;
            const Vec3 vHitVel = pHitRec ? pHitRec->m_vVelocity : pTarget->m_vecVelocity();
            const Vec3 vFeetH = (pHitRec ? pHitRec->m_vOrigin : pTarget->m_vecOrigin()) + vHitVel * flLead;
            const float flHitSimTime = (pHitRec ? pHitRec->m_flSimTime : pTarget->m_flSimulationTime()) + flLead;
            const Vec3 vMinH = pHitRec ? pHitRec->m_vMins : vTMin;
            const Vec3 vMaxH = pHitRec ? pHitRec->m_vMaxs : vTMax;
            // Verify with the SAME two aim points CanHit's solve tested (body
            // closest, then hull-expanded closest) and keep the exact aim that
            // hit. The old body-only override re-aimed execution at a point the
            // verified trace never used when the solve had passed via the
            // expanded point - planner/execution aim desync.
            Vec3 vVerifyAim = Math::CalcAngle(vEye, MeleeAimPoint(vEye, vFeetH + vMinH, vFeetH + vMaxH));
            bool bHitClosest = WarpHitAt(vEye, pTarget, vFeetH, vMinH, vMaxH,
                flUseRange, vSwingMins, vSwingMaxs, pLocal, &vVerifyAim);
            if (!bHitClosest)
            {
                const Vec3 vEpsilon = { 0.03125f, 0.03125f, 0.03125f };
                Vec3 vExpPt = vEye.Clamp(vFeetH + vMinH - vSwingMaxs + vEpsilon, vFeetH + vMaxH - vSwingMins - vEpsilon);
                if (vEye.DistTo(vExpPt) < 1.f)
                    vExpPt = (vFeetH + vMinH + vFeetH + vMaxH) * 0.5f;
                const Vec3 vExpAim = Math::CalcAngle(vEye, vExpPt);
                if (WarpHitAt(vEye, pTarget, vFeetH, vMinH, vMaxH,
                    flUseRange, vSwingMins, vSwingMaxs, pLocal, &vExpAim))
                {
                    vVerifyAim = vExpAim;
                    bHitClosest = true;
                }
            }
            const float flApproach = vEye.DistTo(MeleeAimPoint(vEye, vFeetH + vMinH, vFeetH + vMaxH));
            if (flApproach < flFbDist)
            {
                flFbDist = flApproach;
                pFbEnt = pTarget;
                vFbDest = vSimPos;
                vFbAim = vVerifyAim;
                vFbTgtOrg = vFeetH;
                flFbLaunchYaw = flPlannedLaunchYaw;
                flFbImpactYaw = flPlannedImpactYaw;
                flFbSimTime = (tCand.m_bBacktrack && tCand.m_pRecord) ? tCand.m_pRecord->m_flSimTime : pTarget->m_flSimulationTime();
                bFbBacktrack = tCand.m_bBacktrack && tCand.m_pRecord != nullptr;
                bFbPreCapture = bPreCapture;
                vFbPath = vPath;
                vFbMoves = vMoves;
                vFbYaws = vYaws;
                iFbLen = iCandidateLen;
                bFbCharge = bPlanCharge;
                bFbEarly = bPlanCharge && bEarlyCharge;
                flFbRange = flUseRange;
            }
            if (!bHitClosest)
            {
                iHitFail++;
                return false;
            }
            // Dual-pose commit gate: the forecast pose connecting is not enough
            // — the live-extrapolated pose (live origin + velocity * lead) must
            // connect from the same arrival eye too. Refusing HERE is a clean
            // abort: zero warp ticks spent, no cooldown started (an abort after
            // execution spent the warp already and is not clean by definition).
            // Velocity stability first: if the foe's live velocity already
            // disagrees with the record's (turning/stopping/surging), both
            // extrapolations are fiction — refuse before tracing.
            if (pHitRec)
            {
                const Vec3& vVr = pHitRec->m_vVelocity;
                const Vec3 vVl = pTarget->m_vecVelocity();
                const float flSpR = vVr.Length2D();
                const float flSpL = vVl.Length2D();
                if (flSpR > 1.f && flSpL > 1.f)
                {
                    const float flDotV = (vVr.x * vVl.x + vVr.y * vVl.y) / (flSpR * flSpL);
                    const float flRatioV = flSpL / flSpR;
                    if (flDotV < 0.85f || flRatioV < 0.55f || flRatioV > 1.6f)
                    {
                        iHitFail++;
                        return false;
                    }
                    const float flYawLiveC = H::Entities.GetEyeAngles(pTarget->entindex()).y;
                    if (std::abs(Math::DeltaAngle(flYawLiveC, pHitRec->m_vEyeAngles.y)) > 25.f)
                    {
                        iHitFail++;
                        return false;
                    }
                }
            }
            {
                const float flLeadLive = TICKS_TO_TIME(iCandidateLen) + flPingSec;
                const Vec3 vFeetLive = pTarget->m_vecOrigin() + pTarget->m_vecVelocity() * flLeadLive;
                Vec3 vAimLive;
                if (!WarpHitAt(vEye, pTarget, vFeetLive, vTMin, vTMax, flUseRange,
                    vSwingMins, vSwingMaxs, pLocal, nullptr, &vAimLive))
                {
                    iHitFail++;
                    return false;
                }
            }
            tCand.m_vAngleTo = vVerifyAim;
            if (std::abs(vVerifyAim.x) < 0.01f && std::abs(vVerifyAim.y) < 0.01f)
            {
                // Zero solved aim on a verified hit: east-trace commit (ladd-warp
                // FAIL via warp ent:16, solvedAim [0,-0]). Log the exact inputs.
                g_CombatTelemetry.LogEventNow("AUTOWARP_ZEROAIM", std::format(
                    "ent:{} eye:[{:.1f},{:.1f},{:.1f}] feetH:[{:.1f},{:.1f},{:.1f}] minH:[{:.1f},{:.1f},{:.1f}] maxH:[{:.1f},{:.1f},{:.1f}] simPos:[{:.1f},{:.1f},{:.1f}] len:{} bt:{}",
                    pTarget->entindex(), vEye.x, vEye.y, vEye.z, vFeetH.x, vFeetH.y, vFeetH.z,
                    vMinH.x, vMinH.y, vMinH.z, vMaxH.x, vMaxH.y, vMaxH.z,
                    vSimPos.x, vSimPos.y, vSimPos.z, iCandidateLen, tCand.m_bBacktrack ? 1 : 0));
            }

            bFound = true;
            bBestCharge = bPlanCharge;
            bBestEarly = bPlanCharge && bEarlyCharge;
            flBestRange = flUseRange;
            bBestPreCapture = bPreCapture;
            pBestEnt = pTarget;
            iBestLen = iCandidateLen;
            bBestBacktrack = tCand.m_bBacktrack && tCand.m_pRecord != nullptr;
            flBestSimTime = flHitSimTime;
            vBestTargetOrigin = vFeetH;
            vSolvedAngle = tCand.m_vAngleTo;
            vBestDest = vSimPos;
            vBestPlanPath = vPath;
            vBestPlanMoves = vMoves;
            vBestPlanYaws = vYaws;
            return true;
        };

        MoveStorage tLS = {};
        const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
        bPreCapture = GetMeleePlanningState(pLocal, iSequence, tLS);
        if (!bPreCapture
            && !F::MoveSim.Initialize(pLocal, tLS, false, false, false))
            continue;
        // Engine-move session for this target's candidate search (saved player
        // state restored at iteration end, exactly like the trickstab planner).
        struct EngineGuard_t
        {
            CTFPlayer* p;
            bool bOn;
            ~EngineGuard_t() { if (bOn) MeleeEngineEnd(p); }
        };
        EngineGuard_t tEngineGuard{ pLocal, MeleeEngineBegin(pLocal, iSequence) };
        iPlanSequence = iSequence;
        bPlanEngine = tEngineGuard.bOn;
        Vec3 vSim = tLS.m_MoveData.m_vecAbsOrigin;
        std::vector<Vec3> vWalkPath = { vSim };
        std::vector<Vec3> vWalkMoves;
        std::vector<float> vWalkYaws;

        auto fTryEarlyFrom = [&](const MoveStorage& tPreSwing, int iPreTicks,
            const std::vector<Vec3>& vPrePath, const std::vector<Vec3>& vPreMoves,
            const std::vector<float>& vPreYaws) -> bool
        {
            MoveStorage tCharge = tPreSwing;
            auto vChargePath = vPrePath;
            auto vChargeMoves = vPreMoves;
            auto vChargeYaws = vPreYaws;
            tCharge.m_iCacheSlot = -1;
            for (int k = 0; k < kEarlyChargePressStep + 1; k++)
                if (!fStepToward(tCharge, pTarget, false, vChargePath, vChargeMoves, vChargeYaws))
                {
                    iStepFail++;
                    return false;
                }
            const Vec3 vCoastC = MeleeRcsCoastNoCollision(tCharge);
            const Vec3 vFeetC = pTarget->m_vecOrigin();
            Vec3 vToC = vCoastC.Clamp(vFeetC + pTarget->m_vecMins(), vFeetC + pTarget->m_vecMaxs()) - vCoastC;
            vToC.z = 0.f;
            if (vToC.Length2D() >= 1.f)
            {
                const float flLaunchYaw = Math::Rad2Deg(atan2f(vToC.y, vToC.x));
                if (std::abs(Math::DeltaAngle(flLaunchYaw, tCharge.m_flViewYaw)) > flSimTurnCap)
                {
                    iStepFail++;
                    return false; // lock-on not achieved >=1 tick before charge: plan invalid, keep searching
                }
                tCharge.m_flViewYaw = flLaunchYaw;
                tCharge.m_MoveData.m_vecViewAngles = { 0.f, flLaunchYaw, 0.f };
            }
            flPlannedLaunchYaw = tCharge.m_flViewYaw;
            fStartChargeSim(tCharge);
            for (int k = kEarlyChargePressStep + 1; k <= iSmackTicks; k++)
                if (!fStepToward(tCharge, pTarget, true, vChargePath, vChargeMoves, vChargeYaws))
                {
                    iStepFail++;
                    return false;
                }
            flPlannedImpactYaw = tCharge.m_flViewYaw;
            return fTryHit(tCharge.m_MoveData.m_vecAbsOrigin, iPreTicks + iSmackTicks + 1, vChargePath, vChargeMoves, vChargeYaws);
        };

        auto fTryLatePlain = [&](const MoveStorage& tPre, int iPreTicks,
            const std::vector<Vec3>& vPrePath, const std::vector<Vec3>& vPreMoves,
            const std::vector<float>& vPreYaws) -> bool
        {
            MoveStorage tL = tPre;
            auto vPath = vPrePath;
            auto vMoves = vPreMoves;
            auto vYaws = vPreYaws;
            const int iLateChargeStart = bPlanCharge ? WarpChargePressStep(false, iSmackTicks) + 1 : iSmackTicks + 1;
            for (int t = 0; t <= iSmackTicks; ++t)
            {
                const bool bChargeTick = bPlanCharge && t >= iLateChargeStart;
                if (bChargeTick && t == iLateChargeStart)
                {
                    const Vec3 vCoastL = MeleeRcsCoastNoCollision(tL);
                    const Vec3 vFeetL = pTarget->m_vecOrigin();
                    Vec3 vTo = vCoastL.Clamp(vFeetL + pTarget->m_vecMins(), vFeetL + pTarget->m_vecMaxs()) - vCoastL;
                    vTo.z = 0.f;
                    if (vTo.Length2D() >= 1.f)
                        { const float flLaunchYawL = Math::Rad2Deg(atan2f(vTo.y, vTo.x));
                        if (std::abs(Math::DeltaAngle(flLaunchYawL, tL.m_flViewYaw)) > flSimTurnCap)
                        {
                            iStepFail++;
                            return false; // lock-on not achieved >=1 tick before charge: plan invalid, keep searching
                        }
                        tL.m_flViewYaw = flLaunchYawL; }
                    flPlannedLaunchYaw = tL.m_flViewYaw;
                    fStartChargeSim(tL);
                }
                if (!fStepToward(tL, pTarget, bChargeTick, vPath, vMoves, vYaws))
                {
                    iStepFail++;
                    return false;
                }
            }
            flPlannedImpactYaw = tL.m_flViewYaw;
            return fTryHit(tL.m_MoveData.m_vecAbsOrigin, iPreTicks + iSmackTicks + 1, vPath, vMoves, vYaws);
        };

        const int iPhaseMaxPacket = (iPhase == 0 && bChargeFirst) ? std::min(iMaxPacket, iSmackTicks + 1) : iMaxPacket;
        const int iMaxPre = std::max(iPhaseMaxPacket - iSmackTicks - 1, 0);
        MoveStorage tPre = tLS;
        auto vPrePath = vWalkPath;
        auto vPreMoves = vWalkMoves;
        auto vPreYaws = vWalkYaws;
        // Cooldown head: approach steps simulated during the remaining swing
        // cooldown (shifted ticks consume it too), so the press lands the tick
        // the weapon re-arms when it falls inside the plan.
        const int iPre0 = std::min(iCooldownTicks, iMaxPre);
        for (int k = 0; k < iPre0; ++k)
        {
            if (!fStepToward(tPre, pTarget, false, vPrePath, vPreMoves, vPreYaws))
                break;
        }
        for (int P = iPre0; P <= iMaxPre; ++P)
        {
            if (P > iPre0 && !fStepToward(tPre, pTarget, false, vPrePath, vPreMoves, vPreYaws))
                break;
            const bool bHit = (bPlanCharge && bEarlyCharge)
                ? fTryEarlyFrom(tPre, P, vPrePath, vPreMoves, vPreYaws)
                : fTryLatePlain(tPre, P, vPrePath, vPreMoves, vPreYaws);
            if (bHit)
            {
                tBestInit = tLS;
                iBestSeq = iSequence;
                iBestPre = P;
                bHasBestInit = true;
                break;
            }
        }
        if (bFound)
            break;
    }
    }

    tPlan.bFound = bFound;
    tPlan.pBestEnt = pBestEnt;
    tPlan.vBestDest = vBestDest;
    tPlan.vSolvedAngle = vSolvedAngle;
    tPlan.vBestTargetOrigin = vBestTargetOrigin;
    tPlan.flPlannedLaunchYaw = flPlannedLaunchYaw;
    tPlan.flPlannedImpactYaw = flPlannedImpactYaw;
    tPlan.vBestPlanPath = std::move(vBestPlanPath);
    tPlan.vBestPlanMoves = std::move(vBestPlanMoves);
    tPlan.vBestPlanYaws = std::move(vBestPlanYaws);
    tPlan.iBestLen = iBestLen;
    tPlan.flBestSimTime = flBestSimTime;
    tPlan.flBestRange = flBestRange;
    tPlan.bBestBacktrack = bBestBacktrack;
    tPlan.bBestPreCapture = bBestPreCapture;
    tPlan.bBestCharge = bBestCharge;
    tPlan.bBestEarly = bBestEarly;
    tPlan.flNoPlanDist = pFbEnt ? flFbDist : -1.f;
    tPlan.iNoPlanSolveFail = iSolveFail;
    tPlan.iNoPlanHitFail = iHitFail;
    tPlan.iNoPlanStepFail = iStepFail;
    tPlan.tBestInit = tBestInit;
    tPlan.iBestSeq = iBestSeq;
    tPlan.iBestPre = iBestPre;
    tPlan.bHasBestInit = bHasBestInit;
    tPlan.vPreviewPath = std::move(vPreviewPath);
    return tPlan;
}

bool CAimbotMelee::ReplayWarp(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	// The warp sequence exists for auto warp only. If that toggle is off, stop the walk
	// instead of letting an armed warp replay its plan: this is the last place that can
	// move the player toward a target, so it enforces the rule even if a warp was armed
	// somewhere else.
	if (!Vars::Aimbot::Melee::AutoWarp.Value)
	{
		if (m_bWarpCommitting || m_iWarpStep)
			g_CombatTelemetry.LogEvent("AUTOWARP_REPLAY_BLOCKED", std::format(
				"{{\"step\":{},\"committing\":{}}}", m_iWarpStep, m_bWarpCommitting ? 1 : 0));
		ResetWarp();
		return false;
	}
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
				"{{\"step\":{},\"swung\":{},\"smacked\":{},\"tw\":{},\"ct\":{:.6f},\"smack\":{:.6f},\"lastSmack\":{:.6f}}}",
				m_iWarpStep, m_bWarpSwung ? 1 : 0, m_bWarpSmacked ? 1 : 0, F::Ticks.m_bWarp ? 1 : 0,
				I::GlobalVars->curtime, pWeapon->m_flSmackTime(), m_flWarpSmackTime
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
		// Target teleported away mid-execution (died and respawned far side
		// during the warp): pressing at the old dest wastes the cooldown on
		// air. Abort the commit (warp ticks already spent; cooldown saved).
		if (!m_bWarpSwung && (pTarget->m_vecOrigin() - m_vWarpDest).Length2D() > 256.f)
		{
			g_CombatTelemetry.LogEventNow("AUTOWARP_ABORT_TELEPORT", std::format(
				"ent:{} step:{} dest:[{:.1f},{:.1f},{:.1f}] tgt:[{:.1f},{:.1f},{:.1f}]",
				m_iWarpEnt, m_iWarpStep, m_vWarpDest.x, m_vWarpDest.y, m_vWarpDest.z,
				pTarget->m_vecOrigin().x, pTarget->m_vecOrigin().y, pTarget->m_vecOrigin().z));
			ResetWarp();
			return false;
		}

		if (m_iWarpStep < m_iWarpPressAt && pWeapon->m_flSmackTime() < 0.f && !bSmackTickGrace)
			pCmd->buttons &= ~IN_ATTACK;

		// Deterministic charge press at the plan's charge step. The runtime charge machine fires on
		// real command ticks while the warp runs choked ticks, so its fire step desyncs from the warp
		// swing: on ~half the attempts the cond was absent at the smack tick and the swing fired at
		// 48 range from ~150 hu (GetSwingRange returns 128 ONLY under TF_COND_SHIELD_CHARGE). Plant the
		// IN_ATTACK2 edge here at the exact step the plan simulated so the server ChargeMove starts
		// where the plan counted on it. Tick-count locked, never wall time.
		if (m_bWarpUsesCharge && !m_bWarpChargePlanted && m_bWarpSwung && m_iWarpStep >= m_iWarpChargePressStep)
		{
			pCmd->buttons |= IN_ATTACK2;
			m_bWarpChargePlanted = true;
			m_bChargeFired = true;
			if (g_CombatTelemetry.IsCapturing())
				g_CombatTelemetry.LogEvent("CHARGEREACH_FIRE", std::format(
					"{{\"seq\":{},\"cmd\":{},\"step\":{},\"yaw\":{:.2f},\"warp\":1,\"charging\":{},\"meter\":{:.1f},\"plant\":1}}",
					I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1, pCmd->command_number,
					m_iWarpStep, pCmd->viewangles.y, pLocal->InCond(TF_COND_SHIELD_CHARGE) ? 1 : 0, pLocal->m_flChargeMeter()));
		}

		// Predict the shield charge client-side for the rest of the warp, from the tick after the
		// plan's press step (matches the plan sim: walk 0..pressStep, charge pressStep+1..). The cond
		// is server-only (DoCharge AddCond is GAME_DLL), so the game never predicts it: without this
		// the client walks (450) while the server charges (750) and the arrival desyncs. Driving the
		// gate from the plan step (not the runtime fire step) keeps prediction aligned with the plan
		// on every attempt. ResetWarp clears it so it never leaks into repositioning.
		if (m_bWarpUsesCharge && m_bWarpChargePlanted && m_iWarpStep > m_iWarpChargePressStep)
		{
			pLocal->m_nPlayerCond() |= (1 << TF_COND_SHIELD_CHARGE);
			pLocal->_condition_bits() |= (1 << TF_COND_SHIELD_CHARGE);
		}

		const bool bChargingNow = pLocal->InCond(TF_COND_SHIELD_CHARGE);
		const bool bChargePress = (pCmd->buttons & IN_ATTACK2) && m_bChargeFired;
		// The queued charge press can precede the locally predicted condition
		// for the rest of this burst. Keep using the charge path in that window.
		const bool bChargePending = !bChargingNow && m_bChargeLockActive && m_bWarpUsesCharge
			&& m_iWarpStep >= 0 && size_t(m_iWarpStep) < m_vWarpPlanYaws.size();
		// Permanent closest-AABB lock starts 1 tick BEFORE the charge press, so the aim is locked
		// before launch and the charge moves toward the foe (user: lock 1 tick before charge).
		const bool bChargeLockWindow = m_bWarpUsesCharge && m_iWarpChargePressStep > 0
			&& m_iWarpStep >= m_iWarpChargePressStep - 1;
		const bool bSteerCharge = bChargingNow || bChargePending || bChargeLockWindow;
		if (m_iWarpStep >= 0 && size_t(m_iWarpStep) < m_vWarpPlanMoves.size())
		{
			m_iWarpPlanSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
			m_vWarpCurrentMove = m_vWarpPlanMoves[size_t(m_iWarpStep)];
			PlantWarpRecorded(pCmd, m_vWarpPlanMoves[size_t(m_iWarpStep)]);
		}
		else if (!bSteerCharge && !bChargePress)
			PlantWarpMoveTo(pLocal, pCmd, m_vWarpDest);

		const bool bShouldPress = m_iWarpStep >= m_iWarpPressAt && G::CanPrimaryAttack && pWeapon->m_flSmackTime() < 0.f && !m_bWarpSwung;
		bool bReAimed = false;
		Vec3 vReAim = m_vWarpAim;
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
			const Vec3 vLiveAimPt = MeleeAimPoint(vEyeNow, pTarget->m_vecOrigin() + pTarget->m_vecMins(), pTarget->m_vecOrigin() + pTarget->m_vecMaxs());
			Target_t tLive{ pTarget, TargetEnum::Player, vLiveAimPt, Math::CalcAngle(vEyeNow, vLiveAimPt), 0.f, 0.f, 0 };
			const bool bSolvedLive = !bChargePending && SolveWarpAim(tLive, pLocal, pWeapon, vEyeNow, flLiveRange);
			// The plan aim is the default (trickstab pattern): a committed warp knows
			// its own movement exactly, and backtrack freezes the foe at the verified
			// record. The one sanctioned deviation is the execution-time re-verify
			// below, which re-aims ONLY from a trace that connects this tick (never
			// a blind live re-solve). bSolvedLive is a charge-steering/telemetry hint.

			// Execution-time re-verify/re-aim, EVERY tick of the swing window:
			// the resolving command is written during execution, so aim
			// corrections up to the smack tick still land. The plan verified
			// against a FORECAST pose
				// (record origin + velocity * lead). If the foe changed velocity
				// since (bot reaches path end and stops/turns), that pose never
				// existed and the replayed aim whiffs even though the plan was
				// honest (ladd-charge FAIL: forecast 102 hu past the stopped bot).
				// Re-trace from the REAL eye against the record that actually
				// covers the planted tick; re-aim if it connects, else hold the
				// press (retry next tick, or let the warp end without swinging).
				bool bPressVerified = true;
				{
					const TickRecord* pRec = nullptr;
					if (bBacktrack)
					{
						static thread_local std::vector<TickRecord*> vReRecs;
						vReRecs.clear();
						if (F::Backtrack.GetRecords(pTarget, vReRecs))
							for (auto pR : vReRecs)
								if (pR && !pR->m_bInvalid && (!pRec || std::abs(pR->m_flSimTime - flSimTime) < std::abs(pRec->m_flSimTime - flSimTime)))
									pRec = pR;
					}
					// Pose candidates: (a) planted-tick pose — the nearest record
					// extrapolated to the planted simtime (at press time that
					// record may not exist yet client-side; nearest-available is
					// stale, so extrapolate instead of tracing the stale pose),
					// (b) live pose (covers the stopped/turned foe whose actual
					// planted-tick record the server will pose).
					Vec3 vFeetR = pRec ? pRec->m_vOrigin : pTarget->m_vecOrigin();
					if (pRec)
					{
						const float flAhead = flSimTime - pRec->m_flSimTime;
						if (flAhead > 0.f)
							// Live velocity, not the record's: foes accelerate out of
							// path-end turns during the execution window, and the
							// record-era velocity understates the planted pose.
							vFeetR = pRec->m_vOrigin + pTarget->m_vecVelocity() * flAhead;
					}
					const Vec3 vMinR = pRec ? pRec->m_vMins : pTarget->m_vecMins();
					const Vec3 vMaxR = pRec ? pRec->m_vMaxs : pTarget->m_vecMaxs();
					float flHullR = SDK::AttribHookValue(18, "melee_bounds_multiplier", pWeapon);
					if (pLocal->m_flModelScale() > 1.f)
						flHullR *= pLocal->m_flModelScale();
					const float flBaseR = SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon);
					// 8% margin: the pose can still drift during the smack window.
					const float flWantedR = (m_bWarpUsesCharge ? std::max(flBaseR, kChargeReachDistance) : flBaseR) * 0.92f;
					Vec3 vAimOut;
					bool bHitNow = WarpHitAt(vEyeNow, pTarget, vFeetR, vMinR, vMaxR, flWantedR,
						{ -flHullR, -flHullR, -flHullR }, { flHullR, flHullR, flHullR }, pLocal, nullptr, &vAimOut);
					if (!bHitNow && pRec)
					{
						Vec3 vAimLive;
						if (WarpHitAt(vEyeNow, pTarget, pTarget->m_vecOrigin(), pTarget->m_vecMins(), pTarget->m_vecMaxs(), flWantedR,
							{ -flHullR, -flHullR, -flHullR }, { flHullR, flHullR, flHullR }, pLocal, nullptr, &vAimLive))
						{
							bHitNow = true;
							vAimOut = vAimLive;
							vFeetR = pTarget->m_vecOrigin();
						}
					}
					if (bHitNow)
					{
						if (std::abs(Math::DeltaAngle(vAimOut.y, vAim.y)) > 0.5f || std::abs(Math::DeltaAngle(vAimOut.x, vAim.x)) > 0.5f)
						{
							vReAim = vAimOut;
							vAim = vAimOut;
							bReAimed = true;
							++m_iWarpReaims;
						}
					}
					// Abort only the INITIAL press when both poses miss; later
					// window ticks keep re-aiming as records arrive.
					else if (bShouldPress)
					{
						bPressVerified = false;
						++m_iWarpPressHolds;
					}
					g_CombatTelemetry.LogEventNow("AUTOWARP_REVERIFY", std::format(
						"ent:{} step:{} hit:{} reaim:{} bt:{} rec:{} feet:[{:.1f},{:.1f},{:.1f}]",
						m_iWarpEnt, m_iWarpStep, bHitNow ? 1 : 0, bReAimed ? 1 : 0, bBacktrack ? 1 : 0,
						pRec ? TIME_TO_TICKS(pRec->m_flSimTime) : 0, vFeetR.x, vFeetR.y, vFeetR.z));
				}
				if (bShouldPress && bPressVerified)
				{
					pCmd->buttons |= IN_ATTACK;
					m_bAimbotSwing = true;
					m_flPressRange = flLiveRange >= 0.f ? flLiveRange : m_flRange;
					G::AimTarget = { m_iWarpEnt, I::GlobalVars->tickcount, 0 };
					G::AimPoint = { m_vWarpDest + pLocal->m_vecViewOffset(), I::GlobalVars->tickcount };
					// No standalone charge arm here: the warp plant is deterministic,
					// and Tracking/Aim racing it double-fires IN_ATTACK2 then the
					// swing press cancels that premature charge (meter zeroed).
				}

			if (G::Attacking = SDK::IsAttacking(pLocal, pWeapon, pCmd, true))
				F::Aimbot.m_eRanType = EWeaponType::MELEE;

			const float flSmackRef = pWeapon->m_flSmackTime() > 0.f ? pWeapon->m_flSmackTime() : m_flWarpSmackTime;
			const bool bSmackNow = bSmackTickGrace || (flSmackRef > 0.f && (I::GlobalVars->curtime + 1e-4f > flSmackRef));
			if (bSmackNow)
				m_bWarpSmacked = true;

			if (bChargePress)
			{
				// Pre-charge IN_ATTACK2 tick: replay the plan's recorded launch yaw (engine-exact).
				const bool bRec = m_bWarpUsesCharge && m_iWarpStep >= 0
					&& size_t(m_iWarpStep) < m_vWarpPlanYaws.size();
				const float flYaw = bRec ? m_vWarpPlanYaws[size_t(m_iWarpStep)] : m_vChargeAim.y;
				const Vec3 vAng = { 0.f, flYaw, 0.f };
				SDK::FixMovement(pCmd, vAng);
				pCmd->viewangles = vAng;
				G::PSilentAngles = true;
				m_flChargeLockYaw = flYaw;
				m_bChargeLockActive = true;
			}
			else if (bSteerCharge)
			{
				// Faithful replay of the engine-exact plan: follow the recorded plan yaw (the aim the
				// real-game sim used), NOT a live re-aim. Re-aiming live diverges from the verified
				// plan arrival; replaying it exactly makes the client prediction match the server.
				const bool bRec = m_bWarpUsesCharge && m_iWarpStep >= 0
					&& size_t(m_iWarpStep) < m_vWarpPlanYaws.size();
				const float flYaw = bRec ? m_vWarpPlanYaws[size_t(m_iWarpStep)] : m_flChargeLockYaw;
				const Vec3 vAng = { bSmackNow ? vAim.x : 0.f, flYaw, 0.f };
				m_flChargeLockYaw = flYaw;
				m_bChargeLockActive = true;
				SDK::FixMovement(pCmd, vAng);
				pCmd->viewangles = vAng;
				G::PSilentAngles = true;
			}
			else
			{
				// Plain warp (no charge): Rijin server-side silent aim - apply the verified commit aim
				// silently, no permanent lock / visible angle snaps; the hit resolves on the exact tick.
				SDK::FixMovement(pCmd, vAim);
				pCmd->viewangles = vAim;
				G::PSilentAngles = true;
			}
			if (bSmackNow && g_CombatTelemetry.IsCapturing())
			{
				const Vec3 vTargetFeet = pTarget->m_vecOrigin();
				g_CombatTelemetry.LogEvent("AUTOWARP_IMPACT_PREDICTED", std::format(
					"{{\"ent\":{},\"step\":{},\"ct\":{:.6f},\"smack\":{:.6f},\"grace\":{},\"chg\":{},\"pending\":{},\"liveSolve\":{},\"eye\":[{:.2f},{:.2f},{:.2f}],\"target\":[{:.2f},{:.2f},{:.2f}],\"ang\":[{:.2f},{:.2f}],\"range\":{}}}",
					m_iWarpEnt, m_iWarpStep, I::GlobalVars->curtime, flSmackRef, bSmackTickGrace ? 1 : 0,
					bChargingNow ? 1 : 0, bChargePending ? 1 : 0, bSolvedLive ? 1 : 0,
					vEyeNow.x, vEyeNow.y, vEyeNow.z, vTargetFeet.x, vTargetFeet.y, vTargetFeet.z,
					pCmd->viewangles.x, pCmd->viewangles.y, pWeapon->GetSwingRange()));
				// Truth AFTER the aim lock is applied: what the game's swing trace actually hits from
				// the real eye + locked aim. hitEnt==target -> hit; world -> geometry; -1 -> angle/range.
				// The trace MUST pose the foe to the record the press rewinds to (backtrack): the
				// server resolves the swing there, while the live foe has moved on during the warp.
				// Tracing the live foe measured the wrong state and reported fake frac-1.0 whiffs.
				Vec3 vRestoreOrg = pTarget->m_vecOrigin();
				Vec3 vRestoreAbs = pTarget->GetAbsOrigin();
				Vec3 vRestoreMin = pTarget->m_vecMins(), vRestoreMax = pTarget->m_vecMaxs();
				const TickRecord* pTruthRec = nullptr;
				if (bBacktrack)
				{
					static thread_local std::vector<TickRecord*> vTruthRecs;
					vTruthRecs.clear();
					if (F::Backtrack.GetRecords(pTarget, vTruthRecs))
						for (auto pR : vTruthRecs)
							if (pR && !pR->m_bInvalid && (!pTruthRec || std::abs(pR->m_flSimTime - m_flWarpSimTime) < std::abs(pTruthRec->m_flSimTime - m_flWarpSimTime)))
								pTruthRec = pR;
				}
				if (pTruthRec)
				{
					pTarget->m_vecOrigin() = pTruthRec->m_vOrigin;
					pTarget->SetAbsOrigin(pTruthRec->m_vOrigin);
					pTarget->m_vecMins() = pTruthRec->m_vMins + PLAYER_ORIGIN_COMPRESSION;
					pTarget->m_vecMaxs() = pTruthRec->m_vMaxs - PLAYER_ORIGIN_COMPRESSION;
				}
				CGameTrace tr{};
				MeleeGameSwingTraceRaw(pWeapon, pLocal, pLocal->GetShootPos(), pCmd->viewangles, tr);
				const int iHitEnt = tr.m_pEnt ? tr.m_pEnt->entindex() : -1;
				const Vec3 vRecPos = pTruthRec ? pTruthRec->m_vOrigin : vTargetFeet;
				g_CombatTelemetry.LogEvent("AUTOWARP_SWING_TRUTH", std::format(
					"{{\"ent\":{},\"step\":{},\"hitEnt\":{},\"isTgt\":{},\"frac\":{:.3f},\"dist\":{:.1f},\"range\":{},\"bt\":{},\"eye\":[{:.2f},{:.2f},{:.2f}],\"aim\":[{:.2f},{:.2f}],\"end\":[{:.2f},{:.2f},{:.2f}],\"tgt\":[{:.2f},{:.2f},{:.2f}],\"recPos\":[{:.2f},{:.2f},{:.2f}]}}",
					m_iWarpEnt, m_iWarpStep, iHitEnt, (tr.m_pEnt == pTarget) ? 1 : 0,
					tr.fraction, tr.startpos.DistTo(tr.endpos), pWeapon->GetSwingRange(), bBacktrack ? 1 : 0,
					vEyeNow.x, vEyeNow.y, vEyeNow.z, pCmd->viewangles.x, pCmd->viewangles.y,
					tr.endpos.x, tr.endpos.y, tr.endpos.z, vTargetFeet.x, vTargetFeet.y, vTargetFeet.z,
					vRecPos.x, vRecPos.y, vRecPos.z));
				pTarget->m_vecOrigin() = vRestoreOrg;
				pTarget->SetAbsOrigin(vRestoreAbs);
				pTarget->m_vecMins() = vRestoreMin;
				pTarget->m_vecMaxs() = vRestoreMax;
			}
		}
		else if (bSteerCharge)
		{
			// Non-swing charge tick: faithful replay of the engine-exact plan yaw.
			const bool bRec = m_bWarpUsesCharge && m_iWarpStep >= 0
				&& size_t(m_iWarpStep) < m_vWarpPlanYaws.size();
			const float flYaw = bRec ? m_vWarpPlanYaws[size_t(m_iWarpStep)] : m_flChargeLockYaw;
			const Vec3 vAng = { 0.f, flYaw, 0.f };
			m_flChargeLockYaw = flYaw;
			m_bChargeLockActive = true;
			SDK::FixMovement(pCmd, vAng);
			pCmd->viewangles = vAng;
			G::PSilentAngles = true;
		}
		else if (!bChargePress)
		{
			// Plain warp, non-swing tick: silent verified aim, no permanent lock.
			SDK::FixMovement(pCmd, m_vWarpAim);
			pCmd->viewangles = m_vWarpAim;
			G::PSilentAngles = true;
		}
		// Replay the exact engine-sim command packet verbatim (angles + forward/side). The branches
		// above own the buttons / backtrack rewind; this makes execution == simulation == server,
		// with no live re-aim or re-projection to drift away from the verified plan.
		if (m_iWarpStep >= 0 && size_t(m_iWarpStep) < m_vWarpPlanCmds.size())
		{
			const auto& pc = m_vWarpPlanCmds[size_t(m_iWarpStep)];
			pCmd->viewangles = pc.vAng;
			pCmd->forwardmove = pc.flFwd;
			pCmd->sidemove = pc.flSide;
			G::PSilentAngles = true;
			if (bReAimed)
			{
				SDK::FixMovement(pCmd, pCmd->viewangles, vReAim);
				pCmd->viewangles = vReAim;
			}
		}
		if (g_CombatTelemetry.IsCapturing())
		{
			const auto iStep = static_cast<std::size_t>(m_iWarpStep);
			const Vec3 vBefore = iStep < m_vWarpPlanPositions.size() ? m_vWarpPlanPositions[iStep] : Vec3{};
			const Vec3 vAfter = iStep + 1 < m_vWarpPlanPositions.size() ? m_vWarpPlanPositions[iStep + 1] : Vec3{};
			const Vec3 vActual = pLocal->m_vecOrigin();
			const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
			g_CombatTelemetry.LogEvent("AUTOWARP_PLAN_STEP", std::format(
				"{{\"seq\":{},\"cmd\":{},\"step\":{},\"plannedBefore\":[{:.2f},{:.2f},{:.2f}],\"plannedAfter\":[{:.2f},{:.2f},{:.2f}],\"actual\":[{:.2f},{:.2f},{:.2f}],\"charge\":{},\"pending\":{},\"plannedYaw\":{:.2f},\"commandYaw\":{:.2f},\"buttons\":{}}}",
				iSequence, pCmd->command_number, m_iWarpStep, vBefore.x, vBefore.y, vBefore.z,
				vAfter.x, vAfter.y, vAfter.z, vActual.x, vActual.y, vActual.z,
				bChargingNow ? 1 : 0, bChargePending ? 1 : 0,
				iStep < m_vWarpPlanYaws.size() ? m_vWarpPlanYaws[iStep] : 0.f,
				pCmd->viewangles.y, pCmd->buttons));
		}
		return true;
}

bool CAimbotMelee::RunAutoWarp(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd, const std::vector<Target_t>& vTargets)
{
	// ────────────────────────────────────────────────────────────────────────
	// AutoWarp: plan a choke-replayed melee warp, then execute it verbatim.
	//
	// Planning (only when no active commit and physically able to attack):
	//   pass 0 = plain warp (base swing range); cap to instant P=0 on the
	//            charge-ready first tick (free hugger clear),
	//   pass 1 = charge warp (128 range, charge speed simulated, Early/Late).
	//   The pre-swing budget P is extended until WarpHitAt verifies a hit from
	//   the simulated arrival eye. No verified hit -> no commit.
	//   Skip-plain: after the dual first tick only the charge pass runs until
	//   the attack gate re-enables (s_bSkipPlain).
	//
	// Execution (m_bWarpCommitting): every tick replays m_vWarpPlanCmds[step]
	//   verbatim (angles + forward/side) and the charge press at the plan's
	//   step; the swing tick rewinds tick_count to the verified record
	//   (PlantAttackTick) so the server resolves the foe at exactly the
	//   simulated state. Execution-time re-verify may re-aim (trace-verified
	//   only) when the foe deviated from the forecast pose mid-flight.
	// ────────────────────────────────────────────────────────────────────────
	if (!Vars::Aimbot::Melee::AutoWarp.Value || pWeapon->GetWeaponID() == TF_WEAPON_KNIFE)
	{
		if (m_bWarpCommitting)
			ResetWarp();
		return false;
	}

	if (m_bWarpCommitting)
	{
		// Verbatim executor: true while the commit owns the tick.
		if (ReplayWarp(pLocal, pWeapon, pCmd))
			return true;
		return false;
	}


	if (F::Ticks.m_bWarp || F::Ticks.m_bDoubletap || IsChargeBusy()
		|| pLocal->InCond(TF_COND_SHIELD_CHARGE) || pLocal->InCond(TF_COND_HALLOWEEN_KART) || F::AutoRocketJump.IsRunning())
		return false;
	// Cooldown-aware planning: during smack windup / cooldown the plan head
	// simulates the remaining wait as approach steps (shifted warp ticks
	// consume cooldown too), so a warp can start BEFORE the swing can legally
	// initiate and press the tick it re-arms. If wait + smack does not fit the
	// tick budget, refuse cleanly (zero spent). The plain pass re-arms during
	// cooldown so a foe that closed the gap is still covered.
	static bool s_bSkipPlain = false;

	const int iMaxPacket = std::max(std::min({
		F::Ticks.m_iShiftedTicks,
		F::Ticks.m_iMaxUsrCmdProcessTicks - I::ClientState->chokedcommands - 1,
		MAX_COMMANDS - I::ClientState->chokedcommands - 1 }), 0);
	const int iSmackTicks = MeleeTiming::SmackResolveCommands(pWeapon);
	if (iMaxPacket < iSmackTicks + 1)
	{
		static int s_iWarpSkipNext = 0;
		if (I::GlobalVars->tickcount >= s_iWarpSkipNext)
		{
			s_iWarpSkipNext = I::GlobalVars->tickcount + 66;
			g_CombatTelemetry.LogEvent("WARP_SKIP", std::format(
				"{{\"why\":\"bank\",\"bank\":{},\"need\":{}}}", F::Ticks.m_iShiftedTicks, iSmackTicks + 1));
		}
		// RC economy (user): RC only ever REDUCES cost - if it cannot make
		// the hit, warp/DT behavior is unchanged. A filling hold eating the
		// packet budget must therefore yield it: cancel into the burst and
		// let warp replan next tick at its normal price.
		if (F::PacketBuffer.MeleeHoldActive())
			F::PacketBuffer.CancelMeleeHold("warp-bank");
		else if (F::PacketBuffer.IsMeleeBufferArmed())
			F::PacketBuffer.DrainSwingRoll();
		return false;
	}

	int iCooldownTicks = 0;
	if (pWeapon->m_flSmackTime() >= 0.f)
	{
		// Smack windup in flight: never plan over it — the previous swing may
		// kill the target mid-execution (respawn teleport under the commit).
		s_bSkipPlain = false;
		return false;
	}
	if (!G::CanPrimaryAttack)
	{
		const float flReadyAt = pWeapon->m_flNextPrimaryAttack();
		iCooldownTicks = std::max(int(ceilf((flReadyAt - I::GlobalVars->curtime) / TICK_INTERVAL)), 0);
		if (iCooldownTicks + iSmackTicks + 1 > iMaxPacket)
		{
			s_bSkipPlain = false;
			return false;
		}
		s_bSkipPlain = false;
	}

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
		&& Vars::Aimbot::Melee::ChargeTiming.Value == Vars::Aimbot::Melee::ChargeTimingEnum::Early
		&& iSmackTicks >= kEarlyChargePressStep + 1;
	// ChargeReach-preferred (user): when enabled and charge is ready, the charge
	// sequence is THE plan - one sim, planned and executed as a unit. Plain is
	// used only when the target is hittable without warp budget (P=0 instant
	// swing), or as a last fallback when no charge plan validates. The old
	// plain-first full-budget walk reached almost everything on foot, so charge
	// almost never fired despite being toggled on and ready.
	const bool bChargeFirst = bChargeReachReady;
	// First attack tick after the gate re-enables: naive dual sim (plain warp,
	// then charge warp). After that only the charge pass runs until we cannot
	// attack again. No extra predicates: the charge plan needs a prep tick
	// anyway, and the dual first tick covers anyone who hugged us.
	const bool bPlainPass = !bChargeFirst || !s_bSkipPlain;
	if (bChargeFirst && bPlainPass)
		s_bSkipPlain = true;
	const Vec3 vEyeOff = pLocal->m_vecViewOffset();
	const Vec3 vMyPos = pLocal->m_vecOrigin();
	MeleeWarpParams_t tParams;
	tParams.iMaxPacket = iMaxPacket;
	tParams.iSmackTicks = iSmackTicks;
	tParams.flRange = flRange;
	tParams.flHull = flHull;
	tParams.bChargeReady = bChargeReachReady;
	tParams.bEarly = bEarlyCharge;
	tParams.bChargeFirst = bChargeFirst;
	tParams.bPlainPass = bPlainPass;
	tParams.iCooldownTicks = iCooldownTicks;
	MeleeWarpPlan_t tPlan = PlanMeleeWarp(pLocal, pWeapon, vTargets, tParams);
	if (!tPlan.bFound)
	{
		static int s_iWarpNoPlanNext = 0;
		if (I::GlobalVars->tickcount >= s_iWarpNoPlanNext)
		{
			s_iWarpNoPlanNext = I::GlobalVars->tickcount + 66;
			g_CombatTelemetry.LogEvent("WARP_NOPLAN", std::format(
				"{{\"bank\":{},\"packet\":{},\"chargeReady\":{}}}", F::Ticks.m_iShiftedTicks, iMaxPacket, bChargeReachReady ? 1 : 0));
		}
	}

	// Verbatim execution packets from the verified plan. StepCmd parity: the foe
	// origin is the VERIFIED record when backtracking, not the live origin.
	m_vWarpPlanCmds.clear();
	if (tPlan.bFound && tPlan.pBestEnt)
	{
		const int iPressAt = std::max(tPlan.iBestLen - iSmackTicks - 1, 0);
		const int iChargePressAbs = tPlan.bBestCharge ? (iPressAt + WarpChargePressStep(tPlan.bBestEarly, iSmackTicks)) : -1;
		const Vec3 vFeet = (tPlan.bBestBacktrack && tPlan.vBestTargetOrigin.Length2D() > 1.f)
			? tPlan.vBestTargetOrigin : tPlan.pBestEnt->m_vecOrigin();
		for (size_t t = 0; t < tPlan.vBestPlanMoves.size(); ++t)
		{
			Vec3 vAim;
			const bool bImpactTick = int(t) + 1 >= int(tPlan.vBestPlanMoves.size());
			if (bImpactTick)
			{
				// Impact/smack tick: replay the EXACT aim WarpHitAt verified at the
				// arrival (post-move eye, record pose). Transit ticks keep their
				// per-tick aim: Early Charge locks 750 HU/s to viewangles.y, so
				// forcing the arrival yaw across transit would bend the charge.
				vAim = tPlan.vSolvedAngle;
			}
			else
			{
				const Vec3 vEye = (t < tPlan.vBestPlanPath.size() ? tPlan.vBestPlanPath[t] : tPlan.vBestDest) + vEyeOff;
				const Vec3 vAimPos = MeleeAimPoint(vEye, vFeet + tPlan.pBestEnt->m_vecMins(), vFeet + tPlan.pBestEnt->m_vecMaxs());
				vAim = Math::CalcAngle(vEye, vAimPos);
				// Charge steps replay the PLANNER yaw verbatim (turn-capped sim):
				// the server moves along cmd viewangles.y while charging, so a
				// recomputed forecast-aim yaw here bends the charge off the
				// verified path. The press-step tick IS the rotate tick: it
				// carries the launch yaw, charge movement starts next tick.
				if (tPlan.bBestCharge && int(t) >= iChargePressAbs)
					vAim = { 0.f, int(t) == iChargePressAbs ? tPlan.flPlannedLaunchYaw
						: (t < tPlan.vBestPlanYaws.size() ? tPlan.vBestPlanYaws[t] : vAim.y), 0.f };
			}
			const auto vCmd = MeleeWorldToCommand(vAim.y, tPlan.vBestPlanMoves[t].x, tPlan.vBestPlanMoves[t].y);
			m_vWarpPlanCmds.push_back({ vAim, vCmd[0], vCmd[1] });
		}
	}

	if (!tPlan.vPreviewPath.empty())
	{
		const float flUntil = I::GlobalVars->realtime + TICK_INTERVAL;
		const Color_t tColor = tPlan.bFound ? Vars::Aimbot::Melee::WarpInRangeColor.Value
			: Vars::Aimbot::Melee::WarpOutOfRangeColor.Value;
		auto vPreviewPath = tPlan.vPreviewPath;
		for (auto& vPoint : vPreviewPath)
			vPoint.z += 3.f; // Lift the foot path just clear of the floor.
		MeleePreview::AddPath(MeleePreview::Warp, vPreviewPath, flUntil, tColor);
	}

	// Confirmed-hit-only: commit and swing ONLY when the planner verified a hit.
	if (!tPlan.bFound || tPlan.iBestLen < 0 || !tPlan.pBestEnt)
	{
		static int s_iLastNoPlanLog = -1000;
		const int iTickNow = I::GlobalVars ? I::GlobalVars->tickcount : 0;
		if (iTickNow - s_iLastNoPlanLog >= 66)
		{
			s_iLastNoPlanLog = iTickNow;
			g_CombatTelemetry.LogEvent("AUTOWARP_NOPLAN", std::format(
				"{{\"maxPacket\":{},\"bank\":{},\"targets\":{},\"preview\":{},\"smackT\":{},\"canPri\":{},\"dist\":{:.1f},\"solveFail\":{},\"hitFail\":{},\"stepFail\":{}}}",
				iMaxPacket, F::Ticks.m_iShiftedTicks, int(vTargets.size()),
				tPlan.vPreviewPath.empty() ? 0 : 1, iSmackTicks, G::CanPrimaryAttack ? 1 : 0,
				tPlan.flNoPlanDist, tPlan.iNoPlanSolveFail, tPlan.iNoPlanHitFail, tPlan.iNoPlanStepFail));
		}
		return false;
	}

	const int iLen = tPlan.iBestLen;
	if (iLen <= 0 || iLen > iMaxPacket)
		return false;

	// A verified AutoWarp commit owns the stream outright: an RC window left
	// open would keep delaying the replayed commands (ManagePacket hands the
	// send decision to the hold) and desync the sequence from the plan.
	F::PacketBuffer.CancelMeleeHold("autowarp");
	m_bWarpCommitting = true;
	m_iWarpEnt = tPlan.pBestEnt->entindex();
	m_iWarpStep = 0;
	m_iWarpPressAt = std::max(iLen - iSmackTicks - 1, 0);
	m_vWarpDest = tPlan.vBestDest;
	m_vWarpAim = tPlan.vSolvedAngle;
	m_vWarpPlanMoves = std::move(tPlan.vBestPlanMoves);
	m_vWarpPlanPositions = std::move(tPlan.vBestPlanPath);
	m_vWarpPlanYaws = std::move(tPlan.vBestPlanYaws);
	m_bWarpUsesCharge = tPlan.bBestCharge;
	m_flWarpLaunchYaw = tPlan.flPlannedLaunchYaw;
	m_iWarpChargePressStep = tPlan.bBestCharge ? (m_iWarpPressAt + WarpChargePressStep(tPlan.bBestEarly, iSmackTicks)) : 0;
	m_iWarpChargeFiredStep = -1;
	m_bWarpChargePlanted = false;
	m_iWarpReaims = 0;
	m_iWarpPressHolds = 0;
	m_flWarpSimTime = tPlan.flBestSimTime;
	m_bWarpBacktrack = tPlan.bBestBacktrack;
	m_bWarpSwung = pWeapon->m_flSmackTime() > 0.f;
	m_flWarpSmackTime = pWeapon->m_flSmackTime();
	m_bWarpSmacked = false;
	m_bChargeLockActive = false;

	if (MeleeReach::ShiftAllowed())
	{
		// Name the toggles that let a warp commit happen, so "everything is off" can be
		// checked against what the running build actually read.
		g_CombatTelemetry.LogEvent("AUTOWARP_TOGGLES", std::format(
			"{{\"auto\":{},\"chargeReach\":{},\"chargeBot\":{},\"trick\":{},\"dt\":{},\"warp\":{},\"wid\":{}}}",
			Vars::Aimbot::Melee::AutoWarp.Value ? 1 : 0, Vars::Aimbot::Melee::ChargeReach.Value ? 1 : 0,
			Vars::Aimbot::Melee::ChargeBot.Value ? 1 : 0, Vars::Aimbot::Melee::AutoTrickstab.Value ? 1 : 0,
			Vars::Doubletap::Doubletap.Value ? 1 : 0, Vars::Doubletap::Warp.Value ? 1 : 0,
			pWeapon ? pWeapon->GetWeaponID() : 0));
		F::Ticks.m_bWarp = true;
		F::Ticks.m_eWarpOwner = EWarpOwner::Melee;
		F::Ticks.m_iShiftedGoal = F::Ticks.ReleaseGoal(iLen - 1);
	}
	else
	{
		// No transport enabled: the plan still walks, but it is not compressed into an
		// instant hit behind the user's back.
		g_CombatTelemetry.LogEvent("MELEE_SHIFT_BLOCKED", "{\"src\":\"autowarp\"}");
	}

	g_CombatTelemetry.Trigger("AUTOWARP_COMMIT", std::format(
		"{{\"seq\":{},\"cmd\":{},\"ent\":{},\"bestLen\":{},\"len\":{},\"smackT\":{},\"full\":{},\"early\":{},\"chgReady\":{},\"chargeStep\":{},\"preCapture\":{},\"planSteps\":{},\"range\":{:.1f},\"dest\":[{:.1f},{:.1f},{:.1f}],\"pos\":[{:.1f},{:.1f},{:.1f}],\"target\":[{:.1f},{:.1f},{:.1f}],\"backtrack\":{},\"targetSimTime\":{:.6f},\"plannedLaunchYaw\":{:.2f},\"plannedImpactYaw\":{:.2f},\"solvedAim\":[{:.2f},{:.2f}]}}",
		I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1, pCmd->command_number,
		m_iWarpEnt, tPlan.iBestLen, iLen, iSmackTicks, 0, tPlan.bBestEarly ? 1 : 0, tPlan.bBestCharge ? 1 : 0,
		m_iWarpChargePressStep, tPlan.bBestPreCapture ? 1 : 0, m_vWarpPlanMoves.size(), tPlan.flBestRange,
		m_vWarpDest.x, m_vWarpDest.y, m_vWarpDest.z, vMyPos.x, vMyPos.y, vMyPos.z,
		tPlan.vBestTargetOrigin.x, tPlan.vBestTargetOrigin.y, tPlan.vBestTargetOrigin.z, m_bWarpBacktrack ? 1 : 0, m_flWarpSimTime,
		tPlan.flPlannedLaunchYaw, tPlan.flPlannedImpactYaw, m_vWarpAim.x, m_vWarpAim.y
	));

	if (!m_vWarpPlanMoves.empty())
	{
		m_iWarpPlanSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
		m_vWarpCurrentMove = m_vWarpPlanMoves.front();
		PlantWarpRecorded(pCmd, m_vWarpPlanMoves.front());
	}

	if (m_iWarpStep >= m_iWarpPressAt)
	{
		pCmd->buttons |= IN_ATTACK;
		m_bAimbotSwing = true;
		m_flPressRange = tPlan.flBestRange;
		G::AimTarget = { m_iWarpEnt, I::GlobalVars->tickcount, 0 };
		G::AimPoint = { m_vWarpDest + vEyeOff, I::GlobalVars->tickcount };
		// No standalone arm at warp press (see ReplayWarp).
		if (G::Attacking = SDK::IsAttacking(pLocal, pWeapon, pCmd, true))
			F::Aimbot.m_eRanType = EWeaponType::MELEE;
	}

	SDK::FixMovement(pCmd, m_vWarpAim);
	pCmd->viewangles = m_vWarpAim;
	if (m_iWarpStep >= m_iWarpPressAt)
		G::PSilentAngles = true;
	return true;
}

// Reverse causality's primer. The window has to be FULL on the tick the swing actually
// connects, so it must open far enough ahead that the fill completes before contact. The
// test is the game's own swing trace (MeleeGameSwingTrace, DoSwingTrace vtable 460),
// advanced along a one-dimensional approach:
//
//   - the local eye accelerates with the engine's own rule (sv_accelerate 10, capped by
//     MaxSpeed / the 30 hu/s air cap), exactly like MeleeReach::Travel. Using the current
//     speed only made the forecast ~6 ticks late in the debug run (predicted 14, contact
//     happened at 8) because the player was still accelerating;
//   - the target keeps its current horizontal speed along the line;
//   - each step aims at the target's closest AABB point at that step.
//
// The caller arms when the first contact is inside [ResolveCommands, cap-1], i.e. the fill
// can complete at least one tick before the swing connects.
static bool MeleeContactIn(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CBaseEntity* pTarget, int iTicks, int* pContact = nullptr)
{
	if (pContact)
		*pContact = -1;
	if (!pLocal || !pWeapon || !pTarget || iTicks < 1)
		return false;
	if (!pTarget->IsPlayer())
		return false;
	auto pPlayer = pTarget->As<CTFPlayer>();
	if (!pPlayer || !pPlayer->IsAlive() || pPlayer->IsInvulnerable())
		return false;

	const Vec3 vEye = pLocal->GetShootPos();
	const Vec3 vOrigin = pPlayer->m_vecOrigin();
	const Vec3 vMins = pPlayer->m_vecMins();
	const Vec3 vMaxs = pPlayer->m_vecMaxs();
	const Vec3 vClosest = vEye.Clamp(vOrigin + vMins, vOrigin + vMaxs);
	const Vec3 vDelta = vClosest - vEye;
	const float flGap = vDelta.Length();
	if (flGap < 1.f)
		return false;   // already in reach: press now, buffering would only delay it
	const Vec3 vDir = vDelta / flGap;

	const float flRange = SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon);
	const float flDT = TICK_INTERVAL;
	const float flMaxSpeed = SDK::MaxSpeed(pLocal);
	const bool bAir = !pLocal->m_hGroundEntity();
	const float flTheir = std::max(-pPlayer->m_vecVelocity().Dot(vDir), 0.f);
	// The swing trace reaches roughly range + swing hull (18) past the closest point. If
	// even that generous bound cannot be closed inside the horizon, skip the traces.
	if (flGap > flRange + 24.f
		+ (std::max(pLocal->m_vecVelocity().Dot(vDir), 0.f) + flTheir) * iTicks * flDT)
		return false;

	// Per-tick engine acceleration, the same rule MeleeReach::Travel uses.
	float flSpeed = std::clamp(pLocal->m_vecVelocity().Dot(vDir), 0.f, flMaxSpeed);
	float flTravel = 0.f;
	int iContact = -1;
	for (int k = 0; k <= iTicks; ++k)
	{
		const Vec3 vEyeK = vEye + vDir * flTravel;
		const Vec3 vOriginK = vOrigin - vDir * (flTheir * k * flDT);
		const Vec3 vClosestK = vEyeK.Clamp(vOriginK + vMins, vOriginK + vMaxs);
		pPlayer->m_vecOrigin() = vOriginK;
		pPlayer->SetAbsOrigin(vOriginK);
		const bool bHit = MeleeGameSwingTrace(pWeapon, pLocal, pPlayer, vEyeK,
			Math::CalcAngle(vEyeK, vClosestK), flRange, false);
		if (bHit)
		{
			iContact = k;
			break;
		}

		const float flWish = bAir ? std::min(MeleeReach::kAirCap, flMaxSpeed) : flMaxSpeed;
		const float flAdd = std::clamp(MeleeReach::kAccel * flDT * flWish, 0.f,
			std::max(flMaxSpeed - flSpeed, 0.f));
		flSpeed = std::min(flSpeed + flAdd, flMaxSpeed);
		flTravel += flSpeed * flDT;
	}
	pPlayer->m_vecOrigin() = vOrigin;
	pPlayer->SetAbsOrigin(vOrigin);
	if (pContact)
		*pContact = iContact;
	return iContact >= 0;
}

// Optimistic contact bound for the RC primer: the player runs flat-out from
// this instant (instant max speed, no accel ramp) and the target closes at
// its own max speed. Returns the earliest tick a swing trace can connect.
static int MeleeEarliestContact(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CBaseEntity* pTarget, int iTicks)
{
	if (!pLocal || !pWeapon || !pTarget || iTicks < 1 || !pTarget->IsPlayer())
		return -1;
	auto pPlayer = pTarget->As<CTFPlayer>();
	if (!pPlayer || !pPlayer->IsAlive() || pPlayer->IsInvulnerable())
		return -1;
	const Vec3 vEye = pLocal->GetShootPos();
	const Vec3 vOrigin = pPlayer->m_vecOrigin();
	const Vec3 vMins = pPlayer->m_vecMins();
	const Vec3 vMaxs = pPlayer->m_vecMaxs();
	const Vec3 vClosest = vEye.Clamp(vOrigin + vMins, vOrigin + vMaxs);
	const Vec3 vDelta = vClosest - vEye;
	const float flGap = vDelta.Length();
	if (flGap < 1.f)
		return 0;
	const Vec3 vDir = vDelta / flGap;
	const float flRange = SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon);
	const float flDT = TICK_INTERVAL;
	const float flMaxSpeed = SDK::MaxSpeed(pLocal);
	// Optimistic 1-D bound: airborne players keep their current closing
	// velocity (air accel cannot add along wishdir beyond cap 30, but
	// existing momentum toward the target persists).
	const float flVelToward = pLocal->m_vecVelocity().Dot(vDir);
	const float flSpeed = !pLocal->m_hGroundEntity()
		? std::max(MeleeReach::kAirCap, std::min(flMaxSpeed, flVelToward))
		: flMaxSpeed;
	const float flTheirVelToward = -pPlayer->m_vecVelocity().Dot(vDir);
	const float flTheir = std::max(SDK::MaxSpeed(pPlayer), flTheirVelToward);
	int iEarliest = -1;
	for (int k = 0; k <= iTicks; ++k)
	{
		const Vec3 vEyeK = vEye + vDir * (flSpeed * k * flDT);
		const Vec3 vOriginK = vOrigin - vDir * (flTheir * k * flDT);
		const Vec3 vClosestK = vEyeK.Clamp(vOriginK + vMins, vOriginK + vMaxs);
		pPlayer->m_vecOrigin() = vOriginK;
		pPlayer->SetAbsOrigin(vOriginK);
		if (MeleeGameSwingTrace(pWeapon, pLocal, pPlayer, vEyeK, Math::CalcAngle(vEyeK, vClosestK), flRange, false))
		{
			iEarliest = k;
			break;
		}
	}
	pPlayer->m_vecOrigin() = vOrigin;
	pPlayer->SetAbsOrigin(vOrigin);
	return iEarliest;
}

// Engine-step contact forecast for the RC primer: the player's approach is
// simulated with the game's own movement (ProcessMovement via MeleeEngineStep)
// from the captured planning state, and the target keeps its FULL current
// velocity vector (lateral motion included). The 1-D forecast it replaces
// assumed optimal acceleration toward the target and closing-only target
// motion, which armed windows the real approach could never stamp
// (ladd-rc FAIL 2026-12-12: prime at contact 18, depth release, fallback
// whiff). Falls back to the 1-D forecast when engine sim is unavailable.
static bool MeleeContactInEngine(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CBaseEntity* pTarget, int iTicks, int* pContact = nullptr)
{
	if (pContact)
		*pContact = -1;
	if (!pLocal || !pWeapon || !pTarget || iTicks < 1 || !pTarget->IsPlayer())
		return false;
	auto pPlayer = pTarget->As<CTFPlayer>();
	if (!pPlayer || !pPlayer->IsAlive() || pPlayer->IsInvulnerable())
		return false;

	const Vec3 vOrigin = pPlayer->m_vecOrigin();
	const Vec3 vMins = pPlayer->m_vecMins();
	const Vec3 vMaxs = pPlayer->m_vecMaxs();
	const Vec3 vVel = pPlayer->m_vecVelocity();
	const Vec3 vEye0 = pLocal->GetShootPos();
	const Vec3 vClosest0 = vEye0.Clamp(vOrigin + vMins, vOrigin + vMaxs);
	const float flGap0 = vEye0.DistTo(vClosest0);
	if (flGap0 < 1.f)
		return false;
	const float flRange = SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon);
	const float flDT = TICK_INTERVAL;
	{
		const Vec3 vDir0 = (vClosest0 - vEye0) / flGap0;
		const float flClosing = std::max(pLocal->m_vecVelocity().Dot(vDir0), 0.f)
			+ std::max(-vVel.Dot(vDir0), 0.f);
		if (flGap0 > flRange + 24.f + flClosing * iTicks * flDT)
			return false;
	}

	const int iSequence = I::ClientState ? I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1 : 0;
	MoveStorage tS = {};
	if (!iSequence || (!GetMeleePlanningState(pLocal, iSequence, tS)
		&& !F::MoveSim.Initialize(pLocal, tS, false, false, false)) || tS.m_bFailed)
		return MeleeContactIn(pLocal, pWeapon, pTarget, iTicks, pContact);

	struct EngineGuard_t
	{
		CTFPlayer* p;
		bool bOn;
		~EngineGuard_t() { if (bOn) MeleeEngineEnd(p); }
	};
	EngineGuard_t tGuard{ pLocal, MeleeEngineBegin(pLocal, iSequence) };
	if (!tGuard.bOn)
		return MeleeContactIn(pLocal, pWeapon, pTarget, iTicks, pContact);

	// Anchor to seed-end state (server truth from snapshot replay): planning
	// captures carry phantom charge velocity (contacts of 7-10 ticks at
	// 290hu gaps = ~1600hu/s closure fiction), which starves the primer
	// (earliest gate) and yield (contact>=lead) - windows open at phantom
	// contacts and release unstamped. Last tick's seed end is 1 tick stale,
	// well within forecast tolerance. Perfect-seek stepping below unchanged.
	{
		Vec3 vAnchOrg{}, vAnchVel{};
		if (F::AimbotMelee.GetForecastStart(vAnchOrg, vAnchVel, 2, iSequence))
		{
			tS.m_MoveData.m_vecAbsOrigin = vAnchOrg;
			tS.m_MoveData.m_vecVelocity = vAnchVel;
			tS.m_MoveData.m_flMaxSpeed = tS.m_MoveData.m_flClientMaxSpeed = pLocal->CalculateMaxSpeed();
			tS.m_bCharging = pLocal->InCond(TF_COND_SHIELD_CHARGE);
		}
	}

	const Vec3 vEyeOff = pLocal->m_vecViewOffset();
	int iContact = -1;
	for (int k = 0; k <= iTicks; ++k)
	{
		const Vec3 vEyeK = tS.m_MoveData.m_vecAbsOrigin + vEyeOff;
		const Vec3 vOriginK = vOrigin + vVel * (k * flDT);
		const Vec3 vClosestK = vEyeK.Clamp(vOriginK + vMins, vOriginK + vMaxs);
		pPlayer->m_vecOrigin() = vOriginK;
		pPlayer->SetAbsOrigin(vOriginK);
		if (MeleeGameSwingTrace(pWeapon, pLocal, pPlayer, vEyeK,
			Math::CalcAngle(vEyeK, vClosestK), flRange, false))
		{
			iContact = k;
			break;
		}
		if (k == iTicks)
			break;
		Vec3 vTo = vClosestK - vEyeK;
		vTo.z = 0.f;
		const bool bMove = vTo.Length2D() >= 1.f;
		const float flYaw = bMove ? Math::Rad2Deg(atan2f(vTo.y, vTo.x)) : tS.m_flViewYaw;
		tS.m_flViewYaw = flYaw;
		tS.m_MoveData.m_vecViewAngles = { 0.f, flYaw, 0.f };
		tS.m_MoveData.m_flForwardMove = bMove ? 450.f : 0.f;
		tS.m_MoveData.m_flSideMove = 0.f;
		tS.m_MoveData.m_flUpMove = 0.f;
		if (!MeleeEngineStep(pLocal, tS, iSequence, k, false))
			break;
	}
	pPlayer->m_vecOrigin() = vOrigin;
	pPlayer->SetAbsOrigin(vOrigin);
	if (pContact)
		*pContact = iContact;
	return iContact >= 0;
}

// Distance from the shooter's eye to the CLOSEST POINT of the target's AABB - the same
// clamp CanHit and the aim use. This is the distance that matters for "was the swing in
// reach at the damage tick"; eye-to-origin (the DECIDE `dist`) is a different number.
static float MeleeClosestGap(CTFPlayer* pLocal, CBaseEntity* pTarget)
{
	if (!pLocal || !pTarget)
		return -1.f;
	const Vec3 vEye = pLocal->GetShootPos();
	const Vec3 vClosest = vEye.Clamp(pTarget->m_vecOrigin() + pTarget->m_vecMins(),
		pTarget->m_vecOrigin() + pTarget->m_vecMaxs());
	return vEye.DistTo(vClosest);
}

void CAimbotMelee::Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	// Effective melee toggles, once a second, so what the CODE reads can be compared
	// with what the menu shows without needing a fight to happen first.
	// Effective melee toggles, once a second, ALWAYS. This used to be gated on a
	// capture session, which only arms on a swing, so "the menu says off but it
	// acts on" could not be checked without reproducing the bug first. This is the
	// only reliable answer to "what does the code read", because binds and the
	// loaded config can disagree with what the checkbox shows.
	if (I::GlobalVars)
	{
		static int s_iLastTick = -1000;
		if (I::GlobalVars->tickcount - s_iLastTick >= 66)
		{
			s_iLastTick = I::GlobalVars->tickcount;
			g_CombatTelemetry.LogEvent("MELEE_TOGGLES", std::format(
				"{{\"auto\":{},\"chargeReach\":{},\"chargeBot\":{},\"trick\":{},\"trickAssist\":{},\"dt\":{},\"warp\":{},\"fakeLagBuf\":{},\"revCaus\":{},\"swingPred\":{},\"autoShoot\":{},\"aimType\":{},\"fakelag\":{},\"wid\":{},\"sim\":{},\"resolve\":{},\"smack\":{:.3f},\"range\":{:.1f}}}",
				Vars::Aimbot::Melee::AutoWarp.Value ? 1 : 0,
				Vars::Aimbot::Melee::ChargeReach.Value ? 1 : 0,
				Vars::Aimbot::Melee::ChargeBot.Value ? 1 : 0,
				Vars::Aimbot::Melee::AutoTrickstab.Value ? 1 : 0,
				Vars::Aimbot::Melee::TrickstabAssist.Value ? 1 : 0,
				Vars::Doubletap::Doubletap.Value ? 1 : 0,
				Vars::Doubletap::Warp.Value ? 1 : 0,
				Vars::Fakelag::FakeLagBuffer.Value ? 1 : 0,
				Vars::Aimbot::Melee::ReverseCausality.Value ? 1 : 0,
				Vars::Aimbot::Melee::SwingPrediction.Value ? 1 : 0,
				Vars::Aimbot::General::AutoShoot.Value ? 1 : 0,
				Vars::Aimbot::General::AimType.Value,
				Vars::Fakelag::Fakelag.Value,
				pWeapon ? pWeapon->GetWeaponID() : 0,
				m_iSimulatedTicks, m_iSwingTicks,
				pWeapon ? pWeapon->m_flSmackTime() : -1.f, m_flRange));
		}
	}
	m_iWarpPlanSequence = 0;
	m_bFiringSolution = false;
	// Diagnostic: after a charge press, watch the networked charge meter for 40 command ticks
	// to see whether the SERVER actually starts the charge (meter drains below 100).
	static int s_iMeterWatch = 0;
	if (s_iMeterWatch > 0 && pLocal)
	{
		const Vec3 vO = pLocal->m_vecOrigin();
		g_CombatTelemetry.LogEvent("CHARGE_METER_WATCH", std::format(
			"{{\"meter\":{:.1f},\"charging\":{},\"watch\":{},\"warp\":{},\"pos\":[{:.1f},{:.1f},{:.1f}]}}",
			pLocal->m_flChargeMeter(), pLocal->InCond(TF_COND_SHIELD_CHARGE) ? 1 : 0,
			s_iMeterWatch, m_bWarpCommitting ? 1 : 0, vO.x, vO.y, vO.z));
		--s_iMeterWatch;
	}
	if (pWeapon && pWeapon->GetWeaponID() == TF_WEAPON_KNIFE && F::AutoTrickstab.IsCommitting()
		&& Vars::Aimbot::General::AutoShoot.Value
		&& !TrickstabAutoAttackAllowed(true, F::AutoTrickstab.GetCommitLeft()))
	{
		// AutoShoot owns IN_ATTACK for a committed trickstab. A held attack
		// would make SDK::IsAttacking true early and swing before the plan's
		// validated command, so it is dropped until the last command. The
		// real input is rebuilt from scratch on every CreateMove, so nothing
		// leaks past a cancelled commit. When AutoShoot is off the user keeps
		// their own timing and this block does not run.
		const bool bHeldAttack = (pCmd->buttons & IN_ATTACK) != 0;
		pCmd->buttons &= ~IN_ATTACK;
		G::Attacking = 0;
		if (bHeldAttack && g_CombatTelemetry.IsCapturing())
			g_CombatTelemetry.LogEvent("TRICKSTAB_ATTACK_HELD", std::format(
				"{{\"seq\":{},\"cmd\":{},\"left\":{}}}",
				I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
				pCmd->command_number, F::AutoTrickstab.GetCommitLeft()));
	}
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
			const Vec3 vEyeNow = pLocal->GetShootPos();
			const Vec3 vFoeOrg = pFoe->GetAbsOrigin();
			const float flDist = vEyeNow.DistTo(MeleeAimPoint(vEyeNow, vFoeOrg + pFoe->m_vecMins(), vFoeOrg + pFoe->m_vecMaxs()));
			const float flLeadT = std::clamp(flDist / 750.f, 0.f, 0.5f);
			const Vec3 vLeadOrg = vFoeOrg + pFoe->As<CTFPlayer>()->m_vecVelocity() * flLeadT;
			const Vec3 vAimAt = MeleeAimPoint(vEyeNow, vLeadOrg + pFoe->m_vecMins(), vLeadOrg + pFoe->m_vecMaxs());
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
				g_CombatTelemetry.LogEvent("CHARGEREACH_CANCEL", std::format(
					"{{\"seq\":{},\"cmd\":{},\"reason\":\"{}\",\"target\":{},\"meter\":{:.1f},\"warp\":{}}}",
					I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
					pCmd->command_number, pLocal->InCond(TF_COND_SHIELD_CHARGE) ? "already_charging" : "meter",
					m_iChargeTarget, pLocal->m_flChargeMeter(), m_bWarpCommitting ? 1 : 0));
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
							const Vec3 vEyeNow = pLocal->GetShootPos();
							const Vec3 vFoeOrg = pFoe->GetAbsOrigin();
							const float flRem = std::max(pWeapon->m_flSmackTime() - I::GlobalVars->curtime, 0.f);
							const float flLeadT = std::clamp(vEyeNow.DistTo(MeleeAimPoint(vEyeNow, vFoeOrg + pFoe->m_vecMins(), vFoeOrg + pFoe->m_vecMaxs())) / 750.f, 0.f, std::max(flRem, TICK_INTERVAL));
							const Vec3 vLeadOrg = vFoeOrg + pFoe->m_vecVelocity() * flLeadT;
							m_vChargeAim = Math::CalcAngle(vEyeNow, MeleeAimPoint(vEyeNow, vLeadOrg + pFoe->m_vecMins(), vLeadOrg + pFoe->m_vecMaxs()));
						}
					}
				}
				if (m_flLastSmackTime != pWeapon->m_flSmackTime())
					m_iChargeTicks = 0;
				m_iChargeTicks++;
				const int iTicksToSmack = MeleeTiming::RemainingTicks(pWeapon);
				const int iSmackFull = GetSwingTime(pWeapon, false);
				const bool bEarly = Vars::Aimbot::Melee::ChargeTiming.Value == Vars::Aimbot::Melee::ChargeTimingEnum::Early;
				const float flCurTime = I::GlobalVars->curtime;
				// Tick-count locked, NOT wall time: warp runs many command ticks while time is
				// frozen, normal play runs one. Count command ticks since the swing started.
				// Early needs >=2 ticks after the swing so the IN_ATTACK2 press lands outside the
				// post-swing cancel window as a fresh semi-auto edge; the Aim state fires it one
				// command tick later (Tracking -> Aim -> fire), exactly the proven charge-reach path.
				const int iPressAt = bEarly ? 2 : std::max(iSmackFull - 2, 1);
				const bool bSmackJumped = m_flLastSmackTime == pWeapon->m_flSmackTime() && m_iLastSmackTicks - iTicksToSmack > 1;
				m_flLastSmackTime = pWeapon->m_flSmackTime();
				m_iLastSmackTicks = iTicksToSmack;
				const bool bCompressed = bSmackJumped || (iTicksToSmack <= 3 && (F::Ticks.m_bWarp || F::Ticks.m_bDoubletap));
				const int iMinTicks = bEarly ? 2 : 1;
				const bool bTriggerCharge = (m_iChargeTicks >= iPressAt || bCompressed) && m_iChargeTicks >= iMinTicks;
				if (bTriggerCharge)
				{
					bool bBaseAlreadyHits = false;
					if (!m_bWarpCommitting && m_iChargeTarget > 0)
					{
						if (auto pE = I::ClientEntityList->GetClientEntity(m_iChargeTarget); pE && !pE->IsDormant())
						{
							if (auto pFoe = pE->As<CTFPlayer>(); pFoe && pFoe->IsAlive())
							{
								float flBaseR = SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon);
								float flHullR = SDK::AttribHookValue(18, "melee_bounds_multiplier", pWeapon);
								if (pLocal->m_flModelScale() > 1.f) { flBaseR *= pLocal->m_flModelScale(); flHullR *= pLocal->m_flModelScale(); }
								const TickRecord* pBaseRec = F::Backtrack.GetFirstValidRecord(pFoe);
								bBaseAlreadyHits = WarpHitAt(pLocal->GetShootPos(), pFoe,
									pBaseRec ? pBaseRec->m_vOrigin : pFoe->m_vecOrigin(),
									pBaseRec ? pBaseRec->m_vMins : pFoe->m_vecMins(),
									pBaseRec ? pBaseRec->m_vMaxs : pFoe->m_vecMaxs(),
									flBaseR, { -flHullR, -flHullR, -flHullR }, { flHullR, flHullR, flHullR }, pLocal);
							}
						}
					}

					if (!bBaseAlreadyHits)
					{
						if (m_bWarpCommitting && m_bWarpUsesCharge)
							m_vChargeAim.y = m_flWarpLaunchYaw;
						m_flChargeLockYaw = m_vChargeAim.y;
						m_bChargeLockActive = true;
						// Fire IN_ATTACK2 on the NEXT command tick (Aim state), never this one: the
						// press must land after the swing as a fresh semi-auto edge, outside the
						// post-swing cancel window. Tracking -> Aim -> fire is the proven sequence.
						m_eChargeState = ChargeState::Aim;
					}
					else
					{
						m_iChargeTarget = -1;
						m_eChargeState = ChargeState::Idle;
					}
					bool bHasShield = false;
					{
						auto& vWear = pLocal->m_hMyWearables();
						for (int i = 0; i < vWear.Count(); ++i)
							if (auto pW = vWear[i].Get(); pW && pW->GetClassID() == ETFClassID::CTFWearableDemoShield)
								bHasShield = true;
					}
					g_CombatTelemetry.LogEvent("CHARGEREACH_TRIGGER", std::format(
						"{{\"seq\":{},\"cmd\":{},\"early\":{},\"skipBase\":{},\"ct\":{:.4f},\"smack\":{:.4f},\"cTicks\":{},\"yaw\":{:.2f},\"plannedYaw\":{:.2f},\"warp\":{},\"meter\":{:.1f},\"atk2\":{},\"charging\":{},\"shield\":{},\"toAim\":{}}}",
						I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1, pCmd->command_number,
						bEarly ? 1 : 0, bBaseAlreadyHits ? 1 : 0, flCurTime, pWeapon->m_flSmackTime(),
						m_iChargeTicks, m_vChargeAim.y, m_bWarpUsesCharge ? m_flWarpLaunchYaw : m_vChargeAim.y,
						F::Ticks.m_bWarp ? 1 : 0, pLocal->m_flChargeMeter(),
						(pCmd->buttons & IN_ATTACK2) ? 1 : 0, pLocal->InCond(TF_COND_SHIELD_CHARGE) ? 1 : 0,
						bHasShield ? 1 : 0, (!bBaseAlreadyHits) ? 1 : 0
					));
				}
				else if (m_iChargeTicks > 25)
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
			else if (m_bWarpCommitting && m_bWarpUsesCharge)
			{
				// The committed warp plants the charge press deterministically at its plan step;
				// don't fire a second, desynced IN_ATTACK2 edge here.
				m_eChargeState = ChargeState::Idle;
			}
			else
			{
				// The charge press: a single fresh IN_ATTACK2 edge one command tick after the
				// trigger, after the swing. ChargeMove then forces 750 hu/s along the view yaw.
				SDK::FixMovement(pCmd, m_vChargeAim);
				pCmd->viewangles.x = m_vChargeAim.x;
				pCmd->viewangles.y = m_vChargeAim.y;
				pCmd->buttons |= IN_ATTACK2;
				m_bChargeFired = true;
				m_iWarpChargeFiredStep = m_iWarpStep + 1; // command step the press lands on
				m_flChargeLockYaw = m_vChargeAim.y;
				m_bChargeLockActive = true;
				G::PSilentAngles = true;
				if (!F::Ticks.m_bDoubletap && !F::Ticks.m_bWarp)
					G::SendPacket = true;
				if (F::Ticks.m_bDoubletap && F::Ticks.GetTicks(pWeapon) > 0)
				{
					const int iTicksToSmack = MeleeTiming::RemainingTicks(pWeapon);
					F::Ticks.m_bDoubletap = true;
					F::Ticks.m_iShiftedGoal = std::min(F::Ticks.m_iShiftedGoal, std::max(F::Ticks.m_iShiftedTicks - std::max(iTicksToSmack, 1), 0));
				}
				int iSticky = 0, iWpns = 0, iActiveID = pWeapon->GetWeaponID();
				{
					auto& vW = pLocal->m_hMyWeapons();
					for (int i = 0; i < MAX_WEAPONS; ++i)
						if (auto pW = vW[i].Get(); pW && !pW->IsDormant())
						{
							++iWpns;
							if (pW->GetWeaponID() == TF_WEAPON_PIPEBOMBLAUNCHER)
								++iSticky;
						}
				}
				g_CombatTelemetry.LogEvent("CHARGEREACH_FIRE", std::format(
					"{{\"seq\":{},\"cmd\":{},\"step\":{},\"yaw\":{:.2f},\"warp\":{},\"charging\":{},\"meter\":{:.1f},\"sticky\":{},\"wpns\":{},\"active\":{}}}",
					I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1, pCmd->command_number,
					m_iWarpStep, m_vChargeAim.y, m_bWarpCommitting ? 1 : 0,
					pLocal->InCond(TF_COND_SHIELD_CHARGE) ? 1 : 0, pLocal->m_flChargeMeter(),
					iSticky, iWpns, iActiveID
				));
				s_iMeterWatch = 40;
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

	// All melee swings are single deliberate presses, never holds: a held bit
	// turns one press decision into 50+ held ticks (smack window plus
	// re-press), which is exactly unowned air swinging. With AutoShoot the
	// bot owns the trigger, so there is nothing to hold for; manual holders
	// keep vanilla behavior when it is off. Charging keeps its hold: the
	// charge sequence is not a swing.
	// All melee swings are single deliberate presses, never holds: a held bit
	// turns one press decision into 50+ held ticks, which is unowned air
	// swinging. The game ignores held input during cooldown anyway, so holding
	// buys nothing - each swing is re-decided from scratch when the weapon is
	// ready again. With AutoShoot the bot owns the trigger; manual holders
	// keep vanilla behavior when it is off. Charging keeps its hold: the
	// charge sequence is not a swing.
	if (F::AimbotGlobal.ShouldHoldAttack(pWeapon)
		&& (!Vars::Aimbot::General::AutoShoot.Value || IsChargeBusy()))
		pCmd->buttons |= IN_ATTACK;
	if (!Vars::Aimbot::General::AimType.Value
		|| !F::AimbotGlobal.ShouldAim() && pWeapon->m_flSmackTime() < 0.f)
		return;

	m_mRecordMap.clear(); m_mPaths.clear();
	m_bHoldWanted = false;
	m_iDoubletapTicks = F::Ticks.GetTicks(pWeapon);

	if (RunSapper(pLocal, pWeapon, pCmd))
		return;

	std::vector<Target_t> vTargets;
	{ PERF_SCOPE("Melee.ManageTargets"); vTargets = F::AimbotGlobal.ManageTargets(GetTargets, pLocal, pWeapon, Vars::Aimbot::General::TargetSelectionMelee.Value); }
	if (F::AutoTrickstab.IsCommitting())
	{
		if (m_eChargeState == ChargeState::Tracking)
			g_CombatTelemetry.LogEvent("CHARGEREACH_CANCEL", std::format(
				"{{\"seq\":{},\"cmd\":{},\"reason\":\"{}\",\"target\":{},\"smack\":{:.6f},\"step\":{},\"warp\":{}}}",
				I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
				pCmd->command_number, pWeapon->m_flSmackTime() <= 0.f ? "no_pending_swing" : "disabled_or_class",
				m_iChargeTarget, pWeapon->m_flSmackTime(), m_iWarpStep, m_bWarpCommitting ? 1 : 0));
		const int iTarget = F::AutoTrickstab.GetCommitTarget();
		std::erase_if(vTargets, [iTarget](const Target_t& tTarget)
		{
			return !tTarget.m_pEntity || tTarget.m_pEntity->entindex() != iTarget;
		});
		// The planner already selected and validated this enemy. It may be
		// outside the ordinary camera FOV while the committed path turns.
		if (vTargets.empty() && iTarget > 0)
		{
			if (auto pEntity = I::ClientEntityList->GetClientEntity(iTarget); pEntity && !pEntity->IsDormant())
			{
				if (auto pTarget = pEntity->As<CTFPlayer>(); pTarget && pTarget->IsAlive()
					&& pTarget->m_iTeamNum() != pLocal->m_iTeamNum())
				{
					const Vec3 vCenter = pTarget->GetCenter();
					const Vec3 vEye = pLocal->GetShootPos();
					vTargets.emplace_back(pTarget, TargetEnum::Player, vCenter,
						Math::CalcAngle(vEye, vCenter), 0.f, vEye.DistToSqr(vCenter), 0);
				}
			}
		}
	}

	if (m_bWarpCommitting && RunAutoWarp(pLocal, pWeapon, pCmd, vTargets))
		return;

	if (vTargets.empty())
	{
		// A pressable tick with no target looks identical, from outside, to "the feature
		// is off" - which is why the melee aimbot could be called dead while it was
		// merely filtering. Log it with the nearest enemy's distance and yaw offset, so
		// a filtered-out target (FOV, ignore, reach) is distinguishable from no enemy.
		if (G::CanPrimaryAttack && pWeapon->m_flSmackTime() < 0.f)
		{
			int iNear = 0; float flNear = -1.f, flNearYaw = 0.f;
			for (auto pE : H::Entities.GetGroup(EntityEnum::PlayerEnemy))
			{
				if (!pE || pE->IsDormant())
					continue;
				auto pFoe = pE->As<CTFPlayer>();
				if (!pFoe || !pFoe->IsAlive())
					continue;
				const float flD = pLocal->m_vecOrigin().DistTo(pFoe->m_vecOrigin());
				if (iNear && flD >= flNear)
					continue;
				iNear = pFoe->entindex();
				flNear = flD;
				flNearYaw = std::remainder(Math::CalcAngle(pLocal->GetShootPos(), pFoe->GetShootPos()).y
					- I::EngineClient->GetViewAngles().y, 360.f);
			}
			// Idle DECIDE at 1 Hz: per-tick rows flooded the telemetry trim
				// window (~25 s) and pushed real combat-outcome rows out.
				if (I::GlobalVars->tickcount % 66 == 0)
					g_CombatTelemetry.LogEvent("MELEE_DECIDE", std::format(
					"{{\"cmd\":{},\"tick\":{},\"targets\":0,\"sim\":-1,\"resolve\":-1,\"range\":{:.1f},\"hit\":0,\"ent\":0,\"pred\":0,\"press\":0,\"fov\":{:.1f},\"near\":{},\"nearDist\":{:.1f},\"nearYaw\":{:.1f},\"smack\":{:.2f}}}",
				pCmd->command_number, I::GlobalVars->tickcount, m_flRange,
				Vars::Aimbot::General::AimFOV.Value, iNear, flNear, flNearYaw, pWeapon->m_flSmackTime()));
		}
		return;
	}

	// ── Reverse causality primer ────────────────────────────────────────────────
	// Open the window on exactly the tick whose windup ends when the swing trace first
	// connects - not when the target is merely near, and not permanently. The ring
	// then runs (commands held, server never sees them) until the standard aimbot
	// swing check connects, and the press is written back into the held set so the
	// smack finalizes on the newest command.
	if (!F::Ticks.m_bDoubletap && !F::Ticks.m_bWarp && Vars::Aimbot::General::AutoShoot.Value
		&& MeleeTiming::SwingBufferAllowed() && !F::PacketBuffer.MeleeHoldActive())
	{
		const int iLead = MeleeTiming::ResolveCommands(pWeapon);
		// Hold no longer than the server's budget allows, never shorter than the windup.
		// The live band is then held >= iLead .. iDepth, so a forecast error of a few ticks
		// still leaves a full window to stamp from.
		const int iDepth = std::max(PacketTiming::MaxHeld() - 1, iLead);
		if (MeleeTiming::MeleeHoldAlways)
		{
			// Permanent window: the rolling swing roll (started in PrePrediction)
			// is the transport - each tick choked individually for the selected
			// duration, the stamp slot always present. The batch hold is only a
			// fallback for ticks where the roll could not start; never both.
			if (!F::PacketBuffer.IsRollingActive())
				F::PacketBuffer.PrimeMeleeHold(iDepth);
		}
		else
		{
			for (auto& tTarget : vTargets)
			{
				if (tTarget.m_iTargetType != TargetEnum::Player)
					continue;
				// Optimistic 1-D primer (user model): no 3-D movement sim - open
				// when the earliest possible contact (flat-out bound) is inside
				// [lead, depth]: fill completes by the press slot (contact-lead)
				// and the stamp tick (held>=lead) lands with live gap inside
				// stamp range of the interp-old record. Opening earlier wastes
				// the window (expires before eye reaches record range).
				const int iEarliest = MeleeEarliestContact(pLocal, pWeapon, tTarget.m_pEntity, iDepth);
				if (iEarliest >= 0 && iEarliest <= iDepth)
					m_bHoldWanted = true; // clean the stream for the primer
				if (iEarliest < iLead || iEarliest > iDepth)
					continue;
				const int iContact = iEarliest;
				// Any predicted contact inside the horizon arms the ring - including
				// contact 0 (target acquired already in reach). If the fill cannot
				// complete before the forecast hit, the stamp is refused that tick
				// and the ordinary press below is the fallback (DT if enabled,
				// otherwise swing prediction) - the window never delays a swing
				// into a hug.
				if (F::PacketBuffer.PrimeMeleeHold(iDepth))
					g_CombatTelemetry.LogEvent("MELEE_HOLD_PRIME", std::format(
						"{{\"ent\":{},\"lead\":{},\"depth\":{},\"gap\":{:.1f},\"contact\":{}}}",
						tTarget.m_pEntity->entindex(), iLead, iDepth,
						pLocal->GetShootPos().DistTo(tTarget.m_pEntity->m_vecOrigin()), iContact));
				else
				{
					static int s_iPrimeRejectTick3 = -1000;
					if (I::GlobalVars->tickcount - s_iPrimeRejectTick3 >= 8)
					{
						s_iPrimeRejectTick3 = I::GlobalVars->tickcount;
						g_CombatTelemetry.LogEvent("MELEE_PRIMER_REJECT", std::format(
							"{{\"why\":\"prime\",\"tick\":{},\"contact\":{},\"choked\":{},\"smack\":{:.3f},\"nextPri\":{:.3f},\"canPri\":{}}}",
							I::GlobalVars->tickcount, iContact,
							I::ClientState ? I::ClientState->chokedcommands : -1,
							pWeapon->m_flSmackTime(), pWeapon->m_flNextPrimaryAttack(),
							G::CanPrimaryAttack ? 1 : 0));
					}
				}
				break;
			}
		}
	}

	int iSwingOffset = 0;
	bool bCanBuffer = false;
	bool bStampWindowRan = false;
	// RC tier: gate on an actual DT/warp SEQUENCE owning the stream, not on
	// banked potential (m_iDoubletapTicks) - a charging bank must not disable
	// the stamp, since AutoWarp/DT are handled by their own earlier tiers.
	if (!F::Ticks.m_bDoubletap && !F::Ticks.m_bWarp && Vars::Aimbot::General::AutoShoot.Value
		&& (bCanBuffer = F::PacketBuffer.CanMeleeBufferSwing(pLocal, pWeapon, iSwingOffset)))
	{
		bStampWindowRan = true;
		m_mRecordMap.clear(); m_mPaths.clear();
		m_vEyePos = pLocal->GetShootPos();
		m_flRange = pWeapon->GetSwingRange();
		// Same server rule in history: the backdated press initiates the swing
		// there and cancels any charge active in the held commands.
		if (pLocal->m_iClass() == TF_CLASS_DEMOMAN && pLocal->InCond(TF_COND_SHIELD_CHARGE) && SwingCancelsShieldCharge(pLocal))
			m_flRange = SDK::AttribHookValue(0, "is_a_sword", pWeapon) ? 72.f : 48.f;
		m_iSimulatedTicks = m_iSwingTicks = 0;

		for (auto& tTarget : vTargets)
		{
			if (CanHit(tTarget, pLocal, pWeapon, true) != 1) // stamp context: tick_count planted to record - server-exact, full range
				continue;
			// Reverse causality only commits to a record the SERVER has. A forecast can be
			// proven client-side and still be refused server-side, which is exactly how a
			// buffered swing turns into a whiff. No real record, no hold.
			if (!tTarget.m_bBacktrack || !tTarget.m_pRecord)
				continue;
			// Server lagcomp window (~200ms): a record older than the window
			// gets clamped server-side to a different pose than the traced
			// one - the stamp would whiff on a pose never verified.
			if (TIME_TO_TICKS(I::GlobalVars->curtime - tTarget.m_pRecord->m_flSimTime) - TIME_TO_TICKS(F::Backtrack.GetFakeInterp()) > 12)
				continue;
			// Guard bound: drain-on-stamp sends press+resolving in one datagram this
			// tick, so server age at the resolving cmd = recAge - K (+latency) -
			// a few ticks, always inside the 200ms window. No depth term: nothing
			// ages out alone after the stamp.

			if (Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::LegitForBots
				&& !F::BotUtils.IsLegitAimReady(tTarget.m_pEntity->entindex()))
				continue;

			// The command's own view before any aim code touches it: the hold needs it to
			// re-express the same world-space wish after it writes the proven aim.
			const Vec3 vCmdAngles = pCmd->viewangles;
			pCmd->buttons &= ~IN_ATTACK;
			if (tTarget.m_bBacktrack && tTarget.m_pRecord)
				PlantAttackTick(pCmd, tTarget.m_pRecord->m_flSimTime);

			Aim(pCmd, tTarget.m_vAngleTo);
			if (Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::Silent
				|| Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::Locking)
			{
				// No FixMovement: the swing owns the button and the angle, never
				// the player's strafe. Movement belongs to the player plus any
				// replay that explicitly owns it.
				pCmd->viewangles = tTarget.m_vAngleTo;
				G::PSilentAngles = true;
			}

			G::AimTarget = { tTarget.m_pEntity->entindex(), I::GlobalVars->tickcount, 0 };
			G::AimPoint = { tTarget.m_vPos, I::GlobalVars->tickcount };
			DrawVisuals(pLocal, pWeapon, pCmd, tTarget, m_mPaths);
			// Reverse causality: the hit is proven first (CanHit, lag-comp resolved), then the
			// swing is written into the command the server never saw, so the warmup happens
			// inside the blind window and the smack resolves at the newest command - where
			// the aim IS the proven one. The aim is therefore NOT retroactive: melee resolves
			// at smack time, so the current aim is the one that matters. Only the button is
			// written into history.
			const int iInjectCmd = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1 - iSwingOffset;
			const int iStampSmackTicks = MeleeTiming::ResolveCommands(pWeapon);
			// Exact tick the smack processes: the stored command's own tick_count (not the
			// command number) plus the resolve count. That is the tick the server's curtime
			// passes m_flSmackTime on.
			int iStampSmackTick = 0;
			const auto* pStored = F::PacketBuffer.Get(iInjectCmd);
			if (pStored)
				iStampSmackTick = MeleeTiming::ResolveTick(pWeapon, pStored->iTickCount);
			// Buffered swing: the press lands in a command the server never saw. Arm the
		// capture here too, before the stamp is logged, so the whole roll is in-session
		// even if the swing never lands (that is the case worth diagnosing).
		g_CombatTelemetry.Trigger("MELEE_STAMP", std::format(
			"{{\"cmd\":{},\"now\":{},\"age\":{},\"ent\":{},\"sim\":{},\"resolve\":{},\"choke\":{}}}",
			iInjectCmd, I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
			iSwingOffset, tTarget.m_pEntity->entindex(), m_iSimulatedTicks, m_iSwingTicks,
			I::ClientState->chokedcommands));
		g_CombatTelemetry.LogEvent("REVERSE_CAUSALITY_STAMP", std::format(
				"{{\"cmd\":{},\"now\":{},\"age\":{},\"pressTick\":{},\"smackTick\":{},\"resolveCmd\":{},\"smackTicks\":{},\"ent\":{},\"yaw\":{:.2f},\"gap\":{:.1f}}}",
				iInjectCmd, I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
				iSwingOffset, pStored ? pStored->iTickCount : 0, iStampSmackTick,
				iInjectCmd + iStampSmackTicks, iStampSmackTicks,
				tTarget.m_pEntity->entindex(), tTarget.m_vAngleTo.y,
				MeleeClosestGap(pLocal, tTarget.m_pEntity)));
			// Lag comp MUST snap to an integer tick here, never a float time: the
			// server consumes cmd->tick_count as a tick and rejects anything not
			// tick-quantized to its lagcomp window (player_lagcompensation.cpp).
			// Record simtimes are floats - always convert via TIME_TO_TICKS first.
			// Plant at the VALIDATED pose (record + K, the extrapolation CanHit
			// traced): server targettick = plant - lerpTicks = pose tick.
			const int iStampTick = tTarget.m_pRecord
				? TIME_TO_TICKS(tTarget.m_pRecord->m_flSimTime) + m_iExactK + TIME_TO_TICKS(F::Backtrack.GetFakeInterp())
				: 0;
			// Melee crit is rolled on the PRESS command. CritHack runs its own swing
			// initiation (bucket, request, safe seed search) on that command inside
			// the stamp patch in PacketBuffer - no seed is chosen here.
			F::PacketBuffer.RequestMeleeSwing(iInjectCmd, tTarget.m_vAngleTo, iStampTick, vCmdAngles);
			G::SendPacket = true;
			return;
		}
	}

	// Economy order (user): RC stamp first (free - saves ~13 bank ticks vs
	// warp/DT windup spend, AutoWarp+ChargeReach alike); AutoWarp plans next
	// and a verified commit owns the tick outright (bypassing swing prediction). It plans first among BANK-SPENDING tiers, every tick, and a
	// verified commit owns the tick outright (bypassing RC and swing prediction).
	// Only when no plan validates - bank too small to shift the rest, target out of
	// every plan's reach - do the consumers below get the tick: RC's primer/stamp
	// when armed, otherwise swing prediction for the first ticks until banked
	// ticks can shift the remainder. Planning used to run after the ordinary loop,
	// where swing prediction's press always starved it.
	if (RunAutoWarp(pLocal, pWeapon, pCmd, vTargets))
		return;

	UpdateInfo(pLocal, pWeapon, pCmd, vTargets);
	bool bHitAny = false;
	bool bPressedSwing = false;
	// Decision record, consumed by the MELEE_DECIDE line below.
	int iHitResult = 0, iHitEnt = 0, iHitPredicted = 0;
	for (auto& tTarget : vTargets)
	{
		const auto iResult = CanHit(tTarget, pLocal, pWeapon);
		if (F::AutoTrickstab.IsCommitting() && g_CombatTelemetry.IsCapturing())
		{
			const Vec3 vTargetPos = tTarget.m_pEntity->m_vecOrigin();
			g_CombatTelemetry.LogEvent("TRICKSTAB_ATTACK_CHECK", std::format(
				"{{\"seq\":{},\"cmd\":{},\"ent\":{},\"left\":{},\"result\":{},\"autoAllowed\":{},\"eye\":[{:.2f},{:.2f},{:.2f}],\"target\":[{:.2f},{:.2f},{:.2f}],\"targetYaw\":{:.2f}}}",
				I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
				pCmd->command_number, tTarget.m_pEntity->entindex(), F::AutoTrickstab.GetCommitLeft(),
				iResult, TrickstabAutoAttackAllowed(true, F::AutoTrickstab.GetCommitLeft()) ? 1 : 0,
				m_vEyePos.x, m_vEyePos.y, m_vEyePos.z, vTargetPos.x, vTargetPos.y, vTargetPos.z,
				H::Entities.GetEyeAngles(tTarget.m_pEntity->entindex()).y));
		}
		if (!iResult) continue;
		bHitAny = true;
		iHitResult = iResult;
		iHitEnt = tTarget.m_pEntity->entindex();
		iHitPredicted = tTarget.m_pRecord
			&& tTarget.m_pRecord->m_flSimTime > tTarget.m_pEntity->m_flSimulationTime() + 1e-4f;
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

		const bool bTrickstabAttackAllowed = TrickstabAutoAttackAllowed(
			F::AutoTrickstab.IsCommitting(), F::AutoTrickstab.GetCommitLeft())
			&& (!F::AutoTrickstab.IsCommitting()
				|| tTarget.m_pEntity->entindex() == F::AutoTrickstab.GetCommitTarget())
			// A commit the target is facing dies in AutoTrickstab::Run this
			// same tick. Suppress the press here too, evaluated live so it
			// holds no matter which feature runs first: a swing pressed onto
			// a dead commit only burns the smack at air.
			&& !(F::AutoTrickstab.IsCommitting() && F::AutoTrickstab.IsFacingAbort());
		// Outside a commit the knife only auto-swings a legal backstab. The
		// hull graze connects far beyond the real swing, and every press on
		// it is a reveal with zero payoff, so it never reaches the button.
		// Commits keep their claim-verified timing untouched.
		const bool bKnifeStabLegal = pWeapon->GetWeaponID() != TF_WEAPON_KNIFE
			|| F::AutoTrickstab.IsCommitting()
			|| (tTarget.m_pRecord && CanBackstab(tTarget.m_pEntity, pLocal, pWeapon, tTarget.m_vAngleTo, tTarget.m_pRecord));
		// Rijin's press rule (melee_aimbot.cpp:451): with auto-shoot and a
		// validated target, hold IN_ATTACK. The weapon fires on the tick it is
		// ready; we do not gate the press on our own cooldown bookkeeping.
		// Only the knife commit's own hold window may suppress, and only for
		// the knife - a pan/other melee must never be blocked by it.
		const bool bKnifeHold = pWeapon->GetWeaponID() == TF_WEAPON_KNIFE && F::AutoTrickstab.ShouldSuppressPress();
		// Press stability holds (ordinary swing path): if the foe is already
		// turning/stopping/surging (record vs live velocity/facing diverge),
		// every extrapolation behind CanHit is fiction — hold the press this
		// tick (clean: nothing spent) and retry next tick. NOTE: a dual-pose
		// TRACE requirement here regressed warp passes (bisect 2026-12-12:
		// 0/4 with traces, pass without) — delayed presses landed in worse
		// geometry than the presses they replaced. Stability holds only.
		if (pWeapon->GetWeaponID() != TF_WEAPON_KNIFE && tTarget.m_pEntity->IsPlayer())
		{
			auto pEntV = tTarget.m_pEntity->As<CTFPlayer>();
			// Velocity stability: MEASURED record velocity vs live velocity. (Not
			// tTarget.m_pRecord: for predicted presses that is a future SIM
			// record whose velocity is synthetic extrapolation — it always
			// agrees with live-at-sim-start and the check would be blind.)
			// A foe already turning/stopping/surging makes every extrapolation
			// fiction — hold the press (clean: nothing spent).
			const TickRecord* pMeasV = F::Backtrack.GetFirstValidRecord(pEntV);
			if (pMeasV)
			{
				const Vec3& vVr = pMeasV->m_vVelocity;
				const Vec3 vVl = pEntV->m_vecVelocity();
				const float flSpR = vVr.Length2D();
				const float flSpL = vVl.Length2D();
				if (flSpR > 1.f && flSpL > 1.f)
				{
					const float flDotV = (vVr.x * vVl.x + vVr.y * vVl.y) / (flSpR * flSpL);
					const float flRatioV = flSpL / flSpR;
					if (flDotV < 0.85f || flRatioV < 0.55f || flRatioV > 1.6f)
					{
						g_CombatTelemetry.LogEvent("SWINGPRED_VERIFY_ABORT", std::format(
							"ent:{} eye:[{:.1f},{:.1f},{:.1f}] unstable dot:{:.2f} ratio:{:.2f}",
							tTarget.m_pEntity->entindex(), m_vEyePos.x, m_vEyePos.y, m_vEyePos.z,
							flDotV, flRatioV));
						continue;
					}
					// Facing stability: a foe yawing through the window invalidates
					// both extrapolations even at constant velocity.
					const float flYawLive = H::Entities.GetEyeAngles(tTarget.m_pEntity->entindex()).y;
					if (std::abs(Math::DeltaAngle(flYawLive, pMeasV->m_vEyeAngles.y)) > 25.f)
					{
						g_CombatTelemetry.LogEvent("SWINGPRED_VERIFY_ABORT", std::format(
							"ent:{} eye:[{:.1f},{:.1f},{:.1f}] yawing rec:{:.1f} live:{:.1f}",
							tTarget.m_pEntity->entindex(), m_vEyePos.x, m_vEyePos.y, m_vEyePos.z,
							pMeasV->m_vEyeAngles.y, flYawLive));
						continue;
					}
				}
			}
		}

		// RC yield (user): while the hold is still filling and a stampable
		// real record exists with contact forecast inside the horizon, do
		// not spend the swing on the ordinary fallback - it releases the
		// window unstamped and whiffs at the horizon edge (telemetry:
		// MELEE_HOLD_STAMP never fired in engagement attempts while
		// pred presses at 200-300hu gaps spent first). Holding is clean
		// (no cooldown); the stamp fires once held >= lead.
		bool bRCYield = false;
		// (m_bBacktrack dropped: with honest contact forecasts the yield
		// must hold for pred-record targets too - the stamp tier re-checks
		// real records itself; yield only needs honest contact >= lead.)
		const int iLeadY = MeleeTiming::ResolveCommands(pWeapon);
		const bool bRollingY = F::PacketBuffer.IsMeleeBufferArmed();
		const int iDepthY = bRollingY ? F::PacketBuffer.RollingDepth()
			: std::max(PacketTiming::MaxHeld() - 1, iLeadY);
		// Batch: yield while filling (choked < depth). Rolling: the slot
		// (now - lead) always exists in steady state - yield while that slot was
		// attack-eligible when created, i.e. while a stamp can still be written.
		const bool bYieldWindow = bRollingY
			? (I::ClientState && F::PacketBuffer.MeleeHoldSlotEligible(
				I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1 - iLeadY))
			: (I::ClientState && I::ClientState->chokedcommands < iDepthY);
		if (MeleeTiming::SwingBufferAllowed() && (F::PacketBuffer.MeleeHoldActive() || bRollingY)
			&& tTarget.m_pRecord && I::ClientState
			&& bYieldWindow)
		{
			// Optimistic 1-D yield: hold the fallback while filling iff the
			// earliest possible contact lands inside the window (stamp slot
			// reachable before depth expiry).
			const int iEarliestY = MeleeEarliestContact(pLocal, pWeapon, tTarget.m_pEntity, iDepthY);
			if (iEarliestY >= 0 && iEarliestY <= iDepthY)
				bRCYield = true;
			else
			{
				static int s_iYieldRejectTick = -1000;
				if (I::GlobalVars && I::GlobalVars->tickcount - s_iYieldRejectTick >= 4)
				{
					s_iYieldRejectTick = I::GlobalVars->tickcount;
					g_CombatTelemetry.LogEvent("MELEE_YIELD_REJECT", std::format(
						"{{\"tick\":{},\"contact\":{},\"lead\":{},\"held\":{},\"gap\":{:.1f}}}",
						I::GlobalVars->tickcount, iEarliestY, iLeadY,
						I::ClientState->chokedcommands,
						pLocal->GetShootPos().DistTo(tTarget.m_pEntity->m_vecOrigin())));
				}
			}
		}

		// Closure bound: a real-record hit whose live gap cannot honestly
		// close within the resolve window at LIVE velocities depends on
		// stale-pose fiction - hold clean (telemetry: hitGap 291 / range 128
		// press whiffed exactly this way). Shifted presses exempt: the
		// server poses the foe at the record by construction.
		bool bClosureHold = false;
		if (!iHitPredicted && !m_bExactRewind && !F::Ticks.m_bDoubletap && !m_bWillArmDT && tTarget.m_pEntity->IsPlayer())
		{
			const Vec3 vEyeL = pLocal->GetShootPos();
			const Vec3 vOrgL = tTarget.m_pEntity->m_vecOrigin();
			const Vec3 vClosestL = vEyeL.Clamp(vOrgL + tTarget.m_pEntity->m_vecMins(), vOrgL + tTarget.m_pEntity->m_vecMaxs());
			const float flGapL = vEyeL.DistTo(vClosestL);
			if (flGapL > 1.f)
			{
				const Vec3 vDirL = (vClosestL - vEyeL) * (1.f / flGapL);
				const float flCloseL = std::max(pLocal->m_vecVelocity().Dot(vDirL), 0.f)
					+ std::max(-tTarget.m_pEntity->As<CTFPlayer>()->m_vecVelocity().Dot(vDirL), 0.f);
				if (flGapL > m_flRange + flCloseL * TICKS_TO_TIME(MeleeTiming::ResolveCommands(pWeapon)) + 24.f)
					bClosureHold = true;
			}
		}

		// Charge-bend bound (pred records while charging): forecast charge
		// travel assumes constant storage yaw; executed charge follows cmd
		// yaw per tick. Bend error ~ travel*sin(aim-vs-steering delta) must
		// fit the margin slack, else hold clean (ent14: pred press at
		// hitGap 205 whiffed on exactly this divergence).
		if (iHitPredicted && !bClosureHold && pLocal->InCond(TF_COND_SHIELD_CHARGE))
		{
			const float flGapNow = MeleeClosestGap(pLocal, tTarget.m_pEntity);
			const float flDeltaYaw = std::abs(Math::DeltaAngle(tTarget.m_vAngleTo.y, pCmd->viewangles.y));
			const float flTravel = std::max(flGapNow - m_flRange, 0.f);
			const float flBendErr = flTravel * sinf(Math::Deg2Rad(flDeltaYaw));
			if (flBendErr > m_flRange * 0.4f)
				bClosureHold = true;
		}

		// Freshness gate (pred presses): extrapolation is only as good as the
		// newest velocity estimate. Records older than ~6 ticks mean the bot
		// may already have turned/stopped unseen - hold clean.
		if (iHitPredicted && !bClosureHold)
		{
			if (auto pLatest = F::Backtrack.GetLatestRecord(tTarget.m_pEntity); pLatest && TIME_TO_TICKS(I::GlobalVars->curtime - pLatest->m_flSimTime) > 6)
				bClosureHold = true;
		}

		// Charge-distance gate (all presses while charging): forecast charges
		// along the live-eye locked yaw; execution locks the forecast-eye aim
		// yaw - parallax grows with travel (ent12 pred gap203 eyeErr50.5;
		// ent8 DT-planted gap199 eyeErr78.2 - both whiffed). While charging,
		// presses only inside range+60 where parallax is bounded; charge
		// continues and the press fires closer. Stamp/warp paths unaffected
		// (stamp resolves same-tick from live eye; warp replays plan verbatim).
		if (!bClosureHold && !m_bExactRewind && pLocal->InCond(TF_COND_SHIELD_CHARGE))
		{
			if (MeleeClosestGap(pLocal, tTarget.m_pEntity) > m_flRange + 60.f)
				bClosureHold = true;
		}

		// Tiered fallback: the RC stamp already had first refusal this tick
		// (its block returns on a successful stamp). If it did not fire -
		// window still filling, buffer gate refused (incl. the backdated
		// slot landing in cooldown, where initiating the swing back then
		// was physically impossible), or no stampable record - the
		// ordinary press runs THIS tick and cancels the window: DT-armed
		// instant hit when doubletap is enabled, otherwise the swing
		// prediction press, otherwise (prediction off) the regular
		// present-tick aimbot press. RC worst case is exactly that
		// fallback, never a suppressed swing.
		if (Vars::Aimbot::General::AutoShoot.Value && bTrickstabAttackAllowed && bKnifeStabLegal && !bKnifeHold
			&& pWeapon->m_flSmackTime() < 0.f && G::CanPrimaryAttack
			// Ready margin (measured ent5: margin 0.77 tick, client initiated,
			// server tickbase 1 tick behind rejected the swing - zero damage
			// with perfect geometry). Cooldown-boundary presses must clear by
			// a full tick; the press revalidates next tick.
			&& pWeapon->m_flNextPrimaryAttack() + TICK_INTERVAL <= I::GlobalVars->curtime
			&& !bRCYield && !bClosureHold
			&& (!F::PacketBuffer.MeleeHoldActive() || !bCanBuffer || bStampWindowRan
				|| !I::ClientState || I::ClientState->chokedcommands < MeleeTiming::ResolveCommands(pWeapon))
			&& (Vars::Aimbot::General::AimType.Value != Vars::Aimbot::General::AimTypeEnum::LegitForBots
				|| F::BotUtils.IsLegitAimReady(tTarget.m_pEntity->entindex())))
		{
			F::PacketBuffer.CancelMeleeHold("press");
			// Arm a capture session on the press itself, not only on a successful commit:
		// a broken swing must still leave the 66 pre-ticks and 66 post-ticks with all
		// per-tick state (view angle, choke, shift, smack time) for diagnosis.
		// A fresh press is exactly when m_flSmackTime < 0, so this fires once per swing.
		g_CombatTelemetry.Trigger("MELEE_PRESS", std::format(
			"{{\"cmd\":{},\"tick\":{},\"ent\":{},\"sim\":{},\"resolve\":{},\"range\":{:.1f},\"choke\":{},\"shift\":{}}}",
			pCmd->command_number, I::GlobalVars->tickcount, tTarget.m_pEntity->entindex(),
			m_iSimulatedTicks, m_iSwingTicks, m_flRange,
			I::ClientState ? I::ClientState->chokedcommands : 0, F::Ticks.m_iShiftedTicks));
		pCmd->buttons |= IN_ATTACK;
		m_bAimbotSwing = true;
		bPressedSwing = true;
		// Packet-verbatim commit (user): the press adopts the exact cmd packet
		// vector the forecast stepped. FinalizePlannedMovement writes those
		// fields bit-identically, so rig steering / user keys cannot rewrite
		// the proven path mid-window. Resolution tick carries the solved aim.
		{
			m_vPressPlanPackets = m_vForecastPackets;
			// Packet 0 IS this command: the forecast's first stepped tick is
			// the tick being built and Finalize runs after the press below.
			m_iPressReplayIdx = 0;
			if (m_iForecastResolveIdx >= 0 && size_t(m_iForecastResolveIdx) < m_vPressPlanPackets.size())
			{
				// Resolving tick carries the solved aim (trace direction), all
				// other packets stay bit-identical to the simulation inputs.
				m_vPressPlanPackets[size_t(m_iForecastResolveIdx)].m_flYaw = tTarget.m_vAngleTo.y;
				m_vPressPlanPackets[size_t(m_iForecastResolveIdx)].m_flPitch = tTarget.m_vAngleTo.x;
			}
			// Server smack cmd = press + ResolveCommands (14), one past the
			// forecast resolve tick (13): patch that packet too, or the
			// resolving cmd traces with forecast storage yaw (live facing
			// on non-charging presses) instead of the solved aim.
			const int iSmackPk = MeleeTiming::ResolveCommands(pWeapon);
			if (size_t(iSmackPk) < m_vPressPlanPackets.size())
			{
				m_vPressPlanPackets[size_t(iSmackPk)].m_flYaw = tTarget.m_vAngleTo.y;
				m_vPressPlanPackets[size_t(iSmackPk)].m_flPitch = tTarget.m_vAngleTo.x;
			}
				{
					std::string szPk;
					for (size_t iPk = 0; iPk < m_vPressPlanPackets.size(); iPk++)
					{
						const auto& tP = m_vPressPlanPackets[iPk];
						szPk += std::format("[{},{:.0f},{:.0f},{:.1f},{:.2f},{}]", int(iPk), tP.m_flFwd, tP.m_flSide, tP.m_flYaw, tP.m_flPitch, tP.m_iButtons);
					}
					g_CombatTelemetry.LogEventNow("PKT_FORECAST", std::format(
						"{{\"ent\":{},\"pk\":\"{}\"}}", tTarget.m_pEntity->entindex(), szPk));
				}
			// Truth capture HERE: the G::Attacking==1 block below never runs on
			// demo press ticks (IsAttacking for melee = smack-tick equality).
			m_iTruthEnt = tTarget.m_pEntity->entindex();
			m_iTruthTick = (tTarget.m_bBacktrack && tTarget.m_pRecord)
				? TIME_TO_TICKS(tTarget.m_pRecord->m_flSimTime) + TIME_TO_TICKS(F::Backtrack.GetFakeInterp())
				: pCmd->tick_count;
			m_iTruthAge = 0;
			m_iTruthPred = iHitPredicted;
			m_vTruthPosed = tTarget.m_pRecord ? tTarget.m_pRecord->m_vOrigin : tTarget.m_pEntity->m_vecOrigin();
			m_vTruthAim = tTarget.m_vAngleTo;
			m_vTruthVel = tTarget.m_pRecord ? tTarget.m_pRecord->m_vVelocity : Vec3{};
			m_iMeleePlantRecordTick = (m_bExactRewind && tTarget.m_bBacktrack && tTarget.m_pRecord) ? tTarget.m_pRecord->m_nTick : -1;
			if (m_iMeleePlantRecordTick > 0 && tTarget.m_pRecord)
				m_vTruthPosed = m_vExactPose; // truth pose == validation pose (computed once in CanHit)
			m_vTruthForecastEye = m_vEyePos;
			m_vTruthPressEye = pLocal->GetShootPos();
			m_vTruthPressVel = pLocal->m_vecVelocity();
			m_iTruthCond = pLocal->InCond(TF_COND_SHIELD_CHARGE) ? 1 : 0;
			g_CombatTelemetry.LogEventNow("MELEE_TRUTH_CAPTURE", std::format(
				"{{\"ent\":{},\"tick\":{},\"pred\":{},\"cond\":{},\"bank\":{},\"willArm\":{},\"guard\":{},\"recTick\":{},\"posed\":[{:.1f},{:.1f},{:.1f}],\"fEye\":[{:.1f},{:.1f},{:.1f}],\"pEye\":[{:.1f},{:.1f},{:.1f}],\"gLerp\":{},\"sLerp\":{},\"vFrac\":{:.3f},\"vDist\":{:.1f},\"pVel\":[{:.1f},{:.1f},{:.1f}],\"sOrg\":[{:.1f},{:.1f},{:.1f}],\"sVel\":[{:.1f},{:.1f},{:.1f}],\"duck\":{},\"duckT\":{:.3f},\"duckJ\":{:.3f},\"voZ\":{:.1f},\"netOrg\":[{:.1f},{:.1f},{:.1f}],\"fcAge\":{}}}",
				m_iTruthEnt, m_iTruthTick, m_iTruthPred, m_iTruthCond,
				F::Ticks.m_iShiftedTicks, m_bWillArmDT ? 1 : 0, m_iDTGuardFoeOff,
				(tTarget.m_pRecord ? tTarget.m_pRecord->m_nTick : -1),
				m_vTruthPosed.x, m_vTruthPosed.y, m_vTruthPosed.z,
				m_vTruthForecastEye.x, m_vTruthForecastEye.y, m_vTruthForecastEye.z,
				m_vTruthPressEye.x, m_vTruthPressEye.y, m_vTruthPressEye.z,
				TIME_TO_TICKS(G::Lerp), TIME_TO_TICKS(std::max(F::Backtrack.GetWishLerp(), TICK_INTERVAL)), m_flLastValidFrac, m_flLastValidDist,
				pLocal->m_vecVelocity().x, pLocal->m_vecVelocity().y, pLocal->m_vecVelocity().z,
				m_vForecastStartOrigin.x, m_vForecastStartOrigin.y, m_vForecastStartOrigin.z,
				m_vForecastStartVel.x, m_vForecastStartVel.y, m_vForecastStartVel.z,
				pLocal->IsDucking() ? 1 : 0, pLocal->m_flDucktime(), pLocal->m_flDuckJumpTime(), pLocal->m_vecViewOffset().z,
				GetLastNetworkedOrigin(pLocal).x, GetLastNetworkedOrigin(pLocal).y, GetLastNetworkedOrigin(pLocal).z,
				pCmd->command_number - m_iForecastSeq));
			{
				std::string szPath;
				for (const auto& vPth : m_vForecastPath)
					szPath += std::format("{:.1f},{:.1f},{:.1f};", vPth.x, vPth.y, vPth.z);
				g_CombatTelemetry.LogEventNow("FORECAST_PATH", std::format(
					"{{\"ent\":{},\"rix\":{},\"pts\":\"{}\",\"eOrg\":[{:.1f},{:.1f},{:.1f}]}}", m_iTruthEnt, m_iForecastResolveIdx, szPath, pLocal->m_vecOrigin().x, pLocal->m_vecOrigin().y, pLocal->m_vecOrigin().z));
			}
			m_bTruthEyeCaptured = 0;
		}
			F::AutoTrickstab.NotePressed();
			m_flPressRange = m_flRange;
			G::AimTarget = { tTarget.m_pEntity->entindex(), I::GlobalVars->tickcount, 0 };
			// Doubletap is TRANSPORT, not a fire condition. The shift only arms on
			// the tick the swing truly goes out (weapon ready, smack not started),
			// and spends whatever the bank holds - full, partial, or none. This
			// press is also the RC fallback tier: the hold was cancelled above,
			// so a DT-enabled config gets its instant hit here instead of a
			// stamp that was physically impossible (FakeLagOwnsStream yields
			// while m_bDoubletap is armed, in Ticks.cpp).
			const int iBank = F::Ticks.m_iShiftedTicks;
			if (iBank > 0 && pWeapon->m_flSmackTime() < 0.f && G::CanPrimaryAttack
				&& !IsChargeBusy() && !F::Ticks.m_bDoubletap && Vars::Doubletap::Doubletap.Value
				// Economy (user): charge initiation beats DT when legally possible
				// (meter==100 + shield + not already charging); DT is the fallback
				// for when charge cannot initiate the swing this tick.
				&& !(Vars::Aimbot::Melee::ChargeReach.Value && pLocal->m_iClass() == TF_CLASS_DEMOMAN
					&& pLocal->m_flChargeMeter() >= 100.f && pLocal->m_bShieldEquipped()
					&& !pLocal->InCond(TF_COND_SHIELD_CHARGE))
				&& !F::Ticks.m_bWarp && !F::AutoRocketJump.IsRunning())
			{
				F::Ticks.m_bDoubletap = true;
				// Spend enough ticks to cover the resolve offset (user: too little DT
				// was spent - reserve swingTicks put the resolving cmd one past
				// the burst at a natural tick, breaking pose alignment). When the
				// bank covers resolve+lerp+1, spend it ALL: burst cmds freeze
				// tick_count at the press tick, resolving cmd inside the burst,
				// server poses the foe exactly at the traced record.
				// Spend exactly the planned amount (lagcomp-budget capped):
				// CanHit's foe-tick mirror used the same number, so the
				// server poses the foe where validation looked.
				const int iSpendNow = m_iDTPlannedSpend > 0 ? std::min(m_iDTPlannedSpend, iBank) : iBank;
				F::Ticks.m_iShiftedGoal = std::max(iBank - iSpendNow, 0);
			}
		}

		if (Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::LegitForBots
			&& pWeapon->m_flSmackTime() < 0.f && G::CanPrimaryAttack && pCmd->buttons & IN_ATTACK)
			F::BotUtils.LockLegitAim(tTarget.m_pEntity->entindex(), std::max(int(TIME_TO_TICKS(pWeapon->GetSmackDelay())), 1));

		if (G::Attacking = SDK::IsAttacking(pLocal, pWeapon, pCmd, true))
			F::Aimbot.m_eRanType = EWeaponType::MELEE;
		TryArmChargeReach(pLocal, pWeapon, pCmd, tTarget.m_pEntity->entindex());
		if (G::Attacking == 1 || (pWeapon->GetWeaponID() != TF_WEAPON_KNIFE && IsMeleeAttacking(pLocal, pWeapon, pCmd)))
		{
			if (tTarget.m_bBacktrack && pWeapon->GetWeaponID() == TF_WEAPON_KNIFE)
				PlantAttackTick(pCmd, tTarget.m_pRecord->m_flSimTime); // knife only: non-knife ordinary presses resolve vs forecast pose (see L1)
			if (pWeapon->GetWeaponID() == TF_WEAPON_KNIFE && (F::AutoTrickstab.IsCommitting() || Vars::Aimbot::Melee::AutoBackstab.Value || bPressedSwing))
			{
				const Vec3 vPEye = tTarget.m_pEntity->IsPlayer() ? H::Entities.GetEyeAngles(tTarget.m_pEntity->entindex()) : Vec3{};
				const Vec3 vPO = tTarget.m_pRecord ? tTarget.m_pRecord->m_vOrigin : tTarget.m_pEntity->m_vecOrigin();
				const Vec3 vPE = tTarget.m_pEntity->m_vecOrigin();
				g_CombatTelemetry.LogEvent("KNIFE_ATTACK", std::format(
					"{{\"ent\":{},\"cmd\":{},\"ctc\":{},\"bt\":{},\"recSim\":{:.4f},\"liveSim\":{:.4f},\"lerp\":{:.4f},\"recAng\":{:.2f},\"liveAng\":{:.2f},\"aim\":[{:.2f},{:.2f}],\"myEye\":[{:.1f},{:.1f},{:.1f}],\"recPos\":[{:.1f},{:.1f},{:.1f}],\"livePos\":[{:.1f},{:.1f},{:.1f}],\"tcommit\":{},\"press\":{},\"smack\":{:.2f},\"canHit\":{},\"hp\":{},\"vax\":{:.2f},\"vay\":{:.2f}}}",
					tTarget.m_pEntity->entindex(), pCmd->command_number, pCmd->tick_count, tTarget.m_bBacktrack ? 1 : 0,
					tTarget.m_pRecord ? tTarget.m_pRecord->m_flSimTime : 0.f, tTarget.m_pEntity->m_flSimulationTime(),
					F::Backtrack.GetFakeInterp(),
					tTarget.m_pRecord ? tTarget.m_pRecord->m_vEyeAngles.y : vPEye.y, vPEye.y,
					tTarget.m_vAngleTo.x, tTarget.m_vAngleTo.y,
					m_vEyePos.x, m_vEyePos.y, m_vEyePos.z,
					vPO.x, vPO.y, vPO.z, vPE.x, vPE.y, vPE.z,
					F::AutoTrickstab.IsCommitting() ? 1 : 0, bPressedSwing ? 1 : 0,
					pWeapon ? pWeapon->m_flSmackTime() : -1.f, iResult,
					tTarget.m_pEntity->As<CTFPlayer>()->m_iHealth(), pCmd->viewangles.x, pCmd->viewangles.y
				));
			}
		}
		else
		{
			m_vEyePos = pLocal->GetShootPos();
			Aim(G::CurrentUserCmd->viewangles, Math::CalcAngle(m_vEyePos, tTarget.m_vPos), tTarget.m_vAngleTo);
		}
		DrawVisuals(pLocal, pWeapon, pCmd, tTarget, m_mPaths);

		// Press-captured aim owns the smack cmd: windup ticks re-evaluate
		// targets from lagging live state and must not overwrite the
		// validated aim. Warp commits keep their live re-aim path.
		Vec3 vSwingAim = (m_iTruthTick >= 0 && !m_bWarpCommitting) ? m_vTruthAim : tTarget.m_vAngleTo;
		Aim(pCmd, vSwingAim);
		// The server resolves the swing on ONE command: the one where curtime passes
		// m_flSmackTime (RemainingTicks == 0). Only that command's viewangles decide the
		// hit, so the forced silent angle is written there and nowhere else. Writing it
		// across the whole windup rotated the movement basis for all 14 windup commands:
		// the player walked wherever the aim pointed while his camera never moved.
		if (pWeapon->m_flSmackTime() > 0.f
			&& MeleeTiming::RemainingTicks(pWeapon) == 0
			&& (Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::Silent
			|| Vars::Aimbot::General::AimType.Value == Vars::Aimbot::General::AimTypeEnum::Locking))
		{
			// FixMovement re-expresses the SAME world-space wish direction in the rotated
			// frame, so the aim turns the command and never drags the player's feet.
			const Vec3 vCmdAngles = pCmd->viewangles;
			pCmd->viewangles = vSwingAim;
			SDK::FixMovement(pCmd, vCmdAngles, pCmd->viewangles);
			G::PSilentAngles = true;
		}
		// Swing truth for dt/pan melee, AFTER the solved aim is applied (logging at
		// the press site traced the pre-aim rig facing - fake frac-1.0 whiffs).
		// Traces the RESOLVED state: the backtrack record the press rewinds to.
		// Not gated on IsCapturing: dt has no warp trigger window.
		if (bPressedSwing && pWeapon->GetWeaponID() != TF_WEAPON_KNIFE && IsMeleeAttacking(pLocal, pWeapon, pCmd))
		{
			auto pT = tTarget.m_pEntity;
			Vec3 vROrg = pT->m_vecOrigin(), vRAbs = pT->GetAbsOrigin();
			Vec3 vRMin = pT->m_vecMins(), vRMax = pT->m_vecMaxs();
			if (tTarget.m_bBacktrack && tTarget.m_pRecord)
			{
				pT->m_vecOrigin() = tTarget.m_pRecord->m_vOrigin;
				pT->SetAbsOrigin(tTarget.m_pRecord->m_vOrigin);
				pT->m_vecMins() = tTarget.m_pRecord->m_vMins + PLAYER_ORIGIN_COMPRESSION;
				pT->m_vecMaxs() = tTarget.m_pRecord->m_vMaxs - PLAYER_ORIGIN_COMPRESSION;
			}
			CGameTrace tr{};
			MeleeGameSwingTraceRaw(pWeapon, pLocal, pLocal->GetShootPos(), pCmd->viewangles, tr,
				(pLocal->InCond(TF_COND_SHIELD_CHARGE) && SwingCancelsShieldCharge(pLocal)));
			const int iHitEnt = tr.m_pEnt ? tr.m_pEnt->entindex() : -1;
			const Vec3 vRec = (tTarget.m_bBacktrack && tTarget.m_pRecord) ? tTarget.m_pRecord->m_vOrigin : vROrg;
			const Vec3 vEyeT = pLocal->GetShootPos();
			g_CombatTelemetry.LogEvent("MELEE_SWING_TRUTH", std::format(
				"{{\"ent\":{},\"hitEnt\":{},\"isTgt\":{},\"frac\":{:.3f},\"dist\":{:.1f},\"range\":{:.1f},\"dt\":{},\"bank\":{},\"bt\":{},\"smack\":{:.3f},\"eye\":[{:.2f},{:.2f},{:.2f}],\"aim\":[{:.2f},{:.2f}],\"recPos\":[{:.2f},{:.2f},{:.2f}],\"livePos\":[{:.2f},{:.2f},{:.2f}],\"netErr\":{:.2f}}}",
				pT->entindex(), iHitEnt, (tr.m_pEnt == pT) ? 1 : 0,
				tr.fraction, tr.startpos.DistTo(tr.endpos), m_flRange,
				F::Ticks.m_bDoubletap ? 1 : 0, F::Ticks.m_iShiftedTicks, tTarget.m_bBacktrack ? 1 : 0,
				pWeapon->m_flSmackTime(),
				vEyeT.x, vEyeT.y, vEyeT.z, pCmd->viewangles.x, pCmd->viewangles.y,
				vRec.x, vRec.y, vRec.z, vROrg.x, vROrg.y, vROrg.z, (vRec - vROrg).Length()));
			pT->m_vecOrigin() = vROrg;
			pT->SetAbsOrigin(vRAbs);
			pT->m_vecMins() = vRMin;
			pT->m_vecMaxs() = vRMax;
		}
		break;
	}

	// The weapon is only ready on ~1 tick in 53, and a swing can only be pressed on
	// exactly that tick. So this is the only tick worth logging: it says whether the
	// aimbot had a target at all, how far prediction simulated, how many forecast
	// records it built, whether one of them validated (pred=1 means the hit came from
	// the future position, i.e. prediction actually engaged) and whether it pressed.
	// No line here while you are next to an enemy means the aimbot never got the
	// target, and any swing you saw was your own click.
	if (G::CanPrimaryAttack && pWeapon->m_flSmackTime() < 0.f)
	{
		int iNearest = 0; float flNearest = -1.f; CBaseEntity* pNearest = nullptr;
		for (const auto& tTarget : vTargets)
		{
			const float flD = m_vEyePos.DistTo(tTarget.m_pEntity->m_vecOrigin());
			if (!iNearest || flD < flNearest)
			{
				iNearest = tTarget.m_pEntity->entindex();
				flNearest = flD;
				pNearest = tTarget.m_pEntity;
			}
		}
		const float flNearestGap = MeleeClosestGap(pLocal, pNearest);
		float flHitGap = -1.f;
		if (iHitEnt)
		{
			for (const auto& tTarget : vTargets)
				if (tTarget.m_pEntity->entindex() == iHitEnt)
					flHitGap = MeleeClosestGap(pLocal, tTarget.m_pEntity);
		}
		const int iRecs = iNearest ? int(m_mRecordMap[iNearest].size()) : 0;
		g_CombatTelemetry.LogEvent("MELEE_DECIDE", std::format(
			"{{\"cmd\":{},\"tick\":{},\"targets\":{},\"sim\":{},\"resolve\":{},\"recs\":{},\"range\":{:.1f},\"hit\":{},\"ent\":{},\"pred\":{},\"press\":{},\"dist\":{:.1f},\"gap\":{:.1f},\"hitGap\":{:.1f},\"smack\":{:.2f}}}",
			pCmd->command_number, I::GlobalVars->tickcount, int(vTargets.size()),
			m_iSimulatedTicks, m_iSwingTicks, iRecs, m_flRange,
			iHitResult, iHitEnt, iHitPredicted ? 1 : 0, bPressedSwing ? 1 : 0,
			flNearest, flNearestGap, flHitGap, pWeapon->m_flSmackTime()));
	}

	// Swing the claim-verified direction, not a fresh guess. The StabAt at
	// claim proved a backstab along exactly this aim from the arrival eye;
	// re-aiming live here can point at a different part of the box (feet vs
	// clamp point) that the same hull trace no longer reaches at graze
	// range. FinalizePlannedMovement runs afterwards and projects the
	// recorded world move against this yaw, so movement stays consistent.
	// AntiAim skips the attacking tick, so nothing rewrites it later.
	// Measure the foe-position prediction error: remember the posed foe at press,
	// and when the network records covering the press tick / claim tick arrive,
	// log the truth so misses can be attributed to a concrete position error.
	static int s_iTruthCtc = -1, s_iTruthEnt = -1, s_iTruthAge = 0, s_iTruthClaim = 0;
	static Vec3 s_vTruthPosed = {};
	if (s_iTruthCtc >= 0)
	{
		if (++s_iTruthAge > 250)
			s_iTruthCtc = -1;
		else if (g_CombatTelemetry.IsCapturing())
		{
			if (auto pE = reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(s_iTruthEnt)))
			{
				static thread_local std::vector<TickRecord*> vTruthRecs = {};
				vTruthRecs.clear();
				if (F::Backtrack.GetRecords(pE, vTruthRecs))
				{
					const TickRecord* pC = nullptr; const TickRecord* pK = nullptr;
					int iDC = INT_MAX, iDK = INT_MAX;
					for (auto pR : vTruthRecs)
					{
						if (!pR || pR->m_bInvalid)
							continue;
						const int dC = std::abs(pR->m_nTick - s_iTruthCtc);
						const int dK = std::abs(pR->m_nTick - s_iTruthClaim);
						if (dC < iDC) { iDC = dC; pC = pR; }
						if (dK < iDK) { iDK = dK; pK = pR; }
					}
					if (pC && iDC <= 1)
					{
						if (!pK) pK = pC;
						const int iHpNow = pE->IsPlayer() ? pE->As<CTFPlayer>()->m_iHealth() : -1;
						g_CombatTelemetry.LogEvent("KNIFE_TRUTH", std::format(
							"{{\"ent\":{},\"ctc\":{},\"claim\":{},\"recC\":[{:.2f},{:.2f},{:.2f}],\"recK\":[{:.2f},{:.2f},{:.2f}],\"posed\":[{:.2f},{:.2f},{:.2f}],\"errC\":{:.2f},\"errK\":{:.2f},\"hpNow\":{},\"yawC\":{:.2f}}}",
							s_iTruthEnt, s_iTruthCtc, s_iTruthClaim,
							pC->m_vOrigin.x, pC->m_vOrigin.y, pC->m_vOrigin.z,
							pK->m_vOrigin.x, pK->m_vOrigin.y, pK->m_vOrigin.z,
							s_vTruthPosed.x, s_vTruthPosed.y, s_vTruthPosed.z,
							(pC->m_vOrigin - s_vTruthPosed).Length(), (pK->m_vOrigin - s_vTruthPosed).Length(),
							iHpNow, pC->m_bHasAngles ? pC->m_vEyeAngles.y : 0.f));
						s_iTruthCtc = -1;
					}
				}
			}
		}
	}

	// Smack-tick dual trace (user): at the resolving command, run the game's
	// swing trace from the LIVE eye and from the FORECAST eye, both against
	// the foe pose the server rewinds to. Run-level, NOT per-target: the
	// per-target loop is gated on CanHit, which is false during windup, so
	// the old in-loop copy never fired. LogEventNow survives rig unload.
	if (m_iTruthEnt > 0 && pWeapon && pWeapon->m_flSmackTime() > 0.f
		&& m_iPressReplayIdx == MeleeTiming::ResolveCommands(pWeapon))
	{
		if (auto pT = reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(m_iTruthEnt)))
		{
			Vec3 vROrg = pT->m_vecOrigin(), vRAbs = pT->GetAbsOrigin();
			Vec3 vRMin = pT->m_vecMins(), vRMax = pT->m_vecMaxs();
			const bool bClr = pLocal->InCond(TF_COND_SHIELD_CHARGE) && SwingCancelsShieldCharge(pLocal);
			CGameTrace trL{}, trF{};
			// Wire angles = the packet this cmd will send (Finalize runs
			// after Run; pCmd here still carries pre-Finalize aim writes).
			Vec3 vWireAng = pCmd->viewangles;
			if (size_t(m_iPressReplayIdx) < m_vPressPlanPackets.size())
			{
				const auto& tPk = m_vPressPlanPackets[size_t(m_iPressReplayIdx)];
				vWireAng = { tPk.m_flPitch, tPk.m_flYaw, 0.f };
			}
			MeleeGameSwingTraceRaw(pWeapon, pLocal, pLocal->GetShootPos(), vWireAng, trL, bClr);
			MeleeGameSwingTraceRaw(pWeapon, pLocal, m_vTruthForecastEye, vWireAng, trF, bClr);
			// +/-1 tick brackets (user): foe pose at posed-/+vel*1tick and eye at
			// resolve-1/resolve+1 forecast steps. Hitmask per eye row reads
			// [foe-1, foe0, foe+1] - instantly shows early vs late on either axis.
			char szBracket[64] = {};
			{
				const Vec3 vEyes[3] = { m_vForecastOriginPrev + pLocal->m_vecViewOffset(),
					m_vTruthForecastEye, m_vForecastOriginNext + pLocal->m_vecViewOffset() };
				int iPos = 0;
				for (int iE = 0; iE < 3; iE++)
				{
					for (int iF = -2; iF <= 2; iF++)
					{
						const Vec3 vFoeP = m_vTruthPosed + m_vTruthVel * (float(iF) * TICK_INTERVAL);
						pT->m_vecOrigin() = vFoeP;
						pT->SetAbsOrigin(vFoeP);
						CGameTrace trB{};
						MeleeGameSwingTraceRaw(pWeapon, pLocal, vEyes[iE], vWireAng, trB, bClr);
						szBracket[iPos++] = (trB.m_pEnt == pT) ? '1' : '0';
					}
					szBracket[iPos++] = '/';
				}
				szBracket[18] = '\0';
			}
			// Validation-style comparison: pose foe EXACTLY as CanHit does
			// (SetAbsOrigin only + compressed mins/maxs, live m_vecOrigin).
			float flFracV = -1.f;
			{
				pT->m_vecOrigin() = vROrg;
				pT->SetAbsOrigin(m_vTruthPosed);
				pT->m_vecMins() = vRMin + PLAYER_ORIGIN_COMPRESSION;
				pT->m_vecMaxs() = vRMax - PLAYER_ORIGIN_COMPRESSION;
				CGameTrace trV{};
				MeleeGameSwingTraceRaw(pWeapon, pLocal, m_vTruthForecastEye, vWireAng, trV, bClr);
				flFracV = trV.fraction;
				pT->m_vecMins() = vRMin;
				pT->m_vecMaxs() = vRMax;
				pT->m_vecOrigin() = m_vTruthPosed;
				pT->SetAbsOrigin(m_vTruthPosed);
			}
			g_CombatTelemetry.LogEventNow("MELEE_SMACK_TRUTH", std::format(
				"{{\"ent\":{},\"pred\":{},\"cond\":{},\"liveHit\":{},\"liveFrac\":{:.3f},\"liveDist\":{:.1f},\"fcHit\":{},\"fcFrac\":{:.3f},\"fcDist\":{:.1f},\"eyeErr\":{:.1f},\"idx\":{},\"pk\":{},\"brk\":\"{}\",\"ctc\":{},\"plant\":{},\"hp\":{},\"dt\":{},\"vFrac2\":{:.3f},\"fEye\":[{:.1f},{:.1f},{:.1f}],\"lEye\":[{:.1f},{:.1f},{:.1f}]}}",
				m_iTruthEnt, m_iTruthPred, m_iTruthCond,
				trL.m_pEnt == pT ? 1 : 0, trL.fraction, trL.startpos.DistTo(trL.endpos),
				trF.m_pEnt == pT ? 1 : 0, trF.fraction, trF.startpos.DistTo(trF.endpos),
				m_vTruthForecastEye.DistTo(pLocal->GetShootPos()), m_iPressReplayIdx, int(m_vPressPlanPackets.size()), szBracket,
				pCmd->tick_count, m_iMeleePlantRecordTick, pT->IsPlayer() ? pT->As<CTFPlayer>()->m_iHealth() : -1,
				F::Ticks.m_bDoubletap ? 1 : 0, flFracV,
				m_vTruthForecastEye.x, m_vTruthForecastEye.y, m_vTruthForecastEye.z,
				pLocal->GetShootPos().x, pLocal->GetShootPos().y, pLocal->GetShootPos().z));
			pT->m_vecOrigin() = vROrg;
			pT->SetAbsOrigin(vRAbs);
			pT->m_vecMins() = vRMin;
			pT->m_vecMaxs() = vRMax;
		}
	}
	// MELEE_TRUTH (synchronous, Run-side after DECIDE): at the smack tick log
	// posed foe + forecast eye vs actuals. Run continues past UpdateInfo's
	// windup early-return, so this fires every windup tick (Finalize's
	// weapon transient during DT bursts starved the old site).
	// eye (captured at press) vs actual foe live origin + actual eye now.
	// No record search (track lifecycle/unload timing starved the old emit):
	// pred presses compare against resolve pose ~= live origin at smack;
	// planted presses compare against the record the server rewinds to.
	if (m_iTruthTick >= 0 && pLocal && pWeapon)
	{
		if (++m_iTruthAge > 250)
			m_iTruthTick = -1;
		else if (I::GlobalVars->tickcount >= m_iTruthTick + MeleeTiming::ResolveCommands(pWeapon))
		{
			if (auto pE = reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(m_iTruthEnt)))
			{
				const Vec3 vNowEye = pLocal->GetShootPos();
				const Vec3 vActual = pE->m_vecOrigin();
				const Vec3 vClosestT = vNowEye.Clamp(vActual + pE->m_vecMins(), vActual + pE->m_vecMaxs());
				g_CombatTelemetry.LogEventNow("MELEE_TRUTH", std::format(
					"{{\"ent\":{},\"pred\":{},\"cond\":{},\"err\":{:.2f},\"eyeErr\":{:.2f},\"gapNow\":{:.1f},\"fEye\":[{:.1f},{:.1f},{:.1f}],\"lEye\":[{:.1f},{:.1f},{:.1f}],\"pEye\":[{:.1f},{:.1f},{:.1f}],\"sOrg\":[{:.1f},{:.1f},{:.1f}],\"sVel\":[{:.1f},{:.1f},{:.1f}],\"pVel\":[{:.1f},{:.1f},{:.1f}],\"posed\":[{:.1f},{:.1f},{:.1f}],\"act\":[{:.1f},{:.1f},{:.1f}]}}",
					m_iTruthEnt, m_iTruthPred, m_iTruthCond,
					(vActual - m_vTruthPosed).Length(),
					m_vTruthForecastEye.DistTo(vNowEye),
					vNowEye.DistTo(vClosestT),
					m_vTruthForecastEye.x, m_vTruthForecastEye.y, m_vTruthForecastEye.z,
					vNowEye.x, vNowEye.y, vNowEye.z,
					m_vTruthPressEye.x, m_vTruthPressEye.y, m_vTruthPressEye.z,
					m_vForecastStartOrigin.x, m_vForecastStartOrigin.y, m_vForecastStartOrigin.z,
					m_vForecastStartVel.x, m_vForecastStartVel.y, m_vForecastStartVel.z,
					m_vTruthPressVel.x, m_vTruthPressVel.y, m_vTruthPressVel.z,
					m_vTruthPosed.x, m_vTruthPosed.y, m_vTruthPosed.z,
					vActual.x, vActual.y, vActual.z));
			}
			m_iTruthTick = -1;
		}
	}

	if (bPressedSwing && F::AutoTrickstab.IsCommitting())
	{
		Vec3 vVerifiedAim;
		if (F::AutoTrickstab.GetCommitAim(vVerifiedAim))
			pCmd->viewangles = vVerifiedAim;
		if (g_CombatTelemetry.IsCapturing())
		{
			auto pT = reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(F::AutoTrickstab.GetCommitTarget()));
			const bool bFinalHit = pT && MeleeGameSwingTrace(pWeapon, pLocal, pT, pLocal->GetShootPos(), pCmd->viewangles, pWeapon->GetSwingRange());
			Vec3 vPosed = pT ? pT->m_vecOrigin() : Vec3{};
			if (pT)
			{
				// The pose the swing RESOLVES at: a commit rewinds to the claim-time
				// record (what StabAt verified), not the newest record - capturing the
				// newest made normal network progression read as prediction error.
				const TickRecord* pPoseRec = nullptr;
				if (F::AutoTrickstab.IsCommitting())
				{
					static thread_local std::vector<TickRecord*> vPoseRecs;
					vPoseRecs.clear();
					const int iClaimT = F::AutoTrickstab.GetClaimCmdTick();
					if (F::Backtrack.GetRecords(pT, vPoseRecs))
						for (auto pR : vPoseRecs)
							if (pR && !pR->m_bInvalid && (!pPoseRec || std::abs(pR->m_nTick - iClaimT) < std::abs(pPoseRec->m_nTick - iClaimT)))
								pPoseRec = pR;
				}
				if (!pPoseRec)
					pPoseRec = F::Backtrack.GetLatestRecord(pT);
				if (pPoseRec && !pPoseRec->m_bInvalid)
				{
					const int iFoeT = F::AutoTrickstab.IsCommitting() ? pPoseRec->m_nTick : pCmd->tick_count;
					const float flL = std::clamp(TICKS_TO_TIME(iFoeT - pPoseRec->m_nTick), 0.f, 0.25f);
					vPosed = pPoseRec->m_vOrigin + pPoseRec->m_vVelocity * flL;
				}
			}
			const Vec3 vEyeF = pLocal->GetShootPos();
			g_CombatTelemetry.LogEvent("KNIFE_FINAL", std::format(
				"{{\"ent\":{},\"va\":[{:.2f},{:.2f}],\"finalHit\":{},\"hp\":{},\"ctc\":{},\"posed\":[{:.2f},{:.2f},{:.2f}],\"eye\":[{:.2f},{:.2f},{:.2f}]}}",
				F::AutoTrickstab.GetCommitTarget(), pCmd->viewangles.x, pCmd->viewangles.y, bFinalHit ? 1 : 0,
				(pT && pT->IsPlayer()) ? pT->As<CTFPlayer>()->m_iHealth() : -1, pCmd->tick_count,
				vPosed.x, vPosed.y, vPosed.z, vEyeF.x, vEyeF.y, vEyeF.z));
			s_iTruthCtc = pCmd->tick_count;
			s_iTruthEnt = F::AutoTrickstab.GetCommitTarget();
			s_iTruthClaim = F::AutoTrickstab.GetClaimCmdTick();
			s_iTruthAge = 0;
			s_vTruthPosed = vPosed;
		}
	}

	if (!bHitAny && (pCmd->buttons & IN_ATTACK) && G::CanPrimaryAttack && pWeapon->m_flSmackTime() < 0.f)
	{
		for (const auto& tTarget : vTargets)
		{
			if (tTarget.m_iTargetType == TargetEnum::Player && tTarget.m_pEntity
				&& pLocal->m_vecOrigin().DistToSqr(tTarget.m_pEntity->m_vecOrigin()) <= MELEE_CHARGE_ARM_DIST * MELEE_CHARGE_ARM_DIST)
			{
				TryArmChargeReach(pLocal, pWeapon, pCmd, tTarget.m_pEntity->entindex());
				break;
			}
		}
	}

	// AutoWarp planning already ran at the top of Run (highest priority); a commit
	// there owns every tick until it ends. Nothing to do at the bottom any more.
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
