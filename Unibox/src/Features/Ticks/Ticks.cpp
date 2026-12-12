#include "Ticks.h"
#include "../PacketManip/PacketBuffer/PacketBuffer.h"
#include "../Aimbot/AimbotMelee/AutoTrickstab.h"
#include "../Aimbot/AimbotMelee/CombatTelemetry.h"
#include "../../Utils/Profiler/Profiler.h"

#include "../PacketManip/AntiAim/AntiAim.h"
#include "../EnginePrediction/EnginePrediction.h"
#include "../Aimbot/AutoRocketJump/AutoRocketJump.h"
#include "../Aimbot/AimbotMelee/AimbotMelee.h"
#include "../AntiCheatCompatibility/AntiCheatCompatibility.h"
#include "../Backtrack/Backtrack.h"

// Defined in PacketBuffer.cpp. True on the tick the melee hold released its window.
bool MeleeHoldReleasedThisTick();
void NoteMeleeBatch(int iFirst, int iLast, int iDepth);
bool MeleeHoldTickbaseExempt(int iCommand);

// Fake lag owns the stream only in RC mode: the buffer toggle alone does nothing
// (PrimeMeleeHold requires both toggles), so every no-shift gate keys on both.
// Gating on the buffer alone killed AutoWarp/doubletap with RC merely toggled off.
//
// Ownership is tiered, though: an ACTIVE higher-tier sequence outranks the RC
// toggles. RC is below AutoWarp and above swing prediction, and DT is the
// fallback when a stamp is physically impossible - so while an AutoWarp /
// trickstab commit is replaying, or a doubletap spend is armed, the shift
// machinery must run normally or the sequence dies mid-flight (Recharge
// clearing m_bWarp ended ReplayWarp on its first tick under RC toggles).
static bool FakeLagOwnsStream()
{
	if (!Vars::Fakelag::FakeLagBuffer.Value || !Vars::Aimbot::Melee::ReverseCausality.Value)
		return false;
	if (F::AimbotMelee.IsWarpActive() || F::AutoTrickstab.IsCommitting() || F::Ticks.m_bDoubletap)
		return false;
	return true;
}
#include "../Createmove/Createmove.h"
#include "../ImGui/IndicatorPanel.h"
#include "../Misc/Misc.h"


void CTicks::Reset()
{
	m_bDoubletap = m_bRecharge = m_bWarp = m_bRechargeQueue = m_bAntiWarp = m_bTimingUnsure = m_bShifted = false;
	m_eWarpOwner = EWarpOwner::None;
	m_bGoalReached = true;
	m_bFinalTick = false;
	m_iShiftedTicks = m_iShiftedGoal = m_iShiftStart = 0;
	m_iWait = m_iDeficit = 0;
	m_iPostWarpHold = 0;
	m_iLastDamageTick = 0;
	m_iSequenceEndTick = m_iSequenceStartTick = 0;
	m_vShootPos = {};
	m_vShootAngle = std::nullopt;

	m_aFixes = {};
	m_aBatches = {};
	m_iSendTick = 0;
	m_iLastSendTick = -1;
	m_dSendClock = m_dLastSendClock = 0.0;
	m_iServerTick = m_iServerAck = -1;
	m_dOffsetLow = m_dOffsetHigh = 0.0;
	m_bOffsetKnown = false;
}

int TickbaseFix_t::AdjustedTick(int iTickBase) const
{
	if (!m_bMultiplayer)
		return m_iServerTick - m_iSimulationTicks + m_iFrameTicks;

	const int iIdeal = m_iServerTick + m_iCorrectionTicks;
	const int iEstimated = iTickBase + m_iSimulationTicks;
	if (iEstimated > iIdeal + m_iCorrectionTicks || iEstimated < iIdeal - m_iCorrectionTicks)
		return iIdeal - m_iSimulationTicks + m_iFrameTicks;

	return iTickBase;
}

bool TickbaseFix_t::SameFrame(const TickbaseFix_t& tOther) const
{
	return m_iServerTick == tOther.m_iServerTick && m_iFrameTicks == tOther.m_iFrameTicks
		&& m_iCorrectionTicks == tOther.m_iCorrectionTicks && m_bMultiplayer == tOther.m_bMultiplayer;
}

double CTicks::PacketTime(bool bLoopback)
{
	if (bLoopback)
		return *reinterpret_cast<double*>(U::Memory.RelToAbs(S::net_time(), 4));

	static auto Plat_FloatTime = U::Memory.GetModuleExport<double(*)()>("tier0.dll", "Plat_FloatTime");
	return Plat_FloatTime();
}

double CTicks::ClockNow()
{
	auto pNetChan = I::ClientState->m_NetChannel;
	if (!pNetChan || pNetChan->IsLoopback())
		return double(m_iSendTick);

	return PacketTime(false) / TICK_INTERVAL;
}

int CTicks::ArrivalTick(double dClock) const
{
	const double dLands = dClock + (m_dOffsetLow + m_dOffsetHigh) * 0.5;
	const int iTick = int(dLands);
	return iTick < dLands ? iTick + 1 : iTick;
}

int CTicks::ProcessTickLimit()
{
	static auto sv_maxusrcmdprocessticks = H::ConVars.FindVar("sv_maxusrcmdprocessticks");
	const int iLimit = sv_maxusrcmdprocessticks->GetInt();
	return iLimit > 0 && I::GlobalVars->maxClients > 1 ? iLimit : std::numeric_limits<int>::max();
}

void CTicks::LocateOffset()
{
	bool bKnown = false;
	double dLow = 0.0, dHigh = 0.0;

	const int iOldest = std::max(m_iServerAck - MULTIPLAYER_BACKUP, 0);
	for (int iCommand = m_iServerAck; iCommand > iOldest; iCommand--)
	{
		auto& tBatch = m_aBatches[iCommand % MULTIPLAYER_BACKUP];
		if (tBatch.m_iLastCommand != iCommand || tBatch.m_iBy < 0)
			continue;

		const double dEarliest = tBatch.m_iAfter - tBatch.m_dSent;
		const double dLatest = tBatch.m_iBy - tBatch.m_dSent;
		if (bKnown && (dEarliest >= dHigh || dLatest <= dLow))
			break;

		dLow = bKnown ? std::max(dLow, dEarliest) : dEarliest;
		dHigh = bKnown ? std::min(dHigh, dLatest) : dLatest;
		bKnown = true;
	}

	m_dOffsetLow = dLow;
	m_dOffsetHigh = dHigh;
	m_bOffsetKnown = bKnown;
}

void CTicks::ObserveServerTick()
{
	const int iTick = I::ClientState->m_ClockDriftMgr.m_nServerTick;
	if (iTick == m_iServerTick)
		return;

	const int iAck = I::ClientState->command_ack;
	if (m_iServerTick >= 0 && iTick > m_iServerTick && iAck > m_iServerAck)
	{
		const int iOldest = std::max(m_iServerAck, iAck - MULTIPLAYER_BACKUP);
		for (int iCommand = iAck; iCommand > iOldest; iCommand--)
		{
			auto& tBatch = m_aBatches[iCommand % MULTIPLAYER_BACKUP];
			if (tBatch.m_iLastCommand == iCommand)
				tBatch.m_iAfter = m_iServerTick, tBatch.m_iBy = iTick;
		}
	}

	m_iServerTick = iTick;
	m_iServerAck = iAck;
	LocateOffset();
}

bool CTicks::RecordFix(int iCommand, int iCommands)
{
	if (!m_bOffsetKnown || iCommand < 0 || iCommands <= 0)
		return false;

	static auto sv_clockcorrection_msecs = H::ConVars.FindVar("sv_clockcorrection_msecs");
	const float flCorrection = sv_clockcorrection_msecs ? sv_clockcorrection_msecs->GetFloat() : 60.f;
	const bool bLoopback = I::ClientState->m_NetChannel && I::ClientState->m_NetChannel->IsLoopback();

	const TickbaseFix_t tPlan = {
		iCommand,
		std::min(iCommands, ProcessTickLimit()),
		ArrivalTick(m_dSendClock),
		bLoopback ? std::max(I::GlobalVars->simTicksThisFrame, 1) : 1,
		TIME_TO_TICKS(std::clamp(flCorrection / 1000.f, 0.f, 1.f)),
		I::GlobalVars->maxClients > 1
	};

	auto& tSlot = m_aFixes[iCommand % MULTIPLAYER_BACKUP];
	bool bChanged = tSlot.m_iCommand != tPlan.m_iCommand || tSlot.m_iSimulationTicks != tPlan.m_iSimulationTicks || !tSlot.SameFrame(tPlan);
	if (bChanged)
		tSlot = tPlan;

	for (int i = iCommand + 1; i < iCommand + iCommands; i++)
	{
		auto& tInterior = m_aFixes[i % MULTIPLAYER_BACKUP];
		if (tInterior.m_iCommand == i)
		{
			tInterior = {};
			bChanged = true;
		}
	}

	return bChanged;
}

int CTicks::GroupStart(int iCommand)
{
	auto& tCurrent = m_aFixes[iCommand % MULTIPLAYER_BACKUP];
	if (!tCurrent.m_bSent)
		return iCommand;

	const int iLimit = ProcessTickLimit();
	const TickbaseFix_t* pHead = &tCurrent;
	int iFirst = iCommand, iEnd = iCommand, iCommands = 0;

	for (int i = std::max(I::ClientState->last_command_ack + 1, iCommand - MULTIPLAYER_BACKUP + 1); i <= iCommand; i++)
	{
		auto& tPacket = m_aFixes[i % MULTIPLAYER_BACKUP];
		if (tPacket.m_iCommand != i || !tPacket.m_bSent)
			continue;

		if (i != iEnd || !tPacket.SameFrame(*pHead) || iCommands + tPacket.m_iSimulationTicks > iLimit)
			pHead = &tPacket, iFirst = i, iCommands = 0;

		iCommands += tPacket.m_iSimulationTicks;
		iEnd = i + tPacket.m_iSimulationTicks;
	}

	return iFirst;
}

bool CTicks::AdjustTickbase(CTFPlayer* pPlayer, int iCommand)
{
	if (iCommand < 0)
		return false;

	// Fake lag operates purely by delaying sends on a natural tickbase. While it is
	// on, the tickbase is never rewritten - no clock correction, no shift snap.
	if (FakeLagOwnsStream())
		return false;

	// A melee hold is pure fakelag, not a tick shift. Its batch dump disturbs the
	// server-ack offset estimate, so correcting the tickbase here would warp the local
	// player forward by ~the batch size. Leave the hold / batch / settling window alone.
	if (MeleeHoldTickbaseExempt(iCommand))
		return false;

	auto& tFix = m_aFixes[iCommand % MULTIPLAYER_BACKUP];
	if (tFix.m_iCommand != iCommand || GroupStart(iCommand) < iCommand)
		return false;

	TickbaseFix_t tGroup = tFix;
	if (tGroup.m_bSent)
	{
		const int iLimit = ProcessTickLimit();
		for (int iNext = iCommand + tGroup.m_iSimulationTicks; tGroup.m_iSimulationTicks < iLimit;)
		{
			auto& tFollowing = m_aFixes[iNext % MULTIPLAYER_BACKUP];
			if (tFollowing.m_iCommand != iNext || !tFollowing.m_bSent || tFollowing.m_iSimulationTicks <= 0
				|| !tFollowing.SameFrame(tGroup) || tGroup.m_iSimulationTicks + tFollowing.m_iSimulationTicks > iLimit)
				break;

			tGroup.m_iSimulationTicks += tFollowing.m_iSimulationTicks;
			iNext += tFollowing.m_iSimulationTicks;
		}
	}

	const int iBefore = pPlayer->m_nTickBase();
	const int iAfter = tGroup.AdjustedTick(iBefore);
	pPlayer->m_nTickBase() = iAfter;
	if (iAfter != iBefore)
		g_CombatTelemetry.LogEvent("TICKBASE_ADJUST", std::format(
			"{{\"cmd\":{},\"before\":{},\"after\":{},\"delta\":{},\"simTicks\":{},\"sent\":{}}}",
			iCommand, iBefore, iAfter, iAfter - iBefore, tGroup.m_iSimulationTicks, tGroup.m_bSent ? 1 : 0));
	return iAfter != iBefore;
}

int CTicks::CommandFrame(int iCommand) const
{
	if (iCommand < 0)
		return -1;

	for (int i = iCommand; i > 0 && i > iCommand - MULTIPLAYER_BACKUP; i--)
	{
		const TickbaseFix_t& tBatch = m_aFixes[i % MULTIPLAYER_BACKUP];
		if (tBatch.m_iCommand != i)
			continue;
		if (tBatch.m_bSent && iCommand < i + tBatch.m_iSimulationTicks)
			return tBatch.m_iServerTick;
		break;
	}

	if (!m_bOffsetKnown)
		return -1;

	return ArrivalTick(m_dSendClock);
}

void CTicks::OnMoveSent(int iCommand, int iCommands)
{
	if (iCommands <= 0 || iCommand < iCommands)
		return;

	m_dSendClock = m_dLastSendClock = ClockNow();
	m_iLastSendTick = m_iSendTick;
	m_aBatches[iCommand % MULTIPLAYER_BACKUP] = { iCommand, m_dSendClock };

	auto pLocal = H::Entities.GetLocal();
	if (!pLocal || !pLocal->IsAlive())
		return;

	const int iFirst = iCommand - iCommands + 1;
	// A melee hold releases its whole window as one batch. That is not a tickbase shift:
	// recording it as a fix is what makes AdjustTickbase rewrite m_nTickBase and move the
	// player. Skip the fix machinery for this batch entirely.
	const bool bMeleeBatch = MeleeHoldReleasedThisTick();
	// Fake lag is pure delayed sending on a natural tickbase: no batch it releases is
	// ever a tick shift, so nothing it sends is recorded as a fix either.
	const bool bNoFix = bMeleeBatch || FakeLagOwnsStream();
	const bool bChanged = bNoFix ? false : RecordFix(iFirst, iCommands);
	if (bMeleeBatch)
		NoteMeleeBatch(iFirst, iCommand, iCommands);
	auto& tSent = m_aFixes[iFirst % MULTIPLAYER_BACKUP];
	if (tSent.m_iCommand == iFirst)
		tSent.m_bSent = true;

	if (!bNoFix && (bChanged || GroupStart(iFirst) < iFirst))
		I::Prediction->m_nCommandsPredicted = 0;
}

void CTicks::Recharge(CTFPlayer* pLocal)
{
	// A banked tick only exists so a shifter can spend it. With doubletap, warp and
	// the melee warps ALL off there is no consumer, and recharge then does nothing
	// but choke one tick to bank it and later release it as an extra command - a
	// tick shift with no feature behind it. That is the "doubletap with doubletap
	// off" people see: periodic extra-command sends, delayed movement and position
	// drift. Hold the bank at zero instead.
	{
		const bool bConsumer = Vars::Doubletap::Doubletap.Value || Vars::Doubletap::Warp.Value
			|| Vars::Aimbot::Melee::AutoWarp.Value || Vars::Aimbot::Melee::AutoTrickstab.Value
			|| (Vars::AutoPeek::Enabled.Value && (Vars::AutoPeek::Warp.Value && F::Misc.IsPeekReturning()
				|| F::PacketBuffer.ShouldWarpBack()) && !F::AntiCheatCompatibility.Active());
		// No consumer at all: no bank may exist, or recharge would choke/spend
		// ticks nobody asked for (the "doubletap with doubletap off" drift).
		if (!bConsumer)
		{
			m_bDoubletap = m_bWarp = false, m_eWarpOwner = EWarpOwner::None;
			m_bRecharge = m_bRechargeQueue = false;
			m_iDeficit = 0;
			m_iShiftedTicks = m_iShiftedGoal = 0;
			m_bShifted = false;
			return;
		}
		// The melee RC hold is pure packet delay, never a tick shift. While a hold
		// is actually OPEN the bank pauses - kept, not zeroed: zeroing it on every
		// primer open meant AutoWarp/DT could never finish charging in RC mode (a
		// primer opens ~20 ticks before contact and the planner needs >=14 banked
		// ticks to commit). Spending is separately gated on MeleeHoldActive /
		// FakeLagOwnsStream at the Warp/Doubletap sites, so a paused bank cannot
		// turn the hold window into a warp + recharge cycle.
		if (F::PacketBuffer.MeleeHoldActive())
		{
			m_bRecharge = m_bRechargeQueue = false;
			return;
		}
		// The RC primer forecast wants a window: stop choke-cycling to bank
		// ticks. PrimeMeleeHold requires chokedcommands == 0, and recharge
		// refill cycles held the stream dirty most ticks, starving stamps
		// (and destabilising charge tracking's tick counts). The bank keeps
		// its charge; charging resumes once the forecast clears.
		if (F::AimbotMelee.HoldWanted() && Vars::Fakelag::FakeLagBuffer.Value && Vars::Aimbot::Melee::ReverseCausality.Value)
		{
			m_bRecharge = m_bRechargeQueue = false;
			return;
		}
	}
	// Post-warp blackout: no recharge of any kind until enemy damage/kill
	// clears it or 7 ticks pass. The commit itself never reaches here (the
	// warp guard below returns first), so the hold strictly covers AFTER
	// release.
	if (m_iPostWarpHold > 0)
	{
		m_iPostWarpHold--;
		m_bRecharge = false;
		return;
	}
	// Sequence-active blackout: while a warp commit or a swing sequence is
	// live, nothing banks - no goal writes, no deficit payback - moving
	// bank/goal mid-sequence destabilizes the math the claim was built on.
	// Resumes after execution + damage, else 7 ticks past sequence end.
	{
		auto pSeqWeapon = H::Entities.GetWeapon();
		const bool bSeqActive = F::AutoTrickstab.IsCommitting()
			|| (pSeqWeapon && pSeqWeapon->m_flSmackTime() > 0.f)
			|| m_bDoubletap || m_bWarp;
		if (bSeqActive)
		{
			if (I::GlobalVars->tickcount - m_iSequenceEndTick > 7)
				m_iSequenceStartTick = I::GlobalVars->tickcount;
			m_iSequenceEndTick = I::GlobalVars->tickcount;
			m_bRecharge = false;
			return;
		}
		if (I::GlobalVars->tickcount - m_iSequenceEndTick <= 7
			&& m_iLastDamageTick < m_iSequenceStartTick)
		{
			m_bRecharge = false;
			return;
		}
	}
	// Do not advance passive recharge or consume the deficit while a shift
	// is executing; queued recharge is left intact for the next normal tick.
	if (m_bWarp || m_bDoubletap)
	{
		if (g_CombatTelemetry.IsCapturing())
			g_CombatTelemetry.LogEvent("SHIFT_RECHARGE_SUPPRESSED", std::format(
				"{{\"warp\":{},\"doubletap\":{},\"recharge\":{},\"queued\":{},\"deficit\":{},\"shift\":{},\"goal\":{}}}",
				m_bWarp ? 1 : 0, m_bDoubletap ? 1 : 0, m_bRecharge ? 1 : 0, m_bRechargeQueue ? 1 : 0,
				m_iDeficit, m_iShiftedTicks, m_iShiftedGoal));
		m_bRecharge = false;
		return;
	}
	if (!m_bGoalReached)
		return;

	m_bRecharge = false;
	bool bPassive = false;

	static float flPassiveTime = 0.f;
	flPassiveTime = std::max(flPassiveTime - TICK_INTERVAL, -TICK_INTERVAL);
	if (Vars::Doubletap::PassiveRecharge.Value && 0.f >= flPassiveTime)
	{
		bPassive = true;
		flPassiveTime += 1.f / Vars::Doubletap::PassiveRecharge.Value;
	}

	if (m_iDeficit)
	{
		bPassive = true;
		m_iDeficit--;
		m_iShiftedTicks--;
	}

	if (!Vars::Doubletap::RechargeTicks.Value && !bPassive && !m_bRechargeQueue
		|| m_iShiftedTicks >= m_iMaxShift)
		return;

	m_bRecharge = true;
	m_bRechargeQueue = false;
	m_iShiftedGoal = m_iShiftedTicks + 1;
}

static bool ShouldPeekWarp()
{
	return Vars::AutoPeek::Enabled.Value && (Vars::AutoPeek::Warp.Value && F::Misc.IsPeekReturning() || F::PacketBuffer.ShouldWarpBack()) && !F::AntiCheatCompatibility.Active();
}

static bool SecondaryReadyForDoubletap(CTFWeaponBase* pWeapon)
{
	if (!pWeapon)
		return true;
	const int iWeaponID = pWeapon->GetWeaponID();
	return (iWeaponID != TF_WEAPON_PIPEBOMBLAUNCHER && iWeaponID != TF_WEAPON_CANNON) || G::CanSecondaryAttack;
}

void CTicks::Warp()
{
	if (!m_bGoalReached)
		return;
	if (F::AimbotMelee.IsWarpActive() || F::AutoTrickstab.IsCommitting())
		return;

	m_bWarp = false;
	m_eWarpOwner = EWarpOwner::None;
	if (!m_bFinalTick || !CanSendMove(true))
		return;
	if (G::PrimaryWeaponType == EWeaponType::MELEE && F::AimbotMelee.IsChargeBusy())
		return;
	if (!Vars::Doubletap::Warp.Value && !ShouldPeekWarp()
		|| !m_iShiftedTicks || m_bDoubletap || m_bRecharge)
		return;

	m_bWarp = true;
	// A peek return still goes through here; it owns the roll it is returning
	// from, so it must not be treated as a foreign warper.
	m_eWarpOwner = ShouldPeekWarp() ? EWarpOwner::Peek : EWarpOwner::Generic;
	const int iShift = std::min(Vars::Doubletap::WarpRate.Value, std::max(std::min(m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - I::ClientState->chokedcommands, 0));
	m_iShiftedGoal = ReleaseGoal(iShift - 1);
}

int CTicks::ReleaseGoal(int iTicks)
{
	return std::max(m_iShiftedTicks - iTicks, 0);
}

void CTicks::HoldRecharge(int iTicks, int iSinceTick)
{
	// Damage already confirmed since the claim (e.g. stabbed mid-warp):
	// no blackout needed, recharge resumes immediately.
	if (m_iLastDamageTick >= iSinceTick)
		return;
	m_iPostWarpHold = std::max(m_iPostWarpHold, iTicks);
}

// Our damage ON an enemy (self-hits, enemy-on-us, teammate business all
// excluded): the confirm signal for post-warp recharge + damage stamp.
static bool TrickstabVictimIsFoe(IGameEvent* pEvent)
{
	auto pLocal = H::Entities.GetLocal();
	if (!pLocal || !pEvent)
		return false;
	if (I::EngineClient->GetPlayerForUserID(pEvent->GetInt("attacker")) != I::EngineClient->GetLocalPlayer())
		return false;
	auto pVictimEnt = I::ClientEntityList->GetClientEntity(I::EngineClient->GetPlayerForUserID(pEvent->GetInt("userid")));
	auto pVictim = pVictimEnt ? pVictimEnt->As<CTFPlayer>() : nullptr;
	if (!pVictim || pVictim == pLocal || pVictim->m_iTeamNum() == pLocal->m_iTeamNum())
		return false;
	return true;
}

void CTicks::OnEnemyDamage(IGameEvent* pEvent)
{
	if (!TrickstabVictimIsFoe(pEvent))
		return;
	m_iLastDamageTick = I::GlobalVars->tickcount;
	m_iPostWarpHold = 0;
}

void CTicks::OnEnemyKill(IGameEvent* pEvent)
{
	if (!TrickstabVictimIsFoe(pEvent))
		return;
	m_iLastDamageTick = I::GlobalVars->tickcount;
	m_iPostWarpHold = 0;
	// Kill spike: +4 bank NOW, clamped to max. Both ends shift together so the
	// bank-goal spread (an in-flight dump's remaining length) survives; max()
	// on the goal alone would collapse the spread and cancel the dump.
	m_iShiftedTicks = std::min(m_iShiftedTicks + 4, m_iMaxShift);
	m_iShiftedGoal = std::min(m_iShiftedGoal + 4, m_iMaxShift);
}

void CTicks::Doubletap(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	if (!m_bGoalReached)
		return;

	if (m_bDoubletap && m_iShiftedTicks != m_iShiftStart)
		return;
	if (!m_bFinalTick || !CanSendMove(true))
		return;
	if (!Vars::Doubletap::Doubletap.Value
		|| m_iWait || m_bWarp || m_bRecharge || F::AutoTrickstab.IsCommitting())
		return;
	// Melee doubletap has exactly one owner: CAimbotMelee's press site arms it on
	// the true swing tick. This send-tick-gated latch must not also write the goal
	// for melee - two writers desync the shift. Guns keep this path.
	if (G::PrimaryWeaponType == EWeaponType::MELEE)
		return;

	auto pWeapon = H::Entities.GetWeapon();
	if (!SecondaryReadyForDoubletap(pWeapon) || !CanShift(pWeapon))
		return;

	bool bAttacking = G::PrimaryWeaponType == EWeaponType::MELEE
		? (pCmd->buttons & IN_ATTACK) && F::AimbotMelee.m_bFiringSolution && pWeapon && pWeapon->m_flSmackTime() < 0.f
		: G::Attacking;
	if (!G::CanPrimaryAttack && !G::Reloading || !bAttacking && !m_bDoubletap || F::AutoRocketJump.IsRunning())
		return;

	m_bDoubletap = true;
	const int iShift = std::min(Vars::Doubletap::TickLimit.Value, std::max(std::min(m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - I::ClientState->chokedcommands, 0));
	m_iShiftedGoal = std::max(m_iShiftedTicks - iShift + 1, 0);
	if (Vars::Doubletap::AntiWarp.Value)
		m_bAntiWarp = pLocal->m_hGroundEntity() && !pLocal->InCond(TF_COND_SHIELD_CHARGE);
}

static Vec3 s_vVelocity = {};
static int s_iMaxTicks = 0;
void CTicks::AntiWarp(CTFPlayer* pLocal, float flYaw, float& flForwardMove, float& flSideMove, int iTicks)
{
	s_iMaxTicks = std::max(iTicks + 1, s_iMaxTicks);

	Vec3 vAngles; Math::VectorAngles(s_vVelocity, vAngles);
	vAngles.y = flYaw - vAngles.y;
	Vec3 vForward; Math::AngleVectors(vAngles, &vForward);
	vForward *= s_vVelocity.Length2D();

	if (iTicks > std::max(s_iMaxTicks - 8, 3))
		flForwardMove = -vForward.x, flSideMove = -vForward.y;
	else if (iTicks > 3)
		flForwardMove = flSideMove = 0.f;
	else
		flForwardMove = vForward.x, flSideMove = vForward.y;
}
void CTicks::AntiWarp(CTFPlayer* pLocal, float flYaw, float& flForwardMove, float& flSideMove)
{
	AntiWarp(pLocal, flYaw, flForwardMove, flSideMove, GetTicks());
}
void CTicks::AntiWarp(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	if (m_bAntiWarp)
		AntiWarp(pLocal, pCmd->viewangles.y, pCmd->forwardmove, pCmd->sidemove);
	else
	{
		s_vVelocity = pLocal->m_vecVelocity();
		s_iMaxTicks = 0;
	}
}

bool CTicks::ValidWeapon(CTFWeaponBase* pWeapon)
{
	switch (pWeapon->GetWeaponID())
	{
	case TF_WEAPON_PDA:
	case TF_WEAPON_PDA_ENGINEER_BUILD:
	case TF_WEAPON_PDA_ENGINEER_DESTROY:
	case TF_WEAPON_PDA_SPY:
	case TF_WEAPON_PDA_SPY_BUILD:
	case TF_WEAPON_BUILDER:
	case TF_WEAPON_INVIS:
	case TF_WEAPON_GRAPPLINGHOOK:
	case TF_WEAPON_JAR_MILK:
	case TF_WEAPON_LUNCHBOX:
	case TF_WEAPON_BUFF_ITEM:
	case TF_WEAPON_ROCKETPACK:
	case TF_WEAPON_JAR_GAS:
	case TF_WEAPON_LASER_POINTER:
	case TF_WEAPON_MEDIGUN:
	case TF_WEAPON_SNIPERRIFLE:
	case TF_WEAPON_SNIPERRIFLE_DECAP:
	case TF_WEAPON_SNIPERRIFLE_CLASSIC:
	case TF_WEAPON_COMPOUND_BOW:
	case TF_WEAPON_JAR:
		return false;
	}

	return true;
}

bool CTicks::SendMoveFunc()
{
	PERF_SCOPE("Ticks.SendMoveFunc");
	if (F::PacketBuffer.IsRollingActive())
	{
		if (!F::PacketBuffer.PrepareRollingSend())
		{
			G::SendPacket = false;
			g_CombatTelemetry.LogEvent("FAKEPEEK_ROLLING_PREPARE_FAILED", std::format(
				"{{\"lastOutgoing\":{},\"choked\":{},\"pending\":{}}}",
				I::ClientState->lastoutgoingcommand, I::ClientState->chokedcommands,
				F::PacketBuffer.RollingPendingCount()));
			return false;
		}

		const int nNewCommands = F::PacketBuffer.RollingSendCount();
		if (nNewCommands <= 0 || nNewCommands > MAX_NEW_COMMANDS
			|| I::ClientState->m_NetChannel->m_nChokedPackets != 0)
		{
			F::PacketBuffer.CancelPreparedRollingSend();
			G::SendPacket = false;
			return false;
		}

		CLC_Move moveMsg;
		byte data[4000];
		moveMsg.m_DataOut.StartWriting(data, sizeof(data));
		moveMsg.m_nNewCommands = nNewCommands;
		moveMsg.m_nBackupCommands = std::clamp(0, 2, MAX_BACKUP_COMMANDS);
		const int nNumCmds = moveMsg.m_nNewCommands + moveMsg.m_nBackupCommands;
		const int nNextCommandNr = I::ClientState->lastoutgoingcommand + nNewCommands;
		const int nFirstCommandNr = nNextCommandNr - nNumCmds + 1;

		bool bOk = true;
		for (int nFrom = -1, nTo = nFirstCommandNr; nTo <= nNextCommandNr; nTo++)
		{
			const bool bIsNewCmd = nTo >= nNextCommandNr - moveMsg.m_nNewCommands + 1;
			bOk = bOk && I::Client->WriteUsercmdDeltaToBuffer(&moveMsg.m_DataOut, nFrom, nTo, bIsNewCmd);
			nFrom = nTo;
		}
		if (!bOk || !I::ClientState->m_NetChannel->SendNetMsg(moveMsg))
		{
			F::PacketBuffer.CancelPreparedRollingSend();
			G::SendPacket = false;
			g_CombatTelemetry.LogEvent("FAKEPEEK_ROLLING_SERIALIZE_FAILED", std::format(
				"{{\"first\":{},\"last\":{},\"new\":{},\"serialized\":{}}}",
				nFirstCommandNr, nNextCommandNr, nNewCommands, bOk ? 1 : 0));
			return false;
		}

		const bool bIsBurst = nNewCommands > 1;
		if (bIsBurst)
			for (int i = 1; i < nNewCommands; ++i)
				I::ClientState->m_NetChannel->SetChoked();

		if (g_CombatTelemetry.IsCapturing())
		{
			std::string sCommands;
			for (int i = nFirstCommandNr; i <= nNextCommandNr; ++i)
			{
				const auto& tCmd = I::Input->m_pCommands[i % MULTIPLAYER_BACKUP];
				if (!sCommands.empty())
					sCommands += ',';
				sCommands += std::format(
					"{{\"seq\":{},\"cmd\":{},\"ctc\":{},\"btn\":{},\"ang\":[{:.2f},{:.2f}],\"move\":[{:.1f},{:.1f},{:.1f}]}}",
					i, tCmd.command_number, tCmd.tick_count, tCmd.buttons, tCmd.viewangles.x, tCmd.viewangles.y,
					tCmd.forwardmove, tCmd.sidemove, tCmd.upmove);
			}
			g_CombatTelemetry.LogEvent("FAKEPEEK_ROLLING_PACKET_STAGED", std::format(
				"{{\"first\":{},\"last\":{},\"new\":{},\"backup\":{},\"chokedHeader\":{},\"commands\":[{}]}}",
				nFirstCommandNr, nNextCommandNr, moveMsg.m_nNewCommands, moveMsg.m_nBackupCommands,
				I::ClientState->m_NetChannel->m_nChokedPackets, sCommands));
		}
		return true;
	}

	CLC_Move moveMsg;
	byte data[4000];
	moveMsg.m_DataOut.StartWriting(data, sizeof(data));

	int nCommands = 1 + I::ClientState->chokedcommands;
	moveMsg.m_nNewCommands = std::clamp(nCommands, 0, MAX_NEW_COMMANDS);
	int nExtraCommands = nCommands - moveMsg.m_nNewCommands;
	const bool bSuppressCommitBackups = F::PacketBuffer.SuppressBackupForNextMove();
	moveMsg.m_nBackupCommands = bSuppressCommitBackups
		? 0
		: std::clamp(nExtraCommands, 2, MAX_BACKUP_COMMANDS);

	int nNumCmds = moveMsg.m_nNewCommands + moveMsg.m_nBackupCommands;
	{
		const int iAllowedNewCommands = std::max(m_iMaxUsrCmdProcessTicks - m_iShiftedTicks, 0);
		const int iCmdCount = nNumCmds - 3;
		if (iCmdCount > iAllowedNewCommands)
		{
			SDK::Output("clc_Move", std::format("{:d} sent <{:d} | {:d}>, max was {:d}.", iCmdCount + 3, moveMsg.m_nNewCommands, moveMsg.m_nBackupCommands, iAllowedNewCommands).c_str(), { 255, 0, 0, 255 });
			m_iDeficit = iCmdCount - iAllowedNewCommands;
		}
	}

	bool bOk = true;
	const int nNextCommandNr = I::ClientState->lastoutgoingcommand + nCommands;
	const int nFirstCommandNr = nNextCommandNr - nNumCmds + 1;
	{
		for (int nFrom = -1, nTo = nFirstCommandNr; nTo <= nNextCommandNr; nTo++)
		{
			const bool bIsNewCmd = nTo >= nNextCommandNr - moveMsg.m_nNewCommands + 1;
			bOk = bOk && I::Client->WriteUsercmdDeltaToBuffer(&moveMsg.m_DataOut, nFrom, nTo, bIsNewCmd);
			nFrom = nTo;
		}
	}

	bool bQueued = false;
	if (bOk)
	{
		if (nExtraCommands)
			I::ClientState->m_NetChannel->m_nChokedPackets -= nExtraCommands;

		bQueued = I::ClientState->m_NetChannel->SendNetMsg(moveMsg);
	}

	if (g_CombatTelemetry.IsCapturing())
	{
		std::string sCommands;
		// Record the input slots after packet buffering, alongside the actual
		// serialized sequence range. Queuing a move does not prove server receipt.
		if (bOk)
			for (int i = std::max(nFirstCommandNr, 0); i <= nNextCommandNr; ++i)
			{
				const auto& tCmd = I::Input->m_pCommands[i % MULTIPLAYER_BACKUP];
				if (!sCommands.empty())
					sCommands += ',';
				sCommands += std::format(
					"{{\"seq\":{},\"cmd\":{},\"ctc\":{},\"btn\":{},\"ang\":[{:.2f},{:.2f}],\"move\":[{:.1f},{:.1f},{:.1f}]}}",
					i, tCmd.command_number, tCmd.tick_count, tCmd.buttons, tCmd.viewangles.x, tCmd.viewangles.y,
					tCmd.forwardmove, tCmd.sidemove, tCmd.upmove);
			}
		g_CombatTelemetry.LogEvent("MOVE_PACKET", std::format(
			"{{\"first\":{},\"last\":{},\"new\":{},\"backup\":{},\"extra\":{},\"netOut\":{},\"chokedHeader\":{},\"serialized\":{},\"queued\":{},\"ack\":{},\"serverTick\":{},\"commands\":[{}]}}",
			nFirstCommandNr, nNextCommandNr, moveMsg.m_nNewCommands, moveMsg.m_nBackupCommands,
			nExtraCommands, I::ClientState->m_NetChannel->m_nOutSequenceNr, I::ClientState->m_NetChannel->m_nChokedPackets,
			bOk ? 1 : 0, bQueued ? 1 : 0, I::ClientState->command_ack, I::ClientState->m_ClockDriftMgr.m_nServerTick, sCommands));
	}
	return bQueued;
}

bool CTicks::CanSendMove(bool bFinalTick)
{
	if (!I::ClientState->m_NetChannel || I::DemoPlayer->IsPlayingBack())
		return false;

	static auto host_limitlocal = H::ConVars.FindVar("host_limitlocal");
	if (I::ClientState->m_NetChannel->IsLoopback() && !host_limitlocal->GetInt())
		return true;

	return bFinalTick && PacketTime(true) >= I::ClientState->m_flNextCmdTime && I::ClientState->m_NetChannel->CanPacket();
}

void CTicks::MoveFunc(float accumulated_extra_samples, bool bFinalTick)
{
	PERF_SCOPE("Ticks.MoveFunc");
	m_iShiftedTicks--;
	if (m_iWait > 0)
		m_iWait--;

	if (!CanShift(H::Entities.GetWeapon()))
		m_iWait = -1;

	m_bGoalReached = bFinalTick && m_iShiftedTicks == m_iShiftedGoal;

	if (I::ClientState->m_nSignonState < SIGNONSTATE_CONNECTED || !S::Host_ShouldRun.Call<bool>())
		return;

	const bool bCanSendPacket = CanSendMove(bFinalTick);
	G::SendPacket = bCanSendPacket;

	if (I::DemoPlayer->IsPlayingBack())
	{
		if (!I::ClientState->ishltv && !I::ClientState->isreplay)
			return;

		G::SendPacket = false;
	}

	double net_time = *reinterpret_cast<double*>(U::Memory.RelToAbs(S::net_time(), 4));

	bool bMoveMessageQueued = false;
	if (I::ClientState->m_nSignonState == SIGNONSTATE_FULL)
	{
		int nNextCommandNr = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
		const bool bHold = F::PacketBuffer.MeleeHoldActive() || FakeLagOwnsStream();
		const bool bTickbaseFix = bHold
			? false
			: RecordFix(I::ClientState->lastoutgoingcommand + 1, I::ClientState->chokedcommands + 1);
		// The tickbase fix exists for doubletap/warp bursts. A melee hold chokes commands the
		// player's inputs never changed, so recording it as a fix makes AdjustTickbase
		// rewrite m_nTickBase during prediction - a real position change, not a packet edit.
		// Neither the fix nor the forced replay is allowed while the hold owns the choke.
		if (bTickbaseFix && I::ClientState->chokedcommands && !bHold)
			I::Prediction->m_nCommandsPredicted = 0;
		F::CreateMove.Run(nNextCommandNr, TICK_INTERVAL - accumulated_extra_samples);
		// A live FakePeek roll owns both the send decision and the ring layout.
		// A warp cannot outrank it by checking earlier: CreateMove above aborts
		// the roll whenever a warp that is not the peek's own takes ownership,
		// so by this point the two are mutually exclusive and rolling is simply
		// the remaining owner.
		const bool bRollingFakePeek = F::PacketBuffer.IsRollingActive();
		if (bRollingFakePeek)
			// The roll owns the release decision, including the over-choke cap, and it is
			// read inside SendMoveFunc's prepare/patch/serialise call. Nothing can modify a
			// command between "send it" and it leaving.
			G::SendPacket = bCanSendPacket && F::PacketBuffer.RollingShouldSend();
		else if (!bCanSendPacket)
			G::SendPacket = false;
		else if (I::ClientState->chokedcommands >= std::min(m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - 1)
			G::SendPacket = true;
		else if (m_bDoubletap || m_bWarp && ((G::Attacking != 1 && !F::PacketBuffer.HasPendingMeleeSwing()) || F::AimbotMelee.IsWarpActive()))
			G::SendPacket = bFinalTick && m_iShiftedTicks == m_iShiftedGoal;

		if (I::DemoRecorder->IsRecording())
			I::DemoRecorder->RecordUserInput(nNextCommandNr);

		CUserCmd* pMoveCmd = &I::Input->m_pCommands[nNextCommandNr % MULTIPLAYER_BACKUP];
		if (bRollingFakePeek)
		{
			// Keep the generated command in the local unsent window. Do not
			// call SetChoked here: those transport sequence holes would be
			// reported as packet loss before a corresponding header exists.
			F::PacketBuffer.Snapshot(pMoveCmd, false);
			I::ClientState->chokedcommands++;
			if (G::SendPacket)
				bMoveMessageQueued = SendMoveFunc();
		}
		else
		{
			if (G::SendPacket)
				F::PacketBuffer.Release(pMoveCmd, true);
			F::PacketBuffer.Snapshot(pMoveCmd, G::SendPacket);

			if (!G::SendPacket)
			{
				I::ClientState->m_NetChannel->SetChoked();
				I::ClientState->chokedcommands++;
			}
			else
				bMoveMessageQueued = SendMoveFunc();
		}
	}

	if (!G::SendPacket)
		return;

	if (I::ClientState->m_nSignonState == SIGNONSTATE_FULL)
	{
		if (I::ClientState->m_NetChannel->IsTimingOut() && !I::DemoPlayer->IsPlayingBack())
		{
			struct con_nprint_s
			{
				int		index;			// Row #
				float	time_to_live;	// # of seconds before it disappears. -1 means to display for 1 frame then go away.
				float	color[3];		// RGB colors ( 0.0 -> 1.0 scale )
				bool	fixed_width_font;
			} np;

			np.time_to_live = 1.f;
			np.index = 2;
			np.fixed_width_font = false;
			np.color[0] = 1.f;
			np.color[1] = 0.2f;
			np.color[2] = 0.2f;

			float flTimeOut = I::ClientState->m_NetChannel->GetTimeoutSeconds();
			float flRemainingTime = flTimeOut - I::ClientState->m_NetChannel->GetTimeSinceLastReceived();
			S::Con_NXPrintf.Call<void>(&np, "WARNING:  Connection Problem"); np.index = 3;
			S::Con_NXPrintf.Call<void>(&np, "Auto-disconnect in %.1f seconds", flRemainingTime);

			I::ClientState->ForceFullUpdate();
		}

		float host_frametime_unbounded = *reinterpret_cast<float*>(U::Memory.RelToAbs(S::host_frametime_unbounded(), 4));
		float host_frametime_stddeviation = *reinterpret_cast<float*>(U::Memory.RelToAbs(S::host_frametime_stddeviation(), 4));

		NET_Tick tickMsg(I::ClientState->m_nDeltaTick, host_frametime_unbounded, host_frametime_stddeviation);
		I::ClientState->m_NetChannel->SendNetMsg(tickMsg);
	}

	const bool bRollingSend = F::PacketBuffer.IsRollingActive();
	const int iCommands = bRollingSend
		? F::PacketBuffer.RollingSendCount()
		: I::ClientState->chokedcommands + 1;
	I::ClientState->lastoutgoingcommand = I::ClientState->m_NetChannel->SendDatagram(NULL);
	I::ClientState->chokedcommands = 0;
	if (I::ClientState->m_nSignonState == SIGNONSTATE_FULL)
		OnMoveSent(I::ClientState->lastoutgoingcommand, iCommands);
	if (bRollingSend)
	{
		F::PacketBuffer.ConfirmRollingSend();
		I::ClientState->chokedcommands = F::PacketBuffer.RollingPendingCount();
	}
	else if (I::ClientState->m_nSignonState == SIGNONSTATE_FULL && bMoveMessageQueued
		&& F::PacketBuffer.SuppressBackupForNextMove())
		F::PacketBuffer.ConfirmPostCommitMove();

	static auto cl_cmdrate = H::ConVars.FindVar("cl_cmdrate");
	if (I::ClientState->m_nSignonState == SIGNONSTATE_FULL)
	{
		float flCommandInterval = 1.0f / cl_cmdrate->GetFloat();
		float flMaxDelta = std::min(TICK_INTERVAL, flCommandInterval);
		float flDelta = std::clamp((float)(net_time - I::ClientState->m_flNextCmdTime), 0.0f, flMaxDelta);
		I::ClientState->m_flNextCmdTime = net_time + flCommandInterval - flDelta;
	}
	else
		I::ClientState->m_flNextCmdTime = net_time + 0.2f;
}

void CTicks::Move(float accumulated_extra_samples, bool bFinalTick)
{
	m_bFinalTick = bFinalTick;
	m_iSendTick++;
	m_dSendClock = m_iLastSendTick < 0 ? ClockNow() : m_dLastSendClock + (m_iSendTick - m_iLastSendTick);

	MoveManage();

	// Reserve one ring slot for the next release/commit command. If the
	// channel cannot send yet, wait rather than overfilling the 15-command
	// window and losing an unsent path entry.
	if (F::PacketBuffer.IsRollingActive()
		&& F::PacketBuffer.RollingPendingCount() >= F::PacketBuffer.RollingDepth()
		&& !CanSendMove(bFinalTick))
		return;

	m_iShiftedTicks = std::min(m_iShiftedTicks, m_iMaxShift);
	m_iShiftedTicks = std::max(m_iShiftedTicks, 0) + 1;

	m_iShiftedGoal = std::clamp(m_iShiftedGoal, 0, m_iMaxShift);
	if (m_iShiftedTicks > m_iShiftedGoal) // normal use/doubletap/teleport
	{
		if (m_bGoalReached)
		{
			m_iShiftStart = m_iShiftedTicks - 1;
			m_bShifted = false;
		}

		int iAvailable = std::max(std::min(m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - I::ClientState->chokedcommands, 0);
		if (!CanSendMove(bFinalTick))
			iAvailable = std::max(iAvailable - 1, 0);
		int iMade = 0;
		while (m_iShiftedTicks > m_iShiftedGoal && iMade < iAvailable)
		{
			m_bShifted |= m_iShiftedTicks - 1 != m_iShiftedGoal;
			const bool bLast = iMade + 1 == iAvailable || m_iShiftedTicks - 1 == m_iShiftedGoal;
			MoveFunc(accumulated_extra_samples, bFinalTick && bLast);
			iMade++;
		}

		m_bGoalReached = m_iShiftedTicks == m_iShiftedGoal
			&& (!(m_bDoubletap || m_bWarp) || !I::ClientState->chokedcommands);
		if (m_bGoalReached)
		{
			m_bAntiWarp = m_bTimingUnsure = false;
			if (m_bWarp)
				m_iDeficit = 0;

			m_bDoubletap = m_bWarp = false;
			m_eWarpOwner = EWarpOwner::None;
		}
	}
	else // else recharge, run once if we have any choked ticks
	{
		if (I::ClientState->chokedcommands
			&& I::ClientState->chokedcommands < std::min(m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - !CanSendMove(bFinalTick))
			MoveFunc(accumulated_extra_samples, bFinalTick);
	}

	// Tickbase watcher: with doubletap/warp/fakelag all off nothing should ever
	// bank more than one command. Log any burst state so the owner is named
	// instead of guessed (always on, not gated on a capture session).
	if (!g_CombatTelemetry.IsCapturing() && (m_iShiftedTicks >= 6 || m_bWarp || m_bDoubletap))
	{
		static int s_iLastBurstLog = -1000;
		const int iTick = I::GlobalVars ? I::GlobalVars->tickcount : 0;
		if (iTick - s_iLastBurstLog >= 8)
		{
			s_iLastBurstLog = iTick;
			g_CombatTelemetry.LogEvent("SHIFT_BURST", std::format(
				"{{\"shift\":{},\"goal\":{},\"shiftStart\":{},\"choke\":{},\"send\":{},\"dt\":{},\"warp\":{},\"recharge\":{},\"owner\":{},\"shifted\":{},\"max\":{},\"cmd\":{}}}",
				m_iShiftedTicks, m_iShiftedGoal, m_iShiftStart, I::ClientState->chokedcommands,
				G::SendPacket ? 1 : 0, m_bDoubletap ? 1 : 0, m_bWarp ? 1 : 0, m_bRecharge ? 1 : 0,
				static_cast<int>(m_eWarpOwner), m_bShifted ? 1 : 0, m_iMaxUsrCmdProcessTicks, m_iSendTick));
		}
	}
}

void CTicks::MoveManage()
{
	PERF_SCOPE("Ticks.MoveManage");
	auto pLocal = H::Entities.GetLocal();
	if (!pLocal)
		return;

	static auto sv_maxusrcmdprocessticks = H::ConVars.FindVar("sv_maxusrcmdprocessticks");
	m_iMaxUsrCmdProcessTicks = sv_maxusrcmdprocessticks->GetInt();
	if (m_iMaxUsrCmdProcessTicks <= 0)
		m_iMaxUsrCmdProcessTicks = MAX_COMMANDS;
	if (F::AntiCheatCompatibility.Active())
		m_iMaxUsrCmdProcessTicks = std::min(m_iMaxUsrCmdProcessTicks, 8);
	m_iMaxShift = std::max(std::min({ m_iMaxUsrCmdProcessTicks - (F::AntiAim.YawOn() ? F::AntiAim.AntiAimTicks() : 0), Vars::Doubletap::RechargeLimit.Value, MAX_COMMANDS }), 1);

	if (!F::PacketBuffer.IsRollingActive())
	{
		Recharge(pLocal);
		// A melee RC hold is a packet delay, not a warp. Never let the warp consumer
		// start a shift while the hold owns the stream, or while fake lag buffer is
		// on at all: fake lag delays each tick by the set amount and nothing more.
		if (!F::PacketBuffer.MeleeHoldActive() && !FakeLagOwnsStream())
			Warp();
	}

	if (!m_bRecharge)
		m_iWait = std::max(m_iWait, 0);
	if (auto pWeapon = H::Entities.GetWeapon(); !pWeapon || !ValidWeapon(pWeapon))
		m_iWait = -1;
}

void CTicks::CreateMove(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	if (!F::PacketBuffer.IsRollingActive() && !FakeLagOwnsStream())
		Doubletap(pLocal, pCmd);
	if (G::Attacking && pWeapon && pWeapon->GetWeaponID() != TF_WEAPON_PIPEBOMBLAUNCHER && pWeapon->GetWeaponID() != TF_WEAPON_CANNON)
		m_iWait = Vars::Doubletap::TickLimit.Value;
	const bool bPeekWarp = !FakeLagOwnsStream() && ShouldPeekWarp();
	if (bPeekWarp && m_bFinalTick && CanSendMove(true) && !m_bDoubletap && !m_bRecharge && !m_bWarp && m_iShiftedTicks > 0)
	{
		m_bWarp = true;
		m_eWarpOwner = EWarpOwner::Peek;
		const int iShift = std::min(Vars::Doubletap::WarpRate.Value, std::max(std::min(m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - I::ClientState->chokedcommands, 0));
		m_iShiftedGoal = std::max(m_iShiftedTicks - iShift + 1, 0);
	}
	else if (m_bWarp && !Vars::Doubletap::Warp.Value && !bPeekWarp && !F::AimbotMelee.IsWarpActive() && !F::AutoTrickstab.IsCommitting())
		m_iShiftedGoal = m_iShiftedTicks;
	const bool bTrickstabStab = F::AutoTrickstab.IsCommitting() && G::Attacking == 1;
	if (bTrickstabStab)
	{
		m_bWarp = false;
		m_eWarpOwner = EWarpOwner::None;
		m_iShiftedGoal = m_iShiftedTicks;
	}
	// A warp that is not the peek's own needs the command stream to itself: a
	// FakePeek roll rewrites the ring's release order, so the two cannot
	// coexist. Ownership is declared by whoever set m_bWarp, so this cannot
	// drift out of date the way a whitelist of known warpers does.
	if (m_bWarp && m_eWarpOwner != EWarpOwner::Peek && F::PacketBuffer.IsRollingActive())
		F::PacketBuffer.AbortRollingForWarp();
	if (!F::PacketBuffer.IsRollingActive() && !FakeLagOwnsStream())
		AntiWarp(pLocal, pCmd);
	ManagePacket(pCmd);
	if (bTrickstabStab && CanSendMove(m_bFinalTick))
		G::SendPacket = true;

	SaveShootPos(pLocal);
	SaveShootAngle(pCmd);

	if (m_bDoubletap && m_iShiftedTicks == m_iShiftStart && pWeapon && pWeapon->IsInReload())
		m_bTimingUnsure = true;
}

void CTicks::ManagePacket(CUserCmd* pCmd)
{
	if (F::PacketBuffer.IsRollingActive())
		return;
	// The melee hold owns the send decision while it is open: it must be able to hold a
	// command (no send) and to release on the tick it is due, before any other branch here
	// forces a send. It can never starve the stream - it aborts and sends when stale.
	if (F::PacketBuffer.MeleeHoldActive())
	{
		F::PacketBuffer.RunMeleeHold(pCmd, &G::SendPacket);
		if (!G::SendPacket)
			return;
	}
	if (!m_bDoubletap && !m_bWarp)
	{
		static bool bWasSet = false;
		// A melee swing may never ride the psilent choke. Held commands leave as ONE
		// burst when the choke cap trips (CanChoke -> chokedcommands >= max-1), and the
		// server then advances curtime by the whole run in a single tick: the 13-command
		// smack windup is consumed at once, so the hit lands on the release tick instead
		// of 13 ticks after the press. That is the "it charges 13-14 ticks, then I deal
		// damage" behaviour, and it is NOT the packet buffer (Fake lag buffer off holds
		// nothing); it is silent aim holding the packet. A swing leaves on its own tick.
		auto pWeaponNow = H::Entities.GetWeapon();
		// Melee NEVER chokes. Any held command is a deferred press: the choke bar fills
		// to the 14-command cap, then the whole run leaves in one packet and the server
		// consumes the 13-tick smack windup inside a single frame - the swing lands on
		// the release tick instead of 13 ticks after the press. That is the "it charges
		// 13-14, then it hits" behaviour, and it is silent aim holding the packet, not
		// the buffer (Fake lag buffer off holds nothing). The psilent choke is a hitscan
		// angle-hiding device; a melee swing needs its angle and its tick to leave on
		// time, so the melee slot sends every command.
		const bool bMeleeSlot = pWeaponNow && pWeaponNow->GetSlot() == SLOT_MELEE;
		bool bCanChoke = CanChoke(true); // failsafe
		if (bMeleeSlot)
			G::SendPacket = true, bWasSet = false;
		else if (G::PSilentAngles && bCanChoke)
			G::SendPacket = false, bWasSet = true;
		else if (bWasSet || !bCanChoke)
			G::SendPacket = true, bWasSet = false;

		bool bShouldShift = m_iShiftedTicks && m_iShiftedTicks + I::ClientState->chokedcommands >= m_iMaxUsrCmdProcessTicks;
		if (!G::SendPacket && bShouldShift)
			m_iShiftedGoal = std::max(m_iShiftedGoal - 1, 0);
	}
	else
	{
		if (m_bWarp && G::Attacking == 1 && !F::AimbotMelee.IsWarpActive())
		{
			G::SendPacket = true;
			return;
		}

		G::SendPacket = m_iShiftedGoal == m_iShiftedTicks;
		if (I::ClientState->chokedcommands >= std::min(m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - 1) // prevent overchoking
			G::SendPacket = true;
	}
}

void CTicks::Start(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	Vec2 vOriginalMove; int iOriginalButtons;
	const bool bChargingNow = pLocal->InCond(TF_COND_SHIELD_CHARGE);
	if (m_bPredictAntiwarp = !F::PacketBuffer.IsRollingActive() && !bChargingNow
		&& (m_bAntiWarp || GetTicks(H::Entities.GetWeapon()) && Vars::Doubletap::AntiWarp.Value && pLocal->m_hGroundEntity()))
	{
		vOriginalMove = { pCmd->forwardmove, pCmd->sidemove };
		iOriginalButtons = pCmd->buttons;

		AntiWarp(pLocal, pCmd->viewangles.y, pCmd->forwardmove, pCmd->sidemove);
	}

	F::EnginePrediction.Start(pLocal, pCmd);

	if (m_bPredictAntiwarp)
	{
		pCmd->forwardmove = vOriginalMove.x, pCmd->sidemove = vOriginalMove.y;
		pCmd->buttons = iOriginalButtons;
	}
}

void CTicks::End(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	if (m_bPredictAntiwarp && !m_bAntiWarp && !G::Attacking)
	{
		F::EnginePrediction.End(pLocal, pCmd);
		F::EnginePrediction.Start(pLocal, pCmd);
	}
}

bool CTicks::CanChoke(bool bCanShift, int iMaxTicks)
{
	bool bCanChoke = I::ClientState->chokedcommands < std::min(m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - 1;
	if (bCanChoke && !bCanShift)
		bCanChoke = m_iShiftedTicks + I::ClientState->chokedcommands < iMaxTicks;
	return bCanChoke;
}
bool CTicks::CanChoke(bool bCanShift)
{
	return CanChoke(bCanShift, m_iMaxUsrCmdProcessTicks);
}

int CTicks::GetTicks(CTFWeaponBase* pWeapon)
{
	if (m_bDoubletap && m_iShiftedGoal < m_iShiftedTicks)
		return m_iShiftedTicks - m_iShiftedGoal;

	if (!Vars::Doubletap::Doubletap.Value
		|| m_iWait || m_bWarp || m_bRecharge || F::AutoRocketJump.IsRunning()
		|| pWeapon && !G::CanPrimaryAttack && !G::Reloading)
		return 0;

	if (!m_bFinalTick || !CanSendMove(true) || !SecondaryReadyForDoubletap(pWeapon) || !CanShift(pWeapon))
		return 0;

	return std::max(std::min({ Vars::Doubletap::TickLimit.Value - 1, m_iShiftedTicks, m_iMaxShift, m_iMaxUsrCmdProcessTicks - I::ClientState->chokedcommands - 1, MAX_COMMANDS - I::ClientState->chokedcommands - 1 }), 0);
}

bool CTicks::CanShift(CTFWeaponBase* pWeapon)
{
	const int iTicks = std::min({ m_iShiftedTicks + 1, m_iMaxUsrCmdProcessTicks, MAX_COMMANDS });
	return iTicks >= std::min(Vars::Doubletap::TickLimit.Value, MAX_COMMANDS) || pWeapon && iTicks > 0 && GetShotsWithinPacket(pWeapon, iTicks) > 1;
}

int CTicks::GetShotsWithinPacket(CTFWeaponBase* pWeapon, int iTicks)
{
	iTicks = std::min({ m_iMaxShift + 1, iTicks, m_iMaxUsrCmdProcessTicks, MAX_COMMANDS });

	int iDelay = 1;
	switch (pWeapon->GetWeaponID())
	{
	case TF_WEAPON_MINIGUN:
	case TF_WEAPON_PIPEBOMBLAUNCHER:
	case TF_WEAPON_CANNON:
		iDelay = 2;
	}

	const int iFireTicks = static_cast<int>(std::ceilf(pWeapon->GetFireRate() / TICK_INTERVAL));
	if (iFireTicks <= 0)
		return 1;

	return 1 + (iTicks - iDelay) / iFireTicks;
}

void CTicks::SaveShootPos(CTFPlayer* pLocal)
{
	if (m_iShiftedTicks == m_iShiftStart)
		m_vShootPos = pLocal->GetShootPos();
}
Vec3 CTicks::GetShootPos()
{
	return m_vShootPos;
}

void CTicks::SaveShootAngle(CUserCmd* pCmd)
{
	static auto sv_maxusrcmdprocessticks_holdaim = H::ConVars.FindVar("sv_maxusrcmdprocessticks_holdaim");

	if (G::SendPacket)
		m_vShootAngle = std::nullopt;
	else if (!m_vShootAngle && G::Attacking == 1 && sv_maxusrcmdprocessticks_holdaim->GetBool())
		m_vShootAngle = pCmd->viewangles;
}
Vec3* CTicks::GetShootAngle()
{
	if (m_vShootAngle && I::ClientState->chokedcommands)
		return &m_vShootAngle.value();
	return nullptr;
}

bool CTicks::IsTimingUnsure()
{	// actually knowing when we'll shoot would be better than this, but this is fine for now
	return m_bTimingUnsure;
}

void CTicks::CacheDrawInfo(CTFPlayer* pLocal)
{
	if (!(Vars::Menu::Indicators.Value & Vars::Menu::IndicatorsEnum::Ticks) || !pLocal || !pLocal->IsAlive())
	{
		m_tDrawCache.Set({});
		return;
	}

	const int iAntiAimTicks = std::clamp(F::AntiAim.YawOn() ? F::AntiAim.AntiAimTicks() : 0, 0, std::max(m_iMaxUsrCmdProcessTicks, 0));
	const int iChokedTicks = std::max(I::ClientState->chokedcommands - iAntiAimTicks, 0);
	const int iMaxTicks = std::clamp(m_iMaxUsrCmdProcessTicks - iAntiAimTicks, 0, MAX_COMMANDS);
	m_tDrawCache.Set({ std::clamp(m_iShiftedTicks + iChokedTicks, 0, iMaxTicks), iMaxTicks, m_iWait != 0, true });
}

void CTicks::Draw()
{
	static float flCurrentProgress = 0.f;
	static IndicatorAnim_t tAnim;
	static std::shared_ptr<const DrawCache_t> s_pLastValidCache;

	const auto pCache = m_tDrawCache.Get();
	if (pCache->m_bValid)
		s_pLastValidCache = pCache;

	const bool bEnabled = (Vars::Menu::Indicators.Value & Vars::Menu::IndicatorsEnum::Ticks) != 0;
	const bool bVisible = bEnabled && I::EngineClient->IsInGame() && pCache->m_bValid;

	bool bOpening = true;
	const float flAnim = tAnim.Update(bVisible, bOpening);
	if (!tAnim.ShouldDraw(bVisible))
	{
		flCurrentProgress = 0.f;
		return;
	}

	const auto& tDraw = pCache->m_bValid ? *pCache : *s_pLastValidCache;
	const float flTargetProgress = tDraw.m_iMaxTicks > 0 ? static_cast<float>(tDraw.m_iTicks) / static_cast<float>(tDraw.m_iMaxTicks) : 0.f;
	flCurrentProgress = std::lerp(flCurrentProgress, flTargetProgress, std::clamp(ImGui::GetIO().DeltaTime * 10.f, 0.f, 1.f));
	if (std::abs(flCurrentProgress - flTargetProgress) < 0.001f)
		flCurrentProgress = flTargetProgress;

	const DragBox_t dtPos = Vars::Menu::TicksDisplay.Value;
	const float flPanelWidth = H::Draw.IndicatorScale(180.f, Scale_Round);
	const float flPanelHeight = H::Draw.IndicatorScale(29.f, Scale_Round);
	const ImVec2 vPanelPos =
	{
		static_cast<float>(dtPos.x) - flPanelWidth / 2.f,
		static_cast<float>(dtPos.y)
	};

	ImDrawList* pDrawList = ImGui::GetBackgroundDrawList();
	const int iVtxStart = pDrawList->VtxBuffer.Size;
	const int iCmdStart = pDrawList->CmdBuffer.Size;

	DrawIndicatorPanel(
		pDrawList,
		vPanelPos,
		flPanelWidth,
		flPanelHeight,
		"Ticks",
		std::format("{} / {}", tDraw.m_iTicks, tDraw.m_iMaxTicks).c_str(),
		Vars::Menu::Theme::Active.Value,
		Vars::Menu::Theme::Active.Value,
		tDraw.m_bWait ? Color_t(255, 150, 0, 255) : Color_t(0, 255, 100, 255),
		flCurrentProgress,
		tDraw.m_bWait,
		"Not Ready");

	TransformIndicatorVertices(pDrawList, iVtxStart, pDrawList->VtxBuffer.Size, iCmdStart, pDrawList->CmdBuffer.Size, flAnim, bOpening, ImGui::GetIO().DisplaySize);
}
