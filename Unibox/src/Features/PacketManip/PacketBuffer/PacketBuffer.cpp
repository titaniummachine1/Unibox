#include "PacketBuffer.h"

#include "../PacketTiming.h"
#include "../../Ticks/Ticks.h"
#include "../../Aimbot/AimbotMelee/AutoTrickstab.h"
#include "../../Aimbot/AimbotMelee/MeleeReach.h"
#include "../../Aimbot/AimbotMelee/MeleeTiming.h"
#include "../../AntiCheatCompatibility/AntiCheatCompatibility.h"
#include "../../CritHack/CritHack.h"
#include "../../Aimbot/AimbotMelee/CombatTelemetry.h"
#include "../../Aimbot/AimbotHitscan/AimbotHitscan.h"
#include "../../Simulation/MovementSimulation/MovementSimulation.h"
#include "../../Createmove/CommandMovement.h"
#include "../../../Utils/Profiler/Profiler.h"
#include "FakePeekCapture.h"
#include "FakePeekPlan.h"
#include "FakePeekSteering.h"
#include "FakePeekWall.h"

static constexpr int NewCommandChokeLimitFor(int iServerLimit)
{
	return std::max(std::min(iServerLimit, MAX_NEW_COMMANDS) - 1, 0);
}
static_assert(NewCommandChokeLimitFor(24) == 14);
static_assert(NewCommandChokeLimitFor(8) == 7);
static_assert(NewCommandChokeLimitFor(1) == 0);

static constexpr bool BufferedSwingFitsFor(int iServerLimit, int iChoked, int iRun, int iOffset)
{
	const int iCap = NewCommandChokeLimitFor(iServerLimit);
	return iOffset > 0 && iChoked >= iOffset && iRun >= iOffset
		&& iChoked <= iCap && iRun <= iCap;
}
static_assert(BufferedSwingFitsFor(24, 13, 13, 13));
static_assert(BufferedSwingFitsFor(24, 14, 14, 14));
static_assert(!BufferedSwingFitsFor(24, 15, 15, 13));
static_assert(!BufferedSwingFitsFor(8, 8, 8, 7));

static int FakePeekChokeLimit()
{
	// Backup commands are replayed only for packet loss, not as normal new
	// movement. Leave room for the current command in the 15-command packet.
	return NewCommandChokeLimitFor(F::Ticks.m_iMaxUsrCmdProcessTicks);
}

namespace
{
	struct FakePeekCaptureSlot_t
	{
		int m_iSequence = 0;
		MoveStorage m_tMove = {};
	};
	std::array<FakePeekCaptureSlot_t, MULTIPLAYER_BACKUP> s_aFakePeekCaptures = {};
}

void FakePeekCaptureBeforePrediction(CTFPlayer* pLocal, int iSequence)
{
	if (iSequence <= 0)
		return;
	auto& tSlot = s_aFakePeekCaptures[iSequence % MULTIPLAYER_BACKUP];
	tSlot.m_iSequence = 0;
	if (!Vars::AutoPeek::Enabled.Value || !Vars::AutoPeek::FakePeek.Value
		|| !pLocal || !pLocal->IsAlive() || !pLocal->m_hGroundEntity()
		|| pLocal->m_vecVelocity().Length2D() > 5.f
		|| F::Ticks.m_bWarp || F::Ticks.m_bDoubletap)
		return;
	PERF_SCOPE("FakePeek.Capture");
	MoveStorage tMove = {};
	if (!F::MoveSim.Initialize(pLocal, tMove, false, false, false) || tMove.m_bFailed)
		return;
	tSlot.m_tMove = std::move(tMove);
	tSlot.m_iSequence = iSequence;
}

bool FakePeekGetCapture(int iSequence, MoveStorage& tMove)
{
	if (iSequence <= 0)
		return false;
	const auto& tSlot = s_aFakePeekCaptures[iSequence % MULTIPLAYER_BACKUP];
	if (tSlot.m_iSequence != iSequence)
		return false;
	tMove = tSlot.m_tMove;
	return true;
}

// The peek's simulated end state. AutoTrickstab's engine step (SetupMove ->
// ProcessMovement -> FinishMove, with the real tick_count and a full state
// save/restore) is the faithful way to advance a command, so the peek reuses it
// instead of approximating physics: the server will run exactly this movement.
bool MeleeEngineBegin(CTFPlayer* pLocal, int iSequence);
void MeleeEngineEnd(CTFPlayer* pLocal);
bool MeleeEngineStep(CTFPlayer* pLocal, MoveStorage& tStorage, int iSequence, int iStep, bool bPath, int iButtonsOverride = -1);

// Pre-command state captured when the roll starts; the rewritten window is
// simulated from here. File-static like the other caches in this file.
static MoveStorage s_tRollingAnchor = {};

CPacketBuffer::RollingDebug_t CPacketBuffer::GetRollingDebug(CTFPlayer* pLocal) const
{
	RollingDebug_t tDebug = {};
	tDebug.m_bActive = m_tRollingWindow.Active();
	tDebug.m_iPending = static_cast<int>(m_tRollingWindow.Size());
	tDebug.m_iDepth = m_iRollingDepth;
	tDebug.m_iLastReleased = m_tRollingWindow.LastReleased();
	tDebug.m_vAnchorOrigin = m_vPeekPivot;
	if (pLocal)
		tDebug.m_vLocalOrigin = pLocal->m_vecOrigin();

	// What the server actually has: the predicted origin of the last RELEASED
	// command. Everything still in the window is local-only, which is exactly why
	// the peek is invisible while the roll is healthy.
	if (tDebug.m_iLastReleased > 0)
	{
		MoveStorage tMove = {};
		if (FakePeekGetCapture(tDebug.m_iLastReleased, tMove))
		{
			tDebug.m_vServerOrigin = tMove.m_MoveData.m_vecAbsOrigin;
			tDebug.m_bServerValid = true;
		}
	}
	return tDebug;
}

// Build a candidate for one side, beginning at the caller's saved pre-command
// state. This is geometry only: it does not schedule scope, shoot, modify
// buffered commands or prove that the server will accept or reproduce it.
bool FakePeekBuildGeometryPlan(CTFPlayer* pLocal, CTFWeaponBase* pWeapon,
	const CUserCmd* pCmd, const MoveStorage& tAnchor, const Vec3& vEyeOffset,
	int iSide, int iMaxTicks, FakePeekGeometryPlan_t& tPlan)
{
	PERF_SCOPE("FakePeek.PlanSide");
	tPlan = {};
	if (!pLocal || !pWeapon || !pCmd || tAnchor.m_pPlayer != pLocal || tAnchor.m_bFailed
		|| !tAnchor.m_bOnGround || tAnchor.m_bCharging || tAnchor.m_iWaterLevel > 1
		|| (iSide != -1 && iSide != 1))
		return false;
	iMaxTicks = std::clamp(iMaxTicks, 0, MAX_NEW_COMMANDS);

	Vec3 vForward, vRight;
	Math::AngleVectors({ 0.f, pCmd->viewangles.y, 0.f }, &vForward, &vRight);
	Vec3 vWish = vRight * float(iSide);
	vWish.z = 0.f;
	if (vWish.Length2D() < 1e-5f)
		return false;
	vWish /= vWish.Length2D();

	// The Lua restarts when a glancing wall changes the direction; keep this
	// bounded and use the real movement simulator instead of its fixed speed.
	for (int iAttempt = 0; iAttempt < 3; ++iAttempt)
	{
		MoveStorage tMove = tAnchor;
		tMove.m_iCacheSlot = -1;
		tMove.m_tGround = tMove.m_tAir = { MoveModelEnum::Input };
		tMove.m_iHopTicks = -1;
		tMove.m_bBunnyHop = false;
		tMove.m_vPath.clear();
		auto& mv = tMove.m_MoveData;
		mv.m_vecViewAngles = { 0.f, pCmd->viewangles.y, 0.f };
		tMove.m_flViewYaw = pCmd->viewangles.y;
		tPlan = {};
		bool bRestart = false;

		for (int i = 0; i < iMaxTicks; ++i)
		{
			// Probe above step height, as in the Lua, so climbable edges are
			// left to the movement simulator rather than treated as walls.
			const Vec3 vFrom = mv.m_vecAbsOrigin + Vec3(0.f, 0.f, tMove.m_tPhysics.m_flStepSize);
			const float flProbe = std::max(mv.m_flMaxSpeed, 0.f) * TICK_INTERVAL;
			CGameTrace tTrace = {};
			CTraceFilterWorldAndPropsOnly tFilter(pLocal);
			SDK::TraceHull(vFrom, vFrom + vWish * flProbe, tMove.m_vMins, tMove.m_vMaxs,
				MASK_PLAYERSOLID, &tFilter, &tTrace);
			if (tTrace.startsolid || tTrace.allsolid)
				return false;
			if (tTrace.fraction < 1.f && std::fabs(tTrace.plane.normal.z) < 0.7f)
			{
				FakePeekDirection2D tAligned = {};
				if (!FakePeekAlignWall({ vWish.x, vWish.y },
					{ tTrace.plane.normal.x, tTrace.plane.normal.y }, tAligned))
					return false;
				const Vec3 vAligned(tAligned.x, tAligned.y, 0.f);
				if ((vAligned - vWish).Length2D() > 1e-4f)
				{
					vWish = vAligned;
					bRestart = true;
					break;
				}
			}

			mv.m_flForwardMove = vWish.Dot(vForward) * 450.f;
			mv.m_flSideMove = vWish.Dot(vRight) * 450.f;
			mv.m_flUpMove = 0.f;
			const Vec3 vBefore = mv.m_vecAbsOrigin;
			F::MoveSim.RunTick(tMove, false);
			if (tMove.m_bFailed || !tMove.m_bOnGround || mv.m_vecAbsOrigin.DistTo2D(vBefore) < 1e-4f)
				return false;
			if (mv.m_vecAbsOrigin.DistTo2D(tAnchor.m_MoveData.m_vecAbsOrigin) > Vars::AutoPeek::FakePeekWindow.Value)
				return false;
			tPlan.m_aSteps[tPlan.m_iSteps++] = {
				mv.m_vecAbsOrigin, mv.m_flForwardMove, mv.m_flSideMove,
				vForward * mv.m_flForwardMove + vRight * mv.m_flSideMove
			};

			Target_t tTarget = {};
			bool bHit = false;
			{
				PERF_SCOPE("FakePeek.TargetQuery");
				bHit = F::AimbotHitscan.FindTargetFrom(pLocal, pWeapon, pCmd, mv.m_vecAbsOrigin + vEyeOffset, tTarget);
			}
			if (bHit)
			{
				tPlan.m_iTarget = tTarget.m_pEntity->entindex();
				tPlan.m_iHitbox = tTarget.m_nAimedHitbox;
				tPlan.m_vAim = tTarget.m_vAngleTo;
				tPlan.m_bBacktrack = tTarget.m_bBacktrack && tTarget.m_pRecord;
				if (tPlan.m_bBacktrack)
					tPlan.m_flTargetSimTime = tTarget.m_pRecord->m_flSimTime;
				return true;
			}
		}
		if (!bRestart)
			break;
	}
	return false;
}

bool FakePeekApplyPlanStep(CUserCmd* pCmd, const FakePeekPlanStep_t& tStep)
{
	if (!pCmd)
		return false;
	float flForward, flSide;
	if (!FakePeekProjectMovement(pCmd->viewangles.y, tStep.m_vWorldMove.x, tStep.m_vWorldMove.y, flForward, flSide))
		return false;
	pCmd->forwardmove = flForward;
	pCmd->sidemove = flSide;
	pCmd->upmove = 0.f;
	pCmd->buttons &= ~(IN_JUMP | IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT);
	if (pCmd->forwardmove > 1.f) pCmd->buttons |= IN_FORWARD;
	else if (pCmd->forwardmove < -1.f) pCmd->buttons |= IN_BACK;
	if (pCmd->sidemove > 1.f) pCmd->buttons |= IN_MOVERIGHT;
	else if (pCmd->sidemove < -1.f) pCmd->buttons |= IN_MOVELEFT;
	return true;
}

// Preview remains separate from committing a shot: this is the state before
// the current command, not yet the state before the oldest unsent command.
static void PreviewFakePeek(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, const CUserCmd* pCmd)
{
	if (!pLocal || !pLocal->IsAlive() || !pWeapon || !pCmd
		|| G::PrimaryWeaponType != EWeaponType::HITSCAN
		|| !pLocal->m_hGroundEntity() || pLocal->m_vecVelocity().Length2D() > 5.f
		|| F::Ticks.m_bWarp || F::Ticks.m_bDoubletap)
		return;

	const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
	// This throttle affects the visual preview only, not shot validation.
	// Large mouse movements refresh sooner, but still cap the work rate.
	static int iLastSequence = 0;
	static Vec3 vLastView = {};
	const Vec3 vView = G::OriginalCmd.viewangles;
	const bool bViewChanged = std::fabs(std::remainder(vView.y - vLastView.y, 360.f)) >= 4.f
		|| std::fabs(vView.x - vLastView.x) >= 4.f;
	const int iPreviewInterval = bViewChanged ? 2 : 3;
	if (iLastSequence > 0 && iSequence >= iLastSequence && iSequence - iLastSequence < iPreviewInterval)
		return;
	iLastSequence = iSequence;
	vLastView = vView;

	PERF_SCOPE("FakePeek.Preview");
	MoveStorage tAnchor = {};
	if (!FakePeekGetCapture(iSequence, tAnchor) || tAnchor.m_pPlayer != pLocal || tAnchor.m_bFailed)
		return;

	// OriginalCmd is captured before aimbot/anti-aim changes. Mouse yaw
	// therefore rotates the search without rotating the real player's body.
	CUserCmd tView = *pCmd;
	tView.viewangles = vView;
	const Vec3 vEyeOffset = tAnchor.m_vViewOffset;
	const int iTicks = std::min(FakePeekChokeLimit(), MAX_NEW_COMMANDS);
	if (iTicks <= 0)
		return;

	static int iSide = 1;
	FakePeekGeometryPlan_t tPlan = {};
	bool bTarget = FakePeekBuildGeometryPlan(pLocal, pWeapon, &tView, tAnchor, vEyeOffset, iSide, iTicks, tPlan);
	if (!bTarget)
	{
		FakePeekGeometryPlan_t tOther = {};
		const bool bOtherTarget = FakePeekBuildGeometryPlan(pLocal, pWeapon, &tView, tAnchor, vEyeOffset, -iSide, iTicks, tOther);
		if (bOtherTarget || tOther.m_iSteps > tPlan.m_iSteps)
		{
			tPlan = tOther;
			iSide = -iSide;
		}
	}
	if (!tPlan.m_iSteps)
		return;

	static float flLastParticle = -1.f;
	const float flNow = I::GlobalVars->realtime;
	if (flNow < flLastParticle || flLastParticle < 0.f || flNow - flLastParticle >= 0.35f)
	{
		flLastParticle = flNow;
		H::Particles.DispatchParticleEffect("ping_circle", tPlan.m_aSteps[tPlan.m_iSteps - 1].m_vFeet, {});
	}
}

// Input slots are indexed by sequence, not by command_number: CritHack may
// deliberately alter command_number without changing its input-ring slot.
static std::array<int, MULTIPLAYER_BACKUP> s_aBufferedCommandNumbers = {};

static CRC32_t BufferedCommandChecksum(const CUserCmd& tCmd)
{
	// Match CUserCmd::GetChecksum in TF2. The vtable, padding and predicted
	// flag are not part of the checksum.
	CRC32_t uCRC;
	CRC32_Init(&uCRC);
	auto fAdd = [&](const auto& tField) { CRC32_ProcessBuffer(&uCRC, &tField, int(sizeof(tField))); };
	fAdd(tCmd.command_number);
	fAdd(tCmd.tick_count);
	fAdd(tCmd.viewangles);
	fAdd(tCmd.forwardmove);
	fAdd(tCmd.sidemove);
	fAdd(tCmd.upmove);
	fAdd(tCmd.buttons);
	fAdd(tCmd.impulse);
	fAdd(tCmd.weaponselect);
	fAdd(tCmd.weaponsubtype);
	fAdd(tCmd.random_seed);
	fAdd(tCmd.mousedx);
	fAdd(tCmd.mousedy);
	CRC32_Final(&uCRC);
	return uCRC;
}

static bool CanWalkStraight(CTFPlayer* pLocal, const Vec3& vFrom, const Vec3& vTo)
{
	if (!pLocal)
		return false;
	if (vFrom.DistTo2D(vTo) < 8.f)
		return true;

	Vec3 vMins = pLocal->m_vecMins();
	Vec3 vMaxs = pLocal->m_vecMaxs();
	// Shrink hull bottom by STEP_HEIGHT (18u) so small ledges/slopes pass like NavTrace while corners/walls fail cleanly.
	vMins.z = std::min(vMins.z + 18.f, vMaxs.z - 1.f);

	CGameTrace trace = {};
	CTraceFilterWorldAndPropsOnly filter(pLocal);
	SDK::TraceHull(vFrom, vTo, vMins, vMaxs, MASK_PLAYERSOLID, &filter, &trace);
	return trace.fraction >= 1.f && !trace.startsolid && !trace.allsolid;
}

static bool CanPatchBufferedCmd(int iSequence)
{
	if (iSequence <= 0 || !I::Input || !I::Input->m_pCommands
		|| !I::Input->m_pVerifiedCommands || !I::ClientState)
		return false;
	const int iSlot = iSequence % MULTIPLAYER_BACKUP;
	CUserCmd* pEngine = &I::Input->m_pCommands[iSlot];
	const auto* pSnapshot = F::PacketBuffer.Get(iSequence);
	return pEngine && I::Input->m_pVerifiedCommands && pSnapshot && pSnapshot->m_bChoked
		&& iSequence > I::ClientState->lastoutgoingcommand
		&& iSequence <= I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands
		&& pEngine->command_number == s_aBufferedCommandNumbers[iSlot]
		&& pEngine->tick_count == pSnapshot->iTickCount;
}

template <typename Fn>
static bool PatchVerifiedCmd(int iSequence, Fn&& fnEdit, bool bRepredict = true)
{
	if (iSequence <= 0)
		return false;

	// Hard law, not a feature toggle: a command number at or below the last one sent
	// is already in the server's history, and the server drops anything older than the
	// newest command it received. Backdating is therefore only physically possible for
	// commands still held in the choke window; anything else is refused here, at the
	// single point where a command can be rewritten.
	if (!I::ClientState || iSequence <= I::ClientState->lastoutgoingcommand)
	{
		if (g_CombatTelemetry.IsCapturing())
			g_CombatTelemetry.LogEvent("BACKDATE_REFUSED", std::format(
				"{{\"seq\":{},\"lastSent\":{},\"choked\":{}}}",
				iSequence, I::ClientState ? I::ClientState->lastoutgoingcommand : -1,
				I::ClientState ? I::ClientState->chokedcommands : -1));
		return false;
	}

	const int iSlot = iSequence % MULTIPLAYER_BACKUP;
	if (!CanPatchBufferedCmd(iSequence))
	{
		if (g_CombatTelemetry.IsCapturing())
			g_CombatTelemetry.LogEvent("BUFFERED_CMD_PATCH_FAILED", std::format(
				"{{\"seq\":{},\"expectedCommand\":{}}}", iSequence, s_aBufferedCommandNumbers[iSlot]));
		return false;
	}

	CUserCmd* pEngine = &I::Input->m_pCommands[iSlot];
	CVerifiedUserCmd* pVer = &I::Input->m_pVerifiedCommands[iSlot];
	const int iOldButtons = pEngine->buttons;
	fnEdit(pEngine);
	pVer->m_cmd = *pEngine;
	pVer->m_crc = BufferedCommandChecksum(pVer->m_cmd);
	// A choked command was changed after client prediction. Force the engine to
	// replay unacknowledged commands instead of restoring the old prediction.
	// Movement edits need this; a button/seed edit does not, and replaying 20 commands
	// re-simulates movement the player never changed.
	if (bRepredict && I::Prediction)
		I::Prediction->m_nCommandsPredicted = 0;
	F::PacketBuffer.MarkHistoryDirty();
	if (g_CombatTelemetry.IsCapturing())
		g_CombatTelemetry.LogEvent("BUFFERED_CMD_REPREDICT", std::format(
			"{{\"seq\":{},\"cmd\":{},\"oldButtons\":{},\"newButtons\":{}}}",
			iSequence, pEngine->command_number, iOldButtons, pEngine->buttons));
	return true;
}

// ---------------------------------------------------------------------------
// Minimal melee hold. Owns the hold only: open, retain, one staged edit, release, sync.
// ---------------------------------------------------------------------------
// Tick the hold released its batch. The tickbase-fix machinery (RecordFix/AdjustTickbase)
// treats any large batch as a doubletap/warp burst and REWRITES m_nTickBase during
// prediction - a real position change. A melee hold batch is not a shift and must be
// excluded from it. Read by Ticks.cpp on the release tick.
static int s_iMeleeReleaseTick = -1;
bool MeleeHoldReleasedThisTick()
{
	return s_iMeleeReleaseTick >= 0 && I::GlobalVars
		&& I::GlobalVars->tickcount == s_iMeleeReleaseTick;
}

// The released window, remembered so the tickbase-fix machinery can leave it alone.
// A melee hold is pure fakelag: it delays sending, it does NOT shift ticks. But dumping
// the whole choke at once disturbs the send-clock / server-ack offset estimate, so the
// FIRST command after the batch gets an ArrivalTick far ahead of the client tickbase and
// AdjustTickbase "corrects" m_nTickBase forward by ~the batch size - a real position warp.
// Exempt the hold, the batch, and the disturbed settling window after it.
static int s_iMeleeBatchFirst = -1;
static int s_iMeleeBatchLast = -1;
static int s_iMeleeBatchDepth = 0;
static int s_iMeleeBatchTick = -1;
void NoteMeleeBatch(int iFirst, int iLast, int iDepth)
{
	s_iMeleeBatchFirst = iFirst;
	s_iMeleeBatchLast = iLast;
	s_iMeleeBatchDepth = iDepth;
	s_iMeleeBatchTick = I::GlobalVars ? I::GlobalVars->tickcount : -1;
}
bool MeleeHoldTickbaseExempt(int iCommand)
{
	if (F::PacketBuffer.MeleeHoldActive())
		return true;
	if (MeleeHoldReleasedThisTick())
		return true;
	if (s_iMeleeBatchTick < 0 || !I::GlobalVars)
		return false;
	const int iSettle = s_iMeleeBatchDepth + 6;
	if (I::GlobalVars->tickcount - s_iMeleeBatchTick > iSettle)
		return false;   // the offset estimate has re-stabilised; normal correction resumes
	// Tick-window exemption, not just command range: planning simulations run with
	// future sequence numbers beyond the batch, and their AdjustTickbase calls must
	// not write the real tickbase while the offset estimate is still disturbed.
	(void)iCommand;
	return true;
}

bool CPacketBuffer::PrimeMeleeHold(int iNeed)
{
	if (m_bMeleeHold)
		return true;
	if (!Vars::Fakelag::FakeLagBuffer.Value || !Vars::Aimbot::Melee::ReverseCausality.Value)
		return false;
	if (!I::ClientState || I::ClientState->chokedcommands != 0)
		return false;   // the stream must be clean to start a window
	if (!I::GlobalVars)
		return false;
	// Buffering during cooldown or mid-smack buys nothing: those slots can never accept
	// a valid IN_ATTACK, so filling them only adds latency to the swing that follows.
	// The window may only open on a tick where a swing could legally start.
	const auto pWeapon = H::Entities.GetWeapon();
	if (!pWeapon || pWeapon->GetSlot() != SLOT_MELEE || pWeapon->GetWeaponID() == TF_WEAPON_KNIFE)
		return false;
	if (!G::CanPrimaryAttack || pWeapon->m_flSmackTime() > 0.f
		|| pWeapon->m_flNextPrimaryAttack() > I::GlobalVars->curtime)
		return false;
	// One press per swing: after a stamp, no new window until the swing's own resolve
	// window has passed. The prediction lags the server by a tick or two, so without this
	// the weapon can look ready one tick after a stamp and the window starts holding for a
	// swing that cannot physically happen yet.
	if (m_iBufferedSwingCmd > 0
		&& I::GlobalVars->tickcount - m_iBufferedSwingTick <= MeleeTiming::ResolveCommands(pWeapon) + 2)
		return false;
	const int iDepth = PacketTiming::DepthFor(iNeed);
	// A window that cannot hold the whole windup cannot place the press where it belongs.
	// Opening anyway would choke the stream for a stamp that is guaranteed to be refused.
	if (iDepth < iNeed || iDepth < 2)
		return false;
	m_bMeleeHold = true;
	m_iMeleeHoldDepth = iDepth;
	m_iMeleeHoldStart = I::GlobalVars ? I::GlobalVars->tickcount : 0;
	m_iMeleeEditSeq = 0;
	m_vMeleeEditAim = {};
	m_vMeleeEditOld = {};
	m_iMeleeEditTick = 0;
	
	for (auto& slot : m_aMeleeHoldSlots)
		slot = {};
	g_CombatTelemetry.LogEvent("MELEE_HOLD_OPEN", std::format(
		"{{\"need\":{},\"depth\":{},\"cap\":{}}}", iNeed, iDepth, PacketTiming::Capacity()));
	return true;
}

void CPacketBuffer::RequestMeleeHoldSwing(int iSequence, const Vec3& vAimAngles, int iTickCount, const Vec3& vOriginalAngles)
{
	if (!m_bMeleeHold || iSequence <= 0)
		return;
	m_iMeleeEditSeq = iSequence;
	m_vMeleeEditAim = vAimAngles;
	m_vMeleeEditOld = vOriginalAngles;
	m_iMeleeEditTick = iTickCount;
	// Release in the same tick the stamp is placed: the hold exists to make ONE command
	// editable, not to add latency. Held() >= 1 is always true, so the sender releases.
	m_iMeleeHoldDepth = 1;
}

void CPacketBuffer::RunMeleeHold(CUserCmd* pCmd, bool* pSendPacket)
{
	if (!m_bMeleeHold || !pCmd || !pSendPacket)
		return;

	auto fClose = [this]
	{
		s_iMeleeReleaseTick = I::GlobalVars ? I::GlobalVars->tickcount : -1;
		// Register the batch NOW, at close - not in OnMoveSent at the end of MoveFunc.
		// Between this close (inside CreateMove/ManagePacket) and OnMoveSent, planning
		// simulations and real prediction both call AdjustTickbase, and those calls
		// must already see the exemption or they rewrite the tickbase by the batch size.
		if (I::ClientState)
			NoteMeleeBatch(I::ClientState->lastoutgoingcommand + 1,
				I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
				I::ClientState->chokedcommands + 1);
		m_bMeleeHold = false;
		m_iMeleeHoldDepth = 0;
		m_iMeleeEditSeq = 0;
		m_vMeleeEditAim = {};
		m_vMeleeEditOld = {};
		m_iMeleeEditTick = 0;
	
		m_iPendingSwingCmd = 0;
	};

	// A window must never outlive its usefulness: toggles off, dead player, or held far
	// longer than its depth. Abort always sends, so the stream can never be starved.
	const bool bStale = !Vars::Fakelag::FakeLagBuffer.Value
		|| !Vars::Aimbot::Melee::ReverseCausality.Value
		|| !I::GlobalVars || !I::ClientState
		|| I::GlobalVars->tickcount - m_iMeleeHoldStart > m_iMeleeHoldDepth * 3 + 30;
	if (bStale)
	{
		fClose();
		*pSendPacket = true;
		g_CombatTelemetry.LogEvent("MELEE_HOLD_ABORT", "{}");
		return;
	}

	// A press is NEVER held. If a swing is going out this tick (ours, or the user's own
	// click) it has to leave on its own tick: holding it delays the windup by the whole
	// window, which is pure latency, not reverse causality. This is also the under-
	// buffered fallback - while the window is still filling, an ordinary press simply
	// wins and the window gets out of its way.
	if ((pCmd->buttons & IN_ATTACK) && m_iMeleeEditSeq <= 0)
	{
		fClose();
		*pSendPacket = true;
		g_CombatTelemetry.LogEvent("MELEE_HOLD_RELEASE", std::format(
			"{{\"why\":\"press\",\"held\":{}}}", I::ClientState->chokedcommands));
		return;
	}

	const int iHeld = I::ClientState->chokedcommands;
	if (iHeld < m_iMeleeHoldDepth && iHeld < PacketTiming::MaxHeld())
	{
		// Record this command's attack eligibility while it is still the present tick.
		// The press is written into a command this old later, so the only honest moment
		// to ask "could we have swung here?" is now.
		const auto pWeapon = H::Entities.GetWeapon();
		auto& slot = m_aMeleeHoldSlots[pCmd->command_number % MELEE_HOLD_SLOTS];
		slot.m_iSequence = pCmd->command_number;
		slot.m_iWeapon = pWeapon ? pWeapon->entindex() : 0;
		slot.m_bCanPrimary = pWeapon
			&& pWeapon->GetSlot() == SLOT_MELEE && pWeapon->GetWeaponID() != TF_WEAPON_KNIFE
			&& G::CanPrimaryAttack
			&& pWeapon->m_flSmackTime() <= 0.f
			&& pWeapon->m_flNextPrimaryAttack() <= I::GlobalVars->curtime;
		*pSendPacket = false;   // hold this tick
		return;
	}

	// Due: apply the staged press to the command the consumer asked for, re-simulate the
	// client so it follows the patched history, then let the packet go.
	// Two different commands, two different jobs:
	//   T - R (backdated)  -> the BUTTON only. PrimaryAttack on that command just sets
	//                         m_flSmackTime = curtime + 0.2; it does not trace. Editing its
	//                         viewangles does nothing for Smack() and only risks drift.
	//   T (leaving now)    -> the AIM and the record tick_count. R commands later
	//                         ItemPostFrame -> Smack -> DoSwingTrace runs lag compensation
	//                         with THIS command's angles and tick (player_lagcompensation.cpp:385).
	const int iResolveSeq = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
	if (m_iMeleeEditSeq > 0)
	{
		const int iSeq = m_iMeleeEditSeq;
		const Vec3 vAim = m_vMeleeEditAim;
		const Vec3 vOld = m_vMeleeEditOld;
		int iCritSeed = 0;
		if (PatchVerifiedCmd(iSeq, [&iCritSeed](CUserCmd* pCmd)
		{
			pCmd->buttons |= IN_ATTACK;
			// Run CritHack's own swing initiation on the press command: bucket state,
			// request logic (ForceCrits / AlwaysMeleeCrit / desync) and the safe seed
			// search are exactly a normal melee swing's. PredictCmdNum returns the
			// crit command number. Apply it exactly as Run() does - renumber +
			// seed - because the server recomputes random_seed from command_number
			// on receipt (usercmd.cpp:280, MD5_PseudoRandom(command_number)): the
			// seed field alone never reaches the server, the NUMBER carries the
			// crit. Batch order is unchanged; only this one held slot's number
			// moves, same as a renumbered live swing.
			if (const auto pLocal = H::Entities.GetLocal(); pLocal && pLocal->IsAlive()
				&& !F::AntiCheatCompatibility.Active())
			{
				if (const auto pWeapon = H::Entities.GetWeapon(); pWeapon && pWeapon->GetSlot() == SLOT_MELEE)
				{
					const int iCritCmd = F::CritHack.PredictCmdNum(pLocal, pWeapon, pCmd);
					if (iCritCmd > 0)
					{
						iCritSeed = MD5_PseudoRandom(iCritCmd) & std::numeric_limits<int>::max();
						pCmd->random_seed = iCritSeed;
						pCmd->command_number = iCritCmd;
					}

					// Book the exact bucket transaction against the sim (the client
					// netvar bucket is frozen; CritHack's sim is the only tracked
					// copy). Same shared helper as live swings.
					if (iCritCmd > 0)
						F::CritHack.BookSwingTransaction(iCritCmd, 1, pLocal, pWeapon);
				}
			}
		}))
		{
			// The press is in history; exactly one consumer owns it, so the legacy
			// pending-stamp path must not patch it a second time on release.
			m_iPendingSwingCmd = 0;

			pCmd->buttons &= ~IN_ATTACK;          // the press lives in the backdated slot only
			pCmd->viewangles = vAim;
			if (m_iMeleeEditTick > 0)
				pCmd->tick_count = m_iMeleeEditTick;
			// The original angles were captured BEFORE the consumer wrote its aim onto this
			// command. Using pCmd's current value here would be aim->aim, and the wish
			// direction would rotate with the aim - the player would walk at the target.
			SDK::FixMovement(pCmd, vOld, pCmd->viewangles);
			G::PSilentAngles = true;
			// Cosmetic sync only: recreate the local weapon state PrimaryAttack set
			// on the press tick. m_flSmackTime is not networked, and the client never
			// predicted the backdated press, so without this the local swing
			// animation/impact trails the server by a round trip. With it, this
			// tick's ItemPostFrame runs Smack() - the viewmodel jumps straight to
			// the hit animation, in sync with the server resolve. The next-attack
			// value mirrors the server's own press-time calculation and is
			// overwritten by the networked var when the update arrives.
			if (const auto pWeapon = H::Entities.GetWeapon(); pWeapon && pWeapon->GetSlot() == SLOT_MELEE
				&& pWeapon->m_flSmackTime() <= 0.f)
			{
				const auto* pStored = Get(iSeq);
				const float flDelay = pWeapon->GetSmackDelay();
				if (pStored && flDelay > 0.f)
				{
					const float flPressTime = TICKS_TO_TIME(float(pStored->iTickCount));
					pWeapon->m_flSmackTime() = flPressTime + flDelay;
					pWeapon->m_flNextPrimaryAttack() = std::max(pWeapon->m_flNextPrimaryAttack(),
						flPressTime + pWeapon->GetFireRate());
				}

				// Third-person twin of the viewmodel poke: the player's own swing is
				// a gesture overlay started by PLAYERANIMEVENT_ATTACK_PRIMARY, which
				// the client likewise never predicted for the backdated press. Fire
				// the event, then resimulate ONLY the animation state over the
				// rewritten ticks (press .. now) so model state ends exactly where
				// a predicted swing would have left it - we only render the current
				// frame, never the replay. Movement prediction is not touched.
				if (const auto pLocal = H::Entities.GetLocal(); pLocal && pLocal->IsAlive()
					&& I::Input && I::Input->CAM_IsThirdPerson())
				{
					if (const auto* pStoredAnim = Get(iSeq); pStoredAnim)
					{
						if (auto pAnimState = pLocal->m_PlayerAnimState(); pAnimState)
						{
							pAnimState->DoAnimationEvent(PLAYERANIMEVENT_ATTACK_PRIMARY, 0);
							const float flOldTime = I::GlobalVars->curtime;
							const float flOldFrame = I::GlobalVars->frametime;
							const float flPressTime = TICKS_TO_TIME(float(pStoredAnim->iTickCount));
							const int iSteps = MeleeTiming::ResolveCommands(pWeapon);
							I::GlobalVars->frametime = TICK_INTERVAL;
							for (int i = 0; i < iSteps; i++)
							{
								I::GlobalVars->curtime = flPressTime + (i + 1) * TICK_INTERVAL;
								pAnimState->Update(pLocal->m_angEyeAngles().y, pLocal->m_angEyeAngles().x);
							}
							I::GlobalVars->curtime = flOldTime;
							I::GlobalVars->frametime = flOldFrame;
							pLocal->InvalidateBoneCache();
						}
					}
				}
			}
			// History invalidation (user model): modifying the backdated cmd
			// invalidates all predicted future after it - PatchVerifiedCmd
			// (bRepredict=true) resets m_nCommandsPredicted so the engine
			// resimulates the SAME packets (modified slot included) exactly:
			// movement identical (same cmds), weapon think fires on the
			// stamped slot (smackTime/charge cancel emerge by design).
			// No m_nCommandsPredicted reset here: the press only added a button and a seed
			// to a command 14 ticks back. Movement was never edited, so forcing the engine
			// to replay the whole choke re-simulates movement for nothing - that replay is
			// what shifted the local player. PatchVerifiedCmd already skips it for this edit.
			g_CombatTelemetry.LogEvent("MELEE_HOLD_STAMP", std::format(
				"{{\"cmd\":{},\"resolve\":{},\"aimYaw\":{:.2f},\"tick\":{},\"held\":{},\"seed\":{}}}",
				iSeq, iResolveSeq, vAim.y, m_iMeleeEditTick, iHeld, iCritSeed));
		}
		else
		{
			// The slot was refused. Never leave a proven-record angle without a press on
			// the command that will actually resolve: restore the player's own view and
			// fall back to an ordinary swing.
			pCmd->viewangles = vOld;
			pCmd->buttons |= IN_ATTACK;
			g_CombatTelemetry.LogEvent("MELEE_HOLD_STAMP_FAILED", std::format(
				"{{\"cmd\":{},\"resolve\":{},\"held\":{}}}", iSeq, iResolveSeq, iHeld));
		}
	}
	else
	{
		g_CombatTelemetry.LogEvent("MELEE_HOLD_RELEASE", std::format(
			"{{\"why\":\"depth\",\"held\":{},\"depth\":{}}}", iHeld, m_iMeleeHoldDepth));
	}

	fClose();
	*pSendPacket = true;
}

bool CPacketBuffer::MeleeHoldSlotEligible(int iSequence) const
{
	if (iSequence <= 0)
		return false;
	const auto& slot = m_aMeleeHoldSlots[iSequence % MELEE_HOLD_SLOTS];
	if (slot.m_iSequence != iSequence || !slot.m_bCanPrimary)
		return false;
	// Same weapon as the retained command: a swap mid-window would make the server
	// process PrimaryAttack on a different weapon than the one this stamp was proven with.
	const auto pWeapon = H::Entities.GetWeapon();
	return pWeapon && pWeapon->entindex() == slot.m_iWeapon;
}

void CPacketBuffer::CancelMeleeHold(const char* szWhy)
{
	if (!m_bMeleeHold)
		return;
	const int iHeld = I::ClientState ? I::ClientState->chokedcommands : 0;
	s_iMeleeReleaseTick = I::GlobalVars ? I::GlobalVars->tickcount : -1;
	if (I::ClientState)
		NoteMeleeBatch(I::ClientState->lastoutgoingcommand + 1,
			I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
			I::ClientState->chokedcommands + 1);
	m_bMeleeHold = false;
	m_iMeleeHoldDepth = 0;
	m_iMeleeEditSeq = 0;
	m_vMeleeEditAim = {};
	m_vMeleeEditOld = {};
	m_iMeleeEditTick = 0;
	
	m_iPendingSwingCmd = 0;
	g_CombatTelemetry.LogEvent("MELEE_HOLD_RELEASE", std::format(
		"{{\"why\":\"{}\",\"held\":{}}}", szWhy ? szWhy : "cancel", iHeld));
}

void CPacketBuffer::DrainSwingRoll()
{
	if (m_bSwingRoll && m_tRollingWindow.Active())
		m_bRollingDrainPending = true;
}

void CPacketBuffer::SyncClientToHistory()
{
	if (!m_bHistoryDirty)
		return;
	m_bHistoryDirty = false;
	// Replay every unacknowledged command: the client must walk the patched history, not
	// the one it predicted before the edit.
	if (I::Prediction)
		I::Prediction->m_nCommandsPredicted = 0;
	g_CombatTelemetry.LogEvent("HISTORY_SYNC", std::format(
		"{{\"choked\":{},\"lastOut\":{}}}",
		I::ClientState ? I::ClientState->chokedcommands : -1,
		I::ClientState ? I::ClientState->lastoutgoingcommand : -1));
}

bool CPacketBuffer::CanStartRolling(CTFPlayer* pLocal) const
{
	auto pNetChan = I::ClientState ? I::ClientState->m_NetChannel : nullptr;
	const int iLimit = std::min(F::Ticks.m_iMaxUsrCmdProcessTicks, MAX_NEW_COMMANDS);
	const bool bAllowed = Vars::AutoPeek::Enabled.Value && Vars::AutoPeek::FakePeek.Value && m_bPeekPlaced
		&& pLocal && pLocal->IsAlive() && pLocal->m_hGroundEntity()
		&& !m_bPeekCommitted && !m_bPeekReturning
		&& pLocal->m_vecVelocity().Length2D() <= 5.f
		&& pLocal->m_vecOrigin().DistTo2D(m_vPeekPivot) < 8.f
		&& G::PrimaryWeaponType == EWeaponType::HITSCAN
		&& iLimit >= 2 && I::ClientState && I::ClientState->chokedcommands == 0
		&& m_iChokedRun == 0 && !m_iPendingSwingCmd && !F::Ticks.m_bWarp && !F::Ticks.m_bDoubletap
		&& !F::Ticks.m_bRecharge && F::Ticks.m_iShiftedTicks == F::Ticks.m_iShiftedGoal
		&& pNetChan && pNetChan->m_nChokedPackets == 0
		&& pNetChan->m_nOutSequenceNr == I::ClientState->lastoutgoingcommand + 1;
	if (bAllowed)
		return true;

	// A refusal used to be completely silent, which made "the peek does nothing" a
	// guessing game. With the peek switched on, say exactly which gate refused, at
	// most once a second.
	if (Vars::AutoPeek::Enabled.Value && Vars::AutoPeek::FakePeek.Value && g_CombatTelemetry.IsCapturing())
	{
		static int s_iLastTick = -1000;
		const int iTick = I::GlobalVars ? I::GlobalVars->tickcount : 0;
		if (iTick - s_iLastTick >= 66)
		{
			s_iLastTick = iTick;
			std::string sWhy;
			if (!m_bPeekPlaced) sWhy += "noanchor,";
			if (!pLocal) sWhy += "nolocal,";
			else
			{
				if (!pLocal->IsAlive()) sWhy += "dead,";
				if (!pLocal->m_hGroundEntity()) sWhy += "air,";
				if (pLocal->m_vecVelocity().Length2D() > 5.f) sWhy += "moving,";
				if (pLocal->m_vecOrigin().DistTo2D(m_vPeekPivot) >= 8.f) sWhy += "far,";
			}
			if (m_bPeekCommitted) sWhy += "committed,";
			if (m_bPeekReturning) sWhy += "returning,";
			if (G::PrimaryWeaponType != EWeaponType::HITSCAN) sWhy += "notgun,";
			if (!I::ClientState || I::ClientState->chokedcommands) sWhy += "choked,";
			if (m_iChokedRun) sWhy += "run,";
			if (m_iPendingSwingCmd) sWhy += "swing,";
			if (F::Ticks.m_bWarp) sWhy += "warp,";
			if (F::Ticks.m_bDoubletap) sWhy += "dt,";
			if (F::Ticks.m_bRecharge) sWhy += "recharge,";
			if (F::Ticks.m_iShiftedTicks != F::Ticks.m_iShiftedGoal) sWhy += "shift,";
			if (!pNetChan) sWhy += "nochan,";
			else
			{
				if (pNetChan->m_nChokedPackets) sWhy += "netchoked,";
				if (I::ClientState && pNetChan->m_nOutSequenceNr != I::ClientState->lastoutgoingcommand + 1) sWhy += "seq,";
			}
			if (sWhy.empty()) sWhy = "unknown,";
			sWhy.pop_back();
			g_CombatTelemetry.LogEvent("FAKEPEEK_START_REFUSED", std::format(
				"{{\"why\":\"{}\",\"vel\":{:.2f},\"dist\":{:.2f},\"shift\":{}/{},\"choked\":{},\"placed\":{}}}",
				sWhy,
				pLocal ? pLocal->m_vecVelocity().Length2D() : 0.f,
				pLocal ? pLocal->m_vecOrigin().DistTo2D(m_vPeekPivot) : 0.f,
				F::Ticks.m_iShiftedTicks, F::Ticks.m_iShiftedGoal,
				I::ClientState ? I::ClientState->chokedcommands : -1,
				m_bPeekPlaced ? 1 : 0));
		}
	}
	return false;
}

void CPacketBuffer::StartRolling(CTFPlayer* pLocal)
{
	// Master permission: no packet window may hold commands unless the buffer is
	// allowed. The peek's own toggles decide intent, this decides transport.
	if (!Vars::Fakelag::FakeLagBuffer.Value)
		return;
	if (m_tRollingWindow.Active() || !CanStartRolling(pLocal))
		return;
	const int iBase = I::ClientState->lastoutgoingcommand;
	const std::size_t iDepth = static_cast<std::size_t>(
		NewCommandChokeLimitFor(F::Ticks.m_iMaxUsrCmdProcessTicks));
	if (!iDepth || !m_tRollingWindow.Begin(iBase, iDepth))
		return;
	m_iRollingDepth = static_cast<int>(iDepth);
	m_bRollingSendPrepared = m_bRollingCommitPending = m_bRollingDrainPending = false;
	m_bRollingForceSend = false;
	m_bPeekBudgetExhausted = false;
	m_iPeekMovementTicks = 0;
	m_bRollingZoomPending = false;
	m_iRollingScopeLead = 7;
	m_bSwingRoll = false;
	m_eRollOwner = ERollOwner::Peek;   // the ring's history rewrite is the peek's capability
	// Capture the pre-command state once: the rewritten window is simulated from
	// here, and CanStartRolling already guarantees the player is at the anchor and
	// near-stationary, so this is the anchor state.
	F::MoveSim.Initialize(pLocal, s_tRollingAnchor, false, false, false);
	m_bSnapValid = false;
}

// One place writes the peek's frozen movement, so the peek can never win a
// tick by having written earlier: it wins only if nothing better runs later.
static void FreezePeekMovement(CUserCmd* pCmd)
{
	SetCommandMovement(pCmd, {});
}

void CPacketBuffer::AbortRollingForWarp()
{
	if (!m_tRollingWindow.Active())
		return;
	// Called by the sender when a warp takes ownership of the stream: a roll
	// rewrites the ring's release order, so the two cannot coexist. Restore
	// anything already staged before dropping the window, otherwise the game
	// would send commands we no longer track.
	CancelRollingSend();
	m_tRollingWindow = {};
	m_iRollingDepth = 0;
	m_bRollingSendPrepared = m_bRollingCommitPending = m_bRollingDrainPending = false;
	m_bRollingForceSend = false;
	m_bPeekBudgetExhausted = false;
	m_bPeekOwnsMovement = false;
	m_iPeekMovementTicks = 0;
	m_bSwingRoll = false, m_eRollOwner = ERollOwner::None;
	// The warp replays the path and rewinds it, so a pending peek commit or
	// return has nothing left to do.
	m_bPeekCommitted = false;
	m_bPeekReturning = false;
	m_bPeekRun = false;
	m_iPeekTicks = 0;
	g_CombatTelemetry.LogEvent("FAKEPEEK_YIELD_WARP", std::format(
		"{{\"seq\":{},\"choked\":{},\"pending\":{}}}",
		I::ClientState ? I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1 : 0,
		I::ClientState ? I::ClientState->chokedcommands : 0,
		RollingPendingCount()));
}

void CPacketBuffer::PrePrediction(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	// Decide only. Writing the command here would make the peek win a tick by
	// being early, which is exactly what CreateMove's writer order must decide.
	m_bPeekOwnsMovement = false;
	if (!pLocal || !pCmd)
		return;
	// Unload while a roll/hold owns state: restore the anchor pose and drop the
	// window/hold so no snapped pose or prepared batch outlives hook teardown.
	// Held commands themselves live in the engine ring and flush normally.
	if (G::Unload)
	{
		if (m_tRollingWindow.Active())
		{
			m_tRollingWindow.CancelPrepared();
			RestoreAnchorPose(pLocal);
			m_bSwingRoll = false;
		}
		if (m_bMeleeHold)
			CancelMeleeHold("unload");
		return;
	}
	// A peek that ended without a commit leaves the local pose at its simulated end.
	// Clean that up HERE, where the peek owns the pose, so the rolls below never write
	// movement themselves: a ring buffer that only holds packets must not touch the
	// player's origin, velocity or angles.
	if (!m_tRollingWindow.Active() && m_bSnapValid && !m_bPeekCommitted && !m_bSwingRoll)
		RestoreAnchorPose(pLocal);

	const bool bEnabled = Vars::AutoPeek::Enabled.Value && Vars::AutoPeek::FakePeek.Value && m_bPeekPlaced;
	const bool bWasActive = m_tRollingWindow.Active();
	// Do not wait for movement: enabling the peek with an anchor placed is the
	// intent. The window then fills with the neutral/held input it actually has, and
	// the budget only advances on real movement ticks, so idling costs nothing.
	if (bEnabled && !m_tRollingWindow.Active() && !m_bPeekCommitted && !m_bPeekReturning
		&& !(pCmd->buttons & IN_ATTACK))
		StartRolling(pLocal);
	// Melee swing buffer: the ring is primed only when the 1-D reach test says the gap
	// can close inside the sequence, and only as a fallback when no shift can already
	// deliver an instant smack.
	if (!m_tRollingWindow.Active())
		StartSwingRoll(pLocal, H::Entities.GetWeapon());
	// Only freeze on the tick a roll really started. The old mirror of the
	// pre-start predicate also fired when StartRolling had refused (wrong
	// weapon, channel busy), freezing movement that no roll owned.
	// A swing roll owns the same window but NOT the movement domain: it only makes
	// the attack bit retroactive and keeps walking at full speed while the server is
	// behind - leaving it in this predicate was the freeze-in-place on contact.
	const bool bStartedNow = !m_bSwingRoll && !bWasActive && m_tRollingWindow.Active();
	m_bPeekOwnsMovement = !m_bSwingRoll
		&& (bStartedNow || (m_tRollingWindow.Active() && (!bEnabled || m_bPeekBudgetExhausted)));
}

void CPacketBuffer::FinalizePeekCommand(CUserCmd* pCmd)
{
	// Lowest-priority movement writer, and the only place the peek touches the
	// command. Anything that must win (a committed melee plan) runs after this
	// call and takes the whole movement domain from SetCommandMovement.
	if (pCmd && m_bPeekOwnsMovement)
		FreezePeekMovement(pCmd);
}

void CPacketBuffer::SnapLocalToWindow(CTFPlayer* pLocal)
{
	if (!pLocal || !pLocal->IsAlive() || m_iRollingDepth <= 0 || s_tRollingAnchor.m_bFailed)
		return;
	const int iSequence = m_tRollingWindow.LastReleased();
	if (iSequence <= 0)
		return;

	// Re-simulate only when the input changed: the window is rewritten to the
	// CURRENT input, so an unchanged input means an unchanged end point.
	const bool bSame = m_bSnapValid
		&& m_tSnapInput.forwardmove == m_tRollingInput.forwardmove
		&& m_tSnapInput.sidemove == m_tRollingInput.sidemove
		&& m_tSnapInput.upmove == m_tRollingInput.upmove
		&& m_tSnapInput.viewangles.y == m_tRollingInput.viewangles.y
		&& (m_tSnapInput.buttons & (IN_JUMP | IN_DUCK)) == (m_tRollingInput.buttons & (IN_JUMP | IN_DUCK));
	if (!bSame)
	{
		MoveStorage tSim = s_tRollingAnchor;
		if (!MeleeEngineBegin(pLocal, iSequence))
			return;
		for (int i = 0; i < m_iRollingDepth; i++)
		{
			tSim.m_MoveData.m_flForwardMove = m_tRollingInput.forwardmove;
			tSim.m_MoveData.m_flSideMove = m_tRollingInput.sidemove;
			tSim.m_MoveData.m_flUpMove = m_tRollingInput.upmove;
			tSim.m_MoveData.m_vecViewAngles = m_tRollingInput.viewangles;
			if (!MeleeEngineStep(pLocal, tSim, iSequence, i + 1, false))
				break;
		}
		MeleeEngineEnd(pLocal);
		if (tSim.m_bFailed)
			return;

		m_vSnapEnd = tSim.m_MoveData.m_vecAbsOrigin;
		m_vSnapVel = tSim.m_MoveData.m_vecVelocity;
		m_tSnapInput = m_tRollingInput;
		m_bSnapValid = true;
	}

	// Pin the local player to the end of the rewritten history, so the camera and
	// the aimbot see the peek instead of the anchor. The engine step already wrote
	// these onto the player and MeleeEngineEnd restored them, so write once here.
	pLocal->m_vecVelocity() = m_vSnapVel;
	pLocal->SetAbsVelocity(m_vSnapVel);
	pLocal->SetAbsOrigin(pLocal->m_vecOrigin() = m_vSnapEnd);
}

void CPacketBuffer::RestoreAnchorPose(CTFPlayer* pLocal)
{
	// The peek is over: put the player back where the server has always thought
	// they were. Without this, disabling the peek strands the local player at the
	// simulated peek until the next authoritative update rubber-bands them.
	if (!pLocal || !pLocal->IsAlive() || s_tRollingAnchor.m_bFailed)
		return;
	const Vec3 vAnchor = s_tRollingAnchor.m_MoveData.m_vecAbsOrigin;
	if (vAnchor.IsZero())
	{
		// A swing roll never initialises this anchor (only the peek's StartRolling does), so
		// restoring it teleported the player to 0,0,0 - inside geometry, third-person model
		// broken, then a crash. Never restore an anchor that was never captured.
		m_bSnapValid = false;
		return;
	}
	const Vec3 vVel = s_tRollingAnchor.m_MoveData.m_vecVelocity;
	pLocal->m_vecVelocity() = vVel;
	pLocal->SetAbsVelocity(vVel);
	pLocal->SetAbsOrigin(pLocal->m_vecOrigin() = vAnchor);
	m_bSnapValid = false;
	g_CombatTelemetry.LogEvent("FAKEPEEK_ANCHOR_RESTORE", std::format(
		"{{\"anchor\":[{:.2f},{:.2f},{:.2f}]}}", vAnchor.x, vAnchor.y, vAnchor.z));
}

bool CPacketBuffer::RollingShouldSend() const
{
	if (!m_tRollingWindow.Active())
		return false;
	// The release decision belongs HERE, not in the sender. The engine's choke cap makes the
	// release due, and because the decision is read inside the same SendMoveFunc call that
	// prepares, patches and serialises the batch, there is no window in which a consumer
	// could still modify a command that is about to reach the server. Deciding this in
	// CreateMove would leave exactly that race for the last tick.
	// PacketTiming owns the arithmetic (sv_maxusrcmdprocessticks, the server's time budget,
	// and the engine's one-command headroom) so no caller keeps its own copy of it.
	if (PacketTiming::MustRelease())
		return true;
	return m_bRollingForceSend || m_bRollingCommitPending || m_bRollingDrainPending
		|| m_tRollingWindow.Size() >= static_cast<std::size_t>(m_iRollingDepth);
}

void CPacketBuffer::CancelRollingSend()
{
	if (!m_bRollingSendPrepared)
		return;
	for (std::size_t i = 0; i < m_iRollingPatchedCount; ++i)
	{
		const int iSequence = m_tRollingBatch.firstSequence + static_cast<int>(i);
		const CUserCmd tOriginal = m_aRollingOriginals[i];
		PatchVerifiedCmd(iSequence, [&](CUserCmd* pCmd) { *pCmd = tOriginal; });
	}
	m_tRollingWindow.CancelPrepared();
	m_bRollingSendPrepared = false;
	m_iRollingPatchedCount = 0;
	m_tRollingBatch = {};
	m_bRollingForceSend = false;
	ClearRingEdits();
}

void CPacketBuffer::StageRingEditOldest(std::function<void(CUserCmd&)> fnEdit)
{
	// Staging into the ring is a buffer operation: disallowed means no edit is
	// remembered at all, so nothing can be applied later.
	if (!Vars::Fakelag::FakeLagBuffer.Value)
		return;
	for (auto& tEdit : m_aRingEdits)
	{
		if (tEdit.m_bActive)
			continue;
		tEdit = { RingEditSlot::Oldest, 0, std::move(fnEdit), true };
		return;
	}
}

void CPacketBuffer::StageRingEditExact(int iSequence, std::function<void(CUserCmd&)> fnEdit)
{
	if (!Vars::Fakelag::FakeLagBuffer.Value)
		return;
	for (auto& tEdit : m_aRingEdits)
	{
		if (tEdit.m_bActive)
			continue;
		tEdit = { RingEditSlot::Exact, iSequence, std::move(fnEdit), true };
		return;
	}
}

void CPacketBuffer::StageRingEditNewest(std::function<void(CUserCmd&)> fnEdit)
{
	if (!Vars::Fakelag::FakeLagBuffer.Value)
		return;
	for (auto& tEdit : m_aRingEdits)
	{
		if (tEdit.m_bActive)
			continue;
		tEdit = { RingEditSlot::Newest, 0, std::move(fnEdit), true };
		return;
	}
}

void CPacketBuffer::ClearRingEdits()
{
	for (auto& tEdit : m_aRingEdits)
		tEdit = {};
}

// Apply the staged edits onto the batch the caller is about to stage into the ring.
// Slot roles are resolved here because only now is "the oldest retained command" known.
void CPacketBuffer::ApplyRingEdits(FakePeekWindow_t::Edit* pEdits, std::size_t iCount)
{
	if (!pEdits || !iCount)
		return;
	if (!Vars::Fakelag::FakeLagBuffer.Value)
	{
		ClearRingEdits();
		return;
	}
	for (auto& tEdit : m_aRingEdits)
	{
		if (!tEdit.m_bActive || !tEdit.m_fnEdit)
			continue;
		std::size_t iIndex = iCount;
		if (tEdit.m_eSlot == RingEditSlot::Oldest)
			iIndex = 0;
		else if (tEdit.m_eSlot == RingEditSlot::Newest)
			iIndex = iCount - 1;
		else
		{
			for (std::size_t i = 0; i < iCount; ++i)
				if (pEdits[i].sequence == tEdit.m_iSequence)
					iIndex = i;
		}
		if (iIndex < iCount)
			tEdit.m_fnEdit(pEdits[iIndex].command);
	}
	ClearRingEdits();
}

bool CPacketBuffer::PrepareRollingSend()
{
	// Nothing may leave before the client agrees with the history it is about to send.
	// Every consumer edit already reset prediction (PatchVerifiedCmd), and this is the
	// declared end-of-editing point: whoever changed a held command must be re-simulated
	// before the unchoke, or the local player walks a different path than the server.
	SyncClientToHistory();
	if (!m_tRollingWindow.Active() || m_bRollingSendPrepared)
		return false;
	auto pNetChan = I::ClientState ? I::ClientState->m_NetChannel : nullptr;
	if (!pNetChan || !I::ClientState
		|| pNetChan->m_nOutSequenceNr != I::ClientState->lastoutgoingcommand + 1
		|| pNetChan->m_nChokedPackets != 0)
		return false;

	bool bPrepared = false;
	if (m_bRollingCommitPending)
	{
		std::array<FakePeekWindow_t::Edit, MAX_NEW_COMMANDS> aEdits = {};
		const std::size_t iCount = m_tRollingWindow.Size();
		if (!iCount || iCount > aEdits.size())
			return false;
		for (std::size_t i = 0; i < iCount; ++i)
			aEdits[i] = { m_tRollingWindow.At(i)->sequence, m_tRollingWindow.At(i)->original };
		// Fast cloak used to be written here, by the buffer, because only the buffer
		// knew which command was oldest. It is now a consumer-staged edit applied by
		// ApplyRingEdits, so nothing in this file knows what IN_ATTACK2 means.
		ApplyRingEdits(aEdits.data(), iCount);
		bPrepared = m_tRollingWindow.PrepareCommit(aEdits.data(), iCount, m_tRollingBatch);
	}
	else if (m_bRollingDrainPending)
		bPrepared = m_tRollingWindow.PrepareDrain(m_tRollingBatch);
	else
		bPrepared = m_tRollingWindow.PrepareAged(m_tRollingBatch);
	if (!bPrepared)
		return false;

	const bool bShiftPath = !m_tRollingBatch.commit && !m_tRollingBatch.endSession;
	// Only the peek rewrites every retained slot (shifted input). A swing roll patches
	// ONLY the commands actually leaving: patching the whole window with batch.commands
	// past [0] wrote zeroed cmds into the retained ring - the bug that froze the swing
	// roll. Retained swing cmds stay untouched until they age out or are stamped.
	const std::size_t iPatchCount = (bShiftPath && m_eRollOwner == ERollOwner::Peek)
		? m_tRollingWindow.Size() : m_tRollingBatch.count;
	if (iPatchCount > m_aRollingOriginals.size()
		|| m_tRollingBatch.lastSequence - m_tRollingBatch.firstSequence + 1
			!= static_cast<int>(m_tRollingBatch.count))
	{
		m_tRollingWindow.CancelPrepared();
		m_tRollingBatch = {};
		return false;
	}

	for (std::size_t i = 0; i < iPatchCount; ++i)
	{
		const auto* pEntry = m_tRollingWindow.At(i);
		const int iSequence = m_tRollingBatch.firstSequence + static_cast<int>(i);
		if (!pEntry || pEntry->sequence != iSequence || !CanPatchBufferedCmd(iSequence))
		{
			m_tRollingWindow.CancelPrepared();
			m_tRollingBatch = {};
			return false;
		}
		m_aRollingOriginals[i] = pEntry->original;
	}

	// Rewrite the retained window to the CURRENT MOVEMENT INPUT, so the history reads
	// as if the player had been walking this way for its whole duration. View angles
	// are NOT touched: the live input is converted to a world direction using the
	// current yaw, then re-projected into each slot's own yaw, so every slot walks
	// the same world line while each command keeps its own aim angles.
	if (bShiftPath && m_eRollOwner == ERollOwner::Peek)
	{
		if (!m_tRollingWindow.BuildShifted(m_aRollingShifted.data(), iPatchCount - 1,
			[this](const CUserCmd&, CUserCmd& tTo)
		{
			constexpr int iMovementButtons = IN_JUMP | IN_DUCK | IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT;

			// Source's yaw-only basis: forward = (cos,sin), right = (sin,-cos).
			const float flYaw = m_tRollingInput.viewangles.y * 0.01745329251994329577f;
			const float flCos = std::cos(flYaw), flSin = std::sin(flYaw);
			const float flWorldX = m_tRollingInput.forwardmove * flCos + m_tRollingInput.sidemove * flSin;
			const float flWorldY = m_tRollingInput.forwardmove * flSin - m_tRollingInput.sidemove * flCos;

			float flForward = 0.f, flSide = 0.f;
			if (!FakePeekProjectMovement(tTo.viewangles.y, flWorldX, flWorldY, flForward, flSide))
				return false;

			tTo.forwardmove = flForward;
			tTo.sidemove = flSide;
			tTo.upmove = m_tRollingInput.upmove;
			tTo.buttons = (tTo.buttons & ~iMovementButtons) | (m_tRollingInput.buttons & iMovementButtons);

			// Zoom is placed as late as the rifle allows. Zoom() sets
			// m_flNextPrimaryAttack += 0.1s, so a press must sit ~7 commands before the
			// newest one for the shot on the newest command to be accepted; charge
			// needs 0.3s, which no window can buy, so this buys scoped-and-firing
			// rather than scoped-and-charged. Every earlier slot is un-scoped, so the
			// window's movement runs at the un-scoped speed cap.
			if (m_bRollingZoomPending)
			{
				const int iAge = m_tRollingInput.command_number - tTo.command_number;
				// Prefer range: as late as the rifle's fire gate allows, so the window moves
				// un-scoped for as long as possible. Prefer charge: on the oldest command, so
				// the server is scoped from the start and the 0.3s focus accrues while you
				// hold - paid for with the scoped speed cap on the whole window.
				const bool bCharge = Vars::AutoPeek::PeekPreference.Value == Vars::AutoPeek::PeekPreferenceEnum::PreferCharge;
				const int iLead = bCharge ? std::max(m_iRollingDepth - 1, 0) : m_iRollingScopeLead;
				tTo.buttons &= ~IN_ATTACK2;
				if (iAge == iLead)
					tTo.buttons |= IN_ATTACK2;
			}
			return true;
		}))
		{
			m_tRollingWindow.CancelPrepared();
			m_tRollingBatch = {};
			return false;
		}
	}

	m_iRollingPatchedCount = iPatchCount;
	for (std::size_t i = 0; i < iPatchCount; ++i)
	{
		const int iSequence = m_tRollingBatch.firstSequence + static_cast<int>(i);
		const CUserCmd tStaged = (bShiftPath && m_eRollOwner == ERollOwner::Peek && i) ? m_aRollingShifted[i - 1].command : m_tRollingBatch.commands[i];
		if (!PatchVerifiedCmd(iSequence, [&](CUserCmd* pCmd) { *pCmd = tStaged; }))
		{
			// The whole range was validated above. Restore every original if
			// a ring entry changed between validation and application.
			m_bRollingSendPrepared = true;
			CancelRollingSend();
			return false;
		}
	}

	if (m_bSwingRoll)
	{
		// The swing roll only makes the attack bit retroactive; the aged release must
		// carry the REAL movement: the ring exists to rewrite the ATTACK bit, never the
		// movement. Every command keeps the movement it was recorded with, so the
		// server sees the same path it would have seen anyway.
		//
		// The press itself has to be written HERE, on the way out: this branch used to
		// carry no stamp at all, and ApplyPendingMeleeSwing was only reachable from the
		// fake-peek Release() path, so a swing roll sent 14 unmodified commands (choke
		// pinned at 14, MELEE_SWING_APPLIED never logged). PatchVerifiedCmd updates the
		// verified command + CRC and resets prediction, so the client re-simulates the
		// modified history instead of diverging from it.
		if (m_iPendingSwingCmd > 0)
		{
			const int iInject = m_iPendingSwingCmd;
			const Vec3 vAim = m_vPendingSwingAim;
			const int iPlantTick = m_iPendingSwingTick;
			m_iPendingSwingCmd = 0;
			m_iPendingSwingTick = 0;
			const int iNowSeq = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
			const int iFloor = m_tRollingWindow.Size() ? m_tRollingWindow.At(0)->sequence : 0;
			if (iInject >= iFloor && iInject < iNowSeq)
			{
				// Two commands, two jobs (source model):
				//   inject (backdated) -> BUTTON only (+ crit renumber: the server
				//     recomputes the seed from command_number, usercmd.cpp:280).
				//     PrimaryAttack there only arms m_flSmackTime; it never traces.
				//   inject + ResolveCommands (leaving this tick, the newest retained)
				//     -> AIM + record tick_count. ItemPostFrame runs Smack() on THAT
				//     command: lagcomp targettick = tick_count - lerpTicks
				//     (player_lagcompensation.cpp:385) poses the foe at the record.
				// PatchVerifiedCmd resets prediction, so the client resimulates the
				// SAME packets (modified slots included) - the modified tick's future
				// is invalid and replays exactly, movement bit-identical.
				const int iResolveSeq = iInject + MeleeTiming::ResolveCommands(H::Entities.GetWeapon());
				int iCritSeed = 0;
				const bool bPressOk = PatchVerifiedCmd(iInject, [&iCritSeed](CUserCmd* pCmd)
				{
					pCmd->buttons |= IN_ATTACK;
					if (const auto pLocal = H::Entities.GetLocal(); pLocal && pLocal->IsAlive()
						&& !F::AntiCheatCompatibility.Active())
					{
						if (const auto pWeapon = H::Entities.GetWeapon(); pWeapon && pWeapon->GetSlot() == SLOT_MELEE)
						{
							const int iCritCmd = F::CritHack.PredictCmdNum(pLocal, pWeapon, pCmd);
							if (iCritCmd > 0)
							{
								iCritSeed = MD5_PseudoRandom(iCritCmd) & std::numeric_limits<int>::max();
								pCmd->random_seed = iCritSeed;
								pCmd->command_number = iCritCmd;
							}
							if (iCritCmd > 0)
								F::CritHack.BookSwingTransaction(iCritCmd, 1, pLocal, pWeapon);
						}
					}
				});
				const bool bAimOk = bPressOk && iResolveSeq >= iInject && iResolveSeq < iNowSeq
					&& PatchVerifiedCmd(iResolveSeq, [vAim, iPlantTick](CUserCmd* pCmd)
				{
					const Vec3 vOld = pCmd->viewangles;
					pCmd->buttons &= ~IN_ATTACK;
					pCmd->viewangles = vAim;
					if (iPlantTick > 0)
						pCmd->tick_count = iPlantTick;
					SDK::FixMovement(pCmd, vOld, pCmd->viewangles);
				});
				if (!bAimOk)
				{
					m_bRollingSendPrepared = true;
					CancelRollingSend();
					return false;
				}
				g_CombatTelemetry.LogEvent("MELEE_SWING_APPLIED", std::format(
					"{{\"cmd\":{},\"now\":{},\"age\":{},\"resolve\":{},\"aimYaw\":{:.2f},\"plant\":{},\"seed\":{}}}",
					iInject, iNowSeq, iNowSeq - iInject, iResolveSeq, vAim.y, iPlantTick, iCritSeed));
			}
		}
	}
	else if (!m_tRollingBatch.commit)
	{
		// Aged speculative input, and every command in a drain, are converted
		// to neutral anchor commands at the last safe moment. Preserve aim,
		// duck, weapon and other buttons.
		const std::size_t iNeutralCount = m_tRollingBatch.endSession ? m_tRollingBatch.count : 1;
		for (std::size_t i = 0; i < iNeutralCount; ++i)
		{
			const int iSequence = m_tRollingBatch.firstSequence + static_cast<int>(i);
			// The neutralised release must still carry a retroactive swing: the whole
			// point is that this command reaches the server with its attack bit, so
			// the smack lands when the window is released.
			const bool bRetroSwing = iSequence == m_iPendingSwingCmd;
			if (!PatchVerifiedCmd(iSequence, [bRetroSwing](CUserCmd* pCmd)
			{
				SetCommandMovement(pCmd, {});
				if (!bRetroSwing)
					pCmd->buttons &= ~IN_ATTACK;
			}))
			{
				m_bRollingSendPrepared = true;
				CancelRollingSend();
				return false;
			}
		}
	}

	m_bRollingSendPrepared = true;
	return true;
}

void CPacketBuffer::ConfirmRollingSend()
{
	if (!m_bRollingSendPrepared)
		return;
	const bool bCommit = m_tRollingBatch.commit;
	const bool bEndSession = m_tRollingBatch.endSession;
	const bool bShiftPath = !bCommit && !bEndSession;
	const std::size_t iShiftedCount = (bShiftPath && m_eRollOwner == ERollOwner::Peek) ? m_iRollingPatchedCount - 1 : 0;
	if (!m_tRollingWindow.ConfirmSent(m_tRollingBatch))
	{
		CancelRollingSend();
		m_bRollingDrainPending = true;
		return;
	}
	if (iShiftedCount && !m_tRollingWindow.ReplaceUnsent(m_aRollingShifted.data(), iShiftedCount))
	{
		g_CombatTelemetry.LogEvent("FAKEPEEK_ROLLING_SHIFT_FAILED", "{}");
		m_bRollingDrainPending = true;
	}
	m_bRollingSendPrepared = false;
	m_bRollingForceSend = false;
	m_iRollingPatchedCount = 0;
	m_tRollingBatch = {};
	m_iChokedRun = static_cast<int>(m_tRollingWindow.Size());
	if (bCommit)
	{
		if (m_bSwingRoll)
		{
			// Nothing peek-shaped happened: no pose was faked, so nothing to warp back
			// to and no backup to suppress.
			m_bSwingRoll = false, m_eRollOwner = ERollOwner::None;
		}
		else
		{
			m_bPeekCommitted = true;
			m_bSuppressBackupAfterCommit = true;
		}
	}
	if (bEndSession || bCommit)
	{
		m_bRollingCommitPending = m_bRollingDrainPending = false;
		m_iRollingDepth = 0;
		m_bSwingRoll = false, m_eRollOwner = ERollOwner::None;
		ClearRingEdits();
	}
}

void CPacketBuffer::Snapshot(CUserCmd* pCmd, bool bSendPacket)
{
	if (!pCmd || pCmd->command_number <= 0)
		return;

	const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
	if (iSequence <= 0)
		return;
	const int iSlot = iSequence % MULTIPLAYER_BACKUP;
	auto& t = m_tCmds[iSlot];
	t.iCommandNumber = iSequence; // This field identifies the input-ring sequence.
	s_aBufferedCommandNumbers[iSlot] = pCmd->command_number;
	t.iTickCount = pCmd->tick_count;
	t.vViewAngles = { pCmd->viewangles.x, pCmd->viewangles.y, pCmd->viewangles.z };
	t.flForwardMove = pCmd->forwardmove;
	t.flSideMove = pCmd->sidemove;
	t.flUpMove = pCmd->upmove;
	t.iButtons = pCmd->buttons;
	t.m_bChoked = !bSendPacket;

	if (m_tRollingWindow.Active())
	{
		// Live input, rewritten into every retained slot on the next send. This is
		// what makes the window read as "I have been walking this way the whole
		// time" instead of a rolling record of the last N ticks.
		m_tRollingInput = *pCmd;
		if (pCmd->buttons & IN_ATTACK2)
		{
			// Only the sniper rifles have a legal "latest" zoom position. Any other
			// IN_ATTACK2 (a spy's cloak press, for instance) must be left alone.
			const auto pRollingWeapon = H::Entities.GetWeapon();
			const int iWeaponID = pRollingWeapon ? pRollingWeapon->GetWeaponID() : 0;
			if (iWeaponID == TF_WEAPON_SNIPERRIFLE || iWeaponID == TF_WEAPON_SNIPERRIFLE_DECAP
				|| iWeaponID == TF_WEAPON_SNIPERRIFLE_CLASSIC)
			{
				// A zoom press landed inside the window. Remember how late it may be
				// placed: the standard rifle refuses to fire for 0.1s after Zoom()
				// (7 ticks), the Classic does not touch the primary attack (1 tick).
				m_bRollingZoomPending = true;
				m_iRollingScopeLead = iWeaponID == TF_WEAPON_SNIPERRIFLE_CLASSIC ? 1 : 7;
			}
		}
		// Attack eligibility of THIS command, recorded now (the only honest moment):
		// a backdated press written here later arms the server swing only if
		// PrimaryAttack was legal on this tick. Same predicate as the batch hold.
		{
			const auto pWeapon = H::Entities.GetWeapon();
			auto& slot = m_aMeleeHoldSlots[iSequence % MELEE_HOLD_SLOTS];
			slot.m_iSequence = iSequence;
			slot.m_iWeapon = pWeapon ? pWeapon->entindex() : 0;
			slot.m_bCanPrimary = pWeapon
				&& pWeapon->GetSlot() == SLOT_MELEE && pWeapon->GetWeaponID() != TF_WEAPON_KNIFE
				&& G::CanPrimaryAttack
				&& pWeapon->m_flSmackTime() <= 0.f
				&& pWeapon->m_flNextPrimaryAttack() <= I::GlobalVars->curtime;
		}
		if (!m_tRollingWindow.Append(iSequence, *pCmd))
		{
			m_bRollingDrainPending = true;
			g_CombatTelemetry.LogEvent("FAKEPEEK_ROLLING_APPEND_FAILED", std::format(
				"{{\"seq\":{},\"window\":{},\"lastReleased\":{}}}",
				iSequence, m_tRollingWindow.Size(), m_tRollingWindow.LastReleased()));
		}
		// A retroactive swing targets a command already inside the window: keep the
		// request until that command is released, and drop it only if it has fallen
		// out of the window (the swing could never land where we verified it).
		if (m_iPendingSwingCmd > 0 && m_tRollingWindow.Size()
			&& m_iPendingSwingCmd < m_tRollingWindow.At(0)->sequence)
			m_iPendingSwingCmd = 0;
		m_iChokedRun = static_cast<int>(m_tRollingWindow.Size());
		return;
	}

	if (bSendPacket)
	{
		m_iChokedRun = 0;
		m_iPendingSwingCmd = 0;
	}
	else
	{
		if (m_iChokedRun == 0)
			m_iRunStart = iSequence;
		m_iChokedRun++;
		m_iPendingSwingCmd = 0;
	}
}

const BufferedCmd_t* CPacketBuffer::Get(int iCommandNumber) const
{
	if (iCommandNumber <= 0)
		return nullptr;

	const auto& t = m_tCmds[iCommandNumber % MULTIPLAYER_BACKUP];
	return t.iCommandNumber == iCommandNumber ? &t : nullptr;
}

bool CPacketBuffer::PeekWantsChoke(CTFPlayer* pLocal) const
{
	// Rolling has its own sender; never fall back to ordinary fakelag for a
	// fake peek, since that would send the path when its choke limit expires.
	return false;
}

// The reach test on its own, so the choke decision and the roll decision can never
// disagree about whether the swing is physically possible.
bool CPacketBuffer::MeleeBufferReachable(CTFPlayer* pLocal, CTFWeaponBase* pWeapon) const
{
	if (!pLocal || !pWeapon)
		return false;

	// Same straight-line model the reach prune uses, for BOTH players. The horizon is
	// the FILL TIME and nothing more: the hold gains one command per tick, so a window
	// opened ResolveCommands() ticks before contact is exactly full on the tick the hit
	// becomes possible. A longer horizon primed far too early - the stream stayed choked
	// while the gap was still closing, and the window had to recycle before the enemy
	// ever arrived.
	float flSmackDelay = pWeapon->GetSmackDelay();
	if (flSmackDelay <= 0.f)
		return false;
	const int iHorizon = std::clamp(MeleeTiming::ResolveCommands(pWeapon), 2, MAX_COMMANDS);
	const float flMyTravel = MeleeReach::Travel(pLocal->m_vecVelocity().Length2D(),
		SDK::MaxSpeed(pLocal), iHorizon, !pLocal->m_hGroundEntity());

	float flRange = SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon);
	if (pLocal->m_flModelScale() > 1.f)
		flRange *= pLocal->m_flModelScale();

	const float flSeqTime = TICKS_TO_TIME(iHorizon);
	const Vec3 vEye = pLocal->GetShootPos();
	for (auto pEntity : H::Entities.GetGroup(EntityEnum::PlayerEnemy))
	{
		const auto pPlayer = pEntity->As<CTFPlayer>();
		if (!pPlayer->IsAlive() || pPlayer->IsAGhost() || pPlayer->IsInvulnerable())
			continue;
		const Vec3 vClosest = vEye.Clamp(pPlayer->m_vecOrigin() + pPlayer->m_vecMins(),
			pPlayer->m_vecOrigin() + pPlayer->m_vecMaxs());
		const float flGap = vEye.DistTo(vClosest);
		const float flTheirTravel = pPlayer->m_vecVelocity().Length2D() * flSeqTime;
		// Reachable now OR inside the resolve window: both cases want the ring. It used to
		// skip the "already in range" case so buffering would not add latency to a hit
		// that needed none - but the buffered path is what makes that hit resolve on the
		// NEWEST command instead of 13 ticks later, so skipping it disabled reverse
		// causality exactly at the moment it was worth using.
		if (flGap <= flRange + flMyTravel + flTheirTravel + 1.f)
			return true;
	}
	return false;
}

bool CPacketBuffer::MeleeWantsChoke(CTFPlayer* pLocal, CTFWeaponBase* pWeapon) const
{
	// The swing buffer is a roll now (StartSwingRoll), not an ordinary choke: choking
	// through fakelag delayed every command for a payoff the ring already provides
	// without touching movement.
	return false;
}

void CPacketBuffer::StartSwingRoll(CTFPlayer* pLocal, CTFWeaponBase* pWeapon)
{
	// Why the ring did not prime, at most once per 16 ticks. The ring is the transport the
	// stamp needs; without this, "reverse causality looks off" cannot be told apart from
	// one of these refusals, and none of them was observable.
	auto fWhy = [&](const char* szWhy) -> void
	{
		static int s_iLast = -1000;
		const int iTick = I::GlobalVars ? I::GlobalVars->tickcount : 0;
		if (iTick - s_iLast < 16)
			return;
		s_iLast = iTick;
		auto pChan = I::ClientState ? I::ClientState->m_NetChannel : nullptr;
		g_CombatTelemetry.LogEvent("MELEE_BUFFER_PRIME_REJECT", std::format(
			"{{\"why\":\"{}\",\"tick\":{},\"maxTicks\":{},\"choked\":{},\"chokedRun\":{},\"shift\":{},\"goal\":{},\"warp\":{},\"dt\":{},\"chan\":{},\"chokedPkts\":{},\"outSeq\":{},\"lastOut\":{}}}",
			szWhy, iTick, F::Ticks.m_iMaxUsrCmdProcessTicks,
			I::ClientState ? I::ClientState->chokedcommands : -1, m_iChokedRun,
			F::Ticks.m_iShiftedTicks, F::Ticks.m_iShiftedGoal,
			F::Ticks.m_bWarp ? 1 : 0, F::Ticks.m_bDoubletap ? 1 : 0,
			pChan ? 1 : 0, pChan ? int(pChan->m_nChokedPackets) : -1,
			pChan ? int(pChan->m_nOutSequenceNr) : -1,
			I::ClientState ? I::ClientState->lastoutgoingcommand : -1));
	};

	if (m_tRollingWindow.Active() || !pLocal || !pWeapon)
		return;
	// Permanent rolling window (user model): each tick is choked individually for the
	// full selected duration (ResolveCommands), the oldest leaving each tick. The stamp
	// slot (now - ResolveCommands) therefore always exists in steady state - no primer
	// timing prediction. The roll starts only on a tick a swing could legally start
	// (same gates as PrimeMeleeHold); it never rewrites movement, only the attack bit.
	// The toggle is checked HERE, not only in RunSwingRoll. Without it the ring still
	// started and drained every tick with the feature off, and CanMeleeBufferSwing saw
	// an active window and took its ring branch instead of the ordinary buffered-swing
	// path - which is why swing prediction stopped engaging with the buffer disabled.
	if (!MeleeTiming::SwingBufferAllowed() || F::AntiCheatCompatibility.Active())
		return;
	if (!pLocal->IsAlive())
		return;
	if (pWeapon->GetSlot() != SLOT_MELEE || pWeapon->GetWeaponID() == TF_WEAPON_KNIFE)
	{
		fWhy("weapon");
		return;
	}
	if (pWeapon->m_flSmackTime() > 0.f || !G::CanPrimaryAttack
		|| pWeapon->m_flNextPrimaryAttack() > I::GlobalVars->curtime)
	{
		fWhy("notready");
		return;
	}
	// One press per swing, same latch as PrimeMeleeHold: after a stamp the local
	// weapon can look ready again before the server update arrives.
	if (m_iBufferedSwingCmd > 0 && I::GlobalVars
		&& I::GlobalVars->tickcount - m_iBufferedSwingTick <= MeleeTiming::ResolveCommands(pWeapon) + 2)
		return;

	// RC economy (user): reverse causality costs ZERO bank ticks - it runs at
	// any bank, including zero, because the stamp spends only the held window.
	// A sufficient bank must therefore never refuse the primer (the old
	// "shift can smack, skip buffering" gate inverted the economy: warp spent
	// ~13 bank ticks on hits the free stamp could have made). When the stamp
	// cannot fire, warp/DT behavior is unchanged - the hold yields its packet
	// budget to the warp gate (warp-bank cancel) and to any executing burst.
	const int iSmackTicks = MeleeTiming::SmackResolveCommands(pWeapon);

	auto pNetChan = I::ClientState ? I::ClientState->m_NetChannel : nullptr;
	const int iLimit = std::min(F::Ticks.m_iMaxUsrCmdProcessTicks, MAX_NEW_COMMANDS);
	if (iLimit < 2 || !I::ClientState || I::ClientState->chokedcommands != 0
		|| m_iChokedRun != 0 || F::Ticks.m_iShiftedTicks != F::Ticks.m_iShiftedGoal
		|| F::Ticks.m_bWarp || F::Ticks.m_bDoubletap
		|| !pNetChan || pNetChan->m_nChokedPackets != 0
		|| pNetChan->m_nOutSequenceNr != I::ClientState->lastoutgoingcommand + 1)
	{
		fWhy("transport");
		return;
	}

	// The stamp lands on the oldest retained command, so the ring only needs to exist with
	// at least a couple of slots; the offset itself is clamped in CanMeleeBufferSwing.
	if (NewCommandChokeLimitFor(F::Ticks.m_iMaxUsrCmdProcessTicks) < 3)
	{
		fWhy("nclimit");
		return;
	}

	// The ring is sized by what the swing NEEDS, not by what the window could hold. Holding is
	// pure added latency (the commands are simply late to the server), so the only reason to
	// hold is to place the press a windup into the past: SmackResolveCommands + 1 commands.
	// The full capacity (PacketTiming::Capacity(), sv_maxusrcmdprocessticks - 1) is the
	// ceiling, never the request - asking for it would buy nothing and delay everything.
	const int iNeed = iSmackTicks + 1;
	const int iDepthWanted = PacketTiming::DepthFor(iNeed);
	if (iDepthWanted < 2)
	{
		fWhy("depth");
		return;
	}
	const std::size_t iDepth = static_cast<std::size_t>(iDepthWanted);
	if (!m_tRollingWindow.Begin(I::ClientState->lastoutgoingcommand, iDepth))
	{
		fWhy("begin");
		return;
	}
	m_bSwingRoll = true, m_eRollOwner = ERollOwner::Swing;
	m_iRollingDepth = static_cast<int>(iDepth);
	m_bRollingSendPrepared = m_bRollingCommitPending = m_bRollingDrainPending = false;
	m_bRollingForceSend = false;
	m_bRollingZoomPending = false;
	m_iRollingScopeLead = 7;
	m_iPeekMovementTicks = 0;
	m_bSnapValid = false;
	g_CombatTelemetry.LogEvent("MELEE_BUFFER_ROLL_START", std::format(
		"{{\"seq\":{},\"need\":{},\"depth\":{},\"cap\":{},\"smack\":{}}}",
		I::ClientState->lastoutgoingcommand + 1, iNeed, m_iRollingDepth,
		PacketTiming::Capacity(), iSmackTicks));
}

void CPacketBuffer::RunSwingRoll(CTFPlayer* pLocal, CUserCmd* pCmd, bool* pSendPacket)
{
	// Failsafe first: a roll that holds commands and never releases them freezes the
	// connection - every packet stops, movement dies, and the game is unplayable until
	// the DLL is unloaded. If the choke has been pinned at the window depth for longer
	// than the window can legitimately hold, force the drain; if it is still pinned after
	// that, drop the window entirely and hand the stream back to the client.
	if (m_tRollingWindow.Active())
	{
		static int s_iPinned = 0;
		const int iDepth = std::max(m_iRollingDepth, 1);
		if (I::ClientState && I::ClientState->chokedcommands >= iDepth)
			++s_iPinned;
		else
			s_iPinned = 0;

		if (s_iPinned == iDepth + 8)
		{
			m_bRollingDrainPending = true;
			m_bRollingForceSend = true;
		}
		if (s_iPinned > iDepth * 2 + 16)
		{
			s_iPinned = 0;
			g_CombatTelemetry.LogEvent("MELEE_BUFFER_STALL_ABORT", std::format(
				"{{\"depth\":{},\"choked\":{},\"lastOut\":{}}}", iDepth,
				I::ClientState ? I::ClientState->chokedcommands : -1,
				I::ClientState ? I::ClientState->lastoutgoingcommand : -1));
			m_tRollingWindow = {};
			m_iRollingDepth = 0;
			m_bSwingRoll = false, m_eRollOwner = ERollOwner::None;
			m_bRollingSendPrepared = m_bRollingCommitPending = m_bRollingDrainPending = false;
			m_bRollingForceSend = false;
			*pSendPacket = true;
			return;
		}
	}

	CTFWeaponBase* pWeapon = H::Entities.GetWeapon();
	// Permanent while RC owns the stream: the window does not end when the foe leaves
	// reach (that timing prediction is what the rolling model removes). It ends only
	// when a higher tier executes (DT burst / warp owns the stream - those drain the
	// window and take over) or the feature dies.
	const bool bKeep = MeleeTiming::SwingBufferAllowed() && !F::AntiCheatCompatibility.Active()
		&& pLocal && pLocal->IsAlive() && pWeapon && pWeapon->GetSlot() == SLOT_MELEE
		&& pWeapon->GetWeaponID() != TF_WEAPON_KNIFE
		&& !F::Ticks.m_bDoubletap && !F::Ticks.m_bWarp;

	if (!bKeep)
	{
		if (!m_tRollingWindow.Size())
		{
			m_tRollingWindow.StopEmpty();
			m_iRollingDepth = 0;
			m_bSwingRoll = false, m_eRollOwner = ERollOwner::None;
			*pSendPacket = true;
			return;
		}
		// Release what we hold. The pending attack (if any) is stamped by
		// ApplyPendingMeleeSwing into the oldest command, which is what makes the
		// swing retroactive instead of predicted.
		m_bRollingDrainPending = true;
	}
	*pSendPacket = RollingShouldSend();
}

bool CPacketBuffer::CanMeleeBufferSwing(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, int& iSwingOffset)
{
	iSwingOffset = 0;
	// Why the buffered swing was refused, at most once per 8 ticks while the buffered
	// path is armed. Without this, "reverse causality behaves like it is off" is
	// indistinguishable from one sub-check silently saying no.
	auto fReject = [&](const char* szWhy) -> bool
	{
		static int s_iLast = -1000;
		const int iTick = I::GlobalVars ? I::GlobalVars->tickcount : 0;
		if (MeleeTiming::SwingBufferAllowed() && iTick - s_iLast >= 8)
		{
			s_iLast = iTick;
			g_CombatTelemetry.LogEvent("MELEE_BUFFER_REJECT", std::format(
				"{{\"why\":\"{}\",\"tick\":{},\"roll\":{},\"depth\":{},\"size\":{},\"choked\":{},\"smack\":{:.3f},\"nextPri\":{:.3f},\"canPri\":{},\"shift\":{},\"goal\":{},\"dt\":{},\"warp\":{}}}",
				szWhy, iTick, m_bSwingRoll ? 1 : 0, m_iRollingDepth,
				m_tRollingWindow.Active() ? int(m_tRollingWindow.Size()) : -1,
				I::ClientState ? I::ClientState->chokedcommands : -1,
				pWeapon ? pWeapon->m_flSmackTime() : -1.f,
				pWeapon ? pWeapon->m_flNextPrimaryAttack() : -1.f,
				G::CanPrimaryAttack ? 1 : 0, F::Ticks.m_iShiftedTicks, F::Ticks.m_iShiftedGoal,
				F::Ticks.m_bDoubletap ? 1 : 0, F::Ticks.m_bWarp ? 1 : 0));
		}
		return false;
	};

	if (!MeleeTiming::SwingBufferAllowed() || F::AntiCheatCompatibility.Active())
		return false;
	if (!pLocal || !pLocal->IsAlive() || !pWeapon || pWeapon->GetSlot() != SLOT_MELEE || pWeapon->GetWeaponID() == TF_WEAPON_KNIFE)
		return fReject("weapon");
	if (pWeapon->m_flSmackTime() > 0.f || !G::CanPrimaryAttack)
		return fReject("notready");
	// A held mouse button is the player's own swing, not something to buffer: it must leave
	// on its own tick. Priming under it would open and close a window every tick.
	if (G::CurrentUserCmd && (G::CurrentUserCmd->buttons & IN_ATTACK))
		return fReject("userpress");
	// One press per swing. Locally the weapon still reads smack < 0 until the server's
	// update arrives, so without this latch every tick re-stamped a NEW command: the log
	// showed 1090 stamps in seconds, the server received an attack on every command (the
	// attack-sound spam) and prediction never agreed a swing was in progress. Hold until
	// the resolve window passes or the damage event clears the latch.
	if (m_iBufferedSwingCmd > 0 && I::GlobalVars
		&& I::GlobalVars->tickcount - m_iBufferedSwingTick <= MeleeTiming::ResolveCommands(pWeapon) + 2)
		return fReject("inflight");
	if (F::Ticks.m_bDoubletap || F::Ticks.m_bWarp || F::Ticks.m_bRecharge || F::Ticks.m_iShiftedTicks != F::Ticks.m_iShiftedGoal)
		return fReject("transport");

	const float flSmackDelay = pWeapon->GetSmackDelay();
	if (flSmackDelay <= 0.f)
		return fReject("delay");

	// One convention (MeleeTiming): the press is written exactly ResolveCommands() back, so
	// the smack resolves on the command leaving THIS tick - the only one that can carry the
	// proven aim and the record tick_count. That distance is the delay in ticks PLUS ONE
	// (strict '>' in tf_weaponbase_melee.cpp:382): 14 at 0.2 s, not 13. One command short
	// and the smack runs on the next packet's first command, with live angles.
	const int iResolveCommands = MeleeTiming::ResolveCommands(pWeapon);
	iSwingOffset = iResolveCommands;

	// The window is armed by the CONSUMER, on its own swing-trace forecast: the aimbot opens
	// it on the one tick whose windup ends when the target actually enters the trace. The
	// buffer does not guess reach here - guessing armed the window ~12 ticks early, the fill
	// finished, and the ordinary press won while the window was still filling.
	const bool bRollingTransport = m_tRollingWindow.Active() && m_bSwingRoll;
	if (!m_bMeleeHold && !bRollingTransport)
		return fReject("priming");
	if ((bRollingTransport ? m_iRollingDepth : m_iMeleeHoldDepth) < iSwingOffset)
		return fReject("depth");

	// The backdated slot must be a command the server has never seen, and it must have
	// been attack-eligible when it was created (review fix 3). Under-buffered windows are
	// refused here and the ordinary press is allowed to win that tick.
	if (I::ClientState->chokedcommands < iSwingOffset)
		return fReject("filling");
	const int iNowCmd = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
	const int iInjectCmd = iNowCmd - iSwingOffset;
	if (iInjectCmd <= I::ClientState->lastoutgoingcommand)
		return fReject("gone");
	if (!MeleeHoldSlotEligible(iInjectCmd))
		return fReject("slot");

	const float flPastCurTime = TICKS_TO_TIME(pLocal->m_nTickBase() - iSwingOffset);
	if (pWeapon->m_flNextPrimaryAttack() > flPastCurTime)
		return fReject("cooldown");
	return true;
}

void CPacketBuffer::RequestMeleeSwing(int iInjectCommandNumber, const Vec3& vAimAngles, int iTickCount, const Vec3& vOriginalAngles)
{
	// Second gate behind CanMeleeBufferSwing: the hold is transport, and it will not carry
	// a swing it is not allowed to carry.
	if (!MeleeTiming::SwingBufferAllowed())
		return;
	if (m_bMeleeHold)
		RequestMeleeHoldSwing(iInjectCommandNumber, vAimAngles, iTickCount, vOriginalAngles);
	// Rolling transport: the edit is applied on the way out (PrepareRollingSend),
	// press on the backdated cmd, aim+plant on the resolving cmd. The staged
	// values must survive until that send - same tick in steady state.
	m_iPendingSwingCmd = iInjectCommandNumber;
	m_vPendingSwingAim = vAimAngles;
	m_iPendingSwingTick = iTickCount;
	m_iBufferedSwingCmd = iInjectCommandNumber;
	m_iBufferedSwingTick = I::GlobalVars ? I::GlobalVars->tickcount : 0;
	g_CombatTelemetry.LogEvent("MELEE_SWING_BUFFERED", std::format(
		"{{\"cmd\":{},\"now\":{},\"age\":{},\"rolling\":{},\"depth\":{}}}",
		iInjectCommandNumber,
		I::ClientState ? I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1 : 0,
		(I::ClientState ? I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1 : 0) - iInjectCommandNumber,
		m_tRollingWindow.Active() ? 1 : 0, m_iRollingDepth));
	// Fakelag attack rule: the moment a swing is stamped, UNCHOKE EVERYTHING held.
	// The press (backdated) and the resolving cmd (aim + planted tick) must reach
	// the server in one datagram so it processes the sequence in order and the
	// smack executes on the resolving cmd this tick - not 14 ticks later when
	// that cmd would age out alone. Drain sends all retained originals; the
	// pending edit (press + resolving patches in PrepareRollingSend) rides it.
	if (m_tRollingWindow.Active())
		m_bRollingDrainPending = true;
}

void CPacketBuffer::OnMeleeDamage(int iDamage, int iVictim)
{
	if (!m_iBufferedSwingCmd || !I::GlobalVars)
		return;
	const int iAge = I::GlobalVars->tickcount - m_iBufferedSwingTick;
	// One swing can only produce one damage event; anything later is a different
	// attack and must not be credited to the buffered one.
	if (iAge < 0 || iAge > 20)
		return;
	// Distance to the CLOSEST AABB point at the tick the damage registered, from the same
	// eye the swing was aimed with. This is the number that says "was the hit inside the
	// swing reach when it landed"; eye-to-origin is logged as `dist` next to it.
	float flGap = -1.f, flDist = -1.f;
	if (auto pLocal = H::Entities.GetLocal(); pLocal && I::ClientEntityList)
	{
		if (auto pCli = I::ClientEntityList->GetClientEntity(iVictim))
		{
			if (auto pEntity = pCli->As<CBaseEntity>())
			{
				const Vec3 vEye = pLocal->GetShootPos();
				const Vec3 vOrigin = pEntity->m_vecOrigin();
				flGap = vEye.DistTo(vEye.Clamp(vOrigin + pEntity->m_vecMins(), vOrigin + pEntity->m_vecMaxs()));
				flDist = vEye.DistTo(vOrigin);
			}
		}
	}
	g_CombatTelemetry.LogEvent("MELEE_SWING_LANDED", std::format(
		"{{\"cmd\":{},\"age\":{},\"dmg\":{},\"victim\":{},\"gap\":{:.1f},\"dist\":{:.1f}}}",
		m_iBufferedSwingCmd, iAge, iDamage, iVictim, flGap, flDist));
	m_iBufferedSwingCmd = 0;
}

void CPacketBuffer::ApplyPendingMeleeSwing(int iReleaseCommandNumber)
{
	if (m_iPendingSwingCmd <= 0)
		return;
	if (!MeleeTiming::SwingBufferAllowed())
	{
		m_iPendingSwingCmd = 0;
		return;
	}

	const int iInjectCmd = m_iPendingSwingCmd;
	m_iPendingSwingCmd = 0;

	// Inside a rolling window the injected command is one of the retained slots, so
	// the floor is the window's oldest sequence; outside it, the choked run's start.
	const int iFloor = m_tRollingWindow.Active() && m_tRollingWindow.Size()
		? m_tRollingWindow.At(0)->sequence : m_iRunStart;
	if (iInjectCmd < iFloor || iInjectCmd >= iReleaseCommandNumber)
		return;

	PatchVerifiedCmd(iInjectCmd, [](CUserCmd* pCmd)
	{
		pCmd->buttons |= IN_ATTACK;
	});
	g_CombatTelemetry.LogEvent("MELEE_SWING_APPLIED", std::format(
		"{{\"cmd\":{},\"age\":{},\"release\":{}}}",
		iInjectCmd, iReleaseCommandNumber - iInjectCmd, iReleaseCommandNumber));
}

void CPacketBuffer::RunPeek(CTFPlayer* pLocal, CUserCmd* pCmd, bool* pSendPacket)
{
	if (!pLocal || !pCmd || !pSendPacket)
		return;

	// ── HARD GATE ────────────────────────────────────────────────────────────
	// Fakelag -> Fake lag buffer off means the packet buffer does not exist: no
	// window may hold commands, nothing may be staged into one, no press may be
	// stamped retroactively. Any window left over is DESTROYED (not drained) and
	// the packet is sent, so client and server agree on the very next command.
	if (!Vars::Fakelag::FakeLagBuffer.Value)
	{
		if (m_tRollingWindow.Active())
		{
			CancelRollingSend();
			if (m_bSnapValid && !m_bPeekCommitted && !m_bSwingRoll)
				RestoreAnchorPose(pLocal);
			m_tRollingWindow = {};
			m_iRollingDepth = 0;
			m_bRollingSendPrepared = m_bRollingCommitPending = m_bRollingDrainPending = false;
			m_bRollingForceSend = false;
			m_bPeekBudgetExhausted = m_bPeekOwnsMovement = false;
			m_bPeekCommitted = m_bPeekReturning = m_bPeekRun = false;
			m_iPeekMovementTicks = m_iPeekTicks = 0;
			m_bSwingRoll = false, m_eRollOwner = ERollOwner::None;
			g_CombatTelemetry.LogEvent("BUFFER_DISALLOWED_ABORT", std::format(
				"{{\"choked\":{},\"pending\":{}}}",
				I::ClientState ? I::ClientState->chokedcommands : 0, RollingPendingCount()));
		}
		// Drop anything a previous session staged for the melee consumer.
		m_iPendingSwingCmd = 0;
		ClearRingEdits();
		*pSendPacket = true;
		return;
	}

	// A swing roll never touches the pose or the movement, so it must run before the
	// fake-peek enable check (which would otherwise drain the window the moment Fake
	// peek is off).
	if (m_bSwingRoll)
	{
		RunSwingRoll(pLocal, pCmd, pSendPacket);
		return;
	}

	// The roll has ended and the peek was never committed: the server still has us
	// at the anchor, so put the local player back there exactly once. After a
	// commit the server is at the peek, so the local pose stays where it is.
	if (!m_tRollingWindow.Active() && m_bSnapValid && !m_bPeekCommitted && !m_bSwingRoll)
		RestoreAnchorPose(pLocal);

	// Server-visible vs local pose, sampled (every 4th tick) and only while
	// capturing. This is what the fake-peek unit test asserts on: while the roll is
	// healthy the server origin must stay at the anchor while the local origin is
	// out at the peek.
	if (g_CombatTelemetry.IsCapturing())
	{
		static int s_iLastPoseTick = -8;
		const int iPoseTick = I::GlobalVars ? I::GlobalVars->tickcount : 0;
		if (iPoseTick - s_iLastPoseTick >= 4)
		{
			s_iLastPoseTick = iPoseTick;
			const auto tPose = GetRollingDebug(pLocal);
			if (tPose.m_bActive || tPose.m_bServerValid)
			{
				g_CombatTelemetry.LogEvent("FAKEPEEK_POSE", std::format(
					"{{\"act\":{},\"pend\":{},\"rel\":{},\"srv\":[{:.2f},{:.2f},{:.2f}],\"loc\":[{:.2f},{:.2f},{:.2f}],\"anc\":[{:.2f},{:.2f},{:.2f}]}}",
					tPose.m_bActive ? 1 : 0, tPose.m_iPending, tPose.m_iLastReleased,
					tPose.m_vServerOrigin.x, tPose.m_vServerOrigin.y, tPose.m_vServerOrigin.z,
					tPose.m_vLocalOrigin.x, tPose.m_vLocalOrigin.y, tPose.m_vLocalOrigin.z,
					tPose.m_vAnchorOrigin.x, tPose.m_vAnchorOrigin.y, tPose.m_vAnchorOrigin.z));
			}
		}
	}

	if (!Vars::AutoPeek::Enabled.Value || !Vars::AutoPeek::FakePeek.Value || !m_bPeekPlaced)
	{
		if (m_tRollingWindow.Active())
		{
			if (!m_tRollingWindow.Size())
			{
				m_tRollingWindow.StopEmpty();
				m_iRollingDepth = 0;
			}
			else
			{
				m_bRollingCommitPending = false;
				m_bRollingDrainPending = true;
			}
			m_bPeekOwnsMovement = true;
			*pSendPacket = RollingShouldSend();
			return;
		}
		m_bPeekCommitted = m_bPeekReturning = m_bPeekRun = false;
		m_bPeekBudgetExhausted = false;
		m_iPeekMovementTicks = 0;
		m_iPeekTicks = 0;
		return;
	}

	const bool bMovingInput = fabsf(pCmd->forwardmove) > 1.f || fabsf(pCmd->sidemove) > 1.f
		|| (pCmd->buttons & IN_JUMP);
	if (m_tRollingWindow.Active())
	{
		const bool bCommitAttack = G::Attacking == 1 || HasPendingMeleeSwing();
		if (bCommitAttack)
		{
			// Once the movement budget is spent, attack from the frozen endpoint;
			// do not smuggle one extra movement tick into the commit burst.
			if (m_bPeekBudgetExhausted)
			{
				m_bPeekOwnsMovement = true;
			}
			m_bRollingCommitPending = true;
			m_bPeekReturning = false;
			g_CombatTelemetry.LogEvent("FAKEPEEK_ROLLING_COMMIT_REQUEST", std::format(
				"{{\"seq\":{},\"pending\":{},\"attack\":{}}}",
				I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
				m_tRollingWindow.Size() + 1, G::Attacking == 1 ? 1 : 0));
		}
		else if (m_bPeekBudgetExhausted)
		{
			m_bPeekOwnsMovement = true;
		}
		// Budget is spent by MOVEMENT, not by elapsed ticks: standing still behind
		// the anchor must not burn the window and then freeze the player.
		else if (bMovingInput && ++m_iPeekMovementTicks >= m_iRollingDepth)
			m_bPeekBudgetExhausted = true;
		SnapLocalToWindow(pLocal);
		*pSendPacket = RollingShouldSend();
		m_bPeekRun = m_iPeekMovementTicks > 0 || m_tRollingWindow.Size() > 0;
		return;
	}

	if (!m_bPeekCommitted && !m_bPeekReturning)
	{
		// PrePrediction owns the decision to start a roll, and it is the only place
		// that freezes the command - and only on the tick a roll really started.
		// Freezing here on movement input alone was the bug: whenever StartRolling
		// refused (channel busy, velocity above its start gate) the player was
		// pinned in place with nothing recorded.
		return;
	}

	const bool bAtPivot = pLocal->m_vecOrigin().DistTo2D(m_vPeekPivot) < 8.f;
	if (bAtPivot && (m_bPeekCommitted || (!m_bPeekRun && (m_bPeekReturning || !bMovingInput))))
	{
		m_bPeekCommitted = m_bPeekReturning = m_bPeekRun = false;
		m_bPeekBudgetExhausted = false;
		m_iPeekMovementTicks = 0;
		m_iPeekTicks = 0;
		return;
	}

	const bool bCommitAttack = G::Attacking == 1 || HasPendingMeleeSwing();
	if (bCommitAttack)
	{
		if (!m_bPeekCommitted)
			g_CombatTelemetry.LogEvent("FAKEPEEK_COMMIT", std::format(
				"{{\"seq\":{},\"first\":{},\"choked\":{},\"pendingMelee\":{}}}",
				I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
				m_iRunStart, I::ClientState->chokedcommands, HasPendingMeleeSwing() ? 1 : 0));
		m_bPeekCommitted = true;
		m_bPeekReturning = false;
		m_iPeekTicks = 0;
		*pSendPacket = true;
	}
	else if (!m_bPeekCommitted && !m_bPeekReturning)
	{
		m_bPeekRun = true;
		const int iMaxChoke = FakePeekChokeLimit();
		const bool bOverDist = pLocal->m_vecOrigin().DistTo2D(m_vPeekPivot) > Vars::AutoPeek::FakePeekWindow.Value;
		const bool bOverChoke = I::ClientState->chokedcommands >= iMaxChoke || m_iChokedRun >= iMaxChoke;
		const bool bBlocked = !CanWalkStraight(pLocal, m_vPeekPivot, pLocal->m_vecOrigin());
		if (bOverDist || bOverChoke || bBlocked)
			m_bPeekReturning = true;
	}

	if ((m_bPeekCommitted || m_bPeekReturning) && ++m_iPeekTicks > 66)
	{
		m_bPeekCommitted = m_bPeekReturning = m_bPeekRun = false;
		m_iPeekTicks = 0;
	}

	if (m_bPeekReturning && m_iPeekTicks == 1)
	{
		m_bPeekOwnsMovement = true;
		*pSendPacket = true;
	}

	if (m_bPeekCommitted && !F::AntiCheatCompatibility.Active())
	{
		F::Ticks.m_bWarp = true;
		F::Ticks.m_eWarpOwner = EWarpOwner::Peek;
		F::Ticks.m_iShiftedGoal = 0;
	}

	if (m_bPeekCommitted && !bCommitAttack)
	{
		SDK::WalkTo(pCmd, pLocal, m_vPeekPivot);
		pCmd->buttons &= ~IN_JUMP;
		const int iMaxChoke = FakePeekChokeLimit();
		if (!F::AntiCheatCompatibility.Active() && m_iChokedRun < iMaxChoke)
			*pSendPacket = false;
	}
}

bool CPacketBuffer::DropChokedRun(int iRunStart, int iCommandNumber)
{
	// Validate the complete run before changing any of it. A partial wipe must
	// never be mistaken for a safely cancelled fake peek.
	for (int i = iRunStart; i < iCommandNumber; i++)
		if (!CanPatchBufferedCmd(i))
			return false;

	for (int i = iRunStart; i < iCommandNumber; i++)
	{
		if (!PatchVerifiedCmd(i, [](CUserCmd* pCmd)
		{
			pCmd->forwardmove = pCmd->sidemove = pCmd->upmove = 0.f;
			pCmd->buttons &= ~(IN_JUMP | IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT);
		}))
			return false;
	}
	return true;
}

void CPacketBuffer::Release(CUserCmd* pCmd, bool bSendPacket)
{
	if (!pCmd || !bSendPacket)
		return;

	if (m_bPeekRun && !m_bPeekCommitted)
	{
		const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
		if (m_iChokedRun > 0 && !DropChokedRun(m_iRunStart, iSequence))
		{
			// Do not silently send a partially cancelled path to the server.
			G::SendPacket = false;
			g_CombatTelemetry.LogEvent("FAKEPEEK_CANCEL_FAILED", std::format(
				"{{\"first\":{},\"last\":{},\"choked\":{}}}", m_iRunStart, iSequence, m_iChokedRun));
			static bool bWarned = false;
			if (!bWarned)
			{
				SDK::Output("fakepeek", "Cannot safely cancel buffered movement; disable FakePeek and reconnect.", ERROR_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST | OUTPUT_DEBUG);
				bWarned = true;
			}
			return;
		}
		// The current command is not in the saved run yet, but is part of the
		// packet too. Keep duck, aim and weapon buttons; cancel only movement.
		pCmd->forwardmove = pCmd->sidemove = pCmd->upmove = 0.f;
		pCmd->buttons &= ~(IN_JUMP | IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT);
		auto& tVerified = I::Input->m_pVerifiedCommands[iSequence % MULTIPLAYER_BACKUP];
		tVerified.m_cmd = *pCmd;
		tVerified.m_crc = BufferedCommandChecksum(tVerified.m_cmd);
		if (I::Prediction)
			I::Prediction->m_nCommandsPredicted = 0;
		static float flLastCancelLog = -1.f;
		const float flNow = I::GlobalVars->realtime;
		if (flNow < flLastCancelLog || flLastCancelLog < 0.f || flNow - flLastCancelLog >= 1.f)
		{
			flLastCancelLog = flNow;
			g_CombatTelemetry.LogEvent("FAKEPEEK_CANCEL", std::format(
				"{{\"first\":{},\"last\":{},\"choked\":{}}}", m_iRunStart, iSequence, m_iChokedRun));
		}
		m_bPeekRun = false;
		m_iPendingSwingCmd = 0;
		return;
	}
	if (m_iChokedRun <= 0)
	{
		m_bPeekRun = false;
		m_iPendingSwingCmd = 0;
		return;
	}
	m_bPeekRun = false;

	const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
	ApplyPendingMeleeSwing(iSequence);

	if (!Vars::Fakelag::FakeDuck.Value || F::AntiCheatCompatibility.Active())
		return;
	// A committed melee plan replays exact validated movement at exact speeds,
	// and FakeDuck would force crouch (1/3 walk speed) on top of it: same
	// input, different physics, guaranteed divergence. Fake-duck yields while
	// a melee plan owns the stream; use it only where no validated plan does.
	if (F::AutoTrickstab.IsCommitting()
		|| (F::Ticks.m_bWarp && F::Ticks.m_eWarpOwner == EWarpOwner::Melee))
		return;

	for (int i = m_iRunStart; i < iSequence; i++)
	{
		PatchVerifiedCmd(i, [](CUserCmd* pEdit)
		{
			pEdit->buttons |= IN_DUCK;
		});
	}
}
