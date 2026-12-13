#include "AutoTrickstab.h"
#include "MeleeReach.h"
#include "MeleePreview.h"
#include "AimbotMelee.h"
#include "CombatTelemetry.h"
#include "MeleePlanPolicy.h"
#include "MeleePlanningCapture.h"
#include "../../../Utils/Profiler/Profiler.h"

#include "../AimbotGlobal/AimbotGlobal.h"
#include "../../Simulation/MovementSimulation/MovementSimulation.h"
#include "../../Ticks/Ticks.h"
#include "../../Misc/Misc.h"
#include "../../Backtrack/Backtrack.h"
#include "../../CritHack/CritRefillSettings.h"
#include "../../CritHack/CritHack.h"
#include "../../AntiCheatCompatibility/AntiCheatCompatibility.h"
#include "../../Createmove/CommandMovement.h"
#include "MeleeSwingTrace.h"
#include "../../EnginePrediction/EnginePrediction.h"
#include "../../EnginePrediction/Doors.h"
#include <chrono>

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
// sqrt(3): corner reach of the +/-18 swing hull against the foe's AABB.
#define TRICKSTAB_SQRT3 1.7320508f
// Extra reach pad beyond the hull corner when pre-filtering stab reach.
#define TRICKSTAB_STAB_PAD 10.f
// Minkowski steering pad: radius cushion grows with speed, clamped (HU).
#define TRICKSTAB_STEER_PAD_K 0.015f
#define TRICKSTAB_STEER_PAD_MIN 1.5f
#define TRICKSTAB_STEER_PAD_MAX 4.f
// Arrival tolerance (HU) for the final stopped-time stab tick.
// Straight-warp candidate score: beats any orbit path in the tie-break.
#define TRICKSTAB_STRAIGHT_SCORE 2.0f
#define TRICKSTAB_ARRIVAL_EPS 16.f
// Execution honesty: the replayed position must track the plan ~1:1 (median
// drift is ~0.3 HU). Two consecutive ticks past this means the sim and the
// game disagree about the world (stairs the sim climbed but the game didn't,
// a wall the sim slipped) and the arrival geometry is void.
#define TRICKSTAB_DIVERGE_ABORT 10.f
// Side hysteresis: one commit owns one side (left/right/forward). After an
// abort, the same target may not be re-claimed from a different side inside
// this window - that flicker is what reads as random air swings.
#define TRICKSTAB_SIDE_HYSTERESIS 45
// Arrival slack: the claim needs this many CONSECUTIVE hittable steps ending
// at the arrival, so a tick of release jitter or foe movement still lands on a
// verified step instead of a lone graze.
#define TRICKSTAB_MIN_HITTABLE_TICKS 2
// Minimum behind margin for a claim. Measured (KNIFE_TRUTH + PLAYER_HURT events):
// every failure at 0.3 sat at behind-dot 0.30-0.34 (~72 deg off dead-behind) -
// corner-graze whiffs and server-rejected backstabs (40-dmg body hits) from
// arc-boundary jitter; kills at >=0.4 were solid. 0.5 keeps claims within 60 deg
// of dead-behind where the aim hits a box face, not a corner, and the server's
// positional dot>0 check has ~30 deg of buffer. Fewer claims, ~zero misses.
#define TRICKSTAB_MIN_BEHIND 0.6f
// Tick-skip sync tolerance: if the pre-move origin already sits on the next
// plan point (within this), the plan is one step behind reality.
#define TRICKSTAB_SYNC_TOL 2.f
// Arrival slack: a claim needs this many CONSECUTIVE hittable ticks ending at
// the arrival, not one graze tick. A single-tick hit means any 1-tick error
// (early/late release, foe jitter, 1-tick sim/exec drift) voids the stab, and
// telemetry shows exactly that: press-tick geometry verified, live swing
// whiffs. 2 is the default: arrival plus one tick of margin on either side.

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
	return MeleeRcsCoastNoCollision(tStorage);
}

// Mirror the player's held jump into the sim so planned inputs match what the
// engine will execute: same StepTick hop path the game uses, no separate jump
// model. Without this a held spacebar means the sim walks while the game
// bunny-hops (or vice versa) and every arrival is wrong. Read from the
// pristine user command, never the feature-modified one.
static void TrickstabSimHop(MoveStorage& tStorage)
{
	if (G::OriginalCmd.buttons & IN_JUMP)
	{
		tStorage.m_bBunnyHop = true;
		tStorage.m_iHopTicks = 0;
	}
	// Seed the engine's jump edge-lock from the live input so the sim's first
	// jump decision matches reality: CheckJumpButton refuses to re-jump while
	// IN_JUMP is already in m_nOldButtons (held), until it is released.
	tStorage.m_MoveData.m_nOldButtons = G::OriginalCmd.buttons;
}

// Real bhop drive: press jump only while on ground AND only when the engine's
// jump edge-lock is clear (only when needed, never spam). If the lock is set
// (held), release this tick to clear it so the next ground tick can jump; in the
// air we also release. That re-jumps on every landing and preserves momentum
// without pogo-sticking or button spam. Sim and replay use the identical rule.
static bool TrickstabHopJump(const MoveStorage& tStorage)
{
	return tStorage.m_bBunnyHop && tStorage.m_bOnGround
		&& !(tStorage.m_MoveData.m_nOldButtons & IN_JUMP);
}

static constexpr std::array<float, 2> TrickstabMoveWorld(float flC, float flS, float flForward, float flSide)
{
	return { flForward * flC + flSide * flS, flForward * flS - flSide * flC };
}
static constexpr std::array<float, 2> TrickstabMoveCommand(float flC, float flS, float flX, float flY)
{
	return { flX * flC + flY * flS, flX * flS - flY * flC };
}
static_assert(TrickstabMoveWorld(1.f, 0.f, 100.f, 50.f)[0] == 100.f);
static_assert(TrickstabMoveWorld(1.f, 0.f, 100.f, 50.f)[1] == -50.f);
static_assert(TrickstabMoveCommand(0.f, 1.f, 100.f, -50.f)[0] == -50.f);
static_assert(TrickstabMoveCommand(0.f, 1.f, 100.f, -50.f)[1] == 100.f);
static constexpr int TrickstabPlanIndex(int iLength, int iRemaining) { return iLength - iRemaining; }
static_assert(TrickstabPlanIndex(10, 9) == 1 && TrickstabPlanIndex(10, 0) == 10);

static Vec3 TrickstabWorldMove(float flYaw, float flForward, float flSide)
{
	const float flRad = flYaw * TRICKSTAB_DEG2RAD;
	const auto vMove = TrickstabMoveWorld(cosf(flRad), sinf(flRad), flForward, flSide);
	return { vMove[0], vMove[1], 0.f };
}

// The solver stores an absolute world-space wish vector, not a forward/side
// pair tied to an old view angle. Reproject it using the command's final yaw;
// otherwise an aim or anti-aim change rotates the movement away from the plan.
// Stance and jump come from the claim latch, never from live input: the plan
// was simulated against that exact stance, so replaying anything else is a
// guaranteed divergence.
static void TrickstabPlantRecorded(CUserCmd* pCmd, const Vec3& vWorldMove, bool bJump, bool bDuck)
{
	const auto vMove = MeleeWorldToCommand(pCmd->viewangles.y, vWorldMove.x, vWorldMove.y);
	SetCommandMovement(pCmd, { vMove[0], vMove[1] }, bJump);
	if (bDuck)
		pCmd->buttons |= IN_DUCK;
	else
		pCmd->buttons &= ~IN_DUCK;
}

void CAutoTrickstab::FinalizePlannedMovement(CUserCmd* pCmd)
{
	if (!pCmd || !I::ClientState || !m_iPlanCommandSequence)
		return;
	const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
	if (iSequence != m_iPlanCommandSequence)
		return;
	TrickstabPlantRecorded(pCmd, m_vPlanCommandMove, m_vPlanCommandMove.z > 0.5f, m_bCommitDuck);
	if (g_CombatTelemetry.IsCapturing())
	{
		MoveStorage tObserved = {};
		const bool bPreCapture = GetMeleePlanningState(H::Entities.GetLocal(), iSequence, tObserved);
		const Vec3 vPre = bPreCapture ? tObserved.m_MoveData.m_vecAbsOrigin : Vec3{};
		const Vec3 vVelocity = bPreCapture ? tObserved.m_MoveData.m_vecVelocity : Vec3{};
		const bool bRcs = bPreCapture && !m_bCommitOld;
		const Vec3 vCoast = bRcs ? MeleeRcsCoastNoCollision(tObserved) : Vec3{};
		g_CombatTelemetry.LogEvent("TRICKSTAB_COMMAND_FINAL", std::format(
			"{{\"seq\":{},\"cmd\":{},\"preCapture\":{},\"pre\":[{:.2f},{:.2f},{:.2f}],\"preVel\":[{:.2f},{:.2f},{:.2f}],\"rcs\":{},\"coast\":[{:.2f},{:.2f},{:.2f}],\"planBefore\":[{:.2f},{:.2f},{:.2f}],\"planAfter\":[{:.2f},{:.2f},{:.2f}],\"world\":[{:.2f},{:.2f}],\"yaw\":{:.2f},\"move\":[{:.2f},{:.2f}],\"buttons\":{}}}",
			iSequence, pCmd->command_number, bPreCapture ? 1 : 0, vPre.x, vPre.y, vPre.z,
			vVelocity.x, vVelocity.y, vVelocity.z, bRcs ? 1 : 0, vCoast.x, vCoast.y, vCoast.z,
			m_vPlanCommandBefore.x, m_vPlanCommandBefore.y, m_vPlanCommandBefore.z,
			m_vPlanCommandAfter.x, m_vPlanCommandAfter.y, m_vPlanCommandAfter.z,
			m_vPlanCommandMove.x, m_vPlanCommandMove.y,
			pCmd->viewangles.y, pCmd->forwardmove, pCmd->sidemove, pCmd->buttons));
	}
}

static bool TrickstabSegBlocked(const Vec3& vA, const Vec3& vB, const Vec3& vMin, const Vec3& vMax);

static Vec3 TrickstabSteerDir(const Vec3& vCoastPos, const Vec3& vDest, const Vec3& vFoe, float flHalfExt, int iSide, float flSpeed, Vec3& vLastDir, int& iTanSide)
{
	Vec3 vAimD = vDest - vCoastPos;
	vAimD.z = 0.f;
	const float flDL = vAimD.Length2D();
	Vec3 vBase = (flDL >= 1.f) ? vAimD * (1.f / flDL) : vLastDir;
	if (vBase.Length2D() >= 0.5f && flDL >= 1.f)
		vLastDir = vBase;

	// Exact Minkowski AABB routing: two +-24 hu hulls form a 96x96 square whose
	// corners reach 67.9 hu - a 49 hu circle clips them, and the old circle code
	// had a dead zone (49 < d <= 49+speed*0.06) that steered straight into the
	// foe's wall. Route around the 4 padded silhouette corners instead: no dead
	// zone, no corner clipping, full access to the back face.
	const float flPad = std::clamp(flSpeed * TRICKSTAB_STEER_PAD_K, TRICKSTAB_STEER_PAD_MIN, TRICKSTAB_STEER_PAD_MAX);
	const float flH = flHalfExt + flPad;
	const Vec3 vMin = { vFoe.x - flH, vFoe.y - flH, 0.f };
	const Vec3 vMax = { vFoe.x + flH, vFoe.y + flH, 0.f };

	const Vec3 vRel = { vCoastPos.x - vFoe.x, vCoastPos.y - vFoe.y, 0.f };
	const bool bInside = fabsf(vRel.x) < flH && fabsf(vRel.y) < flH;

	// Orbit sign: -1 = CCW (left of approach), +1 = CW (right). iSide 0 resolves
	// to the shorter way around from the approach cross product, latched so it
	// does not flip mid-corner.
	auto fnResolveSide = [&]() -> int
	{
		if (iSide != 0)
			return iTanSide = iSide;
		const Vec3 vCF = { vFoe.x - vCoastPos.x, vFoe.y - vCoastPos.y, 0.f };
		const float flD = vCF.Length2D();
		if (flDL >= 1.f && flD >= 1.f)
		{
			const float flCross = (vAimD.x * vCF.y - vAimD.y * vCF.x) / (flDL * flD);
			if (fabsf(flCross) > 0.05f || iTanSide == 0)
				iTanSide = (flCross >= 0.f) ? 1 : -1;
		}
		return (iTanSide != 0) ? iTanSide : 1;
	};

	Vec3 vAim = vDest + vBase * TRICKSTAB_EXTENSION;

	if (bInside)
	{
		// Grazing/inside the padded AABB: steer off the nearest face toward the
		// corner in our orbit direction. Sign MUST match exterior routing:
		// iWant < 0 (left of approach) = CW around foe = tangent (ny, -nx);
		// iWant > 0 = CCW = (-ny, nx). The inverted sign reversed the path 180
		// degrees the instant the coast crossed flH (the U-turn / no_valid_path
		// stall). Only reroute when actually heading INTO the face - an outward
		// graze keeps its direction.
		const float flPenX = flH - fabsf(vRel.x);
		const float flPenY = flH - fabsf(vRel.y);
		Vec3 vFaceN = {};
		if (flPenX < flPenY)
			vFaceN.x = (vRel.x >= 0.f) ? 1.f : -1.f;
		else
			vFaceN.y = (vRel.y >= 0.f) ? 1.f : -1.f;

		const bool bInSolid = fabsf(vRel.x) < flHalfExt && fabsf(vRel.y) < flHalfExt;
		if (bInSolid || vBase.Dot(vFaceN) < -0.05f)
		{
			const int iWant = fnResolveSide();
			Vec3 vCorner = vFoe;
			if (flPenX < flPenY)
			{
				const float flNX = vFaceN.x;
				const float flTY = (iWant < 0) ? -flNX : flNX;
				vCorner.x += flNX * (flH + 4.f);
				vCorner.y += flTY * (flH + 4.f);
			}
			else
			{
				const float flNY = vFaceN.y;
				const float flTX = (iWant < 0) ? flNY : -flNY;
				vCorner.x += flTX * (flH + 4.f);
				vCorner.y += flNY * (flH + 4.f);
			}
			Vec3 vDirC = vCorner - vCoastPos;
			vDirC.z = 0.f;
			const float flLC = vDirC.Length2D();
			if (flLC >= 1.f)
			{
				vLastDir = vDirC * (1.f / flLC);
				vAim = vCorner + vLastDir * TRICKSTAB_EXTENSION;
			}
		}
	}
	else if (flDL >= 1.f && TrickstabSegBlocked(vCoastPos, vDest, vMin, vMax))
	{
		// Exterior and the direct path cuts the AABB: aim through the exact
		// CCW or CW silhouette vertex of the 4 padded corners.
		const int iWant = fnResolveSide();
		const Vec3 vCF = { vFoe.x - vCoastPos.x, vFoe.y - vCoastPos.y, 0.f };
		const float flD = std::max(vCF.Length2D(), 1.f);
		const Vec3 vU = vCF * (1.f / flD);

		const Vec3 aCorners[4] = {
			{ vFoe.x - flH, vFoe.y - flH, 0.f },
			{ vFoe.x + flH, vFoe.y - flH, 0.f },
			{ vFoe.x - flH, vFoe.y + flH, 0.f },
			{ vFoe.x + flH, vFoe.y + flH, 0.f }
		};

		int iBestC = 0;
		float flBestAng = (iWant < 0) ? -1e9f : 1e9f;
		for (int i = 0; i < 4; i++)
		{
			const Vec3 vDC = { aCorners[i].x - vCoastPos.x, aCorners[i].y - vCoastPos.y, 0.f };
			const float flAng = atan2f(vU.x * vDC.y - vU.y * vDC.x, vU.x * vDC.x + vU.y * vDC.y);
			if ((iWant < 0 && flAng > flBestAng) || (iWant > 0 && flAng < flBestAng))
			{
				flBestAng = flAng;
				iBestC = i;
			}
		}

		Vec3 vDirC = aCorners[iBestC] - vCoastPos;
		vDirC.z = 0.f;
		const float flLC = vDirC.Length2D();
		if (flLC >= 1.f)
		{
			vLastDir = vDirC * (1.f / flLC);
			vAim = aCorners[iBestC] + vLastDir * TRICKSTAB_EXTENSION;
		}
	}

	Vec3 vOut = vAim - vCoastPos;
	vOut.z = 0.f;
	const float flL = vOut.Length2D();
	if (flL < 1.f)
		return vLastDir;
	return vOut * (1.f / flL);
}

// Real engine movement ticks. Runs the chain the command itself goes through in
// CEnginePrediction::Simulate (SetupMove -> ProcessMovement -> FinishMove) on the
// local player. The state is saved once for the whole walk and put back at the
// end, so consecutive ticks carry the engine's own flags, ground entity and
// timers exactly as consecutive real commands do. Each tick starts from the
// planned origin and velocity, never from whatever the live object happens to
// hold at the moment the planner runs.
static byte* s_pEngineStepSave = nullptr;
static size_t s_nEngineStepSize = 0;
static int s_nEngineStepTickCount = 0;
static float s_flEngineStepCurTime = 0.f, s_flEngineStepFrameTime = 0.f;
static bool s_bEngineStepFirstTime = false, s_bEngineStepInPrediction = false;
// GetAbsOrigin()/GetAbsVelocity() live in the engine's cached fields, NOT in the
// prediction map, so CPredictionCopy restores the netvars but leaves the cache at
// whatever the last simulated tick wrote. That residue is what made the player drift
// and sink: movement kept using a velocity the plan produced, and the origin the sim
// ended on. Saved here and re-applied in End.
static Vec3 s_vEngineStepOrg = {}, s_vEngineStepAbsOrg = {};
static Vec3 s_vEngineStepVel = {}, s_vEngineStepAbsVel = {};
// m_nTickBase is NOT in the prediction copy map (game/server/player.cpp:396 - the
// DEFINE_FIELD is commented out, no sendtable entry), so the AdjustTickbase below
// writes the REAL tickbase and the copy restore in End never undoes it. Every
// planning run (trickstab/warp search while a target is near) then permanently
// shifted the player's tickbase by the adjust delta - the in-range warp. Save it
// here and put it back in End, exactly like EnginePrediction::Simulate does.
static int s_nEngineStepTickBase = 0;
static bool s_bEngineStepDucked = false, s_bEngineStepDucking = false;
static float s_flEngineStepDucktime = 0.f, s_flEngineStepDuckJumpTime = 0.f, s_flEngineStepDuckTimer = 0.f;
static int s_iEngineStepAirDucked = 0;
static Vec3 s_vEngineStepViewOff = {};
// TF_COND_SHIELD_CHARGE=17 (<32): InCond reads m_ConditionList bits
// (_condition_bits), which has no DEFINE_PRED_FIELD - the pred-copy restore
// in End does not restore it, so cond-posing during steps leaks into the
// live entity (prediction charges at 750 while the server walks at ~310,
// rc ent2). Save/restore both cond words explicitly like duck state.
static int s_iEngineStepCond = 0, s_iEngineStepCondBits = 0;

// Server snapshot (filled by CPrediction_RunSimulation at the first
// replayed command of each prediction pass). Forecast init restores this
// state with the game's own pred-copy transfer - backwards in time to the
// last server-acknowledged state - then runs the unacked cmd sequence
// forward through ProcessMovement as regular input. No field-by-field
// physics posing: friction/ground/water emerge from the engine ticks.
static MeleeServerSnapshot_t s_tServerSnapshot = {};

MeleeServerSnapshot_t& MeleeGetServerSnapshot()
{
	return s_tServerSnapshot;
}

// Capture server-truth local state. Called from FRAME_NET_UPDATE_END
// (engine has applied the snapshot netvars; prediction replay has not run
// yet): entity state here IS the server state at the last acked command.
// Capturing at RunSimulation entry instead reads the pre-restore burst
// prediction chain (engine restores ack state inside the original) -
// replay from that snapshot reproduces prediction, not the server.
void MeleeCaptureServerSnapshot(CTFPlayer* pLocal)
{
	if (!pLocal || !I::GlobalVars || !I::ClientState || !I::MemAlloc)
		return;
	auto& tSnap = s_tServerSnapshot;
	tSnap.m_bValid = true;
	tSnap.m_iTick = I::GlobalVars->tickcount;
	tSnap.m_iAckSeq = I::ClientState->last_command_ack;
	tSnap.m_vOrigin = pLocal->m_vecOrigin();
	tSnap.m_vAbsOrigin = pLocal->GetAbsOrigin();
	tSnap.m_vVel = pLocal->m_vecVelocity();
	tSnap.m_vAbsVel = pLocal->GetAbsVelocity();
	tSnap.m_nFlags = pLocal->m_fFlags();
	tSnap.m_iGroundEnt = pLocal->m_hGroundEntity().Get() ? pLocal->m_hGroundEntity().Get()->entindex() : -1;
	tSnap.m_iGroundSerial = pLocal->m_hGroundEntity().GetSerialNumber();
	tSnap.m_flSurfaceFriction = pLocal->m_surfaceFriction();
	tSnap.m_nCond = pLocal->m_nPlayerCond();
	tSnap.m_nCondBits = pLocal->_condition_bits();
	tSnap.m_nTickBase = pLocal->m_nTickBase();
	tSnap.m_flMaxspeed = pLocal->m_flMaxspeed();
	tSnap.m_flChargeMeter = pLocal->m_flChargeMeter();
	tSnap.m_bDucked = pLocal->m_bDucked();
	tSnap.m_bDucking = pLocal->m_bDucking();
	tSnap.m_flDucktime = pLocal->m_flDucktime();
	tSnap.m_flDuckJumpTime = pLocal->m_flDuckJumpTime();
	tSnap.m_flDuckTimer = pLocal->m_flDuckTimer();
	tSnap.m_iAirDucked = pLocal->m_nAirDucked();
	tSnap.m_vViewOffset = pLocal->m_vecViewOffset();
	if (auto pMap = pLocal->GetPredDescMap(); pMap)
	{
		const size_t iSize = pLocal->GetIntermediateDataSize();
		if (!tSnap.m_pData)
			tSnap.m_pData = reinterpret_cast<byte*>(I::MemAlloc->Alloc(iSize)), tSnap.m_iSize = iSize;
		else if (tSnap.m_iSize != iSize)
			tSnap.m_pData = reinterpret_cast<byte*>(I::MemAlloc->Realloc(tSnap.m_pData, iSize)), tSnap.m_iSize = iSize;
		if (tSnap.m_pData && tSnap.m_iSize == iSize)
		{
			CPredictionCopy tSave = { PC_EVERYTHING, tSnap.m_pData, PC_DATA_PACKED, pLocal, PC_DATA_NORMAL };
			tSave.TransferData("ServerSnapshotCapture", pLocal->entindex(), pMap);
		}
	}
}

bool MeleeRestoreServerSnapshot(CTFPlayer* pLocal)
{
	auto& tSnap = s_tServerSnapshot;
	if (!pLocal || !tSnap.m_bValid || !tSnap.m_pData)
		return false;
	auto pMap = pLocal->GetPredDescMap();
	if (!pMap)
		return false;
	CPredictionCopy tRestore = { PC_EVERYTHING, pLocal, PC_DATA_NORMAL, tSnap.m_pData, PC_DATA_PACKED };
	tRestore.TransferData("MeleeRestoreServerSnapshot", pLocal->entindex(), pMap);
	pLocal->m_vecOrigin() = tSnap.m_vOrigin;
	pLocal->SetAbsOrigin(tSnap.m_vAbsOrigin);
	pLocal->m_vecVelocity() = tSnap.m_vVel;
	pLocal->SetAbsVelocity(tSnap.m_vAbsVel);
	pLocal->m_bDucked() = tSnap.m_bDucked;
	pLocal->m_bDucking() = tSnap.m_bDucking;
	pLocal->m_flDucktime() = tSnap.m_flDucktime;
	pLocal->m_flDuckJumpTime() = tSnap.m_flDuckJumpTime;
	pLocal->m_flDuckTimer() = tSnap.m_flDuckTimer;
	pLocal->m_nAirDucked() = tSnap.m_iAirDucked;
	pLocal->m_vecViewOffset() = tSnap.m_vViewOffset;
	pLocal->m_surfaceFriction() = tSnap.m_flSurfaceFriction;
	pLocal->m_nPlayerCond() = tSnap.m_nCond;
	pLocal->_condition_bits() = tSnap.m_nCondBits;
	// index 0 = worldspawn (valid ground); -1 = airborne/none. Treating 0
	// as none Terms the handle -> CheckJumpButton sees NULL ground and
	// blocks jumps (gamemovement.cpp:2395).
	if (tSnap.m_iGroundEnt >= 0)
		pLocal->m_hGroundEntity().Init(tSnap.m_iGroundEnt, tSnap.m_iGroundSerial);
	else
		pLocal->m_hGroundEntity().Term();
	return true;
}

bool MeleeEngineBegin(CTFPlayer* pLocal, int iSequence)
{
	if (!pLocal || !I::Prediction || !I::GameMovement || !I::MoveHelper || !I::GlobalVars || !I::MemAlloc)
		return false;
	auto pMap = pLocal->GetPredDescMap();
	if (!pMap)
		return false;
	const size_t iSize = pLocal->GetIntermediateDataSize();
	if (!s_pEngineStepSave)
		s_pEngineStepSave = reinterpret_cast<byte*>(I::MemAlloc->Alloc(iSize)), s_nEngineStepSize = iSize;
	else if (s_nEngineStepSize != iSize)
		s_pEngineStepSave = reinterpret_cast<byte*>(I::MemAlloc->Realloc(s_pEngineStepSave, iSize)), s_nEngineStepSize = iSize;
	if (!s_pEngineStepSave)
		return false;
	CPredictionCopy tSave = { PC_EVERYTHING, s_pEngineStepSave, PC_DATA_PACKED, pLocal, PC_DATA_NORMAL };
	tSave.TransferData("MeleeEngineBegin", pLocal->entindex(), pMap);

	s_nEngineStepTickCount = I::GlobalVars->tickcount;
	s_flEngineStepCurTime = I::GlobalVars->curtime;
	s_flEngineStepFrameTime = I::GlobalVars->frametime;
	// Duck/view state: steps run Duck() every tick; the pred-copy restore
	// demonstrably leaves these volatile (vo reads (0,0,0) on charge-phase
	// ticks, impossible via engine duck math) - corrupting live prediction
	// (duck crop + eye) while the server, seeing no IN_DUCK, stands. Save
	// explicitly and restore in End so steps cannot leak duck state.
	s_bEngineStepDucked = pLocal->m_bDucked();
	s_bEngineStepDucking = pLocal->m_bDucking();
	s_flEngineStepDucktime = pLocal->m_flDucktime();
	s_flEngineStepDuckJumpTime = pLocal->m_flDuckJumpTime();
	s_flEngineStepDuckTimer = pLocal->m_flDuckTimer();
	s_iEngineStepAirDucked = pLocal->m_nAirDucked();
	s_vEngineStepViewOff = pLocal->m_vecViewOffset();
	s_iEngineStepCond = pLocal->m_nPlayerCond();
	s_iEngineStepCondBits = pLocal->_condition_bits();
	s_vEngineStepOrg = pLocal->m_vecOrigin();
	s_vEngineStepAbsOrg = pLocal->GetAbsOrigin();
	s_vEngineStepVel = pLocal->m_vecVelocity();
	s_vEngineStepAbsVel = pLocal->GetAbsVelocity();
	s_bEngineStepFirstTime = I::Prediction->m_bFirstTimePredicted;
	s_bEngineStepInPrediction = I::Prediction->m_bInPrediction;
	s_nEngineStepTickBase = pLocal->m_nTickBase();
	I::Prediction->m_bFirstTimePredicted = false;
	I::Prediction->m_bInPrediction = true;
	I::MoveHelper->SetHost(pLocal);
	// The real execution adjusts the tickbase for this command before it runs
	// (CPrediction_RunSimulation hook); do the same so the clock matches.
	F::Ticks.AdjustTickbase(pLocal, iSequence);
	return true;
}

void MeleeEngineEnd(CTFPlayer* pLocal)
{
	if (!pLocal)
		return;
	I::MoveHelper->SetHost(nullptr);
	pLocal->m_pCurrentCommand() = nullptr;
	G::RandomSeed() = -1;
	I::Prediction->m_bFirstTimePredicted = s_bEngineStepFirstTime;
	I::Prediction->m_bInPrediction = s_bEngineStepInPrediction;
	I::GlobalVars->tickcount = s_nEngineStepTickCount;
	I::GlobalVars->curtime = s_flEngineStepCurTime;
	I::GlobalVars->frametime = s_flEngineStepFrameTime;
	if (auto pMap = pLocal->GetPredDescMap(); pMap && s_pEngineStepSave)
	{
		CPredictionCopy tRestore = { PC_EVERYTHING, pLocal, PC_DATA_NORMAL, s_pEngineStepSave, PC_DATA_PACKED };
		tRestore.TransferData("MeleeEngineEnd", pLocal->entindex(), pMap);
	}
	// The prediction map restores netvars, but GetAbsOrigin()/GetAbsVelocity() are
	// engine caches that the simulated ticks overwrote. Without this the player kept
	// the last simulated velocity and origin: movement felt dragged, and walking the
	// plans could leave the local player slightly into the floor (sink) and off the
	// true position (misses).
	pLocal->m_vecOrigin() = s_vEngineStepOrg;
	pLocal->SetAbsOrigin(s_vEngineStepAbsOrg);
	pLocal->m_vecVelocity() = s_vEngineStepVel;
	pLocal->SetAbsVelocity(s_vEngineStepAbsVel);
	// Not in the prediction copy map: restore explicitly or the planning adjust leaks.
	pLocal->m_nTickBase() = s_nEngineStepTickBase;
	pLocal->m_bDucked() = s_bEngineStepDucked;
	pLocal->m_bDucking() = s_bEngineStepDucking;
	pLocal->m_flDucktime() = s_flEngineStepDucktime;
	pLocal->m_flDuckJumpTime() = s_flEngineStepDuckJumpTime;
	pLocal->m_flDuckTimer() = s_flEngineStepDuckTimer;
	pLocal->m_nAirDucked() = s_iEngineStepAirDucked;
	pLocal->m_vecViewOffset() = s_vEngineStepViewOff;
	pLocal->m_nPlayerCond() = s_iEngineStepCond;
	pLocal->_condition_bits() = s_iEngineStepCondBits;
}

// One tick of the walk: load the planned state, run the game's movement, read the
// result back. bPath records the position after the tick, as the plan path does.
bool MeleeEngineStep(CTFPlayer* pLocal, MoveStorage& tStorage, int iSequence, int iStep, bool bPath, int iButtonsOverride = -1)
{
	if (!pLocal || !I::Prediction || !I::GameMovement || !I::GlobalVars)
		return false;
	auto& mv = tStorage.m_MoveData;
	const Vec3 vPreOrigin = mv.m_vecAbsOrigin;
	const Vec3 vPreVel = mv.m_vecVelocity;
	if (bPath && tStorage.m_vPath.empty())
		tStorage.m_vPath.push_back(mv.m_vecAbsOrigin);

	// The engine reads the player's origin and velocity through SetupMove, so
	// the planned state has to be on the player before the tick runs. SetupMove
	// reads GetAbsVelocity(), which is cached separately from the velocity
	// netvar, so both must be written.
	pLocal->m_vecVelocity() = mv.m_vecVelocity;
	pLocal->SetAbsVelocity(mv.m_vecVelocity);
	pLocal->SetAbsOrigin(pLocal->m_vecOrigin() = mv.m_vecAbsOrigin);

	// The engine times a command by its own tick_count, not by the player's
	// warp-shifted tickbase. Read the real command's tick and advance one per
	// planned step so curtime matches the real execution exactly.
	const int iBaseTick = I::Input->m_pCommands[iSequence % MULTIPLAYER_BACKUP].tick_count;
	CUserCmd tCmd = {};
	tCmd.command_number = iSequence + iStep;
	tCmd.tick_count = iBaseTick + iStep;
	tCmd.viewangles = mv.m_vecViewAngles;
	// Same movement writer the real command uses, so the button bits that mirror
	// the move are identical too. Jump is the real bhop drive (only when needed).
	SetCommandMovement(&tCmd, { mv.m_flForwardMove, mv.m_flSideMove }, TrickstabHopJump(tStorage));
	if (pLocal->IsDucking() || (G::OriginalCmd.buttons & IN_DUCK) != 0)
		tCmd.buttons |= IN_DUCK;
	// Replay steps pass the real sent cmd's buttons verbatim (charge edges,
	// attack bits): movement-only synthesis would strip the very inputs the
	// server executed.
	if (iButtonsOverride >= 0)
		tCmd.buttons = iButtonsOverride;

	I::GlobalVars->tickcount = tCmd.tick_count;
	I::GlobalVars->curtime = TICKS_TO_TIME(I::GlobalVars->tickcount);
	I::GlobalVars->frametime = TICK_INTERVAL;

	pLocal->m_pCurrentCommand() = &tCmd;
	G::RandomSeed() = MD5_PseudoRandom(tCmd.command_number) & std::numeric_limits<int>::max();
	I::Prediction->SetLocalViewAngles(tCmd.viewangles);

	F::EnginePrediction.AdjustPlayers(pLocal);
	CMoveData tMove = {};
	I::Prediction->SetupMove(pLocal, &tCmd, I::MoveHelper, &tMove);
	// Carry the jump edge-lock across steps exactly as consecutive real commands
	// do (the real prediction keeps a persistent CMoveData). A fresh CMoveData
	// each step would reset m_nOldButtons to 0 and let a held jump pogo-stick.
	tMove.m_nOldButtons = mv.m_nOldButtons;
	I::GameMovement->ProcessMovement(pLocal, &tMove);
	I::Prediction->FinishMove(pLocal, &tCmd, &tMove);
	mv.m_nOldButtons = tMove.m_nOldButtons;
	F::EnginePrediction.RestorePlayers();

	mv.m_vecAbsOrigin = pLocal->GetAbsOrigin();
	mv.m_vecVelocity = pLocal->GetAbsVelocity();
	tStorage.m_bOnGround = (pLocal->m_fFlags() & FL_ONGROUND) != 0;
	if (bPath)
		tStorage.m_vPath.push_back(mv.m_vecAbsOrigin);
	if (g_CombatTelemetry.IsCapturing())
	{
		// The engine tick's own inputs and outputs, so the plan can be compared
		// against the real command's execution tick by tick.
		g_CombatTelemetry.LogEvent("TRICKSTAB_ENGINE_STEP", std::format(
			"{{\"seq\":{},\"step\":{},\"pre\":[{:.3f},{:.3f},{:.3f}],\"preVel\":[{:.2f},{:.2f},{:.2f}],\"post\":[{:.3f},{:.3f},{:.3f}],\"postVel\":[{:.2f},{:.2f},{:.2f}],\"maxSpeed\":{:.2f},\"playerMax\":{:.2f},\"fwd\":{:.2f},\"side\":{:.2f},\"yaw\":{:.2f},\"pitch\":{:.3f},\"btn\":{},\"ground\":{},\"ducked\":{},\"flags\":{},\"groundEnt\":{},\"friction\":{:.4f},\"tickBase\":{},\"curTime\":{:.4f},\"frameTime\":{:.5f}}}",
			iSequence + iStep, iStep,
			vPreOrigin.x, vPreOrigin.y, vPreOrigin.z,
			vPreVel.x, vPreVel.y, vPreVel.z,
			pLocal->m_vecOrigin().x, pLocal->m_vecOrigin().y, pLocal->m_vecOrigin().z,
			pLocal->m_vecVelocity().x, pLocal->m_vecVelocity().y, pLocal->m_vecVelocity().z,
			tMove.m_flMaxSpeed, pLocal->m_flMaxspeed(),
			tCmd.forwardmove, tCmd.sidemove, tCmd.viewangles.y, tCmd.viewangles.x, tCmd.buttons,
			tStorage.m_bOnGround ? 1 : 0, pLocal->IsDucking() ? 1 : 0,
			pLocal->m_fFlags(), pLocal->m_hGroundEntity().Get() ? pLocal->m_hGroundEntity().Get()->entindex() : -1,
			pLocal->m_surfaceFriction(), pLocal->m_nTickBase(), I::GlobalVars->curtime, I::GlobalVars->frametime));
	}
	pLocal->m_pCurrentCommand() = nullptr;
	return true;
}

static bool SimWalkTick(CTFPlayer* pLocal, CTFPlayer* pFoe, int iSide, const Vec3& vBackOff, const Vec3& vFarC,
	int iTicks, const std::vector<Vec3>& vFoePath, float flFoeYaw, float flFoeYawLive, bool bBreakHull, bool bDirect,
	const Vec3& vOMin, const Vec3& vOMax, const Vec3& vTMin, const Vec3& vTMax,
	std::vector<Vec3>& vPathOut, std::vector<Vec3>& vMovesOut, Vec3& vEndOut, Vec3& vLastDirOut)
{
	vPathOut.clear();
	vMovesOut.clear();
	vEndOut = {};
	vLastDirOut = {};
	if (!pLocal || iTicks <= 0 || vFoePath.empty())
		return false;

	MoveStorage tStorage = {};
	const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
	if (!GetMeleePlanningState(pLocal, iSequence, tStorage)
		&& !F::MoveSim.Initialize(pLocal, tStorage, false, false, false))
		return false;
	TrickstabSimHop(tStorage);

	const bool bPoseFoe = (pFoe != nullptr);
	const Vec3 vFoeOrgSave = bPoseFoe ? pFoe->m_vecOrigin() : Vec3{};
	const Vec3 vFoeAbsSave = bPoseFoe ? pFoe->GetAbsOrigin() : Vec3{};

	auto& mv = tStorage.m_MoveData;
	const int iFoeN = int(vFoePath.size());
	Vec3 vFoeFwd = {};
	Math::AngleVectors({ 0.f, flFoeYaw, 0.f }, &vFoeFwd);
	vFoeFwd.Normalize2D();
	Vec3 vFoeFwdLive = {};
	Math::AngleVectors({ 0.f, flFoeYawLive, 0.f }, &vFoeFwdLive);
	vFoeFwdLive.Normalize2D();

	const float flClear = (vTMax.x - vOMin.x) + TRICKSTAB_MINK_PAD;
	// Frontal flank waypoint must sit OUTSIDE the steer's padded Minkowski
	// half-extent (flClear + up to 4), or every frontal orbit enters bInside.
	const float flFlankW = flClear + 8.f;
	const auto bHullIn = [&](const Vec3& vP, const Vec3& vFoeK) -> bool
	{
		const Vec3 vEMin = vFoeK + (vTMin - vOMax);
		const Vec3 vEMax = vFoeK + (vTMax - vOMin);
		return vP.x > vEMin.x && vP.x < vEMax.x
			&& vP.y > vEMin.y && vP.y < vEMax.y
			&& vP.z > vEMin.z && vP.z < vEMax.z;
	};

	const Vec3 vLocalOrgSave = pLocal->m_vecOrigin();
	const Vec3 vLocalAbsSave = pLocal->GetAbsOrigin();
	// No unstick: the plan starts where the player really is. Nudging the
	// simulated origin out of the foe's hull produced a path the real player,
	// who is never moved, could not follow.
	bool bOut = !bHullIn(mv.m_vecAbsOrigin, vFoePath[0]);
	bool bOrbited = false;
	int iTanSide = 0;

	if (!MeleeEngineBegin(pLocal, iSequence))
		return false;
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

		// First pass: neutral-input, collision-free coast from this exact tick.
		// Derive the wish from that resolved position, but do not advance the
		// original state. The second pass below applies that exact world input
		// to the original tick with real movement collision checks.
		const Vec3 vCoastPos = TrickstabCoastProbe(tStorage);
		Vec3 vDir = TrickstabSteerDir(vCoastPos, vDest, vFoeK, flClear, iSide, mv.m_vecVelocity.Length2D(), vLastDirOut, iTanSide);
		const bool bSteer = vDir.Length2D() >= 0.5f;
		const float flYaw = bSteer ? atan2f(vDir.y, vDir.x) * TRICKSTAB_RAD2DEG : tStorage.m_flViewYaw;
		tStorage.m_flViewYaw = flYaw;
		mv.m_vecViewAngles = { 0.f, flYaw, 0.f };
		mv.m_flForwardMove = bSteer ? TRICKSTAB_MOVE_SPEED : 0.f;
		mv.m_flSideMove = 0.f;
		mv.m_flUpMove = 0.f;

		if (bSteer && Vars::Misc::Movement::AutoStrafe.Value == Vars::Misc::Movement::AutoStrafeEnum::WASD
			&& !tStorage.m_bOnGround && mv.m_vecVelocity.Length2D() >= 1.f)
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

		// Save the world vector before advancing, so final view-angle changes
		// can be movement-corrected without changing the simulated path.
		Vec3 vWorldMove = TrickstabWorldMove(flYaw, mv.m_flForwardMove, mv.m_flSideMove);
		// Carry the per-step bhop jump in the unused z so the replay reproduces
		// the exact jump the sim used (only when needed, never spam).
		vWorldMove.z = TrickstabHopJump(tStorage) ? 1.f : 0.f;
		vMovesOut.push_back(vWorldMove);
		// The real command carries the AIM view angles (yaw and pitch toward the
		// foe), not the steering yaw at pitch 0, and its forward/side are the
		// world move reprojected onto that aim yaw. The engine's wish velocity
		// depends on the view angles including pitch, so the tick must be fed
		// those exact angles and that exact reprojected pair to match 1:1.
		if (bPoseFoe)
		{
			const Vec3 vShoot = mv.m_vecAbsOrigin + pLocal->m_vecViewOffset();
			const Vec3 vAimPos = vShoot.Clamp(vFoeK + vTMin, vFoeK + vTMax);
			const Vec3 vAim = Math::CalcAngle(vShoot, vAimPos);
			const auto vCmd = MeleeWorldToCommand(vAim.y, vWorldMove.x, vWorldMove.y);
			mv.m_vecViewAngles = vAim;
			mv.m_flForwardMove = vCmd[0];
			mv.m_flSideMove = vCmd[1];
		}
		if (!MeleeEngineStep(pLocal, tStorage, iSequence, i, true))
			break;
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

	MeleeEngineEnd(pLocal);
	pLocal->SetAbsOrigin(vLocalAbsSave);
	pLocal->m_vecOrigin() = vLocalOrgSave;
	if (bPoseFoe)
	{
		pFoe->SetAbsOrigin(vFoeAbsSave);
		pFoe->m_vecOrigin() = vFoeOrgSave;
	}

	vEndOut = mv.m_vecAbsOrigin;
	vPathOut = tStorage.m_vPath;
	return !tStorage.m_bFailed && vPathOut.size() >= 2 && vMovesOut.size() + 1 == vPathOut.size();
}

static bool SimWalkGhost(CTFPlayer* pLocal, const Vec3& vGoal, int iTicks, std::vector<Vec3>& vPathOut,
	std::vector<Vec3>& vMovesOut, Vec3& vEndOut, Vec3& vLastDirOut)
{
	vPathOut.clear();
	vMovesOut.clear();
	vEndOut = {};
	vLastDirOut = {};
	if (!pLocal || iTicks <= 0)
		return false;

	MoveStorage tStorage = {};
	const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
	if (!GetMeleePlanningState(pLocal, iSequence, tStorage)
		&& !F::MoveSim.Initialize(pLocal, tStorage, false, false, false))
		return false;
	TrickstabSimHop(tStorage);

	auto& mv = tStorage.m_MoveData;
	Vec3 vHoldDir = { 1.f, 0.f, 0.f };
	{
		Vec3 vInit = vGoal - mv.m_vecAbsOrigin;
		vInit.z = 0.f;
		const float flInitL = vInit.Length2D();
		if (flInitL >= 1.f)
			vHoldDir = vInit * (1.f / flInitL);
	}

	if (!MeleeEngineBegin(pLocal, iSequence))
		return false;
	for (int i = 0; i < iTicks; i++)
	{
		if (tStorage.m_bFailed)
			break;

		// Historical paths deliberately skip the extra RCS coast probe.
		Vec3 vTo = vGoal - mv.m_vecAbsOrigin;
		vTo.z = 0.f;
		const float flL = vTo.Length2D();
		const Vec3 vDir = (flL >= 1.f) ? (vTo * (1.f / flL)) : Vec3{};
		if (flL >= 1.f)
			vHoldDir = vDir;
		vLastDirOut = vHoldDir;

		const float flYaw = flL >= 1.f ? atan2f(vDir.y, vDir.x) * TRICKSTAB_RAD2DEG : tStorage.m_flViewYaw;
		tStorage.m_flViewYaw = flYaw;
		mv.m_vecViewAngles = { 0.f, flYaw, 0.f };
		mv.m_flForwardMove = flL >= 1.f ? TRICKSTAB_MOVE_SPEED : 0.f;
		mv.m_flSideMove = 0.f;
		mv.m_flUpMove = 0.f;

		Vec3 vWorldH = TrickstabWorldMove(flYaw, mv.m_flForwardMove, mv.m_flSideMove);
		vWorldH.z = TrickstabHopJump(tStorage) ? 1.f : 0.f;
		vMovesOut.push_back(vWorldH);
		if (!MeleeEngineStep(pLocal, tStorage, iSequence, i, true))
			break;
	}

	MeleeEngineEnd(pLocal);
	vEndOut = mv.m_vecAbsOrigin;
	vPathOut = tStorage.m_vPath;
	return !tStorage.m_bFailed && vPathOut.size() >= 2 && vMovesOut.size() + 1 == vPathOut.size();
}

// Minimum 2D speed along a per-tick path (HU/s), derived from position deltas.
// Used to reject a stab side that kills momentum (sharp turn) in favour of one
// that preserves velocity, without plumbing velocity through every sim function.
static float TrickstabPathMinSpeed(const std::vector<Vec3>& vPath)
{
	float flMin = 1e9f;
	for (size_t k = 1; k < vPath.size(); k++)
		flMin = std::min(flMin, (vPath[k] - vPath[k - 1]).To2D().Length2D() / TICK_INTERVAL);
	return (flMin >= 1e9f) ? 0.f : flMin;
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
	TrickstabSimHop(tStorage);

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
	TrickstabSimHop(tStorage);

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

bool CAutoTrickstab::StabAt(const Vec3& vSimEye, const Vec3& vFoePos, float flFoeYaw, float flFoeDeltaYaw, float flRange, const Vec3& vSwingMins, const Vec3& vSwingMaxs, CTFPlayer* pLocal, CTFPlayer* pTarget, Vec3* pvAimOut)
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
	if ((vSimEye - vClosestExp).Length() >= (flRange - 2.f))
		return false;

	const Vec3 vClosestBody = vSimEye.Clamp(vBoxMins, vBoxMaxs);
	const Vec3 vOriginalAbsOrigin = pTarget->GetAbsOrigin();
	pTarget->SetAbsOrigin(vFoePos);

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

		// The game's own DoSwingTrace (vtable 460, per Rijin) on the posed sim
		// player: 100% fidelity hit check at the closest AABB aim point.
		const bool bHit = MeleeGameSwingTrace(H::Entities.GetWeapon(), pLocal, pTarget, vSimEye, vAimAng, flRange, false);
		if (bHit && pvAimOut)
			*pvAimOut = vAimAng;
		return bHit;
	};

	// Strict < with a 2hu margin (matches the swing-trace distance check): a graze
	// exactly at max range is a coin flip the server often rejects, so refuse it.
	const float flRangeCut = flRange - 2.f;
	// Aim EXCLUSIVELY at the closest point on the foe's absolute AABB (full x/y/z):
	// the shortest, most reliable melee aim point. No center / expanded fallbacks.
	const bool bHit = (vSimEye - vClosestBody).Length() < flRangeCut && fTestAim(vClosestBody);
	pTarget->SetAbsOrigin(vOriginalAbsOrigin);
	return bHit;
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
	Vec3& vHitPosOut, Vec3& vHitEyeOut, Vec3& vHitFoeOut, int& iHitTickOut, int& iHitCountOut, std::vector<char>& vHitsOut,
	const std::vector<float>* pvFoeYawPath, float* pflHitYawOut)
{
	float flBest = -1.f;
	vHitPosOut = {};
	vHitEyeOut = {};
	vHitFoeOut = {};
	iHitTickOut = -1;
	iHitCountOut = 0;
	vHitsOut.assign(vPath.size(), 0);
	const Vec3 vLocalEye = pLocal->m_vecViewOffset();

	// Foe yaw at sim tick j: live paths carry a per-tick yaw walk (the bot keeps
	// turning through the warp); ghost paths resolve at their record tick, so the
	// yaw stays the record's. Beyond the path, extrapolate the last yaw step.
	const auto fnYawAt = [&](size_t j) -> float {
		if (pvFoeYawPath && !pvFoeYawPath->empty())
		{
			const auto& vY = *pvFoeYawPath;
			if (j < vY.size())
				return vY[j];
			if (vY.size() >= 2)
				return vY.back() + (vY.back() - vY[vY.size() - 2]) * float(j - (vY.size() - 1));
			return vY.back();
		}
		return flFoeYaw;
	};

	// The press rides the command that plants step k, and the server runs
	// ProcessMovement before ItemPostFrame on that command - so the knife
	// traces from the POST-move eye path[k+1], never from path[k]. Verifying
	// at path[k] made every arrival one tick (~4.8 HU at 320 HU/s) behind the
	// trace, which is the whiff. The foe is taken at the same tick so the two
	// stay in phase.
	for (size_t k = 0; k + 1 < vPath.size(); k++)
	{
		const Vec3 vArr = vPath[k + 1];
		const Vec3 vEye = vArr + vLocalEye;
		const Vec3 vFoe = (k + 1 < vFoePath.size()) ? vFoePath[k + 1] : vArr;
		const float flYawK = fnYawAt(k + 1);
		if (!StabAt(vEye, vFoe, flYawK, flFoeDeltaYaw, flRange, vSwingMins, vSwingMaxs, pLocal, pTarget))
			continue;
		// Lua gate: every hittable tick must be solidly behind (>= MIN_BEHIND),
		// not merely legal (>0) - graze ticks at the arc boundary are coin flips.
		if (TrickstabBehind(vArr, vFoe, flYawK) < TRICKSTAB_MIN_BEHIND)
			continue;
		vHitsOut[k] = 1;
	}

	// Arrival is the end of the first run of TRICKSTAB_MIN_HITTABLE_TICKS
	// consecutive hittable steps, so being a tick early or late still lands on
	// a verified-hittable step instead of on a lone graze. The KNIFE backstab is
	// INSTANT (CTFKnife::PrimaryAttack -> DoSwingTrace + Smack, m_flSmackTime=-1;
	// Rijin skips swing prediction for knife). So the damage tick IS the arrival
	// tick: no smack chase, 1:1 fidelity with what executes. Other melee keep their
	// real smack delay (body hits). The 20-attempt unit-test variance is noise, not
	// a reason to model a delay that does not exist for backstabs.
	const auto pWeaponS = H::Entities.GetWeapon();
	const bool bKnifeS = pWeaponS && pWeaponS->GetWeaponID() == TF_WEAPON_KNIFE;
	const int iSmackTicks = bKnifeS ? 0 : (pWeaponS ? std::max(2, int(ceilf(pWeaponS->GetSmackDelay() / TICK_INTERVAL)) + 1) : 13);
	const float flChaseStep = SDK::MaxSpeed(pLocal) * TICK_INTERVAL;
	const float flHx = pLocal->m_vecMaxs().x + pTarget->m_vecMaxs().x;
	auto fnFoeAt = [&](size_t iIdx) -> Vec3 {
		if (iIdx < vFoePath.size())
			return vFoePath[iIdx];
		if (vFoePath.size() >= 2)
		{
			const Vec3 vD = vFoePath.back() - vFoePath[vFoePath.size() - 2];
			return vFoePath.back() + vD * float(iIdx - (vFoePath.size() - 1));
		}
		return vFoePath.empty() ? Vec3{} : vFoePath.back();
	};

	int iRunStart = -1;
	for (size_t k = 0; k + 1 < vPath.size(); k++)
	{
		if (!vHitsOut[k])
		{
			iRunStart = -1;
			continue;
		}
		if (iRunStart < 0)
			iRunStart = int(k);
		if (int(k) - iRunStart + 1 < TRICKSTAB_MIN_HITTABLE_TICKS)
			continue;

		const Vec3 vArr = vPath[k + 1];
		const Vec3 vArrEye = vArr + vLocalEye;
		const Vec3 vFoe = (k + 1 < vFoePath.size()) ? vFoePath[k + 1] : vArr;
		const float flYawArr = fnYawAt(k + 1);
		const float flYawSmack = fnYawAt(k + 1 + size_t(iSmackTicks));
		const float flBackRad = (flYawSmack + 180.f) * TRICKSTAB_DEG2RAD;
		const Vec3 vBackDir = { cosf(flBackRad), sinf(flBackRad), 0.f };

		// Chase the foe's back through the smack delay (mirrors the bonus-window
		// movement), then require the exact stab check to still pass there.
		Vec3 vPlayerS = vArr;
		for (int t = 1; t <= iSmackTicks; t++)
		{
			const Vec3 vBackPt = fnFoeAt(k + 1 + t) + vBackDir * flHx;
			Vec3 vTo = (vBackPt - vPlayerS).To2D();
			const float d = vTo.Normalize2D();
			if (d > 0.001f)
				vPlayerS += vTo * std::min(flChaseStep, d);
		}
		if (!StabAt(vPlayerS + vLocalEye, fnFoeAt(k + 1 + iSmackTicks), flYawSmack, flFoeDeltaYaw,
			flRange, vSwingMins, vSwingMaxs, pLocal, pTarget))
			continue; // the foe voids the stab during the smack; keep searching
		// Require the behind margin at the DAMAGE tick too, not just arrival: the foe
		// keeps moving through the smack delay, so a stab solid at arrival can rotate
		// out of the back arc by the time the knife lands. 1:1 with when damage resolves.
		if (TrickstabBehind(vPlayerS, fnFoeAt(k + 1 + iSmackTicks), flYawSmack) < TRICKSTAB_MIN_BEHIND)
			continue;

		const float flSpyYaw = TrickstabYaw(vArrEye, vLeadEye);
		const float flYawDiff = fabsf(TrickstabNorm(flSpyYaw - flYawArr));
		const float flYawComp = std::max(0.f, 1.f - flYawDiff / 90.f);
		const float flDistComp = std::max(0.f, 1.f - (vArr - vFoe).Length() / TRICKSTAB_SCORE_DIST);
		flBest = TRICKSTAB_YAW_W * flYawComp + TRICKSTAB_DIST_W * flDistComp;
		vHitPosOut = vArr;
		vHitEyeOut = vArrEye;
		vHitFoeOut = vFoe;
		// Minimal ticks: take the FIRST run that survives the full smack-time chase
		// above (confidence guaranteed by that re-check + the behind/range margins).
		// Runs that the moving foe voids during the smack are skipped via `continue`,
		// so we only spend the extra ticks actually needed to guarantee the hit.
		iHitTickOut = int(k);
		iHitCountOut = int(k) - iRunStart + 1;
		if (pflHitYawOut)
			*pflHitYawOut = flYawArr;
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

bool CAutoTrickstab::IsFacingAbort() const
{
	if (!m_bCommitting || m_iCommitTarget < 0)
		return false;
	auto pCliEnt = I::ClientEntityList ? I::ClientEntityList->GetClientEntity(m_iCommitTarget) : nullptr;
	if (!pCliEnt)
		return false;
	auto pFoeLive = pCliEnt->As<CBaseEntity>();
	if (!pFoeLive)
		return false;
	// Re-verify the ARRIVAL against live foe facing, not our transient
	// position: mid-path cone crossings are planned transit through positions
	// the server never observes (choked until release). Abort only if the foe
	// actually turned, so the committed arrival itself stopped being a
	// backstab. Checking live position instead kills every orbit plan, since
	// every orbit curves through the frontal cone on its way behind.
	const float flLiveYaw = H::Entities.GetEyeAngles(m_iCommitTarget).y;
	Vec3 vFoeLiveF = {};
	Math::AngleVectors({ 0.f, flLiveYaw, 0.f }, &vFoeLiveF);
	vFoeLiveF.Normalize2D();
	Vec3 vArrDir = m_vCommitDir - pFoeLive->m_vecOrigin();
	vArrDir.z = 0.f;
	const float flArrLen = vArrDir.Length2D();
	if (flArrLen < 1.f)
		return false;
	const float flFaceDot = (vArrDir * (1.f / flArrLen)).Dot(vFoeLiveF);
	const float flLim = m_bCommitOld ? 0.7f : 0.3f;
	return flFaceDot > flLim;
}

void CAutoTrickstab::Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	// ────────────────────────────────────────────────────────────────────────
	// AutoTrickstab state machine (knife), in this order every tick:
	//   1. Search   - engine-tick orbit sims, steer = TrickstabSteerDir (Minkowski
	//                 corner routing); a path is usable only if StabAt verifies a
	//                 behind-dot >= TRICKSTAB_MIN_BEHIND hit at arrival.
	//   2. Claim    - latch the verified plan (needs CanPrimaryAttack, smack < 0,
	//                 packet budget); sets warp ownership so nothing else moves us.
	//   3. Commit   - verbatim replay of the saved moves + closest-AABB aim; aborts
	//                 on facing/foe-moved/arrival-fail. One swing per commit.
	//   4. Hold     - m_iBonusLeft window: one press spent, assist/homing stay off.
	//   5. Assist   - only when NO viable warp: movement-only steer to the foe's
	//                 behind-back spot (auto shorter corner, live-time lead).
	// Verified-hit-only: a rejected stab is free; a graze commit is not.
	// ────────────────────────────────────────────────────────────────────────
	PERF_SCOPE("Melee.AutoTrickstab");
	m_iPlanCommandSequence = 0;
	const auto tPlanStart = std::chrono::steady_clock::now();
	MeleePreview::Trickstab.clear();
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
		m_bWarpDirect = false;
		m_iCommitTarget = -1;
		m_iCommitLeft = 0;
		m_iBonusLeft = 0;
		return;
	}

	static std::vector<Vec3> s_vCommitPath;
	static std::vector<Vec3> s_vCommitMoves;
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
		// Same reach sphere as the melee aimbot: nothing beyond the theoretical
		// maximum is a candidate, so the planner never simulates him.
		if (!MeleeReach::Within(pLocal, pWeapon, pEnemy, pLocal->GetShootPos()))
			continue;
		vCands.push_back(pEnemy);
	}
	auto fnLogSearch = [&](const char* szReason)
	{
		static float flLastLog = -1.f;
		const float flNow = I::GlobalVars->realtime;
		if (flLastLog >= 0.f && flNow >= flLastLog && flNow - flLastLog < 1.f)
			return;
		flLastLog = flNow;
		g_CombatTelemetry.LogEvent("TRICKSTAB_SEARCH", std::format(
			"{{\"seq\":{},\"reason\":\"{}\",\"candidates\":{},\"points\":{},\"bestTicks\":{},\"bank\":{},\"choked\":{}}}",
			I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
			szReason, vCands.size(), m_iTotalPoints, m_iMinTicks,
			F::Ticks.m_iShiftedTicks, I::ClientState->chokedcommands));
	};

	const Vec3 vMyPos0 = pLocal->m_vecOrigin();
	std::sort(vCands.begin(), vCands.end(), [&](CTFPlayer* a, CTFPlayer* b)
	{
		return vMyPos0.DistToSqr(a->m_vecOrigin()) < vMyPos0.DistToSqr(b->m_vecOrigin());
	});
	if (int(vCands.size()) > Vars::Aimbot::General::MaxTargets.Value)
		vCands.resize(size_t(Vars::Aimbot::General::MaxTargets.Value));
	while (!vCands.empty() && vMyPos0.DistToSqr(vCands.back()->m_vecOrigin()) > TRICKSTAB_ACQUIRE_RANGE * TRICKSTAB_ACQUIRE_RANGE)
		vCands.pop_back();

	auto fnCancelCommit = [&](const char* szReason)
	{
		const bool bWasCommitting = m_bCommitting;
		const int iAbortTarget = m_iCommitTarget;
		g_CombatTelemetry.LogEvent("TRICKSTAB_ABORT", std::format(
			"{{\"seq\":{},\"ent\":{},\"left\":{},\"reason\":\"{}\"}}",
			I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
			m_iCommitTarget, m_iCommitLeft, szReason));
		m_bCommitting = false;
		m_bWarpDirect = false;
		m_bCommitOld = false;
		m_iPlanCommandSequence = 0;
		m_iCommitLeft = 0;
		m_iBonusLeft = 0;
		m_iCommitTarget = -1;
		m_bCommitPressed = false;
		s_vCommitPath.clear();
		s_vCommitMoves.clear();
		s_bCommitOld = false;
		F::Ticks.m_bWarp = false;
		F::Ticks.m_eWarpOwner = EWarpOwner::None;
		F::Ticks.m_iShiftedGoal = F::Ticks.m_iShiftedTicks;
		// A released commit holds recharge like any other warp release; a
		// pre-claim cancel never banked anything, so it holds nothing.
		// If our swing is still in flight, hold position through its smack
		// instead of releasing to normal movement: an abort-tick press that
		// drifts during the smack window resolves at air. No swing in
		// flight means nothing to protect, so no hold.
		if (bWasCommitting)
		{
			F::Ticks.HoldRecharge(7, m_iClaimTick);
			// One side owns one commit. Remember where it died so the next
			// claim for the same target can't flip sides inside the window.
			m_iLastAbortTick = I::GlobalVars->tickcount;
			m_iLastAbortTarget = iAbortTarget;
			m_iLastAbortSide = m_iCommitSide;
			if (pWeapon && pWeapon->m_flSmackTime() >= 0.f)
				m_iBonusLeft = std::max(3, int(ceilf(pWeapon->GetSmackDelay() / TICK_INTERVAL)) + 1);
		}
		m_iDivergeTicks = 0;
	};
	auto fnPlantPlan = [&](int iStep)
	{
		// Tick-skip sync. If the pre-move origin (Createmove:170, before our
		// own prediction touches this command) is already sitting on the NEXT
		// plan point, a warp tick was skipped or double-stepped and the plan is
		// one step behind reality. Advance so the press rides the command that
		// actually reaches the verified arrival instead of firing a tick late.
		if (I::GlobalVars && m_iPreMoveTick == I::GlobalVars->tickcount
			&& iStep + 1 < int(s_vCommitPath.size()) && iStep >= 0)
		{
			const float d0 = (m_vPreMoveOrigin - s_vCommitPath[size_t(iStep)]).Length2D();
			const float d1 = (m_vPreMoveOrigin - s_vCommitPath[size_t(iStep) + 1]).Length2D();
			if (d1 < TRICKSTAB_SYNC_TOL && d1 < d0)
			{
				iStep += 1;
				if (m_iCommitLeft > 0)
					m_iCommitLeft--;
			}
		}

		if (iStep < 0 || iStep >= int(s_vCommitMoves.size()))
		{
			pCmd->forwardmove = pCmd->sidemove = 0.f;
			pCmd->buttons &= ~(IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT);
			if (g_CombatTelemetry.IsCapturing())
				g_CombatTelemetry.LogEvent("TRICKSTAB_PLAN_EXHAUSTED", std::format(
					"{{\"step\":{},\"size\":{}}}", iStep, s_vCommitMoves.size()));
			return;
		}

		const Vec3& vMove = s_vCommitMoves[size_t(iStep)];
		m_iPlanCommandSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
		m_vPlanCommandMove = vMove;
		m_vPlanCommandBefore = size_t(iStep) < s_vCommitPath.size() ? s_vCommitPath[size_t(iStep)] : Vec3{};
		m_vPlanCommandAfter = size_t(iStep + 1) < s_vCommitPath.size() ? s_vCommitPath[size_t(iStep + 1)] : m_vPlanCommandBefore;
		const float flMoveLength = vMove.Length2D();
		if (flMoveLength >= 1.f)
			s_vLastDir = vMove * (1.f / flMoveLength);
		TrickstabPlantRecorded(pCmd, vMove, vMove.z > 0.5f, m_bCommitDuck);
		// Execution honesty: the replay must track the plan ~1:1 (median
		// drift is ~0.3 HU). If the game stops following the sim (stairs the
		// sim climbed but the game didn't, a wall the sim slipped), the
		// arrival geometry is void - abort the swing instead of burning it
		// at air. The counter needs two consecutive ticks: single-tick
		// spikes happen on any healthy plan.
		{
			const Vec3 vNow = pLocal->m_vecOrigin();
			const Vec3 vPlanned = size_t(iStep) < s_vCommitPath.size() ? s_vCommitPath[size_t(iStep)] : vNow;
			if ((vNow - vPlanned).Length() > TRICKSTAB_DIVERGE_ABORT)
			{
				if (++m_iDivergeTicks >= 2)
				{
					fnCancelCommit("diverged");
					return;
				}
			}
			else
				m_iDivergeTicks = 0;
		}
		if (g_CombatTelemetry.IsCapturing())
		{
			const Vec3 vNow = pLocal->m_vecOrigin();
			const Vec3 vAbs = pLocal->GetAbsOrigin();
			const Vec3 vPlanned = size_t(iStep) < s_vCommitPath.size() ? s_vCommitPath[size_t(iStep)] : vNow;
			const Vec3 vPlannedAfter = size_t(iStep + 1) < s_vCommitPath.size() ? s_vCommitPath[size_t(iStep + 1)] : vPlanned;
			const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
			g_CombatTelemetry.LogEvent("TRICKSTAB_PLAN_STEP", std::format(
				"{{\"seq\":{},\"step\":{},\"move\":[{:.2f},{:.2f}],\"planned\":[{:.2f},{:.2f},{:.2f}],\"plannedAfter\":[{:.2f},{:.2f},{:.2f}],\"actual\":[{:.2f},{:.2f},{:.2f}],\"abs\":[{:.2f},{:.2f},{:.2f}],\"eyeZ\":{:.2f},\"ducked\":{},\"ducking\":{},\"btn\":{},\"forward\":{:.2f},\"side\":{:.2f},\"yaw\":{:.2f}}}",
				iSequence, iStep, vMove.x, vMove.y, vPlanned.x, vPlanned.y, vPlanned.z,
				vPlannedAfter.x, vPlannedAfter.y, vPlannedAfter.z,
				vNow.x, vNow.y, vNow.z, vAbs.x, vAbs.y, vAbs.z, pLocal->m_vecViewOffset().z,
				pLocal->m_bDucked() ? 1 : 0, pLocal->m_bDucking() ? 1 : 0, pCmd->buttons,
				pCmd->forwardmove, pCmd->sidemove, pCmd->viewangles.y));
		}
	};

	CTFPlayer* pExec = nullptr;
	if ((m_bCommitting || m_iBonusLeft > 0) && m_iCommitTarget >= 0)
	{
		if (auto pE = I::ClientEntityList->GetClientEntity(m_iCommitTarget))
		{
			if (auto pC = pE->As<CTFPlayer>(); pC && !pC->IsDormant() && pC->IsAlive())
				pExec = pC;
		}
		if (!pExec)
		{
			// A dead target AFTER our press is a kill, not a lost target: the
			// bot dies on the swing tick and the remaining replay ticks see a
			// corpse. Label it so aborts stop reading as failures.
			if (m_bCommitPressed && m_iCommitLeft <= 1)
				fnCancelCommit("target_killed");
			else
				fnCancelCommit("target_lost");
		}
	}
	if (!pExec && !vCands.empty())
		pExec = vCands.front();
	if (!pExec)
	{
		if (!m_bCommitting)
			fnLogSearch("no_target");
		m_iCommitTarget = -1;
		s_vCommitPath.clear();
		s_vCommitMoves.clear();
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
			fnCancelCommit("razorback");
		return;
	}

	Vec3 vLeadX = pExec->m_vecOrigin();
	Vec3 vLeadEyeX = vLeadX + pExec->m_vecViewOffset();
	Vec3 vFoeVelX = pExec->m_vecVelocity();
	float flFoeYawX = H::Entities.GetEyeAngles(pExec->entindex()).y;
	float flFoeDeltaX = H::Entities.GetDeltaAngles(pExec->entindex()).y;
	float flLeadTX = 0.f;
	if (auto* pRecX = F::Backtrack.GetFirstValidRecord(pExec); pRecX && !pRecX->m_bInvalid)
	{
		vLeadX = pRecX->m_vOrigin;
		vLeadEyeX = pRecX->m_bHasAngles ? pRecX->m_vEyePos : (pRecX->m_vOrigin + pExec->m_vecViewOffset());
		vFoeVelX = pRecX->m_vVelocity;
		if (pRecX->m_bHasAngles)
		{
			flFoeYawX = pRecX->m_vEyeAngles.y;
			flFoeDeltaX = pRecX->m_vDeltaAngles.y;
		}
		// Lead to the EXACT command tick: the gap covers latency + interp + choke.
		// Latency alone is ~0 on a local server and left the foe a full interp
		// behind where the server resolves the attack. During our warp the foe
		// stays at its natural position: freeze at the claim tick.
		const int iFoeTickX = (m_bCommitting && m_iClaimCmdTick > 0) ? std::min(pCmd->tick_count, m_iClaimCmdTick) : pCmd->tick_count;
		flLeadTX = std::clamp(TICKS_TO_TIME(iFoeTickX - pRecX->m_nTick), 0.f, 0.25f);
	}
	else if (auto pNetChanX = I::EngineClient->GetNetChannelInfo())
	{
		flLeadTX = (std::max(pNetChanX->GetLatency(FLOW_OUTGOING), 0.f) + std::max(pNetChanX->GetLatency(FLOW_INCOMING), 0.f)) * 0.5f
			+ H::Entities.GetChoke(pExec->entindex()) * TICK_INTERVAL;
	}
	vLeadX = vLeadX + vFoeVelX * flLeadTX;
	vLeadEyeX = vLeadEyeX + vFoeVelX * flLeadTX;
	flFoeYawX += flFoeDeltaX * (flLeadTX / TICK_INTERVAL);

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
	const float flStabReach = flRange + flHull * TRICKSTAB_SQRT3 + TRICKSTAB_STAB_PAD;
	const float flMaxReach = flWarpReach + flStabReach;
	const Vec3 vMyPos = pLocal->m_vecOrigin();

	if (m_bCommitting)
	{
		m_iCommitAge++;
		if (!F::Ticks.m_bWarp || m_iCommitAge > 90)
		{
			g_CombatTelemetry.LogEvent("TRICKSTAB_COMMIT_END", std::format(
				"{{\"seq\":{},\"ent\":{},\"left\":{},\"age\":{},\"warp\":{}}}",
				I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
				m_iCommitTarget, m_iCommitLeft, m_iCommitAge, F::Ticks.m_bWarp ? 1 : 0));
			m_bCommitting = false;
			m_bWarpDirect = false;
			m_iCommitLeft = 0;
			// Hold through the smack resolution, not just 3 ticks: the swing
			// lands ~0.4s after the press and any drift before it resolves
			// voids a graze exactly like moving mid-plan would.
			m_iBonusLeft = std::max(3, pWeapon ? std::max(int(ceilf(pWeapon->GetSmackDelay() / TICK_INTERVAL)), 1) + 1 : 3);
			F::Ticks.HoldRecharge(7, m_iClaimTick);
			// Same side ownership as an abort: the next claim for this
			// target may continue the side, not flip it.
			m_iLastAbortTick = I::GlobalVars->tickcount;
			m_iLastAbortTarget = m_iCommitTarget;
			m_iLastAbortSide = m_iCommitSide;
			m_iDivergeTicks = 0;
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
		const auto vMove = MeleeWorldToCommand(pCmd->viewangles.y, s_vLastDir.x * TRICKSTAB_MOVE_SPEED, s_vLastDir.y * TRICKSTAB_MOVE_SPEED);
		// Movement only: AutoJump owns the bhop jump through the hold window, so
		// momentum carries through the smack without us clobbering the edge.
		SetCommandMovementOnly(pCmd, { vMove[0], vMove[1] });
		// Hold window replays the latched duck stance: a duck flip here changes
		// speed and eye height while the swing resolves.
		if (m_bCommitDuck)
			pCmd->buttons |= IN_DUCK;
		else
			pCmd->buttons &= ~IN_DUCK;
		m_iBonusLeft--;
		// The commit spends one swing; the latch holds through this window so
		// no redundant impulse fires once the plan has ended, then clears so the
		// next commit starts clean.
		if (m_iBonusLeft <= 0)
			m_bCommitPressed = false;
	}

	const int iTicks = std::max(iBank, TRICKSTAB_PLAN_FLOOR);

	CTFPlayer* pBestEnt = nullptr;
	float flBestScoreG = -1.f;
	int iBestTickG = INT_MAX;
	bool bMargG = false;
	bool bOldG = false;
	bool bStraightG = false;
	// Winning side this tick: orbit left -1 / center 0 / orbit right +1, straight
	// warp buckets as forward 0. Latched at claim; aborts remember it.
	int iSideG = 0;
	Vec3 vBestHitPosG = {}, vBestHitEyeG = {}, vBestHitFoeG = {}, vBestDestG = {};
	std::vector<Vec3> vAssistPathL, vAssistPathR;
	float flAssistAngL = -2.f, flAssistAngR = -2.f;
	// Optimal point (the verified stab position) per side: left / right.
	Vec3 vAssistHitL = {}, vAssistHitR = {};
	bool bAssistHitL = false, bAssistHitR = false;
	Vec3 vLeadB = {}, vLeadEyeB = {};
	Vec3 vCornersB[4] = {};
	float flFoeYawB = 0.f;
	float flFoeDeltaB = 0.f;
	int iBestMinTG = -1;
	std::vector<Vec3> vBestPathG;
	std::vector<Vec3> vBestMovesG;

	if (m_bCommitting)
	{
		if (Vars::Aimbot::Melee::TrickstabDraw.Value && s_vCommitPath.size() >= 2)
		{
			MeleePreview::AddPath(MeleePreview::Trickstab, s_vCommitPath,
				I::GlobalVars->realtime + TICK_INTERVAL, Vars::Aimbot::Melee::TrickstabPathColor.Value);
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
			// NO prediction: the attack rewinds tick_count to this record's tick
			// (backtrack), so the server resolves the foe at EXACTLY this record
			// state - the same one the sim and the game swing trace verify against.
			// Leading/extrapolating here would desync the verified geometry from
			// the rewound resolution (the old whiffs). The foe stays frozen at the
			// record through the warp; only our commands shift ticks.

			const Vec3 vEyeInit = vMyPos + pLocal->m_vecViewOffset();
			// Wall-blind reachability on the CLOSEST point of the swing-hull-expanded
			// AABB. The budget is the whole sequence a warp may simulate (packet limit x
			// max speed), not just the current bank, so a target that is walkable inside
			// the sequence is never pruned - only positions no plan could ever touch are.
			// Walls are deliberately ignored here: this decides who is worth simulating,
			// and the path sim (which does collide) decides who is actually reachable.
			const float flSeqReach = std::max(flWarpReach,
				float(std::min(F::Ticks.m_iMaxUsrCmdProcessTicks, MAX_COMMANDS)) * SDK::MaxSpeed(pLocal) * TICK_INTERVAL);
			const float flPruneReach = flSeqReach + flRange + 2.f;
			const auto fnReachable = [&](const Vec3& vOrg) -> bool
			{
				const Vec3 vClosest = vEyeInit.Clamp(vOrg + pTarget->m_vecMins() - vSwingMaxs,
					vOrg + pTarget->m_vecMaxs() - vSwingMins);
				return (vEyeInit - vClosest).Length() <= flPruneReach;
			};
			if (!fnReachable(vLead))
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
					// Backtrack/ghost ticks get the same wall-blind prune as the lead, on
					// their own closest AABB point: a ghost that no sequence could reach
					// never earns a simulation.
					if (!fnReachable(pR->m_vOrigin))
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

			// Straight warp: already behind the live target, walk straight at
			// them. No orbit, no flank - one yaw, full forward, same movement
			// correction on replay. Verifies with the same StabAt the claim
			// uses, margin-gated so a side graze never takes this path.
			bool bStraightHit = false;
			int iStraightLen = 0;
			int iStraightHits = 0;
			std::vector<Vec3> vStraightPath, vStraightMoves;
			Vec3 vStraightHitEye = {};
			Vec3 vStraightHitFoe = {};
			float flStraightHitYaw = 0.f;
			if (TrickstabBehind(vMyPos, vLead, flFoeYaw) >= 0.5f)
			{
				const int iHorS = iBestTickG < INT_MAX ? std::min(iTicks, iBestTickG + 1) : iTicks;
				const int iSeqS = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
				MoveStorage tLS = {};
				// Start from the same pre-move planning capture the orbit path uses.
				// Initializing from the live player here starts one tick ahead, because
				// the player has already been moved this tick, and shifts the whole
				// straight path by one tick of travel.
				if (GetMeleePlanningState(pLocal, iSeqS, tLS) || F::MoveSim.Initialize(pLocal, tLS, false, false, false))
				{
					TrickstabSimHop(tLS);
					Vec3 vSim = tLS.m_MoveData.m_vecAbsOrigin;
					vStraightPath.push_back(vSim);
					auto& tM = tLS.m_MoveData;
					if (MeleeEngineBegin(pLocal, iSeqS))
					{
					for (int t = 1; t <= iHorS; t++)
					{
						// Foe stays at its led current-tick position: the warp shifts
						// only our commands, the foe advances at natural server ticks.
						const Vec3 vFoeS = vLead;
						const float flYawS = flFoeYaw;
						Vec3 vTo = vFoeS - vSim;
						vTo.z = 0.f;
						if (vTo.Length2D() < 1.f)
							break;
						const float flYawS2 = atan2f(vTo.y, vTo.x) * TRICKSTAB_RAD2DEG;
						Vec3 vWorldS = TrickstabWorldMove(flYawS2, TRICKSTAB_MOVE_SPEED, 0.f);
						// Feed the engine the same aim angles and reprojected move the
						// real command will carry, exactly as the orbit path does.
						const Vec3 vShootS = tM.m_vecAbsOrigin + pLocal->m_vecViewOffset();
						const Vec3 vAimPosS = vShootS.Clamp(vFoeS + vTMin, vFoeS + vTMax);
						const Vec3 vAimS = Math::CalcAngle(vShootS, vAimPosS);
						const auto vCmdS = MeleeWorldToCommand(vAimS.y, vWorldS.x, vWorldS.y);
						tLS.m_flViewYaw = vAimS.y;
						tM.m_vecViewAngles = vAimS;
						tM.m_flForwardMove = vCmdS[0];
						tM.m_flSideMove = vCmdS[1];
						tM.m_flUpMove = 0.f;
						vWorldS.z = TrickstabHopJump(tLS) ? 1.f : 0.f;
						const Vec3 vPrev = vSim;
						if (!MeleeEngineStep(pLocal, tLS, iSeqS, t - 1, false))
							break;
						vSim = tM.m_vecAbsOrigin;
						vStraightPath.push_back(vSim);
						vStraightMoves.push_back(vWorldS);
						if ((vSim - vPrev).Length2D() < 0.5f)
							break; // walled: straight cannot arrive, orbit may flank
						const Vec3 vSEye = vSim + pLocal->m_vecViewOffset();
						// vSim is already the POST-move position of the command
						// that produced it, so this is the same post-move
						// verification the orbit scorer does. Same slack rule.
						if (TrickstabBehind(vSim, vFoeS, flYawS) >= 0.5f
							&& StabAt(vSEye, vFoeS, flYawS, flFoeDeltaYaw, flRange, vSwingMins, vSwingMaxs, pLocal, pTarget))
						{
							vStraightHitEye = vSEye;
							vStraightHitFoe = vFoeS;
							flStraightHitYaw = flYawS;
							if (++iStraightHits >= TRICKSTAB_MIN_HITTABLE_TICKS)
							{
								bStraightHit = true;
								break;
							}
						}
						else
							iStraightHits = 0;
					}
					MeleeEngineEnd(pLocal);
					}
				}
				iStraightLen = bStraightHit ? int(vStraightMoves.size()) : 0;
				if (iStraightLen < 2)
					bStraightHit = false;
			}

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
				// The warp shifts only OUR commands: the foe advances at natural
				// server ticks, not our injected ones, so it stays at its led
				// current-tick position for the whole warp. Ghost walks stay frozen
				// at their record tick - the backtrack attack resolves there.
				struct SimTarget_t { bool bCenter; int iCorner; int iSide; bool bDirect; };
				SimTarget_t aTargets[4] = {};
				int iTargets = 0;

				const bool bBehindCone = fabsf(TrickstabNorm(TrickstabYaw(vLead, vMyPos) - (flWalkYaw + 180.f))) <= 90.f;
				if (bHist || bStairstab)
					aTargets[iTargets++] = { true, -1, 0, false };
				else
				{
					// Side-selected planning: simulate only the entry on the
					// player's current side (nearest entry corner). The far-side
					// orbit must cross the foe's front and is guaranteed-fail
					// work; planning repeats every tick, so walking around to
					// the other side flips the selection optimally by itself.
					const float flDistL = (vMyPos - (vLead + vCorners[iEntryL])).Length2D();
					const float flDistR = (vMyPos - (vLead + vCorners[iEntryR])).Length2D();
					if (flDistL <= flDistR)
						aTargets[iTargets++] = { false, iEntryL, -1, false };
					else
						aTargets[iTargets++] = { false, iEntryR, 1, false };
					if (bBehindCone)
						// Behind + angle condition: direct-walk segment (dest =
						// behind spot, no orbit dest switch) so the sim closes
						// distance and can find a valid stab when too far to warp.
						aTargets[iTargets++] = { true, -1, 0, true };
				}

				DirResult_t aRes[4] = {};
				float aHitYaw[4] = {};
				std::vector<Vec3> aMoves[4];
				int iDirSide[4] = {};
				bool aVelOk[4] = { true, true, true, true };
				const float flWalkSpd = std::max(1.f, pLocal->m_flMaxspeed());
				int iDirs = 0;
				float flBestScore = -1.f;
				int iBestTick = INT_MAX;
				int iBest = -1;
				bool bBestVelOk = false;
				Vec3 vBestDest = {};
				int iHor = iBestTickG < INT_MAX ? std::min(iTicks, iBestTickG + 1) : iTicks;

				for (int i = 0; i < iTargets && iDirs < 4; i++)
				{
					const SimTarget_t& t = aTargets[i];
					const int iSide = t.iSide;
					const float flFoeYawLive = bHist ? flWalkYaw : flFoeYaw;
					const Vec3 vFarC = t.bCenter ? vCorners[0] : vCorners[t.iCorner ^ 3];
					DirResult_t& r = aRes[iDirs];

					const bool bWalkOk = bHist
						? SimWalkGhost(pLocal, vLead + vBackOff, iHor, r.vPath, aMoves[iDirs], r.vEnd, r.vDir)
						: SimWalkTick(pLocal, pTarget, iSide, vBackOff, vFarC, iHor, vFoePath, flWalkYaw, flFoeYawLive, true, t.bDirect, vOMin, vOMax, vTMin, vTMax, r.vPath, aMoves[iDirs], r.vEnd, r.vDir);
					if (!bWalkOk || r.vPath.empty())
						continue;

					r.flScore = ScorePath(pLocal, pTarget, r.vPath, vFoePath, vLead, vLeadEye, flWalkYaw, flWalkDelta, flRange, vSwingMins, vSwingMaxs, r.vHitPos, r.vHitEye, r.vHitFoe, r.iHitTick, r.iHitCount, r.vHits, nullptr, &aHitYaw[iDirs]);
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
								r.flScore = ScorePath(pLocal, pTarget, vPT, vFT, vLead, vLeadEye, flWalkYaw, flWalkDelta, flRange, vSwingMins, vSwingMaxs, r.vHitPos, r.vHitEye, r.vHitFoe, r.iHitTick, r.iHitCount, r.vHits, nullptr, &aHitYaw[iDirs]);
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
									r.flScore = ScorePath(pLocal, pTarget, vPT, vFT, vLead, vLeadEye, flWalkYaw, flWalkDelta, flRange, vSwingMins, vSwingMaxs, r.vHitPos, r.vHitEye, r.vHitFoe, r.iHitTick, r.iHitCount, r.vHits, nullptr, &aHitYaw[iDirs]);
									r.bHittable = r.flScore >= 0.f;
								}
							}
						}
					}

					m_iTotalPoints += r.iHitCount;
					const int iIdx = iDirs++;
					iDirSide[iIdx] = iSide;
					// Velocity preservation: a side whose sim speed drops below 75% of
					// walk speed is killing momentum; prefer a hittable side that keeps it.
					aVelOk[iIdx] = TrickstabPathMinSpeed(r.vPath) >= 0.75f * flWalkSpd;
					if (r.bValid && r.bHittable)
					{
						bool bTake;
						if (iBest < 0)
							bTake = true;
						else if (aVelOk[iIdx] != bBestVelOk)
							bTake = aVelOk[iIdx]; // velocity-preserving side wins outright
						else
							bTake = (r.iHitTick < iBestTick || (r.iHitTick == iBestTick && r.flScore > flBestScore + 1e-6f));
						if (bTake)
						{
							flBestScore = r.flScore;
							iBestTick = r.iHitTick;
							iBest = iIdx;
							bBestVelOk = aVelOk[iIdx];
							vBestDest = r.vHitPos;
						}
					}
				}

				if (iBest >= 0)
				{
					const bool bMargT = TrickstabBehind(aRes[iBest].vHitPos, aRes[iBest].vHitFoe, aHitYaw[iBest]) >= 0.5f;
					if ((bMargT && !bMargG) || (bMargT == bMargG && (iBestTick < iBestTickG || (iBestTick == iBestTickG && flBestScore > flBestScoreG + 1e-6f))))
					{
						bMargG = bMargT;
						bOldG = bHist;
						bStraightG = false;
						iSideG = iDirSide[iBest];
						flBestScoreG = flBestScore;
						iBestTickG = iBestTick;
						pBestEnt = pTarget;
						vBestHitPosG = aRes[iBest].vHitPos;
						vBestHitEyeG = aRes[iBest].vHitEye;
						vBestHitFoeG = aRes[iBest].vHitFoe;
						vBestDestG = vBestDest;
						iBestMinTG = aRes[iBest].iHitTick + 1;
						vBestPathG = aRes[iBest].vPath;
						vBestMovesG = aMoves[iBest];
						vAssistPathL.clear();
						vAssistPathR.clear();
						flAssistAngL = flAssistAngR = -2.f;
						bAssistHitL = bAssistHitR = false;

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
							if (iSk < 0) { vAssistPathL = aRes[k].vPath; flAssistAngL = flAngK; if (aRes[k].bHittable && aRes[k].iHitTick >= 0) { vAssistHitL = aRes[k].vHitPos; bAssistHitL = true; } }
							else { vAssistPathR = aRes[k].vPath; flAssistAngR = flAngK; if (aRes[k].bHittable && aRes[k].iHitTick >= 0) { vAssistHitR = aRes[k].vHitPos; bAssistHitR = true; } }
						}

						vLeadB = vLead;
						vLeadEyeB = vLeadEye;
						for (int i = 0; i < 4; i++)
							vCornersB[i] = vCorners[i];
						flFoeYawB = aHitYaw[iBest];
						flFoeDeltaB = flWalkDelta;
					}
				}

				if (bStraightHit)
				{
					const int iStraightTick = iStraightLen - 1;
					// Straight is margin-true by construction; score above any
					// orbit path so the tie-break prefers the simpler walk.
					if (!bMargG || (iStraightTick < iBestTickG || (iStraightTick == iBestTickG && TRICKSTAB_STRAIGHT_SCORE > flBestScoreG + 1e-6f)))
					{
						bMargG = true;
						bOldG = false;
						bStraightG = true;
						iSideG = 0;
						flBestScoreG = 2.0f;
						iBestTickG = iStraightTick;
						pBestEnt = pTarget;
						vBestHitPosG = vStraightPath.back();
						vBestHitEyeG = vStraightHitEye;
						vBestHitFoeG = vStraightHitFoe;
						vBestDestG = vStraightPath.back();
						iBestMinTG = iStraightLen;
						vBestPathG = vStraightPath;
						vBestMovesG = vStraightMoves;
						vAssistPathL.clear();
						vAssistPathR.clear();
						flAssistAngL = flAssistAngR = -2.f;
						bAssistHitL = bAssistHitR = false;
						vLeadB = vLead;
						vLeadEyeB = vLeadEye;
						for (int i = 0; i < 4; i++)
							vCornersB[i] = vCorners[i];
						flFoeYawB = flStraightHitYaw;
						flFoeDeltaB = flFoeDeltaYaw;
						if (Vars::Aimbot::Melee::TrickstabDraw.Value)
						{
							MeleePreview::AddPath(MeleePreview::Trickstab,
								std::span<const Vec3>(vStraightPath).first(std::min(vStraightPath.size(), size_t(iStraightTick) + 2)),
								I::GlobalVars->realtime + TICK_INTERVAL, Vars::Aimbot::Melee::TrickstabPathColor.Value);
						}
					}
				}

				if (Vars::Aimbot::Melee::TrickstabDraw.Value)
				{
					const float flUntilT = I::GlobalVars->realtime + TICK_INTERVAL;
					for (int i = 0; i < iDirs; i++)
					{
						if (aRes[i].vPath.empty())
							continue;
						size_t nDraw = aRes[i].vPath.size();
						if (aRes[i].bHittable && aRes[i].iHitTick >= 0)
							nDraw = std::min(nDraw, size_t(aRes[i].iHitTick) + 2);
						Color_t tColT = Vars::Aimbot::Melee::TrickstabPathColor.Value;
						if (!aRes[i].bHittable)
							tColT.a /= aRes[i].bValid ? 2 : 4;
						MeleePreview::AddPath(MeleePreview::Trickstab,
							std::span<const Vec3>(aRes[i].vPath).first(nDraw), flUntilT, tColT);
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

	// Foe-motion allowance. The plan froze the foe at claim, but the server
	// kept ticking him while our burst was choked. Re-verify the arrival
	// against the LIVE foe from the planned post-move eye - the position the
	// knife actually traces from, since the server runs ProcessMovement before
	// ItemPostFrame - and abort rather than swing at a stale geometry. Stateless:
	// a failed check ends the commit and the next claim re-verifies from truth.
	auto fnArrivalLive = [&](int iStep) -> bool
	{
		if (m_bCommitOld || !pExec || s_vCommitPath.empty())
			return true; // ghost commit rewinds onto the record, not live state
		const size_t iArr = std::min(size_t(std::max(iStep, 0)) + 1, s_vCommitPath.size() - 1);
		const Vec3 vArr = s_vCommitPath[iArr];
		const Vec3 vEye = vArr + pLocal->m_vecViewOffset();
		const Vec3 vFoe = pExec->m_vecOrigin();
		const float flYaw = H::Entities.GetEyeAngles(pExec->entindex()).y;
		const float flDelta = H::Entities.GetDeltaAngles(pExec->entindex()).y;
		if (!TrickstabBehindLegal(TrickstabBehind(vArr, vFoe, flYaw)))
			return false;
		return StabAt(vEye, vFoe, flYaw, flDelta, flRange, vSwingMins, vSwingMaxs, pLocal, pExec);
	};

	const bool bAssist = Vars::Aimbot::Melee::TrickstabAssist.Value;
	// Warp owns the approach the instant the sim verifies a hittable path.
	// Assist (and the unit-test rig homing) must not steer during planning,
	// the claim-cooldown wait, the commit, or the post-commit hold: any extra
	// movement there knocks the player off the verified orbit entry. The
	// assist target is exposed ONLY when assist actually owns movement.
	const bool bWarpOwns = m_bCommitting || bBonusTick || m_bBestHittable;
	// pBestEnt exists ONLY when a hittable path was found (=> bWarpOwns), so the
	// assist target must fall back to pExec: gating it on pBestEnt alone made it
	// permanently -1, the rig never yielded, and homing fought the assist into
	// the foe's AABB wall.
	CTFPlayer* pFoeA = pBestEnt ? pBestEnt : pExec;
	const bool bAssistInReach = pFoeA && (pFoeA->m_vecOrigin() - vMyPos).Length2D() <= flMaxReach;
	m_iAssistTarget = (bAssist && !bWarpOwns && bAssistInReach) ? pFoeA->entindex() : -1;
	if (m_bCommitting)
	{
		// Track the live target's closest AABB point every tick: movement is a
		// frozen validated replay (frozen time), so the aim is free to follow
		// the nearest surface instead of a fixed eye point. Ghost commits keep
		// aiming at the ghost (the swing is rewound there). The verified
		// commit aim still takes the swing tick itself in AimbotMelee.
		Vec3 vAimPos;
		if (s_bCommitOld && pExec)
			vAimPos = s_vCommitFoe + pExec->m_vecViewOffset();
		else if (pExec)
		{
			const Vec3 vFMin = pExec->m_vecOrigin() + pExec->m_vecMins();
			const Vec3 vFMax = pExec->m_vecOrigin() + pExec->m_vecMaxs();
			vAimPos = pLocal->GetShootPos().Clamp(vFMin, vFMax);
		}
		else
			vAimPos = vLeadEyeX;
		const Vec3 vAim = Math::CalcAngle(pLocal->GetShootPos(), vAimPos);
		pCmd->viewangles.x = vAim.x;
		pCmd->viewangles.y = vAim.y;

		const bool bAbortFace = IsFacingAbort();
		const int iStepNow = TrickstabPlanIndex(s_iCommitLen, m_iCommitLeft);

		if (bAbortFace)
			fnCancelCommit("target_facing");
		else if (m_iCommitLeft <= 1 && !fnArrivalLive(iStepNow))
			fnCancelCommit("foe_moved");
		else if (m_iCommitLeft == 0 && (m_vCommitDir - vMyPos).Length2D() < TRICKSTAB_ARRIVAL_EPS)
		{
			// Final stopped-time stab tick at arrival. Same single writer as
			// every other commit tick, so stance and jump stay latched here too.
			// The recorded move is zeroed as well: FinalizePlannedMovement runs
			// after this and re-plants the recorded move, so a stale last step
			// would walk straight through the hold.
			m_vPlanCommandMove = {};
			m_vPlanCommandBefore = pLocal->m_vecOrigin();
			m_vPlanCommandAfter = pLocal->m_vecOrigin();
			SetCommandMovement(pCmd, { 0.f, 0.f }, m_bCommitJump && (pLocal->m_fFlags() & FL_ONGROUND));
			if (m_bCommitDuck)
				pCmd->buttons |= IN_DUCK;
			else
				pCmd->buttons &= ~IN_DUCK;
		}
		else
		{
			fnPlantPlan(iStepNow);
		}
	}
	else if (bAssist && !bBonusTick && !m_bBestHittable && bAssistInReach)
	{
		// Approach assist (no viable warp yet): steer toward the foe's behind-back
		// spot, routing around the padded Minkowski corner on the shorter side
		// (iSide 0 = auto). Never target the foe origin - walking straight at it
		// from the side is the side-hug/wall-pin bug. The steer already extends
		// past the silhouette corner, so no extra overshoot projection here.
		// Movement only; view/jump/duck untouched; a hard counter-push (90+
		// degrees off) hands control back instantly.
		const float flSM = G::OriginalCmd.sidemove;
		const float flFM = G::OriginalCmd.forwardmove;
		const bool bManual = Vars::Aimbot::Melee::TrickstabSide.Value == Vars::Aimbot::Melee::TrickstabSideEnum::Manual;
		int iSide = 0;
		if (bManual)
			iSide = (flSM <= -TRICKSTAB_MANUAL_THRESH) ? -1 : (flSM >= TRICKSTAB_MANUAL_THRESH ? 1 : 0);

		// Approach assist runs in LIVE time: lead the foe's origin and yaw to the
		// intercept point, and route around the hull half-way into the intercept,
		// so a bot walking straight at us does not close into our face before we
		// clear its corner. Steering around the stale origin did exactly that.
		const Vec3 vFoeNow = pFoeA->m_vecOrigin();
		Vec3 vFoeVel = pFoeA->m_vecVelocity();
		vFoeVel.z = 0.f;
		const float flDistA = (vFoeNow - vMyPos).Length2D();
		const float flCloseSpd = std::max(SDK::MaxSpeed(pLocal) + vFoeVel.Length2D(), 200.f);
		const float flLeadT = std::clamp(flDistA / flCloseSpd, 0.04f, 0.25f);

		// Progress the foe with the movement simulator (friction/air/accel)
		// instead of linear extrapolation: bots stop/turn at path ends and a
		// linear lead overshoots them into the assist's padded hull.
		Vec3 vFoePred = vFoeNow + vFoeVel * flLeadT;
		{
			MoveStorage tFoeSim = {};
			if (F::MoveSim.Initialize(pFoeA, tFoeSim, false, true, false) && !tFoeSim.m_bFailed)
			{
				const int iFoeSteps = std::clamp(int(flLeadT / TICK_INTERVAL), 1, 32);
				for (int k = 0; k < iFoeSteps; k++)
					F::MoveSim.RunTick(tFoeSim);
				vFoePred = tFoeSim.m_MoveData.m_vecAbsOrigin;
			}
		}
		const float flYawNow = H::Entities.GetEyeAngles(pFoeA->entindex()).y;
		const float flYawDelta = H::Entities.GetDeltaAngles(pFoeA->entindex()).y;
		const float flYawPred = flYawNow + flYawDelta * (flLeadT / TICK_INTERVAL);
		Vec3 vFoeFwdPred = {};
		Math::AngleVectors({ 0.f, flYawPred, 0.f }, &vFoeFwdPred);
		vFoeFwdPred.Normalize2D();

		// Assist rides a wider clearance than the warp plan (2x the plan pad):
		// guidance must stay comfortably off the moving hull while live.
		const float flHalfExt = (pFoeA->m_vecMaxs().x - pLocal->m_vecMins().x) + 2.f * TRICKSTAB_MINK_PAD;
		const Vec3 vDest = vFoePred - vFoeFwdPred * (flHalfExt + 4.f);
		const Vec3 vAvoidFoe = vFoeNow + vFoeVel * std::min(flLeadT * 0.5f, 0.12f);

		// Coast: where neutral input ends this tick. Steering from the current
		// origin would chase a position we are already leaving.
		Vec3 vCoast = vMyPos;
		if (I::ClientState)
		{
			MoveStorage tObserved = {};
			const int iSeq = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
			if (GetMeleePlanningState(pLocal, iSeq, tObserved))
				vCoast = TrickstabCoastProbe(tObserved);
		}

		static int iTanSideA = 0;
		const float flSpeedA = pLocal->m_vecVelocity().Length2D();
		Vec3 vDir = TrickstabSteerDir(vCoast, vDest, vAvoidFoe, flHalfExt, iSide,
			flSpeedA, s_vLastDir, iTanSideA);
		if (vDir.Length2D() >= 0.5f)
		{
			// If the user is actively pushing 90+ degrees away from the
			// optimal direction, stop assisting instantly and hand control
			// back. In manual mode the left/right input already chose the
			// closest side they mean; a hard counter-push still releases.
			bool bRelease = false;
			const float flInMag = std::hypot(flFM, flSM);
			if (flInMag > TRICKSTAB_MANUAL_THRESH)
			{
				const float flRad = pCmd->viewangles.y * TRICKSTAB_DEG2RAD;
				const auto vUserW = TrickstabMoveWorld(cosf(flRad), sinf(flRad), flFM, flSM);
				const float flUL = std::hypot(vUserW[0], vUserW[1]);
				if (flUL > 1.f)
				{
					const float flDot = (vUserW[0] * vDir.x + vUserW[1] * vDir.y) / (flUL * vDir.Length2D());
					if (flDot <= 0.f)
						bRelease = true; // 90 degrees or more off
				}
			}
			if (!bRelease)
			{
				s_vLastDir = vDir;
				const auto vMove = MeleeWorldToCommand(pCmd->viewangles.y,
					s_vLastDir.x * TRICKSTAB_MOVE_SPEED, s_vLastDir.y * TRICKSTAB_MOVE_SPEED);
				// Forward/side only. Jump, duck and view are left exactly
				// as AutoJump/the user set them - assist must never clobber
				// the bhop edge (that is what stopped bhop after a miss).
				SetCommandMovementOnly(pCmd, { vMove[0], vMove[1] });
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
		&& m_iTotalPoints >= 1 && iMaxPacket >= m_iMinTicks
		// Never claim while the previous commit's hold window is still running.
		// The plan had ended and the swing was already spent; a fresh claim in
		// that window is what took over mid-sequence and wrecked both.
		&& m_iBonusLeft <= 0)
	{
		// One side owns one commit. After an abort or a natural end, the same
		// target may continue the latched side but may not flip to a
		// different one inside the window - that flip is what reads as
		// random side-switching air swings. Straight warp buckets as
		// forward, same as an orbit-center path.
		const int iClaimSide = bStraightG ? 0 : iSideG;
		const bool bSideBlocked = m_iLastAbortTarget >= 0
			&& pBestEnt->entindex() == m_iLastAbortTarget
			&& iClaimSide != m_iLastAbortSide
			&& I::GlobalVars->tickcount - m_iLastAbortTick < TRICKSTAB_SIDE_HYSTERESIS;
		if (bSideBlocked)
		{
			fnLogSearch("side_hysteresis");
			return;
		}
		const float flBehind = TrickstabBehind(vBestHitPosG, vBestHitFoeG, flFoeYawB);
		Vec3 vSolvedAim = {};
		// A graze-legal claim is a coin flip once the foe moves during our
		// stopped time, so the margin is required, not merely legal.
		if (flBehind >= TRICKSTAB_MIN_BEHIND && StabAt(vBestHitEyeG, vBestHitFoeG, flFoeYawB, flFoeDeltaB, flRange, vSwingMins, vSwingMaxs, pLocal, pBestEnt, &vSolvedAim))
		{
			m_bCommitting = true;
			m_bWarpDirect = bStraightG;
			m_bCommitOld = bOldG;
			m_iCommitSide = iClaimSide;
			m_vCommitAim = vSolvedAim;
			m_bHasCommitAim = true;
			m_bCommitPressed = false;
			// Latch the stance the plan was simulated against. Everything from
			// here replays it; nothing else owns duck or jump until the commit
			// and its hold window end.
			m_bCommitDuck = pLocal->IsDucking() || (G::OriginalCmd.buttons & IN_DUCK) != 0;
			m_bCommitJump = (G::OriginalCmd.buttons & IN_JUMP) != 0;
			m_vCommitDir = vBestDestG;
			m_iClaimTick = I::GlobalVars->tickcount;
			m_iClaimCmdTick = pCmd->tick_count;
			m_iCommitLeft = m_iMinTicks;
			s_iCommitLen = m_iMinTicks;
			m_iCommitAge = 0;
			m_iCommitTarget = pBestEnt->entindex();
			m_iDivergeTicks = 0;
			s_vCommitPath = vBestPathG;
			s_vCommitMoves = vBestMovesG;
			s_bCommitOld = bOldG;
			s_vCommitFoe = vBestHitFoeG;

			if (MeleeReach::ShiftAllowed())
			{
				F::Ticks.m_bWarp = true;
				F::Ticks.m_eWarpOwner = EWarpOwner::Trickstab;
				F::Ticks.m_iShiftedGoal = F::Ticks.ReleaseGoal(m_iMinTicks - 1);
			}
			else
				g_CombatTelemetry.LogEvent("MELEE_SHIFT_BLOCKED", "{\"src\":\"trickstab\"}");

			const int iSequence = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
			MoveStorage tCapture = {};
			const bool bPreCapture = GetMeleePlanningState(pLocal, iSequence, tCapture);
			g_CombatTelemetry.Trigger("TRICKSTAB_CLAIM", std::format(
				"{{\"seq\":{},\"cmd\":{},\"ent\":{},\"old\":{},\"direct\":{},\"side\":{},\"bestTick\":{},\"minT\":{},\"bank\":{},\"choked\":{},\"packetCap\":{},\"preCapture\":{},\"behind\":{:.3f},\"yaw\":{:.2f},\"planMs\":{:.3f},\"dest\":[{:.1f},{:.1f},{:.1f}],\"foe\":[{:.1f},{:.1f},{:.1f}]}}",
				iSequence, pCmd->command_number, m_iCommitTarget, bOldG ? 1 : 0, bStraightG ? 1 : 0, iClaimSide, iBestTickG, m_iMinTicks, iBank,
				I::ClientState->chokedcommands, iMaxPacket, bPreCapture ? 1 : 0, flBehind, flFoeYawB,
				std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - tPlanStart).count(),
				vBestDestG.x, vBestDestG.y, vBestDestG.z, vBestHitFoeG.x, vBestHitFoeG.y, vBestHitFoeG.z
			));

			// The claim tick is the first simulated movement, not a direction
			// reconstructed from the position that movement produced.
			fnPlantPlan(0);
		}
	}
	else if (!m_bCommitting)
		fnLogSearch(m_bBestHittable ? "not_ready_or_packet_budget" : "no_valid_path");
}


#ifdef TRICKSTAB_UNIT_TEST
#include "../../../Core/Core.h"
// ---------------------------------------------------------------------------
// In-game self test. Load the DLL with -UnitTest: it switches to
// tr_walkway_rc2 and alternates two approaches per attempt: a fixed ambush
// spot (the ONLY setpos ever used), and walking straight at a bot with plain
// forward input while the assist does the rest. Lets the trickstab work the
// walking bots, teleports back to the spot after spot-mode commits and unloads
// the DLL after TRICKSTAB_TEST_ATTEMPTS commits. Telemetry is already written
// per commit by the normal capture path (output\combat_telemetry.jsonl).
// ---------------------------------------------------------------------------
namespace
{
	constexpr int TRICKSTAB_TEST_ATTEMPTS = 20;
	constexpr int AUTOWARP_TEST_ATTEMPTS = 12;	// 4 each: plain / charge-early / charge-late
	constexpr int DT_TEST_ATTEMPTS = 12;			// melee doubletap + antiwarp instant hits
	constexpr float TRICKSTAB_TEST_POS[3] = { -9.851298f, 2196.169434f, -329.945496f };
	constexpr float TRICKSTAB_TEST_ANG[3] = { 6.133539f, 89.509827f, 0.f };
	constexpr float TRICKSTAB_TEST_POS10[3] = { 320.148702f, 2196.169434f, -329.945496f }; // angle phase: +330x off-lane

	int g_iTestStage = 0;			// 0 idle, 1 map requested, 2 running, 3 done
	int g_iTestAttempts = 0;
	float g_flTestNext = 0.f;		// earliest curtime for the next console action
	float g_flTestReturnAt = 0.f;	// when to teleport back to the spot
	bool g_bTestWasCommitting = false;
	float g_flTestStart = 0.f;
	int g_iTestActionCount = 0;
	int g_iTestMode = 0;			// phase 0: 0 spot, 1 walk. phase 1: 0 plain, 1 charge-early, 2 charge-late
	int g_iTestPhase = 0;			// 0 trickstab (spy), 1 autowarp (demoman, keeps its charge shield)
	bool g_bTestPhaseReady = false;	// class + melee weapon confirmed, spot teleport queued
	float g_flTestClassAt = 0.f;	// rate limit for joinclass re-issue
	float g_flTestPhaseStart = 0.f;	// phase start curtime (timeout safety)
	int g_iTestReturnTries = 0;		// bounded retries for ONE return teleport (setpos can be refused)
	float g_flTestIdleSince = 0.f;	// last commit end / phase start, for the slow reposition net

	bool TrickstabTestCommand(const char* sCommand, CTFPlayer* pLocal)
	{
		if (I::GlobalVars->curtime < g_flTestNext)
			return false;
		I::EngineClient->ClientCmd_Unrestricted(sCommand);
		// Console commands are rate limited by the engine; space them out.
		g_flTestNext = I::GlobalVars->curtime + 0.25f;
		++g_iTestActionCount;
		return true;
	}

	// Teleport to the spot. Cheats are re-enabled with every attempt because a
	// map change resets sv_cheats, and setpos silently does nothing without it.
	bool TrickstabTestTeleport(CTFPlayer* pLocal)
	{
		// One command string: two separate calls would trip the rate limit and
		// the setpos would never be sent.
		const float* pPos = (g_iTestPhase == 10) ? TRICKSTAB_TEST_POS10 : TRICKSTAB_TEST_POS;
		return TrickstabTestCommand(std::format("sv_cheats 1; setpos {:.6f} {:.6f} {:.6f}; setang {:.6f} {:.6f} {:.6f}",
			pPos[0], pPos[1], pPos[2],
			TRICKSTAB_TEST_ANG[0], TRICKSTAB_TEST_ANG[1], TRICKSTAB_TEST_ANG[2]).c_str(), pLocal);
	}

	bool TrickstabTestAtSpot(CTFPlayer* pLocal)
	{
		const float* pPos = (g_iTestPhase == 10) ? TRICKSTAB_TEST_POS10 : TRICKSTAB_TEST_POS;
		const Vec3 vPos = { pPos[0], pPos[1], pPos[2] };
		// Check z too: a charge can carry us off/below the platform while x/y stay near the spot,
		// leaving the bots vertically out of reach. A 2D-only check would call that "at the spot".
		const Vec3 vDiff = pLocal->m_vecOrigin() - vPos;
		return vDiff.Length2D() < 24.f && fabsf(vDiff.z) < 48.f;
	}

	// Walk mode: pure user-style input - face the nearest living enemy bot and
	// hold forward in a straight line. No teleports; the assist/claim does the
	// rest once the target is hittable.
	void TrickstabTestWalk(CTFPlayer* pLocal, CUserCmd* pCmd)
	{
		CTFPlayer* pBest = nullptr;
		float flBestD2 = 1e30f;
		for (int i = 1; i <= I::EngineClient->GetMaxClients(); i++)
		{
			auto pE = I::ClientEntityList->GetClientEntity(i);
			if (!pE || pE->IsDormant())
				continue;
			auto pFoe = pE->As<CTFPlayer>();
			if (!pFoe || !pFoe->IsAlive() || pFoe == pLocal || pFoe->m_iTeamNum() == pLocal->m_iTeamNum())
				continue;
			const float flD2 = pLocal->m_vecOrigin().DistToSqr(pFoe->m_vecOrigin());
			if (flD2 < flBestD2) { flBestD2 = flD2; pBest = pFoe; }
		}
		if (!pBest)
		{
			SetCommandMovementOnly(pCmd, { 0.f, 0.f });
			return;
		}
		// Movement ONLY: walk toward the foe in world space using the CURRENT view.
		// Never writes viewangles, never clears IN_JUMP/IN_DUCK (the old
		// SetCommandMovement cleared the bhop edge every tick).
		Vec3 vTo = (pBest->m_vecOrigin() - pLocal->m_vecOrigin()).To2D();
		const float flL = vTo.Length2D();
		if (flL < 1.f)
		{
			SetCommandMovementOnly(pCmd, { 0.f, 0.f });
			return;
		}
		vTo = vTo * (1.f / flL);
		const auto vMove = MeleeWorldToCommand(pCmd->viewangles.y, vTo.x * 450.f, vTo.y * 450.f);
		SetCommandMovementOnly(pCmd, { vMove[0], vMove[1] });
	}

	// dt mode: doubletap + antiwarp has NO warp movement, so the player must close
	// the distance itself and then HUG the target (stop shifting) while the doubletap
	// warps away the smack delay. Walk at the nearest enemy until inside melee range,
	// then hold position. The old walk held forward forever and chased bots across the
	// map, never stopping in range, so no swing / doubletap ever fired.
	void TrickstabTestHug(CTFPlayer* pLocal, CUserCmd* pCmd)
	{
		CTFPlayer* pBest = nullptr;
		float flBestD2 = 1e30f;
		for (int i = 1; i <= I::EngineClient->GetMaxClients(); i++)
		{
			auto pE = I::ClientEntityList->GetClientEntity(i);
			if (!pE || pE->IsDormant())
				continue;
			auto pFoe = pE->As<CTFPlayer>();
			if (!pFoe || !pFoe->IsAlive() || pFoe == pLocal || pFoe->m_iTeamNum() == pLocal->m_iTeamNum())
				continue;
			const float flD2 = pLocal->m_vecOrigin().DistToSqr(pFoe->m_vecOrigin());
			if (flD2 < flBestD2) { flBestD2 = flD2; pBest = pFoe; }
		}
		if (!pBest)
		{
			SetCommandMovementOnly(pCmd, { 0.f, 0.f });
			return;
		}
		// Movement ONLY (same rule as the walk): world-space approach on the current
		// view, stop inside 40 hu. No view write, no jump/duck clobber.
		const float flDist2D = (pLocal->m_vecOrigin() - pBest->m_vecOrigin()).Length2D();
		if (flDist2D <= 40.f)
		{
			SetCommandMovementOnly(pCmd, { 0.f, 0.f });
			return;
		}
		Vec3 vTo = (pBest->m_vecOrigin() - pLocal->m_vecOrigin()).To2D();
		const float flL = vTo.Length2D();
		if (flL < 1.f)
		{
			SetCommandMovementOnly(pCmd, { 0.f, 0.f });
			return;
		}
		vTo = vTo * (1.f / flL);
		const auto vMove = MeleeWorldToCommand(pCmd->viewangles.y, vTo.x * 450.f, vTo.y * 450.f);
		SetCommandMovementOnly(pCmd, { vMove[0], vMove[1] });
	}


	// ---------------------------------------------------------------------------
	// Ladder phases 3..9 (mode file ladd-*): escalating melee configurations,
	// each validated by 12 kills. A swing that deals no damage is a miss and
	// fails the run immediately. Phases: 3 plain aimbot, 4 +DT, 5 swing pred,
	// 6 +RC, 7 +RC/DT fallback, 8 +AutoWarp (charge forced off), 9 +ChargeReach
	// (Early/Late alternated per kill). The player rotates onto the closest
	// enemy and walks/hugs to it; random jumps (1-5 s) exercise airborne
	// handling in every phase.
	// ---------------------------------------------------------------------------
	constexpr int LADDER_KILLS = 12;
	constexpr float LADDER_TIMEOUT = 300.f;
	int g_iLadderKills = 0;
	bool g_bLadderSeeded = false;
	bool g_bLadderPrimed = false;	// prev-edge state initialized from live values (no capture on tick 1)
	bool g_bLadderPrevSmack = false;
	bool g_bLadderPrevDT = false;
	bool g_bLadderPrevWarp = false;
	float g_flLadderNextJump = 0.f;
	unsigned int g_uLadderRng = 0x9E3779B9u;
	// Random-angle engagement (unit-test only, inside the ifdef block):
	int g_iLadderSeeEnt = -1;
	float g_flLadderSeeSince = 0.f;
	int g_iLadderEngageEnt = -1;
	Vec3 g_vLadderEngagePos = {};
	float g_flLadderEngageAt = 0.f;
	float g_flLadderEngageQueueAt = 0.f;
	bool g_bLadderWindowOpened = false;
	bool g_bLadderEngageFallback = false;
	bool g_bLadderEngageInit = false;
	int g_iLadderEngageCount = 0; // deterministic angle-sweep index

	struct LadderEnemy_t
	{
		int iEnt = 0;
		bool bAlive = false;
		int iHP = 0;
		Vec3 vPos = {};
	};
	struct LadderSwing_t
	{
		float flDeadline = 0.f;
		std::vector<LadderEnemy_t> vSnap;
		const char* sSrc = "?";
		int iEnt = -1;
		int iCritsAtEdge = 0; // CritHack banked crits at edge (crit assertion)
	};
	std::vector<LadderEnemy_t> g_vLadderPrev;
	std::vector<LadderSwing_t> g_vLadderSwings;

	float LadderRand01()
	{
		g_uLadderRng = g_uLadderRng * 1664525u + 1013904223u;
		return float((g_uLadderRng >> 8) & 0xFFFFFFu) / 16777216.f;
	}

	// Straight-line visibility: world/props trace eye -> target centre.
	bool LadderVisible(CTFPlayer* pLocal, CTFPlayer* pTarget)
	{
		if (!pLocal || !pTarget)
			return false;
		CTraceFilterWorldAndPropsOnly tFilter(pLocal);
		CGameTrace tTrace = {};
		SDK::Trace(pLocal->GetShootPos(), pTarget->GetCenter(), MASK_SHOT, &tFilter, &tTrace);
		return tTrace.fraction >= 0.99f;
	}

	bool LadderTeleportTo(CTFPlayer* pLocal, const Vec3& vPos, float flYaw)
	{
		return TrickstabTestCommand(std::format("sv_cheats 1; setpos {:.6f} {:.6f} {:.6f}; setang {:.6f} {:.6f} {:.6f}",
			vPos.x, vPos.y, vPos.z, 0.f, flYaw, 0.f).c_str(), pLocal);
	}

	const char* LadderPhaseName()
	{
		switch (g_iTestPhase)
		{
		case 3: return "plain";
		case 4: return "dt";
		case 5: return "swing";
		case 6: return "rc";
		case 7: return "rcdt";
		case 8: return "warp";
		case 9: return "charge";
		case 10: return "charge-angle";
		default: return "ladder";
		}
	}

	CTFPlayer* LadderNearestEnemy(CTFPlayer* pLocal, float flMaxDist)
	{
		CTFPlayer* pBest = nullptr;
		float flBestD2 = flMaxDist * flMaxDist;
		for (int i = 1; i <= I::EngineClient->GetMaxClients(); i++)
		{
			auto pE = I::ClientEntityList->GetClientEntity(i);
			if (!pE || pE->IsDormant())
				continue;
			auto pFoe = pE->As<CTFPlayer>();
			if (!pFoe || pFoe == pLocal || pFoe->m_iTeamNum() == pLocal->m_iTeamNum())
				continue;
			if (!pFoe->IsAlive())
				continue;
			const float flD2 = pLocal->m_vecOrigin().DistToSqr(pFoe->m_vecOrigin());
			if (flD2 < flBestD2) { flBestD2 = flD2; pBest = pFoe; }
		}
		return pBest;
	}

	std::vector<LadderEnemy_t> LadderSnapshotEnemies(CTFPlayer* pLocal)
	{
		std::vector<LadderEnemy_t> vOut;
		for (int i = 1; i <= I::EngineClient->GetMaxClients(); i++)
		{
			auto pE = I::ClientEntityList->GetClientEntity(i);
			if (!pE || pE->IsDormant())
				continue;
			auto pFoe = pE->As<CTFPlayer>();
			if (!pFoe || pFoe == pLocal || pFoe->m_iTeamNum() == pLocal->m_iTeamNum() || pFoe->m_iTeamNum() < 2)
				continue;
			vOut.push_back({ pFoe->entindex(), pFoe->IsAlive(), pFoe->m_iHealth(), pFoe->m_vecOrigin() });
		}
		return vOut;
	}

	void TrickstabTestLadderFinish(CTFPlayer* pLocal, bool bPass, const char* sReason)
	{
		g_iTestStage = 3;
		const float flElapsed = g_flTestStart > 0.f ? I::GlobalVars->curtime - g_flTestStart : 0.f;
		std::ofstream file;
		file.open("C:/gitProjects/amalgam-unibox/output/trickstab_unit_test.txt", std::ios_base::app);
		file << std::format("LADDER {} {} kills={}/{} reason={} time={:.0f}s built " __DATE__ " " __TIME__ "\n",
			LadderPhaseName(), bPass ? "PASS" : "FAIL", g_iLadderKills, LADDER_KILLS, sReason, flElapsed);
		file.close();
		SDK::Output("trickstab_test", std::format("Ladder {} {}: {}/{} kills ({})\n", LadderPhaseName(), bPass ? "PASS" : "FAIL", g_iLadderKills, LADDER_KILLS, sReason).c_str(),
			bPass ? SUCCESS_COLOR : ERROR_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST | OUTPUT_MENU | OUTPUT_DEBUG, ICON_MD_INFO);
		I::EngineClient->ClientCmd_Unrestricted("kill");
		U::Core.m_bUnload = true;
	}

	void TrickstabTestLadderTick(CTFPlayer* pLocal, CUserCmd* pCmd)
	{
		const float flNow = I::GlobalVars->curtime;
		// Settle window: no swing windows and no kill credit during the first
		// 2 s after phase start (load/teleport/bot spawn transients; swings the
		// aimbot fires before rig control stabilizes are not ladder swings).
		const bool bSettling = flNow - g_flTestPhaseStart < 2.f;
		if (!g_bLadderSeeded)
		{
			g_bLadderSeeded = true;
			g_uLadderRng ^= unsigned(I::GlobalVars->tickcount) * 2654435761u;
			g_iLadderEngageCount = 0;
			g_flLadderNextJump = flNow + 1.f + LadderRand01() * 4.f;
		}

		// Opening teleport FIRST (user): player goes to the defined start
		// spot (TRICKSTAB_TEST_POS) before any engagement begins - on fresh
		// spawn the bots are not visible, so engagements cannot open from
		// there. Physically before the warp early-return below: stale warp
		// state must never starve the teleport (it starved it for a whole
		// 300s attempt after a map change). Bounded retries as before.
		if (g_flTestReturnAt > 0.f && flNow >= g_flTestReturnAt)
		{
			if (TrickstabTestAtSpot(pLocal) || g_iTestReturnTries >= 3)
				g_flTestReturnAt = 0.f;
			else if (TrickstabTestTeleport(pLocal))
				++g_iTestReturnTries;
			return;
		}


		// Enemy tracking: alive -> dead transitions are the kills.
		const auto vCur = LadderSnapshotEnemies(pLocal);
		const int iKillsBeforeTick = g_iLadderKills;
		if (g_bLadderSeeded && !g_vLadderPrev.empty() && !bSettling)
		{
			for (const auto& tPrev : g_vLadderPrev)
			{
				if (!tPrev.bAlive)
					continue;
				bool bFound = false;
				for (const auto& tCur : vCur)
				{
					if (tCur.iEnt == tPrev.iEnt)
					{
						bFound = true;
						if (!tCur.bAlive)
						{
							++g_iLadderKills;
							SDK::Output("trickstab_test", std::format("Ladder {}: kill {}/{}", LadderPhaseName(), g_iLadderKills, LADDER_KILLS).c_str(),
								INFO_COLOR, OUTPUT_CONSOLE | OUTPUT_MENU | OUTPUT_DEBUG);
						}
						break;
					}
				}
				if (!bFound)
					++g_iLadderKills; // ent vanished from the snapshot while alive: died
			}
		}
		if (g_iLadderKills > iKillsBeforeTick)
		{
			g_iLadderEngageEnt = -1;
			g_bLadderWindowOpened = false;
		}
		const auto vPrevSnap = g_vLadderPrev;
		g_vLadderPrev = vCur;
		if (g_iLadderKills >= LADDER_KILLS)
		{
			TrickstabTestLadderFinish(pLocal, true, "12 kills");
			return;
		}

		// Swing edges: smack pending, DT latch, warp activation. Any of them
		// starts a damage window on a snapshot of every enemy's HP.
		auto pWep = H::Entities.GetWeapon();
		const bool bSmack = pWep && pWep->m_flSmackTime() >= 0.f;
		const bool bDT = F::Ticks.m_bDoubletap;
		const bool bWarp = F::AimbotMelee.IsWarpActive();
		// Window on commit/press edges. Clean-abort definition: no resources
		// wasted = no warp ticks spent and no cooldown started. A warp commit
		// spends warp ticks from its first tick, so commit start opens the
		// window; planner-refused plans (clean aborts) never reach here.
		// ZERO-CORRECTION RULE (intended behavior): the swing that opens a
		// window must deal damage itself, first shot. A whiff followed by a
		// correcting hit is a FAIL, not a pass. Windows close 0.6 s after
		// the edge (commit->smack <=0.33 s + HP visibility; earliest
		// correction damage is ~1.0 s out: next-swing cooldown + smack), so
		// correction damage can never credit the first window.
		// First tick only primes prev-edge state: a swing already in flight at
		// load (pressed under the pre-rig config) is not this run's swing.
		if (!g_bLadderPrimed)
			g_bLadderPrimed = true;
		else if (!bSettling && ((bSmack && !g_bLadderPrevSmack) || (bDT && !g_bLadderPrevDT) || (bWarp && !g_bLadderPrevWarp)))
		{
			LadderSwing_t tSwing;
			tSwing.flDeadline = flNow + 0.6f; // zero-correction window (see above)
			// Baseline is the PREVIOUS tick snapshot: edge detection lags the
			// press by a tick, and a DT-instant kill is already applied by
			// capture time — snapshotting current state would show the target
			// dead and make the killing swing unresolvable (false miss).
			tSwing.vSnap = vPrevSnap.empty() ? vCur : vPrevSnap;
			tSwing.sSrc = (bSmack && !g_bLadderPrevSmack) ? "smack" : ((bDT && !g_bLadderPrevDT) ? "dt" : "warp");
			tSwing.iCritsAtEdge = F::CritHack.GetAvailableCrits();
			// Target-only credit: warp windows use the planner's ent.
			tSwing.iEnt = (tSwing.sSrc == "warp") ? F::AimbotMelee.GetWarpEnt() : -1;
			if (tSwing.iEnt <= 0)
				if (auto pNear = LadderNearestEnemy(pLocal, 768.f))
				tSwing.iEnt = pNear->entindex();
			g_vLadderSwings.push_back(std::move(tSwing));
			g_bLadderWindowOpened = true;
		}
		g_bLadderPrevSmack = bSmack;
		g_bLadderPrevDT = bDT;
		g_bLadderPrevWarp = bWarp;

		// Resolve swing windows: targeted enemy HP drop or death = the swing
		// landed. Formal ladder scoring: damage suffices (kill counts
		// toward the 12 but does not change swing scoring; legacy
		// AutoTrickstab attempts require the kill itself). Deadline with
		// neither = first-shot miss = failure (zero corrections).
		for (size_t i = 0; i < g_vLadderSwings.size();)
		{
			const auto& tSwing = g_vLadderSwings[i];
			bool bHit = false;
			for (const auto& tSnap : tSwing.vSnap)
			{
				if (!tSnap.bAlive)
					continue;
				// Target-only credit: background damage/deaths never resolve
				// this window; only the targeted enemy's HP drop counts.
				if (tSwing.iEnt > 0 && tSnap.iEnt != tSwing.iEnt)
					continue;
				for (const auto& tCur : vCur)
				{
					if (tCur.iEnt == tSnap.iEnt && (!tCur.bAlive || tCur.iHP < tSnap.iHP))
					{
						// Crit assertion: crits banked at the edge + AlwaysMeleeCrit
						// means a survived hit MUST be crit damage (melee base 65
						// -> crit 195; a <130 drop is a non-crit = CritHack broke).
						if (tCur.bAlive && tSwing.iCritsAtEdge > 1
							&& tSnap.iHP - tCur.iHP < 130)
						{
							TrickstabTestLadderFinish(pLocal, false,
								"non-crit hit with crits banked (CritHack undefined behavior)");
							return;
						}
						bHit = true;
						break;
					}
				}
				if (bHit)
					break;
			}
			if (bHit)
			{
				// Hit (damage or kill): end this engagement; selection below
				// starts a fresh random-angle one next tick.
				g_iLadderEngageEnt = -1;
				g_bLadderWindowOpened = false;
				g_vLadderSwings.erase(g_vLadderSwings.begin() + i);
				continue;
			}
			if (flNow > tSwing.flDeadline)
			{
				int iSnapAlive = 0;
				float flSnapNear = -1.f;
				int iSnapNearEnt = -1;
				for (const auto& tSn : tSwing.vSnap)
				{
					if (!tSn.bAlive)
						continue;
					++iSnapAlive;
					const float flD = (tSn.vPos - pLocal->m_vecOrigin()).Length();
					if (flSnapNear < 0.f || flD < flSnapNear) { flSnapNear = flD; iSnapNearEnt = tSn.iEnt; }
				}
				const std::string sWhy = std::format("swing miss via {} ent:{} snapAlive:{} snapNearEnt:{} snapNear:{:.0f} (no damage within 0.6s of its own smack - first-shot miss, zero corrections allowed)", tSwing.sSrc, tSwing.iEnt, iSnapAlive, iSnapNearEnt, flSnapNear);
				TrickstabTestLadderFinish(pLocal, false, sWhy.c_str());
				return;
			}
			++i;
		}

		if (flNow - g_flTestPhaseStart > LADDER_TIMEOUT)
		{
			TrickstabTestLadderFinish(pLocal, false, "timeout");
			return;
		}

		// A warp owns the sequence: never touch movement.
		if (bWarp)
			return;

				// Random-angle engagement (unit-test only): pick a bot with >=1 s
		// continuous straight-line visibility, teleport to max-reach+100hu
		// from it at a random angle, then seek normally. 10 s from arrival
		// to open a swing window or the attempt fails. Bot faster than
		// 250 hu/s cannot be chased meaningfully -> standard spot fallback.
		// RC phases (6/7) keep the standard fixed spot: deterministic approach
		// geometry guarantees primer prep time; random teleports break it randomly.
		if (!bSettling && !g_bLadderEngageFallback && g_iTestPhase != 6 && g_iTestPhase != 7)
		{
			// Bots capped by CLASS, not convar: sv_maxspeed is global and would cap
			// the player too. Soldier (3) = 230 hu/s; player keeps normal demo
			// speed and can always catch up. Measured-speed fallback below gates.
			if (!g_bLadderEngageInit && TrickstabTestCommand("bot_changeclass 3", pLocal))
				g_bLadderEngageInit = true;
			CTFPlayer* pEngage = nullptr;
			if (g_iLadderEngageEnt > 0)
			{
				if (auto pE = I::ClientEntityList->GetClientEntity(g_iLadderEngageEnt); pE && !pE->IsDormant())
					pEngage = pE->As<CTFPlayer>();
				if (pEngage && !pEngage->IsAlive())
				{
					g_iLadderEngageEnt = -1;
					g_bLadderWindowOpened = false;
					pEngage = nullptr;
				}
			}
			if (!pEngage)
			{
				auto pCand = LadderNearestEnemy(pLocal, 4096.f);
				const int iCandEnt = pCand ? pCand->entindex() : -1;
				const bool bVis = pCand && LadderVisible(pLocal, pCand);
				if (bVis && iCandEnt == g_iLadderSeeEnt && flNow - g_flLadderSeeSince >= 1.0f)
				{
					if (pCand->m_vecVelocity().Length2D() > 250.f)
					{
						g_bLadderEngageFallback = true;
						SDK::Output("trickstab_test", "Ladder engagement fallback: bot faster than 250hu/s, standard start position\n", INFO_COLOR, OUTPUT_CONSOLE | OUTPUT_MENU | OUTPUT_DEBUG);
					}
					else
					{
						auto pWepNow = H::Entities.GetWeapon();
						const float flReach = pWepNow ? MeleeReach::Radius(pLocal, pWepNow) : 300.f;
						const Vec3 vBot = pCand->m_vecOrigin();
						bool bPlaced = false;
						for (int iTry = 0; iTry < 8 && !bPlaced; ++iTry)
						{
							// Honest angle policy (user): uniform random in the FRONT
							// hemisphere (-90..+90 deg from bot heading), 10% direct
							// back chase (180 deg, exercises backtrack), plus one
							// forced back engagement every 12th so at least one
							// backtrack check always runs in a 12-kill test.
							const bool bForcedBack = (g_iLadderEngageCount % 12 == 11);
							const float flBaseAng = (bForcedBack || LadderRand01() < 0.10f)
								? 180.f : (LadderRand01() * 2.f - 1.f) * 90.f;
							const float flHeadRad = pCand->m_vecVelocity().Length2D() > 1.f
								? atan2f(pCand->m_vecVelocity().y, pCand->m_vecVelocity().x)
								: Math::Deg2Rad(H::Entities.GetEyeAngles(iCandEnt).y);
							const float flRad = flHeadRad + Math::Deg2Rad(flBaseAng + static_cast<float>(iTry) * 45.f);
							Vec3 vDest = { vBot.x + cosf(flRad) * (flReach + 150.f), vBot.y + sinf(flRad) * (flReach + 150.f), vBot.z + 2.f };
							CTraceFilterWorldAndPropsOnly tFl(pLocal);
							CGameTrace tGround = {};
							SDK::Trace(vDest + Vec3{ 0.f, 0.f, 128.f }, vDest - Vec3{ 0.f, 0.f, 512.f }, MASK_PLAYERSOLID, &tFl, &tGround);
							CTraceFilterWorldAndPropsOnly tLos(pLocal);
							CGameTrace tLosTr = {};
							SDK::Trace(vBot + Vec3{ 0.f, 0.f, 64.f }, vDest + Vec3{ 0.f, 0.f, 64.f }, MASK_SHOT, &tLos, &tLosTr);
							if (tLosTr.fraction < 0.99f)
								continue;
							if (tGround.fraction >= 1.f)
								continue;
							const float flYaw = Math::CalcAngle(vDest, vBot).y;
							if (LadderTeleportTo(pLocal, vDest, flYaw))
							{
								g_iLadderEngageEnt = iCandEnt;
								g_iLadderEngageCount++;
								g_vLadderEngagePos = vDest;
								g_flLadderEngageQueueAt = flNow;
								g_flLadderEngageAt = 0.f;
								g_bLadderWindowOpened = false;
								bPlaced = true;
							}
						}
						if (!bPlaced)
							g_bLadderEngageFallback = true;
					}
				}
				else if (!bVis || iCandEnt != g_iLadderSeeEnt)
				{
					g_iLadderSeeEnt = iCandEnt;
					g_flLadderSeeSince = flNow;
				}
				if (!g_bLadderEngageFallback)
				{
					SetCommandMovementOnly(pCmd, { 0.f, 0.f });
					return;
				}
			}
			else
			{
				const bool bArrived = (pLocal->m_vecOrigin() - g_vLadderEngagePos).Length2D() < 24.f
					&& fabsf(pLocal->m_vecOrigin().z - g_vLadderEngagePos.z) < 96.f;
				if (!bArrived)
				{
					if (flNow - g_flLadderEngageQueueAt > 3.f)
					{
						g_bLadderEngageFallback = true;
						g_iLadderEngageEnt = -1;
					}
					else
					{
						LadderTeleportTo(pLocal, g_vLadderEngagePos, Math::CalcAngle(pLocal->m_vecOrigin(), pEngage->m_vecOrigin()).y);
						SetCommandMovementOnly(pCmd, { 0.f, 0.f });
						return;
					}
				}
				else
				{
					if (g_flLadderEngageAt <= 0.f)
						g_flLadderEngageAt = flNow;
					if (!g_bLadderWindowOpened && flNow - g_flLadderEngageAt > 10.f)
					{
						TrickstabTestLadderFinish(pLocal, false, "no attempt within 10s of engagement start");
						return;
					}
					// Engaged and arrived: fall through to normal seek below.
				}
			}
		}

// Drive: rotate onto the closest enemy and walk (warp phases) or
		// hug at 40 hu (all other phases). Movement only, on the current
		// view; the view yaw rotates to the target as requested.
		// Angle phase: hold still off-lane (bots walk the lane straight past
		// us); silent planner yaw does the aiming, charge commits must
		// steer across the lane under the server yaw cap.
		if (g_iTestPhase == 10 && g_iLadderEngageEnt <= 0)
		{
			// Re-spot between kills: a charge carries us across the lane, so
			// each engagement must restart from the same off-lane geometry.
			if (g_iLadderEngageEnt <= 0 && !TrickstabTestAtSpot(pLocal))
				TrickstabTestTeleport(pLocal);
			SetCommandMovementOnly(pCmd, { 0.f, 0.f });
			return;
		}
		auto pBest = LadderNearestEnemy(pLocal, 4096.f);
		if (!pBest)
		{
			SetCommandMovementOnly(pCmd, { 0.f, 0.f });
			return;
		}
		pCmd->viewangles.y = Math::CalcAngle(pLocal->m_vecOrigin(), pBest->m_vecOrigin()).y;
		const bool bWalk = g_iTestPhase >= 8;
		const float flDist2D = (pLocal->m_vecOrigin() - pBest->m_vecOrigin()).Length2D();
		if (bDT || (!bWalk && flDist2D <= 40.f))
		{
			SetCommandMovementOnly(pCmd, { 0.f, 0.f });
		}
		else
		{
			Vec3 vTo = (pBest->m_vecOrigin() - pLocal->m_vecOrigin()).To2D();
			const float flL = vTo.Length2D();
			if (flL >= 1.f)
			{
				vTo = vTo * (1.f / flL);
				const auto vMove = MeleeWorldToCommand(pCmd->viewangles.y, vTo.x * 450.f, vTo.y * 450.f);
				SetCommandMovementOnly(pCmd, { vMove[0], vMove[1] });
			}
			else
				SetCommandMovementOnly(pCmd, { 0.f, 0.f });
		}

		// Random jump every 1-5 s for airborne variety (never mid-warp/DT).
		if (!bDT && flNow >= g_flLadderNextJump)
		{
			pCmd->buttons |= IN_JUMP;
			g_flLadderNextJump = flNow + 1.f + LadderRand01() * 4.f;
		}
	}

	// Force the config the phase needs, regardless of the loaded config.
	void TrickstabTestApplyVars()
	{
		if (g_iTestPhase >= 3)
		{
			// Ladder common: demoman melee, insta-kill crits so every landed
			// crit is a kill and bots respawn; silent autoshoot aimbot.
			Vars::Aimbot::Melee::AutoTrickstab.Value = false;
			Vars::Aimbot::Melee::TrickstabAssist.Value = false;
			Vars::Aimbot::Melee::ChargeBot.Value = false;
			Vars::CritHack::ForceCrits.Value = true;
			Vars::CritHack::AlwaysMeleeCrit.Value = true;
			Vars::CritHack::MeleeRefillEnabled.Value = true;
			Vars::CritHack::MeleeRefillTarget.Value = 4;
			Vars::Doubletap::PassiveRecharge.Value = 67;
			Vars::Doubletap::RechargeLimit.Value = 22;
			Vars::Aimbot::General::AutoShoot.Value = true;
			Vars::Aimbot::General::AimType.Value = Vars::Aimbot::General::AimTypeEnum::Silent;
			Vars::Aimbot::Melee::SwingPrediction.Value = true; // forecast packets + exact plant (user: plain uses swing prediction, more reliable)
			Vars::Aimbot::Melee::ReverseCausality.Value = false;
			Vars::Fakelag::FakeLagBuffer.Value = false;
			Vars::Aimbot::Melee::AutoWarp.Value = false;
			Vars::Aimbot::Melee::ChargeReach.Value = false;
			Vars::Doubletap::Doubletap.Value = false;
			Vars::Doubletap::Warp.Value = false;
			Vars::Doubletap::AntiWarp.Value = false;
			switch (g_iTestPhase)
			{
			case 4: // DT: doubletap + antiwarp instant hit, swing pred covers the deficit
				Vars::Aimbot::Melee::SwingPrediction.Value = true;
				Vars::Doubletap::Doubletap.Value = true;
				Vars::Doubletap::AntiWarp.Value = true;
				break;
			case 5: // swing prediction only
				Vars::Aimbot::Melee::SwingPrediction.Value = true;
				break;
			case 6: // swing prediction + RC, no DT
				Vars::Aimbot::Melee::SwingPrediction.Value = true;
				Vars::Aimbot::Melee::ReverseCausality.Value = true;
				Vars::Fakelag::FakeLagBuffer.Value = true;
				break;
			case 7: // RC + DT fallback when a stamp cannot rewind legally
				Vars::Aimbot::Melee::SwingPrediction.Value = true;
				Vars::Aimbot::Melee::ReverseCausality.Value = true;
				Vars::Fakelag::FakeLagBuffer.Value = true;
				Vars::Doubletap::Doubletap.Value = true;
				Vars::Doubletap::AntiWarp.Value = true;
				break;
			case 8: // + AutoWarp (ChargeReach forced off by default)
				Vars::Aimbot::Melee::SwingPrediction.Value = true;
				Vars::Aimbot::Melee::ReverseCausality.Value = true;
				Vars::Fakelag::FakeLagBuffer.Value = true;
				Vars::Doubletap::Doubletap.Value = true;
				Vars::Doubletap::Warp.Value = true;
				Vars::Aimbot::Melee::AutoWarp.Value = true;
				break;
			case 9: // + ChargeReach, Early/Late alternated per kill
				Vars::Aimbot::Melee::SwingPrediction.Value = true;
				Vars::Aimbot::Melee::ReverseCausality.Value = true;
				Vars::Fakelag::FakeLagBuffer.Value = true;
				Vars::Doubletap::Doubletap.Value = true;
				Vars::Doubletap::Warp.Value = true;
				Vars::Aimbot::Melee::AutoWarp.Value = true;
				Vars::Aimbot::Melee::ChargeReach.Value = true;
				Vars::Aimbot::Melee::ChargeTiming.Value = (g_iLadderKills % 2 == 0)
					? Vars::Aimbot::Melee::ChargeTimingEnum::Early
					: Vars::Aimbot::Melee::ChargeTimingEnum::Late;
				break;
			case 10: // charge at an angle: same tiers as 9, rig holds still off-lane
				Vars::Aimbot::Melee::SwingPrediction.Value = true;
				Vars::Aimbot::Melee::ReverseCausality.Value = true;
				Vars::Fakelag::FakeLagBuffer.Value = true;
				Vars::Doubletap::Doubletap.Value = true;
				Vars::Doubletap::Warp.Value = true;
				Vars::Aimbot::Melee::AutoWarp.Value = true;
				Vars::Aimbot::Melee::ChargeReach.Value = true;
				Vars::Aimbot::Melee::ChargeTiming.Value = (g_iLadderKills % 2 == 0)
					? Vars::Aimbot::Melee::ChargeTimingEnum::Early
					: Vars::Aimbot::Melee::ChargeTimingEnum::Late;
				break;
			default: // 3 plain: nothing enabled but the aimbot itself
				break;
			}
			return;
		}
		if (g_iTestPhase == 0)
		{
			Vars::Aimbot::Melee::AutoTrickstab.Value = true;
			Vars::Aimbot::Melee::TrickstabAssist.Value = true;
			Vars::Aimbot::Melee::AutoWarp.Value = false;
			return;
		}
		// Non-knife melee as demoman (keeps its charge-shield loadout; never unequip).
		Vars::Aimbot::Melee::AutoTrickstab.Value = false;
		Vars::Aimbot::Melee::TrickstabAssist.Value = false;
		// Insta-kill crits so targets die on hit and bots respawn (diverse targets).
		Vars::CritHack::ForceCrits.Value = true;
		Vars::CritHack::AlwaysMeleeCrit.Value = true;
		Vars::CritHack::MeleeRefillEnabled.Value = true;
		Vars::CritHack::MeleeRefillTarget.Value = 4;
		// Recharge bank.
		Vars::Doubletap::PassiveRecharge.Value = 67;
		Vars::Doubletap::RechargeLimit.Value = 22;
		if (g_iTestPhase == 1)
		{
			// AutoWarp. Cycle plain / charge-early / charge-late per attempt; "plain"
			// just disables ChargeReach so the warp is a normal melee warp.
			Vars::Aimbot::Melee::AutoWarp.Value = true;
			Vars::Aimbot::Melee::ChargeReach.Value = g_iTestMode != 0;
			Vars::Aimbot::Melee::ChargeTiming.Value = (g_iTestMode == 1)
				? Vars::Aimbot::Melee::ChargeTimingEnum::Early
				: Vars::Aimbot::Melee::ChargeTimingEnum::Late;
			Vars::Doubletap::Warp.Value = true;
			Vars::Doubletap::Doubletap.Value = true;	// DT always on; cooperates (guarded off mid-warp)
			Vars::Doubletap::AntiWarp.Value = false;
			return;
		}
		// Phase 2: melee doubletap + antiwarp. Hug the target, don't shift, warp away
		// the smack delay for an instant hit. Swing prediction covers only the deficit
		// (smack delay - charged ticks); the rest is warped by the doubletap.
		Vars::Aimbot::Melee::AutoWarp.Value = false;
		Vars::Aimbot::Melee::ChargeReach.Value = false;
		Vars::Aimbot::Melee::SwingPrediction.Value = true;
		Vars::Aimbot::General::AutoShoot.Value = true;
		Vars::Aimbot::General::AimType.Value = Vars::Aimbot::General::AimTypeEnum::Silent;
		Vars::Doubletap::Doubletap.Value = true;
		Vars::Doubletap::AntiWarp.Value = true;
		Vars::Doubletap::Warp.Value = false;
	}

	// Ensure the right class + melee weapon. joinclass uses the EXISTING loadout
	// (demoman keeps its charge shield); slot3 selects melee. Local player only -
	// bots are never touched. Returns true once ready to run attempts.
	bool TrickstabTestSetupPhase(CTFPlayer* pLocal)
	{
		const int iWantClass = (g_iTestPhase == 0) ? TF_CLASS_SPY : TF_CLASS_DEMOMAN;
		auto pWep = H::Entities.GetWeapon();
		const bool bMeleeOk = pWep && SDK::GetWeaponType(pWep) == EWeaponType::MELEE
			&& (g_iTestPhase == 0 ? pWep->GetWeaponID() == TF_WEAPON_KNIFE
				: pWep->GetWeaponID() != TF_WEAPON_KNIFE);
		if (pLocal->IsAlive() && pLocal->m_iClass() == iWantClass)
		{
			if (bMeleeOk)
			{
				// One-time setup audit per phase (user): record the melee actually
				// equipped + shield state so a result line is reproducible on any
				// machine. Canonical test weapon is the stock Bottle (itemdef 1/191):
				// no move-speed modifier, stock 0.8s swing - closing speed and smack
				// timing identical for everyone. A Frying Pan (310) swings faster
				// (0.4s; smack tick unchanged, cooldown differs); Skullcutter (172)
				// slows the holder, Eyelander (132) speeds them - both skew engagement
				// closing speeds. We NEVER force-equip via itemtest: it reloads item
				// schemas and wrecks spawn setup. Charge phases (warp/charge/angle)
				// additionally require a shield; without one ChargeReach can never
				// arm, so warn loudly instead of letting the phase whiff mysteriously.
				// Force canonical test melee (user): stock Bottle via the engine's
				// own loadout equip (EquipItemInLoadout) + immediate active-weapon
				// view assign, then one joinclass respawn so the weapon spawns as
				// Bottle. No itemtest (breaks spawns). Audit below verifies:
				// meleeDef==1 and speed==280 (Skullcutter reads 238).
				{
					// Force state machine. A same-class joinclass is a NO-OP on a live
					// player (tf_player.cpp:6667 "joining the same class? return"), so the
					// loadout change can only take effect through a real respawn - kill
					// to force it. Bounded (3 tries, 5s each): if the equip cannot land
					// (e.g. no Bottle item in the local inventory) the rig must still run
					// and the audit records the melee actually used, instead of stalling
					// SetupPhase forever.
					static int s_iForceState = 0;   // 0 need force, 1 waiting respawn, 2 gave up
					static int s_iForceTries = 0;
					static float s_flForceDeadline = 0.f;
					const int iDefNow = pWep ? pWep->m_iItemDefinitionIndex() : -1;
					const bool bBottleNow = (iDefNow == Demoman_t_Bottle || iDefNow == Demoman_t_BottleR);
					if (g_iTestPhase != 0 && !bBottleNow && s_iForceState != 2)
					{
						if (s_iForceState == 1 && I::GlobalVars->curtime < s_flForceDeadline)
							return false; // respawn in flight - wait
						if (s_iForceState == 1)
						{
							// Deadline passed without a Bottle: try again, then give up.
							s_iForceState = 0;
						}
						// One attempt only. The spawn loadout is Steam-backend driven
						// (CTFPlayer::UpdateInventory -> SteamRequestInventory; GetLoadoutItem
						// reads the server-side per-player inventory), so killing/respawning
						// cannot change it and repeated kills only disrupt the ladder.
						if (++s_iForceTries <= 1)
						{
							int iUUIDs = -1;
							bool bEquipped = false;
							bool bCleared = false;
							if (auto pMgr = I::TFInventoryManager())
							{
								if (auto pInv = pMgr->GetLocalInventory())
								{
									const auto vUUIDs = pInv->GetItemsOfItemDef(Demoman_t_Bottle);
									iUUIDs = int(vUUIDs.size());
									if (!vUUIDs.empty())
										bEquipped = pMgr->EquipItemInLoadout(TF_CLASS_DEMOMAN, 2, vUUIDs[0]);
								}
								if (!bEquipped)
								{
									// Stock weapons are not inventory items (measured uuids=0),
									// so there is nothing to equip. Clearing the loadout slot
									// (INVALID_ITEM_ID = (itemid_t)-1, tf_item_inventory.cpp:254
									// "just clearing the loadout slot") falls back to the class's
									// STOCK melee on spawn - the Demoman Bottle, which is exactly
									// the canonical test weapon.
									bCleared = pMgr->EquipItemInLoadout(TF_CLASS_DEMOMAN, 2, uint64_t(-1));
									bEquipped = bCleared;
								}
							}
							g_CombatTelemetry.LogEvent("BOTTLE_FORCE", std::format(
								"{{\"try\":{},\"meleeDef\":{},\"uuids\":{},\"equipped\":{},\"cleared\":{}}}",
								s_iForceTries, iDefNow, iUUIDs, bEquipped ? 1 : 0, bCleared ? 1 : 0));
							{
								std::ofstream tForceFile("C:/gitProjects/amalgam-unibox/output/trickstab_unit_test.txt", std::ios_base::app);
								if (tForceFile)
									tForceFile << std::format("BOTTLE_FORCE try={} meleeDef={} uuids={} equipped={} cleared={}\n",
										s_iForceTries, iDefNow, iUUIDs, bEquipped ? 1 : 0, bCleared ? 1 : 0);
							}
							s_flForceDeadline = I::GlobalVars->curtime + 5.f;
							s_iForceState = 1;
							TrickstabTestCommand("kill", pLocal);
							return false;
						}
						// Expected on an account with no Bottle item: the client inventory has
						// no stock melee to equip and the backend loadout still says otherwise.
						s_iForceState = 2;
						SDK::Output("trickstab_test", std::format("Stock Bottle not forceable from code (melee itemdef {} active): spawn loadout is Steam-backend driven. Select the stock Bottle once in the Demoman melee slot - the audit then reads meleeDef=1 speed=280 on every run.", iDefNow).c_str(), SUCCESS_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST | OUTPUT_MENU | OUTPUT_DEBUG, ICON_MD_INFO);
					}
				}
				static int s_iAuditedPhase = -1;
				if (g_iTestPhase != 0 && s_iAuditedPhase != g_iTestPhase)
				{
					s_iAuditedPhase = g_iTestPhase;
					const int iDef = pWep ? pWep->m_iItemDefinitionIndex() : -1;
					const bool bBottle = (iDef == Demoman_t_Bottle || iDef == Demoman_t_BottleR);
					const bool bShield = pLocal->m_bShieldEquipped();
					int iShieldDef = -1;
					bool bShieldCancels = true; // no shield found: server rule applies (cancel on swing)
					{
						auto& vWearables = pLocal->m_hMyWearables();
						for (int i = 0; i < vWearables.Count(); ++i)
						{
							auto pW = vWearables[i].Get();
							if (pW && pW->GetClassID() == ETFClassID::CTFWearableDemoShield)
								iShieldDef = pW->m_iItemDefinitionIndex(),
								bShieldCancels = SDK::AttribHookValue(0.f, "attack_not_cancel_charge", pW) <= 0.f;
						}
					}
					const bool bChargePhase = (g_iTestPhase == 1 || g_iTestPhase == 8 || g_iTestPhase == 9 || g_iTestPhase == 10);
					// Unconditional: capture is not armed at setup time, so the
					// gated version never landed. The test-txt append is the
					// always-on record sitting next to every result line.
					g_CombatTelemetry.LogEvent("SETUP_AUDIT", std::format(
						"{{\"phase\":{},\"meleeDef\":{},\"bottle\":{},\"shield\":{},\"shieldDef\":{},\"shieldCancels\":{},\"chargePhase\":{}}}",
						g_iTestPhase, iDef, bBottle ? 1 : 0, bShield ? 1 : 0, iShieldDef, bShieldCancels ? 1 : 0, bChargePhase ? 1 : 0));
					{
						std::ofstream tAuditFile("C:/gitProjects/amalgam-unibox/output/trickstab_unit_test.txt", std::ios_base::app);
						if (tAuditFile)
							tAuditFile << std::format("SETUP phase={} meleeDef={} bottle={} shield={} shieldDef={} shieldCancels={} speed={:.0f} chargePhase={}\n", g_iTestPhase, iDef, bBottle ? 1 : 0, bShield ? 1 : 0, iShieldDef, bShieldCancels ? 1 : 0, pLocal->CalculateMaxSpeed(), bChargePhase ? 1 : 0);
					}
					if (!bBottle)
						SDK::Output("trickstab_test", std::format("Setup audit: melee itemdef {} active (stock Bottle {} preferred: no speed modifier, stock swing). Results may not reproduce across loadouts.", iDef, (int)Demoman_t_Bottle).c_str(), SUCCESS_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST | OUTPUT_MENU | OUTPUT_DEBUG, ICON_MD_INFO);
					if (bChargePhase && !bShield)
						SDK::Output("trickstab_test", "Setup audit: NO charge shield equipped - ChargeReach tier can never arm this phase. Equip a shield in the loadout (itemtest is NOT used: it breaks spawns).", SUCCESS_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST | OUTPUT_MENU | OUTPUT_DEBUG, ICON_MD_INFO);
				}
				return true;
			}
			TrickstabTestCommand("slot3", pLocal);
			return false;
		}
		// Fresh server: the player is unassigned, and HandleCommand_JoinClass
		// silently ignores joinclass until a valid team is joined (tf_player.cpp:
		// "can only join a class after you join a valid team"). Join the team
		// OPPOSITE the walking bots so they are enemies - same team means the
		// aimbot's PlayerEnemy group is empty and no warp ever plans. No bots
		// visible yet: wait and retry (they spawn with the map populator).
		if (pLocal->m_iTeamNum() < 2)
		{
			int iBotTeam = 0;
			for (int i = 1; i <= I::EngineClient->GetMaxClients(); i++)
			{
				auto pE = I::ClientEntityList->GetClientEntity(i);
				if (!pE || pE->IsDormant())
					continue;
				auto pBot = pE->As<CTFPlayer>();
				if (!pBot || pBot == pLocal)
					continue;
				if (pBot->m_iTeamNum() >= 2) { iBotTeam = pBot->m_iTeamNum(); break; }
			}
			if (iBotTeam)
				TrickstabTestCommand(iBotTeam == 3 ? "jointeam red" : "jointeam blue", pLocal);
			return false;
		}
		// Class not active yet: request it (desired class latches, respawn follows). Also re-issue
		// when dead even if the desired class already matches - the finish `kill` leaves the player
		// dead with the same desired class, and without a fresh joinclass there is no respawn.
		const float flNow = I::GlobalVars->curtime;
		if ((pLocal->m_iDesiredPlayerClass() != iWantClass || !pLocal->IsAlive()) && flNow >= g_flTestClassAt)
		{
			TrickstabTestCommand(g_iTestPhase == 0 ? "joinclass spy" : "joinclass demoman", pLocal);
			g_flTestClassAt = flNow + 1.f;
		}
		return false;
	}

	void TrickstabTestFinish(CTFPlayer* pLocal)
	{
		g_iTestStage = 3;
		std::ofstream file;
		file.open("C:/gitProjects/amalgam-unibox/output/trickstab_unit_test.txt", std::ios_base::app);
		file << std::format("Trickstab unit test finished: {} {} attempt(s), map {}, {:.0f} s, built " __DATE__ " " __TIME__ "\n",
			g_iTestAttempts, (g_iTestPhase == 0 ? "stab" : (g_iTestPhase == 1 ? "warp" : "dt")), SDK::GetLevelName(), g_flTestStart > 0.f ? I::GlobalVars->curtime - g_flTestStart : 0.f);
		file.close();
		SDK::Output("trickstab_test", std::format("Unit test finished: {} {} attempt(s); unloading.", g_iTestAttempts, (g_iTestPhase == 0 ? "stab" : (g_iTestPhase == 1 ? "warp" : "dt"))).c_str(),
			SUCCESS_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST | OUTPUT_MENU | OUTPUT_DEBUG, ICON_MD_INFO);
		// End of test: kill the player so the next run starts from spawn.
		I::EngineClient->ClientCmd_Unrestricted("kill");
		U::Core.m_bUnload = true;
	}
}

// Createmove (and thus RunUnitTest) never runs at the main menu, so a fresh
// TF2 start could never reach the rig's changelevel. FrameStageNotify fires
// every frame including the menu; this forces the level change from there as
// soon as a unit test is requested. curtime is frozen at the menu, so the
// retry throttle uses the wall clock instead of TrickstabTestCommand's.
void CAutoTrickstab::RunUnitTestMenu()
{
	if (!I::EngineClient || !I::GlobalVars)
		return;
	if (g_iTestStage >= 2)
		return; // already running (or finished) in-game
	if (I::EngineClient->IsInGame() && SDK::GetLevelName().find("tr_walkway_rc2") != std::string::npos)
		return; // Createmove owns it from here
	std::ifstream tModeFile("C:/gitProjects/amalgam-unibox/output/unittest_mode.txt");
	if (!tModeFile)
		return; // no test requested
	// map from the menu must be issued EXACTLY once: re-issuing while the load is
	// still running restarts it mid-parse (MapEntity_ParseAllEntities error,
	// found empty when expecting {). changelevel below is refused instantly in
	// the menu, so its 3 s retry cadence is harmless there - map is not.
	if (!I::EngineClient->IsInGame())
	{
		static bool s_bMapIssued = false;
		if (!s_bMapIssued)
		{
			s_bMapIssued = true;
			g_iTestStage = 1;
			SDK::Output("trickstab_test", "Unit test: loading tr_walkway_rc2 (main menu)", INFO_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST | OUTPUT_MENU | OUTPUT_DEBUG);
			I::EngineClient->ClientCmd_Unrestricted("map tr_walkway_rc2");
		}
		return;
	}
	static auto s_tpNext = std::chrono::steady_clock::now();
	const auto tpNow = std::chrono::steady_clock::now();
	if (tpNow < s_tpNext)
		return;
	s_tpNext = tpNow + std::chrono::seconds(3);
	if (g_iTestStage == 0)
		SDK::Output("trickstab_test", "Unit test: loading tr_walkway_rc2 (main menu)", INFO_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST | OUTPUT_MENU | OUTPUT_DEBUG);
	g_iTestStage = 1;
	// From the menu there is no server running and changelevel is refused
	// ("not running server") forever - map starts the listen server instead.
	// In-game (stale level) changelevel stays the fast path.
	I::EngineClient->ClientCmd_Unrestricted(I::EngineClient->IsInGame()
		? "changelevel tr_walkway_rc2" : "map tr_walkway_rc2");
}

void CAutoTrickstab::RunUnitTest(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	if (!pLocal || !I::EngineClient || !I::GlobalVars || !pCmd)
		return;
	if (g_iTestStage == 3)
	{
		SetCommandMovementOnly(pCmd, { 0.f, 0.f });
		return;
	}

	// The test needs these on regardless of what the loaded config says.
	TrickstabTestApplyVars();

	// Diagnostic: why is the setup not producing attempts? Log the gate state every 2s.
	{
		static float s_flDiagAt = 0.f;
		if (I::GlobalVars->curtime >= s_flDiagAt)
		{
			s_flDiagAt = I::GlobalVars->curtime + 2.f;
			auto pW = H::Entities.GetWeapon();
			const Vec3 vP = pLocal->m_vecOrigin();
			std::ofstream dbg("C:/gitProjects/amalgam-unibox/output/test_setup_diag.txt", std::ios_base::app);
			dbg << std::format("ct={:.1f} inGame={} alive={} class={} desired={} wpn={} melee={} focus={} menu={} con={} pos=[{:.0f},{:.0f},{:.0f}] stage={} ready={} phase={} AW={} DT={} AntiW={} Warp={}\n",
				I::GlobalVars->curtime, I::EngineClient->IsInGame() ? 1 : 0, pLocal->IsAlive() ? 1 : 0,
				pLocal->m_iClass(), pLocal->m_iDesiredPlayerClass(), pW ? pW->GetWeaponID() : -1,
				(pW && SDK::GetWeaponType(pW) == EWeaponType::MELEE) ? 1 : 0,
				SDK::IsGameWindowInFocus() ? 1 : 0,
				I::EngineVGui->IsGameUIVisible() ? 1 : 0, I::EngineClient->Con_IsVisible() ? 1 : 0,
				vP.x, vP.y, vP.z, g_iTestStage, g_bTestPhaseReady ? 1 : 0, g_iTestPhase,
				Vars::Aimbot::Melee::AutoWarp.Value ? 1 : 0, Vars::Doubletap::Doubletap.Value ? 1 : 0,
				Vars::Doubletap::AntiWarp.Value ? 1 : 0, Vars::Doubletap::Warp.Value ? 1 : 0);
		}
	}

	if (!I::EngineClient->IsInGame() || SDK::GetLevelName().find("tr_walkway_rc2") == std::string::npos)
	{
		if (g_iTestStage == 0)
			SDK::Output("trickstab_test", "Unit test: loading tr_walkway_rc2", INFO_COLOR, OUTPUT_CONSOLE | OUTPUT_TOAST | OUTPUT_MENU | OUTPUT_DEBUG);
		g_iTestStage = 1;
		TrickstabTestCommand("changelevel tr_walkway_rc2", pLocal);
		return;
	}

	if (g_iTestStage != 2)
	{
		g_iTestStage = 2;
		g_flTestStart = I::GlobalVars->curtime;
		g_flTestPhaseStart = I::GlobalVars->curtime;
		// One feature per load: output\unittest_mode.txt selects "stab" (default),
		// "warp" (AutoWarp) or "dt" (melee doubletap + antiwarp), tested in isolation.
		std::ifstream tModeFile("C:/gitProjects/amalgam-unibox/output/unittest_mode.txt");
		if (tModeFile)
		{
			std::string sMode;
			tModeFile >> sMode;
			if (sMode == "warp")
				g_iTestPhase = 1;
			else if (sMode == "dt")
				g_iTestPhase = 2;
			else if (sMode == "ladd-plain")
				g_iTestPhase = 3;
			else if (sMode == "ladd-dt")
				g_iTestPhase = 4;
			else if (sMode == "ladd-swing")
				g_iTestPhase = 5;
			else if (sMode == "ladd-rc")
				g_iTestPhase = 6;
			else if (sMode == "ladd-rcdt")
				g_iTestPhase = 7;
			else if (sMode == "ladd-warp")
				g_iTestPhase = 8;
			else if (sMode == "ladd-charge")
				g_iTestPhase = 9;
			else if (sMode == "ladd-charge-angle")
				g_iTestPhase = 10;
		}
	}

	// Recovery: if stuck dead / without a class for too long (map or player state corrupted by a
	// charge carrying us out of bounds), force a fresh map load. Cooldown avoids a reload loop.
	{
		static float s_flNoClassSince = 0.f;
		static float s_flLastRecover = -100.f;
		const float flNowR = I::GlobalVars->curtime;
		if (!pLocal->IsAlive() || pLocal->m_iClass() == 0)
		{
			if (s_flNoClassSince == 0.f) s_flNoClassSince = flNowR;
			if (flNowR - s_flNoClassSince > 12.f && flNowR - s_flLastRecover > 25.f)
			{
				s_flLastRecover = flNowR;
				s_flNoClassSince = 0.f;
				TrickstabTestCommand("changelevel tr_walkway_rc2", pLocal);
				return;
			}
		}
		else s_flNoClassSince = 0.f;
	}

	// Ensure the right class + melee weapon (joinclass uses the existing loadout;
	// the demoman keeps its charge shield - we never unequip it).
	if (!TrickstabTestSetupPhase(pLocal))
		return;
	if (!pLocal->IsAlive())
		return;

	if (!g_bTestPhaseReady)
	{
		g_bTestPhaseReady = true;
		// Fresh phase owns fresh state: a warp commit interrupted by map
		// change/menu drop would otherwise stay latched and LadderTick's
		// warp return would starve teleports/engagements all phase.
		F::AimbotMelee.ResetWarp();
		g_flTestReturnAt = I::GlobalVars->curtime + 0.5f; // one teleport when the phase starts
		g_iTestReturnTries = 0;
		g_flTestIdleSince = I::GlobalVars->curtime;
	}

	if (g_iTestPhase >= 3)
	{
		TrickstabTestLadderTick(pLocal, pCmd);
		return;
	}

	const float flNow = I::GlobalVars->curtime;
	const int iLimit = (g_iTestPhase == 0) ? TRICKSTAB_TEST_ATTEMPTS
		: (g_iTestPhase == 1) ? AUTOWARP_TEST_ATTEMPTS : DT_TEST_ATTEMPTS;

	// Safety: never hang the run - finish after a generous timeout.
	if (flNow - g_flTestPhaseStart > 150.f)
	{
		TrickstabTestFinish(pLocal);
		return;
	}

	const bool bCommitting = (g_iTestPhase == 0) ? IsCommitting()
		: (g_iTestPhase == 1) ? F::AimbotMelee.IsWarpActive() : F::Ticks.m_bDoubletap;
	if (bCommitting)
	{
		if (!g_bTestWasCommitting)
		{
			++g_iTestAttempts;
			const char* sMode = g_iTestPhase == 0
				? (g_iTestMode == 0 ? "spot" : "walk")
				: g_iTestPhase == 1
					? (g_iTestMode == 0 ? "plain" : (g_iTestMode == 1 ? "charge-early" : "charge-late"))
					: "dt-antiwarp";
			const char* sPhase = g_iTestPhase == 0 ? "stab" : (g_iTestPhase == 1 ? "warp" : "dt");
			SDK::Output("trickstab_test", std::format("Unit test: {} attempt {} of {} ({})", sPhase, g_iTestAttempts, iLimit, sMode).c_str(),
				INFO_COLOR, OUTPUT_CONSOLE | OUTPUT_MENU | OUTPUT_DEBUG);
			{
				std::ofstream dbg("C:/gitProjects/amalgam-unibox/output/test_attempts.txt", std::ios_base::app);
				dbg << std::format("phase={} mode={} attempt={} chargeReach={} timing={}\n",
					g_iTestPhase, g_iTestMode, g_iTestAttempts,
					Vars::Aimbot::Melee::ChargeReach.Value ? 1 : 0, int(Vars::Aimbot::Melee::ChargeTiming.Value));
			}
		}
		g_bTestWasCommitting = true;
		return; // never touch movement or position during a commit
	}
	if (g_bTestWasCommitting)
	{
		// The commit just ended (hit or miss). Phase 0 alternates spot/walk;
		// phase 1 cycles plain/charge-early/charge-late. Only the one fixed spot
		// is ever teleported to.
		g_bTestWasCommitting = false;
		g_iTestReturnTries = 0;
		g_flTestIdleSince = flNow;
		if (g_iTestPhase == 0)
		{
			g_iTestMode = 1 - g_iTestMode;
			if (g_iTestMode == 0)
				g_flTestReturnAt = flNow + 0.5f;
		}
		else if (g_iTestPhase == 1)
		{
			g_iTestMode = (g_iTestMode + 1) % 3;
			g_flTestReturnAt = flNow + 0.5f;
		}
		// Phase 2 (dt) keeps walking at bots; no teleport, no mode cycle.
		if (g_iTestAttempts >= iLimit)
		{
			TrickstabTestFinish(pLocal);
			return;
		}
	}

	if ((g_iTestPhase == 0 && g_iTestMode == 1) || g_iTestPhase == 2)
	{
		// dt starts from spawn after the class respawn; the bots are dormant from there. Teleport to
		// the middle spot first so the walk-at-bot input has live targets, then walk.
		if (g_iTestPhase == 2 && g_flTestReturnAt > 0.f && flNow >= g_flTestReturnAt)
		{
			if (TrickstabTestAtSpot(pLocal) || g_iTestReturnTries >= 3)
				g_flTestReturnAt = 0.f;
			else if (TrickstabTestTeleport(pLocal))
				++g_iTestReturnTries;
		}
		if (g_iTestPhase == 2)
			TrickstabTestHug(pLocal, pCmd);
		else if (F::AutoTrickstab.GetAssistTarget() < 0 && !F::AutoTrickstab.IsCommitting()
			&& !F::AutoTrickstab.m_bBestHittable && F::AutoTrickstab.GetBonusLeft() <= 0)
			TrickstabTestWalk(pLocal, pCmd);
		// Homing is disabled UNCONDITIONALLY while a warp owns the sequence:
		// viable sim path (even pre-claim), commit, or post-commit hold. The
		// rig's walk would chase the bot and fight the orbit. Assist locked on
		// (no viable warp yet) also owns movement - leave it to the assist.
		return;
	}
	// NO per-tick teleport. The spot is the exact ON-GROUND location given; it is
	// never moved. The player is left standing there between attempts, and a return
	// is armed only when the phase starts or a commit ends (kill / whiff confirmed).
	// Fire it once, with a few retries only because setpos is silently refused while
	// dead/respawning, then leave the player be. The old "re-arm every tick until at
	// the spot" loop snap-teleported constantly: any moment the player was off the
	// spot (mid-air from a warp/charge) it re-fired instead of letting them land.
	if (g_flTestReturnAt > 0.f && flNow >= g_flTestReturnAt)
	{
		if (TrickstabTestAtSpot(pLocal) || g_iTestReturnTries >= 3)
			g_flTestReturnAt = 0.f;
		else if (TrickstabTestTeleport(pLocal))
			++g_iTestReturnTries;
	}
	// Slow safety net (once, not per tick): if no commit has run for a long time and
	// a charge carried us far from the spot, reposition a single time so the next
	// attempt has live targets. At the spot this never fires.
	else if (g_flTestReturnAt <= 0.f && flNow - g_flTestIdleSince > 6.f)
	{
		const Vec3 vSpot = { TRICKSTAB_TEST_POS[0], TRICKSTAB_TEST_POS[1], TRICKSTAB_TEST_POS[2] };
		if ((pLocal->m_vecOrigin() - vSpot).Length2D() > 64.f)
		{
			g_flTestReturnAt = flNow;
			g_iTestReturnTries = 0;
		}
		g_flTestIdleSince = flNow;
	}
}
#endif
