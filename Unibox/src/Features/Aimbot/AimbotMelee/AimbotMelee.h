#pragma once
#include "../../../SDK/SDK.h"

#include "../AimbotGlobal/AimbotGlobal.h"

// Server-truth local state at the last acknowledged command, captured in
// CPrediction_RunSimulation at the first replayed command's entry (entity
// state before prediction replay steps it forward). Forecast init seeds
// from here and engine-replays unacked cmds, so planned movement starts
// from the state the server actually has - prediction-replay state can
// diverge by whole accel steps (ent14 warp: prediction vel (29.8,49.9) vs
// server (13.2,27.6) at the press cmd; 7.1hu eye error, hull-edge whiff).
struct MeleeServerSnapshot_t
{
	bool m_bValid = false;
	int m_iTick = -1;
	int m_iAckSeq = -1;
	Vec3 m_vOrigin = {}, m_vAbsOrigin = {}, m_vVel = {}, m_vAbsVel = {};
	int m_nFlags = 0;
	int m_iGroundEnt = -1, m_iGroundSerial = 0;
	float m_flSurfaceFriction = 1.f;
	int m_nCond = 0, m_nCondBits = 0;
	int m_nTickBase = 0;
	float m_flMaxspeed = 0.f;
	float m_flChargeMeter = 0.f;
	// Live caches the pred-copy map does not restore (see MeleeEngineBegin).
	bool m_bDucked = false, m_bDucking = false;
	float m_flDucktime = 0.f, m_flDuckJumpTime = 0.f, m_flDuckTimer = 0.f;
	int m_iAirDucked = 0;
	Vec3 m_vViewOffset = {};
	// Full prediction-copy state (game's own save/restore transfer).
	byte* m_pData = nullptr;
	size_t m_iSize = 0;
};

MeleeServerSnapshot_t& MeleeGetServerSnapshot();
bool MeleeRestoreServerSnapshot(CTFPlayer* pLocal);

class CAimbotMelee
{
private:
	void UpdateInfo(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd, const std::vector<Target_t>& vTargets);
	bool CanBackstab(CBaseEntity* pTarget, CTFPlayer* pLocal, CTFWeaponBase* pWeapon, Vec3 vEyeAngles, const TickRecord* pRecord = nullptr);
	int CanHit(Target_t& tTarget, CTFPlayer* pLocal, CTFWeaponBase* pWeapon, bool bStampContext = false);
	
	bool Aim(const Vec3& vCurAngle, const Vec3& vToAngle, Vec3& vOut, int iMethod = Vars::Aimbot::General::AimType.Value);
	void Aim(CUserCmd* pCmd, Vec3& vAngles, int iMethod = Vars::Aimbot::General::AimType.Value);

	std::vector<int> GetTimeMods();

	bool FindNearestBuildPoint(CBaseObject* pBuilding, CTFPlayer* pLocal, Vec3& vPoint);
	bool RunSapper(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd);
	bool SolveWarpAim(Target_t& tTarget, CTFPlayer* pLocal, CTFWeaponBase* pWeapon, const Vec3& vEye, float flRangeOverride = -1.f);
	void TryArmChargeReach(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd, int iTargetEnt);
	bool RunAutoWarp(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd, const std::vector<Target_t>& vTargets);
	// Thin verbatim executor for an active warp commit: replays the plan's
	// command packets, plants the charge press and the backtrack rewind.
	// Returns true while the commit owns the tick; false when it ended.
	bool ReplayWarp(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd);

	Vec3 m_vEyePos = {};
	float m_flRange = 0.f;
	bool m_bShouldSwing = false;
	bool m_bSimulatedLocal = false;

	int m_iSwingTicks = 0;
	int m_iSimulatedTicks = 0;
	int m_iDoubletapTicks = 0;
	bool m_bWarpSolving = false;

	bool m_bWarpCommitting = false;
	int m_iWarpEnt = -1;
	int m_iWarpStep = 0;
	int m_iWarpPressAt = 0;
	Vec3 m_vWarpDest = {};
	Vec3 m_vWarpAim = {};
	std::vector<Vec3> m_vWarpPlanMoves = {};
	std::vector<Vec3> m_vWarpPlanPositions = {};
	std::vector<float> m_vWarpPlanYaws = {};
	// Exact command packets produced by the real-engine plan sim, replayed verbatim during the
	// warp so execution == simulation == server (no re-aim / re-projection drift).
	struct WarpPlanCmd_t { Vec3 vAng = {}; float flFwd = 0.f, flSide = 0.f; };
	std::vector<WarpPlanCmd_t> m_vWarpPlanCmds = {};
	bool m_bWarpUsesCharge = false;
	float m_flWarpLaunchYaw = 0.f;
	int m_iWarpChargePressStep = 0;
	int m_iWarpChargeFiredStep = -1;
	bool m_bWarpChargePlanted = false;
	int m_iWarpReaims = 0;       // execution re-aim corrections this commit
	int m_iWarpPressHolds = 0;   // initial presses held by re-verify this commit
	int m_iWarpPlanSequence = 0;
	Vec3 m_vWarpCurrentMove = {};
	float m_flWarpSimTime = 0.f;
	bool m_bWarpBacktrack = false;
	bool m_bWarpSwung = false;
	float m_flWarpSmackTime = -1.f;
	bool m_bWarpSmacked = false;

	enum class ChargeState { Idle, Tracking, Aim };
	ChargeState m_eChargeState = ChargeState::Idle;
	int m_iChargeTicks = 0;
	int m_iChargeTarget = -1;
	bool m_bChargeFired = false;
	Vec3 m_vChargeAim = {};
	float m_flLastSmackTime = -1.f;
	int m_iLastSmackTicks = 0;
	float m_flChargeLockYaw = 0.f;
	bool m_bChargeLockActive = false;

	std::unordered_map<int, std::deque<TickRecord>> m_mRecordMap;
	std::unordered_map<int, std::vector<Vec3>> m_mPaths;

public:
	void Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd);
	// Seed-end forecast start (server-truth replayed state) for contact
	// forecasts: planning captures can carry phantom charge velocity.
	bool GetForecastStart(Vec3& vOrigin, Vec3& vVel, int iMaxAgeSeq, int iSeq) const
	{
		if (m_iForecastSeq < 0 || iSeq - m_iForecastSeq > iMaxAgeSeq)
			return false;
		vOrigin = m_vForecastStartOrigin;
		vVel = m_vForecastStartVel;
		return true;
	}
	// Public pass-through so the file-local warp planner (PlanMeleeWarp) can run
	// the same verified swing solve without being a member.
	bool SolveWarpAimPub(Target_t& tTarget, CTFPlayer* pLocal, CTFWeaponBase* pWeapon, const Vec3& vEye, float flRangeOverride = -1.f)
	{
		return SolveWarpAim(tTarget, pLocal, pWeapon, vEye, flRangeOverride);
	}
	void FinalizePlannedMovement(CUserCmd* pCmd);

	void BacktrackToCrosshair(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd);

	bool m_bFiringSolution = false;
	float m_flPressRange = 0.f;
	bool m_bAimbotSwing = false;
	// Packet-verbatim execution (user): forecast GENERATES the cmd packets
	// it steps with; execution sends those exact fields - no reconstruction.
	struct PressPacket_t { float m_flFwd = 0.f, m_flSide = 0.f, m_flYaw = 0.f, m_flPitch = 0.f; int m_iButtons = 0; };
	std::vector<PressPacket_t> m_vForecastPackets = {};
	std::vector<PressPacket_t> m_vPressPlanPackets = {};
	// Index into m_vPressPlanPackets consumed by FinalizePlannedMovement.
	// Packet 0 IS the press tick (the forecast's first stepped tick is the
	// tick being built), and Finalize runs after the press in the same
	// command, so execution starts at 0 - starting at 1 shifts the whole
	// replay one tick ahead of the simulation.
	int m_iPressReplayIdx = 0;
	int m_iForecastResolveIdx = -1;
	Vec3 m_vForecastWishWorld = {}; // exact continuation wishdir the forecast stepped
	// MELEE_TRUTH: posed foe at ordinary press vs actual record at smack tick.
	int m_iTruthEnt = 0, m_iTruthTick = -1, m_iTruthAge = 0, m_iTruthPred = 0;
	Vec3 m_vTruthPosed = {};
	Vec3 m_vTruthAim = {}; // solved aim captured at press (owns smack cmd)
	Vec3 m_vTruthVel = {}; // foe velocity at capture (for +/-1 tick truth brackets)
	Vec3 m_vForecastOriginPrev = {}, m_vForecastOriginNext = {}; // resolve-1 / resolve+1 forecast origins
	Vec3 m_vForecastStartOrigin = {}, m_vForecastStartVel = {}; // storage state at forecast start (eye divergence audit)
	int m_iForecastSeq = -1; // seq of last forecast run; press must use age-0 packets
	std::vector<Vec3> m_vForecastPath = {}; // per-step forecast origins (logged at press capture)
	// Exact-rewind melee (Rijin): the smack command writes
	// tick_count = recordTick + TIME_TO_TICKS(G::Lerp), so the server's
	// StartLagCompensation targettick == recordTick and it poses the foe
	// exactly at the record that was traced. -1 = no plant.
	int m_iMeleePlantRecordTick = -1;
	int m_iExactK = 3; // adaptive plant offset (guard-age bound, set in CanHit)
	Vec3 m_vExactPose = {}; // foe pose computed in CanHit (validation == truth, one computation)
	// True in CanHit when validation used a real record the smack cmd will
	// plant tick_count to (exact server pose, full swing range).
	bool m_bExactRewind = false;
	float m_flLastValidFrac = -1.f, m_flLastValidDist = -1.f; // validation trace (Raw) for truth compare
	Vec3 m_vTruthForecastEye = {}, m_vTruthPressEye = {};
	Vec3 m_vTruthPressVel = {}; // live velocity at press (eye divergence audit)
	Vec3 m_vTruthSmackEye = {};
	int m_bTruthEyeCaptured = 0;
	int m_iTruthCond = 0;
	// Single truth for DT armability this tick (forecast cancel timing,
	// margin exemption and closure guard all read it; mirrors the
	// press-site arm conditions exactly - never potential alone).
	bool m_bWillArmDT = false;
	// 200ms lagcomp guard foe offset (ticks from press tick_count): -1 = guard
	// does not fire this tick; >=0 = server discards the planted tick and
	// poses the foe at processing time, validate vs foe forecast there.
	int m_iDTGuardFoeOff = -1;
	// DT spend this press is limited to the lagcomp budget (age <= ~13 +
	// correct ticks): deeper bursts trip the 200ms guard and force a
	// 20-tick foe extrapolation (43hu measured error vs 41hu slack).
	int m_iDTPlannedSpend = 0;

	bool IsChargeBusy() const { return m_eChargeState != ChargeState::Idle; }
	bool IsWarpActive() const { return m_bWarpCommitting; }
	void ResetWarp();
	// Set by the RC primer forecast while a predicted contact is inside the
	// hold horizon. Ticks::Recharge pauses bank charging while this is set:
	// recharge choke cycles keep chokedcommands != 0, and PrimeMeleeHold can
	// only open on a clean stream, so charging starved the primer entirely.
	bool HoldWanted() const { return m_bHoldWanted; }
	bool m_bHoldWanted = false;
	int GetWarpStep() const { return m_iWarpStep; }
	int GetWarpEnt() const { return m_iWarpEnt; }
	float GetWarpSimTime() const { return m_flWarpSimTime; }
	int GetChargeStateInt() const { return int(m_eChargeState); }

	// Immediate backtrack plant on this cmd. Ordering is physical: plants
	// run at their pipeline points (decision sites write now; the smack-tick
	// plant for ordinary/warp presses lives in FinalizePlannedMovement at
	// movement precedence - the last tick_count writer). No registered
	// push re-applied later: that latch let stale values overwrite correct
	// plants depending on registration order (out-of-order execution bug).
	void PlantAttackTick(CUserCmd* pCmd, float flSimTime);

private:
};

ADD_FEATURE(CAimbotMelee, AimbotMelee);
