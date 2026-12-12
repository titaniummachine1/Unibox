#pragma once
#include "../../../SDK/SDK.h"

class CAutoTrickstab
{
private:
	struct DirResult_t
	{
		Vec3 vDir = {};
		Vec3 vEnd = {};
		std::vector<Vec3> vPath = {};
		bool bValid = false;
		bool bHitWall = false;
		bool bHittable = false;
		float flScore = -1.f;
		int iHitTick = -1;
		int iHitCount = 0;
		std::vector<char> vHits = {};
		Vec3 vHitPos = {};
		Vec3 vHitEye = {};
		Vec3 vHitFoe = {};
	};

	bool SimDir(CTFPlayer* pLocal, float flYawDeg, int iTicks, const Vec3& vLeadPos, const Vec3& vOMin, const Vec3& vOMax, const Vec3& vTMin, const Vec3& vTMax, DirResult_t& tOut);
	bool ResolveNeutral(CTFPlayer* pLocal, int iTicks, Vec3& vOut);
	float Wishdir(const Vec3& vResolved, const Vec3& vMyPos, const Vec3& vLeadPos, const Vec3& vCorner);
	bool StabAt(const Vec3& vSimEye, const Vec3& vFoePos, float flFoeYaw, float flFoeDeltaYaw, float flRange, const Vec3& vSwingMins, const Vec3& vSwingMaxs, CTFPlayer* pLocal, CTFPlayer* pTarget, Vec3* pvAimOut = nullptr);
	float ScorePath(CTFPlayer* pLocal, CTFPlayer* pTarget, const std::vector<Vec3>& vPath, const std::vector<Vec3>& vFoePath, const Vec3& vLeadPos, const Vec3& vLeadEye, float flFoeYaw, float flFoeDeltaYaw, float flRange, const Vec3& vSwingMins, const Vec3& vSwingMaxs, Vec3& vHitPosOut, Vec3& vHitEyeOut, Vec3& vHitFoeOut, int& iHitTickOut, int& iHitCountOut, std::vector<char>& vHitsOut, const std::vector<float>* pvFoeYawPath = nullptr, float* pflHitYawOut = nullptr);
	void PlantMoves(CTFPlayer* pLocal, CUserCmd* pCmd, const Vec3& vWishDir);
	void PlantStrafeOnly(CTFPlayer* pLocal, CUserCmd* pCmd, const Vec3& vWishDir);

public:
	void Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd);
#ifdef TRICKSTAB_UNIT_TEST
	// In-game self test (tr_walkway_rc2): stands at a fixed spot, lets the
	// trickstab run on the walking bots, returns to the spot after every
	// commit and unloads the DLL once enough attempts were made.
	void RunUnitTest(CTFPlayer* pLocal, CUserCmd* pCmd);
	// Main-menu entry point: Createmove never runs at the main menu, so the
	// rig could not load its map from a fresh start. Called from
	// FrameStageNotify (fires every frame, menu included); forces the level
	// change once a unit test is requested via output\unittest_mode.txt.
	void RunUnitTestMenu();
#endif
	void FinalizePlannedMovement(CUserCmd* pCmd);
	bool IsCommitting() const { return m_bCommitting; }
	// Straight warp-to-hit: claimed the direct walk (already behind, no
	// orbit). Same latch, same replay, same attack timing - only the path
	// generator differs.
	bool IsWarpDirect() const { return m_bWarpDirect; }
	bool IsOldCommit() const { return m_bCommitOld; }
	// True while committing and the live target has turned to face us past
	// the abort limit. Same computation the in-flight abort uses, exposed so
	// the attack press path can suppress the swing on the abort tick itself
	// instead of firing into a faced target after the commit is dead.
	bool IsFacingAbort() const;
	int GetCommitLeft() const { return m_iCommitLeft; }
	int GetCommitTarget() const { return m_bCommitting ? m_iCommitTarget : -1; }
	int GetClaimTick() const { return m_iClaimTick; }
	int GetClaimCmdTick() const { return m_iClaimCmdTick; }
	// The player the assist is currently steering toward (or -1). Lets walking
	// avoidance slide around just this target instead of every enemy / the world.
	int GetAssistTarget() const { return m_iAssistTarget; }
	int GetBonusLeft() const { return m_iBonusLeft; }
	// One commit spends exactly one swing. Our own press is never predicted
	// (EnginePrediction::Simulate runs ProcessMovement only, no ItemPostFrame),
	// so m_flNextPrimaryAttack never advances locally and the autoshoot gate
	// re-opens every tick - that is the repeated impulse. Latched at the press
	// and held through the post-commit hold window, which also stops the
	// redundant swings that fired after the plan had already ended.
	bool ShouldSuppressPress() const { return m_bCommitPressed || (!m_bCommitting && m_iBonusLeft > 0); }
	void NotePressed() { m_bCommitPressed = true; }
	// Pre-move origin as sampled at Createmove:170, before Ticks::Start runs
	// our own prediction on this command. Used to resync the plan index when a
	// warp tick is skipped or double-stepped, so the press lands on the tick we
	// actually reach the verified arrival instead of one tick late.
	void NotePreMoveOrigin(const Vec3& vOrigin)
	{
		m_vPreMoveOrigin = vOrigin;
		m_iPreMoveTick = I::GlobalVars ? I::GlobalVars->tickcount : -1;
	}
	// The aim the claim-time StabAt verified from the arrival eye. Planting
	// this on the swing tick instead of re-aiming live: the verification
	// proved a hit along exactly this direction, while a fresh aim can point
	// at a different part of the box (e.g. feet vs clamp point) that the
	// same hull trace no longer reaches at graze range.
	bool GetCommitAim(Vec3& vOut) const
	{
		if (!m_bCommitting || !m_bHasCommitAim)
			return false;
		vOut = m_vCommitAim;
		return true;
	}

	Vec3 m_vBestDir = {};
	bool m_bHasBest = false;
	bool m_bBestHittable = false;
	int m_iTotalPoints = 0;
	int m_iMinTicks = -1;

private:
	bool m_bCommitting = false;
	bool m_bWarpDirect = false;
	bool m_bCommitOld = false;
	// Side owns the commit (orbit left -1 / center 0 / orbit right +1, straight
	// warp buckets as forward 0). Latched at claim, enforced across aborts.
	int m_iCommitSide = 0;
	int m_iLastAbortTick = -100000;
	int m_iLastAbortTarget = -1;
	int m_iLastAbortSide = 0;
	// Consecutive ticks the replayed position has drifted off-plan.
	int m_iDivergeTicks = 0;
	int m_iCommitTarget = -1;
	int m_iAssistTarget = -1;
	int m_iClaimTick = 0;
	// Command tick_count of the claim command (warp start). The foe only
	// progresses at natural server ticks, so the server resolves the attack
	// against the foe at ~this tick, NOT at the press command's shifted tick.
	int m_iClaimCmdTick = 0;
	Vec3 m_vCommitDir = {};
	Vec3 m_vCommitAim = {};
	bool m_bHasCommitAim = false;
	bool m_bCommitPressed = false;
	Vec3 m_vPreMoveOrigin = {};
	int m_iPreMoveTick = -1;
	int m_iCommitLeft = 0;
	int m_iCommitAge = 0;
	int m_iBonusLeft = 0;
	int m_iPlanCommandSequence = 0;
	Vec3 m_vPlanCommandMove = {};
	Vec3 m_vPlanCommandBefore = {};
	Vec3 m_vPlanCommandAfter = {};
	// Stance and jump latched at claim. The sim planned against exactly this
	// stance, so every commit tick replays it: a mid-commit duck flip changes
	// speed (320 -> 107) and eye height (75 -> 46) and voids the whole plan,
	// and a jump bit that differs between sim and game bhops one and walks the
	// other. Nothing else may own these while the commit runs.
	bool m_bCommitDuck = false;
	bool m_bCommitJump = false;
};

ADD_FEATURE(CAutoTrickstab, AutoTrickstab);
