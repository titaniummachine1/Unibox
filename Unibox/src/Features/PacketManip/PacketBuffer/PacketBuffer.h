#pragma once
#include "../../../SDK/SDK.h"
#include "FakePeekRollingState.h"
#include <functional>

struct BufferedCmd_t
{
	int iCommandNumber = 0;
	int iTickCount = 0;
	Vec3 vViewAngles = {};
	float flForwardMove = 0.f;
	float flSideMove = 0.f;
	float flUpMove = 0.f;
	int iButtons = 0;
	bool m_bChoked = false;
};

class CPacketBuffer
{
private:
	using FakePeekWindow_t = FakePeekRollingState<CUserCmd, MAX_NEW_COMMANDS>;
	using FakePeekBatch_t = FakePeekWindow_t::Batch;
	BufferedCmd_t m_tCmds[MULTIPLAYER_BACKUP] = {};
	FakePeekWindow_t m_tRollingWindow = {};
	FakePeekBatch_t m_tRollingBatch = {};
	std::array<CUserCmd, MAX_NEW_COMMANDS> m_aRollingOriginals = {};
	std::array<FakePeekWindow_t::Edit, MAX_NEW_COMMANDS> m_aRollingShifted = {};
	// Live input, rewritten into every retained slot so the window reads as a
	// constant input history rather than a rolling record.
	CUserCmd m_tRollingInput = {};
	// Local snap: simulate the rewritten window from the anchor and pin the local
	// player to its end point, so the camera and the aimbot see the peek instead of
	// the anchor. Cached against the input it was computed from.
	Vec3 m_vSnapEnd = {}, m_vSnapVel = {};
	CUserCmd m_tSnapInput = {};
	bool m_bSnapValid = false;
	void SnapLocalToWindow(CTFPlayer* pLocal);
	void RestoreAnchorPose(CTFPlayer* pLocal);
	std::size_t m_iRollingPatchedCount = 0;
	int m_iRollingDepth = 0;
	bool m_bRollingSendPrepared = false;
	// A retroactive swing lives in the window's OLDEST command, which is the one the
	// aged release sends. Force that release on the injection tick so the server
	// receives the attack now instead of whenever the next send happens.
	bool m_bRollingForceSend = false;
	// A zoom press inside the window is re-placed at the latest tick that still lets
	// the rifle fire: Zoom() sets m_flNextPrimaryAttack += 0.1s (~7 ticks), and
	// charge needs 0.3s (~20), which no window can buy. Earlier slots stay unscoped,
	// so movement runs at the un-scoped speed cap instead of the scoped one.
	bool m_bRollingZoomPending = false;
	// How many trailing commands must be scoped for the shot on the newest one to be
	// accepted. Sniper Rifle/Decap: Zoom() pushes m_flNextPrimaryAttack by 0.1s
	// (~7 ticks). Classic: Zoom() does not touch the primary attack, so 1 tick.
	int m_iRollingScopeLead = 7;
	// Melee swing buffer as a roll: the ring is held only while the 1-D reach test
	// says the gap can be closed inside the sequence, and the ring itself is what
	// makes the attack bit retroactive (ApplyPendingMeleeSwing stamps IN_ATTACK into
	// an already-recorded command). Movement is never frozen or rewritten here, so
	// this is pure history: the client predicts normally, the server sees the same
	// movement, and only the attack flag differs.
	bool m_bSwingRoll = false;
	// The peek's history rewrite (BuildShifted) is the
	// peek's own capability, so it is granted by OWNERSHIP, not by "is it a swing roll?".
	// Every consumer that starts a roll must name itself here; anything that forgets gets
	// no rewrite at all instead of silently inheriting the peek's movement projection -
	// which is exactly how a swing roll ended up rewriting 14 commands of real movement.
	enum class ERollOwner { None, Peek, Swing };
	ERollOwner m_eRollOwner = ERollOwner::None;
	// Set by any successful PatchVerifiedCmd; cleared only by SyncClientToHistory, which
	// re-simulates the client before anything is serialised.
	bool m_bHistoryDirty = false;
	bool m_bRollingCommitPending = false;
	bool m_bRollingDrainPending = false;
	bool m_bSuppressBackupAfterCommit = false;
	bool m_bPeekBudgetExhausted = false;
	// "The peek owns this command's movement". Decided by PrePrediction when a
	// roll starts and by RunPeek when the peek owns the tick; applied once, by
	// FinalizePeekCommand, so position in CreateMove decides the winner.
	bool m_bPeekOwnsMovement = false;
	int m_iPeekMovementTicks = 0;
	int m_iChokedRun = 0;
	int m_iRunStart = 0;
	int m_iPendingSwingCmd = 0;
	// The aim the swing was proven with. The stamped command must carry BOTH the button and
	// this angle: the server resolves the smack on the command that holds IN_ATTACK, so a
	// backdated press with the old camera yaw is a whiff no matter how good the aim was when
	// the swing was requested.
	Vec3 m_vPendingSwingAim = {};
	// tick_count planted on the RESOLVING command (press + ResolveCommands) when the
	// pending swing is applied on the way out of the rolling window.
	int m_iPendingSwingTick = 0;
	// Minimal melee hold state (see PrimeMeleeHold/RunMeleeHold).
	bool m_bMeleeHold = false;
	int m_iMeleeHoldDepth = 0;
	int m_iMeleeHoldStart = 0;
	int m_iMeleeEditSeq = 0;
	Vec3 m_vMeleeEditAim = {};
	Vec3 m_vMeleeEditOld = {};
	int m_iMeleeEditTick = 0;
	// Per-command attack eligibility for the backdated press. Writing IN_ATTACK into
	// cmd[T - R] only arms m_flSmackTime on the server if the player could legally
	// primary-attack on THAT command: same melee weapon, cooldown already elapsed, no
	// smack in flight. Those are properties of a past tick, so they are recorded while
	// the command is retained, never guessed at stamp time.
	static constexpr int MELEE_HOLD_SLOTS = 32;
	struct MeleeHoldSlot_t
	{
		int m_iSequence = 0;
		int m_iWeapon = 0;
		bool m_bCanPrimary = false;
	};
	MeleeHoldSlot_t m_aMeleeHoldSlots[MELEE_HOLD_SLOTS] = {};
	// Proof trail for the buffered melee swing: which command carries the retroactive
	// attack, and the tick it was written, so the damage event can be matched to it.
	int m_iBufferedSwingCmd = 0;
	int m_iBufferedSwingTick = 0;

	bool DropChokedRun(int iRunStart, int iCommandNumber);
	void ApplyPendingMeleeSwing(int iReleaseCommandNumber);
	// Consumer-staged ring edits. The buffer stores commands and releases them; it
	// never decides what an edit means. A feature (cloak press, swing, zoom) stages a
	// mutation against a slot role and the buffer applies it at prepare time, then
	// forgets it. Slot is resolved when the batch is built, because "the oldest
	// retained command" is only known then.
	enum class RingEditSlot : uint8_t { Oldest, Newest, Exact };
	struct RingEdit_t
	{
		RingEditSlot m_eSlot = RingEditSlot::Exact;
		int m_iSequence = 0;
		std::function<void(CUserCmd&)> m_fnEdit = {};
		bool m_bActive = false;
	};
	std::array<RingEdit_t, MAX_NEW_COMMANDS> m_aRingEdits = {};
	void ApplyRingEdits(FakePeekWindow_t::Edit* pEdits, std::size_t iCount);
	void ClearRingEdits();
	bool CanStartRolling(CTFPlayer* pLocal) const;
	void StartRolling(CTFPlayer* pLocal);
	bool MeleeBufferReachable(CTFPlayer* pLocal, CTFWeaponBase* pWeapon) const;
	void StartSwingRoll(CTFPlayer* pLocal, CTFWeaponBase* pWeapon);
	void RunSwingRoll(CTFPlayer* pLocal, CUserCmd* pCmd, bool* pSendPacket);
	void CancelRollingSend();

public:
	// Server-visible vs local pose for the fake-peek test. The server's position is
	// the predicted origin of the LAST RELEASED command (what it has actually
	// applied); the local one is the live predicted player. While the roll is
	// healthy the two must not follow the peek movement - that is the property the
	// unit test asserts, and the reason the peek cannot be seen.
	struct RollingDebug_t
	{
		bool m_bActive = false;
		int m_iPending = 0;
		int m_iDepth = 0;
		int m_iLastReleased = 0;
		bool m_bServerValid = false;
		Vec3 m_vServerOrigin = {};
		Vec3 m_vLocalOrigin = {};
		Vec3 m_vAnchorOrigin = {};
	};
	RollingDebug_t GetRollingDebug(CTFPlayer* pLocal) const;

	bool m_bPeekPlaced = false;
	Vec3 m_vPeekPivot = {};
	Vec3 m_vPeekPivotAng = {};
	bool m_bPeekCommitted = false;
	bool m_bPeekReturning = false;
	bool m_bPeekRun = false;
	int m_iPeekTicks = 0;

	bool PeekWantsChoke(CTFPlayer* pLocal) const;
	bool MeleeWantsChoke(CTFPlayer* pLocal, CTFWeaponBase* pWeapon) const;
	bool CanMeleeBufferSwing(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, int& iSwingOffset);
	void RequestMeleeSwing(int iInjectCommandNumber, const Vec3& vAimAngles, int iTickCount, const Vec3& vOriginalAngles);
	// A consumer stages its mutation against a ring slot role; the buffer applies it
	// when it builds the batch and then forgets it. The buffer itself never decides
	// what an edit means.
	void StageRingEditOldest(std::function<void(CUserCmd&)> fnEdit);
	void StageRingEditNewest(std::function<void(CUserCmd&)> fnEdit);
	// Exact sequence: the reverse-causality stamp has to edit the one command the server
	// never saw, and it must carry the aim that was just proven to connect.
	void StageRingEditExact(int iSequence, std::function<void(CUserCmd&)> fnEdit);
	bool HasPendingMeleeSwing() const { return m_iPendingSwingCmd > 0; }
	// End-to-end proof for the buffered swing: the damage event that follows a
	// retroactively placed attack is matched back to the command that carried it.
	void OnMeleeDamage(int iDamage, int iVictim);
	bool ShouldWarpBack() const { return m_bPeekCommitted && Vars::AutoPeek::FakePeek.Value; }
	int GetChokedRun() const { return m_iChokedRun; }
	bool IsRollingActive() const { return m_tRollingWindow.Active(); }
	// The melee buffer specifically (not a fake peek / cloak roll): while this is armed,
	// the ordinary press must not fire, or it starts the smack 13 ticks before the stamp
	// can be placed and the buffered path can never win the race.
	bool IsMeleeBufferArmed() const { return m_bSwingRoll && m_tRollingWindow.Active(); }
	// Minimal melee hold: retain N unsent commands, accept ONE staged edit, release, and
	// re-simulate the client before the release leaves. It owns nothing else - no pose, no
	// anchor, no zoom, no commit - which is exactly what the fake-peek rolling machine did
	// and why reusing it deadlocked and teleported.
	bool MeleeHoldActive() const { return m_bMeleeHold; }
	// One or two held ticks short of full. A press here would start a fresh 14-tick windup
	// while the window is about to land the hit instantly, so the press must yield to it.
	bool MeleeHoldNearlyFull() const
	{
		return m_bMeleeHold && m_iMeleeHoldDepth > 1 && I::ClientState
			&& I::ClientState->chokedcommands + 1 >= m_iMeleeHoldDepth;
	}
	bool PrimeMeleeHold(int iNeed);
	void RequestMeleeHoldSwing(int iSequence, const Vec3& vAimAngles, int iTickCount, const Vec3& vOriginalAngles);
	void RunMeleeHold(CUserCmd* pCmd, bool* pSendPacket);
	// The backdated slot is legal only if the recorded command was attack-eligible with
	// the same melee weapon. Consumed by CanMeleeBufferSwing before it offers a stamp.
	bool MeleeHoldSlotEligible(int iSequence) const;
	// Give the stream back (a normal press must never wait for the window). Sends on the
	// next ManagePacket because a melee slot never chokes.
	void CancelMeleeHold(const char* szWhy);
	// Warp-bank yield (rolling twin of CancelMeleeHold): drain every retained cmd
	// now so the warp burst gets the full packet budget. The roll restarts next
	// tick in PrePrediction if RC still owns the stream.
	void DrainSwingRoll();
	// History-modification protocol, in the order a consumer must use it:
	//   edit ... edit   -> MarkHistoryDirty (done by PatchVerifiedCmd, never by hand)
	//   SyncClientToHistory()   <- "I am finished editing": the client is re-simulated from
	//                              the patched commands so the local player follows the
	//                              history the server is about to process
	//   release/unchoke         <- the buffer refuses to serialise before the sync ran
	void MarkHistoryDirty() { m_bHistoryDirty = true; }
	void SyncClientToHistory();
	bool HistoryDirty() const { return m_bHistoryDirty; }
	bool RollingShouldSend() const;
	int RollingDepth() const { return m_iRollingDepth; }
	void PrePrediction(CTFPlayer* pLocal, CUserCmd* pCmd);
	void FinalizePeekCommand(CUserCmd* pCmd);
	bool PrepareRollingSend();
	void ConfirmRollingSend();
	bool SuppressBackupForNextMove() const { return m_bSuppressBackupAfterCommit; }
	void ConfirmPostCommitMove() { m_bSuppressBackupAfterCommit = false; }
	void CancelPreparedRollingSend() { CancelRollingSend(); }
	void AbortRollingForWarp();
	int RollingSendCount() const { return m_bRollingSendPrepared ? static_cast<int>(m_tRollingBatch.count) : 0; }
	int RollingPendingCount() const { return static_cast<int>(m_tRollingWindow.Size()); }

	void Snapshot(CUserCmd* pCmd, bool bSendPacket);
	void RunPeek(CTFPlayer* pLocal, CUserCmd* pCmd, bool* pSendPacket);
	void Release(CUserCmd* pCmd, bool bSendPacket);
	const BufferedCmd_t* Get(int iCommandNumber) const;
};

ADD_FEATURE(CPacketBuffer, PacketBuffer);
