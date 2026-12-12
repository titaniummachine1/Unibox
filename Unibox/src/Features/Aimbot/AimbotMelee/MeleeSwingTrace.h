#pragma once
#include "../../../SDK/SDK.h"
#include "AutoTrickstab.h"

// The GAME's own melee swing trace (CTFWeaponBaseMelee::DoSwingTrace, vtable 460
// per Rijin's tf2_win64 offsets) run on the local player posed at a simulated
// eye + aim, then restored. This is the exact trace the server's swing uses
// (TraceLine -> +/-18 swing hull -> FindHullIntersection, IgnoreFriendlyCombatItems
// filter), so a hit here is a hit in game - 100% fidelity, no reimplementation.
//
// Mirrors Rijin c_melee_aimbot::get_best_aim_point: backup local origin + eye
// angles, pose, set eye angles to the aim, call swing_trace, require the hit
// entity to be the target AND the trace to land within swing range - 2, restore.
//
// flRange <= 0 skips the distance margin check (trace already spans swing range).
inline bool MeleeGameSwingTrace(CTFWeaponBase* pWeapon, CTFPlayer* pLocal, CBaseEntity* pTarget,
	const Vec3& vEye, const Vec3& vAimAng, float flRange, bool bPoseTick = true, bool bClearChargeCond = false)
{
	if (!pWeapon || !pLocal || !pTarget)
		return false;

	// Per-tick, not interpolated: pose the target to its authoritative network tick
	// position (latest Backtrack record) extrapolated to the CURRENT command tick -
	// the server resolves the attack there, ~interp ahead of the newest snapshot
	// even at 0 ping. Callers that already posed a specific tick record (CanHit /
	// StabAt) pass bPoseTick=false to keep their chosen tick.
	const Vec3 vOldTgtOrg = pTarget->m_vecOrigin();
	const Vec3 vOldTgtAbs = pTarget->GetAbsOrigin();
	if (bPoseTick)
		if (auto pRec = F::Backtrack.GetLatestRecord(pTarget); pRec && !pRec->m_bInvalid)
		{
			const int iCmdTick = G::CurrentUserCmd ? G::CurrentUserCmd->tick_count : pRec->m_nTick;
			// Commit resolves via backtrack: the foe is the record itself (the
			// press rewinds tick_count to it). Outside commits, lead to the cmd tick.
			const int iFoeTick = F::AutoTrickstab.IsCommitting() ? pRec->m_nTick : iCmdTick;
			const float flLead = std::clamp(TICKS_TO_TIME(iFoeTick - pRec->m_nTick), 0.f, 0.25f);
			const Vec3 vPos = pRec->m_vOrigin + pRec->m_vVelocity * flLead;
			pTarget->m_vecOrigin() = vPos;
			pTarget->SetAbsOrigin(vPos);
		}

	// DoSwingTrace reads pPlayer->EyeAngles(), which returns pl.v_angle (NOT the
	// m_angEyeAngles netvar). Set THAT field to the aim before tracing, exactly like
	// Rijin's last_viewangle() = pl + deadflag_offset + 4. Backup/restore it.
	static const int nViewOff = U::NetVars.GetNetVar("CBasePlayer", "deadflag")
		- U::NetVars.GetNetVar("CBasePlayer", "pl") + 4;
	Vec3& vViewAngle = *reinterpret_cast<Vec3*>(reinterpret_cast<uintptr_t>(pLocal->pl()) + nViewOff);

	const Vec3 vOldOrg = pLocal->m_vecOrigin();
	const Vec3 vOldAbs = pLocal->GetAbsOrigin();
	const Vec3 vOldView = vViewAngle;

	const Vec3 vPose = vEye - pLocal->m_vecViewOffset();
	pLocal->m_vecOrigin() = vPose;
	pLocal->SetAbsOrigin(vPose);
	vViewAngle = vAimAng;

	CGameTrace trace = {};
	// Resolution-cond trace (user): the server resolves the swing with the
	// cond state at the SMACK tick. An ordinary press that initiates the
	// swing while charging cancels the charge (PrimaryAttack ->
	// EndClassSpecialSkill) unless attack_not_cancel_charge - DoSwingTrace
	// must run with that post-cancel state or its internal range (128 while
	// charging) validates presses the server traces at base range.
	const int iCondSave = bClearChargeCond ? pLocal->m_nPlayerCond() : 0;
	const int iBitsSave = bClearChargeCond ? pLocal->_condition_bits() : 0;
	if (bClearChargeCond)
	{
		pLocal->m_nPlayerCond() &= ~(1 << TF_COND_SHIELD_CHARGE);
		pLocal->_condition_bits() &= ~(1 << TF_COND_SHIELD_CHARGE);
	}
	bool bHit = U::Memory.CallVirtual<460, bool, CGameTrace&>(pWeapon, trace) && trace.m_pEnt == pTarget;
	if (bClearChargeCond)
	{
		pLocal->m_nPlayerCond() = iCondSave;
		pLocal->_condition_bits() = iBitsSave;
	}
	if (bHit && flRange > 0.f)
		bHit = trace.startpos.DistTo(trace.endpos) < (flRange - 2.f);

	pLocal->m_vecOrigin() = vOldOrg;
	pLocal->SetAbsOrigin(vOldAbs);
	vViewAngle = vOldView;
	pTarget->m_vecOrigin() = vOldTgtOrg;
	pTarget->SetAbsOrigin(vOldTgtAbs);
	return bHit;
}

// Diagnostic-only: run the game's DoSwingTrace from a given eye + aim and expose the
// raw trace (hit entity, fraction, endpos) WITHOUT posing the target. Used at the warp
// smack tick to record what the swing actually hits (target / world / nothing), so a
// whiff can be blamed on angle, vertical separation or geometry rather than guessed
// from the predicted impact. Restores the local player exactly like the helper above.
inline bool MeleeGameSwingTraceRaw(CTFWeaponBase* pWeapon, CTFPlayer* pLocal,
	const Vec3& vEye, const Vec3& vAimAng, CGameTrace& traceOut, bool bClearChargeCond = false)
{
	traceOut = {};
	if (!pWeapon || !pLocal)
		return false;
	static const int nViewOff = U::NetVars.GetNetVar("CBasePlayer", "deadflag")
		- U::NetVars.GetNetVar("CBasePlayer", "pl") + 4;
	Vec3& vViewAngle = *reinterpret_cast<Vec3*>(reinterpret_cast<uintptr_t>(pLocal->pl()) + nViewOff);
	const Vec3 vOldOrg = pLocal->m_vecOrigin();
	const Vec3 vOldAbs = pLocal->GetAbsOrigin();
	const Vec3 vOldView = vViewAngle;
	const Vec3 vPose = vEye - pLocal->m_vecViewOffset();
	pLocal->m_vecOrigin() = vPose;
	pLocal->SetAbsOrigin(vPose);
	vViewAngle = vAimAng;
	const int iCondSave = bClearChargeCond ? pLocal->m_nPlayerCond() : 0;
	const int iBitsSave = bClearChargeCond ? pLocal->_condition_bits() : 0;
	if (bClearChargeCond)
	{
		pLocal->m_nPlayerCond() &= ~(1 << TF_COND_SHIELD_CHARGE);
		pLocal->_condition_bits() &= ~(1 << TF_COND_SHIELD_CHARGE);
	}
	const bool bHit = U::Memory.CallVirtual<460, bool, CGameTrace&>(pWeapon, traceOut);
	if (bClearChargeCond)
	{
		pLocal->m_nPlayerCond() = iCondSave;
		pLocal->_condition_bits() = iBitsSave;
	}
	pLocal->m_vecOrigin() = vOldOrg;
	pLocal->SetAbsOrigin(vOldAbs);
	vViewAngle = vOldView;
	return bHit;
}