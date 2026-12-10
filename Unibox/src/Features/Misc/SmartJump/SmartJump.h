#pragma once
#include "../../../SDK/SDK.h"

// CSmartJump: minecraft-style auto jump (Vars::Misc::Movement::AutoJump).
// Intent wishdir, slide-projection probe loop with our live AABB (1u out,
// fixed probe top, sweep down). Sheer walls are slid along (up to 8),
// steps ignored, then the smallest sufficient jump fires once per obstacle:
// regular, else the scripted ctap sequence, else nothing. Traces only, no
// movement sims: the live player is only ever READ (origin, hull), never
// written; the only writes are jump/duck bits in the cmd.
class CSmartJump
{
private:
	// Ledge grab state machine. The jump is fired on a GROUNDED tick, so
	// "grounded" alone cannot mean "landed": GRAB_ARMED (fire tick, still on
	// the ground) must survive until the player is actually airborne, or the
	// grab disarms itself before it ever runs.
	//   NONE -> ARMED (jump fired) -> AIR (tuck held, mount tested each tick)
	//        -> RELEASED (unduck sent) -> NONE on landing
	enum EGrab : int { GRAB_NONE = 0, GRAB_ARMED, GRAB_AIR, GRAB_RELEASED };
	int m_iGrab = GRAB_NONE;
	// Top of the obstacle we jumped at. A landing at/above it is a real mount,
	// which is what makes the next box a new edge.
	float m_flGrabTop = 0.f;
	// Ctap sequence: 0 idle, 1 = crouched, jump fires next tick. Same-tick
	// DUCK+JUMP from standing never reaches the ducked-liftoff path (hull
	// still transitioning), so the duck jump is scripted like the lua:
	// full crouch tick first, then unduck+jump from ducked state.
	int m_iDuckSeq = 0;
	float m_flSeqNeed = 0.f;
	// Fire cooldown: grinding an obstacle must not machine-gun jump/duck
	// every tick (crouch flicker freezes the body anim). Absolute floor
	// of 10 ticks between fire starts; the need-edge gate in RunAuto
	// decides the rest. Stairs still climb: every step is a new edge.
	int m_iLastFireTick = 0;
	// Edge latch: the need height that caused the last fire. The same wall
	// held afterward stays quiet (no machine-gun); a new height, a new
	// obstacle, or a patient retry re-arms.
	float m_flLastNeed = -1.f;

	// (no movement sims: probe top and jump type use static game facts)
	// Obstacle probe: 1u into the wall along vPush, 72u up, hull-trace
	// down with our AABB. Returns height above feet, or -1 when steppable
	// (<= sv_stepsize), taller than 72u, or open air. Never jumps on -1.
	float StepNeed(CTFPlayer* pLocal, const Vec3& vFeet, const Vec3& vPush);
	// Records the obstacle top for the ledge grab on jump press.
	void ArmGrab(CTFPlayer* pLocal, float flNeed);

public:
	// Ctap tick two (armed by auto): crouched last tick, launch now.
	// Returns true when it handled the tick (skip the normal logic).
	bool RunSeq(CTFPlayer* pLocal, CUserCmd* pCmd);
	void RunAuto(CTFPlayer* pLocal, CUserCmd* pCmd);
	// Airborne companion to auto jump: the ledge grab. Once a jump is fired it
	// owns the tuck for that jump: one tick of IN_DUCK in the air is an instant
	// +20u of feet height (FinishDuck air path), which is both the extra reach
	// and the state the mount needs. The mount itself is engine-exact (CanUnduck
	// drop + CategorizePosition's 2u snap) and, if that window is never sampled,
	// the landing is still a mount: stand up on the ground, which costs nothing.
	// Never touches duck while the rocket-jump sequencer runs.
	void RunAir(CTFPlayer* pLocal, CUserCmd* pCmd);
};

ADD_FEATURE(CSmartJump, SmartJump);
#include "SmartJump.h"

#include "../../Aimbot/AutoRocketJump/AutoRocketJump.h"
#include "../../Ticks/Ticks.h"

// sv_stepsize default: the engine auto-steps anything at/below this, no jump needed
#define SJ_STEP 18.f
// extra clearance so the jump doesn't clip the lip on the way over
#define SJ_CLEAR 4.f
// Traces only, no movement sims: static game facts. Regular jump apex
// (72u) decides regular jumps; the fixed probe top (duck-jump reach)
// bounds what the slide loop can see.
// TF2 stand/duck hull diff: the unduck mount the grab performs after liftoff
#define SJ_REGULAR_TOP 72.f
#define SJ_DUCK_LIFT 20.f
#define SJ_PROBE_TOP 91.f
// Ledge grab, straight out of the engine (game/shared/gamemovement.cpp):
// CategorizePosition snaps to ground only within flOffset = 2u of the feet.
#define SJ_SNAP 2.f
// ...and never while rising faster than NON_JUMP_VELOCITY (zvel > 140 or a
// ladder climb force-clears ground), so an unduck above 140 cannot stick.
#define SJ_NONJUMP_VEL 140.f

// (movement sims removed: traces only, the live player is never written.
// StableTicks below stands down while warp/doubletap rewrites usercmds.)

// (SimJumpArc removed: probe top and jump type use static game facts.)

// Tick-shifting (warp / doubletap fire / recharge / speedhack) rewrites
// usercmds after we run: any jump pressed mid-shift executes at the wrong
// time or dies. The module stands down until ticks are stable again.
static bool StableTicks()
{
	return !F::Ticks.m_bRecharge && !F::Ticks.m_bWarp
		&& !F::Ticks.m_bDoubletap && F::Ticks.m_iShiftedGoal == F::Ticks.m_iShiftedTicks;
}

inline float CSmartJump::StepNeed(CTFPlayer* pLocal, const Vec3& vFeet, const Vec3& vPush)
{
	const Vec3 vInto = { vFeet.x + vPush.x, vFeet.y + vPush.y, vFeet.z };
	const Vec3 vTop = vInto + Vec3(0, 0, 72);
	CGameTrace trace = {};
	CTraceFilterWorldAndPropsOnly filter = {};
	filter.m_pSkip = pLocal;
	SDK::TraceHull(vTop, vTop - Vec3(0, 0, 144), pLocal->m_vecMins(), pLocal->m_vecMaxs(), pLocal->SolidMask(), &filter, &trace);
	if (!trace.DidHit() || trace.startsolid || trace.allsolid)
		return -1.f; // sheer wall above / open air: not a jumpable obstacle
	const float flNeed = trace.endpos.z - vFeet.z;
	if (flNeed <= SJ_STEP)
		return -1.f; // steppable, the engine walks over it
	return flNeed;
}

inline void CSmartJump::ArmGrab(CTFPlayer* pLocal, float flNeed)
{
	m_flGrabTop = pLocal->m_vecOrigin().z + flNeed;
	m_iGrab = GRAB_ARMED;
}

inline bool CSmartJump::RunSeq(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	if (!m_iDuckSeq)
		return false;
	if (!StableTicks())
	{
		m_iDuckSeq = 0; // shift started mid-sequence: abort, re-detect when stable
		return false;
	}
	m_iDuckSeq = 0;
	if (!pLocal->m_hGroundEntity())
		return true;
	pCmd->buttons &= ~IN_DUCK;
	pCmd->buttons |= IN_JUMP;
	ArmGrab(pLocal, m_flSeqNeed);
	return true;
}

inline void CSmartJump::RunAuto(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	// Tick-shift in progress (warp / doubletap fire / recharge): usercmds
	// get rewritten downstream, a press now would fire wrong or die.
	if (!StableTicks())
		return;
	// grounded + intent only. no speed gate: pressing into an obstacle from
	// standstill must fire too (minecraft parity).
	if (!pLocal->m_hGroundEntity())
		return;
	if (!(pCmd->buttons & (IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT)))
		return;
	// Fire cooldown: grinding an obstacle must not machine-gun jump/duck
	// into it every tick (crouch flicker freezes the body anim). One fire
	// start per 10 ticks max; stairs still climb, walls get calm retries.
	const int iTick = I::GlobalVars->tickcount;
	if (m_iLastFireTick && iTick - m_iLastFireTick < 10)
		return;

	// wishdir from move intent rotated by yaw (NOT velocity: brushing a wall
	// means velocity points along it while intent points into/over it).
	// forwardmove/sidemove are view-relative; this converts to world.
	Vec3 vForward, vRight;
	Math::AngleVectors(pCmd->viewangles, &vForward, &vRight, nullptr);
	vForward.Normalize2D(), vRight.Normalize2D();
	Vec3 vWish = { vForward.x * pCmd->forwardmove + vRight.x * pCmd->sidemove,
		vForward.y * pCmd->forwardmove + vRight.y * pCmd->sidemove, 0.f };
	if (vWish.Length2DSqr() < 0.001f)
		return;
	vWish.Normalize2D();
	const Vec3 vOrigWish = vWish;

	const Vec3 vOrigin = pLocal->m_vecOrigin();
	CTraceFilterWorldAndPropsOnly filter = {};
	filter.m_pSkip = pLocal;

	// Fixed probe top (traces only): duck-jump reach bounds what the loop
	// below can see; anything taller is given up as unjumpable.
	const float flProbeTop = SJ_PROBE_TOP;

	// Slide-projection loop with OUR CURRENT AABB and nothing else: probe
	// ahead, and when the probe is inside a wall at obstacle height, project
	// the wish parallel to that wall's face and probe again. Corners/curves
	// resolve over iterations (8 max); a step (<= 18u) stops the loop
	// immediately, never slides. Read-only: SDK traces only.
	float flNeed = -1.f;
	for (int i = 0; i < 8; i++)
	{
		// standard probe, 1u out along (possibly slid) wish: top derived
		// from the measured arc, sweep down past the feet to catch ground
		const Vec3 vTop = vOrigin + Vec3(vWish.x, vWish.y, 0) + Vec3(0, 0, flProbeTop);
		CGameTrace trace = {};
		SDK::TraceHull(vTop, vTop - Vec3(0, 0, flProbeTop + 72), pLocal->m_vecMins(), pLocal->m_vecMaxs(), pLocal->SolidMask(), &filter, &trace);
		if (!trace.DidHit())
			return; // open air/gap ahead: nothing to jump over
		if (!trace.startsolid && !trace.allsolid)
		{
			flNeed = trace.endpos.z - vOrigin.z;
			if (flNeed <= SJ_STEP)
				return; // steppable: engine walks over it, no slide needed
			break; // jumpable obstacle found along current wish
		}

		// probe is inside a wall: fall back, get its face at feet level...
		CGameTrace wall = {};
		SDK::TraceHull(vOrigin + Vec3(0, 0, 1), vOrigin + Vec3(vWish.x, vWish.y, 0) * 4.f + Vec3(0, 0, 1),
			pLocal->m_vecMins(), pLocal->m_vecMaxs(), pLocal->SolidMask(), &filter, &wall);
		if (!wall.DidHit() || wall.plane.normal.z >= 0.707f)
			return; // no wall face (pillar edge etc.): don't invent slides
		Vec3 vN = { wall.plane.normal.x, wall.plane.normal.y, 0.f };
		if (vN.Length2DSqr() < 0.001f)
			return;
		vN.Normalize2D();

		// ...and slide the wish parallel to it (projection picks the side
		// closest to intent by construction). wish stays unit length.
		const float flD = vWish.x * vN.x + vWish.y * vN.y;
		vWish.x -= vN.x * flD;
		vWish.y -= vN.y * flD;
		if (vWish.Length2DSqr() < 0.01f)
		{
			// dead head-on: pick the perpendicular closest to original intent
			const Vec3 vP1 = { -vN.y, vN.x, 0.f }, vP2 = { vN.y, -vN.x, 0.f };
			vWish = (vP1.x * vOrigWish.x + vP1.y * vOrigWish.y) > (vP2.x * vOrigWish.x + vP2.y * vOrigWish.y) ? vP1 : vP2;
		}
		vWish.Normalize2D();
	}
	if (flNeed < 0.f)
	{
		m_flLastNeed = -1.f; // open air again: the next obstacle is a new edge
		return; // 8 walls, no jumpable face: give up (doorway etc.)
	}

	// Edge-triggered firing (no machine-gun): a new obstacle, a new height
	// on it, or a patient retry every 45 ticks fires once; the same wall
	// held afterward stays quiet. Stairs still climb: every step is a new
	// height edge.
	const bool bNew = m_flLastNeed < 0.f || fabsf(flNeed - m_flLastNeed) > 4.f;
	const bool bPatient = m_iLastFireTick && iTick - m_iLastFireTick > 45;
	if (!bNew && !bPatient)
		return;

	// Smallest sufficient, static game facts: a regular jump rises 72u, so
	// anything within it goes regular; taller needs the real ctap sequence
	// (full crouch tick, then launch), capped at duck-jump reach.
	if (flNeed + SJ_CLEAR <= SJ_REGULAR_TOP || (pCmd->buttons & IN_DUCK))
	{
		pCmd->buttons |= IN_JUMP;
		ArmGrab(pLocal, flNeed);
		m_flLastNeed = flNeed;
		m_iLastFireTick = iTick;
		return;
	}
	// Ctap tick one: full crouch, no jump. Launch follows next tick from
	// ducked state, then tuck + grab mount the rest. Never restart mid-flight.
	if (!m_iDuckSeq && flNeed + SJ_CLEAR <= SJ_REGULAR_TOP + SJ_DUCK_LIFT && flNeed <= SJ_PROBE_TOP)
	{
		pCmd->buttons |= IN_DUCK;
		pCmd->buttons &= ~IN_JUMP;
		m_iDuckSeq = 1;
		m_flSeqNeed = flNeed;
		m_flLastNeed = flNeed;
		m_iLastFireTick = iTick;
		ArmGrab(pLocal, flNeed);
	}
}

// (Smart jump removed: the edge-triggered auto jump covers arrivals too.)

inline void CSmartJump::RunAir(CTFPlayer* pLocal, CUserCmd* pCmd)
{
	// Ledge grab only; the general tuck lives in CMisc::AirDuck (runs earlier).
	if (!Vars::Misc::Movement::AutoJump.Value)
	{
		m_iGrab = GRAB_NONE;
		m_iDuckSeq = 0;
		return;
	}
	if (F::AutoRocketJump.IsRunning())
	{
		m_iGrab = GRAB_NONE;
		return;
	}

	if (pLocal->m_hGroundEntity())
	{
		// The jump fires on a GROUNDED tick, so grounded alone is not a
		// landing: GRAB_ARMED (fire tick) must keep its arm and wait for the
		// air. Only AIR (we have been up) or RELEASED can land.
		if (m_iGrab == GRAB_AIR || m_iGrab == GRAB_RELEASED)
		{
			// Standing up on the ground is free: FinishUnDuck's ground path
			// shifts the origin by (duckHullMin - hullMin), and both TF2 hull
			// mins are (-24,-24,0), so the shift is exactly zero. This is the
			// guaranteed mount - no window, no velocity gate, no trace.
			pCmd->buttons &= ~IN_DUCK;
			// Mounted on top of the obstacle we jumped at? Then the next box
			// is a NEW edge: equal-height staircases would otherwise sit
			// behind the 45-tick patient retry and climb dead slow.
			if (m_iGrab == GRAB_AIR && m_flGrabTop > 0.f
				&& pLocal->m_vecOrigin().z >= m_flGrabTop - 4.f)
				m_flLastNeed = -1.f;
			m_iGrab = GRAB_NONE;
		}
		m_iDuckSeq = 0;
		return;
	}

	m_iDuckSeq = 0; // airborne: sequence either fired or walked off, clear
	if (m_iGrab == GRAB_ARMED)
		m_iGrab = GRAB_AIR; // first airborne tick: from here a landing is a landing
	if (m_iGrab == GRAB_NONE)
		return;

	// Tuck. Engine fact (Duck:4394, FinishDuck air path): bInAir skips the 0.4s
	// duck transition and FinishDuck raises the ORIGIN by the hull delta, so
	// one tick of IN_DUCK in the air is an instant +20u of feet height. It is
	// free height, and it also leaves us ducked if the mount window below is
	// never sampled - which the ground stand-up then converts for free.
	pCmd->buttons |= IN_DUCK;

	// Mount, engine-exact (game/shared/gamemovement.cpp; TF2 hulls from
	// tf_gamerules.cpp g_TFViewVectors: stand 0..82, duck 0..62, lift = 20u):
	//  - FinishUnDuck in air drops the ORIGIN by (hullMax.z - duckHullMax.z),
	//    i.e. the feet go down 20u.
	//  - CanUnduck() refuses that drop unless a 20u down-sweep of the STANDING
	//    hull is unobstructed (fraction == 1, not startsolid): the drop is
	//    illegal while the standing feet would end up inside geometry.
	//  - CategorizePosition() then sticks you to ground only within 2u, only on
	//    a walkable plane (normal.z >= 0.7), and never while zvel > 140.
	// So the whole test is ONE probe: sweep the standing hull down 22u. Travel
	// in [20, 22] means the unduck is legal AND the drop lands inside the 2u
	// snap -> the engine stands us on the ledge this tick. Shorter travel = the
	// engine would refuse (we are inside the ledge's standing envelope); no hit
	// = legal but nothing to land on, and unducking there would throw away the
	// 20u of reach. Both hold, so no tick is spent on an unduck that the engine
	// would reject - and a miss is not a failure, it just falls back to the
	// land-ducked-then-stand path above.
	if (m_iGrab != GRAB_AIR || pLocal->m_vecVelocity().z > SJ_NONJUMP_VEL)
		return;

	auto pGameRules = I::TFGameRules();
	auto pViewVectors = pGameRules ? pGameRules->GetViewVectors() : nullptr;
	if (!pViewVectors)
		return;

	const Vec3 vPos = pLocal->m_vecOrigin();
	const float flScale = pLocal->m_flModelScale();
	const Vec3 vStandMin = pViewVectors->m_vHullMin * flScale;
	const Vec3 vStandMax = pViewVectors->m_vHullMax * flScale;
	const float flLift = (pViewVectors->m_vHullMax.z - pViewVectors->m_vDuckHullMax.z) * flScale;

	CGameTrace trace = {};
	CTraceFilterWorldAndPropsOnly filter = {};
	filter.m_pSkip = pLocal;
	SDK::TraceHull(vPos, vPos - Vec3(0, 0, flLift + SJ_SNAP),
		vStandMin, vStandMax, pLocal->SolidMask(), &filter, &trace);

	if (!trace.DidHit() || trace.startsolid || trace.allsolid)
	{
		// Nothing to land on, or we are inside geometry: hold the tuck.
		return;
	}
	if (trace.plane.normal.z < 0.7f)
		return; // steep face: the engine would not set ground on it either

	const float flTravel = vPos.z - trace.endpos.z;
	if (flTravel < flLift || flTravel > flLift + SJ_SNAP)
		return; // drop refused, or lands above the surface: hold the tuck

	pCmd->buttons &= ~IN_DUCK;
	m_iGrab = GRAB_RELEASED;
}
