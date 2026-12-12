#pragma once
#include "../../../SDK/SDK.h"
#include "../../Ticks/Ticks.h"
#include "../../Aimbot/AimbotMelee/CombatTelemetry.h"
#include "../../PacketManip/PacketTiming.h"
#include "MeleeTiming.h"

// Theoretical melee reach, computed from the sequence we are actually able to run in
// the CURRENT configuration and state - not a flat constant.
//
// Model: one-dimensional straight-line movement along the line to the target, using
// the engine's own acceleration rule (CGameMovement::Accelerate), which is exact in
// that case because friction only ever removes speed we are not asking for:
//
//     add = sv_accelerate(10) * TICK_INTERVAL * wishspeed, clamped to (maxspeed - v)
//     air: AirAccelerate clamps the wish term to 30 hu/s, which is the air cap
//
// Walls, collision and path curvature are ignored on purpose: this answers only
// "could ANY optimal plan touch that hitbox", so anything outside is impossible for
// every plan. Anything inside is still decided by the real colliding path sim.
namespace MeleeReach
{
	constexpr float kAccel = 10.f;      // sv_accelerate
	constexpr float kAirCap = 30.f;     // AirAccelerate wish-speed clamp
	constexpr float kChargeSpeed = 750.f; // tf_max_charge_speed

	// Distance covered over iTicks from flSpeed0, never exceeding flMaxSpeed.
	inline float Travel(float flSpeed0, float flMaxSpeed, int iTicks, bool bAir)
	{
		if (iTicks <= 0 || flMaxSpeed <= 0.f)
			return 0.f;
		float flSpeed = std::clamp(flSpeed0, 0.f, flMaxSpeed);
		float flDist = 0.f;
		for (int i = 0; i < iTicks; ++i)
		{
			const float flWish = bAir ? std::min(kAirCap, flMaxSpeed) : flMaxSpeed;
			const float flAdd = std::clamp(kAccel * TICK_INTERVAL * flWish, 0.f,
				std::max(flMaxSpeed - flSpeed, 0.f));
			flSpeed = std::min(flSpeed + flAdd, flMaxSpeed);
			flDist += flSpeed * TICK_INTERVAL;
		}
		return flDist;
	}

	// How many commands the sequence we are allowed to execute can span. A warp
	// releases at most one packet's worth of new commands per send, but the sequence
	// itself can keep going for as long as we have bank, so the bank is the bound.
	inline int SequenceTicks()
	{
		const int iPacket = std::max(std::min(F::Ticks.m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - 1, 1);
		return std::max(iPacket, F::Ticks.m_iShiftedTicks);
	}

	struct Radius_t
	{
		float m_flWarp = 0.f;    // travel the warp sequence can buy
		float m_flCharge = 0.f;  // travel the shield charge can buy inside it
		float m_flRange = 0.f;   // swing range
		float m_flTotal = 0.f;   // max(warp, charge) + range
		int m_iTicks = 0;
		bool m_bChargeUsable = false;
	};

	inline Radius_t Compute(CTFPlayer* pLocal, CTFWeaponBase* pWeapon)
	{
		Radius_t t = {};
		if (pWeapon)
		{
			t.m_flRange = SDK::AttribHookValue(pWeapon->GetSwingRange(), "melee_range_multiplier", pWeapon);
			if (pLocal && pLocal->m_flModelScale() > 1.f)
				t.m_flRange *= pLocal->m_flModelScale();
		}

		if (!pLocal)
		{
			t.m_flTotal = t.m_flRange;
			return t;
		}

		const int iTicks = SequenceTicks();
		t.m_iTicks = iTicks;
		const bool bAir = !pLocal->m_hGroundEntity();
		const float flSpeed0 = pLocal->m_vecVelocity().Length2D();
		const float flMaxSpeed = SDK::MaxSpeed(pLocal);

		// Auto warp / trickstab are the only things that move us inside a sequence.
		// Without them the aimbot only ever swings at what is already in range.
		const bool bWarp = Vars::Aimbot::Melee::AutoWarp.Value || Vars::Aimbot::Melee::AutoTrickstab.Value;
		if (bWarp)
			t.m_flWarp = Travel(flSpeed0, flMaxSpeed, iTicks, bAir);

		// Reverse causality acquires on its forecast horizon, independent of warp
		// state: the primer needs the target in the list while predicted contact is
		// still ResolveCommands..depth ticks out - up to a full hold window of travel
		// beyond swing range. Without this the radius collapses to bare swing range
		// whenever auto warp/trickstab are off, the target only enters the list
		// already in reach, and the primer band is unreachable by construction.
		const bool bRC = Vars::Fakelag::FakeLagBuffer.Value && Vars::Aimbot::Melee::ReverseCausality.Value;
		if (bRC)
		{
			const int iHorizon = std::max({ iTicks, PacketTiming::MaxHeld() - 1, MeleeTiming::ResolveCommands(pWeapon) });
			t.m_flWarp = std::max(t.m_flWarp, Travel(flSpeed0, flMaxSpeed, iHorizon, bAir));
		}

		// Charge reach is a switch AND a state: no shield, no meter or not grounded
		// means the charge cannot be in this sequence at all.
		const bool bChargeToggle = Vars::Aimbot::Melee::ChargeReach.Value || Vars::Aimbot::Melee::ChargeBot.Value;
		t.m_bChargeUsable = bChargeToggle && pLocal->m_bShieldEquipped() && !bAir
			&& pLocal->m_flChargeMeter() >= 100.f;   // server CanCharge: meter == 100 exactly
		if (t.m_bChargeUsable)
		{
			// "Early" charges before the press, so the whole sequence rides the charge
			// speed; "Late" charges on the press itself, so only the tail of the
			// sequence does and the head still walks at normal speed.
			const int iChargeTicks = Vars::Aimbot::Melee::ChargeTiming.Value == Vars::Aimbot::Melee::ChargeTimingEnum::Early
				? iTicks : std::max(iTicks / 2, 1);
			t.m_flCharge = Travel(flSpeed0, kChargeSpeed, iChargeTicks, false);
			if (iChargeTicks < iTicks)
				t.m_flCharge += Travel(kChargeSpeed, kChargeSpeed, iTicks - iChargeTicks, false);
		}

		t.m_flTotal = std::max(t.m_flWarp, t.m_flCharge) + t.m_flRange + 2.f;
		return t;
	}

	inline float Radius(CTFPlayer* pLocal, CTFWeaponBase* pWeapon)
	{
		return Compute(pLocal, pWeapon).m_flTotal;
	}

	// Closest point of the target's AABB to the eye, against that radius.
	inline bool Within(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, const Vec3& vEye, const Vec3& vOrigin, const Vec3& vMins, const Vec3& vMaxs)
	{
		const Radius_t t = Compute(pLocal, pWeapon);
		if (g_CombatTelemetry.IsCapturing())
		{
			// Once a second, so the radius in force is inspectable rather than a
			// number you have to trust.
			static int s_iLastTick = -1000;
			const int iTick = I::GlobalVars ? I::GlobalVars->tickcount : 0;
			if (iTick - s_iLastTick >= 66)
			{
				s_iLastTick = iTick;
				g_CombatTelemetry.LogEvent("MELEE_REACH_RADIUS", std::format(
					"{{\"total\":{:.1f},\"warp\":{:.1f},\"charge\":{:.1f},\"range\":{:.1f},\"ticks\":{},\"chargeUsable\":{}}}",
					t.m_flTotal, t.m_flWarp, t.m_flCharge, t.m_flRange, t.m_iTicks, t.m_bChargeUsable ? 1 : 0));
			}
		}
		if (vMaxs.x != 0.f || vMaxs.y != 0.f || vMaxs.z != 0.f)
		{
			if (vMaxs.x >= vMins.x)
			{
				const Vec3 vClosest = vEye.Clamp(vOrigin + vMins, vOrigin + vMaxs);
				return vEye.DistTo(vClosest) <= t.m_flTotal;
			}
		}
		return vEye.DistTo(vOrigin) <= t.m_flTotal;
	}

	inline bool Within(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CBaseEntity* pTarget, const Vec3& vEye)
	{
		if (!pTarget)
			return false;
		return Within(pLocal, pWeapon, vEye, pTarget->m_vecOrigin(), pTarget->m_vecMins(), pTarget->m_vecMaxs());
	}

	// Melee's transport (auto warp commit, trickstab commit) sets m_bWarp itself, so it is
// allowed to run standalone - that is the user's own switch and it is a deliberate
// secondary doubletap. What it must never do is fire while *nothing* asked for it.
	inline bool ShiftAllowed()
	{
		return Vars::Doubletap::Doubletap.Value || Vars::Doubletap::Warp.Value
			|| Vars::Aimbot::Melee::AutoWarp.Value || Vars::Aimbot::Melee::AutoTrickstab.Value;
	}
}