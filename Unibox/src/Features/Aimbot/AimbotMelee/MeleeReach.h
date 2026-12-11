#pragma once
#include "../../../SDK/SDK.h"
#include "../../Ticks/Ticks.h"

// Theoretical melee reach, physics-free by design.
//
// The question this answers is only "could any optimal plan ever touch that hitbox",
// so walls, friction and acceleration are all ignored: the radius is the swing range
// plus the furthest a sequence can carry the player. Anything outside the sphere is
// impossible for every plan, which means the target can be dropped before a single
// AABB/record/simulation step is spent on it - the aimbot simply does not see him.
// Anything inside the sphere is still decided by the real (colliding) path sim, so
// this can only remove impossible work, never a reachable target.
namespace MeleeReach
{
	// The most commands a warp may release in one sequence: the server's per-packet
	// new-command limit, minus the command already being packed.
	inline int SequenceTicks()
	{
		return std::max(std::min(F::Ticks.m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - 1, 1);
	}

	inline float Radius(CTFPlayer* pLocal, CTFWeaponBase* pWeapon)
	{
		float flRange = pWeapon ? pWeapon->GetSwingRange() : 0.f;
		if (pWeapon)
		{
			flRange = SDK::AttribHookValue(flRange, "melee_range_multiplier", pWeapon);
			if (pLocal && pLocal->m_flModelScale() > 1.f)
				flRange *= pLocal->m_flModelScale();
		}

		const float flSpeed = pLocal ? SDK::MaxSpeed(pLocal) : 300.f;
		float flReach = float(SequenceTicks()) * flSpeed * TICK_INTERVAL;

		// Shield charge: the demo can enter the swing at tf_max_charge_speed (750), and
		// a charge lasts ~1.5s. That is the largest travel any melee loadout has, so it
		// widens the sphere instead of letting a legitimately charging demo be pruned.
		if (pLocal && pLocal->m_bShieldEquipped())
			flReach = std::max(flReach, 750.f * 1.5f);

		return flReach + flRange + 2.f;
	}

	// Closest point of the target's AABB to the eye, against that radius.
	inline bool Within(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, const Vec3& vEye, const Vec3& vOrigin, const Vec3& vMins, const Vec3& vMaxs)
	{
		if (vMaxs.x != 0.f || vMaxs.y != 0.f || vMaxs.z != 0.f)
		{
			if (vMaxs.x >= vMins.x)
			{
				const Vec3 vClosest = vEye.Clamp(vOrigin + vMins, vOrigin + vMaxs);
				return vEye.DistTo(vClosest) <= Radius(pLocal, pWeapon);
			}
		}
		return vEye.DistTo(vOrigin) <= Radius(pLocal, pWeapon);
	}

	inline bool Within(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CBaseEntity* pTarget, const Vec3& vEye)
	{
		if (!pTarget)
			return false;
		return Within(pLocal, pWeapon, vEye, pTarget->m_vecOrigin(), pTarget->m_vecMins(), pTarget->m_vecMaxs());
	}
}