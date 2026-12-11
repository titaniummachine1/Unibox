#pragma once
#include "../../../SDK/SDK.h"
#include <cmath>

// One convention for melee timing.
//
// The engine sets, on the command that carries IN_ATTACK:
//     m_flSmackTime = curtime + m_flSmackDelay            (tf_weaponbase_melee.cpp:324)
// and resolves when
//     curtime > m_flSmackTime                             (tf_weaponbase_melee.cpp:379)
// while the server advances curtime by exactly TICK_INTERVAL per processed command.
//
// So the number of commands AFTER the press-command until the swing resolves is
// floor(delay / TICK_INTERVAL) + 1 (strict '>'), NOT a rounded tick count. That means
// one position in the batch resolves the hit, and it is knowable in advance:
//
//     resolveCommand = pressCommand + SmackResolveCommands()
//
// Because GetSmackDelay() already folds in mult_smack_delay attributes, this is
// per-weapon and per-loadout, not a constant.
namespace MeleeTiming
{
	inline float SmackDelay(CTFWeaponBase* pWeapon)
	{
		return pWeapon ? pWeapon->GetSmackDelay() : 0.f;
	}

	// Commands between the press command and the command on which Smack() runs.
	// Same single conversion the reference uses (melee_aimbot.cpp:425):
	//     swing_ticks = max(1, time_to_ticks(smack_delay))     → 13 at 0.2s
	// It is both the prediction horizon and the stamp depth; the attack resolves on the
	// 14th command counting the press tick itself, which is why 13 is the number.
	inline int SmackResolveCommands(CTFWeaponBase* pWeapon)
	{
		const float flDelay = SmackDelay(pWeapon);
		if (flDelay <= 0.f)
			return 1;
		return std::max(TIME_TO_TICKS(flDelay), 1);
	}

	// How far ahead we simulate / how far back the press is stamped. The reference uses
	// SwingTicks (default 13): the current tick is already simulated by the game, so 13
	// forward ticks reach the 14th command, which is the one the attack resolves on.
	inline int SwingTicksAhead()
	{
		return std::max(Vars::Aimbot::Melee::SwingTicks.Value, 1);
	}

	// The command number on which the swing started at iPressCommand resolves.
	inline int ResolveCommand(int iPressCommand, CTFWeaponBase* pWeapon)
	{
		return iPressCommand + SmackResolveCommands(pWeapon);
	}

	// Absolute tick on which a press at iPressTick resolves. This is THE tick: the aimbot
	// aims for it, swing prediction runs to it, auto warp and auto trickstab press so
	// that their smack lands on it. One function, so nothing can disagree.
	inline int ResolveTick(CTFWeaponBase* pWeapon, int iPressTick)
	{
		return iPressTick + SmackResolveCommands(pWeapon);
	}

	// Two named outputs of the same delay, which is what the reference calls
	// GetSwingTime(w, true) / GetSwingTime(w, false):
	//   m_iSimTicks     — rounded tick count, how far ahead we simulate        13
	//   m_iResolveTicks — ceiling tick count, the attack horizon we validate   14
	// They differ because a 0.2 s delay is 13.33 ticks: rounding down simulates 13, and
	// the swing can still land on the 14th, so validation/aim must look one further.
	// Collapsing them into one number is what stopped swing prediction from engaging.
	struct SwingTiming_t
	{
		int m_iSimTicks = 1;
		int m_iResolveTicks = 2;
	};

	inline SwingTiming_t GetSwingTiming(CTFWeaponBase* pWeapon)
	{
		SwingTiming_t t = {};
		t.m_iSimTicks = SmackResolveCommands(pWeapon);
		const float flDelay = SmackDelay(pWeapon);
		if (flDelay <= 0.f || !I::GlobalVars || TICK_INTERVAL <= 0.f)
		{
			t.m_iResolveTicks = t.m_iSimTicks;
			return t;
		}
		t.m_iResolveTicks = std::max(static_cast<int>(std::ceil(flDelay / TICK_INTERVAL)), 1);
		return t;
	}

	// Ticks left until an in-flight swing resolves; 0 when nothing is pending. Use this
	// instead of recomputing smack-remaining anywhere.
	inline int RemainingTicks(CTFWeaponBase* pWeapon)
	{
		if (!pWeapon || !I::GlobalVars || pWeapon->m_flSmackTime() <= 0.f)
			return 0;
		return std::max(TIME_TO_TICKS(pWeapon->m_flSmackTime() - I::GlobalVars->curtime), 0);
	}

	// The melee half of the buffered swing. The transport half is
	// Fakelag -> Allow buffer: that toggle owns whether a packet window may
	// hold commands at all, this one owns whether the melee consumer wants it.
	// Both are required, so "buffer off" in one place really is off.
	inline bool SwingBufferAllowed()
	{
		return Vars::Fakelag::AllowBuffer.Value && Vars::Aimbot::Melee::ReverseCausality.Value;
	}

	// How far back the press may be stamped: the resolve command must still be inside
	// the packet we are about to send, and the oldest retained command is the floor.
	inline int ClampStampOffset(int iResolveCommands, int iRollingDepth)
	{
		if (iRollingDepth < 2)
			return 0;
		return std::clamp(iResolveCommands, 1, iRollingDepth - 1);
	}
}