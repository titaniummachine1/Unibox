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
	// Matches the reference implementation: ceil(delay / tick) — 14 at 0.2s.
	inline int SmackResolveCommands(CTFWeaponBase* pWeapon)
	{
		const float flDelay = SmackDelay(pWeapon);
		if (flDelay <= 0.f)
			return 1;
		return int(ceilf(flDelay / TICK_INTERVAL));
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

	// How far back the press may be stamped: the resolve command must still be inside
	// the packet we are about to send, and the oldest retained command is the floor.
	inline int ClampStampOffset(int iResolveCommands, int iRollingDepth)
	{
		if (iRollingDepth < 2)
			return 0;
		return std::clamp(iResolveCommands, 1, iRollingDepth - 1);
	}
}