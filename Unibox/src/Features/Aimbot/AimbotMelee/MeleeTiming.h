#pragma once
#include "../../../SDK/SDK.h"
#include <cmath>

// One convention for melee timing.
//
// The engine sets, on the command that carries IN_ATTACK:
//     m_flSmackTime = curtime + m_flSmackDelay            (tf_weaponbase_melee.cpp:324)
// and resolves when
//     curtime > m_flSmackTime                             (tf_weaponbase_melee.cpp:382, STRICT >)
// while the server advances curtime by exactly TICK_INTERVAL per processed command
// (player_command.cpp:341 sets curtime = m_nTickBase * TICK_INTERVAL, :467 increments it).
//
// The delay is 0.2 s for every melee weapon: no weapon script overrides SmackDelay, so
// tf_weapon_parse.cpp:96's default applies. TIME_TO_TICKS(0.2) = 13, but 13 * TICK_INTERVAL
// is 0.195, which is NOT > 0.2. The smack therefore cannot run on the 13th command; it runs
// on the 14th. The resolve COMMAND distance is the delay in ticks PLUS ONE, and those are
// two different numbers:
//
//     SmackResolveCommands() = 13  -> the delay measured in ticks (simulation horizon)
//     ResolveCommands()      = 14  -> commands between the press command and Smack()
//
// Any code that places a command index (a stamp, a hold depth, a resolve tick) must use
// ResolveCommands(). Using 13 there puts the press one command too late: the smack then
// runs on the first command of the NEXT packet, with live angles and a live tick_count.
namespace MeleeTiming
{
	inline float SmackDelay(CTFWeaponBase* pWeapon)
	{
		return pWeapon ? pWeapon->GetSmackDelay() : 0.f;
	}

	// The smack delay measured in ticks. This is the simulation horizon (how far ahead a
	// prediction looks), NOT the command distance to the resolve command.
	inline int SmackResolveCommands(CTFWeaponBase* pWeapon)
	{
		const float flDelay = SmackDelay(pWeapon);
		if (flDelay <= 0.f)
			return 1;
		return std::max(TIME_TO_TICKS(flDelay), 1);
	}

	// Commands between the press command and the command on which ItemPostFrame runs
	// Smack(). Derived from the strict '>' above: floor(delay / TICK_INTERVAL) + 1.
	// 0.2 s -> 13 + 1 = 14.
	inline int ResolveCommands(CTFWeaponBase* pWeapon)
	{
		return SmackResolveCommands(pWeapon) + 1;
	}

	// How far ahead we simulate. The reference uses SwingTicks (default 13): the current
	// tick is already simulated by the game, so 13 forward ticks reach the command the
	// smack resolves on (press + 14 counting the press itself).
	inline int SwingTicksAhead()
	{
		return std::max(Vars::Aimbot::Melee::SwingTicks.Value, 1);
	}

	// The command number on which the swing started at iPressCommand resolves.
	inline int ResolveCommand(int iPressCommand, CTFWeaponBase* pWeapon)
	{
		return iPressCommand + ResolveCommands(pWeapon);
	}

	// Absolute tick on which a press at iPressTick resolves. This is THE tick: the aimbot
	// aims for it, swing prediction runs to it, auto warp and auto trickstab press so
	// that their smack lands on it. One function, so nothing can disagree.
	inline int ResolveTick(CTFWeaponBase* pWeapon, int iPressTick)
	{
		return iPressTick + ResolveCommands(pWeapon);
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
	// Fakelag -> Fake lag buffer: that toggle owns whether a packet window may
	// hold commands at all, this one owns whether the melee consumer wants it.
	// Both are required, so "buffer off" in one place really is off.
	inline bool SwingBufferAllowed()
	{
		return Vars::Fakelag::FakeLagBuffer.Value && Vars::Aimbot::Melee::ReverseCausality.Value;
	}

	// TEMPORARY DEBUG SWITCH. True: the melee hold is armed on EVERY tick the stream is
	// clean and a swing is legal, instead of only on the predicted-contact tick. The window
	// then cycles permanently, so the stamp path can be exercised without the trace
	// forecast being the thing under test. Flip to false to restore production behaviour.
	// Forecast is NOT trusted yet (it armed too late in testing); while this is true the
	// window runs continuously and RC is the only press the melee aimbot can make.
	inline constexpr bool MeleeHoldAlways = true;

	// How far back the press may be stamped: the resolve command must still be inside
	// the packet we are about to send, and the oldest retained command is the floor.
	inline int ClampStampOffset(int iResolveCommands, int iRollingDepth)
	{
		if (iRollingDepth < 2)
			return 0;
		return std::clamp(iResolveCommands, 1, iRollingDepth - 1);
	}
}