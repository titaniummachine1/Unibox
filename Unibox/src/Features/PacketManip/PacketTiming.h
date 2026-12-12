#pragma once
#include "../../SDK/SDK.h"
#include <algorithm>

// One authority for "how long may we hold commands", the same way MeleeTiming is the one
// authority for "when does a swing resolve". No caller does its own arithmetic.
//
// The facts, in the order they constrain us:
//
//   1. The server meters user-command processing in TIME, not in count:
//      game/server/player_command.cpp:RunCommand -
//        flTimeAllowedForProcessing = player->ConsumeMovementTimeForUserCmdProcessing( TICK_INTERVAL )
//        if ( flTimeAllowedForProcessing < TICK_INTERVAL ) return;   // "Ignored client usrcmd"
//      That budget accrues one TICK_INTERVAL per server tick and is capped at
//      sv_maxusrcmdprocessticks ticks. A burst larger than the accrued budget is REFUSED -
//      dropped, not deferred - and a dropped melee command is a lost swing.
//   2. Anything with a command number <= I::ClientState->last_command_ack is already in
//      the server's history and can never be modified again (the same law the backdate
//      gate enforces). Anything <= lastoutgoingcommand has been sent and is out of reach.
//   3. Therefore the only commands we can still modify are those in
//      (lastoutgoingcommand, generated], and holding them is only meaningful while they
//      are unacknowledged.
//
// Everything below is derived from those, never from a toggle or a hoped-for constant.
namespace PacketTiming
{
	// Server's per-packet processing limit, clamped to what the engine's own ring can hold.
	// Source: game/server/player.cpp:98 -
	//   sv_maxusrcmdprocessticks (default "24", FCVAR_NOTIFY)
	//   "Maximum number of client-issued usrcmd ticks that can be replayed in packet loss
	//    conditions, 0 to allow no restrictions"
	// so 0 means "no limit", and the client's copy of the value is what we must respect.
	inline int CommandLimit()
	{
		static auto sv_maxusrcmdprocessticks = H::ConVars.FindVar("sv_maxusrcmdprocessticks");
		const int iRaw = sv_maxusrcmdprocessticks ? sv_maxusrcmdprocessticks->GetInt() : 24;
		if (iRaw <= 0)      // "0 to allow no restrictions"
			return MAX_COMMANDS;
		return std::clamp(iRaw, 2, MAX_COMMANDS);
	}

	// The count we may hold WITHOUT risking the server dropping the tail: the engine keeps
	// one command of headroom below the limit for itself, so the same margin is used here.
	inline int MaxHeld()
	{
		return std::max(CommandLimit() - 1, 1);
	}

	inline int Held()
	{
		return I::ClientState ? I::ClientState->chokedcommands : 0;
	}

	// Commands generated but not yet sent: the only ones a consumer can still edit.
	inline int Unsent()
	{
		if (!I::ClientState)
			return 0;
		return std::max(I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands
			- I::ClientState->last_command_ack, 0);
	}

	// Can one more command be created without the server dropping any?
	inline bool CanHoldMore()
	{
		return Held() < MaxHeld();
	}

	// The deepest hold that is legal to request, given what a consumer wants.
	inline int SafeDepth(int iWanted)
	{
		return std::clamp(iWanted, 1, MaxHeld());
	}

	// Maximum capacity the window may ever use: everything the server will still accept.
	// Holding more than this is not "more buffer", it is dropped commands.
	inline int Capacity()
	{
		return MaxHeld();
	}

	// What a consumer should actually request: the ticks it NEEDS, capped by what the
	// server allows. Holding is pure added latency on the server (the commands are simply
	// late), so a consumer must never ask for capacity when it only needs a windup.
	inline int DepthFor(int iNeeded)
	{
		return SafeDepth(std::max(iNeeded, 1));
	}

	// Release is due when holding one more would exceed the server's limit. Read at the
	// last possible moment (inside the send call), so nothing can still be edited after the
	// decision and before the packet leaves.
	inline bool MustRelease()
	{
		return Held() >= MaxHeld();
	}

	// True while a command exists that we can still modify without touching server history.
	inline bool CanModify(int iSequence)
	{
		if (!I::ClientState || iSequence <= 0)
			return false;
		return iSequence > I::ClientState->lastoutgoingcommand
			&& iSequence <= I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands;
	}
}