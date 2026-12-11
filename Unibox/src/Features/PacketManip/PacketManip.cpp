#include "PacketManip.h"

#include "../Visuals/FakeAngle/FakeAngle.h"
#include "../Ticks/Ticks.h"
#include "../Misc/Misc.h"
#include "../Aimbot/AimbotMelee/CombatTelemetry.h"
#include "PacketBuffer/PacketBuffer.h"

static inline bool AntiAimCheck(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	return F::AntiAim.YawOn() && F::AntiAim.ShouldRun(pLocal, pWeapon, pCmd) && !F::Ticks.m_bRecharge
		&& !F::Misc.IsDuckSpeedActive()
		&& !F::PacketBuffer.HasPendingMeleeSwing()
		&& I::ClientState->chokedcommands < F::AntiAim.AntiAimTicks();
}

void CPacketManip::Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	// Packet writers, in execution order. Each may override the previous
	// decision, so this order is the precedence:
	//   1. FakeLag      - generic hold/release.
	//   2. AntiAimCheck - vetoes a send to keep the real angle hidden.
	//   3. FakePeek     - owns the stream while a roll is active.
	// F::Ticks.CreateMove resolves doubletap/warp release afterwards and is the
	// authority over those three. It cannot outrank a live roll by checking
	// first, because a roll also rewrites the ring's release order; it aborts
	// the roll instead and then owns the stream outright.
	// F::AntiCheatCompatibility.CreateMove still writes G::SendPacket after
	// Ticks, to keep the choke pattern flat. It is the true last packet writer
	// today, so do not assume the sender has the final say.
	F::FakeAngle.bDrawChams = Vars::Fakelag::Fakelag.Value || F::AntiAim.AntiAimOn();

	G::SendPacket = true;
	F::FakeLag.Run(pLocal, pWeapon, pCmd);
	const bool bFakeLag = !G::SendPacket;
	const bool bAntiAim = AntiAimCheck(pLocal, pWeapon, pCmd);
	if (bAntiAim)
		G::SendPacket = false;
	const bool bBeforePeek = G::SendPacket;
	F::PacketBuffer.RunPeek(pLocal, pCmd, &G::SendPacket);
	const bool bPeek = bBeforePeek && !G::SendPacket;

	// Name the packet writer that is holding commands. The tickbase indicator
	// shows shifted + choked, so "it jumps to 14" always means someone held
	// packets; this records which one, unaided by any capture session.
	if (!G::SendPacket && !g_CombatTelemetry.IsCapturing())
	{
		static int s_iLastHoldLog = -1000;
		const int iTick = I::GlobalVars ? I::GlobalVars->tickcount : 0;
		if (iTick - s_iLastHoldLog >= 8)
		{
			s_iLastHoldLog = iTick;
			g_CombatTelemetry.LogEvent("PACKET_HOLD", std::format(
				"{{\"fakelag\":{},\"antiaim\":{},\"peek\":{},\"lag\":{},\"choke\":{},\"shift\":{},\"goal\":{},\"dt\":{},\"warp\":{},\"recharge\":{},\"rolling\":{},\"cmd\":{}}}",
				bFakeLag ? 1 : 0, bAntiAim ? 1 : 0, bPeek ? 1 : 0, Vars::Fakelag::Fakelag.Value,
				I::ClientState->chokedcommands, F::Ticks.m_iShiftedTicks, F::Ticks.m_iShiftedGoal,
				F::Ticks.m_bDoubletap ? 1 : 0, F::Ticks.m_bWarp ? 1 : 0, F::Ticks.m_bRecharge ? 1 : 0,
				F::PacketBuffer.IsRollingActive() ? 1 : 0, pCmd->command_number));
		}
	}
}