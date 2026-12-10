#include "PacketManip.h"

#include "../Visuals/FakeAngle/FakeAngle.h"
#include "../Ticks/Ticks.h"
#include "../Misc/Misc.h"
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
	if (AntiAimCheck(pLocal, pWeapon, pCmd))
		G::SendPacket = false;
	F::PacketBuffer.RunPeek(pLocal, pCmd, &G::SendPacket);
}