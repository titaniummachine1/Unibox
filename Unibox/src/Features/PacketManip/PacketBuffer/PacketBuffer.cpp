#include "PacketBuffer.h"

#include "../../Ticks/Ticks.h"
#include "../../AntiCheatCompatibility/AntiCheatCompatibility.h"

static bool CanWalkStraight(CTFPlayer* pLocal, const Vec3& vFrom, const Vec3& vTo)
{
	if (!pLocal)
		return false;
	if (vFrom.DistTo2D(vTo) < 8.f)
		return true;

	Vec3 vMins = pLocal->m_vecMins();
	Vec3 vMaxs = pLocal->m_vecMaxs();
	// Shrink hull bottom by STEP_HEIGHT (18u) so small ledges/slopes pass like NavTrace while corners/walls fail cleanly.
	vMins.z = std::min(vMins.z + 18.f, vMaxs.z - 1.f);

	CGameTrace trace = {};
	CTraceFilterWorldAndPropsOnly filter(pLocal);
	SDK::TraceHull(vFrom, vTo, vMins, vMaxs, MASK_PLAYERSOLID, &filter, &trace);
	return trace.fraction >= 1.f && !trace.startsolid && !trace.allsolid;
}

template <typename Fn>
static bool PatchVerifiedCmd(int iCommandNumber, Fn&& fnEdit)
{
	const int iSlot = iCommandNumber % MULTIPLAYER_BACKUP;
	CUserCmd* pEngine = &I::Input->m_pCommands[iSlot];
	CVerifiedUserCmd* pVer = &I::Input->m_pVerifiedCommands[iSlot];
	if (!pEngine || !pVer || pEngine->command_number != iCommandNumber || pVer->m_cmd.command_number != iCommandNumber)
		return false;

	fnEdit(pEngine);
	fnEdit(&pVer->m_cmd);
	pVer->m_crc = CRC32_ProcessSingleBuffer(&pVer->m_cmd, sizeof(CUserCmd));
	return true;
}

void CPacketBuffer::Snapshot(CUserCmd* pCmd, bool bSendPacket)
{
	if (!pCmd || pCmd->command_number <= 0)
		return;

	auto& t = m_tCmds[pCmd->command_number % MULTIPLAYER_BACKUP];
	t.iCommandNumber = pCmd->command_number;
	t.iTickCount = pCmd->tick_count;
	t.vViewAngles = { pCmd->viewangles.x, pCmd->viewangles.y, pCmd->viewangles.z };
	t.flForwardMove = pCmd->forwardmove;
	t.flSideMove = pCmd->sidemove;
	t.flUpMove = pCmd->upmove;
	t.iButtons = pCmd->buttons;
	t.m_bChoked = !bSendPacket;

	if (bSendPacket)
	{
		m_iChokedRun = 0;
		m_iPendingSwingCmd = 0;
	}
	else
	{
		if (m_iChokedRun == 0)
			m_iRunStart = pCmd->command_number;
		m_iChokedRun++;
		m_iPendingSwingCmd = 0;
	}
}

const BufferedCmd_t* CPacketBuffer::Get(int iCommandNumber) const
{
	if (iCommandNumber <= 0)
		return nullptr;

	const auto& t = m_tCmds[iCommandNumber % MULTIPLAYER_BACKUP];
	return t.iCommandNumber == iCommandNumber ? &t : nullptr;
}

bool CPacketBuffer::PeekWantsChoke(CTFPlayer* pLocal) const
{
	if (!Vars::AutoPeek::Enabled.Value || !Vars::AutoPeek::FakePeek.Value || !m_bPeekPlaced)
		return false;
	if (!pLocal || pLocal->m_vecOrigin().DistTo2D(m_vPeekPivot) < 8.f)
		return false;
	if (m_bPeekCommitted || m_bPeekReturning)
		return false;
	if (G::Attacking == 1 || HasPendingMeleeSwing())
		return false;
	return true;
}

bool CPacketBuffer::MeleeWantsChoke(CTFPlayer* pLocal, CTFWeaponBase* pWeapon) const
{
	if (!Vars::Fakelag::MeleeSwingBuffer.Value || F::AntiCheatCompatibility.Active())
		return false;
	if (!pLocal || !pLocal->IsAlive() || !pWeapon || pWeapon->GetSlot() != SLOT_MELEE || pWeapon->GetWeaponID() == TF_WEAPON_KNIFE)
		return false;
	if (HasPendingMeleeSwing() || pWeapon->m_flSmackTime() > 0.f || G::Attacking == 1)
		return false;

	const int iCap = std::min(F::Ticks.m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - 2;
	return m_iChokedRun < iCap && I::ClientState->chokedcommands < iCap;
}

bool CPacketBuffer::CanMeleeBufferSwing(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, int& iSwingOffset) const
{
	iSwingOffset = 0;
	if (!Vars::Fakelag::MeleeSwingBuffer.Value || F::AntiCheatCompatibility.Active())
		return false;
	if (!pLocal || !pLocal->IsAlive() || !pWeapon || pWeapon->GetSlot() != SLOT_MELEE || pWeapon->GetWeaponID() == TF_WEAPON_KNIFE)
		return false;
	if (pWeapon->m_flSmackTime() > 0.f || !G::CanPrimaryAttack)
		return false;
	if (F::Ticks.m_bDoubletap || F::Ticks.m_bWarp || F::Ticks.m_bRecharge || F::Ticks.m_iShiftedTicks != F::Ticks.m_iShiftedGoal)
		return false;

	const float flSmackDelay = pWeapon->GetSmackDelay();
	if (flSmackDelay <= 0.f)
		return false;

	const int iSmackTicks = std::max(int(ceilf(flSmackDelay / TICK_INTERVAL)), 1);
	iSwingOffset = iSmackTicks + 1;
	if (m_iChokedRun < iSwingOffset || I::ClientState->chokedcommands < iSwingOffset)
		return false;

	const int iNowCmd = I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1;
	const int iInjectCmd = iNowCmd - iSwingOffset;
	if (iInjectCmd < m_iRunStart)
		return false;

	const float flPastCurTime = TICKS_TO_TIME(pLocal->m_nTickBase() - iSwingOffset);
	if (pWeapon->m_flNextPrimaryAttack() > flPastCurTime)
		return false;

	for (int i = m_iRunStart; i < iNowCmd; i++)
	{
		if (const auto* pBuf = Get(i))
		{
			if (pBuf->iButtons & IN_ATTACK)
				return false;
		}
	}

	return Get(iInjectCmd) != nullptr;
}

void CPacketBuffer::RequestMeleeSwing(int iInjectCommandNumber)
{
	m_iPendingSwingCmd = iInjectCommandNumber;
}

void CPacketBuffer::ApplyPendingMeleeSwing(int iReleaseCommandNumber)
{
	if (m_iPendingSwingCmd <= 0)
		return;

	const int iInjectCmd = m_iPendingSwingCmd;
	m_iPendingSwingCmd = 0;

	if (iInjectCmd < m_iRunStart || iInjectCmd >= iReleaseCommandNumber)
		return;

	PatchVerifiedCmd(iInjectCmd, [](CUserCmd* pCmd)
	{
		pCmd->buttons |= IN_ATTACK;
	});
}

void CPacketBuffer::RunPeek(CTFPlayer* pLocal, CUserCmd* pCmd, bool* pSendPacket)
{
	if (!pLocal || !pCmd || !pSendPacket)
		return;

	if (!Vars::AutoPeek::Enabled.Value || !Vars::AutoPeek::FakePeek.Value || !m_bPeekPlaced)
	{
		m_bPeekCommitted = m_bPeekReturning = m_bPeekRun = false;
		m_iPeekTicks = 0;
		return;
	}

	if (pLocal->m_vecOrigin().DistTo2D(m_vPeekPivot) < 8.f)
	{
		m_bPeekCommitted = m_bPeekReturning = m_bPeekRun = false;
		m_iPeekTicks = 0;
		return;
	}

	const bool bCommitAttack = G::Attacking == 1 || HasPendingMeleeSwing();
	if (bCommitAttack)
	{
		m_bPeekCommitted = true;
		m_bPeekReturning = false;
		m_iPeekTicks = 0;
		*pSendPacket = true;
	}
	else if (!m_bPeekCommitted && !m_bPeekReturning)
	{
		m_bPeekRun = true;
		const int iMaxChoke = std::min(F::Ticks.m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - 2;
		const bool bOverDist = pLocal->m_vecOrigin().DistTo2D(m_vPeekPivot) > Vars::AutoPeek::FakePeekWindow.Value;
		const bool bOverChoke = I::ClientState->chokedcommands >= iMaxChoke || m_iChokedRun >= iMaxChoke;
		const bool bBlocked = !CanWalkStraight(pLocal, m_vPeekPivot, pLocal->m_vecOrigin());
		if (bOverDist || bOverChoke || bBlocked)
			m_bPeekReturning = true;
	}

	if ((m_bPeekCommitted || m_bPeekReturning) && ++m_iPeekTicks > 66)
	{
		m_bPeekCommitted = m_bPeekReturning = m_bPeekRun = false;
		m_iPeekTicks = 0;
	}

	if (m_bPeekReturning && m_iPeekTicks == 1)
	{
		pCmd->forwardmove = pCmd->sidemove = pCmd->upmove = 0.f;
		pCmd->buttons &= ~(IN_DUCK | IN_JUMP | IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT);
		pCmd->viewangles = m_vPeekPivotAng;
		*pSendPacket = true;
	}

	if (m_bPeekCommitted && Vars::AutoPeek::WarpBack.Value && !F::AntiCheatCompatibility.Active())
	{
		F::Ticks.m_bWarp = true;
		F::Ticks.m_iShiftedGoal = 0;
	}

	if (m_bPeekCommitted && !bCommitAttack)
	{
		SDK::WalkTo(pCmd, pLocal, m_vPeekPivot);
		pCmd->buttons &= ~IN_JUMP;
		const int iMaxChoke = std::min(F::Ticks.m_iMaxUsrCmdProcessTicks, MAX_COMMANDS) - 2;
		if (Vars::AutoPeek::WarpBack.Value && !F::AntiCheatCompatibility.Active() && m_iChokedRun < iMaxChoke)
			*pSendPacket = false;
	}
}

void CPacketBuffer::DropChokedRun(int iRunStart, int iCommandNumber)
{
	for (int i = iRunStart; i < iCommandNumber; i++)
	{
		PatchVerifiedCmd(i, [this](CUserCmd* pCmd)
		{
			pCmd->forwardmove = pCmd->sidemove = pCmd->upmove = 0.f;
			pCmd->buttons &= ~(IN_DUCK | IN_JUMP | IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT);
			pCmd->viewangles = m_vPeekPivotAng;
		});
	}
}

void CPacketBuffer::Release(CUserCmd* pCmd, bool bSendPacket)
{
	if (!pCmd || !bSendPacket)
		return;

	if (m_iChokedRun <= 0)
	{
		m_bPeekRun = false;
		m_iPendingSwingCmd = 0;
		return;
	}

	if (m_bPeekRun && !m_bPeekCommitted)
	{
		DropChokedRun(m_iRunStart, pCmd->command_number);
		m_bPeekRun = false;
		m_iPendingSwingCmd = 0;
		return;
	}
	m_bPeekRun = false;

	ApplyPendingMeleeSwing(pCmd->command_number);

	if (!Vars::Fakelag::FakeDuck.Value || F::AntiCheatCompatibility.Active())
		return;

	for (int i = m_iRunStart; i < pCmd->command_number; i++)
	{
		PatchVerifiedCmd(i, [](CUserCmd* pEdit)
		{
			pEdit->buttons |= IN_DUCK;
		});
	}
}
