#pragma once
#include "../../../SDK/SDK.h"

struct BufferedCmd_t
{
	int iCommandNumber = 0;
	int iTickCount = 0;
	Vec3 vViewAngles = {};
	float flForwardMove = 0.f;
	float flSideMove = 0.f;
	float flUpMove = 0.f;
	int iButtons = 0;
	bool m_bChoked = false;
};

class CPacketBuffer
{
private:
	BufferedCmd_t m_tCmds[MULTIPLAYER_BACKUP] = {};
	int m_iChokedRun = 0;
	int m_iRunStart = 0;
	int m_iPendingSwingCmd = 0;

	void DropChokedRun(int iRunStart, int iCommandNumber);
	void ApplyPendingMeleeSwing(int iReleaseCommandNumber);

public:
	bool m_bPeekPlaced = false;
	Vec3 m_vPeekPivot = {};
	Vec3 m_vPeekPivotAng = {};
	bool m_bPeekCommitted = false;
	bool m_bPeekReturning = false;
	bool m_bPeekRun = false;
	int m_iPeekTicks = 0;

	bool PeekWantsChoke(CTFPlayer* pLocal) const;
	bool MeleeWantsChoke(CTFPlayer* pLocal, CTFWeaponBase* pWeapon) const;
	bool CanMeleeBufferSwing(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, int& iSwingOffset) const;
	void RequestMeleeSwing(int iInjectCommandNumber);
	bool HasPendingMeleeSwing() const { return m_iPendingSwingCmd > 0; }
	bool ShouldWarpBack() const { return m_bPeekCommitted && Vars::AutoPeek::FakePeek.Value && Vars::AutoPeek::WarpBack.Value; }
	int GetChokedRun() const { return m_iChokedRun; }

	void Snapshot(CUserCmd* pCmd, bool bSendPacket);
	void RunPeek(CTFPlayer* pLocal, CUserCmd* pCmd, bool* pSendPacket);
	void Release(CUserCmd* pCmd, bool bSendPacket);
	const BufferedCmd_t* Get(int iCommandNumber) const;
};

ADD_FEATURE(CPacketBuffer, PacketBuffer);
