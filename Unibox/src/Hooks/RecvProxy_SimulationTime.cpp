#include "../SDK/SDK.h"
#include "../Features/NavBotV2/NavEngineV2.h"


static inline int GetNetworkBase(int nTick, int nEntity)
{
	int nEntityMod = nEntity % I::GlobalVars->nTimestampRandomizeWindow;
	int nBaseTick = I::GlobalVars->nTimestampNetworkingBase * int((nTick - nEntityMod) / I::GlobalVars->nTimestampNetworkingBase);
	return nBaseTick;
}

MAKE_HOOK(RecvProxy_SimulationTime, S::RecvProxy_SimulationTime(), void,
	const CRecvProxyData* pData, void* pStruct, void* pOut)
{
	DEBUG_RETURN(RecvProxy_SimulationTime, pData, pStruct, pOut);

	auto pEntity = reinterpret_cast<CBaseEntity*>(pStruct);
	if (!pEntity || !pEntity->IsPlayer() || pEntity->entindex() == I::EngineClient->GetLocalPlayer())
	{
		CALL_ORIGINAL(pData, pStruct, pOut);
		// Push notification: watched doors/movers report network state changes
		// here; the nav manager rejects non-watched entities via a bitset.
		if (pEntity && !pEntity->IsPlayer())
			F::NavEngineV2.NotifyEntityChanged(pEntity);
		return;
	}

	if (!pData->m_Value.m_Int) // fix setting invalid simtime every 100 ticks if choking
		return;

	int addt = pData->m_Value.m_Int;
	int t = GetNetworkBase(I::GlobalVars->tickcount, pEntity->entindex());
	t += addt;

	while (t < I::GlobalVars->tickcount - 127)
		t += 256;
	while (t > I::GlobalVars->tickcount + 127)
		t -= 256;

	pEntity->m_flSimulationTime() = TICKS_TO_TIME(t);
}

MAKE_HOOK(CBaseEntity_SetAbsOrigin, S::CBaseEntity_SetAbsOrigin(), void,
	void* rcx, const Vec3& vOrigin)
{
	DEBUG_RETURN(CBaseEntity_SetAbsOrigin, rcx, vOrigin);

	CALL_ORIGINAL(rcx, vOrigin);
	if (rcx)
		F::NavEngineV2.NotifyEntityChanged(reinterpret_cast<CBaseEntity*>(rcx));
}

MAKE_HOOK(CBaseEntity_SetAbsAngles, S::CBaseEntity_SetAbsAngles(), void,
	void* rcx, const Vec3& vAngles)
{
	DEBUG_RETURN(CBaseEntity_SetAbsAngles, rcx, vAngles);

	CALL_ORIGINAL(rcx, vAngles);
	if (rcx)
		F::NavEngineV2.NotifyEntityChanged(reinterpret_cast<CBaseEntity*>(rcx));
}

MAKE_HOOK(CCollisionProperty_SetCollisionBounds, S::CCollisionProperty_SetCollisionBounds(), void,
	void* rcx, const Vec3& mins, const Vec3& maxs)
{
	DEBUG_RETURN(CCollisionProperty_SetCollisionBounds, rcx, mins, maxs);

	CALL_ORIGINAL(rcx, mins, maxs);
	auto* pCollision = reinterpret_cast<CCollisionProperty*>(rcx);
	if (pCollision && pCollision->m_pOuter)
		F::NavEngineV2.NotifyEntityChanged(pCollision->m_pOuter, true);
}