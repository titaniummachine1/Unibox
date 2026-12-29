#include "../SDK/SDK.h"
#include "../Features/NavBotV2/NavEngineV2.h"

MAKE_HOOK(CBaseEntity_NotifyShouldTransmit, S::CBaseEntity_NotifyShouldTransmit(), void,
	IClientNetworkable* networkable, ShouldTransmitState_t state)
{
	DEBUG_RETURN(CBaseEntity_NotifyShouldTransmit, networkable, state);
	const int index = networkable->entindex();
	const auto* unknown = networkable->GetIClientUnknown();
	const uint32_t handle = unknown ? uint32_t(unknown->GetRefEHandle().ToInt()) : 0;
	CALL_ORIGINAL(networkable, state);
	if (!G::Unload)
	{
		CNavEngineV2::PublishDoorLifecycle(index, handle, CNavEngineV2::kDoorLifecycleWake);
		CNavEngineV2::PublishAttachedLifecycle(index, handle);
	}
}

MAKE_HOOK(CBaseEntity_Release, S::CBaseEntity_Release(), void,
	IClientNetworkable* networkable)
{
	DEBUG_RETURN(CBaseEntity_Release, networkable);
	const int index = networkable->entindex();
	const auto* unknown = networkable->GetIClientUnknown();
	const uint32_t handle = unknown ? uint32_t(unknown->GetRefEHandle().ToInt()) : 0;
	if (!G::Unload)
		CNavEngineV2::PublishDoorLifecycle(index, handle, CNavEngineV2::kDoorLifecycleRemoved);
	CALL_ORIGINAL(networkable);
	if (!G::Unload)
	{
		CNavEngineV2::PublishDoorLifecycle(index, handle, CNavEngineV2::kDoorLifecycleReleased);
		CNavEngineV2::PublishAttachedLifecycle(index, handle);
	}
}
