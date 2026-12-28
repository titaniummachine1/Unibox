#include "../SDK/SDK.h"
#include "../Features/Misc/AutoParty/AutoParty.h"

MAKE_HOOK(CTFPartyClient_CanInvite, S::CTFPartyClient_CanInvite(), bool,
	CTFPartyClient* rcx, uint64_t uSteamId)
{
	DEBUG_RETURN(CTFPartyClient_CanInvite, rcx, uSteamId);
	if (rcx && rcx == I::TFPartyClient && F::AutoParty.AllowInvite(uSteamId)) return true;
	return CALL_ORIGINAL(rcx, uSteamId);
}
