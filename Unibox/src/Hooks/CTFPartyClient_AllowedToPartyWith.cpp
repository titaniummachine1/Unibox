#include "../SDK/SDK.h"
#include "../Features/Misc/AutoParty/AutoParty.h"

MAKE_HOOK(CTFPartyClient_AllowedToPartyWith, S::CTFPartyClient_AllowedToPartyWith(), bool,
	CTFPartyClient* rcx, uint64_t uSteamId)
{
	DEBUG_RETURN(CTFPartyClient_AllowedToPartyWith, rcx, uSteamId);
	if (rcx && rcx == I::TFPartyClient && F::AutoParty.AllowPartyWith(uSteamId)) return true;
	return CALL_ORIGINAL(rcx, uSteamId);
}
