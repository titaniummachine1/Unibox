#include "../SDK/SDK.h"
#include "../Features/Misc/AutoItem/AutoItem.h"

MAKE_HOOK(CGCItemPreviewStatusResponse_Run, S::CGCItemPreviewStatusResponse_Run(), bool,
	void* rcx, void* pPacket)
{
	DEBUG_RETURN(CGCItemPreviewStatusResponse_Run, rcx, pPacket);

	return F::AutoItem.OnRentStatus(pPacket) || CALL_ORIGINAL(rcx, pPacket);
}

MAKE_HOOK(CGCItemPreviewRequestResponse_Run, S::CGCItemPreviewRequestResponse_Run(), bool,
	void* rcx, void* pPacket)
{
	DEBUG_RETURN(CGCItemPreviewRequestResponse_Run, rcx, pPacket);

	return F::AutoItem.OnRentRequest(pPacket) || CALL_ORIGINAL(rcx, pPacket);
}
