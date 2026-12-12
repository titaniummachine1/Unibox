#include "../SDK/SDK.h"
#include "../Utils/Profiler/Profiler.h"

#include "../Features/Visuals/Visuals.h"

MAKE_HOOK(CClientModeShared_OverrideView, U::Memory.GetVirtual(I::ClientModeShared, 16), void,
	void* rcx, CViewSetup* pView)
{
	DEBUG_RETURN(CClientModeShared_OverrideView, rcx, pView);

#ifndef TEXTMODE
	PERF_SCOPE("Hook.OverrideView");
	// The incoming view contains CalcView's smoothed eye origin, before
	// the native third-person camera applies its offset.
	const Vec3 vEyeOrigin = pView ? pView->origin : Vec3{};
	{
		PERF_ENGINE_SCOPE("Engine.OverrideView");
		CALL_ORIGINAL(rcx, pView);
	}

	if (auto pLocal = H::Entities.GetLocal(); pLocal && pView)
	{
		{ PERF_SCOPE("Visuals.FOV"); F::Visuals.FOV(pLocal, pView); }
		{ PERF_SCOPE("Visuals.ThirdPerson"); F::Visuals.ThirdPerson(pLocal, pView, vEyeOrigin); }
	}
#endif
}
