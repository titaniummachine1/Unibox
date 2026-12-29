#pragma once
#include "NavEngine.h"

// Advanced control for callers that continuously steer toward a moving or
// rapidly changing destination.
//
// Default CNavEngine::NavTo uses shrinking-circle hysteresis: destination reuse
// starts at 96hu and shrinks to 2hu over 2s. Spamming the same/nearly same
// target stays cheap, while a fast mover crosses the circle and replans.
//
// NavPathOptions::NavTo allows per-call or persistent tuning:
//   - flReuseScale multiplies the shrinking-circle radius. 1 = default,
//     0.25 = replan after ~24hu immediately / tighter over time, 0 = no radius
//     reuse (only an exact same position is reused unless bForceRepath).
//   - bForceRepath bypasses pending/active destination reuse for this call.
//   - flReuseScale < 0 uses the persistent scale from SetReuseScale().
namespace NavPathOptions
{
	void SetReuseScale(float flScale);
	float GetReuseScale();
	bool NavTo(const Vector& vDestination,
		PriorityListEnum::PriorityListEnum ePriority = PriorityListEnum::Forced,
		bool bShouldRepath = true,
		bool bIgnoreTraces = false,
		bool bForceRepath = false,
		float flReuseScale = -1.f);
}
