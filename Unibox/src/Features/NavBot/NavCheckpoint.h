#pragma once
#include <cfloat>
#include "../../SDK/Definitions/Types.h"
#include "TFConstants.h"

namespace NavCheckpoint
{
	// A vertical gate, perpendicular to the incoming ground segment. Only the
	// intersection has to be inside it, so a fast tick can clear several gates.
	inline constexpr float HalfWidth = TFGame::HULL_HALF_WIDTH;
	inline constexpr float HalfHeight = TFGame::STEP_HEIGHT * 2.f;

	inline bool Crossed(const Vector& previous, const Vector& center, Vector& from, const Vector& to)
	{
		const Vector normal = (center - previous).To2D();
		const float end = (to - center).Dot(normal);
		if (end < 0.f) return false;
		// A coincident anchor has no plane (e.g. a route starting on a lip).
		if (normal.LengthSqr() < 0.01f)
			return to.DistTo2DSqr(center) <= HalfWidth * HalfWidth && std::fabs(to.z - center.z) <= HalfHeight;
		const float start = (from - center).Dot(normal);
		if (start > 0.f || end <= start) return false;
		const Vector hit = from + (to - from) * (-start / (end - start));
		if (hit.DistTo2DSqr(center) > HalfWidth * HalfWidth || std::fabs(hit.z - center.z) > HalfHeight)
			return false;
		from = hit; // Later checkpoints may only consume the remainder of this tick.
		return true;
	}

	inline Vector Aim(const Vector& previous, const Vector& center, const Vector& origin)
	{
		const Vector normal = (center - previous).Normalized2D();
		const float ahead = (origin - center).Dot(normal);
		// After a miss, re-enter from the approach side. Otherwise aim a short
		// distance through the gate to avoid braking on its near side.
		if (ahead > 0.f || (ahead == 0.f && origin.DistTo2DSqr(center) > HalfWidth * HalfWidth))
			return center - normal * 8.f;
		return center + normal * 8.f;
	}

	inline Vector CorrectDrift(const Vector& origin, const Vector& coast, const Vector& target,
		float dt, float acceleration)
	{
		const Vector direction = (target - origin).Normalized2D();
		const Vector drift = (coast - origin).To2D();
		const Vector lateral = drift - direction * drift.Dot(direction);
		// Cancel sideways coast and its braking distance (v^2 / 2a). Keep
		// forward momentum through the plane, even if coast is already beyond it.
		const float denom = 2.f * acceleration * dt * dt;
		return target - lateral * (1.f + (denom > 0.f ? lateral.Length2D() / denom : 0.f));
	}
}
