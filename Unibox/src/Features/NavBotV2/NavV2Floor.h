#pragma once
#include <cfloat>
#include <cmath>
#include "../../SDK/Definitions/Types.h"
#include <span>

// A supported, upright prop replaces the height of the floor in its oriented
// footprint. The walk graph and its portals stay intact, even across tile seams.
struct NavV2Floor_t
{
	Vector top;
	float cosYaw, sinYaw, halfX, halfY, minZ;
	bool operator==(const NavV2Floor_t&) const = default;

	bool Contains(const Vector& p) const
	{
		if (p.z < minZ || p.z >= top.z) return false;
		const float x = p.x - top.x, y = p.y - top.y;
		return std::fabs(x * cosYaw + y * sinYaw) <= halfX && std::fabs(y * cosYaw - x * sinYaw) <= halfY;
	}
};

inline float NavV2FloorHeight(const Vector& p, std::span<const NavV2Floor_t> floors)
{
	// Test every candidate against the original layer. Overlaps must never stack.
	float z = p.z;
	for (const auto& floor : floors)
		if (floor.top.z > z && floor.Contains(p)) z = floor.top.z;
	return z;
}
