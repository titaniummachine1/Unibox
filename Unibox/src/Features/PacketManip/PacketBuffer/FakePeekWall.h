#pragma once

#include <cmath>

struct FakePeekDirection2D
{
	float x = 0.f;
	float y = 0.f;
};

// The Lua prototype projects a glancing approach onto the wall and restarts
// its simulation, but stops on a near-head-on impact. This only calculates
// a direction using a wall's horizontal normal: the caller must still
// distinguish slopes and simulate collision-aware movement.
inline bool FakePeekAlignWall(const FakePeekDirection2D& wish, const FakePeekDirection2D& normal,
	FakePeekDirection2D& aligned)
{
	const float wishLength = std::hypot(wish.x, wish.y);
	const float normalLength = std::hypot(normal.x, normal.y);
	if (!std::isfinite(wishLength) || !std::isfinite(normalLength) || wishLength < 1e-5f || normalLength < 1e-5f)
		return false;

	const float wx = wish.x / wishLength, wy = wish.y / wishLength;
	const float nx = normal.x / normalLength, ny = normal.y / normalLength;
	const float dot = wx * nx + wy * ny;
	constexpr float cos50Degrees = 0.64278761f;
	if (std::fabs(dot) > cos50Degrees)
		return false;

	const float tx = wx - nx * dot, ty = wy - ny * dot;
	const float length = std::hypot(tx, ty);
	if (!std::isfinite(length) || length < 1e-5f)
		return false;
	aligned = { tx / length, ty / length };
	return true;
}
