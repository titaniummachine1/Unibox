#pragma once

#include <algorithm>
#include <cmath>

// The destination retains its command number, tick and non-movement buttons.
// Keep the original angles with the movement to avoid cumulative loss from
// rotating and clamping diagonal inputs on every roll.
template <typename Command>
inline void FakePeekCopyMovement(const Command& from, Command& to, int movementButtons)
{
	to.viewangles = from.viewangles;
	to.forwardmove = from.forwardmove;
	to.sidemove = from.sidemove;
	to.upmove = from.upmove;
	to.buttons = (to.buttons & ~movementButtons) | (from.buttons & movementButtons);
}

// Source's yaw-only forward/right basis is (cos,sin) / (sin,-cos).
inline bool FakePeekProjectMovement(float yaw, float worldX, float worldY, float& forward, float& side)
{
	if (!std::isfinite(yaw) || !std::isfinite(worldX) || !std::isfinite(worldY))
		return false;
	constexpr float degreesToRadians = 0.01745329251994329577f;
	const float radians = yaw * degreesToRadians;
	const float c = std::cos(radians), s = std::sin(radians);
	forward = std::clamp(worldX * c + worldY * s, -450.f, 450.f);
	side = std::clamp(worldX * s - worldY * c, -450.f, 450.f);
	return std::isfinite(forward) && std::isfinite(side);
}
