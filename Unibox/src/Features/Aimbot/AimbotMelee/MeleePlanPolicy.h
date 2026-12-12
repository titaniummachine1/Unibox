#pragma once

#include <algorithm>
#include <array>
#include <cmath>

// TF2's positional backstab condition is strictly positive; the actual
// trace and the other two backstab dot tests are still required separately.
// The arrival-live check requires a real margin (>= 0.15): the strict > 0
// accepted grazes that flip into 40-dmg butterknifes when the foe turns.
constexpr bool TrickstabBehindLegal(float dot)
{
	return dot >= 0.15f;
}

constexpr bool MeleeNeedsHullFallback(float lineFraction)
{
	return lineFraction >= 1.f;
}

// A committed path's last generated command is the planned attack point.
constexpr bool TrickstabAutoAttackAllowed(bool committing, int commandsLeft)
{
	return !committing || commandsLeft <= 1;
}

// Early ChargeReach press step (command ticks after the swing). The charge machine counts
// ticks since the swing (iPressAt=2) and fires one tick later via Tracking->Aim, so the
// IN_ATTACK2 edge lands on C_3 - >=2 ticks clear of the post-swing cancel window. The warp
// plan simulates kEarlyChargePressStep+1 walk ticks then charge from kEarlyChargePressStep+1,
// so the simulated arrival matches the real press. Tick-count locked, never wall time.
constexpr int kEarlyChargePressStep = 3;

// Informational press step recorded on the warp commit (telemetry). Early matches the
// tick-count machine above; late presses just before the smack so the hit registers at the
// full 128 charge range with minimal movement.
constexpr int WarpChargePressStep(bool early, int smackTicks)
{
	return early ? kEarlyChargePressStep : (smackTicks <= 2 ? 1 : smackTicks - 1);
}

// Source forward/right axes for a world-space movement vector.
inline std::array<float, 2> MeleeWorldToCommand(float yawDegrees, float worldX, float worldY)
{
	const float radians = yawDegrees * 0.01745329251994329577f;
	const float c = std::cos(radians), s = std::sin(radians);
	return { std::clamp(worldX * c + worldY * s, -450.f, 450.f),
		std::clamp(worldX * s - worldY * c, -450.f, 450.f) };
}
