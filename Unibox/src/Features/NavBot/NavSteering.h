#pragma once
#include <cfloat>
#include "../../SDK/Definitions/Types.h"
#include "TFConstants.h"
#include <algorithm>
#include <cmath>
#include <boost/math/tools/quartic_roots.hpp>

namespace NavSteering
{
	inline Vector GroundVelocity(Vector velocity, float friction, float stopSpeed, float dt)
	{
		velocity.z = 0.f;
		const float speed = velocity.Length2D();
		if (speed < 0.1f)
			return velocity;
		const float drop = std::max(speed, stopSpeed) * friction * dt;
		return velocity * (std::max(0.f, speed - drop) / speed);
	}

	inline Vector FrictionVelocity3D(Vector velocity, float friction, float stopSpeed, float dt)
	{
		const float speed = velocity.Length();
		if (speed < 0.1f)
			return velocity;
		const float drop = std::max(speed, stopSpeed) * friction * dt;
		return velocity * (std::max(0.f, speed - drop) / speed);
	}

	// Invert the ground acceleration step for a stationary arrival. Below the
	// low-speed assist threshold, coasting is safer than reversing direction.
	inline float BrakeInput(float speed, float maxWish, float accel, float surface, float friction, float dt)
	{
		const float factor = accel * surface * dt;
		if (!(speed >= 1.f && maxWish > 0.f && factor > 0.f))
			return 0.f;
		const float wish = std::min(maxWish, speed / factor);
		return wish * accel >= 100.f * friction ? wish : 0.f;
	}

	// Closed-form ballistic takeoff lead distance from the landing lip.
	// Uses live horizontal velocity projected toward the landing (never maxspeed)
	// so the rising edge clears the obstacle height before the front hull face
	// touches the lip. Clamps the early margin to the pre-apex half-window so
	// contact always falls in [t_up, t_apex] even at slow speeds or near max reach.
	inline float JumpLead(const Vector& origin, const Vector& landing, const Vector& velocity)
	{
		const float riseRaw = std::max(0.f, landing.z - origin.z);
		const float rise = riseRaw > TFGame::JUMP_APEX
			? std::max(0.f, riseRaw - TFGame::DUCK_LIFT) : riseRaw;
		const float disc = TFGame::JUMP_SPEED * TFGame::JUMP_SPEED - 2.f * TFGame::GRAVITY * rise;
		const float halfWindow = std::sqrt(std::max(0.f, disc)) / TFGame::GRAVITY;
		const float time = TFGame::JUMP_SPEED / TFGame::GRAVITY - halfWindow;
		const Vector dir = (landing - origin).To2D();
		const float len = dir.Length2D();
		const float speedToward = len > 1.f ? std::max(0.f, velocity.To2D().Dot(dir / len)) : 0.f;
		const float margin = std::min(TFGame::TAKEOFF_EARLY_MARGIN, speedToward * halfWindow);
		return TFGame::HULL_HALF_WIDTH + speedToward * time + margin;
	}

	// Only two consecutive samples of the same local point describe its motion.
	inline Vector AnchorVelocity(const Vector& displacement, float dt)
	{
		if (!(dt > 0.f) || !(displacement.Length2DSqr() <= 3500.f * 3500.f * dt * dt))
			return {};
		return displacement.To2D() / dt;
	}

	// Source adds u * clamp(cap - velocity.dot(u), 0, gain). Choose the
	// input u that turns the resulting horizontal velocity nearest the goal.
	// Base velocity contributes to travel, but not to the acceleration cap.
	inline Vector Align(const Vector& delta, const Vector& velocity, float gain, float cap, const Vector& base = {})
	{
		const float length = delta.Length2D();
		if (!(length > 0.f) || !std::isfinite(length))
			return {};
		const Vector forward = delta.To2D() / length;
		const Vector side = { -forward.y, forward.x, 0.f };
		const Vector drift = (velocity + base).To2D();
		const float x = drift.Dot(forward), y = drift.Dot(side);
		if (velocity.Length2DSqr() == 0.f)
			gain = std::min(gain, cap);
		if (!(gain > 0.f) || !std::isfinite(gain) || !std::isfinite(cap) || !std::isfinite(x) || !std::isfinite(y))
			return forward;

		// With full gain, the best heading is either on the positive goal ray
		// or at a tangent to the acceleration circle. Check the cap before use.
		Vector wish, alternate;
		const float remaining = (gain - std::abs(y)) * (gain + std::abs(y));
		const float along = std::sqrt(std::max(0.f, remaining));
		if (remaining >= 0.f && x + along > 0.f)
		{
			wish = (forward * along - side * y) / gain;
			alternate = (-forward * along - side * y) / gain;
		}
		else
		{
			const float speed = drift.Length2D();
			if (!(speed > 0.f))
				return forward;
			const Vector axis = drift / speed;
			const Vector normal = { -axis.y, axis.x, 0.f };
			const float back = std::min(gain / speed, 1.f);
			// A tangent through zero has no heading. Approach it from the turning side.
			const float turn = std::sqrt(std::max(FLT_EPSILON, 1.f - back * back));
			wish = normal * (y > 0.f ? -turn : turn) - axis * back;
			alternate = normal * (y > 0.f ? turn : -turn) - axis * back;
		}
		if (velocity.Dot(wish) + gain <= cap || (y == 0.f && x > 0.f))
			return wish;

		// Clipped branch, in axes parallel and perpendicular to player velocity.
		// q = (dx,dy) + (w - v*cos(theta)) * (cos(theta),sin(theta)).
		// Test the arc endpoints, intersections with the goal ray and angular
		// extrema. t = tan(theta/2) makes both conditions quartic in t.
		const double v = std::hypot(double(velocity.x), double(velocity.y));
		if (v == 0.0)
			return wish;
		const Vector axis = velocity.To2D() / float(v);
		const Vector normal = { -axis.y, axis.x, 0.f };
		const double dx = drift.Dot(axis), dy = drift.Dot(normal), w = cap;
		const double a = forward.Dot(axis), b = forward.Dot(normal);
		double best = -2.0;
		auto consider = [&](const Vector& u)
		{
			const Vector q = drift + u * std::clamp(cap - velocity.Dot(u), 0.f, gain);
			const double speed = std::hypot(double(q.x), double(q.y));
			if (speed <= 1e-6)
				return;
			const double score = (double(q.x) * forward.x + double(q.y) * forward.y) / speed;
			if (score > best)
			{
				best = score;
				wish = u;
			}
		};
		consider(wish);
		consider(alternate);
		consider(forward);
		consider(-axis); // t = infinity
		const float c = float(std::clamp((w - gain) / v, -1.0, 1.0));
		const float s = std::sqrt(std::max(0.f, 1.f - c * c));
		consider(axis * c + normal * s);
		consider(axis * c - normal * s);
		consider(axis);
		auto roots = [&](double p4, double p3, double p2, double p1, double p0)
		{
			for (double t : boost::math::tools::quartic_roots(p4, p3, p2, p1, p0))
			{
				if (!std::isfinite(t))
					continue;
				const double den = 1.0 + t * t;
				consider(axis * float((1.0 - t * t) / den) + normal * float(2.0 * t / den));
			}
		};
		const double cross = a * dy - b * dx;
		roots(cross + b * (w + v), 2 * a * (w + v), 2 * (cross - b * v),
			2 * a * (w - v), cross - b * (w - v)); // cross(goal, q) = 0
		if (best < 1.0 - 1e-7)
			roots((w + v) * (w + v - dx), 2 * dy * (w + 2 * v), 6 * v * dx - 2 * v * v + 2 * w * w,
				2 * dy * (w - 2 * v), (w - v) * (w - v + dx)); // cross(q, dq/dtheta) = 0
		return wish;
	}

	// 3D equivalent of Align for WaterMove and FullNoClipMove. The target ray
	// and 3D drift span a 2D plane, so solving in that orthonormal basis yields
	// the exact 3D unit wish direction.
	inline Vector Align3D(const Vector& delta, const Vector& velocity, float gain, float cap, const Vector& base = {})
	{
		const float length = delta.Length();
		if (!(length > 0.f) || !std::isfinite(length))
			return {};
		const Vector forward = delta / length;
		const Vector drift = velocity + base;
		const float x = drift.Dot(forward);
		const Vector lateral = drift - forward * x;
		const float y = lateral.Length();
		Vector side;
		if (y > 1e-6f)
			side = lateral / y;
		else if (std::fabs(forward.z) < 0.9f)
			side = Vector(-forward.y, forward.x, 0.f).Normalized();
		else
			side = Vector(0.f, -forward.z, forward.y).Normalized();

		Vector u2;
		if (cap >= FLT_MAX * 0.5f)
			u2 = Align({ 1.f, 0.f, 0.f }, { x, y, 0.f }, gain, FLT_MAX);
		else
		{
			const float vx = velocity.Dot(forward);
			const float vy = velocity.Dot(side);
			u2 = Align({ 1.f, 0.f, 0.f }, { vx, vy, 0.f }, gain, cap, { x - vx, y - vy, 0.f });
		}
		const Vector wish = forward * u2.x + side * u2.y;
		if (!std::isfinite(wish.x) || !std::isfinite(wish.y) || !std::isfinite(wish.z))
			return forward;
		return wish;
	}
}
