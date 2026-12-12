#pragma once
#include "../../../SDK/SDK.h"
#include <span>

namespace Vars::Aimbot::Melee
{
	CVar(TrickstabPathColor, "Trickstab path color", Color_t(0, 220, 255), VISUAL);
	CVar(WarpDraw, "Auto warp preview", false, VISUAL);
	CVar(WarpInRangeColor, "Warp in range", Color_t(40, 255, 70), VISUAL);
	CVar(WarpOutOfRangeColor, "Warp out of range", Color_t(255, 60, 60), VISUAL);
}

namespace MeleePreview
{
	inline std::vector<DrawLine_t> Trickstab;
	inline std::vector<DrawLine_t> Warp;

	inline void AddPath(std::vector<DrawLine_t>& vLines, std::span<const Vec3> vPath, float flUntil, Color_t tColor)
	{
		for (size_t i = 0; i < vPath.size(); ++i)
		{
			const Vec3& vPoint = vPath[i];
			if (i)
				vLines.emplace_back(std::pair{ vPath[i - 1], vPoint }, flUntil, tColor, true);
			vLines.emplace_back(std::pair{ vPoint, vPoint + Vec3(0, 0, 4) }, flUntil, tColor, true);
		}
	}

	// Immediate mode: the previews exist for exactly one tick, so what you see is the
	// path the planner decided THIS tick. Appending across ticks (the old behaviour)
	// drew three or four overlapping plans at once, which is the smear that made the
	// trickstab and warp previews unreadable. Called once per tick, before the
	// producers run, from CreateMove.
	inline void Tick()
	{
		Trickstab.clear();
		Warp.clear();
	}
}
