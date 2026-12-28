#pragma once
#include "../../../SDK/Definitions/Types.h"

namespace Bsp
{
	template <typename Emit> void ForEachDisplacementTriangle(const std::vector<Vector>& grid, size_t size, Emit&& emit)
	{
		const auto add = [&](const Vector& a, const Vector& b, const Vector& c) { emit(a, b, c, (c - a).Cross(b - a)); };
		for (size_t y = 0; y + 1 < size; ++y)
		{
			for (size_t x = 0; x + 1 < size; ++x)
			{
				const size_t index = y * size + x;
				const Vector& base = grid[index];
				const Vector& up = grid[index + size];
				const Vector& right = grid[index + 1];
				const Vector& diag = grid[index + size + 1];
				if (index & 1)
				{
					add(base, up, right);
					add(right, up, diag);
				}
				else
				{
					add(base, up, diag);
					add(base, diag, right);
				}
			}
		}
	}
}
