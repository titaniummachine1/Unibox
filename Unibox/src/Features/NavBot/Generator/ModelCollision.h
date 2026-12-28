#pragma once
#include "../../../SDK/Definitions/Types.h"
#include <cstdint>

namespace Bsp
{
	inline constexpr size_t STUDIO_HULL_MINS = 104;
	inline constexpr size_t STUDIO_HULL_MAXS = 116;
	inline constexpr size_t STUDIO_CONTENTS = 332;

	struct ConvexMesh
	{
		std::vector<Vector> vertices{};
		std::vector<std::array<uint16_t, 3>> triangles{};
	};

	struct ModelHeader
	{
		Vector hullMins{};
		Vector hullMaxs{};
		int contents{ 0 };
	};

	bool ReadModelHeader(const std::vector<uint8_t>& file, ModelHeader& out);
	std::vector<ConvexMesh> ReadModelCollision(const std::vector<uint8_t>& file);
}
