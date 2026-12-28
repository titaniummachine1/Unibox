#include "ModelCollision.h"

#include <cstring>
#include <cmath>
#include <optional>
#include <unordered_map>

namespace Bsp
{
	namespace
	{
		constexpr float UNITS_PER_METER = 1.0f / 0.0254f;
		constexpr uint32_t STUDIO_IDENT = 0x54534449;
		constexpr uint32_t COLLISION_IDENT = 0x59485056;
		constexpr size_t SURFACE_HEADER_SIZE = 28;
		constexpr size_t SURFACE_TREE_OFFSET = 32;
		constexpr size_t MAX_TREE_NODES = 1u << 16;

		template <typename T> std::optional<T> ReadAt(const std::vector<uint8_t>& file, size_t offset)
		{
			if (offset > file.size() || sizeof(T) > file.size() - offset)
				return std::nullopt;
			T value;
			std::memcpy(&value, file.data() + offset, sizeof(T));
			return value;
		}

		struct TreeNode
		{
			int32_t rightOffset;
			int32_t ledgeOffset;
			float center[3];
			float radius;
			uint8_t boxSizes[4];
		};
		static_assert(sizeof(TreeNode) == 28, "ledge tree node layout");

		struct Ledge
		{
			int32_t pointOffset;
			int32_t clientData;
			uint32_t flags;
			int16_t triangleCount;
			int16_t unused;
		};
		static_assert(sizeof(Ledge) == 16, "ledge layout");

		struct LedgeTriangle
		{
			uint32_t flags;
			uint32_t edges[3];
		};
		static_assert(sizeof(LedgeTriangle) == 16, "ledge triangle layout");

		struct LedgePoint
		{
			float x, y, z, w;
		};

		void ReadLedge(const std::vector<uint8_t>& file, size_t offset, std::vector<ConvexMesh>& out)
		{
			const auto ledge = ReadAt<Ledge>(file, offset);
			if (!ledge || ledge->triangleCount <= 0)
				return;
			ConvexMesh mesh;
			std::unordered_map<uint32_t, uint16_t> indices;
			const size_t points = offset + static_cast<size_t>(static_cast<int64_t>(ledge->pointOffset));
			for (int i = 0; i < ledge->triangleCount; ++i)
			{
				const auto triangle = ReadAt<LedgeTriangle>(file, offset + sizeof(Ledge) + static_cast<size_t>(i) * sizeof(LedgeTriangle));
				if (!triangle)
					return;
				std::array<uint16_t, 3> corners{};
				for (size_t corner = 0; corner < 3; ++corner)
				{
					const uint32_t index = triangle->edges[corner] & 0xFFFFu;
					const auto [it, isNew] = indices.try_emplace(index, static_cast<uint16_t>(mesh.vertices.size()));
					corners[corner] = it->second;
					if (!isNew)
						continue;
					const auto point = ReadAt<LedgePoint>(file, points + index * sizeof(LedgePoint));
					if (!point)
						return;
					if (!std::isfinite(point->x) || !std::isfinite(point->y) || !std::isfinite(point->z)) return;
					mesh.vertices.emplace_back(point->x * UNITS_PER_METER, point->z * UNITS_PER_METER, -point->y * UNITS_PER_METER);
				}
				mesh.triangles.push_back(corners);
			}
			out.push_back(std::move(mesh));
		}
	}

	bool ReadModelHeader(const std::vector<uint8_t>& file, ModelHeader& out)
	{
		const auto ident = ReadAt<uint32_t>(file, 0);
		const auto version = ReadAt<int32_t>(file, 4);
		const auto length = ReadAt<int32_t>(file, 76);
		const auto mins = ReadAt<std::array<float, 3>>(file, STUDIO_HULL_MINS);
		const auto maxs = ReadAt<std::array<float, 3>>(file, STUDIO_HULL_MAXS);
		const auto contents = ReadAt<int32_t>(file, STUDIO_CONTENTS);
		// SDK Render/Studio.h: STUDIO_VERSION 48, length at byte 76.
		if (!ident || *ident != STUDIO_IDENT || !version || *version != 48 || !length
			|| *length < static_cast<int>(STUDIO_CONTENTS + sizeof(int32_t)) || static_cast<size_t>(*length) > file.size()
			|| !mins || !maxs || !contents)
			return false;
		for (size_t i = 0; i < 3; ++i)
			if (!std::isfinite((*mins)[i]) || !std::isfinite((*maxs)[i]) || (*mins)[i] > (*maxs)[i]) return false;
		out = { Vector((*mins)[0], (*mins)[1], (*mins)[2]), Vector((*maxs)[0], (*maxs)[1], (*maxs)[2]), *contents };
		return true;
	}

	std::vector<ConvexMesh> ReadModelCollision(const std::vector<uint8_t>& file)
	{
		std::vector<ConvexMesh> out;
		const auto headerSize = ReadAt<int32_t>(file, 0);
		const auto solidCount = ReadAt<int32_t>(file, 8);
		if (!headerSize || !solidCount || *headerSize < 16 || *solidCount < 1)
			return out;

		const size_t solid = static_cast<size_t>(*headerSize) + 4;
		const auto ident = ReadAt<uint32_t>(file, solid);
		const auto type = ReadAt<uint16_t>(file, solid + 6);
		if (!ident || *ident != COLLISION_IDENT || !type || *type != 0)
			return out;

		const size_t surface = solid + SURFACE_HEADER_SIZE;
		const auto tree = ReadAt<int32_t>(file, surface + SURFACE_TREE_OFFSET);
		if (!tree)
			return out;
		std::vector<size_t> stack{ surface + static_cast<size_t>(static_cast<int64_t>(*tree)) };
		for (size_t visited = 0; !stack.empty() && visited < MAX_TREE_NODES; ++visited)
		{
			const size_t offset = stack.back();
			stack.pop_back();
			const auto node = ReadAt<TreeNode>(file, offset);
			if (!node)
				return {};
			if (node->rightOffset == 0)
			{
				ReadLedge(file, offset + static_cast<size_t>(static_cast<int64_t>(node->ledgeOffset)), out);
				continue;
			}
			stack.push_back(offset + static_cast<size_t>(static_cast<int64_t>(node->rightOffset)));
			stack.push_back(offset + sizeof(TreeNode));
		}
		return out;
	}
}
