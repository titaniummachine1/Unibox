#pragma once
#include "../../../SDK/Definitions/Types.h"
#include <cstdint>
#include <string_view>
#include <utility>

namespace Bsp
{
	struct Plane
	{
		Vector normal{ 0.0f, 0.0f, 1.0f };
		float dist{ 0.0f };
	};

	struct Brush
	{
		int firstSide;
		int numSides;
		int contents;
		bool box;
	};

	struct Side
	{
		int plane;
		uint16_t surface;
		bool bevel;
	};

	struct Model
	{
		Vector mins{};
		Vector maxs{};
		int headNode{ 0 };
	};

	struct DisplacementGrid
	{
		static constexpr int NO_HULL_COLLISION = 0x4;

		std::vector<Vector> points{};
		size_t size{ 0 };
		int flags{ 0 };
		int contents{ 0 };
	};

	struct StaticProp
	{
		Vector origin{};
		Vector angles{};
		std::string model{};
		int solid{ 0 };
	};

	struct EntityKeys
	{
		std::vector<std::pair<std::string, std::string>> pairs{};

		const std::string* Find(std::string_view key) const;
		std::string_view Get(std::string_view key) const;
		int GetInt(std::string_view key, int fallback = 0) const;
		float GetFloat(std::string_view key, float fallback = 0.0f) const;
		Vector GetVector(std::string_view key) const;
		int GetModel(size_t modelCount) const;
	};

	struct FileData
	{
		std::vector<Plane> planes{};
		std::vector<Brush> brushes{};
		std::vector<Side> sides{};
		std::vector<uint32_t> surfaceFlags{};
		std::vector<DisplacementGrid> displacements{};
		std::vector<Model> models{};
		std::vector<EntityKeys> entities{};
		std::vector<StaticProp> staticProps{};

		std::vector<int> ModelBrushes(size_t model) const;

		struct Leaf
		{
			uint16_t firstBrush;
			uint16_t brushCount;
		};
		std::vector<std::pair<int, int>> nodes{};
		std::vector<Leaf> leafs{};
		std::vector<uint16_t> leafBrushes{};
	};

	bool LzmaDecompress(const uint8_t* src, size_t srcLen, const uint8_t props[5], uint8_t* dst, size_t dstLen);
	bool ReadFileData(const uint8_t* file, size_t fileSize, FileData& out);
}
