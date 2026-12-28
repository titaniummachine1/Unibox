#pragma once
#include "BspFile.h"
#include <functional>

namespace NavGen
{
	enum class SolidKind : uint8_t
	{
		Blocking,
		Support,
		Deadly,
		Objective
	};

	struct Solid
	{
		uint32_t firstPlane = 0;
		uint32_t planeCount = 0;
		Vector mins{};
		Vector maxs{};
		SolidKind kind = SolidKind::Blocking;
	};

	struct Scene
	{
		std::vector<Bsp::Plane> planes{};
		std::vector<Solid> solids{};
		std::vector<Vector> seeds{};
		Vector mins{};
		Vector maxs{};
		size_t missingModels = 0;

		void AddBox(const Vector& mins, const Vector& maxs, SolidKind kind = SolidKind::Blocking);
		void AddConvex(const std::vector<Vector>& vertices, const std::vector<std::array<uint16_t, 3>>& triangles, SolidKind kind = SolidKind::Blocking);
		void AddPlanes(const std::vector<Bsp::Plane>& sides, const Vector& mins, const Vector& maxs, SolidKind kind);
	};

	using ReadFile = std::function<bool(const std::string& path, std::vector<uint8_t>& out)>;

	bool BuildScene(const uint8_t* file, size_t fileSize, const ReadFile& readFile, Scene& out);
}
