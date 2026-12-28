#pragma once
#include "NavScene.h"
#include <array>
#include <atomic>

namespace NavGen
{
	inline constexpr float CELL_SIZE = 8.0f;
	inline constexpr float MAX_JUMP_HEIGHT = 72.0f;
	inline constexpr float MAX_DROP_HEIGHT = 1000.0f;

	struct Options
	{
		unsigned threads = 1;
		const std::atomic_bool* cancel = nullptr;
	};

	struct Area
	{
		Vector nwCorner{};
		Vector seCorner{};
		float neZ = 0.0f;
		float swZ = 0.0f;
		bool crouch = false;
		bool moving = false;
		bool objective = false;
		std::array<std::vector<uint32_t>, 4> connections{};
		std::vector<Vector> cover{};
	};

	unsigned WorkerCount();
	bool Generate(const Scene& scene, const Options& options, std::vector<Area>& out);
}
