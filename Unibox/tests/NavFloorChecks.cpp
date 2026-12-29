#include "../src/Features/NavBotV2/NavV2Floor.h"
#include <cstdio>
#include <cstdlib>

static int checks;
#define CHECK(test) do { if (!(test)) { std::fprintf(stderr, "failed at line %d\n", __LINE__); std::exit(1); } ++checks; } while (false)

int main()
{
	const NavV2Floor_t plate{ {-6016, 1348, 103.18f}, 1, 0, 101.637f, 101.637f, 85.18f };
	const NavV2Floor_t floors[] = { plate };
	const Vector mid{ -6016, 1348, 100 };
	CHECK(NavV2FloorHeight(mid, floors) == plate.top.z);
	CHECK(NavV2FloorHeight(mid, {}) == mid.z);
	CHECK(NavV2FloorHeight({mid.x, mid.y, -96}, floors) == -96);
	CHECK(NavV2FloorHeight({mid.x, mid.y, 104}, floors) == 104);
	CHECK(NavV2FloorHeight({mid.x + 102, mid.y, 100}, floors) == 100);
	CHECK(NavV2FloorHeight({mid.x, mid.y - 101, 100}, floors) == plate.top.z);
	const NavV2Floor_t rotated{ {0,0,18}, 0,1, 40,10, 0 };
	CHECK(rotated.Contains({10,40,0}));
	CHECK(!rotated.Contains({11,0,0}));
	CHECK(!rotated.Contains({0,0,-0.01f}));
	const NavV2Floor_t high{ {0,0,24}, 1,0, 10,10, 6 };
	const NavV2Floor_t overlap[] = { rotated, high }, reverse[] = { high, rotated };
	for (auto list : {std::span(overlap), std::span(reverse)})
	{
		CHECK(NavV2FloorHeight({0,0,0}, list) == 18);
		CHECK(NavV2FloorHeight({0,0,6}, list) == 24);
		CHECK(NavV2FloorHeight({0,0,32}, list) == 32);
	}
	std::printf("NavFloor: %d checks passed\n", checks);
}
