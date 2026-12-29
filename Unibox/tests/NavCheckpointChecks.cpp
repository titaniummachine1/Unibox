#include "../src/Features/NavBot/NavCheckpoint.h"
#include <cstdio>
#include <cstdlib>

static int checks;
#define CHECK(test) do { if (!(test)) { std::fprintf(stderr, "failed at line %d\n", __LINE__); std::exit(1); } ++checks; } while (false)

int main()
{
	using namespace NavCheckpoint;
	const Vector start{-100, 0, 0}, gate{};
	Vector from{-6, 0, 0};
	CHECK(!Crossed(start, gate, from, {-0.01f, 0, 0}));
	CHECK(Crossed(start, gate, from, {70, 0, 0}));
	CHECK(std::fabs(from.x) < 0.001f);
	CHECK(Crossed(gate, {30, 0, 0}, from, {70, 0, 0}));
	CHECK(!Crossed(gate, {15, 0, 0}, from, {70, 0, 0}));
	from = {4, 0, 0};
	CHECK(!Crossed(start, gate, from, {-1, 0, 0}));
	CHECK(!Crossed(start, gate, from, {5, 0, 0}));
	from = {-4, HalfWidth, HalfHeight};
	CHECK(Crossed(start, gate, from, {4, HalfWidth, HalfHeight}));
	from = {-4, HalfWidth + 1, 0};
	CHECK(!Crossed(start, gate, from, {4, HalfWidth + 1, 0}));
	CHECK(Aim(start, gate, {4, HalfWidth + 1, 0}).x < 0);
	from = {-4, 0, 80};
	CHECK(!Crossed(start, gate, from, {4, 0, 80}));
	from = {-5, -40, 0};
	CHECK(Crossed(start, gate, from, {5, 40, 0}));
	from = {0, 0, 0};
	CHECK(Crossed(gate, gate, from, gate));
	CHECK(!Crossed(gate, gate, from, {40, 0, 0}));
	CHECK(CorrectDrift(gate, {6, 0, 0}, {2, 0, 0}, 0.015f, 4000).x > 0);
	CHECK(CorrectDrift(gate, {0, 3, 0}, {20, 0, 0}, 0.015f, 4000).y < -3);
	CHECK(CorrectDrift(gate, {0, 3, 0}, {20, 0, 0}, 0.015f, 0).y == -3);

	// 5Gorge: the old 40 hu sphere passed the corner while pinned against the jamb.
	const Vector wall{-6130, -2055.94f, 38.04f}, corner{-6114, -2069, 36.1f};
	const Vector lip{-6015, -2466, 36}, landing{-6152.6f, -2618, -92};
	from = wall;
	CHECK(wall.DistToSqr(corner) < 40 * 40);
	CHECK(!Crossed(wall, corner, from, {-6120, -2055.94f, 38}));
	CHECK(Aim(wall, corner, wall).x > wall.x);
	CHECK(Crossed(wall, corner, from, {-6108, -2070, 36}));
	CHECK(!Crossed(corner, lip, from, {-6108, -2070, 36}));
	CHECK(Aim(corner, lip, from).x > from.x && landing.x < from.x);
	from = {-6016, -2463, 36};
	CHECK(Crossed(corner, lip, from, {-6014, -2470, 36}));
	std::printf("NavCheckpoint: %d checks passed\n", checks);
}
