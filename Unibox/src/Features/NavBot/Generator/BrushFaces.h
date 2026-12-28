#pragma once
#include "../../../SDK/Definitions/Types.h"
#include <utility>

namespace Bsp
{
	struct BrushSide
	{
		Vector normal{ 0.0f, 0.0f, 1.0f };
		float dist{ 0.0f };
		bool sky{ false };
	};

	namespace BrushFaces
	{
		constexpr double EXTENT = 65536.0;
		constexpr double CLIP_EPSILON = 0.001;
		constexpr double SAME_NORMAL = 1.0 - 1e-9;
		constexpr float SAME_VERTEX = 0.01f;

		struct Point
		{
			double x{ 0.0 }, y{ 0.0 }, z{ 0.0 };

			Point operator+(const Point& o) const
			{
				return { x + o.x, y + o.y, z + o.z };
			}
			Point operator-(const Point& o) const
			{
				return { x - o.x, y - o.y, z - o.z };
			}
			Point operator*(double scale) const
			{
				return { x * scale, y * scale, z * scale };
			}
			double Dot(const Point& o) const
			{
				return x * o.x + y * o.y + z * o.z;
			}
			Point Cross(const Point& o) const
			{
				return { y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x };
			}
		};

		inline Point Widen(const Vector& v)
		{
			return { v.x, v.y, v.z };
		}

		inline Vector Narrow(const Point& p)
		{
			return Vector(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
		}
	}

	template <typename Emit> void ForEachBrushFace(const std::vector<BrushSide>& sides, Emit&& emit)
	{
		using Point = BrushFaces::Point;
		std::vector<Point> polygon, clipped;
		for (std::size_t side = 0; side < sides.size(); side++)
		{
			const Point normal = BrushFaces::Widen(sides[side].normal);
			const Point helper = std::fabs(normal.z) < 0.7 ? Point{ 0.0, 0.0, 1.0 } : Point{ 1.0, 0.0, 0.0 };
			Point right = normal.Cross(helper);
			right = right * (BrushFaces::EXTENT / std::sqrt(right.Dot(right)));
			const Point up = normal.Cross(right);
			const Point center = normal * sides[side].dist;
			polygon = { center - right - up, center + right - up, center + right + up, center - right + up };

			for (std::size_t other = 0; other < sides.size() && polygon.size() >= 3; other++)
			{
				if (other == side)
					continue;
				const Point clip = BrushFaces::Widen(sides[other].normal);
				if (clip.Dot(normal) > BrushFaces::SAME_NORMAL && std::fabs(sides[other].dist - sides[side].dist) < BrushFaces::CLIP_EPSILON)
				{
					if (other < side)
						polygon.clear();
					continue;
				}
				clipped.clear();
				for (std::size_t i = 0; i < polygon.size(); i++)
				{
					const Point& a = polygon[(i + polygon.size() - 1) % polygon.size()];
					const Point& b = polygon[i];
					const double da = clip.Dot(a) - sides[other].dist;
					const double db = clip.Dot(b) - sides[other].dist;
					if ((da < -BrushFaces::CLIP_EPSILON && db > BrushFaces::CLIP_EPSILON) || (da > BrushFaces::CLIP_EPSILON && db < -BrushFaces::CLIP_EPSILON))
						clipped.push_back(a + (b - a) * (da / (da - db)));
					if (db <= BrushFaces::CLIP_EPSILON)
						clipped.push_back(b);
				}
				polygon.swap(clipped);
			}

			std::vector<Vector> vertices;
			for (const Point& vertex : polygon)
			{
				const Vector point = BrushFaces::Narrow(vertex);
				const auto separate = [&](const Vector& other) { return point.DistToSqr(other) > BrushFaces::SAME_VERTEX * BrushFaces::SAME_VERTEX; };
				if (vertices.empty() || (separate(vertices.back()) && separate(vertices.front())))
					vertices.push_back(point);
			}
			if (vertices.size() >= 3)
				emit(sides[side], std::move(vertices));
		}
	}
}
