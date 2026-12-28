#include "NavScene.h"
#include "BrushFaces.h"
#include "DisplacementTriangles.h"
#include "ModelCollision.h"
#include "../TFConstants.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <optional>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

namespace NavGen
{
	namespace
	{
		constexpr int PLAYER_CONTENTS = 0x0201400B;
		constexpr int SOLID_BBOX_TYPE = 2;
		constexpr int SOLID_VPHYSICS_TYPE = 6;
		constexpr int BRUSH_NEVER_SOLID = 1;
		constexpr int ROTATE_BACKWARDS = 2;
		constexpr int DOOR_NONSOLID = 4 | 8;
		constexpr int ROTATE_ROLL = 64;
		constexpr int ROTATE_PITCH = 128;
		constexpr int TRAIN_PASSABLE = 8;
		constexpr int TRAIN_KEEPS_ANGLES = 16;
		constexpr int MAX_TRACK_POINTS = 512;
		constexpr float DOOR_SIZE_MARGIN = 2.0f;
		constexpr float MIN_TRAIN_WIDTH = 96.0f;
		constexpr float DEADLY_DAMAGE = 50.0f;
		constexpr float NORMAL_LENGTH_SQR = 1e-6f;
		constexpr float SAME_NORMAL = 0.9999f;
		constexpr float SUPPORT_TOLERANCE = 0.02f;

		const std::array<Vector, 6> AXES = { Vector(1.0f, 0.0f, 0.0f), Vector(-1.0f, 0.0f, 0.0f), Vector(0.0f, 1.0f, 0.0f), Vector(0.0f, -1.0f, 0.0f), Vector(0.0f, 0.0f, 1.0f), Vector(0.0f, 0.0f, -1.0f) };

		struct Transform
		{
			std::array<Vector, 3> axes{ Vector(1.0f, 0.0f, 0.0f), Vector(0.0f, 1.0f, 0.0f), Vector(0.0f, 0.0f, 1.0f) };
			Vector origin{};

			Transform(const Vector& position, const Vector& angles) : origin(position)
			{
				const auto radians = [](float degrees) { return Math::Deg2Rad(degrees); };
				const float sp = std::sin(radians(angles.x)), cp = std::cos(radians(angles.x));
				const float sy = std::sin(radians(angles.y)), cy = std::cos(radians(angles.y));
				const float sr = std::sin(radians(angles.z)), cr = std::cos(radians(angles.z));
				axes = { Vector(cp * cy, cp * sy, -sp), Vector(sp * sr * cy - cr * sy, sp * sr * sy + cr * cy, sr * cp), Vector(sp * cr * cy + sr * sy, sp * cr * sy - sr * cy, cr * cp) };
			}

			Vector Apply(const Vector& point) const
			{
				return origin + axes[0] * point.x + axes[1] * point.y + axes[2] * point.z;
			}
		};

		bool IsRotated(const Vector& angles)
		{
			return angles.x != 0.0f || angles.y != 0.0f || angles.z != 0.0f;
		}

		Bsp::ConvexMesh BoxMesh(const Vector& mins, const Vector& maxs)
		{
			Bsp::ConvexMesh mesh;
			for (int corner = 0; corner < 8; ++corner)
				mesh.vertices.emplace_back(corner & 1 ? maxs.x : mins.x, corner & 2 ? maxs.y : mins.y, corner & 4 ? maxs.z : mins.z);
			mesh.triangles = { { 0, 2, 1 }, { 1, 2, 3 }, { 4, 5, 6 }, { 5, 7, 6 }, { 0, 1, 4 }, { 1, 5, 4 }, { 2, 6, 3 }, { 3, 6, 7 }, { 0, 4, 2 }, { 2, 4, 6 }, { 1, 3, 5 }, { 3, 7, 5 } };
			return mesh;
		}
	}

	void Scene::AddPlanes(const std::vector<Bsp::Plane>& sides, const Vector& solidMins, const Vector& solidMaxs, SolidKind kind)
	{
		const Vector reach(TFGame::HULL_HALF_WIDTH, TFGame::HULL_HALF_WIDTH, 0.0f);
		Solid solid{ static_cast<uint32_t>(planes.size()), static_cast<uint32_t>(sides.size()), solidMins - reach, solidMaxs + reach, kind };
		solid.mins.z -= TFGame::HULL_DUCK_HEIGHT;
		for (const Bsp::Plane& side : sides)
		{
			const float support = TFGame::HULL_HALF_WIDTH * (std::fabs(side.normal.x) + std::fabs(side.normal.y)) + std::max(-TFGame::HULL_DUCK_HEIGHT * side.normal.z, 0.0f);
			planes.push_back({ side.normal, side.dist + support });
		}
		solids.push_back(solid);
	}

	void Scene::AddConvex(const std::vector<Vector>& vertices, const std::vector<std::array<uint16_t, 3>>& triangles, SolidKind kind)
	{
		if (vertices.empty())
			return;
		std::vector<Bsp::Plane> sides;
		const auto support = [&](const Vector& normal)
		{
			float dist = -FLT_MAX;
			for (const Vector& vertex : vertices)
				dist = std::max(dist, normal.Dot(vertex));
			return dist;
		};
		const auto add = [&](const Vector& normal, float dist)
		{
			if (std::ranges::none_of(sides, [&](const Bsp::Plane& side) { return side.normal.Dot(normal) > SAME_NORMAL; }))
				sides.push_back({ normal, dist });
		};
		for (const Vector& axis : AXES)
			add(axis, support(axis));
		for (const auto& triangle : triangles)
		{
			Vector normal = (vertices[triangle[1]] - vertices[triangle[0]]).Cross(vertices[triangle[2]] - vertices[triangle[0]]);
			if (normal.LengthSqr() < NORMAL_LENGTH_SQR)
				continue;
			normal /= normal.Length();
			for (const Vector& side : { normal, -normal })
			{
				const float dist = support(side);
				if (dist - side.Dot(vertices[triangle[0]]) <= SUPPORT_TOLERANCE)
					add(side, dist);
			}
		}
		for (const auto& triangle : triangles)
		{
			for (int corner = 0; corner < 3; ++corner)
			{
				const Vector& start = vertices[triangle[corner]];
				const Vector edge = vertices[triangle[(corner + 1) % 3]] - start;
				for (int axis = 0; axis < 3; ++axis)
				{
					Vector normal = edge.Cross(AXES[axis * 2]);
					if (normal.LengthSqr() < NORMAL_LENGTH_SQR)
						continue;
					normal /= normal.Length();
					for (const Vector& side : { normal, -normal })
					{
						const float dist = support(side);
						if (dist - side.Dot(start) <= SUPPORT_TOLERANCE)
							add(side, dist);
					}
				}
			}
		}
		AddPlanes(sides, Vector(-support(AXES[1]), -support(AXES[3]), -support(AXES[5])), Vector(support(AXES[0]), support(AXES[2]), support(AXES[4])), kind);
	}

	void Scene::AddBox(const Vector& boxMins, const Vector& boxMaxs, SolidKind kind)
	{
		const Bsp::ConvexMesh mesh = BoxMesh(boxMins, boxMaxs);
		AddConvex(mesh.vertices, mesh.triangles, kind);
	}

	namespace
	{
		class SceneBuilder
		{
		public:
			SceneBuilder(const Bsp::FileData& data, const ReadFile& readFile, Scene& scene) : m_data(data), m_readFile(readFile), m_scene(scene)
			{
			}

			void Build()
			{
				for (const int brush : m_data.ModelBrushes(0))
				{
					if (m_data.brushes[brush].contents & PLAYER_CONTENTS)
						AddBrush(m_data.brushes[brush], Vector(0.0f, 0.0f, 0.0f), Vector(0.0f, 0.0f, 0.0f), SolidKind::Blocking);
				}
				for (const Bsp::DisplacementGrid& grid : m_data.displacements)
				{
					if ((grid.flags & Bsp::DisplacementGrid::NO_HULL_COLLISION) || !(grid.contents & PLAYER_CONTENTS))
						continue;
					Bsp::ForEachDisplacementTriangle(grid.points, grid.size, [&](const Vector& a, const Vector& b, const Vector& c, const Vector&) { m_scene.AddConvex({ a, b, c }, { { 0, 1, 2 } }); });
				}
				for (const Bsp::StaticProp& prop : m_data.staticProps)
					AddModel(prop.model, prop.origin, prop.angles, prop.solid);

				for (const Bsp::EntityKeys& entity : m_data.entities)
				{
					if (entity.Get("classname") == "func_regenerate" && entity.Find("associatedmodel"))
						m_regenerateModels.emplace(entity.Get("associatedmodel"));
					if (!entity.Get("targetname").empty())
						m_named.try_emplace(std::string(entity.Get("targetname")), &entity);
				}
				for (const Bsp::EntityKeys& entity : m_data.entities)
					ReadOutputs(entity);
				for (const Bsp::EntityKeys& entity : m_data.entities)
					AddEntity(entity);
			}

		private:
			void AddBrush(const Bsp::Brush& brush, const Vector& origin, const Vector& angles, SolidKind kind)
			{
				std::vector<Bsp::Plane> sides;
				Vector mins(-FLT_MAX, -FLT_MAX, -FLT_MAX), maxs(FLT_MAX, FLT_MAX, FLT_MAX);
				for (int i = 0; i < brush.numSides; ++i)
				{
					Bsp::Plane plane = m_data.planes[m_data.sides[brush.firstSide + i].plane];
					plane.dist += plane.normal.Dot(origin);
					for (int axis = 0; axis < 3; ++axis)
					{
						if (plane.normal[axis] == 1.0f)
							maxs[axis] = std::min(maxs[axis], plane.dist);
						else if (plane.normal[axis] == -1.0f)
							mins[axis] = std::max(mins[axis], -plane.dist);
					}
					sides.push_back(plane);
				}
				const bool bounded = mins.x > -FLT_MAX && mins.y > -FLT_MAX && mins.z > -FLT_MAX && maxs.x < FLT_MAX && maxs.y < FLT_MAX && maxs.z < FLT_MAX;
				if (bounded && !IsRotated(angles))
				{
					m_scene.AddPlanes(sides, mins, maxs, kind);
					return;
				}

				std::vector<Bsp::BrushSide> faces;
				for (int i = 0; i < brush.numSides; ++i)
				{
					const Bsp::Side& side = m_data.sides[brush.firstSide + i];
					if (!side.bevel)
						faces.push_back({ m_data.planes[side.plane].normal, m_data.planes[side.plane].dist, false });
				}
				const Transform transform(origin, angles);
				Bsp::ConvexMesh mesh;
				Bsp::ForEachBrushFace(faces, [&](const Bsp::BrushSide&, const std::vector<Vector>& polygon)
				{
					const size_t first = mesh.vertices.size();
					for (const Vector& vertex : polygon)
						mesh.vertices.push_back(transform.Apply(vertex));
					for (size_t i = 2; i < polygon.size(); ++i)
						mesh.triangles.push_back({ static_cast<uint16_t>(first), static_cast<uint16_t>(first + i - 1), static_cast<uint16_t>(first + i) });
				});
				m_scene.AddConvex(mesh.vertices, mesh.triangles, kind);
			}

			void AddVolume(const Bsp::EntityKeys& entity, SolidKind kind, int contents)
			{
				AddVolumeAt(entity, entity.GetVector("origin"), entity.GetVector("angles"), kind, contents);
			}

			void AddVolumeAt(const Bsp::EntityKeys& entity, const Vector& origin, const Vector& angles, SolidKind kind, int contents)
			{
				const int model = entity.GetModel(m_data.models.size());
				if (model < 0)
					return;
				for (const int brush : m_data.ModelBrushes(static_cast<size_t>(model)))
				{
					if (!contents || (m_data.brushes[brush].contents & contents))
						AddBrush(m_data.brushes[brush], origin, angles, kind);
				}
			}

			Vector GetModelSize(const Bsp::EntityKeys& entity) const
			{
				const int model = entity.GetModel(m_data.models.size());
				return model < 0 ? Vector(0.0f, 0.0f, 0.0f) : m_data.models[model].maxs - m_data.models[model].mins;
			}

			void AddMovingFloor(const Bsp::EntityKeys& entity, const Vector& origin, const Vector& angles)
			{
				const Vector size = GetModelSize(entity);
				if (std::min(size.x, size.y) >= 2.0f * TFGame::HULL_HALF_WIDTH)
					AddVolumeAt(entity, origin, angles, SolidKind::Support, PLAYER_CONTENTS);
			}

			void AddSlidingDoor(const Bsp::EntityKeys& entity, bool linear)
			{
				const Vector origin = entity.GetVector("origin");
				const Vector angles = entity.GetVector("angles");
				const Vector direction = Transform(Vector(0.0f, 0.0f, 0.0f), entity.GetVector("movedir")).axes[0];
				const Vector size = GetModelSize(entity) - Vector(DOOR_SIZE_MARGIN, DOOR_SIZE_MARGIN, DOOR_SIZE_MARGIN);
				float distance = linear ? entity.GetFloat("movedistance") : 0.0f;
				if (distance <= 0.0f)
					distance = std::fabs(direction.x * size.x) + std::fabs(direction.y * size.y) + std::fabs(direction.z * size.z) - entity.GetFloat("lip");
				const Vector start = linear ? origin - direction * (distance * entity.GetFloat("startposition")) : origin;
				AddVolumeAt(entity, start, angles, SolidKind::Support, PLAYER_CONTENTS);
				AddMovingFloor(entity, start + direction * distance, angles);
			}

			void AddRotatingDoor(const Bsp::EntityKeys& entity)
			{
				const Vector angles = entity.GetVector("angles");
				const int flags = entity.GetInt("spawnflags");
				const float turn = entity.GetFloat("distance") * (flags & ROTATE_BACKWARDS ? -1.0f : 1.0f);
				const Vector axis = flags & ROTATE_ROLL ? Vector(0.0f, 0.0f, turn) : flags & ROTATE_PITCH ? Vector(turn, 0.0f, 0.0f) : Vector(0.0f, turn, 0.0f);
				AddVolumeAt(entity, entity.GetVector("origin"), angles, SolidKind::Support, PLAYER_CONTENTS);
				AddVolumeAt(entity, entity.GetVector("origin"), angles + axis, SolidKind::Support, PLAYER_CONTENTS);
			}

			void AddTrain(const Bsp::EntityKeys& entity)
			{
				const Vector size = GetModelSize(entity);
				if (std::min(size.x, size.y) < MIN_TRAIN_WIDTH)
					return;
				const auto findTrack = [&](std::string_view name) -> const Bsp::EntityKeys*
				{
					const Bsp::EntityKeys* track = FindNamed(name);
					return track && track->Get("classname") == "path_track" ? track : nullptr;
				};
				const Bsp::EntityKeys* first = findTrack(entity.Get("target"));
				const Bsp::EntityKeys* last = first;
				const Bsp::EntityKeys* prior = first;
				for (int i = 0; last && i < MAX_TRACK_POINTS; ++i)
				{
					const Bsp::EntityKeys* next = findTrack(last->Get("target"));
					if (!next || next == first)
						break;
					prior = last;
					last = next;
				}
				if (!first)
					return;
				const Vector height(0.0f, 0.0f, entity.GetFloat("height"));
				const auto add = [&](const Bsp::EntityKeys& stop, const Vector& travel)
				{
					Vector angles = entity.GetVector("angles");
					if (!(entity.GetInt("spawnflags") & TRAIN_KEEPS_ANGLES) && (travel.x != 0.0f || travel.y != 0.0f))
						angles = Vector(0.0f, Math::Rad2Deg(std::atan2(travel.y, travel.x)), 0.0f);
					AddMovingFloor(entity, stop.GetVector("origin") + height, angles);
				};
				const Bsp::EntityKeys* second = findTrack(first->Get("target"));
				add(*first, second ? second->GetVector("origin") - first->GetVector("origin") : Vector(0.0f, 0.0f, 0.0f));
				if (last != first)
					add(*last, last->GetVector("origin") - prior->GetVector("origin"));
			}

			void ReadOutputs(const Bsp::EntityKeys& entity)
			{
				constexpr std::array<std::string_view, 10> INPUTS = { "TurnOn", "TurnOff", "Disable", "DisableCollision", "Enable", "EnableCollision", "Toggle", "Kill", "KillHierarchy", "Break" };
				constexpr std::string_view SEPARATORS = ",\x1b";
				for (const auto& [key, value] : entity.pairs)
				{
					const size_t targetEnd = value.find_first_of(SEPARATORS);
					if (targetEnd == std::string::npos || targetEnd == 0)
						continue;
					const size_t inputEnd = value.find_first_of(SEPARATORS, targetEnd + 1);
					if (inputEnd == std::string::npos)
						continue;
					const std::string_view input = std::string_view(value).substr(targetEnd + 1, inputEnd - targetEnd - 1);
					const bool switches = std::ranges::any_of(INPUTS, [&](std::string_view name) { return std::ranges::equal(name, input, {}, ToLower, ToLower); });
					if (!switches)
						continue;
					const std::string target = value.substr(0, targetEnd);
					if (target.ends_with('*'))
						m_switchedPrefixes.push_back(target.substr(0, target.size() - 1));
					else
						m_switched.insert(target);
				}
			}

			static char ToLower(char c)
			{
				return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
			}

			bool IsSwitched(std::string_view name) const
			{
				return !name.empty() && (m_switched.contains(name) || std::ranges::any_of(m_switchedPrefixes, [&](const std::string& prefix) { return name.starts_with(prefix); }));
			}

			const Bsp::EntityKeys* FindNamed(std::string_view name) const
			{
				const auto it = m_named.find(name);
				return it == m_named.end() ? nullptr : it->second;
			}

			bool IsAttachedToDoor(const Bsp::EntityKeys& entity) const
			{
				constexpr int MAX_PARENTS = 8;
				const Bsp::EntityKeys* parent = &entity;
				for (int i = 0; i < MAX_PARENTS && parent && !parent->Get("parentname").empty(); ++i)
				{
					const std::string_view name = parent->Get("parentname");
					parent = FindNamed(name.substr(0, name.find(',')));
				}
				return parent && parent != &entity && parent->Get("classname").starts_with("func_door");
			}

			void AddEntity(const Bsp::EntityKeys& entity)
			{
				const std::string_view name = entity.Get("classname");
				const bool attached = !entity.Get("parentname").empty();
				const bool disabled = entity.GetInt("StartDisabled") != 0;
				const bool switched = IsSwitched(entity.Get("targetname"));
				const bool present = (!disabled || switched) && (!attached || IsAttachedToDoor(entity));
				const SolidKind kind = switched || attached ? SolidKind::Support : SolidKind::Blocking;

				if (name == "info_player_teamspawn" || name == "info_player_start" || name == "team_control_point" || name.starts_with("item_healthkit") || name.starts_with("item_ammopack") || name == "info_teleport_destination")
					m_scene.seeds.push_back(entity.GetVector("origin"));
				else if (name == "trigger_capture_area" && !attached)
					AddVolume(entity, SolidKind::Objective, 0);
				else if (name == "trigger_hurt")
				{
					if (!disabled && !attached && entity.Get("filtername").empty() && entity.GetFloat("damage", 10.0f) >= DEADLY_DAMAGE)
						AddVolume(entity, SolidKind::Deadly, 0);
				}
				else if (name == "func_brush")
				{
					if (present && entity.GetInt("Solidity") != BRUSH_NEVER_SOLID)
						AddVolume(entity, kind, PLAYER_CONTENTS);
				}
				else if (name == "func_breakable")
				{
					if (!attached)
						AddVolume(entity, SolidKind::Support, PLAYER_CONTENTS);
				}
				else if (name == "func_door" || name == "func_door_rotating")
				{
					if (attached || (entity.GetInt("spawnflags") & DOOR_NONSOLID))
						return;
					if (name == "func_door")
						AddSlidingDoor(entity, false);
					else
						AddRotatingDoor(entity);
				}
				else if (name == "func_movelinear")
				{
					if (!attached)
						AddSlidingDoor(entity, true);
				}
				else if (name == "func_tracktrain")
				{
					if (!attached && !(entity.GetInt("spawnflags") & TRAIN_PASSABLE))
						AddTrain(entity);
				}
				else if (name == "func_lod")
				{
					if (entity.GetInt("solid") == 0)
						AddVolume(entity, SolidKind::Blocking, PLAYER_CONTENTS);
				}
				else if (name == "func_wall" || name == "func_conveyor")
					AddVolume(entity, SolidKind::Blocking, PLAYER_CONTENTS);
				else if (name == "prop_dynamic" || name == "prop_dynamic_override")
				{
					if (present)
						AddModel(std::string(entity.Get("model")), entity.GetVector("origin"), entity.GetVector("angles"), entity.GetInt("solid", SOLID_VPHYSICS_TYPE), m_regenerateModels.contains(entity.Get("targetname")) ? SolidKind::Blocking : kind);
				}
			}

			struct ModelShape
			{
				Bsp::ModelHeader header{};
				std::vector<Bsp::ConvexMesh> meshes{};
			};

			const std::optional<ModelShape>& LoadModel(const std::string& path)
			{
				const auto [it, added] = m_models.try_emplace(path);
				if (!added)
					return it->second;
				std::vector<uint8_t> file;
				ModelShape shape;
				if (!m_readFile(path, file) || !Bsp::ReadModelHeader(file, shape.header))
				{
					++m_scene.missingModels;
					return it->second;
				}
				if (m_readFile(path.substr(0, path.rfind('.')) + ".phy", file))
					shape.meshes = Bsp::ReadModelCollision(file);
				it->second = std::move(shape);
				return it->second;
			}

			void AddModel(const std::string& path, const Vector& origin, const Vector& angles, int solid, SolidKind kind = SolidKind::Blocking)
			{
				if ((solid != SOLID_VPHYSICS_TYPE && solid != SOLID_BBOX_TYPE) || !path.ends_with(".mdl"))
					return;
				const auto& shape = LoadModel(path);
				if (!shape || !(shape->header.contents & PLAYER_CONTENTS))
					return;
				if (solid == SOLID_BBOX_TYPE)
				{
					m_scene.AddBox(origin + shape->header.hullMins, origin + shape->header.hullMaxs, kind);
					return;
				}
				const Transform transform(origin, angles);
				for (const Bsp::ConvexMesh& mesh : shape->meshes)
				{
					std::vector<Vector> vertices;
					vertices.reserve(mesh.vertices.size());
					for (const Vector& vertex : mesh.vertices)
						vertices.push_back(transform.Apply(vertex));
					m_scene.AddConvex(vertices, mesh.triangles, kind);
				}
			}

			struct NameHash
			{
				using is_transparent = void;
				size_t operator()(std::string_view text) const
				{
					return std::hash<std::string_view>{}(text);
				}
			};

			const Bsp::FileData& m_data;
			const ReadFile& m_readFile;
			Scene& m_scene;
			std::unordered_map<std::string, std::optional<ModelShape>> m_models;
			std::unordered_set<std::string, NameHash, std::equal_to<>> m_regenerateModels;
			std::unordered_set<std::string, NameHash, std::equal_to<>> m_switched;
			std::vector<std::string> m_switchedPrefixes;
			std::unordered_map<std::string, const Bsp::EntityKeys*, NameHash, std::equal_to<>> m_named;
		};
	}

	bool BuildScene(const uint8_t* file, size_t fileSize, const ReadFile& readFile, Scene& out)
	{
		out = {};
		Bsp::FileData data;
		if (!Bsp::ReadFileData(file, fileSize, data) || data.models.empty())
			return false;
		out.mins = data.models.front().mins;
		out.maxs = data.models.front().maxs;
		SceneBuilder(data, readFile, out).Build();
		return !out.solids.empty() && !out.seeds.empty();
	}
}
