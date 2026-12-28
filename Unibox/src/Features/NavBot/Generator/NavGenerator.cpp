#include "NavGenerator.h"
#include "../TFConstants.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <deque>
#include <future>
#include <numeric>
#include <ranges>
#include <span>
#include <thread>

namespace NavGen
{
	namespace
	{
		constexpr int TILE_CELLS = 64;
		constexpr int MAX_GRID_CELLS = 8192;
		constexpr int MAX_MERGE_CELLS = 64;
		constexpr int MAX_AREA_CELLS = 16;
		constexpr int STEEP_BRIDGE_CELLS = 3;
		constexpr int SLIVER_CELLS = 2;
		constexpr int PERCH_CELLS = 64;
		constexpr int DETOUR_HOPS = 5;
		constexpr int IGNORED_EDGE_CELLS = 2;
		constexpr int LONG_EDGE_CELLS = 7;
		constexpr int COVER_CELLS = 3;
		constexpr float WALL_EPSILON = 0.05f;
		constexpr float MIN_CLEARANCE = 1.0f;
		constexpr float SAME_HEIGHT = 0.1f;
		constexpr float FLATNESS = 6.0f;
		constexpr float SEED_HEIGHT = 96.0f;
		constexpr int SEED_CELLS = 4;
		constexpr int INVALID = -1;

		constexpr int NORTH = 0;
		constexpr int EAST = 1;
		constexpr int SOUTH = 2;
		constexpr int WEST = 3;

		constexpr uint8_t WALKABLE = 1 << 0;
		constexpr uint8_t DEADLY = 1 << 1;
		constexpr uint8_t OBJECTIVE = 1 << 2;
		constexpr uint8_t CROUCH = 1 << 3;
		constexpr uint8_t MOVING = 1 << 4;
		constexpr uint8_t SEPARATE = CROUCH | MOVING;

		constexpr std::array<int, 4> STEP_X = { 0, 1, 0, -1 };
		constexpr std::array<int, 4> STEP_Y = { -1, 0, 1, 0 };

		int Opposite(int dir)
		{
			return dir ^ 2;
		}

		template <typename Body> void ParallelFor(size_t count, const Options& options, Body&& body)
		{
			std::atomic_size_t next{ 0 };
			const auto run = [&]()
			{
				while (!(options.cancel && options.cancel->load(std::memory_order_relaxed)))
				{
					const size_t index = next.fetch_add(1, std::memory_order_relaxed);
					if (index >= count)
						return;
					body(index);
				}
			};
			// Futures propagate allocation/worker exceptions to the generation job.
			std::vector<std::future<void>> threads;
			for (size_t i = 1; i < std::min<size_t>(std::max(options.threads, 1u), count); ++i)
				threads.push_back(std::async(std::launch::async, run));
			run();
			for (auto& thread : threads) thread.get();
		}

		struct Node
		{
			float z;
			float ceiling;
			uint8_t flags;
		};

		struct Interval
		{
			float bottom;
			float top;
			uint16_t cell;
			SolidKind kind;
			bool walkable;
		};

		struct Tile
		{
			std::vector<uint32_t> offsets;
			std::vector<Node> nodes;
		};

		struct Cell
		{
			int x;
			int y;
			float z;
			float ceiling;
			uint8_t flags;
			std::array<int, 4> walk{ INVALID, INVALID, INVALID, INVALID };
			std::array<int, 4> jump{ INVALID, INVALID, INVALID, INVALID };
		};

		struct Rect
		{
			int x = 0;
			int y = 0;
			int width = 0;
			int height = 0;
			std::vector<int> cells{};

			int At(int column, int row) const
			{
				return cells[static_cast<size_t>(row) * static_cast<size_t>(width) + static_cast<size_t>(column)];
			}
			int SideLength(int dir) const
			{
				return dir % 2 == 0 ? width : height;
			}
			int SideCell(int dir, int index) const
			{
				switch (dir)
				{
				case NORTH:
					return At(index, 0);
				case EAST:
					return At(width - 1, index);
				case SOUTH:
					return At(index, height - 1);
				default:
					return At(0, index);
				}
			}
		};

		struct Corners
		{
			float nw, ne, sw, se;

			float At(float u, float v) const
			{
				const float north = nw + u * (ne - nw);
				const float south = sw + u * (se - sw);
				return north + v * (south - north);
			}
		};

		enum class LinkKind : uint8_t
		{
			None,
			Step,
			Jump,
			Drop
		};

		struct AreaLink
		{
			int area;
			int dir;
			LinkKind kind;
		};

		class Generator
		{
		public:
			Generator(const Scene& scene, const Options& options) : m_scene(scene), m_options(options)
			{
			}

			bool Run(std::vector<Area>& out)
			{
				if (!SetupGrid())
					return false;
				Rasterize();
				if (IsCancelled())
					return false;

				Flood();
				m_tiles.clear();
				LinkCells();
				RemovePerches();
				if (IsCancelled() || m_cells.empty())
					return false;

				MergeCells();
				SplitMixedEdges();
				if (IsCancelled())
					return false;

				LinkAreas();
				RemoveSlivers();
				WriteAreas(out);
				return !IsCancelled() && !out.empty();
			}

		private:
			bool IsCancelled() const
			{
				return m_options.cancel && m_options.cancel->load(std::memory_order_relaxed);
			}

			bool SetupGrid()
			{
				m_originX = std::floor(m_scene.mins.x / CELL_SIZE) * CELL_SIZE;
				m_originY = std::floor(m_scene.mins.y / CELL_SIZE) * CELL_SIZE;
				const float width = std::ceil((m_scene.maxs.x - m_originX) / CELL_SIZE) + 1;
				const float height = std::ceil((m_scene.maxs.y - m_originY) / CELL_SIZE) + 1;
				if (!std::isfinite(width) || !std::isfinite(height) || width <= 1 || height <= 1
					|| width > MAX_GRID_CELLS || height > MAX_GRID_CELLS) return false;
				m_width = static_cast<int>(width);
				m_height = static_cast<int>(height);
				if (m_width <= 1 || m_height <= 1 || m_width > MAX_GRID_CELLS || m_height > MAX_GRID_CELLS)
					return false;
				m_tilesX = (m_width + TILE_CELLS - 1) / TILE_CELLS;
				m_tilesY = (m_height + TILE_CELLS - 1) / TILE_CELLS;
				m_tiles.resize(static_cast<size_t>(m_tilesX) * static_cast<size_t>(m_tilesY));
				return true;
			}

			float WorldX(int x) const
			{
				return m_originX + static_cast<float>(x) * CELL_SIZE;
			}
			float WorldY(int y) const
			{
				return m_originY + static_cast<float>(y) * CELL_SIZE;
			}

			void Rasterize()
			{
				std::vector<std::vector<uint32_t>> tileSolids(m_tiles.size());
				for (uint32_t index = 0; index < m_scene.solids.size(); ++index)
				{
					const Solid& solid = m_scene.solids[index];
					const auto tile = [](float value, float origin, int count) { return std::clamp(static_cast<int>(std::floor((value - origin) / (CELL_SIZE * TILE_CELLS))), 0, count - 1); };
					for (int y = tile(solid.mins.y, m_originY, m_tilesY); y <= tile(solid.maxs.y, m_originY, m_tilesY); ++y)
						for (int x = tile(solid.mins.x, m_originX, m_tilesX); x <= tile(solid.maxs.x, m_originX, m_tilesX); ++x)
							tileSolids[static_cast<size_t>(y) * static_cast<size_t>(m_tilesX) + static_cast<size_t>(x)].push_back(index);
				}
				ParallelFor(m_tiles.size(), m_options, [&](size_t index)
				{
					const int tileX = static_cast<int>(index % static_cast<size_t>(m_tilesX));
					const int tileY = static_cast<int>(index / static_cast<size_t>(m_tilesX));
					BuildTile(tileX * TILE_CELLS, tileY * TILE_CELLS, tileSolids[index], m_tiles[index]);
				});
			}

			void RasterizeSolid(const Solid& solid, int firstX, int firstY, std::vector<Interval>& out) const
			{
				const auto first = [](float low, float origin) { return static_cast<int>(std::ceil((low - origin) / CELL_SIZE)); };
				const auto last = [](float high, float origin) { return static_cast<int>(std::floor((high - origin) / CELL_SIZE)); };
				const int x0 = std::max(first(solid.mins.x, m_originX), firstX);
				const int x1 = std::min(last(solid.maxs.x, m_originX), firstX + TILE_CELLS - 1);
				const int y0 = std::max(first(solid.mins.y, m_originY), firstY);
				const int y1 = std::min(last(solid.maxs.y, m_originY), firstY + TILE_CELLS - 1);
				const int count = x1 - x0 + 1;
				if (count <= 0)
					return;

				std::array<float, TILE_CELLS> low, high, slope;
				const std::span planes(m_scene.planes.data() + solid.firstPlane, solid.planeCount);
				for (int y = y0; y <= y1; ++y)
				{
					low.fill(-FLT_MAX);
					high.fill(FLT_MAX);
					slope.fill(1.0f);
					const float worldY = WorldY(y);
					for (const Bsp::Plane& plane : planes)
					{
						const Vector& normal = plane.normal;
						const float base = plane.dist - normal.y * worldY - normal.x * WorldX(x0);
						const float step = -normal.x * CELL_SIZE;
						if (std::fabs(normal.z) < 1e-4f)
						{
							for (int i = 0; i < count; ++i)
								low[i] = base + step * static_cast<float>(i) > WALL_EPSILON ? low[i] : FLT_MAX;
						}
						else if (normal.z > 0.0f)
						{
							const float scale = 1.0f / normal.z;
							for (int i = 0; i < count; ++i)
							{
								const float z = (base + step * static_cast<float>(i)) * scale;
								slope[i] = z < high[i] ? normal.z : slope[i];
								high[i] = z < high[i] ? z : high[i];
							}
						}
						else
						{
							const float scale = 1.0f / normal.z;
							for (int i = 0; i < count; ++i)
								low[i] = std::max(low[i], (base + step * static_cast<float>(i)) * scale);
						}
					}
					for (int i = 0; i < count; ++i)
					{
						if (low[i] < high[i])
							out.push_back({ low[i], high[i], static_cast<uint16_t>((y - firstY) * TILE_CELLS + x0 + i - firstX), solid.kind, slope[i] >= TFGame::MIN_FLOOR_NORMAL_Z });
					}
				}
			}

			void BuildTile(int firstX, int firstY, const std::vector<uint32_t>& solids, Tile& tile) const
			{
				constexpr size_t CELL_COUNT = static_cast<size_t>(TILE_CELLS) * TILE_CELLS;
				std::vector<Interval> intervals;
				for (const uint32_t solid : solids)
					RasterizeSolid(m_scene.solids[solid], firstX, firstY, intervals);
				std::ranges::sort(intervals, [](const Interval& a, const Interval& b) { return a.cell != b.cell ? a.cell < b.cell : a.bottom != b.bottom ? a.bottom < b.bottom : a.top < b.top; });

				tile.offsets.assign(CELL_COUNT + 1, 0);
				size_t next = 0;
				for (size_t cell = 0; cell < CELL_COUNT; ++cell)
				{
					tile.offsets[cell] = static_cast<uint32_t>(tile.nodes.size());
					const size_t begin = next;
					while (next < intervals.size() && intervals[next].cell == cell)
						++next;
					AddColumn(std::span(intervals.data() + begin, next - begin), tile.nodes);
				}
				tile.offsets[CELL_COUNT] = static_cast<uint32_t>(tile.nodes.size());
			}

			void AddColumn(std::span<const Interval> column, std::vector<Node>& nodes) const
			{
				const size_t firstNode = nodes.size();
				const auto makeNode = [](float z, float ceiling, bool walkable) { return Node{ z, ceiling, static_cast<uint8_t>((walkable ? WALKABLE : 0) | (ceiling - z < TFGame::DUCK_LIFT ? CROUCH : 0)) }; };
				ForEachGap(column, SolidKind::Blocking, [&](float top, float ceiling, bool walkable) { nodes.push_back(makeNode(top, ceiling, walkable)); });
				const size_t lastNode = nodes.size();
				ForEachGap(column, SolidKind::Support, [&](float top, float, bool walkable)
				{
					for (size_t i = firstNode; i < lastNode; ++i)
					{
						if (top > nodes[i].z + SAME_HEIGHT && nodes[i].ceiling - top >= MIN_CLEARANCE)
						{
							Node node = makeNode(top, nodes[i].ceiling, walkable);
							node.flags |= MOVING;
							nodes.push_back(node);
						}
					}
				});
				if (nodes.size() > lastNode)
					std::ranges::sort(std::span(nodes).subspan(firstNode), {}, &Node::z);
				for (const Interval& interval : column)
				{
					if (interval.kind != SolidKind::Deadly && interval.kind != SolidKind::Objective)
						continue;
					for (Node& node : std::span(nodes).subspan(firstNode))
					{
						if (node.z >= interval.bottom && node.z <= interval.top)
							node.flags |= interval.kind == SolidKind::Deadly ? DEADLY : OBJECTIVE;
					}
				}
			}

			template <typename Emit> static void ForEachGap(std::span<const Interval> column, SolidKind kind, Emit&& emit)
			{
				float top = -FLT_MAX;
				bool walkable = false;
				const auto close = [&](float ceiling)
				{
					if (top > -FLT_MAX && ceiling - top >= MIN_CLEARANCE)
						emit(top, ceiling, walkable);
				};
				for (const Interval& interval : column)
				{
					if (interval.kind != kind)
						continue;
					if (interval.bottom > top)
						close(interval.bottom);
					if (interval.top > top + SAME_HEIGHT)
					{
						top = interval.top;
						walkable = interval.walkable;
					}
					else if (interval.top > top - SAME_HEIGHT)
					{
						top = std::max(top, interval.top);
						walkable |= interval.walkable;
					}
				}
				close(FLT_MAX);
			}

			struct NodeRef
			{
				int x = 0;
				int y = 0;
				const Node* node = nullptr;

				bool operator==(const NodeRef& other) const
				{
					return node == other.node;
				}
			};

			std::span<const Node> Column(int x, int y) const
			{
				if (x < 0 || y < 0 || x >= m_width || y >= m_height)
					return {};
				const Tile& tile = m_tiles[static_cast<size_t>(y / TILE_CELLS) * static_cast<size_t>(m_tilesX) + static_cast<size_t>(x / TILE_CELLS)];
				const size_t cell = static_cast<size_t>(y % TILE_CELLS) * TILE_CELLS + static_cast<size_t>(x % TILE_CELLS);
				if (tile.offsets.empty())
					return {};
				return std::span(tile.nodes.data() + tile.offsets[cell], tile.offsets[cell + 1] - tile.offsets[cell]);
			}

			static bool HasPassage(const Node& from, const Node& to)
			{
				return std::min(from.ceiling, to.ceiling) - std::max(from.z, to.z) >= MIN_CLEARANCE;
			}

			const Node* FindStep(const Node& from, int x, int y) const
			{
				const Node* best = nullptr;
				for (const Node& node : Column(x, y))
				{
					if (node.z <= from.z + TFGame::STEP_HEIGHT && HasPassage(from, node))
						best = &node;
				}
				return best;
			}

			const Node* FindJump(const Node& from, int x, int y) const
			{
				for (const Node& node : Column(x, y))
				{
					if (node.z > from.z + TFGame::STEP_HEIGHT && node.z <= from.z + MAX_JUMP_HEIGHT && HasPassage(from, node))
						return &node;
				}
				return nullptr;
			}

			bool IsSteepCrossable(const NodeRef& ref) const
			{
				const auto findsFloor = [&](int stepX, int stepY)
				{
					const Node* node = ref.node;
					for (int i = 1; i <= STEEP_BRIDGE_CELLS; ++i)
					{
						const Node* next = FindStep(*node, ref.x + stepX * i, ref.y + stepY * i);
						if (!next || std::fabs(next->z - ref.node->z) > TFGame::STEP_HEIGHT)
							return false;
						if (next->flags & WALKABLE)
							return true;
						node = next;
					}
					return false;
				};
				return (findsFloor(1, 0) && findsFloor(-1, 0)) || (findsFloor(0, 1) && findsFloor(0, -1));
			}

			bool IsStandable(const NodeRef& ref) const
			{
				if (ref.node->flags & DEADLY)
					return false;
				return (ref.node->flags & WALKABLE) || IsSteepCrossable(ref);
			}

			void AddSeeds(std::vector<NodeRef>& out) const
			{
				for (const Vector& seed : m_scene.seeds)
				{
					const int centerX = static_cast<int>(std::lround((seed.x - m_originX) / CELL_SIZE));
					const int centerY = static_cast<int>(std::lround((seed.y - m_originY) / CELL_SIZE));
					NodeRef best{};
					float bestScore = FLT_MAX;
					for (int y = centerY - SEED_CELLS; y <= centerY + SEED_CELLS; ++y)
					{
						for (int x = centerX - SEED_CELLS; x <= centerX + SEED_CELLS; ++x)
						{
							for (const Node& node : Column(x, y))
							{
								const NodeRef ref{ x, y, &node };
								const float drop = seed.z - node.z;
								if (drop < -TFGame::STEP_HEIGHT || drop > SEED_HEIGHT || seed.z > node.ceiling + TFGame::HULL_DUCK_HEIGHT || !IsStandable(ref))
									continue;
								const float score = std::fabs(drop) + CELL_SIZE * static_cast<float>(std::abs(x - centerX) + std::abs(y - centerY));
								if (score < bestScore)
								{
									bestScore = score;
									best = ref;
								}
							}
						}
					}
					if (best.node)
						out.push_back(best);
				}
			}

			void Flood()
			{
				std::vector<size_t> tileFirst(m_tiles.size() + 1, 0);
				for (size_t i = 0; i < m_tiles.size(); ++i)
					tileFirst[i + 1] = tileFirst[i] + m_tiles[i].nodes.size();
				std::vector<int> visited(tileFirst.back(), INVALID);
				const auto slot = [&](const NodeRef& ref) -> int&
				{
					const size_t tile = static_cast<size_t>(ref.y / TILE_CELLS) * static_cast<size_t>(m_tilesX) + static_cast<size_t>(ref.x / TILE_CELLS);
					return visited[tileFirst[tile] + static_cast<size_t>(ref.node - m_tiles[tile].nodes.data())];
				};

				constexpr int REJECTED = -2;
				std::vector<NodeRef> reached;
				const auto visit = [&](const NodeRef& ref) -> int
				{
					int& index = slot(ref);
					if (index == INVALID)
					{
						index = IsStandable(ref) ? static_cast<int>(reached.size()) : REJECTED;
						if (index >= 0)
							reached.push_back(ref);
					}
					return std::max(index, INVALID);
				};

				std::vector<NodeRef> seeds;
				AddSeeds(seeds);
				for (const NodeRef& seed : seeds)
					visit(seed);
				m_seedCount = reached.size();
				m_cells.clear();
				for (size_t current = 0; current < reached.size(); ++current)
				{
					if ((current & 0xFFFF) == 0 && IsCancelled())
						return;
					const NodeRef ref = reached[current];
					Cell cell{ ref.x, ref.y, ref.node->z, ref.node->ceiling, ref.node->flags };
					for (int dir = 0; dir < 4; ++dir)
					{
						const int x = ref.x + STEP_X[dir];
						const int y = ref.y + STEP_Y[dir];
						if (const Node* step = FindStep(*ref.node, x, y); step && ref.node->z - step->z <= MAX_DROP_HEIGHT)
							cell.walk[dir] = visit({ x, y, step });
						if (const Node* jump = FindJump(*ref.node, x, y))
							cell.jump[dir] = visit({ x, y, jump });
					}
					m_cells.push_back(cell);
				}
			}

			bool IsStep(int from, int to) const
			{
				return to != INVALID && std::fabs(m_cells[from].z - m_cells[to].z) <= TFGame::STEP_HEIGHT;
			}

			int StepNeighbor(int cell, int dir) const
			{
				const int next = m_cells[cell].walk[dir];
				return IsStep(cell, next) && m_cells[next].walk[Opposite(dir)] == cell ? next : INVALID;
			}

			void LinkCells()
			{
				m_steps.resize(m_cells.size());
				constexpr size_t BATCH = 1 << 14;
				ParallelFor((m_cells.size() + BATCH - 1) / BATCH, m_options, [&](size_t batch)
				{
					for (size_t cell = batch * BATCH; cell < std::min(m_cells.size(), (batch + 1) * BATCH); ++cell)
						for (int dir = 0; dir < 4; ++dir)
							m_steps[cell][dir] = StepNeighbor(static_cast<int>(cell), dir);
				});
			}

			void RemovePerches()
			{
				std::vector<int> group(m_cells.size(), INVALID);
				std::vector<std::vector<int>> groups;
				for (size_t start = 0; start < m_cells.size(); ++start)
				{
					if (group[start] != INVALID)
						continue;
					const int id = static_cast<int>(groups.size());
					std::vector<int> members{ static_cast<int>(start) };
					group[start] = id;
					for (size_t i = 0; i < members.size(); ++i)
					{
						for (const int next : m_steps[members[i]])
						{
							if (next == INVALID || group[next] != INVALID)
								continue;
							group[next] = id;
							members.push_back(next);
						}
					}
					groups.push_back(std::move(members));
				}

				const auto isSmall = [&](int id) { return groups[id].size() < PERCH_CELLS; };
				std::vector<int> parent(groups.size(), INVALID);
				std::vector<bool> seen(groups.size(), false), kept(groups.size(), false);
				std::deque<int> open;
				std::deque<int> postponed;
				const auto keep = [&](int id)
				{
					for (; !kept[id]; id = parent[id])
						kept[id] = true;
				};
				const auto push = [&](int id, int from)
				{
					if (seen[id])
						return;
					if (isSmall(id))
					{
						postponed.push_back(id);
						if (parent[id] == INVALID)
							parent[id] = from;
						return;
					}
					seen[id] = true;
					parent[id] = from;
					open.push_back(id);
				};
				for (size_t seed = 0; seed < m_seedCount; ++seed)
					push(group[seed], group[seed]);
				while (!open.empty() || !postponed.empty())
				{
					const bool large = !open.empty();
					const int id = large ? open.front() : postponed.front();
					(large ? open : postponed).pop_front();
					if (!large)
					{
						if (seen[id])
							continue;
						seen[id] = true;
					}
					else
						keep(id);
					for (const int cell : groups[id])
					{
						for (int dir = 0; dir < 4; ++dir)
						{
							for (const int next : { m_cells[cell].walk[dir], m_cells[cell].jump[dir] })
							{
								if (next != INVALID && group[next] != id)
									push(group[next], id);
							}
						}
					}
				}

				const auto leadsUp = [&](int cell) { return std::ranges::any_of(m_cells[cell].jump, [&](int next) { return next != INVALID && !isSmall(group[next]) && kept[group[next]]; }); };
				for (size_t id = 0; id < groups.size(); ++id)
				{
					if (seen[id] && !kept[id] && std::ranges::any_of(groups[id], leadsUp))
						keep(static_cast<int>(id));
				}

				std::vector<int> remap(m_cells.size(), INVALID);
				std::vector<Cell> remaining;
				remaining.reserve(m_cells.size());
				for (size_t i = 0; i < m_cells.size(); ++i)
				{
					if (!kept[group[i]])
						continue;
					remap[i] = static_cast<int>(remaining.size());
					remaining.push_back(m_cells[i]);
				}
				m_cells = std::move(remaining);
				for (Cell& cell : m_cells)
				{
					for (int dir = 0; dir < 4; ++dir)
					{
						cell.walk[dir] = cell.walk[dir] == INVALID ? INVALID : remap[cell.walk[dir]];
						cell.jump[dir] = cell.jump[dir] == INVALID ? INVALID : remap[cell.jump[dir]];
					}
				}
				LinkCells();
			}

			bool CanMerge(int from, int to) const
			{
				return to != INVALID && ((m_cells[from].flags ^ m_cells[to].flags) & SEPARATE) == 0;
			}

			std::vector<int> SortByClearance() const
			{
				std::vector<int> distance(m_cells.size(), INVALID);
				std::vector<int> order;
				order.reserve(m_cells.size());
				for (size_t cell = 0; cell < m_cells.size(); ++cell)
				{
					if (std::ranges::any_of(m_steps[cell], [&](int next) { return !CanMerge(static_cast<int>(cell), next); }))
					{
						distance[cell] = 0;
						order.push_back(static_cast<int>(cell));
					}
				}
				for (size_t i = 0; i < order.size(); ++i)
				{
					for (const int next : m_steps[order[i]])
					{
						if (next == INVALID || distance[next] != INVALID)
							continue;
						distance[next] = distance[order[i]] + 1;
						order.push_back(next);
					}
				}
				std::ranges::reverse(order);
				std::ranges::stable_sort(order, [&](int a, int b) { return distance[a] != distance[b] ? distance[a] > distance[b] : a < b; });
				return order;
			}

			Corners FitCorners(const Rect& rect) const
			{
				const auto z = [&](int column, int row) { return m_cells[rect.At(column, row)].z; };
				const int right = rect.width - 1;
				const int bottom = rect.height - 1;
				const float padX = right > 0 ? 0.5f / static_cast<float>(right) : 0.0f;
				const float padY = bottom > 0 ? 0.5f / static_cast<float>(bottom) : 0.0f;
				const Corners inner{ z(0, 0), z(right, 0), z(0, bottom), z(right, bottom) };
				return { inner.At(-padX, -padY), inner.At(1.0f + padX, -padY), inner.At(-padX, 1.0f + padY), inner.At(1.0f + padX, 1.0f + padY) };
			}

			bool IsFlat(const Rect& rect) const
			{
				const auto [low, high] = std::ranges::minmax(rect.cells | std::views::transform([&](int cell) { return m_cells[cell].z; }));
				if (high - low <= SAME_HEIGHT)
					return true;
				const Corners corners = FitCorners(rect);
				for (int row = 0; row < rect.height; ++row)
				{
					const float v = (static_cast<float>(row) + 0.5f) / static_cast<float>(rect.height);
					for (int column = 0; column < rect.width; ++column)
					{
						const float u = (static_cast<float>(column) + 0.5f) / static_cast<float>(rect.width);
						if (std::fabs(corners.At(u, v) - m_cells[rect.At(column, row)].z) > FLATNESS)
							return false;
					}
				}
				return true;
			}

			bool Expand(Rect& rect, int dir) const
			{
				const int length = rect.SideLength(dir);
				if ((dir % 2 == 0 ? rect.height : rect.width) >= MAX_MERGE_CELLS)
					return false;
				std::vector<int> strip(static_cast<size_t>(length));
				const int along = dir % 2 == 0 ? EAST : SOUTH;
				for (int i = 0; i < length; ++i)
				{
					const int from = rect.SideCell(dir, i);
					const int next = m_steps[from][dir];
					if (!CanMerge(from, next) || m_owner[next] != INVALID || (i > 0 && m_steps[strip[i - 1]][along] != next))
						return false;
					strip[i] = next;
				}

				Rect grown = rect;
				switch (dir)
				{
				case NORTH:
					grown.cells.insert(grown.cells.begin(), strip.begin(), strip.end());
					--grown.y;
					++grown.height;
					break;
				case SOUTH:
					grown.cells.insert(grown.cells.end(), strip.begin(), strip.end());
					++grown.height;
					break;
				default:
					grown.cells.clear();
					grown.cells.reserve(rect.cells.size() + strip.size());
					for (int row = 0; row < rect.height; ++row)
					{
						if (dir == WEST)
							grown.cells.push_back(strip[row]);
						for (int column = 0; column < rect.width; ++column)
							grown.cells.push_back(rect.At(column, row));
						if (dir == EAST)
							grown.cells.push_back(strip[row]);
					}
					grown.x -= dir == WEST ? 1 : 0;
					++grown.width;
					break;
				}
				if (!IsFlat(grown))
					return false;
				rect = std::move(grown);
				return true;
			}

			void MergeCells()
			{
				m_owner.assign(m_cells.size(), INVALID);
				size_t handled = 0;
				for (const int start : SortByClearance())
				{
					if ((++handled & 0xFFFF) == 0 && IsCancelled())
						return;
					if (m_owner[start] != INVALID)
						continue;
					Rect rect{ m_cells[start].x, m_cells[start].y, 1, 1, { start } };
					std::array<bool, 4> open = { true, true, true, true };
					while (std::ranges::contains(open, true))
					{
						for (int dir = 0; dir < 4; ++dir)
							open[dir] = open[dir] && Expand(rect, dir);
					}
					AddPieces(rect);
				}
			}

			void AddPieces(const Rect& rect)
			{
				const int columns = (rect.width + MAX_AREA_CELLS - 1) / MAX_AREA_CELLS;
				const int rows = (rect.height + MAX_AREA_CELLS - 1) / MAX_AREA_CELLS;
				for (int row = 0; row < rows; ++row)
				{
					const int top = rect.height * row / rows;
					const Rect band = Slice(rect, false, top, rect.height * (row + 1) / rows - top);
					for (int column = 0; column < columns; ++column)
					{
						const int left = rect.width * column / columns;
						AddRect(Slice(band, true, left, rect.width * (column + 1) / columns - left));
					}
				}
			}

			void AddRect(Rect rect)
			{
				for (const int cell : rect.cells)
					m_owner[cell] = static_cast<int>(m_rects.size());
				m_rects.push_back(std::move(rect));
			}

			LinkKind GetLinkKind(int cell, int dir, int area) const
			{
				if (const int next = m_cells[cell].walk[dir]; next != INVALID && m_owner[next] == area)
					return m_steps[cell][dir] == next ? LinkKind::Step : LinkKind::Drop;
				if (const int next = m_cells[cell].jump[dir]; next != INVALID && m_owner[next] == area)
					return LinkKind::Jump;
				return LinkKind::None;
			}

			struct EdgeRun
			{
				int area;
				int first;
				int last;
				LinkKind kind;
			};

			std::vector<int> SideNeighbors(const Rect& rect, int dir) const
			{
				std::vector<int> areas;
				for (int i = 0; i < rect.SideLength(dir); ++i)
				{
					const Cell& cell = m_cells[rect.SideCell(dir, i)];
					for (const int next : { cell.walk[dir], cell.jump[dir] })
					{
						if (next != INVALID && !std::ranges::contains(areas, m_owner[next]))
							areas.push_back(m_owner[next]);
					}
				}
				return areas;
			}

			std::pair<int, int> SharedSpan(const Rect& rect, const Rect& other, int dir) const
			{
				const bool horizontal = dir % 2 == 0;
				const int start = horizontal ? rect.x : rect.y;
				const int otherStart = horizontal ? other.x : other.y;
				const int first = std::max(start, otherStart);
				const int last = std::min(start + rect.SideLength(dir), otherStart + other.SideLength(dir)) - 1;
				return { first - start, last - start };
			}

			EdgeRun FindMainRun(const Rect& rect, int dir, int area, int first, int last) const
			{
				EdgeRun best{ area, first, first - 1, LinkKind::None };
				for (int i = first; i <= last;)
				{
					const LinkKind kind = GetLinkKind(rect.SideCell(dir, i), dir, area);
					int end = i;
					while (end < last && GetLinkKind(rect.SideCell(dir, end + 1), dir, area) == kind)
						++end;
					if (kind != LinkKind::None && end - i > best.last - best.first)
						best = { area, i, end, kind };
					i = end + 1;
				}
				return best;
			}

			int FindSplit(const Rect& rect, int dir) const
			{
				for (const int area : SideNeighbors(rect, dir))
				{
					const auto [first, last] = SharedSpan(rect, m_rects[area], dir);
					const EdgeRun run = FindMainRun(rect, dir, area, first, last);
					const int ignored = run.last - run.first + 1 >= LONG_EDGE_CELLS ? IGNORED_EDGE_CELLS : 0;
					if (run.first - first > ignored)
						return run.first;
					if (last - run.last > ignored)
						return run.last + 1;
				}
				return 0;
			}

			static Rect Slice(const Rect& rect, bool horizontal, int first, int count)
			{
				Rect out{ rect.x + (horizontal ? first : 0), rect.y + (horizontal ? 0 : first), horizontal ? count : rect.width, horizontal ? rect.height : count, {} };
				for (int row = 0; row < out.height; ++row)
					for (int column = 0; column < out.width; ++column)
						out.cells.push_back(rect.At(column + (horizontal ? first : 0), row + (horizontal ? 0 : first)));
				return out;
			}

			void SplitMixedEdges()
			{
				std::deque<int> pending(m_rects.size());
				std::iota(pending.begin(), pending.end(), 0);
				while (!pending.empty() && !IsCancelled())
				{
					const int area = pending.front();
					pending.pop_front();
					for (int dir = 0; dir < 4; ++dir)
					{
						const Rect rect = m_rects[area];
						const int split = FindSplit(rect, dir);
						if (split == 0)
							continue;
						const bool horizontal = dir % 2 == 0;
						m_rects[area] = Slice(rect, horizontal, 0, split);
						AddRect(Slice(rect, horizontal, split, rect.SideLength(dir) - split));
						pending.push_back(static_cast<int>(m_rects.size()) - 1);
						pending.push_back(area);
						break;
					}
				}
			}

			void LinkAreas()
			{
				m_links.assign(m_rects.size(), {});
				ParallelFor(m_rects.size(), m_options, [&](size_t area)
				{
					const Rect& rect = m_rects[area];
					for (int dir = 0; dir < 4; ++dir)
					{
						for (const int next : SideNeighbors(rect, dir))
						{
							const auto [first, last] = SharedSpan(rect, m_rects[next], dir);
							m_links[area].push_back({ next, dir, FindMainRun(rect, dir, next, first, last).kind });
						}
					}
				});
				m_entries.assign(m_rects.size(), {});
				for (size_t area = 0; area < m_rects.size(); ++area)
					for (const AreaLink& link : m_links[area])
						m_entries[link.area].push_back({ static_cast<int>(area), link.dir, link.kind });
			}

			bool HasDetour(int from, int to, int skipped, bool stepsOnly) const
			{
				std::vector<std::pair<int, int>> open{ { from, 0 } };
				for (size_t i = 0; i < open.size(); ++i)
				{
					const auto [area, hops] = open[i];
					for (const AreaLink& link : m_links[area])
					{
						if (link.area == skipped || m_removed[link.area] || (stepsOnly && link.kind != LinkKind::Step))
							continue;
						if (link.area == to)
							return true;
						if (hops + 1 < DETOUR_HOPS && std::ranges::none_of(open, [&](const auto& entry) { return entry.first == link.area; }))
							open.emplace_back(link.area, hops + 1);
					}
				}
				return false;
			}

			bool IsNeeded(int area) const
			{
				for (const AreaLink& entry : m_entries[area])
				{
					if (m_removed[entry.area])
						continue;
					for (const AreaLink& link : m_links[area])
					{
						if (link.area == entry.area || m_removed[link.area])
							continue;
						if (!HasDetour(entry.area, link.area, area, entry.kind == LinkKind::Step && link.kind == LinkKind::Step))
							return true;
					}
				}
				return false;
			}

			void RemoveSlivers()
			{
				m_removed.assign(m_rects.size(), false);
				std::vector<int> order;
				for (size_t area = 0; area < m_rects.size(); ++area)
				{
					if (std::min(m_rects[area].width, m_rects[area].height) <= SLIVER_CELLS)
						order.push_back(static_cast<int>(area));
				}
				std::ranges::stable_sort(order, {}, [&](int area) { return m_rects[area].cells.size(); });
				for (const int area : order)
					m_removed[area] = !IsNeeded(area);
			}

			void AddCoverSpots(const Rect& rect, Area& area) const
			{
				if (std::min(rect.width, rect.height) < COVER_CELLS)
					return;
				constexpr std::array<std::pair<int, int>, 4> SIDES = { { { NORTH, WEST }, { NORTH, EAST }, { SOUTH, EAST }, { SOUTH, WEST } } };
				for (const auto& [vertical, horizontal] : SIDES)
				{
					const int cell = rect.At(horizontal == WEST ? 0 : rect.width - 1, vertical == NORTH ? 0 : rect.height - 1);
					const auto isWall = [&](int dir) { return m_cells[cell].walk[dir] == INVALID && m_cells[cell].jump[dir] == INVALID; };
					if (isWall(vertical) && isWall(horizontal))
						area.cover.emplace_back(WorldX(m_cells[cell].x), WorldY(m_cells[cell].y), m_cells[cell].z);
				}
			}

			void WriteAreas(std::vector<Area>& out) const
			{
				std::vector<int> index(m_rects.size(), INVALID);
				int count = 0;
				for (size_t area = 0; area < m_rects.size(); ++area)
				{
					if (!m_removed[area])
						index[area] = count++;
				}
				out.assign(static_cast<size_t>(count), Area{});
				for (size_t i = 0; i < m_rects.size(); ++i)
				{
					if (index[i] == INVALID)
						continue;
					const Rect& rect = m_rects[i];
					const Corners corners = FitCorners(rect);
					Area& area = out[static_cast<size_t>(index[i])];
					const float half = CELL_SIZE * 0.5f;
					area.nwCorner = Vector(WorldX(rect.x) - half, WorldY(rect.y) - half, corners.nw);
					area.seCorner = Vector(WorldX(rect.x + rect.width - 1) + half, WorldY(rect.y + rect.height - 1) + half, corners.se);
					area.neZ = corners.ne;
					area.swZ = corners.sw;
					area.crouch = (m_cells[rect.cells.front()].flags & CROUCH) != 0;
					area.moving = (m_cells[rect.cells.front()].flags & MOVING) != 0;
					area.objective = std::ranges::any_of(rect.cells, [&](int cell) { return (m_cells[cell].flags & OBJECTIVE) != 0; });
					for (const AreaLink& link : m_links[i])
					{
						if (index[link.area] != INVALID && link.kind != LinkKind::None)
							area.connections[link.dir].push_back(static_cast<uint32_t>(index[link.area]));
					}
					AddCoverSpots(rect, area);
				}
			}

			const Scene& m_scene;
			const Options& m_options;
			float m_originX = 0.0f;
			float m_originY = 0.0f;
			int m_width = 0;
			int m_height = 0;
			int m_tilesX = 0;
			int m_tilesY = 0;
			size_t m_seedCount = 0;
			std::vector<Tile> m_tiles;
			std::vector<Cell> m_cells;
			std::vector<std::array<int, 4>> m_steps;
			std::vector<int> m_owner;
			std::vector<Rect> m_rects;
			std::vector<std::vector<AreaLink>> m_links;
			std::vector<std::vector<AreaLink>> m_entries;
			std::vector<bool> m_removed;
		};
	}

	unsigned WorkerCount()
	{
		constexpr unsigned MAX_WORKERS = 16;
		const unsigned available = std::thread::hardware_concurrency();
		return std::clamp(available > 2 ? available - 2 : 1u, 1u, MAX_WORKERS);
	}

	bool Generate(const Scene& scene, const Options& options, std::vector<Area>& out)
	{
		out.clear();
		if (options.cancel && options.cancel->load(std::memory_order_relaxed)) return false;
		// Bound coordinates before rasterizer float-to-grid conversions (Source worlds are much smaller).
		const auto finite = [](const Vector& v)
		{
			return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z)
				&& std::fabs(v.x) <= 1e6f && std::fabs(v.y) <= 1e6f && std::fabs(v.z) <= 1e6f;
		};
		if (!finite(scene.mins) || !finite(scene.maxs)) return false;
		for (int axis = 0; axis < 3; ++axis)
			if (scene.mins[axis] > scene.maxs[axis]) return false;
		for (const auto& plane : scene.planes)
			if (!finite(plane.normal) || !std::isfinite(plane.dist)) return false;
		for (const auto& solid : scene.solids)
		{
			if (!finite(solid.mins) || !finite(solid.maxs) || solid.firstPlane > scene.planes.size()
				|| solid.planeCount > scene.planes.size() - solid.firstPlane) return false;
		}
		for (const auto& seed : scene.seeds)
			if (!finite(seed)) return false;
		return Generator(scene, options).Run(out);
	}
}
