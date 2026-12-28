#include "BspFile.h"

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <optional>

namespace Bsp
{
	namespace
	{
		constexpr int LUMP_COUNT = 64;
		constexpr int LUMP_ENTITIES = 0;
		constexpr int LUMP_PLANES = 1;
		constexpr int LUMP_VERTEXES = 3;
		constexpr int LUMP_NODES = 5;
		constexpr int LUMP_TEXINFO = 6;
		constexpr int LUMP_FACES = 7;
		constexpr int LUMP_LEAFS = 10;
		constexpr int LUMP_EDGES = 12;
		constexpr int LUMP_SURFEDGES = 13;
		constexpr int LUMP_MODELS = 14;
		constexpr int LUMP_LEAFBRUSHES = 17;
		constexpr int LUMP_BRUSHES = 18;
		constexpr int LUMP_BRUSHSIDES = 19;
		constexpr int LUMP_DISPINFO = 26;
		constexpr int LUMP_DISP_VERTS = 33;
		constexpr int LUMP_GAME = 35;
		constexpr int GAME_STATIC_PROPS = 0x73707270;
		constexpr uint32_t LZMA_IDENT = 0x414D5A4C;
		constexpr uint32_t MAX_LUMP = 1u << 28;

		struct Lump
		{
			int32_t offset;
			int32_t length;
			int32_t version;
			int32_t fourCc;
		};

		struct Header
		{
			int32_t ident;
			int32_t version;
			Lump lumps[LUMP_COUNT];
			int32_t revision;
		};

		struct RangeDecoder
		{
			const uint8_t* cur{ nullptr };
			const uint8_t* end{ nullptr };
			uint32_t range{ 0xFFFFFFFFu };
			uint32_t code{ 0 };
			bool error{ false };

			bool Init()
			{
				if (end - cur < 5 || *cur++ != 0)
					return false;
				for (int i = 0; i < 4; ++i)
					code = (code << 8) | *cur++;
				return true;
			}
			void Normalize()
			{
				if (range >= (1u << 24))
					return;
				range <<= 8;
				if (cur >= end)
				{
					error = true;
					code <<= 8;
					return;
				}
				code = (code << 8) | *cur++;
			}
			uint32_t Bit(uint16_t& prob)
			{
				const uint32_t v = prob;
				const uint32_t bound = (range >> 11) * v;
				uint32_t symbol;
				if (code < bound)
				{
					range = bound;
					prob = static_cast<uint16_t>(v + ((2048 - v) >> 5));
					symbol = 0;
				}
				else
				{
					range -= bound;
					code -= bound;
					prob = static_cast<uint16_t>(v - (v >> 5));
					symbol = 1;
				}
				Normalize();
				return symbol;
			}
			uint32_t Direct(int bits)
			{
				uint32_t result = 0;
				do
				{
					range >>= 1;
					code -= range;
					const uint32_t t = 0u - (code >> 31);
					code += range & t;
					Normalize();
					result = (result << 1) + t + 1;
				} while (--bits);
				return result;
			}
			uint32_t Tree(uint16_t* probs, int bits)
			{
				uint32_t m = 1;
				for (int i = 0; i < bits; ++i)
					m = (m << 1) + Bit(probs[m]);
				return m - (1u << bits);
			}
			uint32_t TreeReverse(uint16_t* probs, int bits)
			{
				uint32_t m = 1;
				uint32_t symbol = 0;
				for (int i = 0; i < bits; ++i)
				{
					const uint32_t b = Bit(probs[m]);
					m = (m << 1) + b;
					symbol |= b << i;
				}
				return symbol;
			}
		};

		struct LenDecoder
		{
			uint16_t choice{ 1024 };
			uint16_t choice2{ 1024 };
			uint16_t low[16][8];
			uint16_t mid[16][8];
			uint16_t high[256];

			LenDecoder()
			{
				for (auto& row : low)
					std::fill(std::begin(row), std::end(row), uint16_t(1024));
				for (auto& row : mid)
					std::fill(std::begin(row), std::end(row), uint16_t(1024));
				std::fill(std::begin(high), std::end(high), uint16_t(1024));
			}
			uint32_t Decode(RangeDecoder& rc, uint32_t posState)
			{
				if (!rc.Bit(choice))
					return rc.Tree(low[posState], 3);
				if (!rc.Bit(choice2))
					return 8 + rc.Tree(mid[posState], 3);
				return 16 + rc.Tree(high, 8);
			}
		};

	}

	bool LzmaDecompress(const uint8_t* src, size_t srcLen, const uint8_t props[5], uint8_t* dst, size_t dstLen)
	{
		unsigned d = props[0];
		if (d >= 9 * 5 * 5)
			return false;
		const unsigned lc = d % 9;
		d /= 9;
		const unsigned lp = d % 5;
		const unsigned pb = d / 5;

		RangeDecoder rc;
		rc.cur = src;
		rc.end = src + srcLen;
		if (!rc.Init())
			return false;

		std::vector<uint16_t> literal(static_cast<size_t>(0x300) << (lc + lp), 1024);
		uint16_t isMatch[12 << 4], isRep[12], isRepG0[12], isRepG1[12], isRepG2[12], isRep0Long[12 << 4];
		uint16_t posSlot[4][64], posDecoders[115], align[16];
		std::fill(std::begin(isMatch), std::end(isMatch), uint16_t(1024));
		std::fill(std::begin(isRep), std::end(isRep), uint16_t(1024));
		std::fill(std::begin(isRepG0), std::end(isRepG0), uint16_t(1024));
		std::fill(std::begin(isRepG1), std::end(isRepG1), uint16_t(1024));
		std::fill(std::begin(isRepG2), std::end(isRepG2), uint16_t(1024));
		std::fill(std::begin(isRep0Long), std::end(isRep0Long), uint16_t(1024));
		for (auto& row : posSlot)
			std::fill(std::begin(row), std::end(row), uint16_t(1024));
		std::fill(std::begin(posDecoders), std::end(posDecoders), uint16_t(1024));
		std::fill(std::begin(align), std::end(align), uint16_t(1024));
		LenDecoder lenDecoder, repLenDecoder;

		uint32_t rep0 = 0, rep1 = 0, rep2 = 0, rep3 = 0;
		unsigned state = 0;
		size_t pos = 0;

		while (pos < dstLen)
		{
			if (rc.error)
				return false;
			const uint32_t posState = static_cast<uint32_t>(pos) & ((1u << pb) - 1);
			if (!rc.Bit(isMatch[(state << 4) + posState]))
			{
				const unsigned prev = pos ? dst[pos - 1] : 0;
				const unsigned litState = ((static_cast<unsigned>(pos) & ((1u << lp) - 1)) << lc) + (prev >> (8 - lc));
				uint16_t* probs = &literal[static_cast<size_t>(0x300) * litState];
				unsigned symbol = 1;
				if (state >= 7)
				{
					if (rep0 >= pos)
						return false;
					unsigned matchByte = dst[pos - rep0 - 1];
					do
					{
						const unsigned matchBit = (matchByte >> 7) & 1;
						matchByte <<= 1;
						const unsigned b = rc.Bit(probs[((1 + matchBit) << 8) + symbol]);
						symbol = (symbol << 1) | b;
						if (matchBit != b)
							break;
					} while (symbol < 0x100);
				}
				while (symbol < 0x100)
					symbol = (symbol << 1) | rc.Bit(probs[symbol]);
				dst[pos++] = static_cast<uint8_t>(symbol);
				state = state < 4 ? 0 : (state < 10 ? state - 3 : state - 6);
				continue;
			}

			uint32_t len;
			if (rc.Bit(isRep[state]))
			{
				if (pos == 0)
					return false;
				if (!rc.Bit(isRepG0[state]))
				{
					if (!rc.Bit(isRep0Long[(state << 4) + posState]))
					{
						if (rep0 >= pos)
							return false;
						state = state < 7 ? 9 : 11;
						dst[pos] = dst[pos - rep0 - 1];
						++pos;
						continue;
					}
				}
				else
				{
					uint32_t dist;
					if (!rc.Bit(isRepG1[state]))
						dist = rep1;
					else
					{
						if (!rc.Bit(isRepG2[state]))
							dist = rep2;
						else
						{
							dist = rep3;
							rep3 = rep2;
						}
						rep2 = rep1;
					}
					rep1 = rep0;
					rep0 = dist;
				}
				len = repLenDecoder.Decode(rc, posState);
				state = state < 7 ? 8 : 11;
			}
			else
			{
				rep3 = rep2;
				rep2 = rep1;
				rep1 = rep0;
				len = lenDecoder.Decode(rc, posState);
				state = state < 7 ? 7 : 10;
				const uint32_t lenState = len > 3 ? 3 : len;
				const uint32_t slot = rc.Tree(posSlot[lenState], 6);
				if (slot < 4)
					rep0 = slot;
				else
				{
					const int directBits = static_cast<int>((slot >> 1) - 1);
					uint32_t dist = (2 | (slot & 1)) << directBits;
					if (slot < 14)
						dist += rc.TreeReverse(posDecoders + dist - slot, directBits);
					else
					{
						dist += rc.Direct(directBits - 4) << 4;
						dist += rc.TreeReverse(align, 4);
					}
					rep0 = dist;
				}
				if (rep0 == 0xFFFFFFFFu)
					break;
			}
			len += 2;
			if (rep0 >= pos)
				return false;
			size_t copy = std::min<size_t>(len, dstLen - pos);
			for (size_t i = 0; i < copy; ++i, ++pos)
				dst[pos] = dst[pos - rep0 - 1];
		}
		return pos == dstLen;
	}

	namespace
	{
		bool Extract(const uint8_t* file, size_t fileSize, int32_t offset, int32_t length, bool compressed, std::vector<uint8_t>& out)
		{
			out.clear();
			if (length <= 0)
				return true;
			if (offset < 0 || static_cast<size_t>(offset) > fileSize)
				return false;
			const size_t available = fileSize - static_cast<size_t>(offset);
			const uint8_t* data = file + offset;
			if (!compressed)
			{
				if (static_cast<size_t>(length) > available)
					return false;
				out.assign(data, data + length);
				return true;
			}
			if (available < 17)
				return false;
			uint32_t ident, actual, packed;
			std::memcpy(&ident, data, 4);
			std::memcpy(&actual, data + 4, 4);
			std::memcpy(&packed, data + 8, 4);
			if (ident != LZMA_IDENT || actual > MAX_LUMP || packed > available - 17)
				return false;
			out.resize(actual);
			return LzmaDecompress(data + 17, packed, data + 12, out.data(), actual);
		}

		struct Reader
		{
			const uint8_t* file;
			size_t fileSize;
			Header header;

			bool Read(int index, std::vector<uint8_t>& out) const
			{
				const Lump& lump = header.lumps[index];
				return Extract(file, fileSize, lump.offset, lump.length, lump.fourCc != 0, out);
			}
		};

		template <typename T> const T* As(const std::vector<uint8_t>& data, size_t& count)
		{
			count = data.size() / sizeof(T);
			return reinterpret_cast<const T*>(data.data());
		}

		bool IsBox(const FileData& out, const Brush& brush)
		{
			if (brush.numSides != 6)
				return false;
			bool seen[6] = {};
			for (int side = 0; side < 6; ++side)
			{
				const Vector& normal = out.planes[out.sides[brush.firstSide + side].plane].normal;
				int slot = -1;
				for (int axis = 0; axis < 3; ++axis)
				{
					if (normal[axis] == 1.0f || normal[axis] == -1.0f)
						slot = axis * 2 + (normal[axis] < 0.0f ? 1 : 0);
				}
				if (slot < 0 || seen[slot])
					return false;
				seen[slot] = true;
			}
			return true;
		}

		bool ReadBrushes(const Reader& reader, FileData& out)
		{
			struct RawPlane { float normal[3]; float dist; int32_t type; };
			struct RawBrush { int32_t firstSide, numSides, contents; };
			struct RawSide { uint16_t plane; int16_t texinfo; int16_t dispinfo; int16_t bevel; };
			static_assert(sizeof(RawPlane) == 20 && sizeof(RawBrush) == 12 && sizeof(RawSide) == 8, "brush layout");

			std::vector<uint8_t> planesRaw, texinfoRaw, brushesRaw, sidesRaw;
			if (!reader.Read(LUMP_PLANES, planesRaw) || !reader.Read(LUMP_TEXINFO, texinfoRaw) || !reader.Read(LUMP_BRUSHES, brushesRaw) || !reader.Read(LUMP_BRUSHSIDES, sidesRaw))
				return false;

			size_t planeCount, brushCount, sideCount;
			const RawPlane* planes = As<RawPlane>(planesRaw, planeCount);
			const RawBrush* brushes = As<RawBrush>(brushesRaw, brushCount);
			const RawSide* sides = As<RawSide>(sidesRaw, sideCount);
			if (planeCount == 0 || texinfoRaw.empty() || brushCount == 0)
				return false;

			out.planes.reserve(planeCount);
			for (size_t i = 0; i < planeCount; ++i)
				out.planes.push_back({ Vector(planes[i].normal[0], planes[i].normal[1], planes[i].normal[2]), planes[i].dist });

			out.surfaceFlags.resize(texinfoRaw.size() / 72);
			for (size_t i = 0; i < out.surfaceFlags.size(); ++i)
				std::memcpy(&out.surfaceFlags[i], texinfoRaw.data() + i * 72 + 64, 4);

			out.sides.reserve(sideCount);
			for (size_t i = 0; i < sideCount; ++i)
			{
				if (sides[i].plane >= planeCount)
					return false;
				out.sides.push_back({ sides[i].plane, static_cast<uint16_t>(sides[i].texinfo), sides[i].bevel != 0 });
			}

			out.brushes.reserve(brushCount);
			for (size_t i = 0; i < brushCount; ++i)
			{
				const RawBrush& raw = brushes[i];
				if (raw.firstSide < 0 || raw.numSides < 0 || static_cast<size_t>(raw.firstSide) + static_cast<size_t>(raw.numSides) > sideCount)
					return false;
				Brush brush{ raw.firstSide, raw.numSides, raw.contents, false };
				brush.box = IsBox(out, brush);
				out.brushes.push_back(brush);
			}
			return true;
		}

		bool ReadDisplacements(const Reader& reader, FileData& out)
		{
			std::vector<uint8_t> facesRaw, vertsRaw, edgesRaw, surfedgesRaw, dispinfoRaw, dispvertsRaw;
			if (!reader.Read(LUMP_FACES, facesRaw) || !reader.Read(LUMP_VERTEXES, vertsRaw) || !reader.Read(LUMP_EDGES, edgesRaw) || !reader.Read(LUMP_SURFEDGES, surfedgesRaw) || !reader.Read(LUMP_DISPINFO, dispinfoRaw) || !reader.Read(LUMP_DISP_VERTS, dispvertsRaw))
				return false;

			struct RawFace
			{
				uint16_t plane;
				uint8_t side;
				uint8_t onNode;
				int32_t firstEdge;
				int16_t numEdges;
				int16_t texinfo;
				int16_t dispinfo;
				int16_t fog;
				uint8_t styles[4];
				int32_t lightOfs;
				float area;
				int32_t lmMins[2];
				int32_t lmSize[2];
				int32_t origFace;
				uint16_t numPrims;
				uint16_t firstPrim;
				uint32_t smoothing;
			};
			static_assert(sizeof(RawFace) == 56, "face layout");
			struct Edge { uint16_t v[2]; };
			struct RawDispVert { float vec[3]; float dist; float alpha; };

			size_t faceCount, vertCount, edgeCount, surfedgeCount, dispvertCount;
			const RawFace* faces = As<RawFace>(facesRaw, faceCount);
			const float* verts = As<float>(vertsRaw, vertCount);
			vertCount /= 3;
			const Edge* edges = As<Edge>(edgesRaw, edgeCount);
			const int32_t* surfedges = As<int32_t>(surfedgesRaw, surfedgeCount);
			const uint8_t* dispinfo = dispinfoRaw.data();
			const size_t dispCount = dispinfoRaw.size() / 176;
			const RawDispVert* dverts = As<RawDispVert>(dispvertsRaw, dispvertCount);

			std::vector<Vector> corners;
			for (size_t fi = 0; fi < faceCount; ++fi)
			{
				const RawFace& face = faces[fi];
				if (face.dispinfo < 0 || static_cast<size_t>(face.dispinfo) >= dispCount || face.numEdges != 4)
					continue;

				corners.clear();
				bool bad = false;
				for (int e = 0; e < face.numEdges; ++e)
				{
					const size_t surfedgeIndex = static_cast<size_t>(face.firstEdge + e);
					if (face.firstEdge < 0 || surfedgeIndex >= surfedgeCount)
					{
						bad = true;
						break;
					}
					const int32_t surfedge = surfedges[surfedgeIndex];
					const size_t edgeIndex = static_cast<size_t>(std::abs(surfedge));
					if (edgeIndex >= edgeCount)
					{
						bad = true;
						break;
					}
					const uint16_t vertex = surfedge >= 0 ? edges[edgeIndex].v[0] : edges[edgeIndex].v[1];
					if (vertex >= vertCount)
					{
						bad = true;
						break;
					}
					corners.emplace_back(verts[vertex * 3], verts[vertex * 3 + 1], verts[vertex * 3 + 2]);
				}
				if (bad)
					continue;

				const uint8_t* info = dispinfo + static_cast<size_t>(face.dispinfo) * 176;
				float start[3];
				int32_t vertStart, power;
				std::memcpy(start, info, 12);
				std::memcpy(&vertStart, info + 12, 4);
				std::memcpy(&power, info + 20, 4);
				if (power < 2 || power > 4)
					continue;

				int best = 0;
				float bestDist = FLT_MAX;
				for (int i = 0; i < 4; ++i)
				{
					const float d = (corners[i] - Vector(start[0], start[1], start[2])).LengthSqr();
					if (d < bestDist)
					{
						bestDist = d;
						best = i;
					}
				}
				const Vector c0 = corners[best], c1 = corners[(best + 1) % 4], c2 = corners[(best + 2) % 4], c3 = corners[(best + 3) % 4];
				const int size = (1 << power) + 1;
				if (vertStart < 0 || static_cast<size_t>(vertStart) + static_cast<size_t>(size) * size > dispvertCount)
					continue;

				int32_t tessellation, contents;
				std::memcpy(&tessellation, info + 24, 4);
				std::memcpy(&contents, info + 32, 4);
				std::vector<Vector> grid;
				grid.resize(static_cast<size_t>(size) * size);
				for (int y = 0; y < size; ++y)
				{
					const float fy = static_cast<float>(y) / static_cast<float>(size - 1);
					const Vector left = c0 + (c1 - c0) * fy;
					const Vector right = c3 + (c2 - c3) * fy;
					for (int x = 0; x < size; ++x)
					{
						const float fx = static_cast<float>(x) / static_cast<float>(size - 1);
						const RawDispVert& dv = dverts[vertStart + y * size + x];
						grid[static_cast<size_t>(y) * size + x] = left + (right - left) * fx + Vector(dv.vec[0], dv.vec[1], dv.vec[2]) * dv.dist;
					}
				}

				const int flags = tessellation < 0 ? tessellation & 0x7FFFFFFF : 0;
				out.displacements.push_back({ std::move(grid), static_cast<size_t>(size), flags, contents });
			}
			return true;
		}

		void ReadModels(const Reader& reader, FileData& out)
		{
			struct RawModel { float mins[3], maxs[3], origin[3]; int32_t headNode, firstFace, numFaces; };
			struct RawNode { int32_t plane; int32_t children[2]; int16_t mins[3], maxs[3]; uint16_t firstFace, numFaces; int16_t area, padding; };
			static_assert(sizeof(RawModel) == 48 && sizeof(RawNode) == 32, "bsp model/node layout");

			std::vector<uint8_t> modelsRaw, nodesRaw, leafsRaw, leafbrushesRaw;
			if (!reader.Read(LUMP_MODELS, modelsRaw) || !reader.Read(LUMP_NODES, nodesRaw) || !reader.Read(LUMP_LEAFS, leafsRaw) || !reader.Read(LUMP_LEAFBRUSHES, leafbrushesRaw))
				return;

			size_t count;
			const RawModel* models = As<RawModel>(modelsRaw, count);
			for (size_t i = 0; i < count; ++i)
				out.models.push_back({ Vector(models[i].mins[0], models[i].mins[1], models[i].mins[2]), Vector(models[i].maxs[0], models[i].maxs[1], models[i].maxs[2]), models[i].headNode });

			const RawNode* nodes = As<RawNode>(nodesRaw, count);
			for (size_t i = 0; i < count; ++i)
				out.nodes.emplace_back(nodes[i].children[0], nodes[i].children[1]);

			const size_t stride = reader.header.lumps[LUMP_LEAFS].version == 0 ? 56 : 32;
			out.leafs.resize(leafsRaw.size() / stride);
			for (size_t i = 0; i < out.leafs.size(); ++i)
			{
				std::memcpy(&out.leafs[i].firstBrush, leafsRaw.data() + i * stride + 24, 2);
				std::memcpy(&out.leafs[i].brushCount, leafsRaw.data() + i * stride + 26, 2);
			}

			const uint16_t* leafBrushes = As<uint16_t>(leafbrushesRaw, count);
			out.leafBrushes.assign(leafBrushes, leafBrushes + count);
		}

		void ReadEntities(const Reader& reader, FileData& out)
		{
			std::vector<uint8_t> raw;
			if (!reader.Read(LUMP_ENTITIES, raw))
				return;
			std::string_view text(reinterpret_cast<const char*>(raw.data()), raw.size());
			while (!text.empty() && text.back() == '\0')
				text.remove_suffix(1);

			size_t pos = 0;
			const auto skipSpace = [&]()
			{
				while (pos < text.size() && std::isspace(static_cast<unsigned char>(text[pos])))
					++pos;
			};
			const auto readQuoted = [&]() -> std::optional<std::string>
			{
				skipSpace();
				if (pos >= text.size() || text[pos] != '"')
					return std::nullopt;
				std::string value;
				for (++pos; pos < text.size() && text[pos] != '"'; ++pos)
				{
					if (text[pos] == '\\' && pos + 1 < text.size())
						++pos;
					value.push_back(text[pos]);
				}
				if (pos >= text.size())
					return std::nullopt;
				++pos;
				return value;
			};

			while ((pos = text.find('{', pos)) != std::string_view::npos)
			{
				++pos;
				EntityKeys entity;
				while (true)
				{
					skipSpace();
					if (pos < text.size() && text[pos] == '}')
						break;
					auto key = readQuoted();
					auto value = key ? readQuoted() : std::nullopt;
					if (!value)
						return;
					entity.pairs.emplace_back(std::move(*key), std::move(*value));
				}
				++pos;
				out.entities.push_back(std::move(entity));
			}
		}

		void ReadStaticProps(const Reader& reader, FileData& out)
		{
			struct RawGameLump { int32_t id; uint16_t flags; uint16_t version; int32_t offset; int32_t length; };
			static_assert(sizeof(RawGameLump) == 16, "game lump layout");
			constexpr size_t NAME_LENGTH = 128;
			constexpr size_t MIN_STRIDE = 56;

			std::vector<uint8_t> directory;
			if (!reader.Read(LUMP_GAME, directory) || directory.size() < 4)
				return;
			int32_t lumpCount;
			std::memcpy(&lumpCount, directory.data(), 4);
			for (int32_t i = 0; i < lumpCount && 4 + (static_cast<size_t>(i) + 1) * sizeof(RawGameLump) <= directory.size(); ++i)
			{
				RawGameLump lump;
				std::memcpy(&lump, directory.data() + 4 + static_cast<size_t>(i) * sizeof(RawGameLump), sizeof(lump));
				if (lump.id != GAME_STATIC_PROPS)
					continue;

				std::vector<uint8_t> data;
				if (!Extract(reader.file, reader.fileSize, lump.offset, lump.length, (lump.flags & 1) != 0, data))
					return;
				size_t pos = 0;
				const auto readCount = [&](size_t stride) -> std::optional<size_t>
				{
					int32_t count;
					if (data.size() - pos < 4)
						return std::nullopt;
					std::memcpy(&count, data.data() + pos, 4);
					pos += 4;
					if (count < 0 || static_cast<size_t>(count) > (data.size() - pos) / stride)
						return std::nullopt;
					return static_cast<size_t>(count);
				};

				const auto names = readCount(NAME_LENGTH);
				if (!names)
					return;
				std::vector<std::string> models;
				for (size_t name = 0; name < *names; ++name, pos += NAME_LENGTH)
				{
					const char* text = reinterpret_cast<const char*>(data.data() + pos);
					models.emplace_back(text, strnlen(text, NAME_LENGTH));
				}
				const auto leafCount = readCount(2);
				if (!leafCount)
					return;
				pos += *leafCount * 2;
				const auto props = readCount(MIN_STRIDE);
				if (!props || *props == 0)
					return;
				const size_t stride = (data.size() - pos) / *props;
				for (size_t prop = 0; prop < *props; ++prop)
				{
					const uint8_t* raw = data.data() + pos + prop * stride;
					float values[6];
					uint16_t type;
					std::memcpy(values, raw, sizeof(values));
					std::memcpy(&type, raw + 24, 2);
					if (type < models.size())
						out.staticProps.push_back({ Vector(values[0], values[1], values[2]), Vector(values[3], values[4], values[5]), models[type], raw[30] });
				}
				return;
			}
		}
	}

	const std::string* EntityKeys::Find(std::string_view key) const
	{
		for (const auto& [name, value] : pairs)
		{
			if (name == key)
				return &value;
		}
		return nullptr;
	}

	std::string_view EntityKeys::Get(std::string_view key) const
	{
		const std::string* value = Find(key);
		return value ? std::string_view(*value) : std::string_view();
	}

	int EntityKeys::GetInt(std::string_view key, int fallback) const
	{
		const std::string* value = Find(key);
		return value ? std::atoi(value->c_str()) : fallback;
	}

	float EntityKeys::GetFloat(std::string_view key, float fallback) const
	{
		const std::string* value = Find(key);
		return value ? std::strtof(value->c_str(), nullptr) : fallback;
	}

	Vector EntityKeys::GetVector(std::string_view key) const
	{
		Vector out(0.0f, 0.0f, 0.0f);
		const std::string* value = Find(key);
		const char* cursor = value ? value->c_str() : "";
		for (int axis = 0; axis < 3; ++axis)
		{
			char* end = nullptr;
			out[axis] = std::strtof(cursor, &end);
			if (end == cursor)
				break;
			cursor = end;
		}
		return out;
	}

	int EntityKeys::GetModel(size_t modelCount) const
	{
		const std::string* value = Find("model");
		if (!value || value->size() < 2 || value->front() != '*')
			return -1;
		const long index = std::strtol(value->c_str() + 1, nullptr, 10);
		return index >= 0 && static_cast<size_t>(index) < modelCount ? static_cast<int>(index) : -1;
	}

	std::vector<int> FileData::ModelBrushes(size_t model) const
	{
		std::vector<int> out;
		if (model >= models.size())
			return out;
		std::vector<int> stack{ models[model].headNode };
		std::vector<bool> visitedNodes(nodes.size());
		std::vector<bool> visitedBrushes(brushes.size());
		while (!stack.empty())
		{
			const int index = stack.back();
			stack.pop_back();
			if (index >= 0)
			{
				if (static_cast<size_t>(index) >= nodes.size() || visitedNodes[index])
					continue;
				visitedNodes[index] = true;
				stack.push_back(nodes[index].first);
				stack.push_back(nodes[index].second);
				continue;
			}
			const size_t leaf = static_cast<size_t>(~index);
			if (leaf >= leafs.size())
				continue;
			for (size_t i = 0; i < leafs[leaf].brushCount && leafs[leaf].firstBrush + i < leafBrushes.size(); ++i)
			{
				const size_t brush = leafBrushes[leafs[leaf].firstBrush + i];
				if (brush >= brushes.size() || visitedBrushes[brush])
					continue;
				visitedBrushes[brush] = true;
				out.push_back(static_cast<int>(brush));
			}
		}
		return out;
	}

	bool ReadFileData(const uint8_t* file, size_t fileSize, FileData& out)
	{
		out = {};
		if (!file || fileSize < sizeof(Header))
			return false;
		Reader reader{ file, fileSize, {} };
		std::memcpy(&reader.header, file, sizeof(Header));
		if (reader.header.ident != 0x50534256 || reader.header.version < 19 || reader.header.version > 21)
			return false;
		if (!ReadBrushes(reader, out) || !ReadDisplacements(reader, out))
			return false;
		ReadModels(reader, out);
		ReadEntities(reader, out);
		ReadStaticProps(reader, out);
		return true;
	}
}
