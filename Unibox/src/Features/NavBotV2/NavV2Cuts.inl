// The baked tiles and their link IDs stay immutable for the lifetime of a map.
// A worker only re-clips tiles whose local cuts/tops changed, reuses the rest of
// the previous cut graph verbatim, then rebuilds derived indices/links.
bool CNavEngineV2::ApplyDoorCutPolicy(ScriptObstacle_t& obstacle) const
{
	if (!obstacle.m_bDoor)
		return false;
	const bool bPermittedBoth = obstacle.m_uOpenDirections
		== (kNavV2DoorFromNegative | kNavV2DoorFromPositive);
	obstacle.m_bActiveCut = obstacle.m_bHasCutClosed && !bPermittedBoth;
	if (obstacle.m_bActiveCut)
		obstacle.m_tCut = obstacle.m_tCutClosed;
	return true;
}

std::vector<CNavEngineV2::ActiveDoorway_t> CNavEngineV2::RequiredActiveDoorways() const
{
	std::vector<ActiveDoorway_t> out;
	out.reserve(m_doorways.size());
	for (size_t i = 0; i < m_doorways.size(); ++i)
	{
		const bool bPermittedBoth = i < m_doorAccess.size()
			&& m_doorAccess[i].directions == (kNavV2DoorFromNegative | kNavV2DoorFromPositive);
		if (!bPermittedBoth)
			out.push_back({ uint32_t(i), m_doorways[i] });
	}
	return out;
}

bool CNavEngineV2::DoorTopologyRevisionCurrent() const
{
	return m_uPublishedDoorTopologyRevision == m_uDoorTopologyRevision;
}

bool CNavEngineV2::DoorTopologyUsable() const
{
	if (m_doorAccess.size() != m_doorways.size() || m_uDoorRegistryCount != m_doorways.size())
		return false;
	if (!DoorTopologyRevisionCurrent())
		return false;
	const auto& published = m_cutGraph ? m_cutGraph->m_activeDoors : m_activeDoors;
	size_t uPub = 0;
	for (size_t i = 0; i < m_doorways.size(); ++i)
	{
		const bool bPermittedBoth = m_doorAccess[i].directions
			== (kNavV2DoorFromNegative | kNavV2DoorFromPositive);
		if (bPermittedBoth)
			continue;
		if (uPub >= published.size())
			return false;
		const auto& a = m_doorways[i];
		const auto& b = published[uPub++];
		if (uint32_t(i) != b.doorIndex
			|| (a.center - b.geometry.center).Length() >= 2.f
			|| (a.pane.mins - b.geometry.pane.mins).Length() >= 2.f
			|| (a.pane.maxs - b.geometry.pane.maxs).Length() >= 2.f
			|| (a.normal - b.geometry.normal).Length() >= 0.01f
			|| std::fabs(a.halfWidth - b.geometry.halfWidth) >= 0.5f)
			return false;
	}
	return uPub == published.size();
}

std::unique_ptr<CNavEngineV2> CNavEngineV2::CutGraph(const CNavEngineV2* prev,
	const std::vector<Pane_t>& prevCuts, const std::vector<DynamicTop_t>& prevTops,
	const std::vector<Pane_t>& cuts, const std::vector<DynamicTop_t>& tops,
	const NavV2AttachedRoot_t* pAttachedRoot, const std::vector<ActiveDoorway_t>& doors,
	uint32_t uDoorRegistryCount) const
{
	using namespace Clipper2Lib;
	auto out = std::make_unique<CNavEngineV2>();
	out->m_activeDoors = doors;
	out->m_uDoorRegistryCount = uDoorRegistryCount;
	out->m_flStepHeight = m_flStepHeight;
	out->m_vCutBaseStart.assign(m_uNodeCount, 0);
	out->m_vCutBaseCount.assign(m_uNodeCount, 0);
	if (prev && prev->m_vCutBaseStart.size() == m_uNodeCount && prev->m_vCutBaseCount.size() == m_uNodeCount)
	{
		out->m_vCutBaseStart = prev->m_vCutBaseStart;
		out->m_vCutBaseCount = prev->m_vCutBaseCount;
	}
	constexpr double scale = 64.;
	auto point = [](const Vector& p) { return Point64(std::llround(p.x * scale), std::llround(p.y * scale)); };
	auto tileKey = [](int tx, int ty) -> uint64_t
	{
		return (uint64_t(uint32_t(tx)) << 32) | uint32_t(ty);
	};
	auto fSamePane = [](const Pane_t& a, const Pane_t& b)
	{
		return (a.mins - b.mins).Length() < 2.f && (a.maxs - b.maxs).Length() < 2.f;
	};
	auto fSameTop = [](const DynamicTop_t& a, const DynamicTop_t& b)
	{
		if (a.m_iArea != b.m_iArea)
			return false;
		for (int i = 0; i < 4; ++i)
			if ((a.m_vCorners[i] - b.m_vCorners[i]).Length() >= 2.f)
				return false;
		return true;
	};
	auto clipPlane = [](std::vector<Vector>& vPoly, int iAxis, float flBound, bool bKeepGreater)
	{
		std::vector<Vector> vOut;
		if (vPoly.empty())
			return;
		vOut.reserve(vPoly.size() + 2);
		for (size_t i = 0; i < vPoly.size(); ++i)
		{
			const Vector& a = vPoly[i];
			const Vector& b = vPoly[(i + 1) % vPoly.size()];
			const bool bInA = bKeepGreater ? a[iAxis] >= flBound : a[iAxis] <= flBound;
			const bool bInB = bKeepGreater ? b[iAxis] >= flBound : b[iAxis] <= flBound;
			if (bInA)
				vOut.push_back(a);
			if (bInA != bInB)
			{
				const float flD = b[iAxis] - a[iAxis];
				const float t = std::fabs(flD) > 1e-8f ? (flBound - a[iAxis]) / flD : 0.f;
				Vector p = a + (b - a) * t;
				p[iAxis] = flBound;
				vOut.push_back(p);
			}
		}
		vPoly.swap(vOut);
	};
	auto fTopBase = [&](const DynamicTop_t& top, std::vector<Vector>& vBase, float& flMinX, float& flMaxX, float& flMinY, float& flMaxY) -> bool
	{
		vBase.clear();
		vBase.reserve(4);
		flMinX = FLT_MAX; flMaxX = -FLT_MAX; flMinY = FLT_MAX; flMaxY = -FLT_MAX;
		for (const auto& c : top.m_vCorners)
		{
			if (!std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.z))
				continue;
			vBase.push_back(c);
			flMinX = std::min(flMinX, c.x); flMaxX = std::max(flMaxX, c.x);
			flMinY = std::min(flMinY, c.y); flMaxY = std::max(flMaxY, c.y);
		}
		if (vBase.size() != 4 || flMaxX - flMinX < 2.f || flMaxY - flMinY < 2.f)
			return false;
		double flSignedArea = 0.0;
		for (size_t i = 0; i < vBase.size(); ++i)
		{
			const Vector& a = vBase[i];
			const Vector& b = vBase[(i + 1) % vBase.size()];
			flSignedArea += double(a.x) * b.y - double(b.x) * a.y;
		}
		if (flSignedArea < 0.0)
			std::reverse(vBase.begin(), vBase.end());
		return true;
	};
	auto fLocalCutIdx = [&](const std::vector<Pane_t>& all, int tx, int ty)
	{
		std::vector<uint32_t> outIdx;
		const float x0 = float(tx) * kTileWorld, x1 = float(tx + 1) * kTileWorld;
		const float y0 = float(ty) * kTileWorld, y1 = float(ty + 1) * kTileWorld;
		for (uint32_t i = 0; i < uint32_t(all.size()); ++i)
			if (all[i].maxs.x > x0 && all[i].mins.x < x1 && all[i].maxs.y > y0 && all[i].mins.y < y1)
				outIdx.push_back(i);
		return outIdx;
	};
	auto fLocalTopIdx = [&](const std::vector<DynamicTop_t>& all, int tx, int ty)
	{
		std::vector<uint32_t> outIdx;
		for (uint32_t i = 0; i < uint32_t(all.size()); ++i)
		{
			std::vector<Vector> vBase;
			float minX, maxX, minY, maxY;
			if (!fTopBase(all[i], vBase, minX, maxX, minY, maxY))
				continue;
			if (tx >= int(std::floor(minX / kTileWorld)) && tx <= int(std::floor(maxX / kTileWorld))
				&& ty >= int(std::floor(minY / kTileWorld)) && ty <= int(std::floor(maxY / kTileWorld)))
				outIdx.push_back(i);
		}
		return outIdx;
	};
	auto fSamePaneSets = [&](const std::vector<uint32_t>& aIdx, const std::vector<Pane_t>& a,
		const std::vector<uint32_t>& bIdx, const std::vector<Pane_t>& b)
	{
		if (aIdx.size() != bIdx.size())
			return false;
		std::vector<uint8_t> used(bIdx.size(), 0);
		for (uint32_t ai : aIdx)
		{
			bool bFound = false;
			for (size_t j = 0; j < bIdx.size(); ++j)
			{
				if (!used[j] && fSamePane(a[ai], b[bIdx[j]]))
				{
					used[j] = 1; bFound = true; break;
				}
			}
			if (!bFound)
				return false;
		}
		return true;
	};
	auto fSameTopSets = [&](const std::vector<uint32_t>& aIdx, const std::vector<DynamicTop_t>& a,
		const std::vector<uint32_t>& bIdx, const std::vector<DynamicTop_t>& b)
	{
		if (aIdx.size() != bIdx.size())
			return false;
		std::vector<uint8_t> used(bIdx.size(), 0);
		for (uint32_t ai : aIdx)
		{
			bool bFound = false;
			for (size_t j = 0; j < bIdx.size(); ++j)
			{
				if (!used[j] && fSameTop(a[ai], b[bIdx[j]]))
				{
					used[j] = 1; bFound = true; break;
				}
			}
			if (!bFound)
				return false;
		}
		return true;
	};
	auto fFindNewTop = [&](const DynamicTop_t& oldTop) -> int
	{
		for (uint32_t j = 0; j < uint32_t(tops.size()); ++j)
			if (fSameTop(oldTop, tops[j]))
				return int(j);
		return -1;
	};
	auto fAppendPadTris = [&](std::vector<NavV2Tri_t>& destTris, const std::vector<Vector>& poly, uint8_t uArea) -> uint32_t
	{
		const uint32_t uStart = uint32_t(destTris.size());
		for (size_t k = 1; k + 1 < poly.size(); ++k)
		{
			NavV2Tri_t r;
			r.m_vA = poly[0]; r.m_vB = poly[k]; r.m_vC = poly[k + 1];
			r.m_iArea = uArea;
			if (TriAreaXY(r) < .05f)
				continue;
			destTris.push_back(r);
		}
		return uint32_t(destTris.size()) - uStart;
	};
	auto fClipTopToTile = [&](const DynamicTop_t& top, int tx, int ty, std::vector<Vector>& poly) -> bool
	{
		std::vector<Vector> vBase;
		float minX, maxX, minY, maxY;
		if (!fTopBase(top, vBase, minX, maxX, minY, maxY))
			return false;
		poly = vBase;
		clipPlane(poly, 0, float(tx) * kTileWorld, true);
		clipPlane(poly, 0, float(tx + 1) * kTileWorld, false);
		clipPlane(poly, 1, float(ty) * kTileWorld, true);
		clipPlane(poly, 1, float(ty + 1) * kTileWorld, false);
		return poly.size() >= 3;
	};

	std::unordered_map<uint64_t, uint32_t> prevTileMap;
	if (prev)
	{
		prevTileMap.reserve(prev->m_vTiles.size() * 2 + 8);
		for (uint32_t ti = 0; ti < uint32_t(prev->m_vTiles.size()); ++ti)
		{
			if (prev->m_vTiles[ti].m_iTx >= kAttachedPadTileTx)
				continue;
			prevTileMap[tileKey(prev->m_vTiles[ti].m_iTx, prev->m_vTiles[ti].m_iTy)] = ti;
		}
	}
	std::unordered_map<uint64_t, uint32_t> baseKeySet;
	baseKeySet.reserve(m_vTiles.size() * 2 + 8);
	for (const auto& tile : m_vTiles)
		baseKeySet.emplace(tileKey(tile.m_iTx, tile.m_iTy), 0);

	for (const auto& tile : m_vTiles)
	{
		auto& dest = out->m_vTiles.emplace_back();
		dest.m_iTx = tile.m_iTx; dest.m_iTy = tile.m_iTy;
		const int tx = tile.m_iTx, ty = tile.m_iTy;
		const auto localCutsNew = fLocalCutIdx(cuts, tx, ty);
		const auto localTopsNew = fLocalTopIdx(tops, tx, ty);
		bool bReuse = false;
		uint32_t uPrevTile = 0;
		if (prev)
		{
			const auto pit = prevTileMap.find(tileKey(tx, ty));
			if (pit != prevTileMap.end() && pit->second < prev->m_vTiles.size())
			{
				uPrevTile = pit->second;
				const auto& pt = prev->m_vTiles[uPrevTile];
				if (pt.m_iTx == tx && pt.m_iTy == ty)
				{
					const auto localCutsOld = fLocalCutIdx(prevCuts, tx, ty);
					const auto localTopsOld = fLocalTopIdx(prevTops, tx, ty);
					bReuse = fSamePaneSets(localCutsOld, prevCuts, localCutsNew, cuts)
						&& fSameTopSets(localTopsOld, prevTops, localTopsNew, tops);
					if (bReuse)
					{
						for (const auto& pr : prev->m_vCutPadRefs)
						{
							if (pr.m_uTile != uPrevTile)
								continue;
							if (pr.m_uTop >= prevTops.size() || fFindNewTop(prevTops[pr.m_uTop]) < 0)
							{
								bReuse = false;
								break;
							}
						}
					}
				}
			}
		}
		if (bReuse)
		{
			dest.m_vTris = prev->m_vTiles[uPrevTile].m_vTris;
			for (const auto& pr : prev->m_vCutPadRefs)
			{
				if (pr.m_uTile != uPrevTile)
					continue;
				const int iNewTop = fFindNewTop(prevTops[pr.m_uTop]);
				out->m_vCutPadRefs.push_back({ uint32_t(iNewTop), 0, pr.m_uStart, pr.m_uCount, tx, ty });
			}
			continue;
		}
		// Base floor triangles clipped against cuts overlapping this tile only.
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			const uint32_t n = tile.m_uNodeBase + i;
			out->m_vCutBaseStart[n] = uint16_t(dest.m_vTris.size());
			const auto& t = tile.m_vTris[i];
			const auto& a = t.m_vA; const auto& b = t.m_vB; const auto& c = t.m_vC;
			Paths64 clips;
			for (uint32_t uCut : localCutsNew)
			{
				const auto& lo = cuts[uCut].mins; const auto& hi = cuts[uCut].maxs;
				if (std::max({a.x,b.x,c.x}) <= lo.x || std::min({a.x,b.x,c.x}) >= hi.x
					|| std::max({a.y,b.y,c.y}) <= lo.y || std::min({a.y,b.y,c.y}) >= hi.y
					|| std::max({a.z,b.z,c.z}) <= lo.z || std::min({a.z,b.z,c.z}) >= hi.z) continue;
				const auto l = point(lo), h = point(hi);
				clips.push_back({ l, Point64(h.x,l.y), h, Point64(l.x,h.y) });
			}
			if (clips.empty())
			{
				dest.m_vTris.push_back(t);
				out->m_vCutBaseCount[n] = 1;
				continue;
			}
			const auto diff = Difference(Paths64{ { point(a), point(b), point(c) } }, clips, FillRule::NonZero);
			Paths64 faces;
			if (diff.empty() || Triangulate(diff, faces) != TriangulateResult::success)
			{
				out->m_vCutBaseCount[n] = 0;
				continue;
			}
			const auto normal = (b-a).Cross(c-a);
			auto lift = [&](const Point64& p)
			{
				const float x = float(p.x/scale), y = float(p.y/scale);
				return Vector(x, y, a.z - (normal.x*(x-a.x) + normal.y*(y-a.y))/normal.z);
			};
			for (const auto& face : faces)
			{
				if (face.size() != 3) continue;
				NavV2Tri_t r;
				r.m_vA = lift(face[0]); r.m_vB = lift(face[1]); r.m_vC = lift(face[2]); r.m_iArea = t.m_iArea;
				if (TriAreaXY(r) < .05f) continue;
				dest.m_vTris.push_back(r);
			}
			out->m_vCutBaseCount[n] = uint16_t(uint32_t(dest.m_vTris.size()) - out->m_vCutBaseStart[n]);
		}
		for (uint32_t uTop : localTopsNew)
		{
			std::vector<Vector> poly;
			if (!fClipTopToTile(tops[uTop], tx, ty, poly))
				continue;
			const uint32_t uStart = uint32_t(dest.m_vTris.size());
			const uint32_t uCount = fAppendPadTris(dest.m_vTris, poly, tops[uTop].m_iArea);
			if (uCount)
				out->m_vCutPadRefs.push_back({ uTop, 0, uStart, uCount, tx, ty });
		}
	}

	// Pad-only tiles outside the baked map grid (rare).
	std::unordered_map<uint64_t, uint32_t> padTileMap;
	for (uint32_t uTop = 0; uTop < uint32_t(tops.size()); ++uTop)
	{
		std::vector<Vector> vBase;
		float minX, maxX, minY, maxY;
		if (!fTopBase(tops[uTop], vBase, minX, maxX, minY, maxY))
			continue;
		const int iTx0 = int(std::floor(minX / kTileWorld));
		const int iTx1 = int(std::floor(maxX / kTileWorld));
		const int iTy0 = int(std::floor(minY / kTileWorld));
		const int iTy1 = int(std::floor(maxY / kTileWorld));
		for (int ty = iTy0; ty <= iTy1; ++ty)
		{
			for (int tx = iTx0; tx <= iTx1; ++tx)
			{
				const uint64_t uKey = tileKey(tx, ty);
				if (baseKeySet.contains(uKey))
					continue;
				std::vector<Vector> poly;
				if (!fClipTopToTile(tops[uTop], tx, ty, poly))
					continue;
				uint32_t uTile = 0;
				const auto it = padTileMap.find(uKey);
				if (it == padTileMap.end())
				{
					uTile = uint32_t(out->m_vTiles.size());
					NavV2Tile_t tNew;
					tNew.m_iTx = tx; tNew.m_iTy = ty;
					out->m_vTiles.push_back(std::move(tNew));
					padTileMap.emplace(uKey, uTile);
				}
				else
				{
					uTile = it->second;
				}
				auto& dest = out->m_vTiles[uTile];
				const uint32_t uStart = uint32_t(dest.m_vTris.size());
				const uint32_t uCount = fAppendPadTris(dest.m_vTris, poly, tops[uTop].m_iArea);
				if (uCount)
					out->m_vCutPadRefs.push_back({ uTop, 0, uStart, uCount, tx, ty });
			}
		}
	}

	std::sort(out->m_vTiles.begin(), out->m_vTiles.end(), [](const NavV2Tile_t& a, const NavV2Tile_t& b)
	{
		if (a.m_iTy != b.m_iTy) return a.m_iTy < b.m_iTy;
		return a.m_iTx < b.m_iTx;
	});
	std::unordered_map<uint64_t, uint32_t> outTileMap;
	outTileMap.reserve(out->m_vTiles.size() * 2 + 8);
	for (uint32_t ti = 0; ti < uint32_t(out->m_vTiles.size()); ++ti)
		outTileMap[tileKey(out->m_vTiles[ti].m_iTx, out->m_vTiles[ti].m_iTy)] = ti;
	for (auto& pr : out->m_vCutPadRefs)
	{
		const auto it = outTileMap.find(tileKey(pr.m_iTx, pr.m_iTy));
		if (it != outTileMap.end())
			pr.m_uTile = it->second;
	}
	std::vector<uint32_t> baseTileOut(m_vTiles.size(), 0);
	for (uint32_t i = 0; i < uint32_t(m_vTiles.size()); ++i)
	{
		const auto it = outTileMap.find(tileKey(m_vTiles[i].m_iTx, m_vTiles[i].m_iTy));
		baseTileOut[i] = it != outTileMap.end() ? it->second : 0;
	}

	uint32_t uAttachedDefsRevision = 0;
	const std::vector<NavV2AttachedPadDef_t>* pAttachedDefs = nullptr;
	if (pAttachedRoot && !pAttachedRoot->m_vDefs.empty())
	{
		pAttachedDefs = &pAttachedRoot->m_vDefs;
		uAttachedDefsRevision = pAttachedRoot->m_uDefsRevision;
		for (uint32_t i = 0; i < uint32_t(pAttachedDefs->size()); ++i)
		{
			const auto& def = (*pAttachedDefs)[size_t(i)];
			NavV2Tile_t tile;
			tile.m_iTx = kAttachedPadTileTx;
			tile.m_iTy = int(i);
			NavV2Tri_t t0;
			t0.m_vA = def.m_vLocalTris[0]; t0.m_vB = def.m_vLocalTris[1]; t0.m_vC = def.m_vLocalTris[2];
			t0.m_iArea = def.m_iArea;
			NavV2Tri_t t1;
			t1.m_vA = def.m_vLocalTris[3]; t1.m_vB = def.m_vLocalTris[4]; t1.m_vC = def.m_vLocalTris[5];
			t1.m_iArea = def.m_iArea;
			if (TriAreaXY(t0) >= .05f)
				tile.m_vTris.push_back(t0);
			if (TriAreaXY(t1) >= .05f)
				tile.m_vTris.push_back(t1);
			out->m_vTiles.push_back(std::move(tile));
		}
	}

	out->AssignNodeIds();
	out->BuildNodeLookup();
	if (pAttachedDefs)
	{
		auto pRt = std::make_unique<NavV2AttachedRuntime_t>();
		pRt->m_uDefsRevision = uAttachedDefsRevision;
		pRt->m_vDynHead.assign(out->m_uNodeCount, kNavV2NoNode);
		for (uint32_t ti = 0; ti < uint32_t(out->m_vTiles.size()); ++ti)
		{
			const auto& tile = out->m_vTiles[ti];
			if (tile.m_iTx != kAttachedPadTileTx || tile.m_uNodeBase >= out->m_uNodeCount)
				continue;
			NavV2AttachedPadRuntime_t pad;
			pad.m_uDefIndex = uint32_t(tile.m_iTy);
			if (pad.m_uDefIndex < pAttachedDefs->size())
				pad.m_uHandle = (*pAttachedDefs)[size_t(pad.m_uDefIndex)].m_uHandle;
			pad.m_uTile = ti;
			pad.m_uNodeBase = tile.m_uNodeBase;
			pad.m_uNodeCount = uint32_t(tile.m_vTris.size());
			if (pad.m_uNodeCount)
				pRt->m_vPads.push_back(pad);
		}
		out->m_pAttachedRuntime = std::move(pRt);
	}
	out->BuildIntraTileAdjacency();
	out->BuildSeamAdjacency(nullptr);
	out->BuildSpatialGrid();

	out->m_vNodeKeep.assign(out->m_uNodeCount, 0);
	out->m_vNodeComp.assign(out->m_uNodeCount, 0);
	out->m_vNodeTier.assign(out->m_uNodeCount, 0);
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		const uint32_t uCount = n < out->m_vCutBaseCount.size() ? out->m_vCutBaseCount[n] : 0;
		if (!uCount)
			continue;
		const uint32_t uBaseTile = m_vNodeTile[n];
		if (uBaseTile >= baseTileOut.size())
			continue;
		const uint32_t uBase = out->m_vTiles[baseTileOut[uBaseTile]].m_uNodeBase + out->m_vCutBaseStart[n];
		for (uint32_t j = 0; j < uCount; ++j)
		{
			const uint32_t uNode = uBase + j;
			out->m_vNodeKeep[uNode] = m_vNodeKeep[n];
			out->m_vNodeComp[uNode] = m_vNodeComp[n];
			out->m_vNodeTier[uNode] = n < m_vNodeTier.size() ? m_vNodeTier[n] : 0;
		}
	}

	auto remap = [&](uint32_t n, const Vector& p)
	{
		if (n >= m_uNodeCount || n >= out->m_vCutBaseCount.size() || !out->m_vCutBaseCount[n])
			return kNavV2NoNode;
		const uint32_t uBaseTile = m_vNodeTile[n];
		if (uBaseTile >= baseTileOut.size())
			return kNavV2NoNode;
		const uint32_t uBase = out->m_vTiles[baseTileOut[uBaseTile]].m_uNodeBase + out->m_vCutBaseStart[n];
		for (uint32_t j = 0; j < out->m_vCutBaseCount[n]; ++j)
		{
			const uint32_t uNode = uBase + j;
			const auto& t = out->m_vTiles[out->m_vNodeTile[uNode]].m_vTris[out->m_vNodeTri[uNode]];
			if (ClosestPointOnTriangleXY(t, p.x, p.y).m_flDist2 < .01f)
				return uNode;
		}
		return kNavV2NoNode;
	};
	for (auto l : m_vLinks)
	{
		if (l.m_uFrom >= m_uNodeCount || l.m_uTo >= m_uNodeCount) continue;
		l.m_uFrom = remap(l.m_uFrom, l.m_vFrom); l.m_uTo = remap(l.m_uTo, l.m_vTo);
		if (l.m_uFrom == kNavV2NoNode || l.m_uTo == kNavV2NoNode) continue;
		const auto& a = l.m_vFrom; const auto& b = l.m_vTo;
		const Vector p=a+l.fromHalf, q=a-l.fromHalf, r=b+l.toHalf, s=b-l.toHalf;
		if (std::any_of(cuts.begin(), cuts.end(), [&](const auto& box)
		{
			return std::max({p.x,q.x,r.x,s.x}) > box.mins.x && std::min({p.x,q.x,r.x,s.x}) < box.maxs.x
				&& std::max({p.y,q.y,r.y,s.y}) > box.mins.y && std::min({p.y,q.y,r.y,s.y}) < box.maxs.y
				&& std::max({p.z,q.z,r.z,s.z}) + (l.m_iType == kNavV2LinkDuckJump ? TFGame::CROUCH_JUMP_REACH : l.m_iType == kNavV2LinkJump ? TFGame::JUMP_APEX : 0.f) > box.mins.z
				&& std::min({p.z,q.z,r.z,s.z}) < box.maxs.z;
		})) continue;
		out->m_vLinks.push_back(l);
	}

	// Pad nodes start unreachable; links to surrounding floor or other pads activate them.
	std::vector<uint8_t> isPadNode(out->m_uNodeCount, 0);
	std::vector<int32_t> nodePad(out->m_uNodeCount, -1);
	std::vector<std::vector<uint32_t>> padNodes(tops.size());
	for (const auto& ref : out->m_vCutPadRefs)
	{
		if (ref.m_uTile >= out->m_vTiles.size() || ref.m_uTop >= padNodes.size())
			continue;
		const uint32_t uBase = out->m_vTiles[ref.m_uTile].m_uNodeBase;
		for (uint32_t j = 0; j < ref.m_uCount; ++j)
		{
			const uint32_t uNode = uBase + ref.m_uStart + j;
			if (uNode >= isPadNode.size())
				continue;
			isPadNode[uNode] = 1;
			nodePad[uNode] = int32_t(ref.m_uTop);
			padNodes[ref.m_uTop].push_back(uNode);
		}
	}
	std::vector<uint8_t> padActive(tops.size(), 0);
	std::vector<uint32_t> padComp(tops.size(), 0);
	std::vector<uint8_t> padTier(tops.size(), 0);
	std::vector<std::pair<uint32_t, uint32_t>> compPairs;
	std::vector<std::pair<uint32_t, uint32_t>> padLinks;
	std::unordered_set<uint64_t> setPadLinks;
	std::deque<uint32_t> vPadQueue;
	auto fActivatePad = [&](uint32_t uTop, uint32_t uFloorComp, uint8_t uTier)
	{
		if (uTop >= padNodes.size() || padNodes[uTop].empty())
			return;
		if (!padActive[uTop])
		{
			padActive[uTop] = 1;
			padComp[uTop] = uFloorComp;
			padTier[uTop] = uTier;
			vPadQueue.push_back(uTop);
			for (uint32_t uNode : padNodes[uTop])
			{
				out->m_vNodeKeep[uNode] = 1;
				out->m_vNodeComp[uNode] = uFloorComp;
				out->m_vNodeTier[uNode] = uTier;
			}
			return;
		}
		if (uFloorComp != padComp[uTop])
			compPairs.emplace_back(padComp[uTop], uFloorComp);
		if (uTier < padTier[uTop])
		{
			padTier[uTop] = uTier;
			for (uint32_t uNode : padNodes[uTop])
				out->m_vNodeTier[uNode] = uTier;
		}
	};
	auto fAddPadLink = [&](uint32_t uFrom, uint32_t uTo, uint8_t uType, const Vector& vFrom, const Vector& vTo,
		const Vector& fromHalf, const Vector& toHalf) -> bool
	{
		if (uFrom >= out->m_uNodeCount || uTo >= out->m_uNodeCount || setPadLinks.size() >= 2048
			|| out->CrossesDoor(vFrom, vTo))
			return false;
		const uint64_t uKey = (uint64_t(uFrom) << 32) | uint64_t(uTo);
		if (!setPadLinks.insert(uKey).second)
			return false;
		NavV2Link_t l;
		l.m_uFrom = uFrom; l.m_uTo = uTo; l.m_iType = uType;
		l.m_vFrom = vFrom; l.m_vTo = vTo;
		l.fromHalf = fromHalf; l.toHalf = toHalf;
		out->m_vLinks.push_back(l);
		return true;
	};
	static constexpr float s_aPadProbe[] = { 30.f, 34.f, 38.f, 42.f, 46.f, 50.f, 56.f, 62.f, 70.f, 78.f, 88.f, 100.f, 114.f, 130.f, 148.f };
	// At a probe outside the cut hole there can be overlapping floors at
	// different heights (e.g. the room below a spawn floor). Prefer the highest
	// surface under the probe so a jump/drop lands on the adjacent floor rather
	// than the storey below it.
	auto fQueryFloor = [&](float qx, float qy, float flMinZ, float flMaxZ, float flRadius,
		uint32_t uIgnore, uint32_t& uOutNode, Vector& vOutPoint, int iFromPad = -1) -> bool
	{
		if (out->m_iSpatialW <= 0 || out->m_iSpatialH <= 0 || out->m_vSpatialOffsets.empty())
			return false;
		const int x0 = std::clamp(int(std::floor((qx - flRadius - out->m_flSpatialMinX) / kSpatialCell)), 0, out->m_iSpatialW - 1);
		const int x1 = std::clamp(int(std::floor((qx + flRadius - out->m_flSpatialMinX) / kSpatialCell)), 0, out->m_iSpatialW - 1);
		const int y0 = std::clamp(int(std::floor((qy - flRadius - out->m_flSpatialMinY) / kSpatialCell)), 0, out->m_iSpatialH - 1);
		const int y1 = std::clamp(int(std::floor((qy + flRadius - out->m_flSpatialMinY) / kSpatialCell)), 0, out->m_iSpatialH - 1);
		const float flR2 = flRadius * flRadius;
		float flBestZ = -FLT_MAX, flBest2 = FLT_MAX;
		bool bFound = false;
		for (int y = y0; y <= y1; ++y)
		{
			for (int x = x0; x <= x1; ++x)
			{
				const size_t uCell = size_t(y) * out->m_iSpatialW + size_t(x);
				const uint32_t uBeg = out->m_vSpatialOffsets[uCell];
				const uint32_t uEnd = out->m_vSpatialOffsets[uCell + 1];
				for (uint32_t k = uBeg; k < uEnd; ++k)
				{
					const uint32_t uNode = out->m_vSpatialNodes[k];
					if (uNode == uIgnore || uNode >= out->m_vNodeTile.size() || uNode >= isPadNode.size())
						continue;
					if (isPadNode[uNode])
					{
						if (iFromPad < 0 || nodePad[uNode] == iFromPad)
							continue;
					}
					else if (!out->m_vNodeKeep[uNode])
						continue;
					const uint32_t uTile = out->m_vNodeTile[uNode];
					const uint32_t uTri = out->m_vNodeTri[uNode];
					if (uTile >= out->m_vTiles.size() || uTri >= out->m_vTiles[uTile].m_vTris.size())
						continue;
					const ClosestPoint_t cp = ClosestPointOnTriangleXY(out->m_vTiles[uTile].m_vTris[uTri], qx, qy);
					if (cp.m_flZ < flMinZ || cp.m_flZ > flMaxZ || cp.m_flDist2 > flR2)
						continue;
					if (!bFound || cp.m_flZ > flBestZ + 0.5f
						|| (std::fabs(cp.m_flZ - flBestZ) <= 0.5f && cp.m_flDist2 < flBest2))
					{
						bFound = true;
						flBestZ = cp.m_flZ;
						flBest2 = cp.m_flDist2;
						uOutNode = uNode;
						vOutPoint = { cp.m_flX, cp.m_flY, cp.m_flZ };
					}
				}
			}
		}
		return bFound;
	};
	for (const auto& ref : out->m_vCutPadRefs)
	{
		if (ref.m_uTop >= tops.size() || ref.m_uTile >= out->m_vTiles.size())
			continue;
		const float flMaxRise = TFGame::CROUCH_JUMP_REACH;
		const auto& dest = out->m_vTiles[ref.m_uTile];
		for (uint32_t j = 0; j < ref.m_uCount; ++j)
		{
			const uint32_t uPadNode = dest.m_uNodeBase + ref.m_uStart + j;
			const NavV2Tri_t& tr = dest.m_vTris[ref.m_uStart + j];
			const Vector vCentroid = (tr.m_vA + tr.m_vB + tr.m_vC) / 3.f;
			for (int e = 0; e < 3; ++e)
			{
				out->ForEachUncoveredEdgeFragment(uPadNode, uint8_t(e), [&](const Vector& va, const Vector& vb)
				{
					const float flDX = vb.x - va.x, flDY = vb.y - va.y;
					const float flLen = std::sqrt(flDX * flDX + flDY * flDY);
					if (flLen < 3.f)
						return;
					const Vector vSpan = vb - va;
					auto fContainedHalf = [&](const Vector& p) -> Vector
					{
						const float flLen2 = flDX * flDX + flDY * flDY;
						const float flT = flLen2 > 1e-8f
							? std::clamp(((p.x - va.x) * flDX + (p.y - va.y) * flDY) / flLen2, 0.f, 1.f)
							: 0.f;
						return vSpan * std::min(flT, 1.f - flT);
					};
					const Vector vMid = (va + vb) * 0.5f;
					float flOutX = -flDY / flLen, flOutY = flDX / flLen;
					if ((vMid.x - vCentroid.x) * flOutX + (vMid.y - vCentroid.y) * flOutY < 0.f)
					{
						flOutX = -flOutX; flOutY = -flOutY;
					}
					const int iSamples = std::max(1, int(std::ceil(flLen / 32.f)));
					for (int s = 0; s < iSamples; ++s)
					{
						const float t = (float(s) + 0.5f) / float(iSamples);
						const Vector p = va + (vb - va) * t;
						uint32_t uFloor = kNavV2NoNode;
						Vector vHit = {};
						// The hull-expanded cut and inset top leave an artificial strip.
						// Bridge only that strip, never a distant ledge found by a jump probe.
						constexpr float margin = TFGame::HULL_HALF_WIDTH + 6.f;
						if (fQueryFloor(p.x + flOutX * margin, p.y + flOutY * margin,
							p.z - m_flStepHeight, p.z + m_flStepHeight, kCellSize, uPadNode, uFloor, vHit, int(ref.m_uTop)))
						{
							if (setPadLinks.size() + 2 <= 2048 && fAddPadLink(uFloor, uPadNode, kNavV2LinkStep, vHit, p, {}, {}))
							{
								fAddPadLink(uPadNode, uFloor, kNavV2LinkStep, p, vHit, {}, {});
								if (isPadNode[uFloor])
								{
									padLinks.emplace_back(uint32_t(nodePad[uFloor]), ref.m_uTop);
									padLinks.emplace_back(ref.m_uTop, uint32_t(nodePad[uFloor]));
								}
								else
									fActivatePad(ref.m_uTop, out->m_vNodeComp[uFloor], 0);
							}
							continue;
						}
						const float flJumpMinZ = p.z - TFGame::CROUCH_JUMP_REACH - 0.5f;
						for (const float flDist : s_aPadProbe)
						{
							const float qx = p.x + flOutX * flDist, qy = p.y + flOutY * flDist;
							if (fQueryFloor(qx, qy, flJumpMinZ, p.z - 0.5f, 16.f, uPadNode, uFloor, vHit, int(ref.m_uTop)))
								break;
						}
						const bool bWithinJump = uFloor != kNavV2NoNode;
						if (uFloor == kNavV2NoNode)
						{
							for (const float flDist : s_aPadProbe)
							{
								const float qx = p.x + flOutX * flDist, qy = p.y + flOutY * flDist;
								if (fQueryFloor(qx, qy, p.z - kMaxDrop, p.z - 0.5f, 16.f, uPadNode, uFloor, vHit, int(ref.m_uTop)))
									break;
							}
						}
						if (uFloor == kNavV2NoNode)
							continue;
						const float flRise = p.z - vHit.z;
						if (flRise <= 0.5f || flRise > kMaxDrop)
							continue;
						const float flGap = std::hypot(p.x - vHit.x, p.y - vHit.y);
						const uint32_t uFloorComp = out->m_vNodeComp[uFloor];
						const Vector vHalf = fContainedHalf(p);
						if (bWithinJump && flRise <= flMaxRise + .01f && TFGame::CanJumpAcross(flGap, flRise, kLinkRunSpeed))
						{
							const bool bDuck = flRise > TFGame::JUMP_APEX;
							const uint8_t uType = bDuck ? kNavV2LinkDuckJump : kNavV2LinkJump;
							if (fAddPadLink(uFloor, uPadNode, uType, vHit, p, {}, vHalf))
							{
								if (isPadNode[uFloor])
									padLinks.emplace_back(uint32_t(nodePad[uFloor]), ref.m_uTop);
								else
									fActivatePad(ref.m_uTop, uFloorComp, bDuck ? uint8_t(2) : uint8_t(1));
							}
						}
						if (flRise > m_flStepHeight && TFGame::CanWalkOffAcross(flGap, flRise, kLinkRunSpeed))
						{
							if (fAddPadLink(uPadNode, uFloor, kNavV2LinkDrop, p, vHit, vHalf, {}))
							{
								if (isPadNode[uFloor])
									padLinks.emplace_back(ref.m_uTop, uint32_t(nodePad[uFloor]));
								else if (padActive[ref.m_uTop] && uFloorComp != padComp[ref.m_uTop])
									compPairs.emplace_back(padComp[ref.m_uTop], uFloorComp);
							}
						}
					}
				});
			}
		}
	}
	for (int iPass = 0; iPass < int(tops.size()) + 4; ++iPass)
	{
		bool bChanged = false;
		while (!vPadQueue.empty())
		{
			const uint32_t uTop = vPadQueue.front();
			vPadQueue.pop_front();
			if (uTop >= padNodes.size() || !padActive[uTop])
				continue;
			for (const uint32_t uNode : padNodes[uTop])
			{
				if (uNode >= out->m_vEdges.size())
					continue;
				out->ForEachWalkPortal(uNode, [&](uint32_t uNb, uint8_t, uint16_t, uint16_t)
				{
					if (uNb == kNavV2NoNode || uNb >= isPadNode.size() || !isPadNode[uNb])
						return;
					const uint32_t uOther = uint32_t(nodePad[uNb]);
					if (uOther >= padActive.size())
						return;
					if (!padActive[uOther])
					{
						fActivatePad(uOther, padComp[uTop], padTier[uTop]);
						bChanged = true;
					}
					else if (padComp[uOther] != padComp[uTop])
						compPairs.emplace_back(padComp[uTop], padComp[uOther]);
				});
			}
		}
		for (const auto& [uFrom, uTo] : padLinks)
		{
			if (padActive[uFrom] && !padActive[uTo])
			{
				fActivatePad(uTo, padComp[uFrom], padTier[uFrom]);
				bChanged = true;
			}
		}
		if (!bChanged && vPadQueue.empty())
			break;
	}
	for (const auto& [uFrom, uTo] : padLinks)
	{
		if (padActive[uFrom] && padActive[uTo] && padComp[uFrom] != padComp[uTo])
			compPairs.emplace_back(padComp[uFrom], padComp[uTo]);
	}
	// Door panes are the last cuts. Only reconnect floor that existed through the
	// aperture before clipping; never bridge a wall, a gap or another active cut.
	for (uint32_t di = 0; di < doors.size(); ++di)
	{
		const uint32_t uCanonicalDoor = doors[di].doorIndex;
		const auto& d = doors[di].geometry;
		const Vector tangent{ -d.normal.y, d.normal.x, 0.f };
		const float usable = d.halfWidth - TFGame::HULL_HALF_WIDTH * (std::fabs(tangent.x) + std::fabs(tangent.y));
		if (usable < 0.f || !std::isfinite(usable)) continue;
		const int samples = std::clamp(int(std::ceil(usable / 16.f)), 1, 32);
		for (int sample = -samples; sample <= samples; ++sample)
		{
			const Vector mid = d.center + tangent * (usable * float(sample) / float(samples + 1));
			uint32_t nodes[2]{};
			Vector ends[2]{};
			auto findSide = [&](int side) -> bool
			{
				const Vector dir = d.normal * (side ? 1.f : -1.f);
				float dist = FLT_MAX;
				for (int axis = 0; axis < 2; ++axis)
				{
					if (std::fabs(dir[axis]) < 1e-5f) continue;
					const float edge = dir[axis] > 0 ? d.pane.maxs[axis] : d.pane.mins[axis];
					dist = std::min(dist, (edge - mid[axis]) / dir[axis]);
				}
				if (!(dist > 0.f && dist < 4096.f)) return false;
				const Vector q = mid + dir * (dist + 2.f);
				return fQueryFloor(q.x, q.y, q.z - m_flStepHeight, q.z + m_flStepHeight,
					1.f, kNavV2NoNode, nodes[side], ends[side]) && (ends[side] - mid).Dot(dir) > 0.f;
			};
			if (!findSide(0) || !findSide(1) || nodes[0] == nodes[1]
				|| std::fabs(ends[0].z - ends[1].z) > m_flStepHeight) continue;
			bool valid = true;
			for (size_t ci = 0; ci < cuts.size(); ++ci)
				if (ci != cuts.size() - doors.size() + di && IntersectsPane(ends[0], ends[1], cuts[ci]))
				{
					valid = false;
					break;
				}
			const Vector delta = ends[1] - ends[0];
			const int steps = std::max(2, int(std::ceil(delta.Length2D() / kCellSize)));
			for (int j = 1; valid && j < steps; ++j)
			{
				const Vector q = ends[0] + delta * (float(j) / float(steps));
				uint32_t node{};
				Vector hit{};
				float distance{};
				valid = QueryNearestSurface(q.x, q.y, q.z - m_flStepHeight, q.z + m_flStepHeight,
					.1f, kNavV2NoNode, node, hit, distance) && distance <= .1f && m_vNodeKeep[node];
			}
			if (!valid) continue;
			for (int side = 0; side < 2; ++side)
			{
				const Vector& entry = ends[side];
				DoorCrossing_t crossing{ uCanonicalDoor, nodes[side], nodes[1-side], entry, ends[1-side],
					side ? kNavV2DoorFromPositive : kNavV2DoorFromNegative, {} };
				out->m_doorCrossings.push_back(std::move(crossing));
			}
			if (out->m_vNodeComp[nodes[0]] != out->m_vNodeComp[nodes[1]])
				compPairs.emplace_back(out->m_vNodeComp[nodes[0]], out->m_vNodeComp[nodes[1]]);
		}
	}
	if (!compPairs.empty())
	{
		uint32_t uMaxComp = 0;
		for (const uint32_t c : out->m_vNodeComp)
			uMaxComp = std::max(uMaxComp, c);
		std::vector<uint32_t> parent(size_t(uMaxComp) + 1);
		for (uint32_t i = 0; i < parent.size(); ++i)
			parent[i] = i;
		auto fFind = [&](uint32_t x)
		{
			uint32_t r = x;
			while (parent[r] != r)
				r = parent[r];
			while (parent[x] != x)
			{
				const uint32_t n = parent[x];
				parent[x] = r;
				x = n;
			}
			return r;
		};
		for (const auto& [a, b] : compPairs)
		{
			const uint32_t ra = fFind(a), rb = fFind(b);
			if (ra != rb)
				parent[rb] = ra;
		}
		for (uint32_t& c : out->m_vNodeComp)
			c = fFind(c);
	}

	out->BuildRoutingGraph();
	if (out->m_pAttachedRuntime)
		out->m_pAttachedRuntime->m_uBaseArcCount = uint32_t(out->m_arcs.size());
	const auto& sStageDir = m_sStageDir;
	if (!sStageDir.empty())
	{
		std::vector<NavStage::Box_t> vBoxes;
		for (const auto& cut : cuts)
		{
			NavStage::Box_t b{};
			b.mins[0]=cut.mins.x; b.mins[1]=cut.mins.y; b.mins[2]=cut.mins.z;
			b.maxs[0]=cut.maxs.x; b.maxs[1]=cut.maxs.y; b.maxs[2]=cut.maxs.z;
			b.kind = 0;
			vBoxes.push_back(b);
		}
		for (const auto& top : tops)
		{
			NavStage::Box_t b{};
			b.mins[0]=b.mins[1]=b.mins[2]=FLT_MAX;
			b.maxs[0]=b.maxs[1]=b.maxs[2]=-FLT_MAX;
			for (const auto& c : top.m_vCorners)
			{
				b.mins[0]=std::min(b.mins[0],c.x); b.mins[1]=std::min(b.mins[1],c.y); b.mins[2]=std::min(b.mins[2],c.z);
				b.maxs[0]=std::max(b.maxs[0],c.x); b.maxs[1]=std::max(b.maxs[1],c.y); b.maxs[2]=std::max(b.maxs[2],c.z);
			}
			b.kind = 1;
			vBoxes.push_back(b);
		}
		NavStage::Write(NavStage::File(sStageDir, "cuts.bin"), "NVB1", vBoxes);
		NavStage::WriteTileTriangles(NavStage::File(sStageDir, "cutgraph.bin"), out->m_vTiles);
	}
	out->m_ePhase = EPhase::Ready;
	return out;
}

void CNavEngineV2::SetDoorBlocked(int index, bool blocked)
{
	std::erase(m_closedDoors, index);
	if (blocked) m_closedDoors.push_back(index);
	// Stuck-door observation is diagnostic/fallback state only; directional
	// trigger permission remains authoritative for scripted doors.
	for (size_t oi = 0; oi < m_vScriptObstacles.size(); ++oi)
	{
		auto& ob = m_vScriptObstacles[oi];
		if (ob.m_iEntIndex == index && !ob.m_bDoor)
		{
			QueueScriptObstacle(int(oi), true);
			break;
		}
	}
	NavV2MarkMailboxBits(g_dynamicMailbox.discoverBits, g_dynamicMailbox.discoverSummary, index);
	m_bCutsDirty = true;
	m_nextCutTick = 0;
}

void CNavEngineV2::UpdateCuts(CTFPlayer* local)
{
	if (m_bReleaseBaseDeferred && m_cutGraph)
		ReleaseBaseRouting();
	ConsumeDoorLifecycle();
	const bool bTeamChanged = local && local->m_iTeamNum() != m_iLocalTeam;
	if (local)
		m_iLocalTeam = local->m_iTeamNum();
	if (bTeamChanged)
	{
		m_doorPolicyDirty = true;
		++m_revision;
		m_bCutsDirty = true;
		// Team filters/opening permissions change with the local team even when
		// every door pose is stationary. Force one revalidation per door.
		for (size_t oi = 0; oi < m_vScriptObstacles.size(); ++oi)
		{
			if (!m_vScriptObstacles[oi].m_bDoor)
				continue;
			QueueScriptObstacle(int(oi), true);
		}
	}
	// ------------------------------------------------------------------
	// Object-attached tracktrain tops. Def geometry is local to the train;
	// each frame the live transform moves the graph triangles directly and only
	// the pad boundary links to nearby static nav nodes are re-evaluated.
	// ------------------------------------------------------------------
	if (!m_pAttachedRoot)
		m_pAttachedRoot = std::make_unique<NavV2AttachedRoot_t>();
	auto& tAttachedState = *m_pAttachedRoot;
	tAttachedState.m_uNotifyCount = g_attachedMailbox.notifyCount.load(std::memory_order_relaxed);

	auto fAttachedEntityAt = [&](int iIndex) -> CBaseEntity*
	{
		if (!I::ClientEntityList || iIndex <= 0)
			return nullptr;
		return reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(iIndex));
	};
	auto fBuildAttachedDef = [&](CBaseEntity* ent, int iIndex,
		NavV2AttachedPadDef_t& def, NavV2Transform_t& outXt) -> bool
	{
		if (!ent || iIndex <= 0 || ent->GetClassID() != ETFClassID::CFuncTrackTrain || ent->IsDormant())
			return false;
		ICollideable* pCol = ent->GetCollideable();
		if (!pCol || !pCol->IsSolid() || (pCol->GetSolidFlags() & FSOLID_TRIGGER))
			return false;
		const Vector vMins = pCol->OBBMins(), vMaxs = pCol->OBBMaxs();
		if (!std::isfinite(vMins.x) || !std::isfinite(vMins.y) || !std::isfinite(vMins.z)
			|| !std::isfinite(vMaxs.x) || !std::isfinite(vMaxs.y) || !std::isfinite(vMaxs.z))
			return false;
		const Vector size = vMaxs - vMins;
		if (size.x < 64.f || size.y < 64.f || size.z > 80.f)
			return false;
		const float flInset = std::min(6.f, 0.15f * std::min(size.x, size.y));
		const float x0 = vMins.x + flInset, x1 = vMaxs.x - flInset;
		const float y0 = vMins.y + flInset, y1 = vMaxs.y - flInset;
		if (x1 - x0 < 4.f || y1 - y0 < 4.f)
			return false;
		const matrix3x4& mat = pCol->CollisionToWorldTransform();
		for (int r = 0; r < 3; ++r)
			for (int cc = 0; cc < 4; ++cc)
				if (!std::isfinite(mat[r][cc]))
					return false;
		def = NavV2AttachedPadDef_t{};
		def.m_uHandle = uint32_t(ent->GetRefEHandle().ToInt());
		def.m_iEntIndex = iIndex;
		def.m_iArea = kNavV2AreaStand;
		def.m_vLocalTris[0] = { x0, y0, vMaxs.z }; def.m_vLocalTris[1] = { x1, y0, vMaxs.z }; def.m_vLocalTris[2] = { x1, y1, vMaxs.z };
		def.m_vLocalTris[3] = { x0, y0, vMaxs.z }; def.m_vLocalTris[4] = { x1, y1, vMaxs.z }; def.m_vLocalTris[5] = { x0, y1, vMaxs.z };
		std::memcpy(outXt.m, &mat, sizeof(mat));
		return true;
	};
	auto fReadAttachedTransform = [&](CBaseEntity* ent, int iIndex,
		uint32_t uExpectedHandle, NavV2Transform_t& outXt) -> bool
	{
		if (!ent || iIndex <= 0 || ent->GetClassID() != ETFClassID::CFuncTrackTrain || ent->IsDormant())
			return false;
		if (uint32_t(ent->GetRefEHandle().ToInt()) != uExpectedHandle)
			return false;
		ICollideable* pCol = ent->GetCollideable();
		if (!pCol || !pCol->IsSolid() || (pCol->GetSolidFlags() & FSOLID_TRIGGER))
			return false;
		const matrix3x4& mat = pCol->CollisionToWorldTransform();
		for (int r = 0; r < 3; ++r)
			for (int cc = 0; cc < 4; ++cc)
				if (!std::isfinite(mat[r][cc]))
					return false;
		std::memcpy(outXt.m, &mat, sizeof(mat));
		return true;
	};
	auto fSameAttachedDef = [](const NavV2AttachedPadDef_t& a, const NavV2AttachedPadDef_t& b) -> bool
	{
		if (a.m_uHandle != b.m_uHandle || a.m_iEntIndex != b.m_iEntIndex || a.m_iArea != b.m_iArea)
			return false;
		for (int vi = 0; vi < 6; ++vi)
			if ((a.m_vLocalTris[vi] - b.m_vLocalTris[vi]).LengthSqr() > 0.01f)
				return false;
		return true;
	};
	bool bAttachedDefsChanged = false;
	bool bAnyAttachedDirty = false;
	auto fSetAttachedPose = [&](size_t di, bool bValid, const NavV2Transform_t& xt)
	{
		if (di >= tAttachedState.m_vTransforms.size())
			tAttachedState.m_vTransforms.resize(tAttachedState.m_vDefs.size());
		if (di >= tAttachedState.m_vTransformValid.size())
			tAttachedState.m_vTransformValid.resize(tAttachedState.m_vDefs.size(), 0);
		const bool bWasValid = tAttachedState.m_vTransformValid[di] != 0;
		const bool bChanged = bWasValid != bValid
			|| (bValid && std::memcmp(tAttachedState.m_vTransforms[di].m, xt.m, sizeof(xt.m)) != 0);
		if (!bChanged)
			return;
		tAttachedState.m_vTransforms[di] = xt;
		tAttachedState.m_vTransformValid[di] = bValid ? 1 : 0;
		bAnyAttachedDirty = true;
	};
	auto fRebuildAttachedIndex = [&](int iIndex)
	{
		if (iIndex <= 0 || iIndex >= 4096)
			return;
		CBaseEntity* ent = fAttachedEntityAt(iIndex);
		++tAttachedState.m_uReconcileReads;
		NavV2AttachedPadDef_t def{};
		NavV2Transform_t xt{};
		const bool bValid = fBuildAttachedDef(ent, iIndex, def, xt);
		int iFound = -1;
		for (size_t di = 0; di < tAttachedState.m_vDefs.size(); ++di)
			if (tAttachedState.m_vDefs[di].m_iEntIndex == iIndex)
			{
				iFound = int(di);
				break;
			}
		if (bValid)
		{
			if (iFound < 0)
			{
				tAttachedState.m_vDefs.push_back(def);
				tAttachedState.m_vTransforms.push_back(xt);
				tAttachedState.m_vTransformValid.push_back(1);
				bAttachedDefsChanged = true;
				bAnyAttachedDirty = true;
			}
			else
			{
				const size_t di = size_t(iFound);
				if (!fSameAttachedDef(tAttachedState.m_vDefs[di], def))
				{
					tAttachedState.m_vDefs[di] = def;
					bAttachedDefsChanged = true;
				}
				fSetAttachedPose(di, true, xt);
			}
		}
		else if (iFound >= 0)
		{
			const size_t di = size_t(iFound);
			tAttachedState.m_vDefs.erase(tAttachedState.m_vDefs.begin() + ptrdiff_t(di));
			if (di < tAttachedState.m_vTransforms.size())
				tAttachedState.m_vTransforms.erase(tAttachedState.m_vTransforms.begin() + ptrdiff_t(di));
			if (di < tAttachedState.m_vTransformValid.size())
				tAttachedState.m_vTransformValid.erase(tAttachedState.m_vTransformValid.begin() + ptrdiff_t(di));
			bAttachedDefsChanged = true;
			bAnyAttachedDirty = true;
		}
	};
	auto fDrainMailboxMasks = [](NavV2EntityMailbox_t& mailbox,
		std::array<uint64_t, 64>& dirty, std::array<uint64_t, 64>& rebuild,
		std::array<uint64_t, 64>& discover)
	{
		auto fGrab = [](std::array<std::atomic<uint64_t>, 64>& bits,
			std::atomic<uint64_t>& summary, std::array<uint64_t, 64>& out)
		{
			uint64_t words = summary.exchange(0, std::memory_order_acq_rel);
			while (words)
			{
				const unsigned uWord = unsigned(std::countr_zero(words));
				words &= words - 1;
				out[uWord] |= bits[uWord].exchange(0, std::memory_order_acq_rel);
			}
		};
		fGrab(mailbox.dirtyBits, mailbox.dirtySummary, dirty);
		fGrab(mailbox.rebuildBits, mailbox.rebuildSummary, rebuild);
		fGrab(mailbox.discoverBits, mailbox.discoverSummary, discover);
	};
	auto fForEachWordBit = [](const std::array<uint64_t, 64>& mask, auto&& fn)
	{
		for (unsigned uWord = 0; uWord < 64; ++uWord)
		{
			uint64_t bits = mask[uWord];
			while (bits)
			{
				const unsigned uBit = unsigned(std::countr_zero(bits));
				bits &= bits - 1;
				fn(int(uWord * 64 + uBit));
			}
		}
	};
	std::array<uint64_t, 64> attDirtyM{}, attRebuildM{}, attDiscoverM{};
	fDrainMailboxMasks(g_attachedMailbox, attDirtyM, attRebuildM, attDiscoverM);
	std::array<uint64_t, 64> attFullM{};
	for (size_t w = 0; w < 64; ++w)
		attFullM[w] = attRebuildM[w] | attDiscoverM[w];
	fForEachWordBit(attFullM, [&](int iIndex) { fRebuildAttachedIndex(iIndex); });
	std::array<uint64_t, 64> attDirtyOnlyM{};
	for (size_t w = 0; w < 64; ++w)
		attDirtyOnlyM[w] = attDirtyM[w] & ~attFullM[w];
	fForEachWordBit(attDirtyOnlyM, [&](int iIndex)
	{
		for (size_t di = 0; di < tAttachedState.m_vDefs.size(); ++di)
		{
			const auto& def = tAttachedState.m_vDefs[di];
			if (def.m_iEntIndex != iIndex)
				continue;
			++tAttachedState.m_uReconcileReads;
			CBaseEntity* ent = fAttachedEntityAt(iIndex);
			NavV2Transform_t xt{};
			const bool bValid = fReadAttachedTransform(ent, iIndex, def.m_uHandle, xt);
			if (bValid)
				fSetAttachedPose(di, true, xt);
			else
				fSetAttachedPose(di, false, NavV2Transform_t{});
			break;
		}
	});
	bool bFloorsChangedEvent = false;
	bool bMeshTopsChangedEvent = false;
	if (local && I::GlobalVars && I::ClientEntityList)
	{
		const int iTeam = local->m_iTeamNum();
		const int iNow = I::GlobalVars->tickcount;
		auto fReconcileCandidate = [&](int iIndex) -> bool
		{
			if (iIndex <= 0 || iIndex >= 4096)
				return false;
			auto& cand = m_aEntityCandidates[size_t(iIndex)];
			CBaseEntity* ent = fAttachedEntityAt(iIndex);
			uint32_t uHandle = 0;
			int iClass = 0;
			if (ent && !ent->IsPlayer())
			{
				uHandle = uint32_t(ent->GetRefEHandle().ToInt());
				if (uHandle)
					iClass = int(ent->GetClassID());
			}
			const bool bValid = uHandle != 0;
			if (cand.m_uHandle == uHandle && cand.m_iClass == iClass && cand.m_bValid == bValid)
				return false;
			cand.m_uHandle = uHandle;
			cand.m_iClass = iClass;
			cand.m_bValid = bValid;
			return true;
		};
		auto fRefreshDynamicIndex = [&](int iIndex)
		{
			bool bChanged = false;
			if (fReconcileCandidate(iIndex))
			{
				bChanged = true;
				if (!m_vScriptObstacles.empty())
					m_bScriptObstaclesNeedMatch = true;
			}
			bool bFloor = false;
			bool bMesh = false;
			if (RefreshDynamicCutEntity(iIndex, iTeam, bFloor))
				bChanged = true;
			bFloorsChangedEvent = bFloorsChangedEvent || bFloor;
			if (RefreshDynamicMeshTopEntity(iIndex, bMesh))
				bChanged = true;
			bMeshTopsChangedEvent = bMeshTopsChangedEvent || bMesh;
			if (bChanged)
				m_bCutsDirty = true;
		};
		auto fRefreshSubtree = [&](int iIndex, bool bIncludeRoot, bool bForce)
		{
			if (iIndex <= 0 || iIndex >= 4096)
				return;
			struct Node_t { int m_iIndex; int m_iDepth; };
			std::array<uint8_t, 4096> seen{};
			std::array<Node_t, 64> stack{};
			int iTop = 0;
			stack[iTop++] = { iIndex, 0 };
			while (iTop > 0)
			{
				const Node_t node = stack[--iTop];
				if (node.m_iIndex <= 0 || node.m_iIndex >= 4096 || seen[size_t(node.m_iIndex)])
					continue;
				seen[size_t(node.m_iIndex)] = 1;
				if (node.m_iIndex != iIndex || bIncludeRoot)
					fRefreshDynamicIndex(node.m_iIndex);
				const auto itScript = m_mScriptEntToObstacle.find(node.m_iIndex);
				if (itScript != m_mScriptEntToObstacle.end())
					QueueScriptObstacle(itScript->second, bForce);
				CBaseEntity* ent = fAttachedEntityAt(node.m_iIndex);
				if (!ent)
					continue;
				if (ent->GetClassID() == ETFClassID::CFuncTrackTrain)
					fRebuildAttachedIndex(node.m_iIndex);
				if (node.m_iDepth >= 32)
					continue;
				for (CBaseEntity* child = ent->FirstMoveChild(); child && iTop < int(stack.size()); child = child->NextMovePeer())
				{
					const int iChild = child->entindex();
					if (iChild > 0 && iChild < 4096 && !seen[size_t(iChild)])
						stack[iTop++] = { iChild, node.m_iDepth + 1 };
				}
			}
		};
		// One permitted cold-start enumeration: shared by attached, dynamic and
		// script candidate registries only when attached to an already-running map.
		if (m_bColdStartPending)
		{
			m_bColdStartPending = false;
			++m_uColdStartScans;
			const int iLastEnt = std::min(4095, I::ClientEntityList->GetHighestEntityIndex());
			for (int i = 1; i <= iLastEnt; ++i)
			{
				CBaseEntity* ent = fAttachedEntityAt(i);
				if (!ent)
					continue;
				if (ent->GetClassID() == ETFClassID::CFuncTrackTrain)
					fRebuildAttachedIndex(i);
				fRefreshDynamicIndex(i);
			}
			if (!m_vScriptObstacles.empty())
				m_bScriptObstaclesNeedMatch = true;
		}
		if (bTeamChanged)
		{
			for (int i = 1; i < 4096; ++i)
			{
				if (!m_aEntityCandidates[size_t(i)].m_bValid && !m_trackedCutEnts.contains(i)
					&& !m_aMeshTopActive[size_t(i)])
					continue;
				fRefreshDynamicIndex(i);
			}
			m_bScriptObstaclesNeedMatch = true;
		}
		std::array<uint64_t, 64> dynDirtyM{}, dynRebuildM{}, dynDiscoverM{};
		std::array<uint64_t, 64> dynFullM{}, dynDirtyOnlyM{};
		fDrainMailboxMasks(g_dynamicMailbox, dynDirtyM, dynRebuildM, dynDiscoverM);
		for (size_t w = 0; w < 64; ++w)
		{
			dynFullM[w] = dynRebuildM[w] | dynDiscoverM[w];
			dynDirtyOnlyM[w] = dynDirtyM[w] & ~dynFullM[w];
		}
		fForEachWordBit(dynFullM, [&](int iIndex) { fRefreshSubtree(iIndex, true, true); });
		fForEachWordBit(dynDirtyOnlyM, [&](int iIndex) { fRefreshSubtree(iIndex, true, false); });
		std::array<uint64_t, 64> scrDirtyM{}, scrRebuildM{}, scrDiscoverM{};
		std::array<uint64_t, 64> scrFullM{}, scrDirtyOnlyM{};
		fDrainMailboxMasks(g_scriptMailbox, scrDirtyM, scrRebuildM, scrDiscoverM);
		for (size_t w = 0; w < 64; ++w)
		{
			scrFullM[w] = scrRebuildM[w] | scrDiscoverM[w];
			scrDirtyOnlyM[w] = scrDirtyM[w] & ~scrFullM[w];
		}
		fForEachWordBit(scrFullM, [&](int iIndex)
		{
			fRefreshSubtree(iIndex, true, true);
			const auto it = m_mScriptEntToObstacle.find(iIndex);
			if (it != m_mScriptEntToObstacle.end() && it->second >= 0
				&& size_t(it->second) < m_vScriptObstacles.size()
				&& m_vScriptObstacles[size_t(it->second)].m_bDoor)
				m_doorPolicyDirty = true;
			if (!m_vScriptObstacles.empty())
				m_bScriptObstaclesNeedMatch = true;
		});
		fForEachWordBit(scrDirtyOnlyM, [&](int iIndex)
		{
			fRefreshSubtree(iIndex, true, false);
			const auto it = m_mScriptEntToObstacle.find(iIndex);
			if (it != m_mScriptEntToObstacle.end() && it->second >= 0
				&& size_t(it->second) < m_vScriptObstacles.size()
				&& m_vScriptObstacles[size_t(it->second)].m_bDoor)
				m_doorPolicyDirty = true;
		});
		if (m_iPendingMapEventMask)
		{
			const uint8_t uPendingEvents = m_iPendingMapEventMask;
			m_iPendingMapEventMask = 0;
			for (size_t oi = 0; oi < m_vScriptObstacles.size(); ++oi)
				if (m_vScriptObstacles[oi].m_bDoor || (uPendingEvents & kNavMapEventRound) || (m_vScriptObstacles[oi].m_iEventMask & uPendingEvents))
					QueueScriptObstacle(int(oi), true);
			m_doorPolicyDirty = true;
			m_bCutsDirty = true;
		}
		if (m_bScriptObstaclesNeedMatch)
			MatchScriptObstacles();
		const bool bLocalInWorld = local && local->IsAlive() && !local->IsDormant()
			&& local->m_iObserverMode() == OBS_MODE_NONE;
		const Vector vLocalEye = bLocalInWorld ? local->GetEyePosition() : Vector{};
		const bool bClientStateValid = I::ClientState && I::ClientState->m_nDeltaTick > 0;
		const int iCurrentCmd = bClientStateValid
			? (I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1) : 0;
		const int iAckCmd = bClientStateValid ? I::ClientState->last_command_ack : -1;
		if (m_pBspPvs && m_pBspPvs->UpdateLocalViewState(bLocalInWorld, vLocalEye, bClientStateValid, iCurrentCmd, iAckCmd))
		{
			for (size_t oi = 0; oi < m_vScriptObstacles.size(); ++oi)
			{
				const auto& ob = m_vScriptObstacles[oi];
				if (!ob.m_bDoor && ob.m_bCanDisable && ob.m_bHasLastWorldBounds && ob.m_iEntIndex > 0
					&& (ob.m_bActiveCut || !ob.m_vActiveSubCuts.empty() || ob.m_bHasTop))
					QueueScriptObstacle(int(oi), false);
			}
		}
		if (!m_vScriptPending.empty())
		{
			std::vector<int> vPending;
			vPending.swap(m_vScriptPending);
			for (int oi : vPending)
			{
				if (oi < 0 || oi >= 4096)
					continue;
				m_aScriptPending[size_t(oi)] = 0;
				if (size_t(oi) >= m_vScriptObstacles.size())
					continue;
				auto& ob = m_vScriptObstacles[size_t(oi)];
				auto fUnmatch = [&]()
				{
					if (ob.m_bDoor) RegisterDoorLifecycle(ob.m_iEntIndex, 0);
					if (ob.m_iEntIndex > 0 && ob.m_iEntIndex < 4096)
					{
						if (g_scriptMailbox.watched[size_t(ob.m_iEntIndex)].load(std::memory_order_acquire) == ob.m_uEntHandle)
							g_scriptMailbox.watched[size_t(ob.m_iEntIndex)].store(0, std::memory_order_release);
						const auto itMap = m_mScriptEntToObstacle.find(ob.m_iEntIndex);
						if (itMap != m_mScriptEntToObstacle.end() && itMap->second == oi)
							m_mScriptEntToObstacle.erase(itMap);
					}
					ob.m_iEntIndex = 0;
					ob.m_uEntHandle = 0;
					ob.m_bHasLastPose = false;
					ob.m_bDirty = false;
					ob.m_bForced = false;
					ob.m_bHasTop = false;
					ob.m_iLastCheckTick = iNow;
					if (ob.m_bDoor)
					{
						ApplyDoorCutPolicy(ob);
						m_doorPolicyDirty = true;
					}
					else
					{
						ob.m_bActiveCut = false;
						ob.m_vActiveSubCuts.clear();
						ob.m_bHasLastWorldBounds = false;
					}
					m_bCutsDirty = true;
				};
				auto fApplyDormantEventDoor = [&](ScriptObstacle_t& d)
				{
					// Invisible brush doors (rendermode 10) paired with separate
					// prop visuals never replicate live transforms to clients in
					// Source. For hold-open (wait -1) event doors with no touch
					// trigger, trust the fired map event once team ownership allows.
					const int iTeam = local ? local->m_iTeamNum() : m_iLocalTeam;
					const bool bTeamBlocked = DoorBlockedByTeamOwner(d, oi, iTeam);
					const bool bEventAllowed = (d.m_iEventOpenMask & m_iFiredMapEventMask) != 0;
					const bool bNewEventOpened = d.m_bNonRendered && d.m_bHoldOpen
						&& bEventAllowed && !bTeamBlocked && !d.IsLocked()
						&& (d.m_bEventOpened || d.m_uOpenDirections == 0);
					if (d.m_bEventOpened != bNewEventOpened)
					{
						d.m_bEventOpened = bNewEventOpened;
						m_doorPolicyDirty = true;
					}
					if (d.m_bEventOpened && !bTeamBlocked && !d.IsLocked())
						d.m_bActiveCut = false;
					else
						ApplyDoorCutPolicy(d);
				};
				if (ob.m_iEntIndex <= 0)
				{
					if (ob.m_bDoor)
						fApplyDormantEventDoor(ob);
					else
					{
						ob.m_bActiveCut = false;
						ob.m_vActiveSubCuts.clear();
						ob.m_bHasLastWorldBounds = false;
					}
					ob.m_bDirty = false;
					ob.m_bForced = false;
					ob.m_iLastCheckTick = iNow;
					continue;
				}
				auto* pEnt = reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(ob.m_iEntIndex));
				if (!pEnt || !ob.m_uEntHandle
					|| uint32_t(pEnt->GetRefEHandle().ToInt()) != ob.m_uEntHandle)
				{
					fUnmatch();
					m_bScriptObstaclesNeedMatch = true;
					continue;
				}
				const bool bEventDoor = ob.m_bDoor && (ob.m_iEventOpenMask != 0 || ob.m_bEventOpened);
				if (ob.m_bSeparator && !bEventDoor)
				{
					ob.m_bDirty = false;
					ob.m_bForced = false;
					ob.m_iLastCheckTick = iNow;
					continue;
				}
				const bool bForcedEvent = ob.m_bForced;
				if (!bForcedEvent && !ob.m_bDirty)
					continue;
				if (pEnt->IsDormant())
				{
					if (ob.m_bDoor)
					{
						fApplyDormantEventDoor(ob);
						m_bCutsDirty = true;
					}
					else if (ob.m_bCanDisable && (ob.m_bActiveCut || !ob.m_vActiveSubCuts.empty() || ob.m_bHasTop))
					{
						const bool bEventDisabled = (ob.m_iEventDisableMask & m_iFiredMapEventMask) != 0;
						const bool bInLocalPvs = !bEventDisabled && ob.m_bHasLastWorldBounds && bLocalInWorld && m_pBspPvs
							&& m_pBspPvs->IsViewServerConfirmed(bClientStateValid, iAckCmd)
							&& m_pBspPvs->BoxInPvs(vLocalEye, ob.m_vLastWorldMins, ob.m_vLastWorldMaxs);
						if (bEventDisabled || bInLocalPvs)
						{
							// Source's CFuncBrush::TurnOff / CDynamicProp::TurnOff sets EF_NODRAW
							// alongside FSOLID_NOT_SOLID, making the entity dormant on clients
							// without delivering the solid-flags delta.
							ob.m_bActiveCut = false;
							ob.m_vActiveSubCuts.clear();
							ob.m_bHasTop = false;
							ob.m_bHasLastPose = false;
							ob.m_bHasLastWorldBounds = false;
							m_bCutsDirty = true;
						}
					}
					ob.m_bDirty = false;
					ob.m_bForced = false;
					ob.m_iLastCheckTick = iNow;
					continue;
				}
				const Vector vOrigin = pEnt->GetAbsOrigin();
				const Vector vAngles = pEnt->GetAbsAngles();
				if (!bForcedEvent)
				{
					if (ob.m_bHasLastPose
						&& vOrigin.DistToSqr(ob.m_vLastOrigin) <= 0.01f
						&& vAngles.DistToSqr(ob.m_vLastAngles) <= 0.01f)
					{
						ob.m_bDirty = false;
						ob.m_bForced = false;
						ob.m_iLastCheckTick = iNow;
						ob.m_iLastUpdateTick = iNow;
						continue;
					}
					const float flElapsed = std::max(0.f, float(iNow - ob.m_iLastUpdateTick) * I::GlobalVars->interval_per_tick);
					const float flRequired = 96.f + (2.f - 96.f) * std::clamp(flElapsed / 2.f, 0.f, 1.f);
					float flMotion = FLT_MAX;
					if (ob.m_bHasLastPose)
					{
						flMotion = ob.m_vLastOrigin.DistTo(vOrigin);
						flMotion = std::max(flMotion, ob.m_vLastAngles.DistTo(vAngles));
					}
					const bool bEventDoorFired = bEventDoor
						&& ((ob.m_iEventOpenMask & m_iFiredMapEventMask) != 0 || ob.m_bEventOpened);
					if (!bEventDoorFired && flElapsed < 2.f && flMotion < flRequired)
					{
						QueueScriptObstacle(oi, false);
						continue;
					}
				}
				RevalidateScriptObstacle(ob, oi, pEnt, local, bForcedEvent);
				ob.m_bDirty = false;
				ob.m_bForced = false;
				ob.m_iLastCheckTick = iNow;
				ob.m_iLastUpdateTick = iNow;
				if (ob.m_bDoor)
					m_doorPolicyDirty = true;
				m_bCutsDirty = true;
			}
		}
		RefreshDoorAccess(local);
		RefreshDynamicHazards();
		if (bFloorsChangedEvent)
		{
			std::vector<NavV2Floor_t> floors;
			floors.reserve(m_trackedCutEnts.size() + 1);
			for (const auto& [id, tr] : m_trackedCutEnts)
			{
				if (!tr.m_bWalkableFloor)
					continue;
				const Vector half = (tr.m_vMaxs - tr.m_vMins) * 0.5f;
				Vector top = (tr.m_tCut.mins + tr.m_tCut.maxs) * 0.5f;
				top.z = tr.m_tCut.maxs.z;
				floors.push_back({ top, tr.m_tTransform[0][0], tr.m_tTransform[1][0], half.x, half.y, top.z - m_flStepHeight });
			}
			std::sort(floors.begin(), floors.end(), [](const NavV2Floor_t& a, const NavV2Floor_t& b)
			{
				if (a.top.z != b.top.z) return a.top.z > b.top.z;
				if (a.top.x != b.top.x) return a.top.x < b.top.x;
				if (a.top.y != b.top.y) return a.top.y < b.top.y;
				if (a.cosYaw != b.cosYaw) return a.cosYaw < b.cosYaw;
				if (a.sinYaw != b.sinYaw) return a.sinYaw < b.sinYaw;
				if (a.halfX != b.halfX) return a.halfX < b.halfX;
				if (a.halfY != b.halfY) return a.halfY < b.halfY;
				return a.minZ < b.minZ;
			});
			if (floors != m_floors)
			{
				m_floors = std::move(floors);
				++m_revision;
			}
		}
		if (bMeshTopsChangedEvent)
			m_bCutsDirty = true;
		// Reconcile watched[] incrementally with zero-allocation generation-stamped
		// arrays so active entities never flash to 0 (closing the clear-then-fill
		// race window with mutation hooks) and avoiding both hash-node allocation
		// churn and scanning all 4096 entity slots every tick.
		static thread_local std::array<uint32_t, 4096> aDesiredDynHandle{};
		static thread_local std::array<uint32_t, 4096> aDesiredDynStamp{};
		static thread_local std::array<uint32_t, 4096> aDesiredScrHandle{};
		static thread_local std::array<uint32_t, 4096> aDesiredScrStamp{};
		static thread_local uint32_t uWatchGen = 0;
		static thread_local std::vector<int> vNewDynWatches;
		static thread_local std::vector<int> vNewScrWatches;
		if (++uWatchGen == 0)
		{
			aDesiredDynStamp.fill(0);
			aDesiredScrStamp.fill(0);
			uWatchGen = 1;
		}
		vNewDynWatches.clear();
		vNewScrWatches.clear();
		auto fSetDesiredDyn = [&](int iIndex, uint32_t uHandle)
		{
			if (iIndex <= 0 || iIndex >= 4096 || !uHandle)
				return;
			if (aDesiredDynStamp[size_t(iIndex)] != uWatchGen)
			{
				aDesiredDynStamp[size_t(iIndex)] = uWatchGen;
				vNewDynWatches.push_back(iIndex);
			}
			aDesiredDynHandle[size_t(iIndex)] = uHandle;
		};
		auto fSetDesiredScr = [&](int iIndex, uint32_t uHandle)
		{
			if (iIndex <= 0 || iIndex >= 4096 || !uHandle)
				return;
			if (aDesiredScrStamp[size_t(iIndex)] != uWatchGen)
			{
				aDesiredScrStamp[size_t(iIndex)] = uWatchGen;
				vNewScrWatches.push_back(iIndex);
			}
			aDesiredScrHandle[size_t(iIndex)] = uHandle;
		};
		for (const auto& [iIndex, tr] : m_trackedCutEnts)
			fSetDesiredDyn(iIndex, tr.m_uHandle);
		for (const auto& [iIndex, cache] : g_mDynamicMeshTops)
			if (iIndex > 0 && iIndex < 4096 && m_aMeshTopActive[size_t(iIndex)])
				fSetDesiredDyn(iIndex, cache.m_uHandle);
		for (const auto& [iIndex, iObstacle] : m_mScriptEntToObstacle)
		{
			if (iIndex <= 0 || iIndex >= 4096 || iObstacle < 0 || size_t(iObstacle) >= m_vScriptObstacles.size())
				continue;
			const auto& ob = m_vScriptObstacles[size_t(iObstacle)];
			if (ob.m_iEntIndex == iIndex && ob.m_uEntHandle)
				fSetDesiredScr(iIndex, ob.m_uEntHandle);
		}
		auto fWatchParentChain = [&](int iStart)
		{
			int iCurrent = iStart;
			std::array<int, 32> visited{};
			int iSeen = 0;
			for (int depth = 0; depth < 32 && iCurrent > 0 && iCurrent < 4096; ++depth)
			{
				bool bCycle = false;
				for (int v = 0; v < iSeen; ++v)
					if (visited[size_t(v)] == iCurrent) { bCycle = true; break; }
				if (bCycle)
					break;
				visited[size_t(iSeen++)] = iCurrent;
				CBaseEntity* ent = fAttachedEntityAt(iCurrent);
				if (!ent)
					break;
				CBaseEntity* parent = ent->GetMoveParent();
				if (!parent)
					break;
				const int iParent = parent->entindex();
				if (iParent <= 0 || iParent >= 4096)
					break;
				const uint32_t uHandle = uint32_t(parent->GetRefEHandle().ToInt());
				if (!uHandle)
					break;
				fSetDesiredDyn(iParent, uHandle);
				if (g_dynamicMailbox.watched[size_t(iParent)].load(std::memory_order_acquire) != uHandle)
					g_dynamicMailbox.watched[size_t(iParent)].store(uHandle, std::memory_order_release);
				iCurrent = iParent;
			}
		};
		const size_t nDynSeeds = vNewDynWatches.size();
		for (size_t k = 0; k < nDynSeeds; ++k)
			fWatchParentChain(vNewDynWatches[k]);
		for (const auto& def : tAttachedState.m_vDefs)
			if (def.m_iEntIndex > 0 && def.m_iEntIndex < 4096)
				fWatchParentChain(def.m_iEntIndex);
		for (int iIndex : vNewScrWatches)
			fWatchParentChain(iIndex);
		for (int iIndex : vNewDynWatches)
		{
			const uint32_t uHandle = aDesiredDynHandle[size_t(iIndex)];
			if (g_dynamicMailbox.watched[size_t(iIndex)].load(std::memory_order_relaxed) != uHandle)
				g_dynamicMailbox.watched[size_t(iIndex)].store(uHandle, std::memory_order_release);
		}
		for (int iOld : g_vActiveDynWatches)
			if (iOld > 0 && iOld < 4096 && aDesiredDynStamp[size_t(iOld)] != uWatchGen)
				g_dynamicMailbox.watched[size_t(iOld)].store(0, std::memory_order_release);
		g_vActiveDynWatches.swap(vNewDynWatches);
		for (int iIndex : vNewScrWatches)
		{
			const uint32_t uHandle = aDesiredScrHandle[size_t(iIndex)];
			if (g_scriptMailbox.watched[size_t(iIndex)].load(std::memory_order_relaxed) != uHandle)
				g_scriptMailbox.watched[size_t(iIndex)].store(uHandle, std::memory_order_release);
		}
		for (int iOld : g_vActiveScrWatches)
			if (iOld > 0 && iOld < 4096 && aDesiredScrStamp[size_t(iOld)] != uWatchGen)
				g_scriptMailbox.watched[size_t(iOld)].store(0, std::memory_order_release);
		g_vActiveScrWatches.swap(vNewScrWatches);
	}

	if (bAttachedDefsChanged)
	{
		tAttachedState.m_vTransforms.resize(tAttachedState.m_vDefs.size());
		tAttachedState.m_vTransformValid.resize(tAttachedState.m_vDefs.size(), 0);
		++tAttachedState.m_uDefsRevision;
		NavV2PublishAttachedWatches(tAttachedState.m_vDefs);
		m_bCutsDirty = true;
		m_nextCutTick = 0;
	}
	if (m_cutGraph && m_cutGraph->m_pAttachedRuntime
		&& m_cutGraph->m_pAttachedRuntime->m_uDefsRevision != tAttachedState.m_uDefsRevision)
	{
		auto& rt = *m_cutGraph->m_pAttachedRuntime;
		bool bHadActive = !rt.m_vDynFrom.empty();
		for (const auto& pad : rt.m_vPads)
			bHadActive = bHadActive || pad.m_bValid || pad.m_bHasTransform;
		if (bHadActive)
		{
			for (auto& pad : rt.m_vPads)
			{
				pad.m_bValid = false;
				pad.m_bHasTransform = false;
				pad.m_bHasIncoming = false;
				pad.m_bHasOutgoing = false;
				pad.m_bLinksDirty = true;
				pad.m_vLinks.clear();
				for (uint32_t n = pad.m_uNodeBase; n < pad.m_uNodeBase + pad.m_uNodeCount && n < m_cutGraph->m_vNodeKeep.size(); ++n)
					m_cutGraph->m_vNodeKeep[n] = 0;
			}
			for (uint32_t uFrom : rt.m_vDynFrom)
				if (uFrom < rt.m_vDynHead.size())
					rt.m_vDynHead[uFrom] = kNavV2NoNode;
			rt.m_vDynFrom.clear();
			if (rt.m_uBaseArcCount <= m_cutGraph->m_arcs.size())
				m_cutGraph->m_arcs.resize(rt.m_uBaseArcCount);
			rt.m_vDynNext.clear();
			rt.m_mCompNode.clear();
			rt.m_vOverlayAdj.clear();
			m_bVisualOverlayDirty = true;
			m_bCutsDirty = true;
			m_nextCutTick = 0;
		}
		bAnyAttachedDirty = false;
	}
	if (bAnyAttachedDirty && m_cutGraph && m_cutGraph->m_pAttachedRuntime
		&& m_cutGraph->m_pAttachedRuntime->m_uDefsRevision == tAttachedState.m_uDefsRevision)
	{
		if (m_cutGraph->ApplyAttachedPads(tAttachedState))
		{
			m_bVisualOverlayDirty = true;
		}
	}

	RefreshDoorAccess(local);
	if (m_cutWorker.valid())
	{
		if (m_cutWorker.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
			return;
		std::unique_ptr<CNavEngineV2> pBuilt;
		try { pBuilt = m_cutWorker.get(); }
		catch (...)
		{
			m_cutWorker = {};
			m_cutGraph.reset();
			m_activeDoors.clear();
			m_uPublishedDoorTopologyRevision = ~0ull;
			EnsureBaseRouting();
			m_cuts.clear(); m_tops.clear();
			m_inflightCuts.clear(); m_inflightTops.clear();
			m_inflightActiveDoors.clear();
			m_nextCutTick = 0;
			m_bCutsDirty = true;
			return;
		}
		m_cutWorker = {};
		const auto requiredDoors = RequiredActiveDoorways();
		bool bTopologyValid = m_uInflightDoorPolicyRevision == m_uDoorPolicyRevision
			&& m_uInflightDoorTopologyRevision == m_uDoorTopologyRevision
			&& m_inflightActiveDoors.size() == requiredDoors.size();
		if (bTopologyValid)
			for (size_t i = 0; i < requiredDoors.size(); ++i)
			{
				const auto& a = m_inflightActiveDoors[i];
				const auto& b = requiredDoors[i];
				if (a.doorIndex != b.doorIndex
					|| (a.geometry.center - b.geometry.center).Length() >= 2.f
					|| (a.geometry.pane.mins - b.geometry.pane.mins).Length() >= 2.f
					|| (a.geometry.pane.maxs - b.geometry.pane.maxs).Length() >= 2.f
					|| (a.geometry.normal - b.geometry.normal).Length() >= 0.01f
					|| std::fabs(a.geometry.halfWidth - b.geometry.halfWidth) >= 0.5f)
				{
					bTopologyValid = false;
					break;
				}
			}
		if (bTopologyValid && (!pBuilt || pBuilt->m_uDoorRegistryCount != m_uDoorRegistryCount
			|| pBuilt->m_activeDoors.size() != m_inflightActiveDoors.size()))
			bTopologyValid = false;
		if (bTopologyValid && pBuilt)
		{
			const bool bHasDefs = !tAttachedState.m_vDefs.empty();
			const bool bGraphHasPads = pBuilt->m_pAttachedRuntime && !pBuilt->m_pAttachedRuntime->m_vPads.empty();
			const uint32_t uGraphDefsRev = pBuilt->m_pAttachedRuntime ? pBuilt->m_pAttachedRuntime->m_uDefsRevision : 0;
			if (bHasDefs ? (!pBuilt->m_pAttachedRuntime || uGraphDefsRev != tAttachedState.m_uDefsRevision)
				: bGraphHasPads)
				bTopologyValid = false;
		}
		if (bTopologyValid)
			for (size_t i = 0; i < m_inflightActiveDoors.size(); ++i)
			{
				const auto& a = pBuilt->m_activeDoors[i];
				const auto& b = m_inflightActiveDoors[i];
				if (a.doorIndex != b.doorIndex
					|| (a.geometry.center - b.geometry.center).Length() >= 2.f
					|| (a.geometry.pane.mins - b.geometry.pane.mins).Length() >= 2.f)
				{
					bTopologyValid = false;
					break;
				}
			}
		if (!bTopologyValid)
		{
			m_inflightCuts.clear(); m_inflightTops.clear(); m_inflightActiveDoors.clear();
			m_nextCutTick = 0;
			m_bCutsDirty = true;
			return;
		}
		m_cutGraph = std::move(pBuilt);
		m_cuts = std::move(m_inflightCuts);
		m_tops = std::move(m_inflightTops);
		m_activeDoors = std::move(m_inflightActiveDoors);
		m_uPublishedDoorTopologyRevision = m_uInflightDoorTopologyRevision;
		m_inflightCuts.clear();
		m_inflightTops.clear();
		m_inflightActiveDoors.clear();
		ReleaseBaseRouting();
		if (m_cutGraph)
			m_cutGraph->ApplyAttachedPads(tAttachedState);
		m_bVisualOverlayDirty = true;
		++m_revision;
	}
	if (!local || !I::GlobalVars || !I::ClientEntityList)
		return;
	if (!m_bCutsDirty)
		return;
	if (m_iTrackedTeam != local->m_iTeamNum())
		m_iTrackedTeam = local->m_iTeamNum();
	{
		auto& cuts = m_sampledCuts;
		auto& tops = m_sampledTops;
		cuts.clear();
		tops.clear();
		for (const auto& [id, tr] : m_trackedCutEnts)
		{
			if (tr.m_bWalkableFloor)
				continue;
			cuts.push_back(tr.m_tCut);
			if (tr.m_tTop.m_iArea)
				tops.push_back(tr.m_tTop);
		}
		for (int i = 1; i < 4096; ++i)
		{
			if (!m_aMeshTopActive[size_t(i)])
				continue;
			const auto it = g_mDynamicMeshTops.find(i);
			if (it == g_mDynamicMeshTops.end())
				continue;
			for (const auto& qt : it->second.m_vTops)
			{
				DynamicTop_t top;
				for (int c = 0; c < 4; ++c)
					top.m_vCorners[c] = qt.m_vCorners[c];
				top.m_iArea = qt.m_iArea;
				tops.push_back(top);
			}
		}
		for (const auto& ob : m_vScriptObstacles)
		{
			if (ob.m_bActiveCut && !ob.m_bSeparator)
			{
				if (!ob.m_vActiveSubCuts.empty())
					cuts.insert(cuts.end(), ob.m_vActiveSubCuts.begin(), ob.m_vActiveSubCuts.end());
				else
					cuts.push_back(ob.m_tCut);
			}
			if (ob.m_bHasTop)
				tops.push_back(ob.m_tTop);
		}
		RefreshDoorAccess(local);
		m_sampledActiveDoors = RequiredActiveDoorways();
		// Keep a stable suffix: crossing generation can exclude exactly its own cut.
		for (const auto& door : m_sampledActiveDoors)
			m_sampledCuts.push_back(door.geometry.pane);
		const bool bHasAttachedDefs = !tAttachedState.m_vDefs.empty();
		const bool bSampledEmpty = m_sampledCuts.empty() && m_sampledTops.empty() && !bHasAttachedDefs;
		if (bSampledEmpty)
		{
			if (m_cutGraph)
			{
				m_cutGraph.reset();
				EnsureBaseRouting();
				++m_revision;
			}
			m_activeDoors.clear();
			m_sampledActiveDoors.clear();
			m_inflightActiveDoors.clear();
			m_uPublishedDoorTopologyRevision = m_uDoorTopologyRevision;
			m_cuts.clear();
			m_tops.clear();
			m_bCutsDirty = false;
			return;
		}
		auto fSamePane = [](const Pane_t& a, const Pane_t& b)
		{
			return (a.mins - b.mins).Length() < 2.f && (a.maxs - b.maxs).Length() < 2.f;
		};
		auto fSameTop = [](const DynamicTop_t& a, const DynamicTop_t& b)
		{
			if (a.m_iArea != b.m_iArea)
				return false;
			for (int i = 0; i < 4; ++i)
				if ((a.m_vCorners[i] - b.m_vCorners[i]).Length() >= 2.f)
					return false;
			return true;
		};
		const NavV2AttachedRuntime_t* pGraphAttached = m_cutGraph ? m_cutGraph->m_pAttachedRuntime.get() : nullptr;
		const bool bGraphHasAttached = pGraphAttached && !pGraphAttached->m_vPads.empty();
		const bool bAttachedSame = bHasAttachedDefs
			? (pGraphAttached && pGraphAttached->m_uDefsRevision == tAttachedState.m_uDefsRevision
				&& pGraphAttached->m_vPads.size() == tAttachedState.m_vDefs.size())
			: !bGraphHasAttached;
		auto fSameActiveDoor = [&](const ActiveDoorway_t& a, const ActiveDoorway_t& b)
		{
			return a.doorIndex == b.doorIndex
				&& (a.geometry.center - b.geometry.center).Length() < 2.f
				&& (a.geometry.pane.mins - b.geometry.pane.mins).Length() < 2.f
				&& (a.geometry.pane.maxs - b.geometry.pane.maxs).Length() < 2.f
				&& (a.geometry.normal - b.geometry.normal).Length() < 0.01f
				&& std::fabs(a.geometry.halfWidth - b.geometry.halfWidth) < 0.5f
				&& fSamePane(a.geometry.pane, b.geometry.pane);
		};
		const bool bSameDoors = m_sampledActiveDoors.size() == m_activeDoors.size()
			&& std::equal(m_sampledActiveDoors.begin(), m_sampledActiveDoors.end(), m_activeDoors.begin(), fSameActiveDoor);
		const bool bSame = m_cutGraph
			&& DoorTopologyRevisionCurrent()
			&& m_sampledCuts.size() == m_cuts.size() && m_sampledTops.size() == m_tops.size()
			&& std::equal(m_sampledCuts.begin(), m_sampledCuts.end(), m_cuts.begin(), fSamePane)
			&& std::equal(m_sampledTops.begin(), m_sampledTops.end(), m_tops.begin(), fSameTop)
			&& bSameDoors
			&& bAttachedSame;
		if (bSame)
		{
			m_bCutsDirty = false;
			return;
		}
		m_inflightCuts = m_sampledCuts;
		m_inflightTops = m_sampledTops;
		m_inflightActiveDoors = m_sampledActiveDoors;
		m_uInflightDoorPolicyRevision = m_uDoorPolicyRevision;
		m_uInflightDoorTopologyRevision = m_uDoorTopologyRevision;
		const CNavEngineV2* prev = m_cutGraph.get();
		++m_uCutWorkerBuilds;
		++tAttachedState.m_uWorkerBuilds;
		auto pAttachedSnapshot = std::make_shared<NavV2AttachedRoot_t>(tAttachedState);
		const uint32_t uDoorRegistryCount = m_uDoorRegistryCount;
		m_bCutsDirty = false;
		m_cutWorker = std::async(std::launch::async, [this, prev,
			prevCuts = m_cuts, prevTops = m_tops,
			cuts = m_inflightCuts, tops = m_inflightTops,
			pAttachedSnapshot = std::move(pAttachedSnapshot), doors = m_inflightActiveDoors,
			uDoorRegistryCount]
		{
			return CutGraph(prev, prevCuts, prevTops, cuts, tops, pAttachedSnapshot.get(), doors, uDoorRegistryCount);
		});
	}
}
