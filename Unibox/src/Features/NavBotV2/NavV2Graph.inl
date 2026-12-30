// -----------------------------------------------------------------------------
// Graph construction
// -----------------------------------------------------------------------------
void CNavEngineV2::AssignNodeIds()
{
	std::sort(m_vTiles.begin(), m_vTiles.end(), [](const NavV2Tile_t& a, const NavV2Tile_t& b)
	{
		// Attached pad tiles are appended after base tile indices have already
		// been mapped (baseTileOut / m_vCutPadRefs). Keep them at the end so a
		// re-sort here can never shift static tile indices or their node bases.
		const bool bAttA = a.m_iTx >= kAttachedPadTileTx;
		const bool bAttB = b.m_iTx >= kAttachedPadTileTx;
		if (bAttA != bAttB) return !bAttA;
		if (a.m_iTy != b.m_iTy) return a.m_iTy < b.m_iTy;
		return a.m_iTx < b.m_iTx;
	});
	uint32_t uBase = 0;
	for (auto& tile : m_vTiles)
	{
		tile.m_uNodeBase = uBase;
		uBase += uint32_t(tile.m_vTris.size());
	}
	m_uNodeCount = uBase;
	m_vEdges.assign(m_uNodeCount, NavV2Edge_t{});
	m_vExtraWalkPortals.clear();
}

void CNavEngineV2::BuildEdgeData()
{
	if (!m_uNodeCount)
	{
		m_vEdges.clear();
		m_vExtraWalkPortals.clear();
		return;
	}
	AssignNodeIds();
	BuildIntraTileAdjacency();
	BuildSeamAdjacency(nullptr);
}

bool CNavEngineV2::ApplyAttachedPads(const NavV2AttachedRoot_t& rootState)
{
	if (!m_pAttachedRuntime)
		return false;
	NavV2AttachedRuntime_t& rt = *m_pAttachedRuntime;
	if (rt.m_vPads.empty() || rt.m_uDefsRevision != rootState.m_uDefsRevision
		|| rt.m_vPads.size() != rootState.m_vDefs.size()
		|| rootState.m_vTransforms.size() != rootState.m_vDefs.size()
		|| rootState.m_vTransformValid.size() != rootState.m_vDefs.size())
		return false;
	if (rt.m_vDynHead.size() < m_uNodeCount)
		rt.m_vDynHead.assign(m_uNodeCount, kNavV2NoNode);

	auto fHullTrace = [&](const Vector& start, const Vector& end, float height,
		CBaseEntity* pSkipA, CBaseEntity* pSkipB) -> bool
	{
		if (!I::EngineTrace)
			return true;
		CNavV2AttachedTraceFilter tFilter;
		tFilter.m_pSelfTrain = pSkipA;
		tFilter.m_pSelfTrain2 = pSkipB;
		auto fOne = [&](const Vector& a, const Vector& b) -> bool
		{
			++rt.m_uHullTraces;
			CGameTrace tr{};
			SDK::TraceHull(a + Vector(0.f, 0.f, 2.f), b + Vector(0.f, 0.f, 2.f),
				Vector(-TFGame::HULL_HALF_WIDTH, -TFGame::HULL_HALF_WIDTH, 0.f),
				Vector(TFGame::HULL_HALF_WIDTH, TFGame::HULL_HALF_WIDTH, height),
				MASK_PLAYERSOLID, &tFilter, &tr);
			return !tr.startsolid && !tr.allsolid && tr.fraction >= 0.999f;
		};
		const bool bForward = fOne(start, end);
		const bool bBackward = fOne(end, start);
		return bForward && bBackward;
	};
	auto fXformMat = [](const matrix3x4& mat, const Vector& l) -> Vector
	{
		return {
			mat[0][0] * l.x + mat[0][1] * l.y + mat[0][2] * l.z + mat[0][3],
			mat[1][0] * l.x + mat[1][1] * l.y + mat[1][2] * l.z + mat[1][3],
			mat[2][0] * l.x + mat[2][1] * l.y + mat[2][2] * l.z + mat[2][3]
		};
	};
	auto fPadEntity = [](const NavV2AttachedPadDef_t& def) -> CBaseEntity*
	{
		if (!I::ClientEntityList || def.m_iEntIndex <= 0)
			return nullptr;
		return reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(def.m_iEntIndex));
	};
	auto fEvalPadWalk = [&](const NavV2AttachedPadDef_t& def, const matrix3x4& mat,
		CBaseEntity* pSelf, uint8_t& uArea) -> bool
	{
		uArea = kNavV2AreaStand;
		Vector lc{};
		for (int vi = 0; vi < 6; ++vi)
			lc += def.m_vLocalTris[vi];
		lc = lc / 6.f;
		const Vector wc = fXformMat(mat, lc);
		if (!std::isfinite(wc.x) || !std::isfinite(wc.y) || !std::isfinite(wc.z))
			return false;
		if (mat[2][2] <= 0.82f)
		{
			++rt.m_uWalkFailSlope;
			return false;
		}
		const auto t0 = std::chrono::steady_clock::now();
		if (fHullTrace(wc + Vector(0.f, 0.f, 1.f), wc + Vector(0.f, 0.f, 1.f), TFGame::HULL_HEIGHT, pSelf, nullptr))
		{
			rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
			uArea = kNavV2AreaStand;
			return true;
		}
		if (fHullTrace(wc + Vector(0.f, 0.f, 1.f), wc + Vector(0.f, 0.f, 1.f), TFGame::HULL_DUCK_HEIGHT, pSelf, nullptr))
		{
			rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
			uArea = kNavV2AreaCrouch;
			return true;
		}
		rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
		++rt.m_uWalkFailClear;
		return false;
	};

	struct PadMove_t { size_t m_iPad = 0; Vector m_vOldCenter = {}; };
	std::vector<PadMove_t> vPadMoves;
	bool bMoved = false;
	for (size_t pi = 0; pi < rt.m_vPads.size(); ++pi)
	{
		auto& padRt = rt.m_vPads[pi];
		if (padRt.m_uDefIndex >= rootState.m_vDefs.size() || padRt.m_uTile >= m_vTiles.size())
			continue;
		const auto& def = rootState.m_vDefs[padRt.m_uDefIndex];
		const bool bPoseValid = rootState.m_vTransformValid[padRt.m_uDefIndex] != 0;
		if (!bPoseValid)
		{
			if (padRt.m_bValid || padRt.m_bHasTransform)
			{
				PadMove_t mv;
				mv.m_iPad = pi;
				mv.m_vOldCenter = padRt.m_vLastCenter;
				vPadMoves.push_back(mv);
				bMoved = true;
			}
			padRt.m_bValid = false;
			padRt.m_bHasTransform = false;
			padRt.m_bHasIncoming = false;
			padRt.m_bHasOutgoing = false;
			padRt.m_bLinksDirty = true;
			padRt.m_vLinks.clear();
			for (uint32_t n = padRt.m_uNodeBase; n < padRt.m_uNodeBase + padRt.m_uNodeCount && n < m_vNodeKeep.size(); ++n)
				m_vNodeKeep[n] = 0;
			continue;
		}
		const auto& xt = rootState.m_vTransforms[padRt.m_uDefIndex];
		matrix3x4 mat{};
		std::memcpy(mat, xt.m, sizeof(mat));
		auto& tile = m_vTiles[padRt.m_uTile];
		if (tile.m_vTris.size() != padRt.m_uNodeCount)
			continue;
		bool bPadMoved = !padRt.m_bHasTransform || !padRt.m_bValid;
		if (!bPadMoved)
		{
			for (int r = 0; r < 3 && !bPadMoved; ++r)
				for (int c = 0; c < 4; ++c)
					if (std::fabs(mat[r][c] - padRt.m_tLastTransform[r][c]) > 1e-4f)
					{
						bPadMoved = true;
						break;
					}
		}
		if (!bPadMoved)
			continue;
		PadMove_t mv;
		mv.m_iPad = pi;
		mv.m_vOldCenter = padRt.m_vLastCenter;
		uint8_t uArea = kNavV2AreaStand;
		const bool bWalkable = fEvalPadWalk(def, mat, fPadEntity(def), uArea);
		for (uint32_t ti = 0; ti < padRt.m_uNodeCount && ti < 2; ++ti)
		{
			auto& tr = tile.m_vTris[ti];
			tr.m_vA = fXformMat(mat, def.m_vLocalTris[ti * 3 + 0]);
			tr.m_vB = fXformMat(mat, def.m_vLocalTris[ti * 3 + 1]);
			tr.m_vC = fXformMat(mat, def.m_vLocalTris[ti * 3 + 2]);
			tr.m_iArea = uArea;
		}
		Vector vLocalCenter{};
		for (int vi = 0; vi < 6; ++vi)
			vLocalCenter += def.m_vLocalTris[vi];
		vLocalCenter = vLocalCenter / 6.f;
		padRt.m_vLastCenter = fXformMat(mat, vLocalCenter);
		for (uint32_t n = padRt.m_uNodeBase; n < padRt.m_uNodeBase + padRt.m_uNodeCount && n < m_vNodeKeep.size(); ++n)
			m_vNodeKeep[n] = bWalkable ? 1 : 0;
		std::memcpy(padRt.m_tLastTransform, mat, sizeof(matrix3x4));
		padRt.m_bHasTransform = true;
		padRt.m_bValid = bWalkable;
		padRt.m_bLinksDirty = true;
		padRt.m_vLinks.clear();
		vPadMoves.push_back(mv);
		bMoved = true;
	}
	if (!bMoved)
		return false;

	// Nearby movers invalidate affected pads only; distant stationary pads keep
	// their cached validated links.
	std::vector<uint8_t> vMovedPad(rt.m_vPads.size(), 0);
	for (const auto& mv : vPadMoves)
		vMovedPad[mv.m_iPad] = 1;
	std::vector<uint8_t> vNearbyMark(rt.m_vPads.size(), 0);
	std::vector<size_t> vNearbyDirty;
	for (const auto& mv : vPadMoves)
	{
		for (size_t oi = 0; oi < rt.m_vPads.size(); ++oi)
		{
			if (vMovedPad[oi])
				continue;
			auto& other = rt.m_vPads[oi];
			if (!other.m_bValid && !other.m_bHasTransform)
				continue;
			const float flD = std::min(other.m_vLastCenter.DistToSqr(mv.m_vOldCenter),
				other.m_vLastCenter.DistToSqr(rt.m_vPads[mv.m_iPad].m_vLastCenter));
			if (flD > 700.f * 700.f || vNearbyMark[oi])
				continue;
			vNearbyMark[oi] = 1;
			if (!other.m_bLinksDirty)
			{
				other.m_bLinksDirty = true;
				other.m_vLinks.clear();
			}
			vNearbyDirty.push_back(oi);
		}
	}
	// Re-check clearance for stationary nearby pads (a mover can block/clear them).
	for (size_t oi : vNearbyDirty)
	{
		auto& padRt = rt.m_vPads[oi];
		if (!padRt.m_bHasTransform || padRt.m_uDefIndex >= rootState.m_vDefs.size())
			continue;
		const auto& def = rootState.m_vDefs[padRt.m_uDefIndex];
		const auto& xt = rootState.m_vTransforms[padRt.m_uDefIndex];
		if (padRt.m_uDefIndex >= rootState.m_vTransformValid.size() || !rootState.m_vTransformValid[padRt.m_uDefIndex])
			continue;
		matrix3x4 mat{};
		std::memcpy(mat, xt.m, sizeof(mat));
		uint8_t uArea = kNavV2AreaStand;
		const bool bWalkable = fEvalPadWalk(def, mat, fPadEntity(def), uArea);
		if (padRt.m_bValid != bWalkable)
		{
			padRt.m_bValid = bWalkable;
			for (uint32_t n = padRt.m_uNodeBase; n < padRt.m_uNodeBase + padRt.m_uNodeCount && n < m_vNodeKeep.size(); ++n)
				m_vNodeKeep[n] = bWalkable ? 1 : 0;
		}
		if (padRt.m_uTile < m_vTiles.size())
			for (auto& tr : m_vTiles[padRt.m_uTile].m_vTris)
				tr.m_iArea = uArea;
	}
	++rt.m_uApplyCount;

	for (uint32_t uFrom : rt.m_vDynFrom)
		if (uFrom < rt.m_vDynHead.size())
			rt.m_vDynHead[uFrom] = kNavV2NoNode;
	rt.m_vDynFrom.clear();
	if (rt.m_uBaseArcCount <= m_arcs.size())
		m_arcs.resize(rt.m_uBaseArcCount);
	rt.m_vDynNext.clear();
	rt.m_mCompNode.clear();
	rt.m_vOverlayAdj.clear();
	for (auto& pad : rt.m_vPads)
	{
		pad.m_bHasIncoming = false;
		pad.m_bHasOutgoing = false;
	}

	auto fPadOfNode = [&](uint32_t uNode) -> int
	{
		return NavV2AttachedPadOwner(&rt, uNode);
	};
	std::unordered_set<uint64_t> setDynLinks;
	setDynLinks.reserve(256);
	struct PadConn_t { int m_iPadA = -1, m_iPadB = -1; uint32_t m_uCompA = 0, m_uCompB = 0; };
	std::vector<PadConn_t> vConns;
	vConns.reserve(64);
	auto fAddArc = [&](uint32_t uFrom, uint32_t uTo, uint8_t uAction, const Vector& vLeft, const Vector& vRight,
		bool bRecordConnectivity) -> bool
	{
		if (uFrom >= m_uNodeCount || uTo >= m_uNodeCount || CrossesDoor(vLeft, vRight))
			return false;
		const uint64_t uKey = (uint64_t(uFrom) << 32) | uint64_t(uTo);
		if (!setDynLinks.insert(uKey).second)
			return false;
		Arc arc{};
		arc.to = uTo; arc.left = vLeft; arc.right = vRight; arc.action = uAction;
		const uint32_t uArcId = uint32_t(m_arcs.size());
		m_arcs.push_back(arc);
		rt.m_vDynNext.push_back(rt.m_vDynHead[uFrom]);
		if (rt.m_vDynHead[uFrom] == kNavV2NoNode)
			rt.m_vDynFrom.push_back(uFrom);
		rt.m_vDynHead[uFrom] = uArcId;
		if (!bRecordConnectivity)
			return true;
		const int iPadFrom = fPadOfNode(uFrom);
		const int iPadTo = fPadOfNode(uTo);
		if (iPadFrom >= 0 && iPadTo >= 0 && iPadFrom == iPadTo)
			return true;
		if (iPadFrom >= 0 && iPadTo >= 0)
		{
			rt.m_vPads[size_t(iPadFrom)].m_bHasOutgoing = true;
			rt.m_vPads[size_t(iPadTo)].m_bHasIncoming = true;
			PadConn_t c; c.m_iPadA = iPadFrom; c.m_iPadB = iPadTo;
			vConns.push_back(c);
		}
		else if (iPadFrom >= 0)
		{
			rt.m_vPads[size_t(iPadFrom)].m_bHasOutgoing = true;
			PadConn_t c; c.m_iPadA = iPadFrom;
			if (uTo < m_vNodeComp.size()) c.m_uCompB = m_vNodeComp[uTo];
			vConns.push_back(c);
		}
		else if (iPadTo >= 0)
		{
			rt.m_vPads[size_t(iPadTo)].m_bHasIncoming = true;
			PadConn_t c; c.m_iPadB = iPadTo;
			if (uFrom < m_vNodeComp.size()) c.m_uCompA = m_vNodeComp[uFrom];
			vConns.push_back(c);
		}
		return true;
	};
	auto fCacheLink = [&](size_t pi, uint32_t uFrom, uint32_t uTo, uint8_t uType, const Vector& vFrom, const Vector& vTo)
	{
		NavV2AttachedCachedLink_t l;
		l.m_uFrom = uFrom; l.m_uTo = uTo; l.m_iType = uType; l.m_vFrom = vFrom; l.m_vTo = vTo;
		for (const auto& old : rt.m_vPads[pi].m_vLinks)
			if (old.m_uFrom == uFrom && old.m_uTo == uTo && old.m_iType == uType)
				return;
		rt.m_vPads[pi].m_vLinks.push_back(l);
	};

	auto fQueryStaticFloor = [&](float qx, float qy, float flMinZ, float flMaxZ, float flRadius,
		uint32_t uIgnoreNode, const std::vector<uint32_t>& vSkip, uint32_t& uOutNode, Vector& vOutPoint) -> bool
	{
		if (m_iSpatialW <= 0 || m_iSpatialH <= 0 || m_vSpatialOffsets.empty())
			return false;
		const int x0 = std::clamp(int(std::floor((qx - flRadius - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		const int x1 = std::clamp(int(std::floor((qx + flRadius - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		const int y0 = std::clamp(int(std::floor((qy - flRadius - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
		const int y1 = std::clamp(int(std::floor((qy + flRadius - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
		const float flR2 = flRadius * flRadius;
		float flBestZ = -FLT_MAX, flBest2 = FLT_MAX;
		bool bFound = false;
		for (int y = y0; y <= y1; ++y)
			for (int x = x0; x <= x1; ++x)
			{
				const size_t uCell = size_t(y) * m_iSpatialW + size_t(x);
				const uint32_t uBeg = m_vSpatialOffsets[uCell];
				const uint32_t uEnd = m_vSpatialOffsets[uCell + 1];
				for (uint32_t k = uBeg; k < uEnd; ++k)
				{
					const uint32_t uNode = m_vSpatialNodes[k];
					if (uNode == uIgnoreNode || uNode >= m_vNodeTile.size() || uNode >= m_vNodeKeep.size()
						|| !m_vNodeKeep[uNode] || uNode >= m_vNodeTri.size())
						continue;
					bool bSkipped = false;
					for (uint32_t uSkip : vSkip)
						if (uSkip == uNode)
						{
							bSkipped = true;
							break;
						}
					if (bSkipped)
						continue;
					const uint32_t uTile = m_vNodeTile[uNode];
					const uint32_t uTri = m_vNodeTri[uNode];
					if (uTile >= m_vTiles.size() || uTri >= m_vTiles[uTile].m_vTris.size())
						continue;
					const ClosestPoint_t cp = ClosestPointOnTriangleXY(m_vTiles[uTile].m_vTris[uTri], qx, qy);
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
		return bFound;
	};

	auto fTryStep = [&](const Vector& a, const Vector& b,
		float height, CBaseEntity* pSkipA, CBaseEntity* pSkipB) -> bool
	{
		++rt.m_uStepAttempts;
		const auto t0 = std::chrono::steady_clock::now();
		const bool bOk = fHullTrace(a, b, height, pSkipA, pSkipB);
		rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
		if (!bOk)
		{
			++rt.m_uHullRejects;
			return false;
		}
		++rt.m_uStepAccepted;
		return true;
	};
	auto fTryJump = [&](const Vector& a, const Vector& b,
		float flRise, CBaseEntity* pSkipA, CBaseEntity* pSkipB) -> bool
	{
		++rt.m_uJumpAttempts;
		const auto t0 = std::chrono::steady_clock::now();
		const float flHull = flRise > TFGame::JUMP_APEX ? TFGame::HULL_DUCK_HEIGHT : TFGame::HULL_HEIGHT;
		const bool bOk = fHullTrace(a, b, flHull, pSkipA, pSkipB);
		rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
		if (!bOk)
		{
			++rt.m_uHullRejects;
			return false;
		}
		++rt.m_uJumpAccepted;
		return true;
	};
	auto fTryDrop = [&](const Vector& a, const Vector& b,
		CBaseEntity* pSkipA, CBaseEntity* pSkipB) -> bool
	{
		++rt.m_uDropAttempts;
		const auto t0 = std::chrono::steady_clock::now();
		const Vector vCorner = { b.x, b.y, a.z };
		const bool bOk = fHullTrace(a, vCorner, TFGame::HULL_HEIGHT, pSkipA, pSkipB)
			&& fHullTrace(vCorner, b, TFGame::HULL_HEIGHT, pSkipA, pSkipB);
		rt.m_flDynValidationUs += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
		if (!bOk)
		{
			++rt.m_uHullRejects;
			return false;
		}
		++rt.m_uDropAccepted;
		return true;
	};

	// Generate and cache links only for pads needing refresh.
	static constexpr float s_aPadProbe[] = { 30.f, 34.f, 38.f, 42.f, 46.f, 50.f, 56.f, 62.f, 70.f, 78.f, 88.f, 100.f, 114.f, 130.f, 148.f };
	for (size_t pi = 0; pi < rt.m_vPads.size(); ++pi)
	{
		auto& pad = rt.m_vPads[pi];
		if (!pad.m_bValid || !pad.m_bLinksDirty || pad.m_uTile >= m_vTiles.size())
			continue;
		if (pad.m_uDefIndex >= rootState.m_vDefs.size())
			continue;
		const auto& tile = m_vTiles[pad.m_uTile];
		if (tile.m_vTris.empty())
			continue;
		const auto& def = rootState.m_vDefs[pad.m_uDefIndex];
		CBaseEntity* pSelfEnt = fPadEntity(def);
		Vector vPadCenter{};
		int iCenterCount = 0;
		for (uint32_t li = 0; li < pad.m_uNodeCount && li < tile.m_vTris.size(); ++li)
		{
			const auto& tr = tile.m_vTris[li];
			vPadCenter += tr.m_vA + tr.m_vB + tr.m_vC;
			iCenterCount += 3;
		}
		if (!iCenterCount)
			continue;
		vPadCenter = vPadCenter / float(iCenterCount);
		const uint8_t uPadArea = tile.m_vTris[0].m_iArea;
		const float flHullPad = uPadArea == kNavV2AreaCrouch ? TFGame::HULL_DUCK_HEIGHT : TFGame::HULL_HEIGHT;

		for (uint32_t li = 0; li < pad.m_uNodeCount && li < tile.m_vTris.size(); ++li)
		{
			const uint32_t uPadNode = pad.m_uNodeBase + li;
			if (uPadNode >= m_vEdges.size())
				continue;
			const auto& tr = tile.m_vTris[li];
			const auto& ed = m_vEdges[uPadNode];
			const Vector vv[3] = { tr.m_vA, tr.m_vB, tr.m_vC };
			for (int e = 0; e < 3; ++e)
			{
				if (ed.m_uNeighbor[e] != kNavV2NoNode)
					continue;
				const Vector& va = vv[e];
				const Vector& vb = vv[(e + 1) % 3];
				const float flDX = vb.x - va.x, flDY = vb.y - va.y;
				const float flLen = std::sqrt(flDX * flDX + flDY * flDY);
				if (!std::isfinite(flLen) || flLen < 3.f)
					continue;
				const Vector vMid = (va + vb) * 0.5f;
				float flOutX = -flDY / flLen, flOutY = flDX / flLen;
				if ((vMid.x - vPadCenter.x) * flOutX + (vMid.y - vPadCenter.y) * flOutY < 0.f)
				{
					flOutX = -flOutX;
					flOutY = -flOutY;
				}
				const int iSamples = std::max(1, int(std::ceil(flLen / 32.f)));
				for (int s = 0; s < iSamples; ++s)
				{
					const float t = (float(s) + 0.5f) / float(iSamples);
					const Vector p = va + (vb - va) * t;
					const float flMargin = TFGame::HULL_HALF_WIDTH + 6.f;
					const float flStepX = p.x + flOutX * flMargin, flStepY = p.y + flOutY * flMargin;
					uint32_t uFloor = kNavV2NoNode;
					Vector vHit{};
					std::vector<uint32_t> vSkip;
					bool bLinked = false;

					// Same-height step.
					for (int attempt = 0; attempt < 4 && !bLinked; ++attempt)
					{
						if (!fQueryStaticFloor(flStepX, flStepY, p.z - m_flStepHeight, p.z + m_flStepHeight,
							kCellSize, uPadNode, vSkip, uFloor, vHit))
							break;
						++rt.m_uCandFloors;
						const float flRise = p.z - vHit.z;
						const float flGap = std::hypot(p.x - vHit.x, p.y - vHit.y);
						if (std::fabs(flRise) > m_flStepHeight || flGap > TFGame::HULL_HALF_WIDTH + 12.f)
						{
							++rt.m_uGeoRejects;
							vSkip.push_back(uFloor);
							continue;
						}
						if (fTryStep(vHit, p, flHullPad, pSelfEnt, nullptr))
						{
							fCacheLink(pi, uFloor, uPadNode, kNavV2LinkStep, vHit, p);
							fCacheLink(pi, uPadNode, uFloor, kNavV2LinkStep, p, vHit);
							bLinked = true;
							break;
						}
						++rt.m_uDynRejected;
						vSkip.push_back(uFloor);
					}

					auto fProbeRange = [&](bool bJumpRange) -> bool
					{
						const float flMinZ = bJumpRange ? p.z - TFGame::CROUCH_JUMP_REACH - 0.5f : p.z - kMaxDrop;
						const float flMaxZ = p.z - 0.5f;
						for (const float flDist : s_aPadProbe)
						{
							const float qx = p.x + flOutX * flDist, qy = p.y + flOutY * flDist;
							for (int attempt = 0; attempt < 3; ++attempt)
							{
								if (!fQueryStaticFloor(qx, qy, flMinZ, flMaxZ, 16.f, uPadNode, vSkip, uFloor, vHit))
									break;
								++rt.m_uCandFloors;
								const float flRise = p.z - vHit.z;
								const float flGap = std::hypot(p.x - vHit.x, p.y - vHit.y);
								bool bAdded = false;
								bool bEligible = false;
								if (bJumpRange && flRise > 0.5f && flRise <= TFGame::CROUCH_JUMP_REACH + .01f
									&& TFGame::CanJumpAcross(flGap, flRise, kLinkRunSpeed))
								{
									bEligible = true;
									if (fTryJump(vHit, p, flRise, pSelfEnt, nullptr))
									{
										const uint8_t uType = flRise > TFGame::JUMP_APEX ? kNavV2LinkDuckJump : kNavV2LinkJump;
										fCacheLink(pi, uFloor, uPadNode, uType, vHit, p);
										bAdded = true;
									}
									else
										++rt.m_uDynRejected;
								}
								if (flRise > m_flStepHeight && TFGame::CanWalkOffAcross(flGap, flRise, kLinkRunSpeed))
								{
									bEligible = true;
									if (fTryDrop(p, vHit, pSelfEnt, nullptr))
									{
										fCacheLink(pi, uPadNode, uFloor, kNavV2LinkDrop, p, vHit);
										bAdded = true;
									}
									else
										++rt.m_uDynRejected;
								}
								if (!bEligible && !bJumpRange)
									++rt.m_uGeoRejects;
								if (bAdded)
									return true;
								vSkip.push_back(uFloor);
							}
						}
						return false;
					};
					if (!bLinked)
						bLinked = fProbeRange(true);
					if (!bLinked)
						bLinked = fProbeRange(false);
				}
			}
		}

		// Pad-to-pad traversal candidates (nearby valid pads only).
		for (size_t oi = 0; oi < rt.m_vPads.size(); ++oi)
		{
			if (oi == pi)
				continue;
			auto& other = rt.m_vPads[oi];
			if (!other.m_bValid || other.m_uTile >= m_vTiles.size())
				continue;
			if (pad.m_vLastCenter.DistToSqr(other.m_vLastCenter) > 700.f * 700.f)
				continue;
			const auto& otherTile = m_vTiles[other.m_uTile];
			if (otherTile.m_vTris.empty() || other.m_uDefIndex >= rootState.m_vDefs.size())
				continue;
			CBaseEntity* pOtherEnt = fPadEntity(rootState.m_vDefs[other.m_uDefIndex]);
			const uint8_t uOtherArea = otherTile.m_vTris[0].m_iArea;
			const float flHullOther = uOtherArea == kNavV2AreaCrouch ? TFGame::HULL_DUCK_HEIGHT : TFGame::HULL_HEIGHT;
			for (uint32_t li = 0; li < pad.m_uNodeCount && li < tile.m_vTris.size(); ++li)
			{
				const uint32_t uPadNode = pad.m_uNodeBase + li;
				if (uPadNode >= m_vEdges.size())
					continue;
				const auto& tr = tile.m_vTris[li];
				const auto& ed = m_vEdges[uPadNode];
				const Vector vv[3] = { tr.m_vA, tr.m_vB, tr.m_vC };
				for (int e = 0; e < 3; ++e)
				{
					if (ed.m_uNeighbor[e] != kNavV2NoNode)
						continue;
					const int iSamples = 2;
					for (int s = 0; s < iSamples; ++s)
					{
						const Vector p = vv[e] + (vv[(e + 1) % 3] - vv[e]) * ((float(s) + 0.5f) / float(iSamples));
						Vector vBestQ{};
						uint32_t uBestOtherNode = kNavV2NoNode;
						float flBestD2 = FLT_MAX;
						for (uint32_t oti = 0; oti < other.m_uNodeCount && oti < otherTile.m_vTris.size(); ++oti)
						{
							const ClosestPoint_t cp = ClosestPointOnTriangleXY(otherTile.m_vTris[oti], p.x, p.y);
							if (cp.m_flDist2 < flBestD2)
							{
								flBestD2 = cp.m_flDist2;
								vBestQ = { cp.m_flX, cp.m_flY, cp.m_flZ };
								uBestOtherNode = other.m_uNodeBase + oti;
							}
						}
						if (uBestOtherNode == kNavV2NoNode)
							continue;
						const float flGap = std::sqrt(flBestD2);
						if (flGap > 200.f)
							continue;
						const float flRise = vBestQ.z - p.z;
						// A -> B
						if (std::fabs(flRise) <= m_flStepHeight && flGap <= TFGame::HULL_HALF_WIDTH + 12.f)
						{
							++rt.m_uCandFloors;
							if (fTryStep(p, vBestQ, std::min(flHullPad, flHullOther), pSelfEnt, pOtherEnt))
							{
								fCacheLink(pi, uPadNode, uBestOtherNode, kNavV2LinkStep, p, vBestQ);
								fCacheLink(pi, uBestOtherNode, uPadNode, kNavV2LinkStep, vBestQ, p);
							}
							else
								++rt.m_uDynRejected;
						}
						else if (flRise > m_flStepHeight && flRise <= TFGame::CROUCH_JUMP_REACH + .01f
							&& TFGame::CanJumpAcross(flGap, flRise, kLinkRunSpeed))
						{
							++rt.m_uCandFloors;
							if (fTryJump(p, vBestQ, flRise, pSelfEnt, pOtherEnt))
							{
								const uint8_t uType = flRise > TFGame::JUMP_APEX ? kNavV2LinkDuckJump : kNavV2LinkJump;
								fCacheLink(pi, uPadNode, uBestOtherNode, uType, p, vBestQ);
							}
							else
								++rt.m_uDynRejected;
						}
						if (flRise < -m_flStepHeight && -flRise <= kMaxDrop
							&& TFGame::CanWalkOffAcross(flGap, -flRise, kLinkRunSpeed))
						{
							++rt.m_uCandFloors;
							if (fTryDrop(p, vBestQ, pSelfEnt, pOtherEnt))
								fCacheLink(pi, uPadNode, uBestOtherNode, kNavV2LinkDrop, p, vBestQ);
							else
								++rt.m_uDynRejected;
						}
						// B -> A reverse.
						const float flRiseRev = -flRise;
						if (std::fabs(flRiseRev) <= m_flStepHeight && flGap <= TFGame::HULL_HALF_WIDTH + 12.f)
						{
							++rt.m_uCandFloors;
							if (fTryStep(vBestQ, p, std::min(flHullPad, flHullOther), pSelfEnt, pOtherEnt))
							{
								fCacheLink(pi, uBestOtherNode, uPadNode, kNavV2LinkStep, vBestQ, p);
								fCacheLink(pi, uPadNode, uBestOtherNode, kNavV2LinkStep, p, vBestQ);
							}
							else
								++rt.m_uDynRejected;
						}
						else if (flRiseRev > m_flStepHeight && flRiseRev <= TFGame::CROUCH_JUMP_REACH + .01f
							&& TFGame::CanJumpAcross(flGap, flRiseRev, kLinkRunSpeed))
						{
							++rt.m_uCandFloors;
							if (fTryJump(vBestQ, p, flRiseRev, pSelfEnt, pOtherEnt))
							{
								const uint8_t uType = flRiseRev > TFGame::JUMP_APEX ? kNavV2LinkDuckJump : kNavV2LinkJump;
								fCacheLink(pi, uBestOtherNode, uPadNode, uType, vBestQ, p);
							}
							else
								++rt.m_uDynRejected;
						}
						if (flRiseRev < -m_flStepHeight && -flRiseRev <= kMaxDrop
							&& TFGame::CanWalkOffAcross(flGap, -flRiseRev, kLinkRunSpeed))
						{
							++rt.m_uCandFloors;
							if (fTryDrop(vBestQ, p, pSelfEnt, pOtherEnt))
								fCacheLink(pi, uBestOtherNode, uPadNode, kNavV2LinkDrop, vBestQ, p);
							else
								++rt.m_uDynRejected;
						}
					}
				}
			}
		}
		pad.m_bLinksDirty = false;
	}

	// Replay retained cached links, then internal pad triangle adjacency.
	auto fLinkEndpointValid = [&](uint32_t uNode) -> bool
	{
		if (uNode >= m_uNodeCount || uNode >= m_vNodeKeep.size() || !m_vNodeKeep[uNode])
			return false;
		const int iPad = fPadOfNode(uNode);
		return iPad < 0 || rt.m_vPads[size_t(iPad)].m_bValid;
	};
	for (size_t pi = 0; pi < rt.m_vPads.size(); ++pi)
	{
		const auto& pad = rt.m_vPads[pi];
		if (!pad.m_bValid)
			continue;
		for (const auto& l : pad.m_vLinks)
		{
			if (!fLinkEndpointValid(l.m_uFrom) || !fLinkEndpointValid(l.m_uTo))
				continue;
			fAddArc(l.m_uFrom, l.m_uTo, l.m_iType, l.m_vFrom, l.m_vTo, true);
		}
	}
	for (size_t pi = 0; pi < rt.m_vPads.size(); ++pi)
	{
		const auto& pad = rt.m_vPads[pi];
		if (!pad.m_bValid || pad.m_uTile >= m_vTiles.size())
			continue;
		const auto& tile = m_vTiles[pad.m_uTile];
		for (uint32_t li = 0; li < pad.m_uNodeCount && li < tile.m_vTris.size(); ++li)
		{
			const uint32_t uNode = pad.m_uNodeBase + li;
			if (uNode >= m_vEdges.size())
				continue;
			const auto& tr = tile.m_vTris[li];
			const auto& ed = m_vEdges[uNode];
			const Vector vv[3] = { tr.m_vA, tr.m_vB, tr.m_vC };
			for (int e = 0; e < 3; ++e)
			{
				const uint32_t uNb = ed.m_uNeighbor[e];
				if (uNb == kNavV2NoNode || fPadOfNode(uNb) < 0)
					continue;
				const Vector d = vv[(e + 1) % 3] - vv[e];
				constexpr float kPortalScale = 1.f / 65535.f;
				Vector left = vv[e] + d * (ed.m_uPortalStart[e] * kPortalScale);
				Vector right = vv[e] + d * (ed.m_uPortalEnd[e] * kPortalScale);
				const Vector& vOpp = vv[(e + 2) % 3];
				if ((right.x - left.x) * (vOpp.y - left.y) - (right.y - left.y) * (vOpp.x - left.x) > 0.f)
					std::swap(left, right);
				fAddArc(uNode, uNb, 0, left, right, false);
			}
		}
	}

	// Directed connectivity overlay: pad nodes 0..padCount-1, static comps after.
	// Always allocate the pad slots, even with zero external edges, so an
	// occupied isolated pad remains internally routable.
	int iOverlayNodes = int(rt.m_vPads.size());
	if (!vConns.empty())
	{
		auto fCompNode = [&](uint32_t uComp) -> int
		{
			auto it = rt.m_mCompNode.find(uComp);
			if (it != rt.m_mCompNode.end())
				return int(it->second);
			const uint32_t uId = uint32_t(iOverlayNodes++);
			rt.m_mCompNode.emplace(uComp, uId);
			return int(uId);
		};
		for (const auto& c : vConns)
		{
			if (c.m_iPadA >= 0 && c.m_iPadB < 0)
				fCompNode(c.m_uCompB);
			else if (c.m_iPadA < 0 && c.m_iPadB >= 0)
				fCompNode(c.m_uCompA);
		}
		rt.m_vOverlayAdj.assign(size_t(iOverlayNodes), {});
		auto fAddOverlay = [&](int a, int b)
		{
			if (a < 0 || b < 0 || a == b)
				return;
			auto& adj = rt.m_vOverlayAdj[size_t(a)];
			if (std::find(adj.begin(), adj.end(), uint32_t(b)) == adj.end())
				adj.push_back(uint32_t(b));
		};
		for (const auto& c : vConns)
		{
			if (c.m_iPadA >= 0 && c.m_iPadB >= 0)
				fAddOverlay(c.m_iPadA, c.m_iPadB);
			else if (c.m_iPadA >= 0)
				fAddOverlay(c.m_iPadA, fCompNode(c.m_uCompB));
			else if (c.m_iPadB >= 0)
				fAddOverlay(fCompNode(c.m_uCompA), c.m_iPadB);
		}
	}
	else
		rt.m_vOverlayAdj.assign(size_t(iOverlayNodes), {});
	return true;
}

void CNavEngineV2::BuildNodeLookup()
{
	m_vNodeTile.assign(m_uNodeCount, kNavV2NoIndex);
	m_vNodeTri.assign(m_uNodeCount, kNavV2NoIndex);
	for (uint32_t ti = 0; ti < uint32_t(m_vTiles.size()); ++ti)
	{
		const auto& tile = m_vTiles[ti];
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			const uint32_t uNode = tile.m_uNodeBase + i;
			m_vNodeTile[uNode] = uint16_t(ti);
			m_vNodeTri[uNode] = uint16_t(i);
		}
	}
}

void CNavEngineV2::BuildIntraTileAdjacency()
{
	for (auto& tile : m_vTiles)
	{
		const int iNT = int(tile.m_vTris.size());
		if (iNT <= 0)
			continue;
		std::unordered_map<uint64_t, uint32_t> mVertIds;
		mVertIds.reserve(size_t(iNT) * 3);
		std::vector<std::array<uint32_t, 3>> vTriVerts;
		vTriVerts.resize(size_t(iNT));
		auto fGetVid = [&](const Vector& v) -> uint32_t
		{
			const uint64_t uKey = VertexKey(v);
			auto it = mVertIds.find(uKey);
			if (it != mVertIds.end())
				return it->second;
			const uint32_t uNew = uint32_t(mVertIds.size());
			mVertIds.emplace(uKey, uNew);
			return uNew;
		};
		for (int i = 0; i < iNT; ++i)
		{
			const auto& tr = tile.m_vTris[size_t(i)];
			vTriVerts[size_t(i)] = { fGetVid(tr.m_vA), fGetVid(tr.m_vB), fGetVid(tr.m_vC) };
		}
		std::unordered_map<uint64_t, uint32_t> mEdges;
		mEdges.reserve(size_t(iNT) * 3);
		for (int i = 0; i < iNT; ++i)
		{
			for (int e = 0; e < 3; ++e)
			{
				const uint32_t ua = vTriVerts[size_t(i)][size_t(e)];
				const uint32_t ub = vTriVerts[size_t(i)][size_t((e + 1) % 3)];
				if (ua == ub)
					continue;
				const uint32_t ulo = std::min(ua, ub), uhi = std::max(ua, ub);
				const uint64_t uKey = (uint64_t(ulo) << 32) | uint64_t(uhi);
				const uint32_t uPack = uint32_t(i * 3 + e);
				auto it = mEdges.find(uKey);
				if (it == mEdges.end())
				{
					mEdges.emplace(uKey, uPack);
				}
				else
				{
					const uint32_t uOther = it->second;
					const int j = int(uOther / 3);
					const int ej = int(uOther % 3);
					if (j == i)
						continue;
					NavV2Edge_t& tA = m_vEdges[tile.m_uNodeBase + uint32_t(i)];
					NavV2Edge_t& tB = m_vEdges[tile.m_uNodeBase + uint32_t(j)];
					if (tA.m_uNeighbor[e] == kNavV2NoNode && tB.m_uNeighbor[size_t(ej)] == kNavV2NoNode)
					{
						tA.m_uNeighbor[e] = tile.m_uNodeBase + uint32_t(j);
						tB.m_uNeighbor[size_t(ej)] = tile.m_uNodeBase + uint32_t(i);
					}
				}
			}
		}
	}
}

void CNavEngineV2::BuildSeamAdjacency(std::vector<NavV2Link_t>* jumps)
{
	struct SeamEdge_t
	{
		uint32_t m_uTile = 0;
		uint32_t m_uTri = 0;
		uint32_t m_uEdge = 0;
		float m_flLo = 0.f;
		float m_flHi = 0.f;
		float m_flZAtLo = 0.f;
		float m_flZAtHi = 0.f;
		std::vector<std::pair<float, float>> occupied;
	};
	// Key = boundary grid line index; tile right edge at line (tx+1), left edge at line tx.
	std::unordered_map<int, std::vector<SeamEdge_t>> mRight, mLeft, mTop, mBottom;
	constexpr float kTol = 2.5f;
	for (uint32_t ti = 0; ti < uint32_t(m_vTiles.size()); ++ti)
	{
		const auto& tile = m_vTiles[ti];
		if (tile.m_iTx >= kAttachedPadTileTx)
			continue;
		const float flMinX = float(tile.m_iTx) * kTileWorld;
		const float flMaxX = float(tile.m_iTx + 1) * kTileWorld;
		const float flMinY = float(tile.m_iTy) * kTileWorld;
		const float flMaxY = float(tile.m_iTy + 1) * kTileWorld;
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			const auto& tr = tile.m_vTris[i];
			const auto& edge = m_vEdges[tile.m_uNodeBase + i];
			for (uint32_t e = 0; e < 3; ++e)
			{
				if (edge.m_uNeighbor[e] != kNavV2NoNode)
					continue;
				const Vector& a = e == 0 ? tr.m_vA : (e == 1 ? tr.m_vB : tr.m_vC);
				const Vector& b = e == 0 ? tr.m_vB : (e == 1 ? tr.m_vC : tr.m_vA);
				// Vertical X seam (edge along Y at constant X).
				if (std::fabs(a.x - b.x) <= kTol)
				{
					if (std::fabs(a.x - flMaxX) <= kTol)
					{
						SeamEdge_t se;
						se.m_uTile = ti; se.m_uTri = i; se.m_uEdge = e;
						se.m_flLo = std::min(a.y, b.y); se.m_flHi = std::max(a.y, b.y);
						if (a.y <= b.y) { se.m_flZAtLo = a.z; se.m_flZAtHi = b.z; }
						else { se.m_flZAtLo = b.z; se.m_flZAtHi = a.z; }
						if (se.m_flHi - se.m_flLo > 1.f)
							mRight[tile.m_iTx + 1].push_back(se);
					}
					if (std::fabs(a.x - flMinX) <= kTol)
					{
						SeamEdge_t se;
						se.m_uTile = ti; se.m_uTri = i; se.m_uEdge = e;
						se.m_flLo = std::min(a.y, b.y); se.m_flHi = std::max(a.y, b.y);
						if (a.y <= b.y) { se.m_flZAtLo = a.z; se.m_flZAtHi = b.z; }
						else { se.m_flZAtLo = b.z; se.m_flZAtHi = a.z; }
						if (se.m_flHi - se.m_flLo > 1.f)
							mLeft[tile.m_iTx].push_back(se);
					}
				}
				// Horizontal Y seam (edge along X at constant Y).
				if (std::fabs(a.y - b.y) <= kTol)
				{
					if (std::fabs(a.y - flMaxY) <= kTol)
					{
						SeamEdge_t se;
						se.m_uTile = ti; se.m_uTri = i; se.m_uEdge = e;
						se.m_flLo = std::min(a.x, b.x); se.m_flHi = std::max(a.x, b.x);
						if (a.x <= b.x) { se.m_flZAtLo = a.z; se.m_flZAtHi = b.z; }
						else { se.m_flZAtLo = b.z; se.m_flZAtHi = a.z; }
						if (se.m_flHi - se.m_flLo > 1.f)
							mTop[tile.m_iTy + 1].push_back(se);
					}
					if (std::fabs(a.y - flMinY) <= kTol)
					{
						SeamEdge_t se;
						se.m_uTile = ti; se.m_uTri = i; se.m_uEdge = e;
						se.m_flLo = std::min(a.x, b.x); se.m_flHi = std::max(a.x, b.x);
						if (a.x <= b.x) { se.m_flZAtLo = a.z; se.m_flZAtHi = b.z; }
						else { se.m_flZAtLo = b.z; se.m_flZAtHi = a.z; }
						if (se.m_flHi - se.m_flLo > 1.f)
							mBottom[tile.m_iTy].push_back(se);
					}
				}
			}
		}
	}

	auto fMatch = [&](std::vector<SeamEdge_t>& vA, std::vector<SeamEdge_t>& vB, int axis)
	{
		const float fStepLimit = m_flStepHeight + kCellHeight;
		struct Cand_t { int a; int b; float lo, hi; };
		auto height = [](const SeamEdge_t& e, float x)
		{
			return std::lerp(e.m_flZAtLo, e.m_flZAtHi, (x - e.m_flLo) / (e.m_flHi - e.m_flLo));
		};
		std::vector<Cand_t> vCands;
		for (int ia = 0; ia < int(vA.size()); ++ia)
		{
			const auto& ea = vA[size_t(ia)];
			for (int ib = 0; ib < int(vB.size()); ++ib)
			{
				const auto& eb = vB[size_t(ib)];
				const float lo = std::max(ea.m_flLo, eb.m_flLo);
				const float hi = std::min(ea.m_flHi, eb.m_flHi);
				const float ov = hi - lo;
				// Portals already describe eroded player-center space; one voxel can be a valid doorway half.
				if (ov < kCellSize)
					continue;
				// Height difference is linear. Clip both signs, including crossing ramps.
				const float d0 = height(ea, lo) - height(eb, lo);
				const float d1 = height(ea, hi) - height(eb, hi);
				float start = lo, end = hi;
				for (float limit : { kDropThreshold, fStepLimit })
				{
					if (std::min(d0, d1) > limit || std::max(d0, d1) < -limit)
					{
						end = start;
						break;
					}
					if (std::fabs(d0) > limit)
						start = lo + ov * ((std::copysign(limit, d0) - d0) / (d1 - d0));
					if (std::fabs(d1) > limit)
						end = lo + ov * ((std::copysign(limit, d1) - d0) / (d1 - d0));
					if (jumps && limit == kDropThreshold && end - start >= 8.f)
					{
						// For a jump-only seam, probe inside both triangles at the centre
						// of the reachable interval. A walk portal takes priority below.
						const float mid = (start + end) * 0.5f;
						if (std::fabs(height(ea, mid) - height(eb, mid)) <= fStepLimit)
							continue;
						auto sample = [&](const SeamEdge_t& edge, float offset)
						{
							const auto& tri = m_vTiles[edge.m_uTile].m_vTris[edge.m_uTri];
							Vector q = edge.m_uEdge == 0 ? tri.m_vA : (edge.m_uEdge == 1 ? tri.m_vB : tri.m_vC);
							q[axis] = mid;
							q[1 - axis] += offset;
							const auto p = ClosestPointOnTriangleXY(tri, q.x, q.y);
							return Vector(p.m_flX, p.m_flY, p.m_flZ);
						};
						jumps->push_back({ m_vTiles[ea.m_uTile].m_uNodeBase + ea.m_uTri,
							m_vTiles[eb.m_uTile].m_uNodeBase + eb.m_uTri, sample(ea, -12.f), sample(eb, 12.f), kNavV2LinkJump });
					}
				}
				if (end - start >= kCellSize)
					vCands.push_back({ ia, ib, start, end });
			}
		}
		std::sort(vCands.begin(), vCands.end(), [](const Cand_t& x, const Cand_t& y)
		{
			if (x.hi - x.lo != y.hi - y.lo) return x.hi - x.lo > y.hi - y.lo;
			return std::tie(x.a, x.b, x.lo, x.hi) < std::tie(y.a, y.b, y.lo, y.hi);
		});
		for (const auto& c : vCands)
		{
			auto& ea = vA[size_t(c.a)];
			auto& eb = vB[size_t(c.b)];
			std::vector<std::pair<float, float>> available{ {c.lo, c.hi} };
			for (const auto* edge : { &ea, &eb })
				for (const auto& [lo, hi] : edge->occupied)
				{
					std::vector<std::pair<float, float>> remaining;
					for (const auto& [a, b] : available)
					{
						if (hi <= a || lo >= b) remaining.emplace_back(a, b);
						else
						{
							if (lo - a >= kCellSize) remaining.emplace_back(a, lo);
							if (b - hi >= kCellSize) remaining.emplace_back(hi, b);
						}
					}
					available = std::move(remaining);
				}
			for (const auto& [lo, hi] : available)
			{
				ea.occupied.emplace_back(lo, hi);
				eb.occupied.emplace_back(lo, hi);
				for (const auto* edge : { &ea, &eb })
				{
					const auto& tri = m_vTiles[edge->m_uTile].m_vTris[edge->m_uTri];
					const uint32_t from = m_vTiles[edge->m_uTile].m_uNodeBase + edge->m_uTri;
					const auto& other = edge == &ea ? eb : ea;
					const uint32_t to = m_vTiles[other.m_uTile].m_uNodeBase + other.m_uTri;
					auto& edgeData = m_vEdges[from];
					const Vector* verts[] = { &tri.m_vA, &tri.m_vB, &tri.m_vC };
					const auto e = edge->m_uEdge;
					const float a = (*verts[e])[axis], b = (*verts[(e + 1) % 3])[axis];
					auto fQuantize = [](float flFraction)
					{
						return uint16_t(std::lround(std::clamp(flFraction, 0.f, 1.f) * 65535.f));
					};
					const uint16_t start = fQuantize(((a < b ? lo : hi) - a) / (b - a));
					const uint16_t end = fQuantize(((a < b ? hi : lo) - a) / (b - a));
					if (edgeData.m_uNeighbor[e] == kNavV2NoNode)
					{
						edgeData.m_uNeighbor[e] = to;
						edgeData.m_uPortalStart[e] = start;
						edgeData.m_uPortalEnd[e] = end;
					}
					else m_vExtraWalkPortals.push_back({ from, to, uint8_t(e), start, end });
				}
			}
		}
	};

	for (auto& [line, vR] : mRight)
	{
		auto it = mLeft.find(line);
		if (it != mLeft.end())
			fMatch(vR, it->second, 1);
	}
	for (auto& [line, vT] : mTop)
	{
		auto it = mBottom.find(line);
		if (it != mBottom.end())
			fMatch(vT, it->second, 0);
	}
	std::sort(m_vExtraWalkPortals.begin(), m_vExtraWalkPortals.end(), [](const WalkPortal_t& a, const WalkPortal_t& b)
	{
		return std::tie(a.from, a.edge, a.start, a.end, a.to) < std::tie(b.from, b.edge, b.start, b.end, b.to);
	});
}

void CNavEngineV2::BuildSpatialGrid()
{
	if (m_uNodeCount == 0)
		return;
	float flMinX = FLT_MAX, flMinY = FLT_MAX, flMaxX = -FLT_MAX, flMaxY = -FLT_MAX;
	for (const auto& tile : m_vTiles)
	{
		if (tile.m_iTx >= kAttachedPadTileTx)
			continue;
		for (const auto& tr : tile.m_vTris)
		{
			flMinX = std::min({ flMinX, tr.m_vA.x, tr.m_vB.x, tr.m_vC.x });
			flMinY = std::min({ flMinY, tr.m_vA.y, tr.m_vB.y, tr.m_vC.y });
			flMaxX = std::max({ flMaxX, tr.m_vA.x, tr.m_vB.x, tr.m_vC.x });
			flMaxY = std::max({ flMaxY, tr.m_vA.y, tr.m_vB.y, tr.m_vC.y });
		}
	}
	if (flMaxX < flMinX)
		return;
	m_flSpatialMinX = flMinX - 1.f;
	m_flSpatialMinY = flMinY - 1.f;
	m_iSpatialW = std::max(1, int(std::floor((flMaxX - m_flSpatialMinX) / kSpatialCell)) + 1);
	m_iSpatialH = std::max(1, int(std::floor((flMaxY - m_flSpatialMinY) / kSpatialCell)) + 1);
	if (m_iSpatialW > 2048 || m_iSpatialH > 2048)
		return;
	const size_t uCells = size_t(m_iSpatialW) * size_t(m_iSpatialH);
	m_vSpatialOffsets.assign(uCells + 1, 0);
	auto fCellRange = [&](const NavV2Tri_t& tr, int& x0, int& y0, int& x1, int& y1)
	{
		const float flTMinX = std::min({ tr.m_vA.x, tr.m_vB.x, tr.m_vC.x });
		const float flTMaxX = std::max({ tr.m_vA.x, tr.m_vB.x, tr.m_vC.x });
		const float flTMinY = std::min({ tr.m_vA.y, tr.m_vB.y, tr.m_vC.y });
		const float flTMaxY = std::max({ tr.m_vA.y, tr.m_vB.y, tr.m_vC.y });
		x0 = std::clamp(int(std::floor((flTMinX - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		y0 = std::clamp(int(std::floor((flTMinY - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
		x1 = std::clamp(int(std::floor((flTMaxX - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		y1 = std::clamp(int(std::floor((flTMaxY - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
	};
	for (const auto& tile : m_vTiles)
	{
		if (tile.m_iTx >= kAttachedPadTileTx)
			continue;
		for (const auto& tr : tile.m_vTris)
		{
			int x0, y0, x1, y1;
			fCellRange(tr, x0, y0, x1, y1);
			for (int y = y0; y <= y1; ++y)
				for (int x = x0; x <= x1; ++x)
					m_vSpatialOffsets[size_t(y) * m_iSpatialW + size_t(x) + 1]++;
		}
	}
	for (size_t i = 0; i < uCells; ++i)
		m_vSpatialOffsets[i + 1] += m_vSpatialOffsets[i];
	m_vSpatialNodes.assign(m_vSpatialOffsets[uCells], kNavV2NoNode);
	std::vector<uint32_t> vCursor(m_vSpatialOffsets.begin(), m_vSpatialOffsets.end() - 1);
	for (uint32_t ti = 0; ti < uint32_t(m_vTiles.size()); ++ti)
	{
		const auto& tile = m_vTiles[ti];
		if (tile.m_iTx >= kAttachedPadTileTx)
			continue;
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			int x0, y0, x1, y1;
			fCellRange(tile.m_vTris[i], x0, y0, x1, y1);
			const uint32_t uNode = tile.m_uNodeBase + i;
			for (int y = y0; y <= y1; ++y)
				for (int x = x0; x <= x1; ++x)
				{
					const size_t uCell = size_t(y) * m_iSpatialW + size_t(x);
					m_vSpatialNodes[vCursor[uCell]++] = uNode;
				}
		}
	}
}

bool CNavEngineV2::QueryNearestSurface(float flX, float flY, float flMinZ, float flMaxZ, float flRadiusXY,
	uint32_t uIgnoreNode, uint32_t& uOutNode, Vector& vOutPoint, float& flOutDistXY,
	std::span<const NavV2Floor_t> floors, bool bOnlyKept) const
{
	const auto* pAttached = m_pAttachedRuntime.get();
	const bool bHasAttached = pAttached && !pAttached->m_vPads.empty();
	if ((m_iSpatialW <= 0 || m_iSpatialH <= 0 || m_vSpatialOffsets.empty()) && !bHasAttached)
		return false;
	const float flR2 = flRadiusXY * flRadiusXY;
	const float flIdealZ = (flMinZ + flMaxZ) * 0.5f;
	float flBest2 = flR2 + 1.f;
	float flBestDz = FLT_MAX;
	bool bFound = false;
	auto fIsAttachedNode = [&](uint32_t uNode) -> bool
	{
		if (!bHasAttached)
			return false;
		for (const auto& pad : pAttached->m_vPads)
			if (uNode >= pad.m_uNodeBase && uNode < pad.m_uNodeBase + pad.m_uNodeCount)
				return true;
		return false;
	};
	auto fConsider = [&](uint32_t uNode)
	{
		if (uNode == uIgnoreNode || uNode >= m_vNodeTile.size())
			return;
		if ((bOnlyKept || fIsAttachedNode(uNode)) && (uNode >= m_vNodeKeep.size() || !m_vNodeKeep[uNode]))
			return;
		const uint32_t uTile = m_vNodeTile[uNode];
		const uint32_t uTri = m_vNodeTri[uNode];
		if (uTile >= m_vTiles.size() || uTri >= m_vTiles[uTile].m_vTris.size())
			return;
		const ClosestPoint_t cp = ClosestPointOnTriangleXY(m_vTiles[uTile].m_vTris[uTri], flX, flY);
		if (cp.m_flZ > flMaxZ)
			return;
		Vector point{ cp.m_flX, cp.m_flY, cp.m_flZ };
		if (!floors.empty()) point.z = NavV2FloorHeight(point, floors);
		if (point.z < flMinZ || point.z > flMaxZ)
			return;
		const float flDz = std::fabs(point.z - flIdealZ);
		const float flEps = 1e-3f;
		const bool bBetter = cp.m_flDist2 < flBest2 - flEps
			|| (std::fabs(cp.m_flDist2 - flBest2) <= flEps && flDz < flBestDz - flEps);
		if (!bBetter)
			return;
		flBest2 = cp.m_flDist2;
		flBestDz = flDz;
		uOutNode = uNode;
		vOutPoint = point;
		bFound = true;
	};
	if (bHasAttached)
	{
		for (const auto& pad : pAttached->m_vPads)
			for (uint32_t n = pad.m_uNodeBase; n < pad.m_uNodeBase + pad.m_uNodeCount; ++n)
				fConsider(n);
	}
	if (m_iSpatialW > 0 && m_iSpatialH > 0 && !m_vSpatialOffsets.empty())
	{
		const int x0 = std::clamp(int(std::floor((flX - flRadiusXY - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		const int x1 = std::clamp(int(std::floor((flX + flRadiusXY - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		const int y0 = std::clamp(int(std::floor((flY - flRadiusXY - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
		const int y1 = std::clamp(int(std::floor((flY + flRadiusXY - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
		for (int y = y0; y <= y1; ++y)
		{
			for (int x = x0; x <= x1; ++x)
			{
				const size_t uCell = size_t(y) * m_iSpatialW + size_t(x);
				const uint32_t uBeg = m_vSpatialOffsets[uCell];
				const uint32_t uEnd = m_vSpatialOffsets[uCell + 1];
				for (uint32_t k = uBeg; k < uEnd; ++k)
					fConsider(m_vSpatialNodes[k]);
			}
		}
	}
	if (bFound)
		flOutDistXY = std::sqrt(std::max(0.f, flBest2));
	return bFound;
}

bool CNavEngineV2::IsDirectNeighbor(uint32_t uFrom, uint32_t uTo) const
{
	if (uFrom >= m_vNodeTile.size() || uTo >= m_vNodeTile.size() || uFrom >= m_vEdges.size())
		return false;
	bool found = false;
	ForEachWalkPortal(uFrom, [&](uint32_t to, uint8_t, uint16_t, uint16_t) { found |= to == uTo; });
	return found;
}

void CNavEngineV2::GenerateOffMeshLinks(const std::vector<NavV2Link_t>& seamJumps)
{
	m_vLinks.clear();
	if (m_uNodeCount == 0)
		return;
	std::unordered_set<uint64_t> setLinks;
	setLinks.reserve(8192);

	// The engine's static trace excludes brush entities. Sweep the player hull
	// separately against the same fixed panels used in the heightfield.
	auto hitsPane = [&](const Vector& a, const Vector& b)
	{
		for (const auto& pane : m_vPanes)
		{
			const Vector lo = pane.mins - Vector(24.f, 24.f, 62.f);
			const Vector hi = pane.maxs + Vector(24.f, 24.f, 0.f);
			float enter = 0.f, leave = 1.f;
			for (int axis = 0; axis < 3 && enter <= leave; ++axis)
			{
				const float delta = b[axis] - a[axis];
				if (std::fabs(delta) < 1e-6f)
				{
					if (a[axis] <= lo[axis] || a[axis] >= hi[axis])
						leave = -1.f;
					continue;
				}
				const float t0 = (lo[axis] - a[axis]) / delta, t1 = (hi[axis] - a[axis]) / delta;
				enter = std::max(enter, std::min(t0, t1));
				leave = std::min(leave, std::max(t0, t1));
			}
			if (enter < leave)
				return true;
		}
		return false;
	};
	auto hitsStaticSolid = [&](const Vector& a, const Vector& b)
	{
		if (!m_pBake)
			return false;
		for (const auto& solid : m_pBake->m_vStaticSolids)
		{
			const Vector lo = solid.mins - Vector(24.f, 24.f, 62.f);
			const Vector hi = solid.maxs + Vector(24.f, 24.f, 0.f);
			float enter = 0.f, leave = 1.f;
			for (int axis = 0; axis < 3 && enter <= leave; ++axis)
			{
				const float delta = b[axis] - a[axis];
				if (std::fabs(delta) < 1e-6f)
				{
					if (a[axis] <= lo[axis] || a[axis] >= hi[axis])
						leave = -1.f;
					continue;
				}
				const float t0 = (lo[axis] - a[axis]) / delta, t1 = (hi[axis] - a[axis]) / delta;
				enter = std::max(enter, std::min(t0, t1));
				leave = std::min(leave, std::max(t0, t1));
			}
			if (enter < leave)
				return true;
		}
		return false;
	};
	auto fWants = [&](uint32_t uFrom, uint32_t uTo, uint8_t uType, const Vector& a, const Vector& b) -> bool
	{
		if (uFrom == uTo || uFrom >= m_uNodeCount || uTo >= m_uNodeCount || IsDirectNeighbor(uFrom, uTo))
			return false;
		if (m_vLinks.size() >= kMaxLinks)
			return false;
		const uint64_t uKey = (uint64_t(uFrom) << 32) | uint64_t(uTo);
		if (setLinks.contains(uKey))
			return false;
		if (uType == kNavV2LinkDrop)
		{
			const Vector corner(b.x, b.y, a.z);
			return !hitsPane(a, corner) && !hitsPane(corner, b)
				&& !hitsStaticSolid(a, corner) && !hitsStaticSolid(corner, b);
		}
		return !hitsPane(a, b) && !hitsPane(a + Vector(0,0,24), b + Vector(0,0,24))
			&& !hitsStaticSolid(a, b) && !hitsStaticSolid(a + Vector(0,0,24), b + Vector(0,0,24));
	};
	#include "NavV2Spans.inl"
	auto fCommit = [&](uint32_t uFrom, uint32_t uTo, uint8_t uType, const Vector& a, const Vector& b)
	{
		NavV2Link_t l;
		l.m_uFrom = uFrom;
		l.m_uTo = uTo;
		l.m_iType = uType;
		l.m_vFrom = a;
		l.m_vTo = b;
		if (!buildSpan(l)) return;
		setLinks.insert((uint64_t(uFrom) << 32) | uint64_t(uTo));
		m_vLinks.push_back(l);
	};

	for (const auto& link : seamJumps)
	{
		const auto& a = link.m_vFrom;
		const auto& b = link.m_vTo;
		const float rise = std::fabs(a.z - b.z);
		const float gap = std::hypot(a.x - b.x, a.y - b.y);
		if (rise <= m_flStepHeight + kCellHeight || rise > TFGame::CROUCH_JUMP_REACH + .01f || gap < 4.f
			|| IsDirectNeighbor(link.m_uFrom, link.m_uTo))
			continue;
		const float z = std::max(a.z, b.z);
		const Vector topA(a.x, a.y, z), topB(b.x, b.y, z);
		if (hitsPane(topA, topB) || hitsStaticSolid(topA, topB) || (a.z < z && !NavV2TraceClear(a, topA))
			|| !NavV2TraceClear(topA, topB) || (b.z < z && !NavV2TraceClear(topB, b)))
			continue;
		if (fWants(link.m_uFrom, link.m_uTo, kNavV2LinkJump, a, b))
			fCommit(link.m_uFrom, link.m_uTo, kNavV2LinkJump, a, b);
		if (fWants(link.m_uTo, link.m_uFrom, kNavV2LinkJump, b, a))
			fCommit(link.m_uTo, link.m_uFrom, kNavV2LinkJump, b, a);
	}
	static constexpr float s_aProbeDists[] = { 18.f, 32.f, 48.f, 68.f, 92.f, 120.f, 152.f, 188.f, 228.f, 272.f, 320.f, 370.f };

	for (uint32_t ti = 0; ti < uint32_t(m_vTiles.size()); ++ti)
	{
		const auto& tile = m_vTiles[ti];
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			const auto& tr = tile.m_vTris[i];
			const uint32_t uFrom = tile.m_uNodeBase + i;
			const Vector vCentroid = (tr.m_vA + tr.m_vB + tr.m_vC) / 3.f;
			for (int e = 0; e < 3; ++e)
			{
				ForEachUncoveredEdgeFragment(uFrom, uint8_t(e), [&](const Vector& va, const Vector& vb)
				{
					const float flDX = vb.x - va.x, flDY = vb.y - va.y;
					const float flLen = std::sqrt(flDX * flDX + flDY * flDY);
					if (flLen < 4.f)
						return;
					const Vector vMid = (va + vb) * 0.5f;
					// True edge outward normal: perpendicular to the edge, pointing away
					// from the triangle centroid (vMid - vCentroid is not perpendicular
					// on long skinny triangles).
					float flOutX = -flDY, flOutY = flDX;
					if ((vMid.x - vCentroid.x) * flOutX + (vMid.y - vCentroid.y) * flOutY < 0.f)
					{
						flOutX = -flOutX;
						flOutY = -flOutY;
					}
					flOutX /= flLen;
					flOutY /= flLen;
					const int iSamples = std::max(1, int(std::ceil(flLen / 24.f)));
					for (int s = 0; s < iSamples; ++s)
					{
						const float t = (float(s) + 0.5f) / float(iSamples);
						const Vector p = va + (vb - va) * t;
						for (float flDist : s_aProbeDists)
						{
							const float qx = p.x + flOutX * flDist;
							const float qy = p.y + flOutY * flDist;
							uint32_t uTo = kNavV2NoNode;
							Vector vHit = {};
							float flHitDist = 0.f;
							if (!QueryNearestSurface(qx, qy, p.z - kMaxDrop, p.z + kDropThreshold + 8.f, 24.f, uFrom, uTo, vHit, flHitDist))
								continue;
							if (IsDirectNeighbor(uFrom, uTo))
								break;
							const float flDrop = p.z - vHit.z;
							const float flGap = std::sqrt((vHit.x - p.x) * (vHit.x - p.x) + (vHit.y - p.y) * (vHit.y - p.y));
							if (flDrop > kDropThreshold)
							{
								// A walking drop only carries horizontal momentum for the fall
								// time. Longer gaps are pits/chasms, not drop links: the hull
								// would fall into the hole instead of reaching the landing.
								const float flMaxReach = kLinkRunSpeed * std::sqrt(2.f * flDrop / TFGame::GRAVITY) + 48.f;
								if (flGap > flMaxReach)
									continue;
								if (fWants(uFrom, uTo, kNavV2LinkDrop, p, vHit) && NavV2TraceClearDrop(p, vHit))
								{
									// Drops land on a point of the lower surface; no target
									// boundary-edge overlap is required.
									NavV2Link_t l;
									l.m_uFrom = uFrom;
									l.m_uTo = uTo;
									l.m_iType = kNavV2LinkDrop;
									// Keep the exact departure tested above; the rest of the edge is unvalidated.
									l.m_vFrom = p;
									l.m_vTo = vHit;
									l.fromHalf = {};
									l.toHalf = {};
									setLinks.insert((uint64_t(uFrom) << 32) | uint64_t(uTo));
									m_vLinks.push_back(l);
									break;
								}
								// Rim hull overlaps the upper floor at short probes; try
								// further out over the opening instead of stopping here.
								continue;
							}
							if (flDrop >= -TFGame::CROUCH_JUMP_REACH && flDrop <= TFGame::CROUCH_JUMP_REACH && flGap >= 8.f && flDist <= 152.f)
							{
								const bool bFwd = fWants(uFrom, uTo, kNavV2LinkJump, p, vHit);
								const bool bRev = fWants(uTo, uFrom, kNavV2LinkJump, vHit, p);
								if (bFwd || bRev)
								{
									if (bFwd) fCommit(uFrom, uTo, kNavV2LinkJump, p, vHit);
									if (bRev) fCommit(uTo, uFrom, kNavV2LinkJump, vHit, p);
								}
								break;
							}
							// Hit higher geometry or a non-jumpable ledge: stop probing outward.
							break;
						}
					}
				});
			}
		}
	}
}

void CNavEngineV2::PruneComponents()
{
	m_vNodeComp.assign(m_uNodeCount, 0);
	m_vCompKeep.clear();
	m_vCompArea.clear();
	m_uComponentCount = 0;
	m_uKeptComponents = 0;
	m_uKeptNodes = 0;
	m_iKeptTris = 0;
	m_iKeptDrops = 0;
	m_iKeptJumps = 0;
	if (m_uNodeCount == 0)
		return;

	Dsu_t dsu(m_uNodeCount);
	size_t portalCursor = 0;
	for (const auto& tile : m_vTiles)
	{
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			const uint32_t uNode = tile.m_uNodeBase + i;
			ForEachWalkPortal(uNode, [&](uint32_t uN, uint8_t, uint16_t, uint16_t)
			{
				if (uN != kNavV2NoNode && uN < m_uNodeCount)
					dsu.Unite(uNode, uN);
			}, &portalCursor);
		}
	}
	for (const auto& l : m_vLinks)
	{
		// Undirected for component IDs: drop-accessible roofs belong to the main arena.
		if (l.m_uFrom < m_uNodeCount && l.m_uTo < m_uNodeCount)
			dsu.Unite(l.m_uFrom, l.m_uTo);
	}

	std::unordered_map<uint32_t, uint32_t> mRootToComp;
	mRootToComp.reserve(m_uNodeCount);
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		const uint32_t r = dsu.Find(n);
		auto [it, bInserted] = mRootToComp.emplace(r, uint32_t(mRootToComp.size()));
		m_vNodeComp[n] = it->second;
	}
	m_uComponentCount = uint32_t(mRootToComp.size());
	std::vector<double> vArea(size_t(m_uComponentCount), 0.0);
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		const uint32_t uTile = m_vNodeTile[n];
		vArea[m_vNodeComp[n]] += double(TriAreaXY(m_vTiles[uTile].m_vTris[m_vNodeTri[n]]));
	}
	m_vCompArea.resize(size_t(m_uComponentCount));
	for (size_t c = 0; c < m_uComponentCount; ++c)
		m_vCompArea[c] = uint32_t(std::min(double(UINT32_MAX), vArea[c]));

	std::vector<int> vScore(size_t(m_uComponentCount), 0);
	std::vector<uint32_t> vSeedNodes;
	vSeedNodes.reserve(m_vSpawns.size() + m_vAnchors.size());
	int iTotalScore = 0;
	int iAnchorsSnapped = 0;
	auto fSnapNode = [&](const Vector& pos, uint32_t& uNode) -> bool
	{
		Vector vPoint = {};
		float flDist = 0.f;
		return QueryNearestSurface(pos.x, pos.y, pos.z - 96.f, pos.z + 48.f, 64.f, kNavV2NoNode, uNode, vPoint, flDist)
			&& uNode < m_vNodeComp.size();
	};
	for (const auto& anchor : m_vAnchors)
	{
		uint32_t uNode = kNavV2NoNode;
		if (!fSnapNode(anchor.m_vPos, uNode))
			continue;
		const uint32_t uComp = m_vNodeComp[uNode];
		if (uComp >= m_uComponentCount)
			continue;
		vScore[uComp] += anchor.m_iWeight;
		iTotalScore += anchor.m_iWeight;
		iAnchorsSnapped++;
	}
	// Walking seeds are team spawns, not item/flag/player anchors: an item
	// sitting on a jump-only crate must not paint that crate walkable.
	for (const auto& spawn : m_vSpawns)
	{
		uint32_t uNode = kNavV2NoNode;
		if (fSnapNode(spawn, uNode) && m_vNodeComp[uNode] < m_uComponentCount)
			vSeedNodes.push_back(uNode);
	}
	if (vSeedNodes.empty())
		for (const auto& anchor : m_vAnchors)
		{
			uint32_t uNode = kNavV2NoNode;
			if (fSnapNode(anchor.m_vPos, uNode) && m_vNodeComp[uNode] < m_uComponentCount)
				vSeedNodes.push_back(uNode);
		}

	// Directed forward reachability from gameplay anchors: walk edges are
	// undirected, Jump links are stored in both directions, Drop links are
	// one-way (high -> low). A decorative prop top / no-clip observation room
	// that can only drop down onto the arena (no way up from any anchor) is
	// therefore NOT kept.
	struct AdjEdge { uint32_t to; uint8_t tier; };
	std::vector<std::vector<AdjEdge>> vAdj;
	std::vector<std::vector<uint32_t>> vRevAdj;
	vAdj.resize(size_t(m_uNodeCount));
	vRevAdj.resize(size_t(m_uNodeCount));
	portalCursor = 0;
	for (const auto& tile : m_vTiles)
	{
		for (uint32_t i = 0; i < uint32_t(tile.m_vTris.size()); ++i)
		{
			const uint32_t uNode = tile.m_uNodeBase + i;
			ForEachWalkPortal(uNode, [&](uint32_t uN, uint8_t, uint16_t, uint16_t)
			{
				if (uN != kNavV2NoNode && uN < m_uNodeCount)
				{
					vAdj[uNode].push_back({ uN, 0 });
					vRevAdj[uN].push_back(uNode);
				}
			}, &portalCursor);
		}
	}
	for (const auto& l : m_vLinks)
	{
		if (l.m_uFrom < m_uNodeCount && l.m_uTo < m_uNodeCount)
		{
			const uint8_t tier = l.m_iType == kNavV2LinkJump ? 1 : l.m_iType == kNavV2LinkDuckJump ? 2 : 3;
			vAdj[l.m_uFrom].push_back({ l.m_uTo, tier }); // directed: Drop only high -> low
			vRevAdj[l.m_uTo].push_back(l.m_uFrom);
		}
	}
	m_vNodeKeep.assign(m_uNodeCount, 0);
	m_vCompKeep.assign(size_t(m_uComponentCount), 0);
	m_vNodeTier.assign(m_uNodeCount, 3);
	if (!vSeedNodes.empty())
	{
		std::vector<uint32_t> vStack;
		vStack.reserve(m_uNodeCount);
		for (uint32_t uSeed : vSeedNodes)
		{
			if (uSeed < m_uNodeCount && !m_vNodeKeep[uSeed])
			{
				m_vNodeKeep[uSeed] = 1;
				vStack.push_back(uSeed);
			}
		}
		while (!vStack.empty())
		{
			const uint32_t u = vStack.back();
			vStack.pop_back();
			for (const auto& e : vAdj[u])
			{
				if (!m_vNodeKeep[e.to])
				{
					m_vNodeKeep[e.to] = 1;
					vStack.push_back(e.to);
				}
			}
		}
		// A walk/jump-connected surface that can return to a team spawn or
		// gameplay objective is always kept (jump-up crate + drop back).
		// One-way drop descendants are kept only as a legacy fallback when the
		// map exposes no objective anchor; otherwise kill-floor/out-of-bounds
		// areas become reachable but cannot return to gameplay.
		std::vector<uint32_t> vReturnSeeds = vSeedNodes;
		std::vector<uint8_t> vCompObjective(size_t(m_uComponentCount), 0);
		for (const auto& anchor : m_vAnchors)
		{
			if (anchor.m_iWeight < 3)
				continue;
			uint32_t uNode = kNavV2NoNode;
			if (!fSnapNode(anchor.m_vPos, uNode) || uNode >= m_uNodeCount || !m_vNodeKeep[uNode])
				continue;
			bool bSpawn = false;
			for (const auto& spawn : m_vSpawns)
			{
				if (spawn.DistToSqr(anchor.m_vPos) <= 1.f)
				{
					bSpawn = true;
					break;
				}
			}
			if (!bSpawn && m_vNodeComp[uNode] < m_uComponentCount)
				vCompObjective[m_vNodeComp[uNode]] = 1;
			vReturnSeeds.push_back(uNode);
		}
		std::vector<uint8_t> vCanReturn(size_t(m_uNodeCount), 0);
		for (uint32_t uSeed : vReturnSeeds)
		{
			if (uSeed < m_uNodeCount && !vCanReturn[uSeed])
			{
				vCanReturn[uSeed] = 1;
				vStack.push_back(uSeed);
			}
		}
		while (!vStack.empty())
		{
			const uint32_t u = vStack.back();
			vStack.pop_back();
			for (uint32_t uPrev : vRevAdj[u])
			{
				if (!vCanReturn[uPrev])
				{
					vCanReturn[uPrev] = 1;
					vStack.push_back(uPrev);
				}
			}
		}
		std::vector<uint8_t> vNoDrop(size_t(m_uNodeCount), 0);
		for (uint32_t uSeed : vSeedNodes)
		{
			if (uSeed < m_uNodeCount && !vNoDrop[uSeed])
			{
				vNoDrop[uSeed] = 1;
				vStack.push_back(uSeed);
			}
		}
		while (!vStack.empty())
		{
			const uint32_t u = vStack.back();
			vStack.pop_back();
			for (const auto& e : vAdj[u])
			{
				if (e.tier == 3 || !m_vNodeKeep[e.to] || vNoDrop[e.to])
					continue;
				vNoDrop[e.to] = 1;
				vStack.push_back(e.to);
			}
		}
		std::vector<uint8_t> vDropReach(size_t(m_uNodeCount), 0);
		for (uint32_t u = 0; u < m_uNodeCount; ++u)
		{
			if (!vNoDrop[u] || vCompObjective[m_vNodeComp[u]])
				continue;
			for (const auto& e : vAdj[u])
			{
				if (e.tier == 3 && m_vNodeKeep[e.to] && !vDropReach[e.to])
				{
					vDropReach[e.to] = 1;
					vStack.push_back(e.to);
				}
			}
		}
		while (!vStack.empty())
		{
			const uint32_t u = vStack.back();
			vStack.pop_back();
			for (const auto& e : vAdj[u])
			{
				if (m_vNodeKeep[e.to] && !vDropReach[e.to])
				{
					vDropReach[e.to] = 1;
					vStack.push_back(e.to);
				}
			}
		}
		for (uint32_t n = 0; n < m_uNodeCount; ++n)
			if (m_vNodeKeep[n] && !vCanReturn[n] && !vDropReach[n])
				m_vNodeKeep[n] = 0;
		// Traversal tier = minimum over routes of their most demanding action:
		// 0 walk, 1 jump, 2 duck-jump, 3 drop-only. Drives overlay colouring.
		std::vector<uint8_t> vTier(size_t(m_uNodeCount), 4);
		using TierEntry_t = std::pair<uint8_t, uint32_t>;
		std::priority_queue<TierEntry_t, std::vector<TierEntry_t>, std::greater<TierEntry_t>> vQueue;
		for (uint32_t uSeed : vSeedNodes)
		{
			if (m_vNodeKeep[uSeed] && vTier[uSeed] > 0)
			{
				vTier[uSeed] = 0;
				vQueue.push({ 0, uSeed });
			}
		}
		while (!vQueue.empty())
		{
			const auto [t, u] = vQueue.top();
			vQueue.pop();
			if (t != vTier[u])
				continue;
			for (const auto& e : vAdj[u])
			{
				if (!m_vNodeKeep[e.to])
					continue;
				const uint8_t nt = std::max(t, e.tier);
				if (nt < vTier[e.to])
				{
					vTier[e.to] = nt;
					vQueue.push({ nt, e.to });
				}
			}
		}
		for (uint32_t n = 0; n < m_uNodeCount; ++n)
			if (m_vNodeKeep[n])
				m_vNodeTier[n] = vTier[n] < 4 ? vTier[n] : 3;
	}
	else
	{
		uint32_t uBest = 0;
		double flBestArea = -1.0;
		for (uint32_t c = 0; c < m_uComponentCount; ++c)
		{
			if (vArea[c] > flBestArea)
			{
				flBestArea = vArea[c];
				uBest = c;
			}
		}
		for (uint32_t n = 0; n < m_uNodeCount; ++n)
			if (m_vNodeComp[n] == uBest)
			{
				m_vNodeKeep[n] = 1;
				m_vNodeTier[n] = 0;
			}
	}
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		if (!m_vNodeKeep[n])
			continue;
		m_vCompKeep[m_vNodeComp[n]] = 1;
		m_uKeptNodes++;
		m_iKeptTris++;
	}
	for (const auto& l : m_vLinks)
	{
		if (l.m_uFrom >= m_uNodeCount || l.m_uTo >= m_uNodeCount)
			continue;
		if (!m_vNodeKeep[l.m_uFrom] || !m_vNodeKeep[l.m_uTo])
			continue;
		if (l.m_iType == kNavV2LinkDrop)
			m_iKeptDrops++;
		else if (l.m_iType == kNavV2LinkJump || l.m_iType == kNavV2LinkDuckJump)
			m_iKeptJumps++;
	}
	std::vector<uint32_t> vCompNodes(size_t(m_uComponentCount), 0);
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
		vCompNodes[m_vNodeComp[n]]++;
	for (uint32_t c = 0; c < m_uComponentCount; ++c)
		if (m_vCompKeep[c])
			m_uKeptComponents++;
	int iTierCount[4] = {};
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
		if (m_vNodeKeep[n] && n < m_vNodeTier.size())
			iTierCount[std::min<uint8_t>(m_vNodeTier[n], 3)]++;
	try
	{
		std::ofstream f = OpenNavDiagFile("navv2_comps.txt", false);
		if (f)
		{
			f << std::format("anchors={} snapped={} totalScore={} spawns={} tiers={}/{}/{}/{}\n",
				m_vAnchors.size(), iAnchorsSnapped, iTotalScore, m_vSpawns.size(),
				iTierCount[0], iTierCount[1], iTierCount[2], iTierCount[3]);
			for (uint32_t c = 0; c < m_uComponentCount; ++c)
				f << std::format("comp={} keep={} score={} nodes={} area={:.0f}\n", c, int(m_vCompKeep[c]), vScore[c], vCompNodes[c], vArea[c]);
		}
	}
	catch (...) {}
}

#include "NavV2Routing.inl"

// A low prop sitting on continuous walkable ground doesn't change connectivity.
// Classify it once per pose, before clipping the floor or generating a top.
bool CNavEngineV2::IsLowFloorProp(const Vector& mins, const Vector& maxs, CBaseEntity* ent, float& topZ) const
{
	const Vector size = maxs - mins;
	constexpr float half = TFGame::HULL_HALF_WIDTH;
	if (!I::EngineTrace || size.z > m_flStepHeight || size.x > kTileWorld || size.y > kTileWorld)
		return false;

	const Vector hullMin(-half, -half, 0.f), hullMax(half, half, TFGame::HULL_HEIGHT);
	// Model bounds can extend above the collision surface. Measure once per pose.
	const Vector center = (mins + maxs) * 0.5f;
	Ray_t probe;
	probe.Init({ center.x, center.y, maxs.z + 1.f }, { center.x, center.y, mins.z - 1.f }, hullMin, hullMax);
	trace_t surface{};
	I::EngineTrace->ClipRayToEntity(probe, MASK_PLAYERSOLID, ent, &surface);
	if (surface.startsolid || surface.allsolid || surface.fraction >= 1.f || surface.plane.normal.z < TFGame::MIN_FLOOR_NORMAL_Z
		|| !std::isfinite(surface.endpos.z))
		return false;
	topZ = surface.endpos.z;
	CTraceFilterWorldAndPropsOnly filter;
	uint32_t component = kNavV2NoNode;
	// Probe the center and inner ring only: bounding boxes of round or beveled
	// props (e.g. control-point plates) extend past their real footprint, so
	// sampling bbox corners would reject valid walkable tops.
	constexpr int kProbeGrid = 3;
	const float stepX = size.x * 0.25f, stepY = size.y * 0.25f;
	const Vector centerXY = (mins + maxs) * 0.5f;
	for (int y = 0; y < kProbeGrid; ++y)
	{
		for (int x = 0; x < kProbeGrid; ++x)
		{
			const Vector p(centerXY.x + float(x - 1) * stepX, centerXY.y + float(y - 1) * stepY, topZ);
			uint32_t node = kNavV2NoNode;
			Vector floor{};
			float distance = 0.f;
			if (!QueryNearestSurface(p.x, p.y, p.z - m_flStepHeight, p.z + kCellHeight * 2.f,
				1.f, kNavV2NoNode, node, floor, distance) || !m_vNodeKeep[node]
				|| (component != kNavV2NoNode && component != m_vNodeComp[node]))
				return false;
			component = m_vNodeComp[node];
			// Check real support beneath each probe despite voxel rounding.
			Ray_t ray;
			ray.Init(p + Vector(0, 0, 0.25f), p - Vector(0, 0, m_flStepHeight + 0.25f),
				Vector(-1.f, -1.f, 0.f), Vector(1.f, 1.f, TFGame::HULL_HEIGHT));
			trace_t hit{};
			I::EngineTrace->TraceRay(ray, MASK_PLAYERSOLID, &filter, &hit);
			if (hit.startsolid || hit.allsolid || hit.fraction >= 1.f || hit.plane.normal.z < TFGame::MIN_FLOOR_NORMAL_Z
				|| p.z - hit.endpos.z > m_flStepHeight)
				return false;
		}
	}
	return true;
}

// Dynamic cut graphs can also add temporary walkable tops for solid objects.
#include "NavV2Cuts.inl"

bool CNavEngineV2::RefreshDynamicCutEntity(int iIndex, int team, bool& bFloorsChanged)
{
	bool bChanged = false;
	auto fRemove = [&]()
	{
		const auto it = m_trackedCutEnts.find(iIndex);
		if (it == m_trackedCutEnts.end())
			return;
		if (it->second.m_bWalkableFloor)
			bFloorsChanged = true;
		m_trackedCutEnts.erase(it);
		bChanged = true;
	};
	if (iIndex <= 0 || iIndex >= 4096 || !I::ClientEntityList)
	{
		fRemove();
		return bChanged;
	}
	auto* ent = reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(iIndex));
	if (!ent || m_mScriptEntToObstacle.contains(iIndex))
	{
		fRemove();
		return bChanged;
	}
	const auto id = ent->GetClassID();
	auto fDoorProp = [](CBaseEntity* pEnt) -> bool
	{
		if (!pEnt || !I::ModelInfoClient || !pEnt->GetModel())
			return false;
		const char* s = I::ModelInfoClient->GetModelName(pEnt->GetModel());
		for (; s && *s; ++s)
			if ((s[0] == 'd' || s[0] == 'D') && (s[1] == 'o' || s[1] == 'O')
				&& (s[2] == 'o' || s[2] == 'O') && (s[3] == 'r' || s[3] == 'R'))
				return true;
		return false;
	};
	auto fParentedDoorVisual = [](CBaseEntity* pEnt) -> bool
	{
		if (!pEnt || !I::ModelInfoClient || !pEnt->GetModel() || g_vParentedDoorVisuals.empty())
			return false;
		const char* szModel = I::ModelInfoClient->GetModelName(pEnt->GetModel());
		if (!szModel || !*szModel)
			return false;
		const Vector vOrigin = pEnt->GetAbsOrigin();
		for (const auto& vis : g_vParentedDoorVisuals)
			if (vis.m_sModel == szModel && vOrigin.DistToSqr(vis.m_vOrigin) <= 512.f * 512.f)
				return true;
		return false;
	};
	if (id == ETFClassID::CDynamicProp && I::ModelInfoClient && ent->GetModel())
	{
		const char* szBakedModel = I::ModelInfoClient->GetModelName(ent->GetModel());
		const Vector vBakedOrigin = ent->GetAbsOrigin();
		for (const auto& bp : g_vStaticDynamicProps)
			if (bp.m_sModel == szBakedModel && bp.m_vOrigin.DistToSqr(vBakedOrigin) <= 16.f)
			{
				fRemove();
				return bChanged;
			}
	}
	if (ent->IsDormant())
	{
		const auto it = m_trackedCutEnts.find(iIndex);
		if (it != m_trackedCutEnts.end() && it->second.m_iClass == int(id) && it->second.m_iTeam == team
			&& it->second.m_uHandle == uint32_t(ent->GetRefEHandle().ToInt()))
			return false;
		fRemove();
		return bChanged;
	}
	bool bSolidProp = false;
	bool bAllowTop = false;
	if (id == ETFClassID::CObjectSentrygun || id == ETFClassID::CObjectDispenser || id == ETFClassID::CObjectTeleporter)
	{
		auto* obj = ent->As<CBaseObject>();
		if (!obj || obj->m_bCarried() || obj->m_bPlacing())
		{
			fRemove();
			return bChanged;
		}
		if (team >= 2 && obj->m_iTeamNum() == team)
		{
			const int iBuilder = obj->m_hBuilder().GetEntryIndex();
			CTFPlayer* local = H::Entities.GetLocal();
			if (iBuilder != (local ? local->entindex() : -1))
			{
				fRemove();
				return bChanged;
			}
		}
		bAllowTop = true;
	}
	else if (id == ETFClassID::CFuncRespawnRoomVisualizer)
	{
		if (ent->m_iTeamNum() < 2 || ent->m_iTeamNum() == team)
		{
			fRemove();
			return bChanged;
		}
	}
	else if (id == ETFClassID::CBaseDoor || id == ETFClassID::CBasePropDoor || IsMoveLinearEntity(ent))
	{
		if (const auto it = m_mScriptEntToObstacle.find(iIndex); it != m_mScriptEntToObstacle.end()
			&& m_vScriptObstacles[size_t(it->second)].m_bDoor)
		{
			fRemove();
			return bChanged;
		}
		if (std::find(m_closedDoors.begin(), m_closedDoors.end(), iIndex) == m_closedDoors.end())
		{
			fRemove();
			return bChanged;
		}
	}
	else if (id == ETFClassID::CPhysicsProp || id == ETFClassID::CPhysicsPropMultiplayer
		|| id == ETFClassID::CPhysBox || id == ETFClassID::CPhysBoxMultiplayer
		|| id == ETFClassID::CDynamicProp || id == ETFClassID::CBreakableProp)
	{
		bSolidProp = true;
		bAllowTop = true;
	}
	else
	{
		fRemove();
		return bChanged;
	}
	if (bSolidProp)
	{
		if (fDoorProp(ent) || fParentedDoorVisual(ent))
		{
			fRemove();
			return bChanged;
		}
		const int iGroup = ent->m_CollisionGroup();
		if (iGroup == COLLISION_GROUP_DEBRIS || iGroup == COLLISION_GROUP_DEBRIS_TRIGGER
			|| iGroup == COLLISION_GROUP_INTERACTIVE_DEBRIS || iGroup == COLLISION_GROUP_PASSABLE_DOOR
			|| iGroup == COLLISION_GROUP_DISSOLVING || iGroup == COLLISION_GROUP_WEAPON
			|| iGroup == COLLISION_GROUP_PROJECTILE || iGroup == COLLISION_GROUP_IN_VEHICLE
			|| iGroup == COLLISION_GROUP_VEHICLE_CLIP || iGroup == COLLISION_GROUP_PUSHAWAY)
		{
			fRemove();
			return bChanged;
		}
	}
	ICollideable* pCol = ent->GetCollideable();
	if (!pCol || !pCol->IsSolid() || (pCol->GetSolidFlags() & FSOLID_TRIGGER))
	{
		fRemove();
		return bChanged;
	}
	matrix3x4 mat{};
	Vector lmins = {}, lmaxs = {};
	bool bHaveBounds = false;
	if (pCol)
	{
		const Vector a = pCol->OBBMins(), b = pCol->OBBMaxs();
		if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z)
			&& std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z)
			&& b.x > a.x + 0.05f && b.y > a.y + 0.05f && b.z > a.z + 0.05f)
		{
			lmins = a; lmaxs = b;
			std::memcpy(mat, &pCol->CollisionToWorldTransform(), sizeof(mat));
			bHaveBounds = true;
		}
	}
	if (!bHaveBounds)
	{
		lmins = ent->m_vecMins(); lmaxs = ent->m_vecMaxs();
		if (!(lmaxs.x > lmins.x + 0.05f && lmaxs.y > lmins.y + 0.05f && lmaxs.z > lmins.z + 0.05f))
		{
			fRemove();
			return bChanged;
		}
		const Vector origin = ent->GetAbsOrigin();
		Math::AngleMatrix(ent->GetAbsAngles(), mat, true);
		mat[0][3] = origin.x; mat[1][3] = origin.y; mat[2][3] = origin.z;
	}
	if (bSolidProp && (lmaxs.x - lmins.x < 2.f || lmaxs.y - lmins.y < 2.f || lmaxs.z - lmins.z < 2.f))
	{
		fRemove();
		return bChanged;
	}
	if (bSolidProp && ent->GetMoveParent())
	{
		CBaseEntity* pRootParent = ent->GetRootMoveParent();
		CBaseEntity* pParent = ent->GetMoveParent();
		if ((pRootParent && pRootParent->GetClassID() == ETFClassID::CFuncTrackTrain)
			|| (pParent && pParent->GetClassID() == ETFClassID::CFuncTrackTrain)
			|| (pParent && (pParent->GetClassID() == ETFClassID::CBaseDoor
				|| pParent->GetClassID() == ETFClassID::CBasePropDoor))
			|| (pRootParent && (pRootParent->GetClassID() == ETFClassID::CBaseDoor
				|| pRootParent->GetClassID() == ETFClassID::CBasePropDoor)))
		{
			fRemove();
			return bChanged;
		}
		const Vector size = lmaxs - lmins;
		if (!(mat[2][2] > 0.94f && size.x >= 64.f && size.y >= 64.f))
		{
			fRemove();
			return bChanged;
		}
	}
	const uint32_t uHandle = uint32_t(ent->GetRefEHandle().ToInt());
	auto fTransform = [&](const Vector& local)
	{
		return Vector{
			mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
			mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
			mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
		};
	};
	Vector wmin = { FLT_MAX, FLT_MAX, FLT_MAX }, wmax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
	bool bFinite = true;
	for (int c = 0; c < 8; ++c)
	{
		const Vector local = { (c & 1) ? lmaxs.x : lmins.x, (c & 2) ? lmaxs.y : lmins.y, (c & 4) ? lmaxs.z : lmins.z };
		const Vector p = fTransform(local);
		if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
		{
			bFinite = false;
			break;
		}
		wmin.x = std::min(wmin.x, p.x); wmin.y = std::min(wmin.y, p.y); wmin.z = std::min(wmin.z, p.z);
		wmax.x = std::max(wmax.x, p.x); wmax.y = std::max(wmax.y, p.y); wmax.z = std::max(wmax.z, p.z);
	}
	if (!bFinite)
	{
		fRemove();
		return bChanged;
	}
	const auto itOld = m_trackedCutEnts.find(iIndex);
	TrackedCutEnt_t next = itOld != m_trackedCutEnts.end() ? itOld->second : TrackedCutEnt_t{};
	const bool bHadEntry = itOld != m_trackedCutEnts.end();
	const bool bOldFloor = bHadEntry && itOld->second.m_bWalkableFloor;
	next.m_uHandle = uHandle;
	next.m_iClass = int(id);
	next.m_iTeam = team;
	next.m_vMins = lmins;
	next.m_vMaxs = lmaxs;
	std::memcpy(next.m_tTransform, mat, sizeof(mat));
	next.m_tCut = { wmin - Vector(24, 24, 62), wmax + Vector(24, 24, 0) };
	next.m_tTop.m_iArea = 0;
	next.m_bWalkableFloor = false;
	float topZ = 0.f;
	if (bSolidProp && mat[2][2] > 0.999f && IsLowFloorProp(wmin, wmax, ent, topZ))
	{
		next.m_bWalkableFloor = true;
		next.m_tCut.maxs.z = topZ;
	}
	else if (bAllowTop && mat[2][2] > 0.94f)
	{
		const float flWidth = lmaxs.x - lmins.x;
		const float flDepth = lmaxs.y - lmins.y;
		if (flWidth >= 10.f && flDepth >= 10.f)
		{
			const float flInset = std::min(6.f, 0.15f * std::min(flWidth, flDepth));
			const float x0 = lmins.x + flInset, x1 = lmaxs.x - flInset;
			const float y0 = lmins.y + flInset, y1 = lmaxs.y - flInset;
			if (x1 - x0 >= 4.f && y1 - y0 >= 4.f)
			{
				const Vector localCorners[4] = {
					{ x0, y0, lmaxs.z }, { x1, y0, lmaxs.z },
					{ x1, y1, lmaxs.z }, { x0, y1, lmaxs.z }
				};
				Vector corners[4];
				bool bTopFinite = true;
				for (int c = 0; c < 4; ++c)
				{
					corners[c] = fTransform(localCorners[c]);
					if (!std::isfinite(corners[c].x) || !std::isfinite(corners[c].y) || !std::isfinite(corners[c].z))
						bTopFinite = false;
				}
				if (bTopFinite)
				{
					const float flTopZ = (corners[0].z + corners[1].z + corners[2].z + corners[3].z) * 0.25f;
					Vector vCenter = (corners[0] + corners[1] + corners[2] + corners[3]) * 0.25f;
					const Vector vProbeA = { vCenter.x, vCenter.y, flTopZ + 1.f };
					const Vector vProbeB = { vCenter.x, vCenter.y, flTopZ + 2.f };
					uint8_t uArea = 0;
					if (NavV2TraceClear(vProbeA, vProbeB, TFGame::HULL_HEIGHT))
						uArea = kNavV2AreaStand;
					else if (NavV2TraceClear(vProbeA, vProbeB, TFGame::HULL_DUCK_HEIGHT))
						uArea = kNavV2AreaCrouch;
					if (uArea)
					{
						double flArea = 0.0;
						for (int c = 0; c < 4; ++c)
							flArea += double(corners[c].x) * corners[(c + 1) % 4].y - double(corners[(c + 1) % 4].x) * corners[c].y;
						if (flArea < 0.0)
							std::reverse(std::begin(corners), std::end(corners));
						DynamicTop_t tTop;
						for (int c = 0; c < 4; ++c)
							tTop.m_vCorners[c] = corners[c];
						tTop.m_iArea = uArea;
						next.m_tTop = tTop;
					}
				}
			}
		}
	}
	auto fSameEnt = [](const TrackedCutEnt_t& a, const TrackedCutEnt_t& b)
	{
		if (a.m_iClass != b.m_iClass || a.m_iTeam != b.m_iTeam || a.m_uHandle != b.m_uHandle
			|| a.m_bWalkableFloor != b.m_bWalkableFloor)
			return false;
		if (a.m_vMins.x != b.m_vMins.x || a.m_vMins.y != b.m_vMins.y || a.m_vMins.z != b.m_vMins.z
			|| a.m_vMaxs.x != b.m_vMaxs.x || a.m_vMaxs.y != b.m_vMaxs.y || a.m_vMaxs.z != b.m_vMaxs.z)
			return false;
		if (std::memcmp(a.m_tTransform, b.m_tTransform, sizeof(a.m_tTransform)) != 0)
			return false;
		if (a.m_tCut.mins.x != b.m_tCut.mins.x || a.m_tCut.mins.y != b.m_tCut.mins.y || a.m_tCut.mins.z != b.m_tCut.mins.z
			|| a.m_tCut.maxs.x != b.m_tCut.maxs.x || a.m_tCut.maxs.y != b.m_tCut.maxs.y || a.m_tCut.maxs.z != b.m_tCut.maxs.z)
			return false;
		if (a.m_tTop.m_iArea != b.m_tTop.m_iArea)
			return false;
		for (int c = 0; c < 4; ++c)
			if (a.m_tTop.m_vCorners[c].x != b.m_tTop.m_vCorners[c].x
				|| a.m_tTop.m_vCorners[c].y != b.m_tTop.m_vCorners[c].y
				|| a.m_tTop.m_vCorners[c].z != b.m_tTop.m_vCorners[c].z)
				return false;
		return true;
	};
	if (bHadEntry && fSameEnt(itOld->second, next))
		return false;
	m_trackedCutEnts[iIndex] = next;
	if (bOldFloor || next.m_bWalkableFloor)
		bFloorsChanged = true;
	bChanged = true;
	return bChanged;
}

bool CNavEngineV2::RefreshDynamicMeshTopEntity(int iIndex, bool& bMeshTopsChanged)
{
	bool bChanged = false;
	auto fDeactivate = [&]()
	{
		g_mDynamicMeshTops.erase(iIndex);
		if (iIndex > 0 && iIndex < 4096 && m_aMeshTopActive[size_t(iIndex)])
		{
			m_aMeshTopActive[size_t(iIndex)] = 0;
			bMeshTopsChanged = true;
			bChanged = true;
		}
	};
	if (iIndex <= 0 || iIndex >= 4096 || !I::ClientEntityList)
	{
		fDeactivate();
		return bChanged;
	}
	auto* ent = reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(iIndex));
	if (!ent)
	{
		fDeactivate();
		return bChanged;
	}
	const auto id = ent->GetClassID();
	auto fDoorProp = [](CBaseEntity* pEnt) -> bool
	{
		if (!pEnt || !I::ModelInfoClient || !pEnt->GetModel())
			return false;
		const char* s = I::ModelInfoClient->GetModelName(pEnt->GetModel());
		for (; s && *s; ++s)
			if ((s[0] == 'd' || s[0] == 'D') && (s[1] == 'o' || s[1] == 'O')
				&& (s[2] == 'o' || s[2] == 'O') && (s[3] == 'r' || s[3] == 'R'))
				return true;
		return false;
	};
	auto fParentedDoorVisual = [](CBaseEntity* pEnt) -> bool
	{
		if (!pEnt || !I::ModelInfoClient || !pEnt->GetModel() || g_vParentedDoorVisuals.empty())
			return false;
		const char* szModel = I::ModelInfoClient->GetModelName(pEnt->GetModel());
		if (!szModel || !*szModel)
			return false;
		const Vector vOrigin = pEnt->GetAbsOrigin();
		for (const auto& vis : g_vParentedDoorVisuals)
			if (vis.m_sModel == szModel && vOrigin.DistToSqr(vis.m_vOrigin) <= 512.f * 512.f)
				return true;
		return false;
	};
	const bool bDoorLike = id == ETFClassID::CBaseDoor || id == ETFClassID::CBasePropDoor || IsMoveLinearEntity(ent);
	if (bDoorLike)
		if (const auto it = m_mScriptEntToObstacle.find(iIndex); it != m_mScriptEntToObstacle.end()
			&& m_vScriptObstacles[size_t(it->second)].m_bSeparator)
		{
			fDeactivate();
			return bChanged;
		}
	const bool bDoorProp = id == ETFClassID::CDynamicProp && !ent->IsDormant() && (fDoorProp(ent) || fParentedDoorVisual(ent));
	if (!bDoorLike && !bDoorProp)
	{
		fDeactivate();
		return bChanged;
	}
	if (ent->IsDormant())
	{
		const auto it = g_mDynamicMeshTops.find(iIndex);
		if (it != g_mDynamicMeshTops.end())
		{
			if (!m_aMeshTopActive[size_t(iIndex)])
			{
				m_aMeshTopActive[size_t(iIndex)] = 1;
				bMeshTopsChanged = true;
				bChanged = true;
			}
			return bChanged;
		}
		fDeactivate();
		return bChanged;
	}
	ICollideable* pCol = ent->GetCollideable();
	if (!pCol || !pCol->IsSolid() || (pCol->GetSolidFlags() & FSOLID_TRIGGER))
	{
		fDeactivate();
		return bChanged;
	}
	const Vector a = pCol->OBBMins(), b = pCol->OBBMaxs();
	if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z)
		|| !std::isfinite(b.x) || !std::isfinite(b.y) || !std::isfinite(b.z)
		|| b.x <= a.x + 0.05f || b.y <= a.y + 0.05f || b.z <= a.z + 0.05f)
	{
		fDeactivate();
		return bChanged;
	}
	const matrix3x4& mat = pCol->CollisionToWorldTransform();
	const uint32_t uHandle = uint32_t(ent->GetRefEHandle().ToInt());
	const model_t* pModel = pCol->GetCollisionModel();
	if (!pModel)
		pModel = ent->GetModel();
	auto& cache = g_mDynamicMeshTops[iIndex];
	const bool bSamePose = cache.m_uHandle == uHandle && cache.m_pModel == pModel
		&& std::memcmp(cache.m_tTransform, mat, sizeof(matrix3x4)) == 0;
	if (!bSamePose)
	{
		cache.m_uHandle = uHandle;
		cache.m_pModel = pModel;
		std::memcpy(cache.m_tTransform, mat, sizeof(matrix3x4));
		cache.m_vTops.clear();
		if (!NavV2AppendMeshTops(mat, pModel, cache.m_vTops) && bDoorLike)
			NavV2AppendBoxTop(mat, a, b, cache.m_vTops);
		bMeshTopsChanged = true;
		bChanged = true;
	}
	if (!m_aMeshTopActive[size_t(iIndex)])
	{
		m_aMeshTopActive[size_t(iIndex)] = 1;
		bMeshTopsChanged = true;
		bChanged = true;
	}
	return bChanged;
}

void CNavEngineV2::FinalizeTiles(bool bGenerateLinks)
{
	const auto t0 = std::chrono::steady_clock::now();
	AssignNodeIds();
	BuildNodeLookup();
	BuildIntraTileAdjacency();
	std::vector<NavV2Link_t> seamJumps;
	BuildSeamAdjacency(bGenerateLinks ? &seamJumps : nullptr);
	BuildSpatialGrid();
	if (bGenerateLinks)
		GenerateOffMeshLinks(seamJumps);
	PruneComponents();
	BuildRoutingGraph();
	++m_revision;
	m_ePhase = EPhase::Ready;
	m_flFinalizeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
