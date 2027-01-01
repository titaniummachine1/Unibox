namespace
{
	// Solid prop_dynamic visuals parented to map doors (e.g. shoji paper wall
	// panels) move with the door and are not independent obstacles. The live
	// client entity does not expose a usable move-parent in every case, so
	// remember their map-lump model/closed-origin descriptors and skip them in
	// the prop scan; the real door's script obstacle owns passability.
	struct NavV2ParentedDoorVisual_t
	{
		std::string m_sModel;
		Vector m_vOrigin{};
	};
	std::vector<NavV2ParentedDoorVisual_t> g_vParentedDoorVisuals;

	struct NavV2StaticDynamicProp_t
	{
		std::string m_sModel;
		Vector m_vOrigin{};
	};
	std::vector<NavV2StaticDynamicProp_t> g_vStaticDynamicProps;

	constexpr int kAttachedPadTileTx = 1000000;

	class CNavV2StaticTraceFilter : public ITraceFilter
	{
	public:
		bool ShouldHitEntity(IHandleEntity* pHandleEntity, int nContentsMask) override
		{
			if (!pHandleEntity)
				return false;
			auto pEntity = reinterpret_cast<CBaseEntity*>(pHandleEntity);
			if (!pEntity)
				return false;
			// World brushes only (entindex 0). Static props bypass ShouldHitEntity
			// under TRACE_EVERYTHING and still collide; all brush entities are dynamic.
			return pEntity->entindex() == 0;
		}
		TraceType_t GetTraceType() const override { return TRACE_EVERYTHING; }
	};

	class CNavV2AttachedTraceFilter : public ITraceFilter
	{
	public:
		CBaseEntity* m_pSelfTrain = nullptr;
		CBaseEntity* m_pSelfTrain2 = nullptr;
		bool ShouldHitEntity(IHandleEntity* pHandleEntity, int nContentsMask) override
		{
			if (!pHandleEntity)
				return false;
			auto* pEntity = reinterpret_cast<CBaseEntity*>(pHandleEntity);
			if (!pEntity)
				return false;
			if (pEntity->entindex() == 0)
				return (nContentsMask & CONTENTS_SOLID) != 0;
			if (pEntity == m_pSelfTrain || pEntity == m_pSelfTrain2)
				return false;
			if ((m_pSelfTrain && pEntity->GetRootMoveParent() == m_pSelfTrain)
				|| (m_pSelfTrain2 && pEntity->GetRootMoveParent() == m_pSelfTrain2))
				return false;
			switch (pEntity->GetClassID())
			{
			case ETFClassID::CBaseDoor:
			case ETFClassID::CBasePropDoor:
			case ETFClassID::CFuncTrackTrain:
			case ETFClassID::CObjectCartDispenser:
			case ETFClassID::CDynamicProp:
			case ETFClassID::CPhysicsProp:
			case ETFClassID::CPhysicsPropMultiplayer:
			case ETFClassID::CFuncConveyor:
			case ETFClassID::CPhysBox:
			case ETFClassID::CPhysBoxMultiplayer:
			case ETFClassID::CBreakableProp:
			case ETFClassID::CFuncRotating:
				return (nContentsMask & CONTENTS_MOVEABLE) != 0;
			case ETFClassID::CFuncRespawnRoomVisualizer:
				return (nContentsMask & CONTENTS_PLAYERCLIP) != 0;
			default:
				return false;
			}
		}
		TraceType_t GetTraceType() const override { return TRACE_EVERYTHING; }
	};

	class CNavV2WorldOnlyTraceFilter : public ITraceFilter
	{
	public:
		bool ShouldHitEntity(IHandleEntity* pHandleEntity, int nContentsMask) override
		{
			if (!pHandleEntity)
				return false;
			auto pEntity = reinterpret_cast<CBaseEntity*>(pHandleEntity);
			return pEntity && pEntity->entindex() == 0;
		}
		// World-only traces return straight after the lock-free CM_BoxTrace world
		// test, making them safe to call from the Recast worker threads.
		TraceType_t GetTraceType() const override { return TRACE_WORLD_ONLY; }
	};

	// Generic script-obstacle door probe: uses the closed doorway pose parsed
	// from the map entity lump and probes live collision with bidirectional
	// player-hull sweeps through the doorway.
	bool ComputeScriptDoorProbe(CBaseEntity* pDoor, const Vector& vClosedOrigin, const Vector& vClosedAngles,
		Vector& vCenter, Vector& vNormal, float& flHalfThick, float& flFloorZ)
	{
		if (!pDoor)
			return false;
		Vector vMins{}, vMaxs{};
		bool bHaveBounds = false;
		if (ICollideable* pCol = pDoor->GetCollideable())
		{
			const Vector a = pCol->OBBMins(), b = pCol->OBBMaxs();
			if (std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z)
				&& std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z)
				&& b.x > a.x + 0.05f && b.y > a.y + 0.05f && b.z > a.z + 0.05f)
			{
				vMins = a; vMaxs = b; bHaveBounds = true;
			}
		}
		if (!bHaveBounds)
		{
			vMins = pDoor->m_vecMins(); vMaxs = pDoor->m_vecMaxs();
			if (!(vMaxs.x > vMins.x + 0.05f && vMaxs.y > vMins.y + 0.05f && vMaxs.z > vMins.z + 0.05f))
				return false;
		}
		matrix3x4 tMat{};
		Math::AngleMatrix(vClosedAngles, tMat, true);
		tMat[0][3] = vClosedOrigin.x;
		tMat[1][3] = vClosedOrigin.y;
		tMat[2][3] = vClosedOrigin.z;
		const float flDx = vMaxs.x - vMins.x, flDy = vMaxs.y - vMins.y;
		const int iAxis = flDx <= flDy ? 0 : 1;
		vNormal = { tMat[0][iAxis], tMat[1][iAxis], 0.f };
		const float flLen = std::sqrt(vNormal.x * vNormal.x + vNormal.y * vNormal.y);
		if (flLen < 0.5f)
			return false;
		vNormal.x /= flLen; vNormal.y /= flLen;
		const Vector vLCenter{ (vMins.x + vMaxs.x) * 0.5f, (vMins.y + vMaxs.y) * 0.5f, (vMins.z + vMaxs.z) * 0.5f };
		vCenter = {
			tMat[0][0] * vLCenter.x + tMat[0][1] * vLCenter.y + tMat[0][2] * vLCenter.z + tMat[0][3],
			tMat[1][0] * vLCenter.x + tMat[1][1] * vLCenter.y + tMat[1][2] * vLCenter.z + tMat[1][3],
			tMat[2][0] * vLCenter.x + tMat[2][1] * vLCenter.y + tMat[2][2] * vLCenter.z + tMat[2][3]
		};
		float flMinZ = FLT_MAX;
		for (int c = 0; c < 8; ++c)
		{
			const Vector local = {
				(c & 1) ? vMaxs.x : vMins.x,
				(c & 2) ? vMaxs.y : vMins.y,
				(c & 4) ? vMaxs.z : vMins.z
			};
			const float z = tMat[2][0] * local.x + tMat[2][1] * local.y + tMat[2][2] * local.z + tMat[2][3];
			if (!std::isfinite(z)) return false;
			flMinZ = std::min(flMinZ, z);
		}
		if (!std::isfinite(vCenter.x) || !std::isfinite(vCenter.y) || !std::isfinite(vCenter.z))
			return false;
		vCenter.z = flMinZ;
		flHalfThick = 0.5f * (iAxis == 0 ? flDx : flDy);
		flFloorZ = flMinZ;
		return true;
	}

	bool ScriptDoorPassableByHull(CTFPlayer* pLocal, CBaseEntity* pDoor, const Vector& vClosedOrigin, const Vector& vClosedAngles)
	{
		if (!I::EngineTrace)
			return false;
		Vector vCenter{}, vNormal{};
		float flHalfThick = 0.f, flFloorZ = 0.f;
		if (!ComputeScriptDoorProbe(pDoor, vClosedOrigin, vClosedAngles, vCenter, vNormal, flHalfThick, flFloorZ))
			return false;
		Vector vBase = vCenter;
		vBase.z += 1.f;
		const float flReach = flHalfThick + 64.f;
		const Vector vA = vBase - vNormal * flReach;
		const Vector vB = vBase + vNormal * flReach;
		static const Vector vMins = { -24.f, -24.f, 16.f };
		static const Vector vMaxs = { 24.f, 24.f, 82.f };
		auto fSweep = [&](const Vector& vStart, const Vector& vEnd) -> bool
		{
			CTraceFilterWorldAndPropsOnly tFilter(pLocal);
			CGameTrace tTrace{};
			SDK::TraceHull(vStart, vEnd, vMins, vMaxs, MASK_PLAYERSOLID, &tFilter, &tTrace);
			return !tTrace.startsolid && !tTrace.allsolid && tTrace.fraction >= 0.999f;
		};
		return fSweep(vA, vB) && fSweep(vB, vA);
	}

	bool NavV2TraceClear(const Vector& a, const Vector& b, float height = 62.f)
	{
		if (!I::EngineTrace)
			return true;
		auto fSweep = [height](const Vector& vStart, const Vector& vEnd) -> bool
		{
			Ray_t ray;
			const Vector vMins = { -24.f, -24.f, 0.f };
			const Vector vMaxs = { 24.f, 24.f, height };
			ray.Init(vStart + Vector(0.f, 0.f, 2.f), vEnd + Vector(0.f, 0.f, 2.f), vMins, vMaxs);
			CNavV2StaticTraceFilter filter;
			trace_t tr = {};
			I::EngineTrace->TraceRay(ray, MASK_PLAYERSOLID, &filter, &tr);
			return !tr.startsolid && !tr.allsolid && tr.fraction >= 0.999f;
		};
		// Bidirectional: Source displacement collision is one-sided, so a reverse
		// sweep catches frontfaces that a forward-only sweep passes straight through
		// (e.g. drop links from a rock ceiling attic down into the tunnel).
		return fSweep(a, b) && fSweep(b, a);
	}

	// Drop validation: go horizontally out from the ledge at source height, then
	// straight down onto the landing. Avoids clipping 90-degree balcony/roof corners.
	bool NavV2TraceClearDrop(const Vector& p, const Vector& hit)
	{
		const Vector corner = { hit.x, hit.y, p.z };
		return NavV2TraceClear(p, corner) && NavV2TraceClear(corner, hit);
	}

	struct NavV2MeshTri_t
	{
		Vector a{}, b{}, c{};
		float m_flAreaXY = 0.f;
	};

	struct NavV2TopQuad_t
	{
		Vector m_vCorners[4] = {};
		uint8_t m_iArea = kNavV2AreaStand;
	};

	struct NavV2MeshTopCache_t
	{
		uint32_t m_uHandle = 0;
		const model_t* m_pModel = nullptr;
		matrix3x4 m_tTransform{};
		std::vector<NavV2TopQuad_t> m_vTops;
	};

	std::unordered_map<const model_t*, std::vector<NavV2MeshTri_t>> g_mDynamicModelTris;
	std::unordered_map<int, NavV2MeshTopCache_t> g_mDynamicMeshTops;

	const std::vector<NavV2MeshTri_t>& NavV2GetModelUpTris(const model_t* pModel)
	{
		static const std::vector<NavV2MeshTri_t> sEmpty;
		if (!pModel || !I::ModelInfoClient || !I::PhysicsCollision)
			return sEmpty;
		auto it = g_mDynamicModelTris.find(pModel);
		if (it != g_mDynamicModelTris.end())
			return it->second;
		std::vector<NavV2MeshTri_t> vOut;
		try
		{
			vcollide_t* pVC = I::ModelInfoClient->GetVCollide(pModel);
			if (pVC && pVC->solids)
			{
				for (unsigned short s = 0; s < pVC->solidCount; ++s)
				{
					CPhysCollide* pSolid = pVC->solids[s];
					if (!pSolid)
						continue;
					Vec3* pVerts = nullptr;
					const int iVerts = I::PhysicsCollision->CreateDebugMesh(pSolid, &pVerts);
					if (iVerts <= 0 || !pVerts)
						continue;
					for (int v = 0; v + 2 < iVerts; v += 3)
					{
						// Debug mesh is DirectX CW (inward); flip to Source CCW outward.
						const Vector a = pVerts[v], b = pVerts[v + 2], c = pVerts[v + 1];
						const Vector n = (b - a).Cross(c - a);
						const float flLen = n.Length();
						if (flLen < 1e-4f)
							continue;
						const float flNz = n.z / flLen;
						if (flNz < 0.68f)
							continue;
						const float flArea = n.z * 0.5f;
						if (flArea < 24.f)
							continue;
						vOut.push_back({ a, b, c, flArea });
					}
					I::PhysicsCollision->DestroyDebugMesh(iVerts, pVerts);
				}
			}
		}
		catch (...) {}
		std::sort(vOut.begin(), vOut.end(), [](const NavV2MeshTri_t& x, const NavV2MeshTri_t& y)
		{
			if (std::fabs(x.m_flAreaXY - y.m_flAreaXY) > 0.01f)
				return x.m_flAreaXY > y.m_flAreaXY;
			if (x.a.x != y.a.x) return x.a.x < y.a.x;
			if (x.a.y != y.a.y) return x.a.y < y.a.y;
			return x.a.z < y.a.z;
		});
		if (vOut.size() > 384)
			vOut.resize(384);
		auto [ins, _] = g_mDynamicModelTris.emplace(pModel, std::move(vOut));
		return ins->second;
	}

	bool NavV2AppendMeshTops(const matrix3x4& mat, const model_t* pModel, std::vector<NavV2TopQuad_t>& vOut)
	{
		const auto& vTris = NavV2GetModelUpTris(pModel);
		if (vTris.empty())
			return false;
		bool bAny = false;
		for (const auto& t : vTris)
		{
			const Vector a = { mat[0][0] * t.a.x + mat[0][1] * t.a.y + mat[0][2] * t.a.z + mat[0][3],
				mat[1][0] * t.a.x + mat[1][1] * t.a.y + mat[1][2] * t.a.z + mat[1][3],
				mat[2][0] * t.a.x + mat[2][1] * t.a.y + mat[2][2] * t.a.z + mat[2][3] };
			const Vector b = { mat[0][0] * t.b.x + mat[0][1] * t.b.y + mat[0][2] * t.b.z + mat[0][3],
				mat[1][0] * t.b.x + mat[1][1] * t.b.y + mat[1][2] * t.b.z + mat[1][3],
				mat[2][0] * t.b.x + mat[2][1] * t.b.y + mat[2][2] * t.b.z + mat[2][3] };
			const Vector c = { mat[0][0] * t.c.x + mat[0][1] * t.c.y + mat[0][2] * t.c.z + mat[0][3],
				mat[1][0] * t.c.x + mat[1][1] * t.c.y + mat[1][2] * t.c.z + mat[1][3],
				mat[2][0] * t.c.x + mat[2][1] * t.c.y + mat[2][2] * t.c.z + mat[2][3] };
			const Vector n = (b - a).Cross(c - a);
			const float flLen = n.Length();
			if (flLen < 1e-4f || n.z / flLen < 0.68f)
				continue;
			if (n.z * 0.5f < 24.f)
				continue;
			const Vector ctr = (a + b + c) * (1.f / 3.f);
			const Vector vA = { ctr.x, ctr.y, ctr.z + 1.f };
			const Vector vB = { ctr.x, ctr.y, ctr.z + 2.f };
			uint8_t uArea = 0;
			if (NavV2TraceClear(vA, vB, TFGame::HULL_HEIGHT))
				uArea = kNavV2AreaStand;
			else if (NavV2TraceClear(vA, vB, TFGame::HULL_DUCK_HEIGHT))
				uArea = kNavV2AreaCrouch;
			if (!uArea)
				continue;
			NavV2TopQuad_t top;
			top.m_vCorners[0] = a;
			top.m_vCorners[1] = b;
			top.m_vCorners[2] = c;
			top.m_vCorners[3] = c;
			top.m_iArea = uArea;
			vOut.push_back(top);
			bAny = true;
			if (vOut.size() >= 384)
				break;
		}
		return bAny;
	}

	bool NavV2AppendBoxTop(const matrix3x4& mat, const Vector& lmins, const Vector& lmaxs, std::vector<NavV2TopQuad_t>& vOut)
	{
		if (mat[2][2] <= 0.94f)
			return false;
		const float flWidth = lmaxs.x - lmins.x, flDepth = lmaxs.y - lmins.y, flThick = lmaxs.z - lmins.z;
		if (flThick > 32.f || flWidth < 48.f || flDepth < 48.f)
			return false;
		const Vector local[4] = {
			{ lmins.x, lmins.y, lmaxs.z }, { lmaxs.x, lmins.y, lmaxs.z },
			{ lmaxs.x, lmaxs.y, lmaxs.z }, { lmins.x, lmaxs.y, lmaxs.z }
		};
		Vector corners[4];
		for (int i = 0; i < 4; ++i)
		{
			const Vector& v = local[i];
			corners[i] = { mat[0][0] * v.x + mat[0][1] * v.y + mat[0][2] * v.z + mat[0][3],
				mat[1][0] * v.x + mat[1][1] * v.y + mat[1][2] * v.z + mat[1][3],
				mat[2][0] * v.x + mat[2][1] * v.y + mat[2][2] * v.z + mat[2][3] };
		}
		const float flTopZ = (corners[0].z + corners[1].z + corners[2].z + corners[3].z) * 0.25f;
		for (auto& c : corners)
			c.z = flTopZ;
		const Vector ctr = (corners[0] + corners[1] + corners[2] + corners[3]) * 0.25f;
		const Vector vA = { ctr.x, ctr.y, flTopZ + 1.f };
		const Vector vB = { ctr.x, ctr.y, flTopZ + 2.f };
		uint8_t uArea = 0;
		if (NavV2TraceClear(vA, vB, TFGame::HULL_HEIGHT))
			uArea = kNavV2AreaStand;
		else if (NavV2TraceClear(vA, vB, TFGame::HULL_DUCK_HEIGHT))
			uArea = kNavV2AreaCrouch;
		if (!uArea)
			return false;
		double flSigned = 0.0;
		for (int i = 0; i < 4; ++i)
			flSigned += double(corners[i].x) * corners[(i + 1) % 4].y - double(corners[(i + 1) % 4].x) * corners[i].y;
		if (flSigned < 0.0)
			std::reverse(std::begin(corners), std::end(corners));
		NavV2TopQuad_t top;
		for (int i = 0; i < 4; ++i)
			top.m_vCorners[i] = corners[i];
		top.m_iArea = uArea;
		vOut.push_back(top);
		return true;
	}

	// True when the neighbor column contains raw solid geometry intersecting the
	// space a standing/crouching hull needs above this floor (wall, too-high step,
	// low ceiling). Open-air drop-offs return false so narrow ramps/catwalks are
	// not eroded away from their open sides.
	bool NavV2CellBlocked(const rcCompactHeightfield& chf, const rcHeightfield& hf, int nx, int nz, const rcCompactSpan& span)
	{
		if (nx < 0 || nz < 0 || nx >= hf.width || nz >= hf.height)
			return true;
		const int iLo = int(span.y) + chf.walkableClimb;
		const int iHi = int(span.y) + chf.walkableHeight;
		for (const rcSpan* s = hf.spans[nx + nz * hf.width]; s; s = s->next)
		{
			if (int(s->smax) > iLo && int(s->smin) < iHi)
				return true;
		}
		return false;
	}

	bool NavV2NeighborBlocked(const rcCompactHeightfield& chf, const rcHeightfield& hf, int x, int z, const rcCompactSpan& span, int dir)
	{
		return NavV2CellBlocked(chf, hf, x + rcGetDirOffsetX(dir), z + rcGetDirOffsetY(dir), span);
	}

	// Exact square AABB Minkowski wall erosion (Chebyshev / L-infinity metric):
	// cardinal and diagonal steps both cost 1 cell so convex corners erode the
	// full [-25,+25] square hull (24 hu player half-width + 1 hu padding)
	// instead of an inscribed circle. Open drop edges remain untouched.
	void NavV2ErodeWalls(rcCompactHeightfield& chf, const rcHeightfield& hf, int iRadius)
	{
		const int w = chf.width;
		const int h = chf.height;
		const int stride = w;
		std::vector<unsigned char> dist(size_t(chf.spanCount), 0xff);
		for (int z = 0; z < h; ++z)
		{
			for (int x = 0; x < w; ++x)
			{
				const rcCompactCell& cell = chf.cells[x + z * stride];
				for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
				{
					if (chf.areas[i] == RC_NULL_AREA)
					{
						dist[size_t(i)] = 0;
						continue;
					}
					const rcCompactSpan& span = chf.spans[i];
					bool bWallBoundary = false;
					for (int dir = 0; dir < 4 && !bWallBoundary; ++dir)
					{
						const int con = rcGetCon(span, dir);
						if (con == RC_NOT_CONNECTED)
						{
							if (NavV2NeighborBlocked(chf, hf, x, z, span, dir))
								bWallBoundary = true;
							continue;
						}
						const int nx = x + rcGetDirOffsetX(dir);
						const int nz = z + rcGetDirOffsetY(dir);
						const int nIdx = int(chf.cells[nx + nz * stride].index) + con;
						if (nIdx < 0 || nIdx >= chf.spanCount || chf.areas[nIdx] == RC_NULL_AREA)
							bWallBoundary = true;
					}
					if (!bWallBoundary)
					{
						static constexpr int kDiagDX[4] = { -1, 1, 1, -1 };
						static constexpr int kDiagDZ[4] = { -1, -1, 1, 1 };
						for (int d = 0; d < 4 && !bWallBoundary; ++d)
						{
							if (NavV2CellBlocked(chf, hf, x + kDiagDX[d], z + kDiagDZ[d], span))
								bWallBoundary = true;
						}
					}
					if (bWallBoundary)
						dist[size_t(i)] = 0;
				}
			}
		}

		auto relax = [&](int i, int ai)
		{
			const int v = std::min(255, int(dist[size_t(ai)]) + 1);
			if (v < int(dist[size_t(i)]))
				dist[size_t(i)] = (unsigned char)v;
		};
		// 2-pass Chebyshev (L-infinity) distance transform over 8-connected walkable spans.
		for (int z = 0; z < h; ++z)
		{
			for (int x = 0; x < w; ++x)
			{
				const rcCompactCell& cell = chf.cells[x + z * stride];
				for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
				{
					const rcCompactSpan& span = chf.spans[i];
					if (rcGetCon(span, 0) != RC_NOT_CONNECTED)
					{
						const int ax = x + rcGetDirOffsetX(0), az = z + rcGetDirOffsetY(0);
						const int ai = int(chf.cells[ax + az * stride].index) + rcGetCon(span, 0);
						const rcCompactSpan& aSpan = chf.spans[ai];
						relax(i, ai);
						if (rcGetCon(aSpan, 3) != RC_NOT_CONNECTED)
						{
							const int bx = ax + rcGetDirOffsetX(3), bz = az + rcGetDirOffsetY(3);
							relax(i, int(chf.cells[bx + bz * stride].index) + rcGetCon(aSpan, 3));
						}
					}
					if (rcGetCon(span, 3) != RC_NOT_CONNECTED)
					{
						const int ax = x + rcGetDirOffsetX(3), az = z + rcGetDirOffsetY(3);
						const int ai = int(chf.cells[ax + az * stride].index) + rcGetCon(span, 3);
						const rcCompactSpan& aSpan = chf.spans[ai];
						relax(i, ai);
						if (rcGetCon(aSpan, 2) != RC_NOT_CONNECTED)
						{
							const int bx = ax + rcGetDirOffsetX(2), bz = az + rcGetDirOffsetY(2);
							relax(i, int(chf.cells[bx + bz * stride].index) + rcGetCon(aSpan, 2));
						}
					}
				}
			}
		}
		for (int z = h - 1; z >= 0; --z)
		{
			for (int x = w - 1; x >= 0; --x)
			{
				const rcCompactCell& cell = chf.cells[x + z * stride];
				for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
				{
					const rcCompactSpan& span = chf.spans[i];
					if (rcGetCon(span, 2) != RC_NOT_CONNECTED)
					{
						const int ax = x + rcGetDirOffsetX(2), az = z + rcGetDirOffsetY(2);
						const int ai = int(chf.cells[ax + az * stride].index) + rcGetCon(span, 2);
						const rcCompactSpan& aSpan = chf.spans[ai];
						relax(i, ai);
						if (rcGetCon(aSpan, 1) != RC_NOT_CONNECTED)
						{
							const int bx = ax + rcGetDirOffsetX(1), bz = az + rcGetDirOffsetY(1);
							relax(i, int(chf.cells[bx + bz * stride].index) + rcGetCon(aSpan, 1));
						}
					}
					if (rcGetCon(span, 1) != RC_NOT_CONNECTED)
					{
						const int ax = x + rcGetDirOffsetX(1), az = z + rcGetDirOffsetY(1);
						const int ai = int(chf.cells[ax + az * stride].index) + rcGetCon(span, 1);
						const rcCompactSpan& aSpan = chf.spans[ai];
						relax(i, ai);
						if (rcGetCon(aSpan, 0) != RC_NOT_CONNECTED)
						{
							const int bx = ax + rcGetDirOffsetX(0), bz = az + rcGetDirOffsetY(0);
							relax(i, int(chf.cells[bx + bz * stride].index) + rcGetCon(aSpan, 0));
						}
					}
				}
			}
		}
		const unsigned char uMinDist = (unsigned char)std::max(0, iRadius);
		for (int i = 0; i < chf.spanCount; ++i)
		{
			if (dist[size_t(i)] < uMinDist)
				chf.areas[i] = RC_NULL_AREA;
		}
	}

	// -------------------------------------------------------------------------
	// Recast bake parameters (TF2 player hull: 48x48x82, duck 62, step 18).
	// -------------------------------------------------------------------------
	// Recast's cell clipping emits a pure vertical triangle lying exactly on a
	// voxel grid plane into the column on its positive side. A brush riser face
	// at e.g. X=-336 then bleeds into the adjacent walkable step column and its
	// tall null span overwrites the flat step. Nudge such faces 0.01 hu into the
	// solid side (opposite the outward normal) before rasterization.
	void NavV2NudgeGridAlignedVerticalTri(float* p, float flCellSize, float flMinX, float flMinZ)
	{
		const float ux = p[3] - p[0], uy = p[4] - p[1], uz = p[5] - p[2];
		const float vx = p[6] - p[0], vy = p[7] - p[1], vz = p[8] - p[2];
		const float nx = uy * vz - uz * vy;
		const float ny = uz * vx - ux * vz;
		const float nz = ux * vy - uy * vx;
		const float flLen = std::sqrt(nx * nx + ny * ny + nz * nz);
		if (flLen < 1e-6f || std::fabs(ny) > 1e-4f * flLen)
			return;
		auto fNearGrid = [&](float flCoord, float flMin)
		{
			const float flT = (flCoord - flMin) / flCellSize;
			return std::fabs(flT - std::round(flT)) < 1e-3f;
		};
		constexpr float kEps = 0.01f;
		const float flMinPX = std::min({ p[0], p[3], p[6] });
		const float flMaxPX = std::max({ p[0], p[3], p[6] });
		if (flMaxPX - flMinPX < 1e-3f)
		{
			if (fNearGrid(flMinPX, flMinX) && std::fabs(nx) > 1e-6f)
			{
				const float flShift = nx > 0.f ? -kEps : kEps;
				p[0] += flShift; p[3] += flShift; p[6] += flShift;
			}
			return;
		}
		const float flMinPZ = std::min({ p[2], p[5], p[8] });
		const float flMaxPZ = std::max({ p[2], p[5], p[8] });
		if (flMaxPZ - flMinPZ < 1e-3f && fNearGrid(flMinPZ, flMinZ) && std::fabs(nz) > 1e-6f)
		{
			const float flShift = nz > 0.f ? -kEps : kEps;
			p[2] += flShift; p[5] += flShift; p[8] += flShift;
		}
	}

	// Fill a convex world brush's interior into the raw heightfield as solid
	// RC_NULL_AREA spans. Recast otherwise only sees thin face shells, leaving
	// hollow interiors that turn buried faces (rock ceiling backfaces,
	// playerclip/func_detail geometry) into fake floors. This runs after triangle
	// rasterization with a small merge threshold so a buried lower floor span
	// (e.g. a floor triangle running under a steep ramp/wall brush) stays buried
	// instead of inheriting the solid top height and becoming a walkable face;
	// unwalkable triangles themselves are protected from inheriting walkable
	// area ids in RecastRasterization.cpp.
	void NavV2FillBrushSpans(rcContext& ctx, rcHeightfield& hf, const NavV2Geo::Brush_t& brush)
	{
		const auto& planes = brush.m_vPlanes;
		if (planes.size() < 4 || hf.cs <= 0.f)
			return;
		const int x0 = std::clamp(int(std::floor((brush.m_vMins.x - hf.bmin[0]) / hf.cs)), 0, hf.width - 1);
		const int x1 = std::clamp(int(std::floor((brush.m_vMaxs.x - hf.bmin[0]) / hf.cs)), 0, hf.width - 1);
		const int z0 = std::clamp(int(std::floor((brush.m_vMins.y - hf.bmin[2]) / hf.cs)), 0, hf.height - 1);
		const int z1 = std::clamp(int(std::floor((brush.m_vMaxs.y - hf.bmin[2]) / hf.cs)), 0, hf.height - 1);
		const float flMinY = hf.bmin[1];
		const float flMaxY = hf.bmax[1];
		for (int z = z0; z <= z1; ++z)
		{
			const float flSourceY = hf.bmin[2] + (float(z) + 0.5f) * hf.cs;
			for (int x = x0; x <= x1; ++x)
			{
				const float flSourceX = hf.bmin[0] + (float(x) + 0.5f) * hf.cs;
				float flLo = flMinY;
				float flHi = flMaxY;
				bool bInside = true;
				for (const auto& pl : planes)
				{
					// Source-space plane: nx*X + ny*Y + nz*Z <= w (outward normal).
					const float flConst = pl.x * flSourceX + pl.y * flSourceY - pl.w;
					if (std::fabs(pl.z) > 1e-4f)
					{
						const float flZ = -flConst / pl.z;
						if (pl.z > 0.f)
							flHi = std::min(flHi, flZ);
						else
							flLo = std::max(flLo, flZ);
					}
					else if (flConst > 0.05f)
					{
						bInside = false;
						break;
					}
					if (flLo >= flHi - 0.01f)
					{
						bInside = false;
						break;
					}
				}
				if (!bInside)
					continue;
				int smin = int(std::floor((flLo - flMinY) / hf.ch));
				int smax = int(std::ceil((flHi - flMinY) / hf.ch));
				smin = std::clamp(smin, 0, RC_SPAN_MAX_HEIGHT);
				smax = std::clamp(smax, 0, RC_SPAN_MAX_HEIGHT);
				if (smax > smin)
					rcAddSpan(&ctx, hf, x, z, (unsigned short)smin, (unsigned short)smax, RC_NULL_AREA, 1);
			}
		}
	}

	constexpr unsigned char kRawAreaSlope = 62; // input triangle slope > 12 deg (below RC_WALKABLE_AREA=63)

	constexpr float kCellSize = 5.f;           // hu per voxel (x/z): 5*5 = 25 hu exact (24 hu hull + 1 hu pad)
	constexpr float kCellHeight = 2.f;         // hu per voxel (y): resolves 18hu TF2 stairs
	constexpr int kTileVoxels = 96;            // 96x96 voxel tiles = 480 hu
	constexpr float kTileWorld = kCellSize * kTileVoxels; // 480 hu
	constexpr int kWalkRadius = 5;             // 25 hu exact square AABB Minkowski erosion (24 + 1)
	constexpr uint8_t kRenderJump = 4, kRenderDuckJump = 5, kRenderDrop = 6, kRenderCutGhost = 7;
	constexpr int kWalkHeight = 31;            // 62 hu crouch clearance
	constexpr int kStandClearanceCells = 41;   // 82 hu standing clearance
	constexpr int kBorder = kWalkRadius + 3;   // 8 voxel overlap (40 hu)
	constexpr int kField = kTileVoxels + kBorder * 2; // 112
	constexpr float kWalkableSlope = 45.5f;    // TF2 stands only when normal.z >= 0.7 (~45.57 deg)
	constexpr int kMaxEdgeLen = kTileVoxels;
	constexpr float kMaxSimplificationError = 1.3f;
	constexpr int kMinRegionArea = 4;
	constexpr int kMergeRegionArea = 400;
	constexpr int kMaxVertsPerPoly = 6;
	constexpr float kDetailSampleDist = kCellSize * 6.f;      // 36 hu: resample ramps/stairs, flat rooms stay cheap
	constexpr float kDetailSampleMaxError = kCellHeight * 2.f; // 4 hu: follow floor creases without floating chords
	constexpr float kDropThreshold = 72.f;
	constexpr float kMaxDrop = 520.f;
	constexpr float kLinkRunSpeed = 300.f;
	constexpr float kSpatialCell = 128.f;
	constexpr uint32_t kCacheVersion = 77;
	constexpr size_t kMaxLinks = 24000;

	// Recast only checks ceiling clearance in each column centre, while the TF2
	// player hull spans the full 48x48 footprint. Near sloped/low overhangs
	// (wooden ramp edges, rock shelves) the hull shoulder/head can hit a ceiling
	// in an adjacent column even though every column centre passes. Check the raw
	// heightfield solid spans across the hull footprint and remove/downgrade
	// spans whose footprint clearance is insufficient.
	void NavV2ErodeCeilings(rcCompactHeightfield& chf, const rcHeightfield& hf, int iRadius)
	{
		const int stride = chf.width;
		const int w = chf.width;
		const int h = chf.height;
		const int iClimb = chf.walkableClimb;
		for (int z = 0; z < h; ++z)
		{
			for (int x = 0; x < w; ++x)
			{
				const rcCompactCell& cell = chf.cells[x + z * stride];
				for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
				{
					const uint8_t uArea = chf.areas[i];
					if (uArea == RC_NULL_AREA)
						continue;
					const rcCompactSpan& span = chf.spans[i];
					const int iFloor = int(span.y);
					const int iLo = iFloor + iClimb;
					const int iHiStand = iFloor + kStandClearanceCells;
					const int iHiCrouch = iFloor + kWalkHeight;
					bool bBlockedStand = false;
					bool bBlockedCrouch = false;
					for (int dz = -iRadius; dz <= iRadius && !bBlockedCrouch; ++dz)
					{
						const int nz = z + dz;
						for (int dx = -iRadius; dx <= iRadius && !bBlockedCrouch; ++dx)
						{
							const int nx = x + dx;
							if (nx < 0 || nz < 0 || nx >= w || nz >= h)
							{
								bBlockedStand = bBlockedCrouch = true;
								break;
							}
							for (const rcSpan* s = hf.spans[nx + nz * w]; s; s = s->next)
							{
								if (int(s->smax) <= iLo)
									continue;
								// A span whose solid starts at or below this floor is grounded
								// terrain, a step, or a wall, not an overhead ceiling. Solid
								// brush fills extend down to the brush bottom, so checking
								// only smax incorrectly treats higher ground within the hull
								// footprint as a low ceiling and erases stair/ramp edges.
								if (int(s->smin) <= iFloor)
									continue;
								// A thin floating ramp/step slab whose underside is within
								// step height above this floor is walkable approach terrain
								// (e.g. a 10hu-thick ramp lip extended over the floor), not
								// an overhead ceiling. Real ceilings have a non-walkable
								// underside or sit above step reach.
								if (s->area != RC_NULL_AREA && int(s->smin) <= iFloor + iClimb)
									continue;
								if (int(s->smin) < iHiStand)
									bBlockedStand = true;
								if (int(s->smin) < iHiCrouch)
								{
									bBlockedCrouch = true;
									break;
								}
							}
						}
					}
					if (bBlockedCrouch)
						chf.areas[i] = RC_NULL_AREA;
					else if (bBlockedStand && uArea != kNavV2AreaCrouch)
						chf.areas[i] = kNavV2AreaCrouch;
				}
			}
		}
	}


	inline uint64_t HashCombine(uint64_t h, uint64_t v)
	{
		h ^= v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
		return h;
	}

	// Diagnostics are opt-in: set UNIBOX_NAV_DIAG_DIR to write them. No
	// repository/workstation-specific path is baked into the module.
	std::ofstream OpenNavDiagFile(const char* szName, bool bAppend)
	{
		const char* szDir = std::getenv("UNIBOX_NAV_DIAG_DIR");
		if (!szDir || !*szDir)
			return {};
		std::error_code tError;
		const std::filesystem::path tDir(szDir);
		std::filesystem::create_directories(tDir, tError);
		return std::ofstream(tDir / szName, bAppend ? std::ios::app : std::ios::trunc);
	}

	// Binary stage captures for offline visual inspection, enabled per map by
	// a <cache>.stage sentinel or UNIBOX_NAV_STAGE_DIR.
	namespace NavStage
	{
		struct Tri_t { float v[9]; uint32_t area; };
		struct Point_t { float x, y, z; uint32_t area; };
		struct Box_t { float mins[3], maxs[3]; uint32_t kind; };

		template <typename T>
		void Write(const std::filesystem::path& path, const char* szMagic, const std::vector<T>& v)
		{
			std::ofstream f(path, std::ios::binary);
			if (!f)
				return;
			const uint32_t uCount = uint32_t(v.size());
			f.write(szMagic, 4);
			f.write(reinterpret_cast<const char*>(&uCount), 4);
			if (uCount)
				f.write(reinterpret_cast<const char*>(v.data()), std::streamsize(v.size() * sizeof(T)));
		}

		std::filesystem::path File(const std::string& sDir, const char* szName)
		{
			return std::filesystem::path(sDir) / szName;
		}

		std::string DirForCache(const std::string& sCachePath)
		{
			if (sCachePath.empty())
				return {};
			std::error_code ec;
			if (std::filesystem::exists(sCachePath + ".stage", ec))
				return sCachePath + ".stage.d";
			if (const char* szDir = std::getenv("UNIBOX_NAV_STAGE_DIR"); szDir && *szDir)
				return (std::filesystem::path(szDir) / std::filesystem::path(sCachePath).stem()).string();
			return {};
		}

		std::filesystem::path TileFile(const std::string& sDir, const char* szStage, int tx, int ty)
		{
			return std::filesystem::path(sDir) / "spans" / (std::string(szStage) + "_" + std::to_string(tx) + "_" + std::to_string(ty) + ".bin");
		}

		void WriteMeshTriangles(const std::filesystem::path& path, const NavV2Geo::Mesh_t& mesh)
		{
			std::vector<Tri_t> v;
			v.reserve(mesh.m_vIdx.size() / 3);
			for (size_t i = 0; i + 2 < mesh.m_vIdx.size(); i += 3)
			{
				const Vector& a = mesh.m_vVerts[mesh.m_vIdx[i]];
				const Vector& b = mesh.m_vVerts[mesh.m_vIdx[i + 1]];
				const Vector& c = mesh.m_vVerts[mesh.m_vIdx[i + 2]];
				Tri_t t{};
				t.v[0]=a.x; t.v[1]=a.y; t.v[2]=a.z; t.v[3]=b.x; t.v[4]=b.y; t.v[5]=b.z; t.v[6]=c.x; t.v[7]=c.y; t.v[8]=c.z;
				t.area = (i / 3 < mesh.m_vUnwalkable.size() && mesh.m_vUnwalkable[i / 3]) ? 0u : 1u;
				v.push_back(t);
			}
			Write(path, "NVT1", v);
		}

		void WriteTileTriangles(const std::filesystem::path& path, const std::vector<NavV2Tile_t>& tiles)
		{
			std::vector<Tri_t> v;
			for (const auto& tile : tiles)
			{
				if (tile.m_iTx >= kAttachedPadTileTx) continue;
				for (const auto& tr : tile.m_vTris)
				{
					Tri_t t{};
					t.v[0]=tr.m_vA.x; t.v[1]=tr.m_vA.y; t.v[2]=tr.m_vA.z;
					t.v[3]=tr.m_vB.x; t.v[4]=tr.m_vB.y; t.v[5]=tr.m_vB.z;
					t.v[6]=tr.m_vC.x; t.v[7]=tr.m_vC.y; t.v[8]=tr.m_vC.z;
					t.area = tr.m_iArea;
					v.push_back(t);
				}
			}
			Write(path, "NVT1", v);
		}

		void WriteWalkable(const std::filesystem::path& path, const std::vector<float>& verts,
			const std::vector<uint8_t>& areas)
		{
			std::vector<Tri_t> v;
			const size_t n = std::min(verts.size() / 9, areas.size());
			v.reserve(n);
			for (size_t i = 0; i < n; ++i)
			{
				if (areas[i] == RC_NULL_AREA)
					continue;
				const float* p = &verts[i * 9];
				Tri_t t{};
				t.v[0]=p[0]; t.v[1]=p[2]; t.v[2]=p[1];
				t.v[3]=p[3]; t.v[4]=p[5]; t.v[5]=p[4];
				t.v[6]=p[6]; t.v[7]=p[8]; t.v[8]=p[7];
				t.area = areas[i];
				v.push_back(t);
			}
			Write(path, "NVT1", v);
		}

		void WriteSpans(const std::filesystem::path& path, const rcCompactHeightfield& chf)
		{
			std::vector<Point_t> v;
			for (int z = 0; z < chf.height; ++z)
			{
				for (int x = 0; x < chf.width; ++x)
				{
					const rcCompactCell& cell = chf.cells[x + z * chf.width];
					for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
					{
						if (chf.areas[i] == RC_NULL_AREA)
							continue;
						Point_t p{};
						p.x = chf.bmin[0] + (float(x) + 0.5f) * chf.cs;
						p.y = chf.bmin[2] + (float(z) + 0.5f) * chf.cs;
						p.z = chf.bmin[1] + float(chf.spans[i].y) * chf.ch;
						p.area = chf.areas[i];
						v.push_back(p);
					}
				}
			}
			Write(path, "NVP1", v);
		}

		template <typename T>
		void WriteRenderSnapshot(const std::filesystem::path& path, const T& snapshot)
		{
			std::vector<Tri_t> v;
			v.reserve(snapshot.m_vTris.size());
			for (const auto& tr : snapshot.m_vTris)
			{
				Tri_t t{};
				t.v[0]=tr.m_vA.x; t.v[1]=tr.m_vA.y; t.v[2]=tr.m_vA.z;
				t.v[3]=tr.m_vB.x; t.v[4]=tr.m_vB.y; t.v[5]=tr.m_vB.z;
				t.v[6]=tr.m_vC.x; t.v[7]=tr.m_vC.y; t.v[8]=tr.m_vC.z;
				t.area = tr.m_iArea;
				v.push_back(t);
			}
			Write(path, "NVT1", v);
		}
	}

	uint64_t ComputeParamsHash(float stepHeight)
	{
		uint64_t h = 1469598103934665603ull;
		h = HashCombine(h, kCacheVersion);
		h = HashCombine(h, uint64_t(kCellSize * 100.f));
		h = HashCombine(h, uint64_t(kCellHeight * 100.f));
		h = HashCombine(h, kTileVoxels);
		h = HashCombine(h, kWalkRadius);
		h = HashCombine(h, std::bit_cast<uint32_t>(stepHeight));
		h = HashCombine(h, kWalkHeight);
		h = HashCombine(h, kStandClearanceCells);
		h = HashCombine(h, kBorder);
		h = HashCombine(h, uint64_t(kWalkableSlope * 100.f));
		h = HashCombine(h, kMaxEdgeLen);
		h = HashCombine(h, uint64_t(kMaxSimplificationError * 100.f));
		h = HashCombine(h, kMinRegionArea);
		h = HashCombine(h, kMergeRegionArea);
		h = HashCombine(h, kMaxVertsPerPoly);
		h = HashCombine(h, uint64_t(kDetailSampleDist * 100.f));
		h = HashCombine(h, uint64_t(kDetailSampleMaxError * 100.f));
		return h;
	}

	std::string NormalizeSlashes(std::string s)
	{
		std::replace(s.begin(), s.end(), '\\', '/');
		return s;
	}

	std::string StemOf(const std::string& sPath)
	{
		std::string s = NormalizeSlashes(sPath);
		const size_t uSlash = s.find_last_of('/');
		if (uSlash != std::string::npos)
			s = s.substr(uSlash + 1);
		const size_t uDot = s.find_last_of('.');
		if (uDot != std::string::npos)
			s = s.substr(0, uDot);
		return s;
	}

	uint64_t VertexKey(const Vector& v)
	{
		// 0.25 hu quantisation for edge matching inside a tile.
		const int64_t x = int64_t(std::llround(double(v.x) * 4.0)) & 0x1FFFFF;
		const int64_t y = int64_t(std::llround(double(v.y) * 4.0)) & 0x1FFFFF;
		const int64_t z = int64_t(std::llround(double(v.z) * 4.0)) & 0x1FFFFF;
		return (uint64_t(x) << 42) | (uint64_t(y) << 21) | uint64_t(z);
	}

	struct ClosestPoint_t
	{
		float m_flX = 0.f;
		float m_flY = 0.f;
		float m_flZ = 0.f;
		float m_flDist2 = 0.f;
	};

	ClosestPoint_t ClosestPointOnTriangleXY(const NavV2Tri_t& t, float qx, float qy)
	{
		const Vector& a = t.m_vA;
		const Vector& b = t.m_vB;
		const Vector& c = t.m_vC;
		const float v0x = b.x - a.x, v0y = b.y - a.y;
		const float v1x = c.x - a.x, v1y = c.y - a.y;
		const float v2x = qx - a.x, v2y = qy - a.y;
		const float den = v0x * v1y - v1x * v0y;
		if (std::fabs(den) > 1e-6f)
		{
			const float inv = 1.f / den;
			const float u = (v2x * v1y - v1x * v2y) * inv;
			const float v = (v0x * v2y - v2x * v0y) * inv;
			if (u >= -1e-4f && v >= -1e-4f && u + v <= 1.0001f)
			{
				const float w = 1.f - u - v;
				return { qx, qy, a.z * w + b.z * u + c.z * v, 0.f };
			}
		}

		auto fEdge = [&](const Vector& p0, const Vector& p1) -> ClosestPoint_t
		{
			const float ex = p1.x - p0.x, ey = p1.y - p0.y;
			const float len2 = ex * ex + ey * ey;
			float s = len2 > 1e-8f ? ((qx - p0.x) * ex + (qy - p0.y) * ey) / len2 : 0.f;
			s = std::clamp(s, 0.f, 1.f);
			const float px = p0.x + ex * s;
			const float py = p0.y + ey * s;
			const float pz = p0.z + (p1.z - p0.z) * s;
			const float dx = qx - px, dy = qy - py;
			return { px, py, pz, dx * dx + dy * dy };
		};
		ClosestPoint_t best = fEdge(a, b);
		const ClosestPoint_t e1 = fEdge(b, c);
		if (e1.m_flDist2 < best.m_flDist2)
			best = e1;
		const ClosestPoint_t e2 = fEdge(c, a);
		if (e2.m_flDist2 < best.m_flDist2)
			best = e2;
		return best;
	}

	inline float TriAreaXY(const NavV2Tri_t& t)
	{
		const float ax = t.m_vB.x - t.m_vA.x, ay = t.m_vB.y - t.m_vA.y;
		const float bx = t.m_vC.x - t.m_vA.x, by = t.m_vC.y - t.m_vA.y;
		return 0.5f * std::fabs(ax * by - ay * bx);
	}

	struct Dsu_t
	{
		std::vector<uint32_t> m_vParent;
		std::vector<uint8_t> m_vRank;

		explicit Dsu_t(uint32_t n) : m_vParent(n), m_vRank(n, 0)
		{
			std::iota(m_vParent.begin(), m_vParent.end(), 0u);
		}
		uint32_t Find(uint32_t x)
		{
			uint32_t r = x;
			while (m_vParent[r] != r)
				r = m_vParent[r];
			while (m_vParent[x] != x)
			{
				const uint32_t n = m_vParent[x];
				m_vParent[x] = r;
				x = n;
			}
			return r;
		}
		void Unite(uint32_t a, uint32_t b)
		{
			a = Find(a);
			b = Find(b);
			if (a == b)
				return;
			if (m_vRank[a] < m_vRank[b])
				std::swap(a, b);
			m_vParent[b] = a;
			if (m_vRank[a] == m_vRank[b])
				m_vRank[a]++;
		}
	};

	struct CacheHeader_t
	{
		char m_szMagic[8];
		uint32_t m_uVersion;
		uint32_t m_uHeaderSize;
		uint64_t m_uBspKey;
		uint64_t m_uParamsHash;
		int32_t m_iMinTx;
		int32_t m_iMinTy;
		int32_t m_iCountX;
		int32_t m_iCountY;
		uint32_t m_uTileCount;
		uint32_t m_uLinkCount;
		uint32_t m_uNodeCount;
	};

	// ---------------- KeyValues entity parser --------------------------------
	bool NextToken(const std::string& s, size_t& uPos, std::string& sOut)
	{
		const size_t n = s.size();
		while (uPos < n && (s[uPos] == ' ' || s[uPos] == '\t' || s[uPos] == '\r' || s[uPos] == '\n'))
			uPos++;
		if (uPos >= n)
			return false;
		if (s[uPos] == '"')
		{
			uPos++;
			const size_t uStart = uPos;
			while (uPos < n && s[uPos] != '"')
				uPos++;
			sOut.assign(s, uStart, uPos - uStart);
			if (uPos < n)
				uPos++;
			return true;
		}
		if (s[uPos] == '{' || s[uPos] == '}')
		{
			sOut.assign(1, s[uPos++]);
			return true;
		}
		const size_t uStart = uPos;
		while (uPos < n && s[uPos] != ' ' && s[uPos] != '\t' && s[uPos] != '\r' && s[uPos] != '\n'
			&& s[uPos] != '{' && s[uPos] != '}' && s[uPos] != '"')
			uPos++;
		if (uPos == uStart)
		{
			uPos++;
			return false;
		}
		sOut.assign(s, uStart, uPos - uStart);
		return true;
	}

	int AnchorWeightForClass(std::string_view sClass)
	{
		if (sClass == "info_player_teamspawn" || sClass == "info_player_start"
			|| sClass == "team_control_point" || sClass == "trigger_capture_area"
			|| sClass == "func_capturezone" || sClass == "item_teamflag"
			|| sClass == "path_track" || sClass == "team_control_point_round")
			return 3;
		if (sClass.starts_with("item_healthkit") || sClass.starts_with("item_ammopack")
			|| sClass == "func_regenerate" || sClass == "item_healthkit_full"
			|| sClass == "item_ammopack_full" || sClass == "item_ammopack_small"
			|| sClass == "item_healthkit_small" || sClass == "item_healthkit_medium"
			|| sClass == "item_ammopack_medium")
			return 1;
		return 0;
	}
}
