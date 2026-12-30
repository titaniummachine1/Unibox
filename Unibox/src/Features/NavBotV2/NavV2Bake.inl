// -----------------------------------------------------------------------------
// Worker bake context
// -----------------------------------------------------------------------------
struct CNavEngineV2::BakeContext
{
	int walkClimb = 0;
	std::vector<float> m_vRecastVerts;       // 9 floats per triangle (Recast Y-up, winding-swapped)
	std::vector<uint8_t> m_vRecastAreas;     // one area id per input triangle
	std::vector<std::vector<int>> m_vTileInputs;
	std::vector<std::vector<NavV2Tri_t>> m_vTileTris;
	std::vector<int> m_vTileInputCounts;
	std::vector<int> m_vTileTx;
	std::vector<int> m_vTileTy;
	std::vector<NavV2Geo::Brush_t> m_vBrushes;
	std::vector<std::vector<int>> m_vTileBrushes;
	std::vector<Pane_t> m_vStaticSolids;
	std::atomic<size_t> m_uNext = 0;
	std::atomic<size_t> m_uCompleted = 0;
	std::atomic<bool> m_bCancel = false;
	mutable std::atomic<uint64_t> m_uVoidStripped = 0;
	int m_iMinTx = 0;
	int m_iMinTy = 0;
	int m_iCountX = 0;
	int m_iCountY = 0;
	float m_flYMin = 0.f;
	float m_flYMax = 0.f;
	std::string m_sStageDir;
	std::chrono::steady_clock::time_point m_tStart = {};
};

// -----------------------------------------------------------------------------
// Worker-pool Recast bake
// -----------------------------------------------------------------------------
void CNavEngineV2::BakeWorker(std::shared_ptr<BakeContext> pCtx)
{
	const size_t uTotal = pCtx->m_vTileTx.size();
	while (!pCtx->m_bCancel.load(std::memory_order_acquire))
	{
		const size_t uIndex = pCtx->m_uNext.fetch_add(1, std::memory_order_acq_rel);
		if (uIndex >= uTotal)
			break;
		int iInputTris = 0;
		BakeOneTile(*pCtx, uIndex, pCtx->m_vTileTris[uIndex], iInputTris);
		pCtx->m_vTileInputCounts[uIndex] = iInputTris;
		pCtx->m_uCompleted.fetch_add(1, std::memory_order_release);
	}
}

void CNavEngineV2::BakeOneTile(const BakeContext& tCtx, size_t uIndex, std::vector<NavV2Tri_t>& vOutTris, int& iInputTris)
{
	vOutTris.clear();
	iInputTris = 0;
	const auto& vInput = tCtx.m_vTileInputs[uIndex];
	const size_t uCount = vInput.size();
	if (uCount == 0)
		return;

	std::vector<float> vVerts;
	vVerts.reserve(uCount * 9);
	std::vector<int> vIdx;
	vIdx.reserve(uCount * 3);
	std::vector<unsigned char> vAreas;
	vAreas.reserve(uCount);
	const int iTx = tCtx.m_vTileTx[uIndex];
	const int iTy = tCtx.m_vTileTy[uIndex];
	const float flPad = float(kBorder) * kCellSize;
	const float flCoreMinX = float(iTx) * kTileWorld;
	const float flCoreMinY = float(iTy) * kTileWorld;
	for (int gi : vInput)
	{
		float vTri[9];
		std::memcpy(vTri, &tCtx.m_vRecastVerts[size_t(gi) * 9], sizeof(vTri));
		NavV2NudgeGridAlignedVerticalTri(vTri, kCellSize, flCoreMinX - flPad, flCoreMinY - flPad);
		const int iBase = int(vVerts.size() / 3);
		vVerts.insert(vVerts.end(), vTri, vTri + 9);
		vIdx.push_back(iBase);
		vIdx.push_back(iBase + 1);
		vIdx.push_back(iBase + 2);
		vAreas.push_back(tCtx.m_vRecastAreas[size_t(gi)]);
	}
	iInputTris = int(uCount);
	rcConfig cfg = {};
	cfg.cs = kCellSize;
	cfg.ch = kCellHeight;
	cfg.tileSize = kTileVoxels;
	cfg.borderSize = kBorder;
	cfg.width = kField;
	cfg.height = kField;
	cfg.bmin[0] = flCoreMinX - flPad;
	cfg.bmin[1] = tCtx.m_flYMin;
	cfg.bmin[2] = flCoreMinY - flPad;
	cfg.bmax[0] = cfg.bmin[0] + float(cfg.width) * cfg.cs;
	cfg.bmax[1] = tCtx.m_flYMax;
	cfg.bmax[2] = cfg.bmin[2] + float(cfg.height) * cfg.cs;
	cfg.walkableSlopeAngle = kWalkableSlope;
	cfg.walkableHeight = kWalkHeight;
	cfg.walkableClimb = tCtx.walkClimb;
	cfg.walkableRadius = kWalkRadius;
	cfg.maxEdgeLen = kMaxEdgeLen;
	cfg.maxSimplificationError = kMaxSimplificationError;
	cfg.minRegionArea = kMinRegionArea;
	cfg.mergeRegionArea = kMergeRegionArea;
	cfg.maxVertsPerPoly = kMaxVertsPerPoly;
	cfg.detailSampleDist = kDetailSampleDist;
	cfg.detailSampleMaxError = kDetailSampleMaxError;

	rcContext ctx(false);
	rcHeightfield* pHF = rcAllocHeightfield();
	if (!pHF)
		return;
	if (!rcCreateHeightfield(&ctx, *pHF, cfg.width, cfg.height, cfg.bmin, cfg.bmax, cfg.cs, cfg.ch))
	{
		rcFreeHeightField(pHF);
		return;
	}
	// Rasterize walkable surfaces before unwalkable ones. An unwalkable triangle
	// that raises the merged span top within the 1-cell merge threshold of a
	// walkable floor preserves RC_NULL_AREA in addSpan, so thin obstacles/steep
	// faces cannot be promoted to walkable area ids; floor-height brush seams
	// whose top does not rise above the floor still merge normally.
	std::vector<int> vOrder(uCount);
	for (size_t i = 0; i < uCount; ++i)
		vOrder[i] = int(i);
	std::stable_partition(vOrder.begin(), vOrder.end(), [&](int i)
	{
		return vAreas[size_t(i)] != RC_NULL_AREA;
	});
	std::vector<int> vSortedIdx;
	vSortedIdx.reserve(vIdx.size());
	std::vector<unsigned char> vSortedAreas;
	vSortedAreas.reserve(uCount);
	for (int i : vOrder)
	{
		const size_t uI = size_t(i);
		vSortedIdx.push_back(vIdx[uI * 3 + 0]);
		vSortedIdx.push_back(vIdx[uI * 3 + 1]);
		vSortedIdx.push_back(vIdx[uI * 3 + 2]);
		vSortedAreas.push_back(vAreas[uI]);
	}
	if (!rcRasterizeTriangles(&ctx, vVerts.data(), int(vVerts.size() / 3), vSortedIdx.data(), vSortedAreas.data(), int(uCount), *pHF, 1))
	{
		rcFreeHeightField(pHF);
		return;
	}
	// Fill solid convex brush interiors after the triangle shells so buried
	// floors cannot be promoted onto steep brush tops.
	for (int iBrush : tCtx.m_vTileBrushes[uIndex])
		NavV2FillBrushSpans(ctx, *pHF, tCtx.m_vBrushes[size_t(iBrush)]);
	// No rcFilterLowHangingWalkableObstacles: its walkableClimb promotion would
	// turn steep (RC_NULL_AREA) pipe-wall spans back into walkable floor.
	// No rcFilterLedgeSpans: it strips an extra cell from narrow open-sided ramps.
	// Open drop-offs are kept; NavV2ErodeWalls handles wall clearance below.
	rcFilterWalkableLowHeightSpans(&ctx, cfg.walkableHeight, *pHF);

	rcCompactHeightfield* pCHF = rcAllocCompactHeightfield();
	if (!pCHF)
	{
		rcFreeHeightField(pHF);
		return;
	}
	if (!rcBuildCompactHeightfield(&ctx, cfg.walkableHeight, cfg.walkableClimb, *pHF, *pCHF))
	{
		rcFreeHeightField(pHF);
		rcFreeCompactHeightfield(pCHF);
		return;
	}
	// Strip spans whose floor is inside solid geometry or whose standing space
	// pokes into BSP void (top faces of ceiling slabs, 3D-skybox/out-of-bounds
	// roofs, inside-wall surfaces). PointOutsideWorld is a read-only BSP walk.
	if (I::EngineTrace)
	{
		for (int iz = 0; iz < pCHF->height; ++iz)
		{
			for (int ix = 0; ix < pCHF->width; ++ix)
			{
				const rcCompactCell& cell = pCHF->cells[ix + iz * pCHF->width];
				const float wx = pCHF->bmin[0] + (float(ix) + 0.5f) * pCHF->cs;
				const float wy = pCHF->bmin[2] + (float(iz) + 0.5f) * pCHF->cs; // Source Y
				for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
				{
					if (pCHF->areas[i] == RC_NULL_AREA)
						continue;
					const float wz = pCHF->bmin[1] + float(pCHF->spans[i].y) * pCHF->ch; // Source Z
					if (I::EngineTrace->PointOutsideWorld(Vector(wx, wy, wz + 16.f))
						|| I::EngineTrace->PointOutsideWorld(Vector(wx, wy, wz + 56.f)))
					{
						pCHF->areas[i] = RC_NULL_AREA;
						++tCtx.m_uVoidStripped;
					}
				}
			}
		}
	}

	// Tag standing vs crouch-only clearance and mark sloped/stair spans with a
	// distinct area id so Recast's area-edge tessellation never merges a flat floor
	// and a stair/ramp into one warped polygon (keeps stair foot/lip edges crisp).
	for (int iz = 0; iz < pCHF->height; ++iz)
	{
		for (int ix = 0; ix < pCHF->width; ++ix)
		{
			const rcCompactCell& cell = pCHF->cells[ix + iz * pCHF->width];
			for (int i = int(cell.index), ni = int(cell.index + cell.count); i < ni; ++i)
			{
				if (pCHF->areas[i] == RC_NULL_AREA)
					continue;
				const bool bInputSlope = pCHF->areas[i] == kRawAreaSlope;
				const rcCompactSpan& span = pCHF->spans[i];
				pCHF->areas[i] = span.h < kStandClearanceCells ? kNavV2AreaCrouch
					: (bInputSlope ? kNavV2AreaSlope : kNavV2AreaStand);
			}
		}
	}

	if (!tCtx.m_sStageDir.empty())
		NavStage::WriteSpans(NavStage::TileFile(tCtx.m_sStageDir, "preclip", iTx, iTy), *pCHF);
	NavV2ErodeWalls(*pCHF, *pHF, cfg.walkableRadius);
	NavV2ErodeCeilings(*pCHF, *pHF, cfg.walkableRadius);
	if (!tCtx.m_sStageDir.empty())
		NavStage::WriteSpans(NavStage::TileFile(tCtx.m_sStageDir, "postclip", iTx, iTy), *pCHF);

	rcFreeHeightField(pHF);
	pHF = nullptr;
	rcBuildDistanceField(&ctx, *pCHF);
	if (!rcBuildRegions(&ctx, *pCHF, cfg.borderSize, cfg.minRegionArea, cfg.mergeRegionArea))
	{
		rcFreeCompactHeightfield(pCHF);
		return;
	}

	rcContourSet* pCSet = rcAllocContourSet();
	if (!pCSet)
	{
		rcFreeCompactHeightfield(pCHF);
		return;
	}
	if (!rcBuildContours(&ctx, *pCHF, cfg.maxSimplificationError, cfg.maxEdgeLen, *pCSet,
		RC_CONTOUR_TESS_WALL_EDGES | RC_CONTOUR_TESS_AREA_EDGES))
	{
		rcFreeCompactHeightfield(pCHF);
		rcFreeContourSet(pCSet);
		return;
	}

	rcPolyMesh* pMesh = rcAllocPolyMesh();
	if (!pMesh)
	{
		rcFreeCompactHeightfield(pCHF);
		rcFreeContourSet(pCSet);
		return;
	}
	if (!rcBuildPolyMesh(&ctx, *pCSet, cfg.maxVertsPerPoly, *pMesh))
	{
		rcFreeCompactHeightfield(pCHF);
		rcFreeContourSet(pCSet);
		rcFreePolyMesh(pMesh);
		return;
	}

	rcPolyMeshDetail* pDetail = rcAllocPolyMeshDetail();
	if (!pDetail)
	{
		rcFreeCompactHeightfield(pCHF);
		rcFreeContourSet(pCSet);
		rcFreePolyMesh(pMesh);
		return;
	}
	if (!rcBuildPolyMeshDetail(&ctx, *pMesh, *pCHF, cfg.detailSampleDist, cfg.detailSampleMaxError, *pDetail))
	{
		rcFreeCompactHeightfield(pCHF);
		rcFreeContourSet(pCSet);
		rcFreePolyMesh(pMesh);
		rcFreePolyMeshDetail(pDetail);
		return;
	}

	vOutTris.reserve(size_t(pDetail->ntris));
	for (int pi = 0; pi < pMesh->npolys; ++pi)
	{
		unsigned char area = pMesh->areas[pi];
		if (area == RC_NULL_AREA)
			continue;
		if (area != kNavV2AreaStand && area != kNavV2AreaCrouch && area != kNavV2AreaSlope)
			area = kNavV2AreaStand;
		const unsigned int uVertBase = pDetail->meshes[pi * 4 + 0];
		const unsigned int uTriStart = pDetail->meshes[pi * 4 + 2];
		const unsigned int uTriCount = pDetail->meshes[pi * 4 + 3];
		for (unsigned int t = 0; t < uTriCount; ++t)
		{
			const unsigned int uT = (uTriStart + t) * 4;
			const unsigned int ia = uVertBase + pDetail->tris[uT + 0];
			const unsigned int ib = uVertBase + pDetail->tris[uT + 1];
			const unsigned int ic = uVertBase + pDetail->tris[uT + 2];
			const float* pa = &pDetail->verts[ia * 3];
			const float* pb = &pDetail->verts[ib * 3];
			const float* pc = &pDetail->verts[ic * 3];
			NavV2Tri_t tr;
			// Recast world (x, y_up, z_srcY) -> Source (x, y=z, z=y_up).
			tr.m_vA = { pa[0], pa[2], pa[1] };
			tr.m_vB = { pb[0], pb[2], pb[1] };
			tr.m_vC = { pc[0], pc[2], pc[1] };
			tr.m_iArea = area;
			if (TriAreaXY(tr) < 0.05f)
				continue;
			const Vector normal = (tr.m_vB - tr.m_vA).Cross(tr.m_vC - tr.m_vA);
			(void)normal;
			vOutTris.push_back(tr);
		}
	}

	rcFreeCompactHeightfield(pCHF);
	rcFreeContourSet(pCSet);
	rcFreePolyMesh(pMesh);
	rcFreePolyMeshDetail(pDetail);
}

bool CNavEngineV2::StartBakeFromGeometry()
{
	if (!m_bMapBoundsValid)
	{
		m_vMapMins = { m_vLastOrigin.x - 4096.f, m_vLastOrigin.y - 4096.f, m_vLastOrigin.z - 1024.f };
		m_vMapMaxs = { m_vLastOrigin.x + 4096.f, m_vLastOrigin.y + 4096.f, m_vLastOrigin.z + 1024.f };
		m_bMapBoundsValid = true;
	}
	m_bGeoExtracted = true;

	NavV2Geo::Mesh_t tGeo;
	NavV2Geo::Stats_t tStats;
	const auto tGeoStart = std::chrono::steady_clock::now();
	NavV2Geo::Extract(m_vMapMins, m_vMapMaxs, tGeo, tStats);
	// Accepted static entity brushes are appended after world brushes by Extract.
	// Reuse their exact bounds; fallback panes are appended only afterward below.
	std::vector<Pane_t> vStaticSolids;
	const size_t uEntityBrushCount = size_t(std::max(tStats.m_iEntityBrushes, 0));
	if (uEntityBrushCount <= tGeo.m_vBrushes.size())
	{
		for (size_t i = tGeo.m_vBrushes.size() - uEntityBrushCount; i < tGeo.m_vBrushes.size(); ++i)
			vStaticSolids.push_back({ tGeo.m_vBrushes[i].m_vMins, tGeo.m_vBrushes[i].m_vMaxs });
	}
	// Bake stationary unnamed prop_dynamic collision meshes. Maps use them for
	// large concave fixtures (rocket silos, machinery interiors) whose walkable
	// floors are not in the BSP world mesh; their entity AABBs must also not be
	// treated as solid cuts later.
	{
		std::vector<NavV2StaticDynamicProp_t> vBaked;
		try
		{
			if (I::ModelLoader && I::ModelInfoClient && I::PhysicsCollision)
			{
				const auto infos = NavV2Geo::ParseStaticDynamicProps(I::EngineClient ? I::EngineClient->GetMapEntitiesString() : nullptr);
				for (const auto& info : g_vStaticDynamicProps)
				{
					const model_t* pModel = I::ModelLoader->FindModel(info.m_sModel.c_str());
					vcollide_t* pVC = pModel ? I::ModelInfoClient->GetVCollide(pModel) : nullptr;
					if (!pModel)
						continue;
					if (!pVC || !pVC->solids || pVC->solidCount <= 0)
						continue;
					matrix3x4 mat{};
					QAngle ang{};
					for (const auto& cand : infos)
						if (cand.m_sModel == info.m_sModel && cand.m_vOrigin.DistToSqr(info.m_vOrigin) < 1.f)
							ang = cand.m_vAngles;
					Math::AngleMatrix(ang, mat, true);
					mat[0][3] = info.m_vOrigin.x; mat[1][3] = info.m_vOrigin.y; mat[2][3] = info.m_vOrigin.z;
					bool bAdded = false;
					for (unsigned short sidx = 0; sidx < pVC->solidCount; ++sidx)
					{
						CPhysCollide* pSolid = pVC->solids[sidx];
						if (!pSolid)
							continue;
						Vec3* pVerts = nullptr;
						const int iVerts = I::PhysicsCollision->CreateDebugMesh(pSolid, &pVerts);
						if (iVerts <= 0 || !pVerts)
							continue;
						bAdded = true;
						for (int v = 0; v + 2 < iVerts; v += 3)
						{
							const Vector a = NavV2Geo::TransformPoint(mat, pVerts[v]);
							const Vector b = NavV2Geo::TransformPoint(mat, pVerts[v + 1]);
							const Vector c = NavV2Geo::TransformPoint(mat, pVerts[v + 2]);
							if (!std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z)
								|| !std::isfinite(b.x) || !std::isfinite(b.y) || !std::isfinite(b.z)
								|| !std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.z))
								continue;
							tGeo.AddTriangle(a, c, b);
							NavV2Geo::CountNormal(a, c, b, tStats.m_iPropUp, tStats.m_iPropDown);
							tStats.m_iStaticPropVerts += 3;
						}
						I::PhysicsCollision->DestroyDebugMesh(iVerts, pVerts);
					}
					if (bAdded)
						vBaked.push_back(info);
				}
			}
		}
		catch (...) {}
		if (!vBaked.empty())
			g_vStaticDynamicProps = std::move(vBaked);
	}
	// Static solid brush entities are baked into the base mesh but invisible to
	// engine world traces. Their world AABBs came from the brush suffix above.
	// The pane heuristic is a fallback when exact BSP brush geometry is incomplete;
	// it would otherwise fill door/window openings inside frame models.
	if (tStats.m_iBspLoaded && tStats.m_iBspMisses == 0)
	{
		m_vPanes.clear();
	}
	else
	{
		for (const auto& [lo, hi] : m_vPanes)
		{
			// Expand the side planes by half a cell for the column-centre test.
			constexpr float pad = kCellSize * 0.5f - 0.06f;
			NavV2Geo::Brush_t pane;
			pane.m_vMins = lo;
			pane.m_vMaxs = hi;
			pane.m_vPlanes = { { -1,0,0,-lo.x + pad }, { 1,0,0,hi.x + pad },
				{ 0,-1,0,-lo.y + pad }, { 0,1,0,hi.y + pad }, { 0,0,-1,-lo.z }, { 0,0,1,hi.z } };
			tGeo.m_vBrushes.push_back(std::move(pane));
		}
	}
	const auto& sStageDir = m_sStageDir;
	if (!sStageDir.empty())
	{
		NavStage::WriteMeshTriangles(NavStage::File(sStageDir, "extract_tris.bin"), tGeo);
		std::vector<NavStage::Box_t> vBoxes;
		const size_t uPanes = m_vPanes.size();
		const size_t uTotal = tGeo.m_vBrushes.size();
		const size_t uPaneBase = uTotal >= uPanes ? uTotal - uPanes : 0;
		const size_t uEntityBase = uPaneBase >= uEntityBrushCount ? uPaneBase - uEntityBrushCount : 0;
		for (size_t i = 0; i < uTotal; ++i)
		{
			const auto& br = tGeo.m_vBrushes[i];
			NavStage::Box_t b{};
			b.mins[0]=br.m_vMins.x; b.mins[1]=br.m_vMins.y; b.mins[2]=br.m_vMins.z;
			b.maxs[0]=br.m_vMaxs.x; b.maxs[1]=br.m_vMaxs.y; b.maxs[2]=br.m_vMaxs.z;
			b.kind = i >= uPaneBase ? 2u : (i >= uEntityBase ? 1u : 0u);
			vBoxes.push_back(b);
		}
		NavStage::Write(NavStage::File(sStageDir, "brushes.bin"), "NVB1", vBoxes);
		std::ofstream ent(NavStage::File(sStageDir, "entities.txt"), std::ios::trunc);
		if (ent && I::EngineClient)
		{
			auto tMapEntities = NavV2Geo::ParseMapBrushEntities(I::EngineClient->GetMapEntitiesString());
			std::vector<int> vModels;
			for (const auto& [id, info] : tMapEntities) vModels.push_back(id);
			std::sort(vModels.begin(), vModels.end());
			for (int id : vModels)
			{
				const auto& info = tMapEntities.at(id);
				const bool bStaticClass = info.m_sClass == "func_brush" ? info.m_iSolidity == 2
					: (info.m_sClass == "func_conveyor" || info.m_sClass == "func_breakable" || info.m_sClass == "func_wall");
				const bool bKeep = bStaticClass && info.m_sParent.empty() && !info.m_bStartDisabled;
				ent << std::format("model={} class={} candidate={} keep={} solidity={} parent={} startdisabled={} origin={:.1f},{:.1f},{:.1f} angles={:.1f},{:.1f},{:.1f}\n",
					id, info.m_sClass, bStaticClass ? 1 : 0, bKeep ? 1 : 0, info.m_iSolidity,
					info.m_sParent.empty() ? "-" : info.m_sParent, info.m_bStartDisabled ? 1 : 0,
					info.m_vOrigin.x, info.m_vOrigin.y, info.m_vOrigin.z,
					info.m_vAngles.x, info.m_vAngles.y, info.m_vAngles.z);
			}
		}
	}
	m_flGeoMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tGeoStart).count();
	m_iGeoInputTris = int(tGeo.m_vIdx.size() / 3);
	m_iInputBrushUp = tStats.m_iBrushUp;
	m_iInputBrushDown = tStats.m_iBrushDown;
	m_iInputDispUp = tStats.m_iDispUp;
	m_iInputDispDown = tStats.m_iDispDown;
	m_iInputPropUp = tStats.m_iPropUp;
	m_iInputPropDown = tStats.m_iPropDown;

	try
	{
		std::ofstream f = OpenNavDiagFile("navv2_geo.txt", true);
		if (f)
		{
			for (const auto& [lo, hi] : m_vPanes)
				f << std::format("pane=[{},{},{}]..[{},{},{}]\n", lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
			f << std::format("map={} bounds=[{:.0f},{:.0f},{:.0f}]..[{:.0f},{:.0f},{:.0f}] brushes={} faces={} brushTris={} bsp={} bspModels={} bspMisses={} entBrushes={} entBrushTris={} dispChunks={} dispVerts={} props={} propVerts={} dispRejected={} totalVerts={} totalTris={} ms={:.2f} (brush={:.2f} disp={:.2f} prop={:.2f}) upDown(brush={}/{},disp={}/{},prop={}/{})\n",
				m_sMapStem, m_vMapMins.x, m_vMapMins.y, m_vMapMins.z, m_vMapMaxs.x, m_vMapMaxs.y, m_vMapMaxs.z,
				tStats.m_iBrushes, tStats.m_iBrushFaces, tStats.m_iBrushTris, tStats.m_iBspLoaded, tStats.m_iBspModels,
				tStats.m_iBspMisses, tStats.m_iEntityBrushes, tStats.m_iEntityBrushTris, tStats.m_iDispChunks, tStats.m_iDispVerts,
				tStats.m_iStaticProps, tStats.m_iStaticPropVerts, tStats.m_iDispRejected, tStats.m_iTotalVerts, tStats.m_iTotalTris, m_flGeoMs,
				tStats.m_flBrushMs, tStats.m_flDispMs, tStats.m_flPropMs,
				tStats.m_iBrushUp, tStats.m_iBrushDown, tStats.m_iDispUp, tStats.m_iDispDown, tStats.m_iPropUp, tStats.m_iPropDown);
			if (!tStats.m_sBspDiag.empty())
				f << std::format("bspDiag={}\n", tStats.m_sBspDiag);
		}
	}
	catch (...) {}

	if (m_iGeoInputTris <= 0)
		return false;

	// Geometry bounds.
	Vector vGeoMin = { FLT_MAX, FLT_MAX, FLT_MAX };
	Vector vGeoMax = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
	for (const auto& v : tGeo.m_vVerts)
	{
		vGeoMin.x = std::min(vGeoMin.x, v.x);
		vGeoMin.y = std::min(vGeoMin.y, v.y);
		vGeoMin.z = std::min(vGeoMin.z, v.z);
		vGeoMax.x = std::max(vGeoMax.x, v.x);
		vGeoMax.y = std::max(vGeoMax.y, v.y);
		vGeoMax.z = std::max(vGeoMax.z, v.z);
	}
	m_vGeoMins = vGeoMin;
	m_vGeoMaxs = vGeoMax;

	m_iMinTx = int(std::floor(vGeoMin.x / kTileWorld));
	m_iMinTy = int(std::floor(vGeoMin.y / kTileWorld));
	const int iMaxTx = int(std::floor(vGeoMax.x / kTileWorld));
	const int iMaxTy = int(std::floor(vGeoMax.y / kTileWorld));
	m_iTileCountX = std::max(1, iMaxTx - m_iMinTx + 1);
	m_iTileCountY = std::max(1, iMaxTy - m_iMinTy + 1);
	m_flGridMinX = float(m_iMinTx) * kTileWorld;
	m_flGridMinY = float(m_iMinTy) * kTileWorld;
	const size_t uTileCount = size_t(m_iTileCountX) * size_t(m_iTileCountY);
	if (uTileCount > 8192 || m_iGeoInputTris > 2000000)
		return false;

	auto pCtx = std::make_shared<BakeContext>();
	pCtx->m_sStageDir = sStageDir;
	pCtx->m_vStaticSolids = std::move(vStaticSolids);
	// +1 cell absorbs heightfield quantisation: real 18 hu steps can occupy 20 hu
	// in the 2 hu voxel grid and must stay native walkable Recast connections.
	pCtx->walkClimb = int(std::ceil(m_flStepHeight / kCellHeight)) + 1;
	pCtx->m_iMinTx = m_iMinTx;
	pCtx->m_iMinTy = m_iMinTy;
	pCtx->m_iCountX = m_iTileCountX;
	pCtx->m_iCountY = m_iTileCountY;
	pCtx->m_flYMin = vGeoMin.z - 64.f;
	pCtx->m_flYMax = vGeoMax.z + 256.f;
	pCtx->m_tStart = std::chrono::steady_clock::now();

	const size_t uN = size_t(m_iGeoInputTris);
	pCtx->m_vRecastVerts.resize(uN * 9);
	std::vector<int> vMarkIdx(uN * 3);
	for (size_t i = 0; i < uN; ++i)
	{
		const uint32_t uI = tGeo.m_vIdx[i * 3 + 0];
		const uint32_t uJ = tGeo.m_vIdx[i * 3 + 2]; // swap (b,c) after Z-up -> Y-up reflection
		const uint32_t uK = tGeo.m_vIdx[i * 3 + 1];
		const Vector& a = tGeo.m_vVerts[uI];
		const Vector& b = tGeo.m_vVerts[uJ];
		const Vector& c = tGeo.m_vVerts[uK];
		float* p = &pCtx->m_vRecastVerts[i * 9];
		*p++ = a.x; *p++ = a.z; *p++ = a.y;
		*p++ = b.x; *p++ = b.z; *p++ = b.y;
		*p++ = c.x; *p++ = c.z; *p++ = c.y;
		vMarkIdx[i * 3 + 0] = int(i * 3 + 0);
		vMarkIdx[i * 3 + 1] = int(i * 3 + 1);
		vMarkIdx[i * 3 + 2] = int(i * 3 + 2);
	}
	pCtx->m_vRecastAreas.assign(uN, RC_NULL_AREA);
	rcContext tCtx(false);
	rcMarkWalkableTriangles(&tCtx, kWalkableSlope, pCtx->m_vRecastVerts.data(), int(uN * 3), vMarkIdx.data(), int(uN), pCtx->m_vRecastAreas.data());
	if (tGeo.m_vUnwalkable.size() == uN)
	{
		for (size_t i = 0; i < uN; ++i)
			if (tGeo.m_vUnwalkable[i])
				pCtx->m_vRecastAreas[i] = RC_NULL_AREA;
	}
	// Mark real sloped input triangles (>12 deg from horizontal) with a stable raw
	// area id so ramp/corridor slope tagging never alternates on height quantisation.
	constexpr float kFlatCos12 = 0.9781476f;
	for (size_t i = 0; i < uN; ++i)
	{
		if (pCtx->m_vRecastAreas[i] == RC_NULL_AREA)
			continue;
		const float* p = &pCtx->m_vRecastVerts[i * 9];
		const float ux = p[3] - p[0], uy = p[4] - p[1], uz = p[5] - p[2];
		const float vx = p[6] - p[0], vy = p[7] - p[1], vz = p[8] - p[2];
		const float nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
		const float flLen = std::sqrt(nx * nx + ny * ny + nz * nz);
		if (flLen > 1e-6f && ny / flLen < kFlatCos12)
			pCtx->m_vRecastAreas[i] = kRawAreaSlope;
	}
	m_iWalkableInputTris = 0;
	for (uint8_t a : pCtx->m_vRecastAreas)
		if (a != RC_NULL_AREA)
			m_iWalkableInputTris++;
	if (!sStageDir.empty())
		NavStage::WriteWalkable(NavStage::File(sStageDir, "walkable.bin"), pCtx->m_vRecastVerts, pCtx->m_vRecastAreas);

	// Bucket input triangles into tiles (expanded by border overlap).
	pCtx->m_vTileInputs.resize(uTileCount);
	pCtx->m_vTileTris.resize(uTileCount);
	pCtx->m_vTileInputCounts.assign(uTileCount, 0);
	pCtx->m_vTileTx.resize(uTileCount);
	pCtx->m_vTileTy.resize(uTileCount);
	for (int ty = 0; ty < m_iTileCountY; ++ty)
		for (int tx = 0; tx < m_iTileCountX; ++tx)
		{
			const size_t idx = size_t(ty) * size_t(m_iTileCountX) + size_t(tx);
			pCtx->m_vTileTx[idx] = m_iMinTx + tx;
			pCtx->m_vTileTy[idx] = m_iMinTy + ty;
		}
	const float flPad = float(kBorder) * kCellSize;
	for (size_t i = 0; i < uN; ++i)
	{
		const float* p = &pCtx->m_vRecastVerts[i * 9];
		const float flMinX = std::min({ p[0], p[3], p[6] });
		const float flMaxX = std::max({ p[0], p[3], p[6] });
		const float flMinZ = std::min({ p[2], p[5], p[8] });
		const float flMaxZ = std::max({ p[2], p[5], p[8] });
		int tx0 = int(std::floor((flMinX - flPad) / kTileWorld)) - 1;
		int tx1 = int(std::floor((flMaxX + flPad) / kTileWorld)) + 1;
		int ty0 = int(std::floor((flMinZ - flPad) / kTileWorld)) - 1;
		int ty1 = int(std::floor((flMaxZ + flPad) / kTileWorld)) + 1;
		tx0 = std::max(tx0, m_iMinTx);
		tx1 = std::min(tx1, iMaxTx);
		ty0 = std::max(ty0, m_iMinTy);
		ty1 = std::min(ty1, iMaxTy);
		for (int ty = ty0; ty <= ty1; ++ty)
		{
			const float flTileMinZ = float(ty) * kTileWorld - flPad;
			const float flTileMaxZ = float(ty + 1) * kTileWorld + flPad;
			if (flMaxZ < flTileMinZ || flMinZ > flTileMaxZ)
				continue;
			for (int tx = tx0; tx <= tx1; ++tx)
			{
				const float flTileMinX = float(tx) * kTileWorld - flPad;
				const float flTileMaxX = float(tx + 1) * kTileWorld + flPad;
				if (flMaxX < flTileMinX || flMinX > flTileMaxX)
					continue;
				const size_t idx = size_t(ty - m_iMinTy) * size_t(m_iTileCountX) + size_t(tx - m_iMinTx);
				pCtx->m_vTileInputs[idx].push_back(int(i));
			}
		}
	}

	// Bucket convex solid brushes into tiles (expanded by border overlap).
	pCtx->m_vBrushes = std::move(tGeo.m_vBrushes);
	pCtx->m_vTileBrushes.resize(uTileCount);
	for (size_t bi = 0; bi < pCtx->m_vBrushes.size(); ++bi)
	{
		const auto& br = pCtx->m_vBrushes[bi];
		const float flMinX = br.m_vMins.x, flMaxX = br.m_vMaxs.x;
		const float flMinZ = br.m_vMins.y, flMaxZ = br.m_vMaxs.y; // Recast z = Source Y
		int tx0 = int(std::floor((flMinX - flPad) / kTileWorld)) - 1;
		int tx1 = int(std::floor((flMaxX + flPad) / kTileWorld)) + 1;
		int ty0 = int(std::floor((flMinZ - flPad) / kTileWorld)) - 1;
		int ty1 = int(std::floor((flMaxZ + flPad) / kTileWorld)) + 1;
		tx0 = std::max(tx0, m_iMinTx);
		tx1 = std::min(tx1, iMaxTx);
		ty0 = std::max(ty0, m_iMinTy);
		ty1 = std::min(ty1, iMaxTy);
		for (int ty = ty0; ty <= ty1; ++ty)
		{
			const float flTileMinZ = float(ty) * kTileWorld - flPad;
			const float flTileMaxZ = float(ty + 1) * kTileWorld + flPad;
			if (flMaxZ < flTileMinZ || flMinZ > flTileMaxZ)
				continue;
			for (int tx = tx0; tx <= tx1; ++tx)
			{
				const float flTileMinX = float(tx) * kTileWorld - flPad;
				const float flTileMaxX = float(tx + 1) * kTileWorld + flPad;
				if (flMaxX < flTileMinX || flMinX > flTileMaxX)
					continue;
				const size_t idx = size_t(ty - m_iMinTy) * size_t(m_iTileCountX) + size_t(tx - m_iMinTx);
				pCtx->m_vTileBrushes[idx].push_back(int(bi));
			}
		}
	}

	m_pBake = pCtx;
	const unsigned int uHW = std::thread::hardware_concurrency();
	const unsigned int uThreads = std::clamp(uHW > 2 ? uHW - 1 : (uHW ? uHW : 1u), 1u, 8u);
	m_vBakeThreads.reserve(uThreads);
	for (unsigned int i = 0; i < uThreads; ++i)
		m_vBakeThreads.emplace_back([pCtx]() { BakeWorker(pCtx); });
	return true;
}

void CNavEngineV2::OnBakeComplete()
{
	if (!m_pBake)
		return;
	JoinBakeThreads();
	auto pCtx = m_pBake;
	m_flBakeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - pCtx->m_tStart).count();
	const uint64_t uVoidStripped = pCtx->m_uVoidStripped.load(std::memory_order_relaxed);
	m_vTiles.clear();
	m_vTiles.reserve(pCtx->m_vTileTx.size());
	int iTotalTris = 0;
	for (size_t i = 0; i < pCtx->m_vTileTx.size(); ++i)
	{
		NavV2Tile_t tile;
		tile.m_iTx = pCtx->m_vTileTx[i];
		tile.m_iTy = pCtx->m_vTileTy[i];
		tile.m_vTris = std::move(pCtx->m_vTileTris[i]);
		iTotalTris += int(tile.m_vTris.size());
		if (!tile.m_vTris.empty())
			m_vTiles.push_back(std::move(tile));
	}
	m_iBakedTiles = int(m_vTiles.size());
	m_bGeoExtracted = true;
	const auto& sStageDir = m_sStageDir;
	if (!sStageDir.empty())
		NavStage::WriteTileTriangles(NavStage::File(sStageDir, "baked.bin"), m_vTiles);
	FinalizeTiles(true);
	const bool bSaved = SaveCache();
	m_pBake.reset();
	SDK::Output("NavEngineV2", std::format("Recast bake ready: map={} tiles={} tris={} nodes={} links={} (drop={}) comps={} kept={} anchors={} voidStripped={} bake={:.1f}ms finalize={:.1f}ms saved={}",
		m_sMapStem, m_vTiles.size(), iTotalTris, m_uNodeCount, m_vLinks.size(), m_iKeptDrops, m_uComponentCount, m_uKeptComponents,
		m_vAnchors.size(), uVoidStripped, m_flBakeMs, m_flFinalizeMs, bSaved ? 1 : 0).c_str(),
		{ 120, 200, 255 }, OUTPUT_CONSOLE | OUTPUT_DEBUG);
	WriteDiag("ready");
}
