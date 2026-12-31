void CNavEngineV2::ParseHazards(const std::string& sEntities, const std::string&)
{
	m_vStaticHazards.clear();
	m_pNodeHazardCosts.reset();
	++m_uHazardCostRevision;
	if (sEntities.empty())
	{
		UpdateHardHazardRevision();
		return;
	}
	struct HurtRaw_t
	{
		Vector m_vMins{}, m_vMaxs{};
		float m_flDamage = 0.f;
		std::string m_sFilter;
	};
	auto fBoundsForModel = [](const std::string& sModel, const Vector& vOrigin, const Vector& vAngles, Vector& vMins, Vector& vMaxs) -> bool
	{
		if (sModel.empty() || !I::ModelLoader || !I::ModelInfoClient)
			return false;
		const auto* model = I::ModelLoader->FindModel(sModel.c_str());
		if (!model)
			return false;
		Vector lo{}, hi{};
		I::ModelInfoClient->GetModelBounds(model, lo, hi);
		if (!std::isfinite(lo.x) || !std::isfinite(lo.y) || !std::isfinite(lo.z)
			|| !std::isfinite(hi.x) || !std::isfinite(hi.y) || !std::isfinite(hi.z)
			|| hi.x <= lo.x + 0.1f || hi.y <= lo.y + 0.1f || hi.z <= lo.z + 0.1f)
			return false;
		matrix3x4 mat{};
		Math::AngleMatrix(vAngles, mat, true);
		mat[0][3] = vOrigin.x; mat[1][3] = vOrigin.y; mat[2][3] = vOrigin.z;
		vMins = { FLT_MAX, FLT_MAX, FLT_MAX };
		vMaxs = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
		for (int c = 0; c < 8; ++c)
		{
			const Vector local = { (c & 1) ? hi.x : lo.x, (c & 2) ? hi.y : lo.y, (c & 4) ? hi.z : lo.z };
			const Vector p = {
				mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
				mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
				mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
			};
			if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
				return false;
			vMins.x = std::min(vMins.x, p.x); vMins.y = std::min(vMins.y, p.y); vMins.z = std::min(vMins.z, p.z);
			vMaxs.x = std::max(vMaxs.x, p.x); vMaxs.y = std::max(vMaxs.y, p.y); vMaxs.z = std::max(vMaxs.z, p.z);
		}
		return true;
	};
	std::unordered_map<std::string, int> mFilterTeam;
	std::vector<HurtRaw_t> vHurts;
	size_t uPos = 0;
	std::string sTok;
	while (NextToken(sEntities, uPos, sTok))
	{
		if (sTok != "{")
			continue;
		std::string sClass, sModel, sOrigin, sAngles, sDamage, sFilterName, sTargetName, sTeamNum, sStartDisabled;
		while (NextToken(sEntities, uPos, sTok))
		{
			if (sTok == "}")
				break;
			const std::string sKey = sTok;
			std::string sVal;
			if (!NextToken(sEntities, uPos, sVal))
				break;
			if (sKey == "classname") sClass = sVal;
			else if (sKey == "model") sModel = sVal;
			else if (sKey == "origin") sOrigin = sVal;
			else if (sKey == "angles") sAngles = sVal;
			else if (sKey == "damage" || sKey == "Damage") sDamage = sVal;
			else if (sKey == "filtername") sFilterName = sVal;
			else if (sKey == "targetname") sTargetName = sVal;
			else if (sKey == "TeamNum" || sKey == "teamnum") sTeamNum = sVal;
			else if (sKey == "StartDisabled" || sKey == "startdisabled") sStartDisabled = sVal;
		}
		if (sClass.empty())
			continue;
		if (sClass == "filter_activator_tfteam")
		{
			mFilterTeam[sTargetName] = sTeamNum.empty() ? 0 : std::atoi(sTeamNum.c_str());
			continue;
		}
		if (sClass != "trigger_hurt")
			continue;
		if (!sStartDisabled.empty() && std::atoi(sStartDisabled.c_str()) != 0)
			continue;
		const float flDamage = sDamage.empty() ? 0.f : std::strtof(sDamage.c_str(), nullptr);
		if (!(flDamage > 0.f) || !std::isfinite(flDamage))
			continue;
		Vector vOrigin{};
		if (!sOrigin.empty())
			sscanf_s(sOrigin.c_str(), "%f %f %f", &vOrigin.x, &vOrigin.y, &vOrigin.z);
		Vector vAngles{};
		if (!sAngles.empty())
			sscanf_s(sAngles.c_str(), "%f %f %f", &vAngles.x, &vAngles.y, &vAngles.z);
		Vector vMins{}, vMaxs{};
		if (!fBoundsForModel(sModel, vOrigin, vAngles, vMins, vMaxs))
			continue;
		HurtRaw_t raw;
		raw.m_vMins = vMins; raw.m_vMaxs = vMaxs;
		raw.m_flDamage = flDamage;
		raw.m_sFilter = sFilterName;
		vHurts.push_back(std::move(raw));
	}
	for (const auto& raw : vHurts)
	{
		NavV2HazardBox_t box;
		box.m_vMins = raw.m_vMins - Vector(24.f, 24.f, 2.f);
		box.m_vMaxs = raw.m_vMaxs + Vector(24.f, 24.f, 2.f);
		box.m_flCost = raw.m_flDamage >= 75.f
			? std::numeric_limits<float>::infinity()
			: std::clamp(raw.m_flDamage * 30.f, 150.f, 2000.f);
		int iTeam = 0;
		if (!raw.m_sFilter.empty())
		{
			const auto it = mFilterTeam.find(raw.m_sFilter);
			if (it != mFilterTeam.end())
				iTeam = it->second;
		}
		box.m_iTeamMask = iTeam == 2 ? (1 << 2) : iTeam == 3 ? (1 << 3) : ((1 << 2) | (1 << 3));
		m_vStaticHazards.push_back(box);
	}
	UpdateHardHazardRevision();
}

void CNavEngineV2::UpdateHardHazardRevision()
{
	if (m_vStaticHazards.empty() && m_vDynamicHazards.empty() && m_vHardHazardCanonical.empty())
		return;
	static thread_local std::vector<NavV2HazardBox_t> vHard;
	vHard.clear();
	auto fAdd = [&](const std::vector<NavV2HazardBox_t>& list)
	{
		for (const auto& box : list)
		{
			if (std::isfinite(box.m_flCost))
				continue;
			if (!std::isfinite(box.m_vMins.x) || !std::isfinite(box.m_vMins.y) || !std::isfinite(box.m_vMins.z)
				|| !std::isfinite(box.m_vMaxs.x) || !std::isfinite(box.m_vMaxs.y) || !std::isfinite(box.m_vMaxs.z))
				continue;
			vHard.push_back(box);
		}
	};
	fAdd(m_vStaticHazards);
	fAdd(m_vDynamicHazards);
	std::sort(vHard.begin(), vHard.end(), [](const NavV2HazardBox_t& a, const NavV2HazardBox_t& b)
	{
		if (a.m_vMins.x != b.m_vMins.x) return a.m_vMins.x < b.m_vMins.x;
		if (a.m_vMins.y != b.m_vMins.y) return a.m_vMins.y < b.m_vMins.y;
		if (a.m_vMins.z != b.m_vMins.z) return a.m_vMins.z < b.m_vMins.z;
		if (a.m_vMaxs.x != b.m_vMaxs.x) return a.m_vMaxs.x < b.m_vMaxs.x;
		if (a.m_vMaxs.y != b.m_vMaxs.y) return a.m_vMaxs.y < b.m_vMaxs.y;
		if (a.m_vMaxs.z != b.m_vMaxs.z) return a.m_vMaxs.z < b.m_vMaxs.z;
		return a.m_iTeamMask < b.m_iTeamMask;
	});
	const bool bSame = vHard.size() == m_vHardHazardCanonical.size()
		&& std::equal(vHard.begin(), vHard.end(), m_vHardHazardCanonical.begin(), [](const NavV2HazardBox_t& a, const NavV2HazardBox_t& b)
		{
			return a.m_vMins.x == b.m_vMins.x && a.m_vMins.y == b.m_vMins.y && a.m_vMins.z == b.m_vMins.z
				&& a.m_vMaxs.x == b.m_vMaxs.x && a.m_vMaxs.y == b.m_vMaxs.y && a.m_vMaxs.z == b.m_vMaxs.z
				&& a.m_iTeamMask == b.m_iTeamMask;
		});
	if (bSame)
		return;
	m_vHardHazardCanonical = std::move(vHard);
	++m_uHardHazardRevision;
}

void CNavEngineV2::RefreshDynamicHazards()
{
	if (F::Hazards.GetHazardMap().empty())
	{
		if (m_vDynamicHazards.empty())
			return;
		m_vDynamicHazards.clear();
		m_pNodeHazardCosts.reset();
		++m_uHazardCostRevision;
		UpdateHardHazardRevision();
		return;
	}
	static thread_local std::unordered_map<CNavArea*, float> mCosts;
	F::Hazards.SnapshotCosts(mCosts);
	if (mCosts.empty())
	{
		if (m_vDynamicHazards.empty())
			return;
		m_vDynamicHazards.clear();
		m_pNodeHazardCosts.reset();
		++m_uHazardCostRevision;
		UpdateHardHazardRevision();
		return;
	}
	static thread_local std::vector<NavV2HazardBox_t> vNext;
	vNext.clear();
	vNext.reserve(mCosts.size());
	for (const auto& [pArea, flCost] : mCosts)
	{
		if (!pArea || !(flCost > 0.f))
			continue;
		const float flMinX = std::min(pArea->m_vNwCorner.x, pArea->m_vSeCorner.x);
		const float flMaxX = std::max(pArea->m_vNwCorner.x, pArea->m_vSeCorner.x);
		const float flMinY = std::min(pArea->m_vNwCorner.y, pArea->m_vSeCorner.y);
		const float flMaxY = std::max(pArea->m_vNwCorner.y, pArea->m_vSeCorner.y);
		if (!std::isfinite(flMinX) || !std::isfinite(flMaxX) || !std::isfinite(flMinY) || !std::isfinite(flMaxY))
			continue;
		if (!std::isfinite(pArea->m_flMinZ) || !std::isfinite(pArea->m_flMaxZ))
			continue;
		NavV2HazardBox_t box;
		box.m_vMins = { flMinX, flMinY, pArea->m_flMinZ };
		box.m_vMaxs = { flMaxX, flMaxY, pArea->m_flMaxZ };
		box.m_flCost = flCost;
		box.m_iTeamMask = 0;
		vNext.push_back(box);
	}
	const bool bSame = vNext.size() == m_vDynamicHazards.size()
		&& std::equal(vNext.begin(), vNext.end(), m_vDynamicHazards.begin(),
			[](const NavV2HazardBox_t& a, const NavV2HazardBox_t& b)
			{
				return a.m_vMins.x == b.m_vMins.x && a.m_vMins.y == b.m_vMins.y && a.m_vMins.z == b.m_vMins.z
					&& a.m_vMaxs.x == b.m_vMaxs.x && a.m_vMaxs.y == b.m_vMaxs.y && a.m_vMaxs.z == b.m_vMaxs.z
					&& a.m_flCost == b.m_flCost && a.m_iTeamMask == b.m_iTeamMask;
			});
	if (bSame)
		return;
	m_vDynamicHazards.swap(vNext);
	m_pNodeHazardCosts.reset();
	++m_uHazardCostRevision;
	UpdateHardHazardRevision();
}

void CNavEngineV2::BuildLegacyNavFile(CNavFile& out)
{
	out.m_vAreas.clear();
	out.m_vPlaces.clear();
	out.m_vLadders.clear();
	out.m_vTailData.clear();
	const bool bTemporaryBase = m_cutGraph && m_uNodeCount && m_offsets.size() != size_t(m_uNodeCount) + 1;
	if (m_uNodeCount && m_offsets.size() != size_t(m_uNodeCount) + 1)
		EnsureBaseRouting();
	if (!m_uNodeCount || m_vNodeTile.size() < m_uNodeCount || m_offsets.size() < m_uNodeCount + 1)
	{
		if (bTemporaryBase) ReleaseBaseRouting();
		return;
	}
	std::vector<uint32_t> nodeToArea(m_uNodeCount, kNavV2NoNode);
	std::vector<uint32_t> areaNodes;
	areaNodes.reserve(m_uNodeCount);
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		if (n < m_vNodeKeep.size() && !m_vNodeKeep[n])
			continue;
		const uint32_t ti = m_vNodeTile[n], triI = m_vNodeTri[n];
		if (ti >= m_vTiles.size() || triI >= m_vTiles[ti].m_vTris.size())
			continue;
		nodeToArea[n] = uint32_t(areaNodes.size());
		areaNodes.push_back(n);
	}
	if (areaNodes.empty())
	{
		if (bTemporaryBase) ReleaseBaseRouting();
		return;
	}
	out.m_vAreas.resize(areaNodes.size());
	for (uint32_t ai = 0; ai < areaNodes.size(); ++ai)
	{
		const uint32_t n = areaNodes[ai];
		const auto& t = m_vTiles[m_vNodeTile[n]].m_vTris[m_vNodeTri[n]];
		const Vector& A = t.m_vA;
		const Vector& B = t.m_vB;
		const Vector& C = t.m_vC;
		const Vector normal = (B - A).Cross(C - A);
		const float nz = normal.z;
		auto planeZ = [&](float x, float y) -> float
		{
			if (std::fabs(nz) > 1e-5f)
				return A.z - (normal.x * (x - A.x) + normal.y * (y - A.y)) / nz;
			return (A.z + B.z + C.z) / 3.f;
		};
		const float minX = std::min({ A.x, B.x, C.x }), maxX = std::max({ A.x, B.x, C.x });
		const float minY = std::min({ A.y, B.y, C.y }), maxY = std::max({ A.y, B.y, C.y });
		CNavArea& area = out.m_vAreas[ai];
		area.m_uId = ai + 1;
		area.m_iAttributeFlags = t.m_iArea == kNavV2AreaCrouch ? NAV_MESH_CROUCH : 0;
		area.m_iTFAttributeFlags = 0;
		area.m_vNwCorner = { minX, minY, planeZ(minX, minY) };
		area.m_vSeCorner = { maxX, maxY, planeZ(maxX, maxY) };
		area.m_flNeZ = planeZ(maxX, minY);
		area.m_flSwZ = planeZ(minX, maxY);
		area.m_vCenter = (A + B + C) / 3.f;
		area.m_vCenter.z = planeZ(area.m_vCenter.x, area.m_vCenter.y);
		area.m_flMinZ = std::min({ A.z, B.z, C.z, area.m_vNwCorner.z, area.m_vSeCorner.z, area.m_flNeZ, area.m_flSwZ });
		area.m_flMaxZ = std::max({ A.z, B.z, C.z, area.m_vNwCorner.z, area.m_vSeCorner.z, area.m_flNeZ, area.m_flSwZ });
		area.m_flInvDxCorners = maxX - minX > 0.01f ? 1.f / (maxX - minX) : 0.f;
		area.m_flInvDyCorners = maxY - minY > 0.01f ? 1.f / (maxY - minY) : 0.f;
	}
	auto fNear = [&](const Vector& p, float flRadiusXY, float flRadiusZ) -> std::vector<uint32_t>
	{
		std::vector<uint32_t> outAreas;
		const float r2 = flRadiusXY * flRadiusXY;
		for (uint32_t ai = 0; ai < out.m_vAreas.size(); ++ai)
		{
			const auto& c = out.m_vAreas[ai].m_vCenter;
			const float dx = c.x - p.x, dy = c.y - p.y, dz = std::fabs(c.z - p.z);
			if (dx * dx + dy * dy <= r2 && dz <= flRadiusZ)
				outAreas.push_back(ai);
		}
		return outAreas;
	};
	auto fNearest = [&](const Vector& p, float flMaxDist) -> int
	{
		int iBest = -1;
		float flBest = flMaxDist * flMaxDist;
		for (uint32_t ai = 0; ai < out.m_vAreas.size(); ++ai)
		{
			const float flD = (out.m_vAreas[ai].m_vCenter - p).LengthSqr();
			if (flD < flBest) { flBest = flD; iBest = int(ai); }
		}
		return iBest;
	};
	for (const auto& sp : m_vTeamSpawns)
	{
		const uint32_t uFlag = sp.m_iValue == TF_TEAM_RED ? TF_NAV_SPAWN_ROOM_RED : sp.m_iValue == TF_TEAM_BLUE ? TF_NAV_SPAWN_ROOM_BLUE : TF_NAV_SPAWN_ROOM_ANY;
		for (uint32_t ai : fNear(sp.m_vPos, 360.f, 220.f))
			out.m_vAreas[ai].m_iTFAttributeFlags |= uFlag;
	}
	for (const auto& cp : m_vControlPoints)
		for (uint32_t ai : fNear(cp.m_vPos, 280.f, 180.f))
			out.m_vAreas[ai].m_iTFAttributeFlags |= TF_NAV_CONTROL_POINT;
	for (const auto& hp : m_vHealthPoints)
		if (const int ai = fNearest(hp.m_vPos, 256.f); ai >= 0)
			out.m_vAreas[size_t(ai)].m_iTFAttributeFlags |= TF_NAV_HAS_HEALTH;
	for (const auto& ap : m_vAmmoPoints)
		if (const int ai = fNearest(ap.m_vPos, 256.f); ai >= 0)
			out.m_vAreas[size_t(ai)].m_iTFAttributeFlags |= TF_NAV_HAS_AMMO;

	// Count outgoing arcs first so each area's connection vector is allocated
	// once at exact capacity instead of repeatedly growing during finalize.
	std::vector<uint32_t> vConnCount(out.m_vAreas.size(), 0);
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		const uint32_t uFrom = nodeToArea[n];
		if (uFrom == kNavV2NoNode)
			continue;
		for (uint32_t i = m_offsets[n]; i < m_offsets[n + 1]; ++i)
		{
			const auto& arc = m_arcs[i];
			if (arc.to >= m_uNodeCount)
				continue;
			const uint32_t uTo = nodeToArea[arc.to];
			if (uTo != kNavV2NoNode && uTo != uFrom)
				++vConnCount[uFrom];
		}
	}
	for (uint32_t ai = 0; ai < out.m_vAreas.size(); ++ai)
		if (vConnCount[ai])
			out.m_vAreas[ai].m_vConnections.reserve(vConnCount[ai]);

	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		const uint32_t uFrom = nodeToArea[n];
		if (uFrom == kNavV2NoNode)
			continue;
		CNavArea& from = out.m_vAreas[uFrom];
		for (uint32_t i = m_offsets[n]; i < m_offsets[n + 1]; ++i)
		{
			const auto& arc = m_arcs[i];
			if (arc.to >= m_uNodeCount)
				continue;
			const uint32_t uTo = nodeToArea[arc.to];
			if (uTo == kNavV2NoNode || uTo == uFrom)
				continue;
			CNavArea& to = out.m_vAreas[uTo];
			bool bDuplicate = false;
			for (const auto& existing : from.m_vConnections)
				if (existing.m_pArea == &to)
				{
					bDuplicate = true;
					break;
				}
			if (bDuplicate)
				continue;
			NavConnect_t conn{};
			conn.m_uId = to.m_uId;
			conn.m_pArea = &to;
			const Vector d = to.m_vCenter - from.m_vCenter;
			conn.m_iDir = static_cast<unsigned char>(std::fabs(d.x) > std::fabs(d.y) ? (d.x > 0.f ? 1 : 3) : (d.y > 0.f ? 2 : 0));
			from.m_vConnections.push_back(conn);
		}
	}
	out.m_sMapName = m_sMapName;
	out.m_bHasUnnamedAreas = false;
	out.m_bAnalyzed = true;
	out.m_bOK = true;
	out.RebuildSpatialIndex();
	if (bTemporaryBase) ReleaseBaseRouting();
}

void CNavEngineV2::CollectLiveAnchors()
{
	if (!I::ClientEntityList)
		return;
	const int iMax = std::min(I::ClientEntityList->GetHighestEntityIndex(), 4096);
	for (int i = 1; i <= iMax; ++i)
	{
		IClientEntity* pEnt = I::ClientEntityList->GetClientEntity(i);
		if (!pEnt || pEnt->IsDormant())
			continue;
		CBaseEntity* pBase = reinterpret_cast<CBaseEntity*>(pEnt);
		if (!pBase)
			continue;
		const auto eClass = pBase->GetClassID();
		if (eClass == ETFClassID::CTFPlayer)
		{
			CTFPlayer* pPlayer = reinterpret_cast<CTFPlayer*>(pBase);
			if (pPlayer->IsAlive() && (pPlayer->m_fFlags() & FL_ONGROUND))
				m_vAnchors.push_back({ pPlayer->GetAbsOrigin(), 1 });
		}
		else if (eClass == ETFClassID::CCaptureFlag || eClass == ETFClassID::CCaptureZone)
		{
			m_vAnchors.push_back({ pBase->GetAbsOrigin(), 3 });
		}
		else if (eClass == ETFClassID::CObjectSentrygun || eClass == ETFClassID::CObjectDispenser
			|| eClass == ETFClassID::CObjectTeleporter)
		{
			m_vAnchors.push_back({ pBase->GetAbsOrigin(), 1 });
		}
	}
}

void CNavEngineV2::PopulateScriptObstacleSubBounds()
{
	m_pBspPvs.reset();
	bool bNeedSubBounds = false;
	bool bNeedVis = false;
	for (const auto& ob : m_vScriptObstacles)
	{
		if (ob.m_bDoor)
			continue;
		if (ob.m_sModel.size() > 1 && ob.m_sModel[0] == '*')
			bNeedSubBounds = true;
		if (ob.m_bCanDisable)
			bNeedVis = true;
	}
	if ((!bNeedSubBounds && !bNeedVis) || !I::EngineClient)
		return;
	NavV2Geo::CBspBrushSource tBsp;
	if (!tBsp.Load(I::EngineClient->GetLevelName(), bNeedVis))
		return;
	if (bNeedVis)
	{
		auto pPvs = std::make_shared<NavV2Geo::BspPvs_t>();
		if (tBsp.BuildPvs(*pPvs))
			m_pBspPvs = std::move(pPvs);
	}
	if (!bNeedSubBounds)
		return;
	for (auto& ob : m_vScriptObstacles)
	{
		if (ob.m_bDoor || ob.m_sModel.size() <= 1 || ob.m_sModel[0] != '*')
			continue;
		const int iModel = std::atoi(ob.m_sModel.c_str() + 1);
		if (iModel <= 0)
			continue;
		std::vector<std::vector<Vector4D>> vBrushes;
		if (!tBsp.BuildModelBrushes(iModel, vBrushes) || vBrushes.size() <= 1)
			continue;
		ob.m_vLocalSubBounds.clear();
		for (const auto& vPlanes : vBrushes)
		{
			NavV2Geo::Mesh_t tTmp;
			NavV2Geo::Stats_t tStats{};
			Vector vLo{}, vHi{};
			NavV2Geo::AddBrushTriangles(vPlanes, tTmp, tStats, &vLo, &vHi);
			if (tTmp.m_vVerts.empty())
				continue;
			if (!std::isfinite(vLo.x) || !std::isfinite(vLo.y) || !std::isfinite(vLo.z)
				|| !std::isfinite(vHi.x) || !std::isfinite(vHi.y) || !std::isfinite(vHi.z))
				continue;
			if (vHi.x > vLo.x + 0.05f && vHi.y > vLo.y + 0.05f && vHi.z > vLo.z + 0.05f)
				ob.m_vLocalSubBounds.push_back({ vLo, vHi });
		}
	}
}

void CNavEngineV2::CollectAnchors(const std::string& sEntities, bool bIncludeLive)
{
	m_vAnchors.clear();
	m_vSpawns.clear();
	m_vTeamSpawns.clear();
	m_vControlPoints.clear();
	m_vHealthPoints.clear();
	m_vAmmoPoints.clear();
	m_vPanes.clear();
	m_vMoveLinearModels.clear();
	if (!sEntities.empty())
		ParseEntityAnchors(sEntities);
	ParseMapEvents(sEntities);
	PopulateScriptObstacleSubBounds();
	g_vStaticDynamicProps.clear();
	if (!sEntities.empty())
	{
		for (const auto& info : NavV2Geo::ParseStaticDynamicProps(sEntities.c_str()))
			g_vStaticDynamicProps.push_back({ info.m_sModel, info.m_vOrigin });
	}
	if (bIncludeLive)
		CollectLiveAnchors();
	// Deduplicate identical coordinates (keep max weight).
	std::sort(m_vAnchors.begin(), m_vAnchors.end(), [](const NavV2Anchor_t& a, const NavV2Anchor_t& b)
	{
		if (a.m_vPos.x != b.m_vPos.x) return a.m_vPos.x < b.m_vPos.x;
		if (a.m_vPos.y != b.m_vPos.y) return a.m_vPos.y < b.m_vPos.y;
		return a.m_vPos.z < b.m_vPos.z;
	});
	std::vector<NavV2Anchor_t> vOut;
	vOut.reserve(m_vAnchors.size());
	for (const auto& a : m_vAnchors)
	{
		if (!vOut.empty() && std::fabs(vOut.back().m_vPos.x - a.m_vPos.x) < 0.5f
			&& std::fabs(vOut.back().m_vPos.y - a.m_vPos.y) < 0.5f
			&& std::fabs(vOut.back().m_vPos.z - a.m_vPos.z) < 0.5f)
		{
			vOut.back().m_iWeight = std::max(vOut.back().m_iWeight, a.m_iWeight);
			continue;
		}
		vOut.push_back(a);
	}
	m_vAnchors.swap(vOut);
	// Drop bogus (0,0,0) origins from brush entities / dormant live objects.
	std::erase_if(m_vAnchors, [](const NavV2Anchor_t& a)
	{
		return std::fabs(a.m_vPos.x) < 1.f && std::fabs(a.m_vPos.y) < 1.f && std::fabs(a.m_vPos.z) < 1.f;
	});
	try
	{
		std::ofstream f = OpenNavDiagFile("navv2_anchors.txt", false);
		if (f)
		{
			for (const auto& a : m_vAnchors)
				f << std::format("{:.1f} {:.1f} {:.1f} {}\n", a.m_vPos.x, a.m_vPos.y, a.m_vPos.z, a.m_iWeight);
		}
	}
	catch (...) {}
}
