// -----------------------------------------------------------------------------
// Map start / cache
// -----------------------------------------------------------------------------
void CNavEngineV2::BeginMapLoad()
{
	std::string sEntities;
	{
		std::lock_guard<std::mutex> lock(m_tPendingMutex);
		if (m_bHasPendingEntities && (StemOf(m_sPendingMap) == m_sMapStem || m_sPendingMap.empty()))
		{
			sEntities = m_sPendingEntities;
			m_bHasPendingEntities = false;
		}
	}
	if (sEntities.empty() && I::EngineClient)
	{
		if (const char* szLive = I::EngineClient->GetMapEntitiesString(); szLive && *szLive)
			sEntities = szLive;
	}
	CollectAnchors(sEntities, true);
	ParseHazards(sEntities, m_sMapName);
	m_vDynamicHazards.clear();
	m_pNodeHazardCosts.reset();
	++m_uHazardCostRevision;
	// Never reuse a bake made without the same inline collision geometry.
	m_uParamsHash = ComputeParamsHash(m_flStepHeight);
	for (const auto& [lo, hi] : m_vPanes)
		for (int axis = 0; axis < 3; ++axis)
		{
			m_uParamsHash = HashCombine(m_uParamsHash, uint64_t(std::llround(lo[axis] * 32.f)));
			m_uParamsHash = HashCombine(m_uParamsHash, uint64_t(std::llround(hi[axis] * 32.f)));
		}

	const auto tStart = std::chrono::steady_clock::now();
	if (TryLoadCache())
	{
		const auto tAfterLoad = std::chrono::steady_clock::now();
		m_flCacheMs = std::chrono::duration<double, std::milli>(tAfterLoad - tStart).count();
		m_bCacheHit = true;
		FinalizeTiles(false);
		m_ePhase = EPhase::Ready;
		SDK::Output("NavEngineV2", std::format("cache hit: map={} tiles={} tris={} nodes={} links={} load={:.2f}ms finalize={:.2f}ms",
			m_sMapStem, m_vTiles.size(), m_uNodeCount, m_uNodeCount, m_vLinks.size(), m_flCacheMs, m_flFinalizeMs).c_str(),
			{ 120, 200, 255 }, OUTPUT_CONSOLE | OUTPUT_DEBUG);
		WriteDiag("cache_ready");
		return;
	}

	if (StartBakeFromGeometry())
	{
		m_ePhase = EPhase::Baking;
		SDK::Output("NavEngineV2", std::format("Recast bake started: map={} tiles={} ({}) inputTris={} walkable={} geo={:.1f}ms",
			m_sMapStem, m_iTileCountX * m_iTileCountY, std::format("{}x{}", m_iTileCountX, m_iTileCountY),
			m_iGeoInputTris, m_iWalkableInputTris, m_flGeoMs).c_str(),
			{ 120, 200, 255 }, OUTPUT_CONSOLE | OUTPUT_DEBUG);
		WriteDiag("bake_start");
	}
}

bool CNavEngineV2::TryLoadCache()
{
	if (m_sCachePath.empty())
		return false;
	std::error_code ec;
	if (!std::filesystem::is_regular_file(m_sCachePath, ec))
		return false;
	std::ifstream f(m_sCachePath, std::ios::binary);
	if (!f)
		return false;
	CacheHeader_t hdr = {};
	f.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
	if (!f || std::memcmp(hdr.m_szMagic, "NAVV2CA1", 8) != 0 || hdr.m_uVersion != kCacheVersion
		|| hdr.m_uHeaderSize != sizeof(CacheHeader_t))
		return false;
	if (hdr.m_uParamsHash != m_uParamsHash || hdr.m_uBspKey != m_uBspKey)
		return false;
	if (hdr.m_uTileCount > 8192 || hdr.m_uLinkCount > 200000 || hdr.m_uNodeCount > 4000000)
		return false;
	std::vector<NavV2Tile_t> vTiles;
	vTiles.reserve(hdr.m_uTileCount);
	uint64_t uSumNodes = 0;
	for (uint32_t ti = 0; ti < hdr.m_uTileCount; ++ti)
	{
		int32_t tx = 0, ty = 0;
		uint32_t uTris = 0;
		f.read(reinterpret_cast<char*>(&tx), sizeof(tx));
		f.read(reinterpret_cast<char*>(&ty), sizeof(ty));
		f.read(reinterpret_cast<char*>(&uTris), sizeof(uTris));
		if (!f || uTris > 100000)
			return false;
		NavV2Tile_t tile;
		tile.m_iTx = tx;
		tile.m_iTy = ty;
		tile.m_vTris.resize(uTris);
		for (uint32_t i = 0; i < uTris; ++i)
		{
			float a[9];
			uint8_t area = kNavV2AreaStand;
			f.read(reinterpret_cast<char*>(a), sizeof(a));
			f.read(reinterpret_cast<char*>(&area), sizeof(area));
			if (!f)
				return false;
			NavV2Tri_t& tr = tile.m_vTris[i];
			tr.m_vA = { a[0], a[1], a[2] };
			tr.m_vB = { a[3], a[4], a[5] };
			tr.m_vC = { a[6], a[7], a[8] };
			tr.m_iArea = area;
		}
		uSumNodes += uTris;
		vTiles.push_back(std::move(tile));
	}
	if (uSumNodes != hdr.m_uNodeCount)
		return false;
	m_iMinTx = hdr.m_iMinTx;
	m_iMinTy = hdr.m_iMinTy;
	m_iTileCountX = hdr.m_iCountX;
	m_iTileCountY = hdr.m_iCountY;
	m_flGridMinX = float(m_iMinTx) * kTileWorld;
	m_flGridMinY = float(m_iMinTy) * kTileWorld;
	std::vector<NavV2Link_t> vLinks;
	vLinks.reserve(hdr.m_uLinkCount);
	for (uint32_t i = 0; i < hdr.m_uLinkCount; ++i)
	{
		NavV2Link_t l;
		uint32_t type = 0;
		float a[3], b[3];
		f.read(reinterpret_cast<char*>(&l.m_uFrom), sizeof(l.m_uFrom));
		f.read(reinterpret_cast<char*>(&l.m_uTo), sizeof(l.m_uTo));
		f.read(reinterpret_cast<char*>(&type), sizeof(type));
		f.read(reinterpret_cast<char*>(a), sizeof(a));
		f.read(reinterpret_cast<char*>(b), sizeof(b));
		if (!f || l.m_uFrom >= uSumNodes || l.m_uTo >= uSumNodes)
			return false;
		if (type != kNavV2LinkJump && type != kNavV2LinkDrop && type != kNavV2LinkDuckJump) return false;
		l.m_iType = uint8_t(type);
		l.m_vFrom = { a[0], a[1], a[2] };
		l.m_vTo = { b[0], b[1], b[2] };
		vLinks.push_back(l);
	}
	for (auto& l : vLinks)
	{
		float span[6];
		if (!f.read(reinterpret_cast<char*>(span), sizeof(span))) return false;
		for (float x : span) if (!std::isfinite(x)) return false;
		l.fromHalf = {span[0],span[1],span[2]};
		l.toHalf = {span[3],span[4],span[5]};
	}
	if (!f)
		return false;
	m_vTiles.swap(vTiles);
	m_vLinks.swap(vLinks);
	return true;
}

bool CNavEngineV2::SaveCache() const
{
	if (m_sCachePath.empty() || m_vTiles.empty())
		return false;
	std::error_code ec;
	const std::filesystem::path tPath(m_sCachePath);
	std::filesystem::create_directories(tPath.parent_path(), ec);
	if (ec)
		return false;
	std::ofstream f(m_sCachePath, std::ios::binary | std::ios::trunc);
	if (!f)
		return false;
	CacheHeader_t hdr = {};
	std::memcpy(hdr.m_szMagic, "NAVV2CA1", 8);
	hdr.m_uVersion = kCacheVersion;
	hdr.m_uHeaderSize = sizeof(CacheHeader_t);
	hdr.m_uBspKey = m_uBspKey;
	hdr.m_uParamsHash = m_uParamsHash;
	hdr.m_iMinTx = m_iMinTx;
	hdr.m_iMinTy = m_iMinTy;
	hdr.m_iCountX = m_iTileCountX;
	hdr.m_iCountY = m_iTileCountY;
	hdr.m_uTileCount = uint32_t(m_vTiles.size());
	hdr.m_uLinkCount = uint32_t(m_vLinks.size());
	hdr.m_uNodeCount = m_uNodeCount;
	f.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
	for (const auto& tile : m_vTiles)
	{
		const int32_t tx = tile.m_iTx, ty = tile.m_iTy;
		const uint32_t uTris = uint32_t(tile.m_vTris.size());
		f.write(reinterpret_cast<const char*>(&tx), sizeof(tx));
		f.write(reinterpret_cast<const char*>(&ty), sizeof(ty));
		f.write(reinterpret_cast<const char*>(&uTris), sizeof(uTris));
		for (const auto& tr : tile.m_vTris)
		{
			float a[9] = { tr.m_vA.x, tr.m_vA.y, tr.m_vA.z, tr.m_vB.x, tr.m_vB.y, tr.m_vB.z, tr.m_vC.x, tr.m_vC.y, tr.m_vC.z };
			f.write(reinterpret_cast<const char*>(a), sizeof(a));
			f.write(reinterpret_cast<const char*>(&tr.m_iArea), sizeof(tr.m_iArea));
		}
	}
	for (const auto& l : m_vLinks)
	{
		const uint32_t uType = l.m_iType;
		const float a[3] = { l.m_vFrom.x, l.m_vFrom.y, l.m_vFrom.z };
		const float b[3] = { l.m_vTo.x, l.m_vTo.y, l.m_vTo.z };
		f.write(reinterpret_cast<const char*>(&l.m_uFrom), sizeof(l.m_uFrom));
		f.write(reinterpret_cast<const char*>(&l.m_uTo), sizeof(l.m_uTo));
		f.write(reinterpret_cast<const char*>(&uType), sizeof(uType));
		f.write(reinterpret_cast<const char*>(a), sizeof(a));
		f.write(reinterpret_cast<const char*>(b), sizeof(b));
	}
	for (const auto& l : m_vLinks)
	{
		const float span[] = {l.fromHalf.x,l.fromHalf.y,l.fromHalf.z,l.toHalf.x,l.toHalf.y,l.toHalf.z};
		f.write(reinterpret_cast<const char*>(span), sizeof(span));
	}
	return bool(f);
}
