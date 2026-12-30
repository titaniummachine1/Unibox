// -----------------------------------------------------------------------------
// Render snapshot + overlay
// -----------------------------------------------------------------------------
// Split only the debug triangles. A vertex remembers the original edges it
// lies on, so the new step perimeter never gets drawn as a blocking wall.
static void LiftFloorTriangles(std::vector<NavV2RenderTri_t>& tris, const NavV2Floor_t& floor)
{
	struct Vertex { Vector p; int edges; };
	const float rx = std::fabs(floor.cosYaw) * floor.halfX + std::fabs(floor.sinYaw) * floor.halfY;
	const float ry = std::fabs(floor.sinYaw) * floor.halfX + std::fabs(floor.cosYaw) * floor.halfY;
	const auto& c = floor.top;
	for (size_t i = 0, n = tris.size(); i < n; ++i)
	{
		const auto& t = tris[i];
		const auto& a = t.m_vA; const auto& b = t.m_vB; const auto& d = t.m_vC;
		if (std::min({a.z,b.z,d.z}) >= c.z || std::max({a.z,b.z,d.z}) < floor.minZ
			|| std::max({a.x,b.x,d.x}) <= c.x - rx || std::min({a.x,b.x,d.x}) >= c.x + rx
			|| std::max({a.y,b.y,d.y}) <= c.y - ry || std::min({a.y,b.y,d.y}) >= c.y + ry) continue;

		// A convex triangle gains at most one vertex per clipping plane.
		Vertex poly[9] = {{a,5},{b,3},{d,6}}, inside[9], outside[9];
		int count = 3;
		const size_t start = tris.size();
		const auto area = t.m_iArea, boundary = t.m_iBoundary;
		auto emit = [&](Vertex* v, int size)
		{
			for (int j = 2; j < size; ++j)
			{
				const auto& u = v[0]; const auto& w = v[j-1]; const auto& z = v[j];
				const uint8_t mask = ((u.edges & w.edges & boundary) ? 1 : 0)
					| ((w.edges & z.edges & boundary) ? 2 : 0) | ((z.edges & u.edges & boundary) ? 4 : 0);
				tris.push_back({u.p, w.p, z.p, area, mask});
			}
		};
		for (int plane = 0; plane < 6 && count >= 3; ++plane)
		{
			auto distance = [&](const Vector& p)
			{
				const Vector delta = p - c;
				if (plane < 2) return floor.halfX + (plane ? -1.f : 1.f) * (delta.x * floor.cosYaw + delta.y * floor.sinYaw);
				if (plane < 4) return floor.halfY + (plane == 3 ? -1.f : 1.f) * (delta.y * floor.cosYaw - delta.x * floor.sinYaw);
				return plane == 4 ? p.z - floor.minZ : -delta.z;
			};
			int in = 0, out = 0;
			bool split = false;
			for (int j = 0; j < count; ++j)
			{
				const auto& u = poly[j]; const auto& v = poly[(j+1) % count];
				const float du = distance(u.p), dv = distance(v.p);
				split |= du < 0;
				if (du >= 0) inside[in++] = u;
				if (du <= 0) outside[out++] = u;
				if ((du < 0 && dv > 0) || (du > 0 && dv < 0))
					inside[in++] = outside[out++] = {u.p + (v.p - u.p) * (du / (du - dv)), u.edges & v.edges};
			}
			if (!split) continue;
			if (in < 3) { count = 0; break; }
			emit(outside, out);
			std::copy_n(inside, in, poly);
			count = in;
		}
		if (count < 3) { tris.resize(start); continue; }
		for (int j = 0; j < count; ++j) poly[j].p.z = c.z;
		emit(poly, count);
		tris[i] = tris.back();
		tris.pop_back();
	}
}

static uint8_t NavV2VisualStyle(uint8_t uArea, uint8_t uTier)
{
	if (uArea == kNavV2AreaCrouch)
		return kNavV2AreaCrouch;
	if (uArea == kNavV2AreaSlope)
		return kNavV2AreaSlope;
	if (uArea == kNavV2AreaStand)
	{
		if (uTier >= 1 && uTier <= 2)
			return kRenderJump;
		if (uTier >= 3)
			return kRenderDrop;
	}
	return kNavV2AreaStand;
}

static Vector NavV2TriangleBarycentricXY(const NavV2Tri_t& t, float px, float py)
{
	const float v0x = t.m_vB.x - t.m_vA.x, v0y = t.m_vB.y - t.m_vA.y;
	const float v1x = t.m_vC.x - t.m_vA.x, v1y = t.m_vC.y - t.m_vA.y;
	const float den = v0x * v1y - v0y * v1x;
	if (!std::isfinite(den) || std::fabs(den) < 1e-6f)
		return { 1.f / 3.f, 1.f / 3.f, 1.f / 3.f };
	const float v2x = px - t.m_vA.x, v2y = py - t.m_vA.y;
	float u = (v2x * v1y - v2y * v1x) / den;
	float v = (v0x * v2y - v0y * v2x) / den;
	float w = 1.f - u - v;
	w = std::max(0.f, w); u = std::max(0.f, u); v = std::max(0.f, v);
	const float sum = w + u + v;
	if (!(sum > 1e-6f))
		return { 1.f / 3.f, 1.f / 3.f, 1.f / 3.f };
	return { w / sum, u / sum, v / sum };
}

void CNavEngineV2::ClearVisualEntries()
{
	if (!m_pVisualCache)
		return;
	auto& c = *m_pVisualCache;
	c.m_mEntries.clear();
	c.m_mRetainedEntries.clear();
	c.m_vSelection.clear();
	c.m_vLinkEdges.clear();
	c.m_vLinkLookup.clear();
	c.m_bLinkLookupValid = false;
	c.m_bLinksDirty = true;
	c.m_vCachedGhosts.clear();
	c.m_bGhostCacheValid = false;
	c.m_bNeedPublish = true;
	c.m_bHidden = false;
	c.m_dSnapLostSince = 0.0;
}

void CNavEngineV2::ClearVisualCache()
{
	if (m_pVisualCache)
	{
		auto& c = *m_pVisualCache;
		ClearVisualEntries();
		c.m_pGraph = nullptr;
		c.m_uRevision = 0;
		c.m_uSourceNode = kNavV2NoNode;
		c.m_vSourcePoint = {};
		c.m_uHardHazardRevision = 0;
		c.m_iHazardTeam = 0;
		c.m_flDrawDistance = -1.f;
		c.m_bInitialized = false;
		c.m_bNeedFlood = true;
		c.m_dLastUpdateTime = 0.0;
		c.m_vSelection.clear();
	}
	{
		std::lock_guard<std::mutex> lock(m_tSnapshotMutex);
		m_pRenderSnapshot.reset();
	}
	m_bVisualOverlayDirty = false;
}

void CNavEngineV2::BuildVisualSelection(const CNavEngineV2& graph, uint32_t uSourceNode,
	const Vector& vSourcePoint, float flDrawDistance)
{
	if (!m_pVisualCache)
		return;
	auto& c = *m_pVisualCache;
	constexpr uint32_t kMaxVisualNodes = 12000;
	const size_t uStates = graph.m_arcs.size() + 1;
	if (c.m_vStateDist.size() < uStates)
	{
		c.m_vStateDist.resize(uStates, 0.f);
		c.m_vStateStamp.resize(uStates, 0u);
		c.m_vStateParent.resize(uStates, kNavV2NoNode);
	}
	if (c.m_vNodeStamp.size() < graph.m_uNodeCount)
		c.m_vNodeStamp.resize(graph.m_uNodeCount, 0u);
	if (++c.m_uFloodGeneration == 0)
	{
		std::fill(c.m_vStateStamp.begin(), c.m_vStateStamp.end(), 0u);
		std::fill(c.m_vNodeStamp.begin(), c.m_vNodeStamp.end(), 0u);
		c.m_uFloodGeneration = 1;
	}
	const uint32_t uGen = c.m_uFloodGeneration;
	c.m_vSelection.clear();
	c.m_vSelection.reserve(std::min<size_t>(graph.m_uNodeCount, kMaxVisualNodes));
	c.m_vHeap.clear();
	++c.m_uFloods;

	if (uSourceNode >= graph.m_uNodeCount || graph.m_vNodeKeep.size() <= uSourceNode || !graph.m_vNodeKeep[uSourceNode])
	{
		c.m_uSelectedNodes = 0;
		return;
	}
	const uint32_t uRootState = uint32_t(graph.m_arcs.size());
	const bool bHasHazards = !m_vStaticHazards.empty() || !m_vDynamicHazards.empty();
	auto fCmp = [](const VisualCache_t::HeapItem_t& a, const VisualCache_t::HeapItem_t& b)
	{
		return a.m_flDistance > b.m_flDistance;
	};
	auto fPush = [&](float flDistance, uint32_t uState)
	{
		c.m_vHeap.push_back({ flDistance, uState });
		std::push_heap(c.m_vHeap.begin(), c.m_vHeap.end(), fCmp);
	};
	c.m_vStateStamp[uRootState] = uGen;
	c.m_vStateDist[uRootState] = 0.f;
	c.m_vStateParent[uRootState] = kNavV2NoNode;
	fPush(0.f, uRootState);

	while (!c.m_vHeap.empty())
	{
		std::pop_heap(c.m_vHeap.begin(), c.m_vHeap.end(), fCmp);
		const auto item = c.m_vHeap.back();
		c.m_vHeap.pop_back();
		const uint32_t uState = item.m_uState;
		if (uState >= c.m_vStateStamp.size() || c.m_vStateStamp[uState] != uGen
			|| item.m_flDistance != c.m_vStateDist[uState])
			continue;
		const float flDistance = item.m_flDistance;
		if (flDrawDistance > 0.f && flDistance > flDrawDistance + 1e-3f)
			break;
		++c.m_uVisitedStates;
		uint32_t uNode = uSourceNode;
		Vector vPoint = vSourcePoint;
		if (uState != uRootState && uState < graph.m_arcs.size())
		{
			const auto& arc = graph.m_arcs[uState];
			uNode = arc.to;
			vPoint = arc.action ? arc.right : (arc.left + arc.right) * 0.5f;
		}
		if (uNode >= graph.m_uNodeCount)
			continue;
		if (c.m_vNodeStamp[uNode] != uGen)
		{
			if (c.m_vSelection.size() >= kMaxVisualNodes)
			{
				++c.m_uBudgetHit;
				break;
			}
			c.m_vNodeStamp[uNode] = uGen;
			VisualCache_t::Selection_t sel;
			sel.m_uNode = uNode;
			sel.m_flDistance = flDistance;
			sel.m_vAttachA = sel.m_vAttachB = vPoint;
			if (uState != uRootState && uState < graph.m_arcs.size() && !graph.m_arcs[uState].action)
			{
				const auto& arc = graph.m_arcs[uState];
				const auto& tri = graph.m_vTiles[graph.m_vNodeTile[uNode]].m_vTris[graph.m_vNodeTri[uNode]];
				const auto a = ClosestPointOnTriangleXY(tri, arc.left.x, arc.left.y);
				const auto b = ClosestPointOnTriangleXY(tri, arc.right.x, arc.right.y);
				sel.m_vAttachA = { a.m_flX, a.m_flY, a.m_flZ };
				sel.m_vAttachB = { b.m_flX, b.m_flY, b.m_flZ };
				const uint32_t uParent = uState < c.m_vStateParent.size() ? c.m_vStateParent[uState] : kNavV2NoNode;
				if (uParent != kNavV2NoNode && uParent < graph.m_vNodeTile.size() && uParent < graph.m_vNodeTri.size())
				{
					const uint32_t pti = graph.m_vNodeTile[uParent];
					const uint32_t ptri = graph.m_vNodeTri[uParent];
					if (pti < graph.m_vTiles.size() && ptri < graph.m_vTiles[pti].m_vTris.size())
					{
						const auto& parentTri = graph.m_vTiles[pti].m_vTris[ptri];
						const auto pa = ClosestPointOnTriangleXY(parentTri, sel.m_vAttachA.x, sel.m_vAttachA.y);
						const auto pb = ClosestPointOnTriangleXY(parentTri, sel.m_vAttachB.x, sel.m_vAttachB.y);
						sel.m_uParentNode = uParent;
						sel.m_vParentBaryA = NavV2TriangleBarycentricXY(parentTri, pa.m_flX, pa.m_flY);
						sel.m_vParentBaryB = NavV2TriangleBarycentricXY(parentTri, pb.m_flX, pb.m_flY);
						sel.m_bHasParentSeam = true;
					}
				}
			}
			c.m_vSelection.push_back(sel);
		}
		NavV2ForEachOutgoingArc(uNode, graph.m_uNodeCount, graph.m_offsets, graph.m_arcs,
			graph.m_pAttachedRuntime.get(), [&](uint32_t uArcId, const Arc& arc) -> bool
			{
				++c.m_uVisitedArcs;
				if (arc.to >= graph.m_uNodeCount || arc.to >= graph.m_vNodeKeep.size() || !graph.m_vNodeKeep[arc.to])
					return true;
				if (!graph.DoorArcAllowed(arc, m_doorAccess))
					return true;
				if (arc.to >= graph.m_vNodeTile.size() || arc.to >= graph.m_vNodeTri.size())
					return true;
				const Vector enter = arc.action ? arc.left : (arc.left + arc.right) * 0.5f;
				const Vector exit = arc.action ? arc.right : enter;
				const float flStep = arc.action ? (exit - enter).Length() : 0.f;
				const float flNext = flDistance + (vPoint - enter).Length() + flStep;
				if (!std::isfinite(flNext) || (flDrawDistance > 0.f && flNext > flDrawDistance + 1e-3f))
					return true;
				if (uArcId >= c.m_vStateStamp.size())
					return true;
				if (c.m_vStateStamp[uArcId] == uGen && flNext >= c.m_vStateDist[uArcId])
					return true;
				if (bHasHazards)
				{
					const uint32_t uToTile = graph.m_vNodeTile[arc.to];
					const uint32_t uToTri = graph.m_vNodeTri[arc.to];
					if (uToTile >= graph.m_vTiles.size() || uToTri >= graph.m_vTiles[uToTile].m_vTris.size())
						return true;
					const auto& tDest = graph.m_vTiles[uToTile].m_vTris[uToTri];
					const Vector vDestCenter = (tDest.m_vA + tDest.m_vB + tDest.m_vC) / 3.f;
					if (!std::isfinite(NavV2HazardCost(m_vStaticHazards, m_vDynamicHazards, m_iLocalTeam, vDestCenter)))
						return true;
				}
				c.m_vStateStamp[uArcId] = uGen;
				c.m_vStateDist[uArcId] = flNext;
				c.m_vStateParent[uArcId] = uNode;
				fPush(flNext, uArcId);
				return true;
			});
	}
	c.m_uSelectedNodes = c.m_vSelection.size();
}

void CNavEngineV2::UpdateVisualCache(const CNavEngineV2& graph, CTFPlayer* local)
{
	if (!local)
	{
		ClearVisualCache();
		return;
	}
	if (!m_pVisualCache)
		m_pVisualCache = std::make_unique<VisualCache_t>();
	auto& c = *m_pVisualCache;
	const bool bAnimate = Vars::Misc::Movement::NavEngineV2::Animate.Value;
	const float flDrawDistance = Vars::Misc::Movement::NavEngineV2::DrawDistance.Value;
	const auto tNow = std::chrono::steady_clock::now();
	const double dNow = std::chrono::duration<double>(tNow.time_since_epoch()).count();

	const bool bHazardsChanged = c.m_bInitialized
		&& (c.m_uHardHazardRevision != m_uHardHazardRevision || c.m_iHazardTeam != m_iLocalTeam);
	if (bHazardsChanged)
		ClearVisualEntries();
	if (!c.m_bInitialized || c.m_pGraph != &graph || c.m_uRevision != m_revision)
	{
		c.RetainEntries();
		c.m_pGraph = &graph;
		c.m_uRevision = m_revision;
		c.m_uHardHazardRevision = m_uHardHazardRevision;
		c.m_iHazardTeam = m_iLocalTeam;
		c.m_bInitialized = true;
		c.m_uSourceNode = kNavV2NoNode;
		c.m_vSourcePoint = {};
		c.m_flDrawDistance = -1.f;
		c.m_bNeedFlood = true;
		c.m_bNeedPublish = true;
		c.m_dSnapLostSince = 0.0;
	}
	else if (bHazardsChanged)
	{
		c.m_uHardHazardRevision = m_uHardHazardRevision;
		c.m_iHazardTeam = m_iLocalTeam;
		c.m_bNeedFlood = true;
	}
	auto fHideSnapshot = [&]()
	{
		if (!c.m_bHidden)
		{
			c.RetainEntries();
			std::lock_guard<std::mutex> lock(m_tSnapshotMutex);
			m_pRenderSnapshot.reset();
			c.m_bHidden = true;
			c.m_uSelectedNodes = c.m_uPublishedTris = c.m_uPublishedLinks = 0;
		}
		c.m_dLastUpdateTime = dNow;
	};
	if (!DoorTopologyUsable())
	{
		fHideSnapshot();
		return;
	}
	const bool bOverlayDirty = m_bVisualOverlayDirty;
	m_bVisualOverlayDirty = false;
	if (bOverlayDirty)
	{
		c.m_bNeedFlood = true;
		c.m_bGhostCacheValid = false;
	}

	uint32_t uSourceNode = kNavV2NoNode;
	Vector vSourcePoint{};
	const Vector vPlayer = local->GetAbsOrigin();
	const bool bSnapped = graph.SnapToRoutingSurface(vPlayer, uSourceNode, vSourcePoint, 72.f);
	if (!bSnapped)
	{
		if (c.m_dSnapLostSince <= 0.0)
			c.m_dSnapLostSince = dNow;
		if (c.m_uSourceNode == kNavV2NoNode || dNow - c.m_dSnapLostSince > 0.25)
		{
			fHideSnapshot();
			return;
		}
	}
	else
	{
		c.m_dSnapLostSince = 0.0;
		c.m_bHidden = false;
		const bool bMovedFar = c.m_uSourceNode != uSourceNode
			|| (vSourcePoint - c.m_vSourcePoint).LengthSqr() > 24.f * 24.f;
		if (c.m_bNeedFlood || bMovedFar || c.m_flDrawDistance != flDrawDistance)
		{
			BuildVisualSelection(graph, uSourceNode, vSourcePoint, flDrawDistance);
			c.m_uSourceNode = uSourceNode;
			c.m_vSourcePoint = vSourcePoint;
			c.m_flDrawDistance = flDrawDistance;
			c.m_bNeedFlood = false;
			c.m_bLinksDirty = true;
			c.m_bNeedPublish = true;

			for (auto& [uNode, e] : c.m_mEntries)
				e.m_bSelected = false;
			const double dMaxDist = flDrawDistance > 0.f ? double(flDrawDistance) : 1.0;
			for (const auto& sel : c.m_vSelection)
			{
				const uint32_t uNode = sel.m_uNode;
				const uint32_t uTile = uNode < graph.m_vNodeTile.size() ? graph.m_vNodeTile[uNode] : kNavV2NoIndex;
				const uint32_t uTri = uNode < graph.m_vNodeTri.size() ? graph.m_vNodeTri[uNode] : kNavV2NoIndex;
				if (uTile >= graph.m_vTiles.size() || uTri >= graph.m_vTiles[uTile].m_vTris.size())
					continue;
				const auto& tri = graph.m_vTiles[uTile].m_vTris[uTri];
				auto [it, bInserted] = c.m_mEntries.try_emplace(sel.m_uNode);
				auto& e = it->second;
				if (bInserted && !c.m_mRetainedEntries.empty())
				{
					const auto old = c.m_mRetainedEntries.find(VisualCache_t::GeometryKey(tri));
					if (old != c.m_mRetainedEntries.end())
					{
						e = old->second;
						e.RestoreSeam(sel);
						c.m_mRetainedEntries.erase(old);
						bInserted = false;
					}
				}
				e.m_bSelected = true;
				if (bInserted)
				{
					e.m_tBase = tri;
					e.BindSeam(sel);
					e.m_tCollapsed = VisualCache_t::CollapseToEdge(tri, e.m_vAttachA, e.m_vAttachB);
					e.m_tStart = e.m_tCollapsed;
					e.m_flStartProgress = 0.f;
					e.m_flProgress = 0.f;
					e.m_flTarget = 1.f;
					e.m_flDelay = bAnimate
						? float(0.14 * std::clamp(double(sel.m_flDistance) / dMaxDist, 0.0, 1.0)) : 0.f;
				}
				else
				{
					VisualCache_t::RebaseEntry(e, tri);
					e.m_tBase = tri;
					if (e.m_flTarget < 1.f)
					{
						e.m_tStart = VisualCache_t::ResolveAnimatedTriangle(e, c.m_mEntries);
						e.m_flStartProgress = e.m_flProgress;
						e.m_flTarget = 1.f;
						e.m_flDelay = 0.f;
					}
				}
				const uint8_t uTier = uNode < graph.m_vNodeTier.size() ? graph.m_vNodeTier[uNode] : 0;
				e.m_iStyle = NavV2VisualStyle(tri.m_iArea, uTier);
				e.m_iBoundary = 7;
				if (uNode >= graph.m_vEdges.size())
					continue;
				const auto& ed = graph.m_vEdges[uNode];
				for (int edge = 0; edge < 3; ++edge)
				{
					const uint32_t uNb = ed.m_uNeighbor[edge];
					if (uNb >= c.m_vNodeStamp.size() || c.m_vNodeStamp[uNb] != c.m_uFloodGeneration)
						continue;
					const auto [lo, hi] = std::minmax(ed.m_uPortalStart[edge], ed.m_uPortalEnd[edge]);
					if (lo == 0 && hi == 65535)
						e.m_iBoundary &= uint8_t(~(1u << edge));
				}
			}
			// Only triangles admitted by this graph survive a refresh. Retained
			// records must never be published as fading, now-forbidden geometry.
			c.m_mRetainedEntries.clear();
			for (auto it = c.m_mEntries.begin(); it != c.m_mEntries.end();)
			{
				auto& e = it->second;
				if (e.m_bSelected)
				{
					++it;
					continue;
				}
				if (!bAnimate || e.m_flProgress <= 0.f)
				{
					it = c.m_mEntries.erase(it);
					c.m_bNeedPublish = true;
					continue;
				}
				if (e.m_flTarget != 0.f)
				{
					e.m_tStart = VisualCache_t::ResolveAnimatedTriangle(e, c.m_mEntries);
					e.m_flStartProgress = e.m_flProgress;
					// Fold onto the nearest shared portal with a surviving neighbour,
					// keeping the seam attached instead of shrinking about a centroid.
					float flBest = FLT_MAX;
					const Vector center = (e.m_tBase.m_vA + e.m_tBase.m_vB + e.m_tBase.m_vC) / 3.f;
					const Vector vertices[] = { e.m_tBase.m_vA, e.m_tBase.m_vB, e.m_tBase.m_vC };
					graph.ForEachWalkPortal(it->first, [&](uint32_t to, uint8_t edge, uint16_t start, uint16_t end)
					{
						const auto nb = c.m_mEntries.find(to);
						if (nb == c.m_mEntries.end() || !nb->second.m_bSelected)
							return;
						const Vector delta = vertices[(edge + 1) % 3] - vertices[edge];
						const Vector a = vertices[edge] + delta * (float(start) / 65535.f);
						const Vector b = vertices[edge] + delta * (float(end) / 65535.f);
						const Vector ab = b - a;
						const float len2 = ab.LengthSqr();
						const Vector p = len2 > 1e-6f ? a + ab * std::clamp((center - a).Dot(ab) / len2, 0.f, 1.f) : a;
						const float dist2 = (center - p).LengthSqr();
						if (dist2 < flBest)
						{
							flBest = dist2;
							e.m_vAttachA = a;
							e.m_vAttachB = b;
						}
					});
					e.m_tCollapsed = VisualCache_t::CollapseToEdge(e.m_tBase, e.m_vAttachA, e.m_vAttachB);
					e.m_flTarget = 0.f;
					e.m_flDelay = 0.f;
					c.m_bNeedPublish = true;
				}
				++it;
			}
		}
	}

	double dt = 0.0;
	if (c.m_dLastUpdateTime > 0.0)
		dt = std::clamp(dNow - c.m_dLastUpdateTime, 0.0, 0.05);
	c.m_dLastUpdateTime = dNow;
	bool bAnimating = false;
	for (auto it = c.m_mEntries.begin(); it != c.m_mEntries.end();)
	{
		auto& e = it->second;
		if (!bAnimate)
		{
			if (e.m_flProgress != e.m_flTarget)
			{
				e.m_flProgress = e.m_flTarget;
				c.m_bNeedPublish = true;
			}
			e.m_flDelay = 0.f;
		}
		else
		{
			if (e.m_flDelay > 0.f)
			{
				e.m_flDelay = std::max(0.f, e.m_flDelay - float(dt));
				if (e.m_flDelay > 0.f)
					bAnimating = true;
			}
			if (e.m_flDelay <= 0.f)
			{
				if (e.m_flProgress < e.m_flTarget)
				{
					e.m_flProgress = std::min(e.m_flTarget, e.m_flProgress + float(dt) / 0.16f);
					c.m_bNeedPublish = true;
					bAnimating |= e.m_flProgress < e.m_flTarget;
				}
				else if (e.m_flProgress > e.m_flTarget)
				{
					e.m_flProgress = std::max(e.m_flTarget, e.m_flProgress - float(dt) / 0.20f);
					c.m_bNeedPublish = true;
					bAnimating |= e.m_flProgress > e.m_flTarget;
				}
			}
		}
		if (e.m_flProgress <= 0.f && e.m_flTarget <= 0.f)
		{
			it = c.m_mEntries.erase(it);
			c.m_bNeedPublish = true;
			continue;
		}
		++it;
	}
	// If any animation is still in flight, publish each simulation update so
	// prepared interpolated vertices advance smoothly.
	if (bAnimating)
		c.m_bNeedPublish = true;
	if (c.m_bNeedPublish)
	{
		PublishVisualSnapshot(graph);
		c.m_bNeedPublish = false;
	}
}

void CNavEngineV2::PublishVisualSnapshot(const CNavEngineV2& graph)
{
	if (!m_pVisualCache)
		return;
	auto& c = *m_pVisualCache;
	auto pSnap = std::make_shared<NavV2RenderSnapshot_t>();
	const bool bAnimate = Vars::Misc::Movement::NavEngineV2::Animate.Value;
	std::vector<NavV2RenderTri_t> tris;
	tris.reserve(c.m_mEntries.size());
	for (const auto& [uNode, e] : c.m_mEntries)
	{
		if (e.m_flProgress <= 0.f)
			continue;
		const auto b = bAnimate ? VisualCache_t::ResolveAnimatedTriangle(e, c.m_mEntries) : e.m_tBase;
		NavV2RenderTri_t rt;
		rt.m_vA = b.m_vA;
		rt.m_vB = b.m_vB;
		rt.m_vC = b.m_vC;
		rt.m_iArea = e.m_iStyle;
		rt.m_iBoundary = e.m_iBoundary;
		tris.push_back(rt);
	}
	for (const auto& floor : m_floors)
		LiftFloorTriangles(tris, floor);

	// Local ghosts: only base triangles near the selected neighbourhood are
	// tested against active cuts. Memoize by (cutGraph, revision, cuts, base
	// selection AABB) so animation ticks do not rerun Clipper2 every frame.
	if (m_cutGraph && !m_cuts.empty() && !tris.empty())
	{
		float flMinX = FLT_MAX, flMinY = FLT_MAX, flMinZ = FLT_MAX;
		float flMaxX = -FLT_MAX, flMaxY = -FLT_MAX, flMaxZ = -FLT_MAX;
		for (const auto& [uNode, e] : c.m_mEntries)
		{
			if (e.m_flProgress <= 0.f && e.m_flTarget <= 0.f)
				continue;
			const auto& b = e.m_tBase;
			flMinX = std::min({ flMinX, b.m_vA.x, b.m_vB.x, b.m_vC.x });
			flMaxX = std::max({ flMaxX, b.m_vA.x, b.m_vB.x, b.m_vC.x });
			flMinY = std::min({ flMinY, b.m_vA.y, b.m_vB.y, b.m_vC.y });
			flMaxY = std::max({ flMaxY, b.m_vA.y, b.m_vB.y, b.m_vC.y });
			flMinZ = std::min({ flMinZ, b.m_vA.z, b.m_vB.z, b.m_vC.z });
			flMaxZ = std::max({ flMaxZ, b.m_vA.z, b.m_vB.z, b.m_vC.z });
		}
		if (flMinX <= flMaxX)
		{
			constexpr float kGhostMargin = 384.f;
			flMinX -= kGhostMargin; flMaxX += kGhostMargin;
			flMinY -= kGhostMargin; flMaxY += kGhostMargin;
			flMinZ -= kGhostMargin; flMaxZ += kGhostMargin;
			const Vector vGhostMin{ flMinX, flMinY, flMinZ };
			const Vector vGhostMax{ flMaxX, flMaxY, flMaxZ };
			uint64_t uCutsHash = 1469598103934665603ull;
			for (const auto& cut : m_cuts)
			{
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.mins.x));
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.mins.y));
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.mins.z));
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.maxs.x));
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.maxs.y));
				uCutsHash = HashCombine(uCutsHash, std::bit_cast<uint32_t>(cut.maxs.z));
			}
			const bool bCacheHit = c.m_bGhostCacheValid
				&& c.m_pGhostCutGraph == m_cutGraph.get()
				&& c.m_uGhostRevision == m_revision
				&& c.m_uGhostCutCount == m_cuts.size()
				&& c.m_uGhostCutsHash == uCutsHash
				&& c.m_vGhostMin.x == vGhostMin.x && c.m_vGhostMin.y == vGhostMin.y && c.m_vGhostMin.z == vGhostMin.z
				&& c.m_vGhostMax.x == vGhostMax.x && c.m_vGhostMax.y == vGhostMax.y && c.m_vGhostMax.z == vGhostMax.z;
			if (!bCacheHit)
			{
				c.m_vCachedGhosts.clear();
				std::vector<const Pane_t*> vLocalCuts;
				for (const auto& cut : m_cuts)
				{
					if (flMaxX <= cut.mins.x || flMinX >= cut.maxs.x
						|| flMaxY <= cut.mins.y || flMinY >= cut.maxs.y
						|| flMaxZ <= cut.mins.z || flMinZ >= cut.maxs.z)
						continue;
					vLocalCuts.push_back(&cut);
				}
				if (!vLocalCuts.empty())
				{
					using namespace Clipper2Lib;
					constexpr double scale = 64.;
					auto point = [](const Vector& p) { return Point64(std::llround(p.x * scale), std::llround(p.y * scale)); };
					for (const auto& tile : m_vTiles)
					{
						if (tile.m_iTx >= kAttachedPadTileTx)
							continue;
						const float flTileMinX = float(tile.m_iTx) * kTileWorld, flTileMaxX = float(tile.m_iTx + 1) * kTileWorld;
						const float flTileMinY = float(tile.m_iTy) * kTileWorld, flTileMaxY = float(tile.m_iTy + 1) * kTileWorld;
						if (flTileMaxX < flMinX || flTileMinX > flMaxX || flTileMaxY < flMinY || flTileMinY > flMaxY)
							continue;
						for (const auto& t : tile.m_vTris)
						{
							const Vector& a = t.m_vA; const Vector& b = t.m_vB; const Vector& cc = t.m_vC;
							const float flTriMinX = std::min({ a.x, b.x, cc.x }), flTriMaxX = std::max({ a.x, b.x, cc.x });
							const float flTriMinY = std::min({ a.y, b.y, cc.y }), flTriMaxY = std::max({ a.y, b.y, cc.y });
							const float flTriMinZ = std::min({ a.z, b.z, cc.z }), flTriMaxZ = std::max({ a.z, b.z, cc.z });
							if (flTriMaxX < flMinX || flTriMinX > flMaxX || flTriMaxY < flMinY || flTriMinY > flMaxY
								|| flTriMaxZ < flMinZ || flTriMinZ > flMaxZ)
								continue;
							Paths64 clips;
							for (const Pane_t* pCut : vLocalCuts)
							{
								const auto& cut = *pCut;
								if (flTriMaxX <= cut.mins.x || flTriMinX >= cut.maxs.x
									|| flTriMaxY <= cut.mins.y || flTriMinY >= cut.maxs.y
									|| flTriMaxZ <= cut.mins.z || flTriMinZ >= cut.maxs.z)
									continue;
								const auto l = point(cut.mins), h = point(cut.maxs);
								clips.push_back({ l, Point64(h.x, l.y), h, Point64(l.x, h.y) });
							}
							if (clips.empty())
								continue;
							const Paths64 overlap = Intersect(Paths64{ { point(a), point(b), point(cc) } }, clips, FillRule::NonZero);
							if (overlap.empty())
								continue;
							Paths64 faces;
							if (Triangulate(overlap, faces) != TriangulateResult::success)
								continue;
							const Vector normal = (b - a).Cross(cc - a);
							if (std::fabs(normal.z) < 1e-5f)
								continue;
							auto lift = [&](const Point64& p)
							{
								const float x = float(p.x / scale), y = float(p.y / scale);
								return Vector{ x, y, a.z - (normal.x * (x - a.x) + normal.y * (y - a.y)) / normal.z };
							};
							for (const auto& face : faces)
							{
								if (face.size() != 3)
									continue;
								c.m_vCachedGhosts.push_back({ lift(face[0]), lift(face[1]), lift(face[2]), 7 });
							}
						}
					}
					if (!m_floors.empty() && !c.m_vCachedGhosts.empty())
					{
						std::vector<NavV2RenderTri_t> lifted;
						lifted.reserve(c.m_vCachedGhosts.size());
						for (const auto& gt : c.m_vCachedGhosts)
							lifted.push_back({ gt.m_vA, gt.m_vB, gt.m_vC, kRenderCutGhost, gt.m_iBoundary });
						for (const auto& floor : m_floors)
							LiftFloorTriangles(lifted, floor);
						c.m_vCachedGhosts.clear();
						c.m_vCachedGhosts.reserve(lifted.size());
						for (const auto& rt : lifted)
							c.m_vCachedGhosts.push_back({ rt.m_vA, rt.m_vB, rt.m_vC, rt.m_iBoundary });
					}
				}
				c.m_pGhostCutGraph = m_cutGraph.get();
				c.m_uGhostRevision = m_revision;
				c.m_uGhostCutCount = m_cuts.size();
				c.m_uGhostCutsHash = uCutsHash;
				c.m_vGhostMin = vGhostMin;
				c.m_vGhostMax = vGhostMax;
				c.m_bGhostCacheValid = true;
			}
			tris.reserve(tris.size() + c.m_vCachedGhosts.size());
			for (const auto& gt : c.m_vCachedGhosts)
				tris.push_back({ gt.m_vA, gt.m_vB, gt.m_vC, kRenderCutGhost, gt.m_iBoundary });
		}
	}
	else if (c.m_bGhostCacheValid)
	{
		c.m_vCachedGhosts.clear();
		c.m_bGhostCacheValid = false;
	}

	pSnap->m_vTris = std::move(tris);
	pSnap->m_uSurfaceCount = pSnap->m_vTris.size();

	if (c.m_bLinksDirty)
	{
		c.m_vLinkEdges.clear();
		if (!c.m_bLinkLookupValid)
		{
			c.m_vLinkLookup.clear();
			c.m_vLinkLookup.reserve(graph.m_vLinks.size());
			for (uint32_t i = 0; i < uint32_t(graph.m_vLinks.size()); ++i)
				c.m_vLinkLookup.emplace_back(graph.m_vLinks[i].m_uFrom, i);
			std::sort(c.m_vLinkLookup.begin(), c.m_vLinkLookup.end());
			c.m_bLinkLookupValid = true;
		}
		auto fIsSelected = [&](uint32_t uNode) -> bool
		{
			return uNode < c.m_vNodeStamp.size() && c.m_vNodeStamp[uNode] == c.m_uFloodGeneration;
		};
		constexpr size_t kMaxLinkSpans = 4000;
		for (const auto& sel : c.m_vSelection)
		{
			const uint32_t uNode = sel.m_uNode;
			auto it = std::lower_bound(c.m_vLinkLookup.begin(), c.m_vLinkLookup.end(),
				std::pair<uint32_t, uint32_t>{ uNode, 0u });
			for (; it != c.m_vLinkLookup.end() && it->first == uNode; ++it)
			{
				const auto& l = graph.m_vLinks[it->second];
				if (c.m_vLinkEdges.size() + 2 <= kMaxLinkSpans)
					c.m_vLinkEdges.emplace_back(l.m_vFrom + l.fromHalf, l.m_vFrom - l.fromHalf);
				if (l.m_uTo < graph.m_uNodeCount && fIsSelected(l.m_uTo) && c.m_vLinkEdges.size() + 2 <= kMaxLinkSpans)
					c.m_vLinkEdges.emplace_back(l.m_vTo + l.toHalf, l.m_vTo - l.toHalf);
			}
		}
		c.m_bLinksDirty = false;
	}
	pSnap->m_vLinkEdges = c.m_vLinkEdges;
	pSnap->m_uGeneration = ++c.m_uSnapshotGeneration;
	c.m_uPublishedTris = pSnap->m_vTris.size();
	c.m_uPublishedLinks = pSnap->m_vLinkEdges.size();
	if (!m_sStageDir.empty())
		NavStage::WriteRenderSnapshot(NavStage::File(m_sStageDir, "snapshot.bin"), *pSnap);
	{
		std::lock_guard<std::mutex> lock(m_tSnapshotMutex);
		m_pRenderSnapshot = std::move(pSnap);
	}
}

void CNavEngineV2::RenderImGui(ImDrawList* pDrawList)
{
	if (!pDrawList || !Vars::Misc::Movement::NavEngineV2::Enabled.Value || !Vars::Misc::Movement::NavEngineV2::Draw.Value)
		return;
	if (!I::EngineClient || !I::EngineClient->IsInGame())
		return;

	std::shared_ptr<const NavV2RenderSnapshot_t> pSnapshot;
	{
		std::lock_guard<std::mutex> lock(m_tSnapshotMutex);
		pSnapshot = m_pRenderSnapshot;
	}
	if (!pSnapshot || pSnapshot->m_vTris.empty())
		return;

	const ImVec2 vDisplay = ImGui::GetIO().DisplaySize;
	if (vDisplay.x <= 0.f || vDisplay.y <= 0.f)
		return;
	const float flScrW = float(H::Draw.m_nScreenW > 0 ? H::Draw.m_nScreenW : int(vDisplay.x));
	const float flScrH = float(H::Draw.m_nScreenH > 0 ? H::Draw.m_nScreenH : int(vDisplay.y));
	const auto& m = H::Draw.m_mWorldToProjection;

	struct ClipV_t { float x, y, z, w; };
	auto fClip = [&](const Vector& v) -> ClipV_t
	{
		return {
			m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z + m[0][3],
			m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z + m[1][3],
			m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z + m[2][3],
			m[3][0] * v.x + m[3][1] * v.y + m[3][2] * v.z + m[3][3]
		};
	};
	auto fToScreen = [&](const ClipV_t& c, ImVec2& out)
	{
		const float flInv = 1.f / c.w;
		out.x = (c.x * flInv * 0.5f + 0.5f) * flScrW;
		out.y = (0.5f - c.y * flInv * 0.5f) * flScrH;
	};
	auto fClipTri = [&](const Vector& wa, const Vector& wb, const Vector& wc, ImVec2* pOut, int& iOut) -> bool
	{
		constexpr float kNearW = 0.01f;
		const ClipV_t in[3] = { fClip(wa), fClip(wb), fClip(wc) };
		ClipV_t outC[4];
		int n = 0;
		for (int i = 0; i < 3; ++i)
		{
			const ClipV_t& p = in[i];
			const ClipV_t& q = in[(i + 1) % 3];
			const bool bPIn = p.w >= kNearW;
			const bool bQIn = q.w >= kNearW;
			if (bPIn)
				outC[n++] = p;
			if (bPIn != bQIn)
			{
				const float t = (kNearW - p.w) / (q.w - p.w);
				outC[n++] = { p.x + (q.x - p.x) * t, p.y + (q.y - p.y) * t, p.z + (q.z - p.z) * t, kNearW };
			}
		}
		if (n < 3)
			return false;
		ImVec2 vProj[4];
		for (int i = 0; i < n; ++i)
			fToScreen(outC[i], vProj[i]);
		ImVec2 vA[10], vB[10];
		for (int i = 0; i < n; ++i)
			vA[i] = vProj[i];
		int nCur = n;
		for (int edge = 0; edge < 4 && nCur > 0; ++edge)
		{
			int nNext = 0;
			for (int i = 0; i < nCur; ++i)
			{
				const ImVec2 p = vA[i], q = vA[(i + 1) % nCur];
				bool bP = false, bQ = false;
				switch (edge)
				{
				case 0: bP = p.x >= 0.f; bQ = q.x >= 0.f; break;
				case 1: bP = p.x <= flScrW; bQ = q.x <= flScrW; break;
				case 2: bP = p.y >= 0.f; bQ = q.y >= 0.f; break;
				default: bP = p.y <= flScrH; bQ = q.y <= flScrH; break;
				}
				if (bP)
					vB[nNext++] = p;
				if (bP != bQ)
				{
					if (edge < 2)
					{
						const float flX = edge == 0 ? 0.f : flScrW;
						const float t = (flX - p.x) / (q.x - p.x);
						vB[nNext++] = { flX, p.y + (q.y - p.y) * t };
					}
					else
					{
						const float flY = edge == 2 ? 0.f : flScrH;
						const float t = (flY - p.y) / (q.y - p.y);
						vB[nNext++] = { p.x + (q.x - p.x) * t, flY };
					}
				}
			}
			for (int i = 0; i < nNext; ++i)
				vA[i] = vB[i];
			nCur = nNext;
		}
		if (nCur < 3)
			return false;
		for (int i = 0; i < nCur; ++i)
			pOut[i] = vA[i];
		iOut = nCur;
		return true;
	};
	auto fClipEdge = [&](const Vector& w0, const Vector& w1, ImVec2& s0, ImVec2& s1) -> bool
	{
		Vec3 v0 = {}, v1 = {};
		if (!SDK::ClipSegmentToScreen(w0, w1, v0, v1))
			return false;
		s0.x = v0.x; s0.y = v0.y; s1.x = v1.x; s1.y = v1.y;
		const float flDx = s1.x - s0.x, flDy = s1.y - s0.y;
		float flT0 = 0.f, flT1 = 1.f;
		auto fClip2 = [&](float flP, float flQ) -> bool
		{
			if (std::fabs(flP) < 1e-8f)
				return flQ >= 0.f;
			const float r = flQ / flP;
			if (flP < 0.f)
			{
				if (r > flT1) return false;
				if (r > flT0) flT0 = r;
			}
			else
			{
				if (r < flT0) return false;
				if (r < flT1) flT1 = r;
			}
			return true;
		};
		if (!fClip2(-flDx, s0.x) || !fClip2(flDx, flScrW - s0.x)
			|| !fClip2(-flDy, s0.y) || !fClip2(flDy, flScrH - s0.y))
			return false;
		const ImVec2 a = { s0.x + flT0 * flDx, s0.y + flT0 * flDy };
		const ImVec2 b = { s0.x + flT1 * flDx, s0.y + flT1 * flDy };
		s0 = a; s1 = b;
		return true;
	};

	auto fColor = [](const Color_t& color, int iOpacity) -> ImU32
	{
		const float flA = std::clamp(float(color.a) * float(std::clamp(iOpacity, 0, 100)) / 100.f, 0.f, 255.f);
		return IM_COL32(int(color.r), int(color.g), int(color.b), int(std::lround(flA)));
	};
	using namespace Vars::Misc::Movement;
	int iFillOpacity = std::clamp(NavEngineV2::FillOpacity.Value, 0, 100);
	int iBoundaryOpacity = std::clamp(NavEngineV2::BoundaryOpacity.Value, 0, 100);
	int iInternalOpacity = std::clamp(NavEngineV2::InternalOpacity.Value, 0, 100);
	const int iLinkOpacity = std::clamp(NavEngineV2::LinkOpacity.Value, 0, 100);
	if (iFillOpacity > 0 && iBoundaryOpacity == 0)
		iBoundaryOpacity = 25;
	ImU32 uFill[8] = {}, uBoundary[8] = {}, uInternal[8] = {};
	const std::pair<const Color_t*, int> aStyles[8] = {
		{ nullptr, 1 },
		{ &NavEngineV2::StandardColor.Value, kNavV2AreaStand },
		{ &NavEngineV2::CrouchColor.Value, kNavV2AreaCrouch },
		{ &NavEngineV2::SlopeColor.Value, kNavV2AreaSlope },
		{ &NavEngineV2::JumpColor.Value, kRenderJump },
		{ &NavEngineV2::JumpColor.Value, kRenderDuckJump },
		{ &NavEngineV2::DropColor.Value, kRenderDrop },
		{ &NavEngineV2::CutGhostColor.Value, kRenderCutGhost }
	};
	for (int i = 0; i < 8; ++i)
	{
		if (!aStyles[i].first)
			continue;
		uFill[i] = fColor(*aStyles[i].first, iFillOpacity);
		uBoundary[i] = fColor(*aStyles[i].first, iBoundaryOpacity);
		uInternal[i] = fColor(*aStyles[i].first, iInternalOpacity);
	}
	const ImU32 uLink = fColor(NavEngineV2::LinkColor.Value, iLinkOpacity);
	const bool bDrawLinks = NavEngineV2::DrawLinks.Value;

	struct Admitted_t
	{
		ImVec2 m_vPoly[10];
		int m_iCount = 0;
		uint8_t m_iStyle = 1;
		uint8_t m_iBoundary = 0;
		bool m_bSeg[3] = {};
		ImVec2 m_vSegA[3] = {};
		ImVec2 m_vSegB[3] = {};
	};
	constexpr size_t kMaxTris = 12000;
	static thread_local std::vector<Admitted_t> vAdmitted;
	vAdmitted.clear();
	const size_t uNeedReserve = std::min(pSnapshot->m_vTris.size(), kMaxTris);
	if (vAdmitted.capacity() < uNeedReserve)
		vAdmitted.reserve(uNeedReserve);
	for (const auto& tr : pSnapshot->m_vTris)
	{
		if (vAdmitted.size() >= kMaxTris)
			break;
		Admitted_t a{};
		if (!fClipTri(tr.m_vA, tr.m_vB, tr.m_vC, a.m_vPoly, a.m_iCount))
			continue;
		// Reject degenerate projected polygons as one unit (fill + edges).
		float flArea2 = 0.f;
		for (int i = 0; i < a.m_iCount; ++i)
		{
			const ImVec2& p = a.m_vPoly[i];
			const ImVec2& q = a.m_vPoly[(i + 1) % a.m_iCount];
			flArea2 += p.x * q.y - q.x * p.y;
		}
		if (std::fabs(flArea2) < 0.5f)
			continue;
		const Vector* v0[3] = { &tr.m_vA, &tr.m_vB, &tr.m_vC };
		const Vector* v1[3] = { &tr.m_vB, &tr.m_vC, &tr.m_vA };
		for (int edge = 0; edge < 3; ++edge)
			a.m_bSeg[edge] = fClipEdge(*v0[edge], *v1[edge], a.m_vSegA[edge], a.m_vSegB[edge]);
		a.m_iStyle = std::min<uint8_t>(tr.m_iArea, 7);
		a.m_iBoundary = tr.m_iBoundary;
		vAdmitted.push_back(a);
	}

	if (iFillOpacity > 0)
	{
		for (const auto& a : vAdmitted)
			pDrawList->AddConvexPolyFilled(a.m_vPoly, a.m_iCount, uFill[a.m_iStyle]);
	}
	for (const auto& a : vAdmitted)
	{
		if (!a.m_iBoundary)
			continue;
		for (int edge = 0; edge < 3; ++edge)
		{
			if (!a.m_bSeg[edge] || !(a.m_iBoundary & (1u << edge)))
				continue;
			pDrawList->AddLine(a.m_vSegA[edge], a.m_vSegB[edge], uBoundary[a.m_iStyle], 1.6f);
		}
	}
	if (iInternalOpacity > 0)
	{
		for (const auto& a : vAdmitted)
		{
			for (int edge = 0; edge < 3; ++edge)
			{
				if (!a.m_bSeg[edge] || (a.m_iBoundary & (1u << edge)))
					continue;
				pDrawList->AddLine(a.m_vSegA[edge], a.m_vSegB[edge], uInternal[a.m_iStyle], 1.0f);
			}
		}
	}
	if (bDrawLinks && iLinkOpacity > 0)
	{
		for (const auto& [w0, w1] : pSnapshot->m_vLinkEdges)
		{
			ImVec2 s0, s1;
			if (!fClipEdge(w0, w1, s0, s1))
				continue;
			if (w0.DistToSqr(w1) < 0.01f)
				pDrawList->AddCircleFilled(s0, 2.5f, uLink);
			else
				pDrawList->AddLine(s0, s1, uLink, 2.4f);
		}
	}
}
