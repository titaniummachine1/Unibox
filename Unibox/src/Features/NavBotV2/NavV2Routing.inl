// Included in NavEngineV2.cpp to share the geometric predicates and cache lifecycle.
namespace
{
	float NavTurn(const Vector& a, const Vector& b, const Vector& c)
	{
		return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
	}
	inline int NavV2OverlayNodeOf(const NavV2AttachedRuntime_t* pAttached,
		const std::vector<uint32_t>& vNodeComp, uint32_t uNavNode)
	{
		if (!pAttached)
			return -1;
		const int iPad = NavV2AttachedPadOwner(pAttached, uNavNode);
		if (iPad >= 0)
			return iPad;
		if (uNavNode >= vNodeComp.size())
			return -1;
		const auto it = pAttached->m_mCompNode.find(vNodeComp[uNavNode]);
		return it != pAttached->m_mCompNode.end() ? int(it->second) : -1;
	}
	inline bool NavV2OverlayReachable(const NavV2AttachedRuntime_t* pAttached,
		const std::vector<uint32_t>& vNodeComp, uint32_t uFromNav, uint32_t uToNav)
	{
		if (!pAttached)
			return false;
		const int iFrom = NavV2OverlayNodeOf(pAttached, vNodeComp, uFromNav);
		const int iTo = NavV2OverlayNodeOf(pAttached, vNodeComp, uToNav);
		if (iFrom < 0 || iTo < 0)
			return false;
		if (iFrom == iTo)
		{
			// Same attached pad: valid only while the occupied pad itself is valid.
			if (iFrom < int(pAttached->m_vPads.size()))
				return pAttached->m_vPads[size_t(iFrom)].m_bValid;
			return true;
		}
		const auto& vAdj = pAttached->m_vOverlayAdj;
		if (iFrom >= int(vAdj.size()) || iTo >= int(vAdj.size()))
			return false;
		static thread_local std::vector<uint32_t> vSeenStamp;
		static thread_local uint32_t uSeenGen = 0;
		static thread_local std::vector<uint32_t> vQ;
		if (vSeenStamp.size() < vAdj.size())
			vSeenStamp.resize(vAdj.size(), 0u);
		if (++uSeenGen == 0)
		{
			std::fill(vSeenStamp.begin(), vSeenStamp.end(), 0u);
			uSeenGen = 1;
		}
		vQ.clear();
		vQ.reserve(vAdj.size());
		vQ.push_back(uint32_t(iFrom));
		vSeenStamp[size_t(iFrom)] = uSeenGen;
		for (size_t qi = 0; qi < vQ.size(); ++qi)
		{
			const uint32_t u = vQ[qi];
			for (uint32_t v : vAdj[size_t(u)])
			{
				if (v >= vAdj.size() || vSeenStamp[v] == uSeenGen)
					continue;
				if (int(v) == iTo)
					return true;
				vSeenStamp[v] = uSeenGen;
				vQ.push_back(v);
			}
		}
		return false;
	}
	template<typename TArc, typename Fn>
	void NavV2ForEachOutgoingArc(uint32_t uNode, uint32_t uNodeCount,
		const std::vector<uint32_t>& vOffsets, const std::vector<TArc>& vArcs,
		const NavV2AttachedRuntime_t* pAttached, Fn&& fn)
	{
		if (uNode >= uNodeCount)
			return;
		if (vOffsets.size() == size_t(uNodeCount) + 1)
		{
			for (uint32_t i = vOffsets[uNode]; i < vOffsets[uNode + 1]; ++i)
				if (!fn(i, vArcs[i]))
					return;
		}
		if (!pAttached || uNode >= pAttached->m_vDynHead.size())
			return;
		for (uint32_t i = pAttached->m_vDynHead[uNode]; i != kNavV2NoNode;)
		{
			if (i < pAttached->m_uBaseArcCount || i >= vArcs.size())
				break;
			const uint32_t uNext = i - pAttached->m_uBaseArcCount < pAttached->m_vDynNext.size()
				? pAttached->m_vDynNext[i - pAttached->m_uBaseArcCount] : kNavV2NoNode;
			if (!fn(i, vArcs[i]))
				return;
			i = uNext;
		}
	}
	struct NavV2PathHeapEntry_t
	{
		float m_flF = 0.f;
		float m_flG = 0.f;
		uint32_t m_uId = 0;
	};
	struct NavV2Portal_t
	{
		Vector m_vLeft = {};
		Vector m_vRight = {};
		int m_iOwnerPad = -1;
	};
	struct NavV2PathScratch_t
	{
		std::vector<float> m_vCost;
		std::vector<uint32_t> m_vParent, m_vStamp;
		std::vector<NavV2PathHeapEntry_t> m_vHeap;
		std::vector<uint32_t> m_vRoute;
		std::vector<NavV2Portal_t> m_vPortals;
		uint32_t m_uGeneration = 0;
	};
	NavV2PathScratch_t& NavV2PathScratch()
	{
		static thread_local NavV2PathScratch_t sScratch;
		return sScratch;
	}
}

bool CNavEngineV2::IntersectsPane(const Vector& a, const Vector& b, const Pane_t& pane)
{
	float enter = 0.f, leave = 1.f;
	for (int axis = 0; axis < 3; ++axis)
	{
		// Clipper vertices on the perimeter may be rounded by 1/64 hu.
		const float lo = pane.mins[axis] + .02f, hi = pane.maxs[axis] - .02f;
		const float delta = b[axis] - a[axis];
		if (std::fabs(delta) < 1e-6f)
		{
			if (a[axis] <= lo || a[axis] >= hi) return false;
			continue;
		}
		const float t0 = (lo - a[axis]) / delta, t1 = (hi - a[axis]) / delta;
		enter = std::max(enter, std::min(t0, t1));
		leave = std::min(leave, std::max(t0, t1));
		if (enter >= leave) return false;
	}
	return true;
}

float CNavEngineV2::NavV2HazardCost(const std::vector<NavV2HazardBox_t>& vStatic,
	const std::vector<NavV2HazardBox_t>& vDynamic, int iLocalTeam, const Vector& p)
{
	float flBest = 0.f;
	auto fCheck = [&](const std::vector<NavV2HazardBox_t>& list) -> bool
	{
		for (const auto& box : list)
		{
			if (box.m_iTeamMask && iLocalTeam > 0 && !(box.m_iTeamMask & (1 << iLocalTeam)))
				continue;
			if (p.x < box.m_vMins.x || p.x > box.m_vMaxs.x
				|| p.y < box.m_vMins.y || p.y > box.m_vMaxs.y
				|| p.z < box.m_vMins.z || p.z > box.m_vMaxs.z)
				continue;
			if (!std::isfinite(box.m_flCost))
				return true;
			flBest = std::max(flBest, box.m_flCost);
		}
		return false;
	};
	if (fCheck(vStatic) || fCheck(vDynamic))
		return std::numeric_limits<float>::infinity();
	return flBest;
}

bool CNavEngineV2::CrossesDoor(const Vector& a, const Vector& b) const
{
	for (const auto& active : m_activeDoors)
	{
		const auto& d = active.geometry;
		const float sa = (a - d.center).Dot(d.normal), sb = (b - d.center).Dot(d.normal);
		if ((sa < 0.f && sb < 0.f) || (sa > 0.f && sb > 0.f)) continue;
		if (IntersectsPane(a, b, d.pane)) return true;
	}
	return false;
}

bool CNavEngineV2::DoorArcAllowed(const Arc& arc, const std::vector<DoorAccess_t>& access) const
{
	if (arc.action != kNavV2LinkDoor) return true;
	if (arc.crossing >= m_doorCrossings.size()) return false;
	const auto& c = m_doorCrossings[arc.crossing];
	if (c.door >= access.size()) return false;
	return (access[c.door].directions & c.direction) != 0;
}

void CNavEngineV2::BuildRoutingGraph()
{
	m_arcs.clear();
	m_offsets.assign(m_uNodeCount + 1, 0);
	std::sort(m_doorCrossings.begin(), m_doorCrossings.end(), [](const auto& a, const auto& b) { return a.from < b.from; });
	uint32_t crossing = 0;
	size_t portalCursor = 0;
	std::vector<uint32_t> first(m_uNodeCount, kNavV2NoNode), next(m_vLinks.size());
	for (uint32_t i = 0; i < m_vLinks.size(); ++i)
	{
		const auto& link = m_vLinks[i];
		if (link.m_uFrom >= m_uNodeCount || link.m_uTo >= m_uNodeCount) continue;
		next[i] = first[link.m_uFrom];
		first[link.m_uFrom] = i;
	}
	for (uint32_t n = 0; n < m_uNodeCount; ++n)
	{
		m_offsets[n] = uint32_t(m_arcs.size());
		while (crossing < m_doorCrossings.size() && m_doorCrossings[crossing].from == n)
		{
			const auto& c = m_doorCrossings[crossing];
			if (m_vNodeKeep[n] && c.to < m_uNodeCount && m_vNodeKeep[c.to])
				m_arcs.push_back({ c.to, c.entry, c.exit, kNavV2LinkDoor, crossing });
			++crossing;
		}
		if (n < m_vNodeTile.size() && m_vNodeTile[n] < m_vTiles.size()
			&& m_vTiles[m_vNodeTile[n]].m_iTx >= kAttachedPadTileTx)
			continue;
		if (!m_vNodeKeep[n]) continue;
		const auto& t = m_vTiles[m_vNodeTile[n]].m_vTris[m_vNodeTri[n]];
		const Vector v[] = { t.m_vA, t.m_vB, t.m_vC };
		ForEachWalkPortal(n, [&](uint32_t to, uint8_t e, uint16_t start, uint16_t end)
		{
			if (to >= m_uNodeCount || !m_vNodeKeep[to]) return;
			const Vector d = v[(e+1)%3] - v[e];
			constexpr float kPortalScale = 1.f / 65535.f;
			Vector left = v[e] + d * (start * kPortalScale);
			Vector right = v[e] + d * (end * kPortalScale);
			if (NavTurn(left, right, v[(e+2)%3]) > 0.f) std::swap(left, right);
			m_arcs.push_back({ to, left, right, 0 });
		}, &portalCursor);
		for (auto i = first[n]; i != kNavV2NoNode; i = next[i])
		{
			const auto& l = m_vLinks[i];
			if (m_vNodeKeep[l.m_uTo] && !CrossesDoor(l.m_vFrom, l.m_vTo))
				m_arcs.push_back({ l.m_uTo, l.m_vFrom, l.m_vTo, l.m_iType });
		}
	}
	m_offsets.back() = uint32_t(m_arcs.size());

}

// While a cut graph is published it answers all routing queries; the immutable
// base keeps only the tile/link/component data needed to rebuild cuts. Drop the
// base arc/offset arrays until the cut graph is cleared or a legacy query layer
// needs them.
void CNavEngineV2::ReleaseBaseRouting()
{
	if (!m_cutGraph)
		return;
	if (IsPathWorkerBusyOnBase())
	{
		m_bReleaseBaseDeferred = true;
		return;
	}
	m_bReleaseBaseDeferred = false;
	std::vector<Arc>().swap(m_arcs);
	std::vector<uint32_t>().swap(m_offsets);
	std::vector<NavV2Edge_t>().swap(m_vEdges);
	std::vector<WalkPortal_t>().swap(m_vExtraWalkPortals);
}

void CNavEngineV2::EnsureBaseRouting()
{
	if (!m_uNodeCount || m_vTiles.empty())
		return;
	if (m_cutWorker.valid())
		m_cutWorker.wait();
	if (m_vEdges.size() != m_uNodeCount)
	{
		BuildEdgeData();
		if (m_offsets.size() != size_t(m_uNodeCount) + 1)
			BuildRoutingGraph();
	}
	else if (m_offsets.size() != size_t(m_uNodeCount) + 1)
		BuildRoutingGraph();
}

std::shared_ptr<const std::vector<float>> CNavEngineV2::GetNodeHazardCosts(const CNavEngineV2& graph) const
{
	if (m_vStaticHazards.empty() && m_vDynamicHazards.empty())
	{
		m_pNodeHazardCosts.reset();
		return nullptr;
	}
	if (!graph.m_uNodeCount)
		return nullptr;
	const bool bOnBase = (&graph == this);
	const bool bSameGraph = bOnBase ? m_bHazardCostOnBase
		: (!m_bHazardCostOnBase && !m_wHazardCostCut.expired() && m_wHazardCostCut.lock().get() == &graph);
	if (m_pNodeHazardCosts && bSameGraph
		&& m_uHazardCostBuildRev == m_uHazardCostRevision
		&& m_iHazardCostTeam == m_iLocalTeam
		&& m_uHazardCostGraphRev == graph.m_revision
		&& m_uHazardCostNodeCount == graph.m_uNodeCount)
		return m_pNodeHazardCosts;

	auto pCosts = std::make_shared<std::vector<float>>(graph.m_uNodeCount, 0.f);
	auto& vCosts = *pCosts;
	auto fStampNode = [&](uint32_t uNode, const NavV2HazardBox_t& box)
	{
		if (uNode >= graph.m_uNodeCount || uNode >= graph.m_vNodeTile.size() || uNode >= graph.m_vNodeTri.size())
			return;
		if (!std::isfinite(vCosts[uNode]))
			return;
		const uint32_t uTile = graph.m_vNodeTile[uNode];
		const uint32_t uTri = graph.m_vNodeTri[uNode];
		if (uTile >= graph.m_vTiles.size() || uTri >= graph.m_vTiles[uTile].m_vTris.size())
			return;
		const auto& t = graph.m_vTiles[uTile].m_vTris[uTri];
		const Vector c = (t.m_vA + t.m_vB + t.m_vC) / 3.f;
		if (c.x < box.m_vMins.x || c.x > box.m_vMaxs.x
			|| c.y < box.m_vMins.y || c.y > box.m_vMaxs.y
			|| c.z < box.m_vMins.z || c.z > box.m_vMaxs.z)
			return;
		if (!std::isfinite(box.m_flCost))
			vCosts[uNode] = std::numeric_limits<float>::infinity();
		else
			vCosts[uNode] = std::max(vCosts[uNode], box.m_flCost);
	};
	const bool bHasGrid = graph.m_iSpatialW > 0 && graph.m_iSpatialH > 0 && !graph.m_vSpatialOffsets.empty();
	auto fStampList = [&](const std::vector<NavV2HazardBox_t>& list)
	{
		for (const auto& box : list)
		{
			if (box.m_iTeamMask && m_iLocalTeam > 0 && !(box.m_iTeamMask & (1 << m_iLocalTeam)))
				continue;
			if (bHasGrid)
			{
				const int x0 = std::clamp(int(std::floor((box.m_vMins.x - graph.m_flSpatialMinX) / kSpatialCell)), 0, graph.m_iSpatialW - 1);
				const int x1 = std::clamp(int(std::floor((box.m_vMaxs.x - graph.m_flSpatialMinX) / kSpatialCell)), 0, graph.m_iSpatialW - 1);
				const int y0 = std::clamp(int(std::floor((box.m_vMins.y - graph.m_flSpatialMinY) / kSpatialCell)), 0, graph.m_iSpatialH - 1);
				const int y1 = std::clamp(int(std::floor((box.m_vMaxs.y - graph.m_flSpatialMinY) / kSpatialCell)), 0, graph.m_iSpatialH - 1);
				for (int y = y0; y <= y1; ++y)
				{
					for (int x = x0; x <= x1; ++x)
					{
						const size_t uCell = size_t(y) * graph.m_iSpatialW + size_t(x);
						const uint32_t uBeg = graph.m_vSpatialOffsets[uCell];
						const uint32_t uEnd = graph.m_vSpatialOffsets[uCell + 1];
						for (uint32_t k = uBeg; k < uEnd; ++k)
							fStampNode(graph.m_vSpatialNodes[k], box);
					}
				}
				if (graph.m_pAttachedRuntime)
					for (const auto& pad : graph.m_pAttachedRuntime->m_vPads)
						for (uint32_t n = pad.m_uNodeBase; n < pad.m_uNodeBase + pad.m_uNodeCount; ++n)
							fStampNode(n, box);
			}
			else
			{
				for (uint32_t n = 0; n < graph.m_uNodeCount; ++n)
					fStampNode(n, box);
			}
		}
	};
	fStampList(m_vStaticHazards);
	fStampList(m_vDynamicHazards);

	m_pNodeHazardCosts = pCosts;
	m_bHazardCostOnBase = bOnBase;
	if (bOnBase)
		m_wHazardCostCut.reset();
	else
		m_wHazardCostCut = m_cutGraph;
	m_uHazardCostGraphRev = graph.m_revision;
	m_uHazardCostNodeCount = graph.m_uNodeCount;
	m_uHazardCostBuildRev = m_uHazardCostRevision;
	m_iHazardCostTeam = m_iLocalTeam;
	return pCosts;
}

bool CNavEngineV2::ComputeCostFieldImpl(const Vector& vStart, std::vector<float>& vOutCosts,
	const std::vector<NavV2HazardBox_t>& vStaticHazards, const std::vector<NavV2HazardBox_t>& vDynamicHazards,
	int iLocalTeam, const std::vector<DoorAccess_t>& access, float flMaxCost,
	const std::atomic<bool>* pCancel,
	std::span<const uint32_t> vTargetNodes,
	const std::vector<float>* pNodeHazardCosts) const
{
	vOutCosts.clear();
	if (access.size() != m_uDoorRegistryCount)
		return false;
	if (!IsReady() || !m_uNodeCount || m_offsets.size() != m_uNodeCount + 1)
		return false;
	uint32_t src = kNavV2NoNode;
	Vector a{};
	if (!SnapToRoutingSurface(vStart, src, a))
		return false;

	vOutCosts.assign(m_uNodeCount, std::numeric_limits<float>::infinity());
	// Optional target set: stop Dijkstra as soon as all requested nodes are settled
	// instead of expanding the rest of the reachable component.
	const bool bHasTargets = !vTargetNodes.empty();
	std::vector<uint32_t> vRemaining;
	if (bHasTargets)
	{
		vRemaining.reserve(vTargetNodes.size());
		for (uint32_t uTarget : vTargetNodes)
			if (uTarget < m_uNodeCount)
				vRemaining.push_back(uTarget);
		std::sort(vRemaining.begin(), vRemaining.end());
		vRemaining.erase(std::unique(vRemaining.begin(), vRemaining.end()), vRemaining.end());
		if (vRemaining.empty())
			return true;
	}
	struct NodeHeapItem_t { float m_flCost; uint32_t m_uNode; };
	static thread_local std::vector<NodeHeapItem_t> vHeap;
	static thread_local std::vector<Vector> vNodePos;
	vHeap.clear();
	if (vNodePos.size() < m_uNodeCount)
		vNodePos.resize(m_uNodeCount);
	auto fCmp = [](const NodeHeapItem_t& x, const NodeHeapItem_t& y) { return x.m_flCost > y.m_flCost; };
	auto tri = [&](uint32_t n) -> const NavV2Tri_t& { return m_vTiles[m_vNodeTile[n]].m_vTris[m_vNodeTri[n]]; };
	const bool bUseNodeHazards = pNodeHazardCosts && pNodeHazardCosts->size() == m_uNodeCount;
	const bool bHasHazards = bUseNodeHazards || !vStaticHazards.empty() || !vDynamicHazards.empty();

	vOutCosts[src] = 0.f;
	vNodePos[src] = a;
	vHeap.push_back({ 0.f, src });
	uint32_t uPops = 0;
	while (!vHeap.empty())
	{
		if (pCancel && (uPops++ & 63u) == 0 && pCancel->load(std::memory_order_relaxed))
			return false;
		std::pop_heap(vHeap.begin(), vHeap.end(), fCmp);
		const NodeHeapItem_t cur = vHeap.back();
		vHeap.pop_back();
		const uint32_t n = cur.m_uNode;
		if (cur.m_flCost != vOutCosts[n])
			continue;
		if (cur.m_flCost > flMaxCost)
			break;
		if (bHasTargets)
		{
			auto it = std::lower_bound(vRemaining.begin(), vRemaining.end(), n);
			if (it != vRemaining.end() && *it == n)
			{
				vRemaining.erase(it);
				if (vRemaining.empty())
					break;
			}
		}
		const Vector p = vNodePos[n];
		const float flSrcScale = tri(n).m_iArea == kNavV2AreaCrouch ? 1.5f : 1.f;
		NavV2ForEachOutgoingArc(n, m_uNodeCount, m_offsets, m_arcs, m_pAttachedRuntime.get(),
			[&](uint32_t, const Arc& arc) -> bool
			{
				if (arc.to >= m_uNodeCount || !m_vNodeKeep[arc.to])
					return true;
				if (!DoorArcAllowed(arc, access))
					return true;
				const Vector enter = arc.action ? arc.left : (arc.left + arc.right) * 0.5f;
				const Vector exit = arc.action ? arc.right : enter;
				const float penalty = arc.action == kNavV2LinkDuckJump ? 60.f
					: arc.action == kNavV2LinkJump ? 48.f
					: (arc.action == kNavV2LinkDrop ? 16.f : 0.f);
				const float flStep = arc.action ? (exit - enter).Length() : 0.f;
				const float ngBase = cur.m_flCost + (p - enter).Length() * flSrcScale + flStep + penalty;
				if (ngBase > flMaxCost || ngBase >= vOutCosts[arc.to])
					return true;
				float ng = ngBase;
				if (bHasHazards)
				{
					float flHazard = 0.f;
					if (bUseNodeHazards)
						flHazard = (*pNodeHazardCosts)[arc.to];
					else
					{
						const auto& tDest = tri(arc.to);
						const Vector vDestCenter = (tDest.m_vA + tDest.m_vB + tDest.m_vC) / 3.f;
						flHazard = NavV2HazardCost(vStaticHazards, vDynamicHazards, iLocalTeam, vDestCenter);
					}
					if (!std::isfinite(flHazard))
						return true;
					if (flHazard > 0.f)
					{
						ng = ngBase + std::min(flHazard * 0.25f, 2000.f);
						if (ng > flMaxCost || ng >= vOutCosts[arc.to])
							return true;
					}
				}
				vOutCosts[arc.to] = ng;
				vNodePos[arc.to] = exit;
				vHeap.push_back({ ng, arc.to });
				std::push_heap(vHeap.begin(), vHeap.end(), fCmp);
				return true;
			});
	}
	return true;
}

bool CNavEngineV2::ComputeCostField(const Vector& vStart, std::vector<float>& vOutCosts, uint32_t& uOutRevision, float flMaxCost) const
{
	vOutCosts.clear();
	uOutRevision = m_revision;
	if (!DoorTopologyUsable())
		return false;
	const auto& graph = m_cutGraph ? *m_cutGraph : *this;
	const auto pNodeHazards = GetNodeHazardCosts(graph);
	return graph.ComputeCostFieldImpl(vStart, vOutCosts, m_vStaticHazards, m_vDynamicHazards, m_iLocalTeam, m_doorAccess, flMaxCost, nullptr, {}, pNodeHazards.get());
}

bool CNavEngineV2::SampleCostField(const std::vector<float>& vCosts, const Vector& vGoal, uint32_t uRevision, float& flOutCost) const
{
	flOutCost = std::numeric_limits<float>::infinity();
	if (uRevision != m_revision || vCosts.empty() || !DoorTopologyUsable())
		return false;
	const auto& graph = m_cutGraph ? *m_cutGraph : *this;
	if (vCosts.size() != graph.m_uNodeCount)
		return false;
	uint32_t dst = kNavV2NoNode;
	Vector b{};
	if (!graph.SnapToRoutingSurface(vGoal, dst, b, 72.f, UINT32_MAX, -1, true)
		&& !graph.SnapToRoutingSurface(vGoal, dst, b, 256.f, UINT32_MAX, -1, true))
		return false;
	if (dst >= vCosts.size() || !std::isfinite(vCosts[dst]))
		return false;
	flOutCost = vCosts[dst];
	return true;
}

bool CNavEngineV2::ValidateCorridor(const Vector& vStart, std::span<const NavV2Waypoint_t> vWaypoints) const
{
	if (!DoorTopologyUsable())
		return false;
	const auto& graph = m_cutGraph ? *m_cutGraph : *this;
	if (!graph.m_uNodeCount || graph.m_offsets.size() != graph.m_uNodeCount + 1)
		return false;
	auto fDoorBlocked = [&](const Vector& a, const Vector& b, bool bDirectional) -> bool
	{
		for (const auto& active : graph.m_activeDoors)
		{
			const auto& d = active.geometry;
			const float sa = (a - d.center).Dot(d.normal);
			const float sb = (b - d.center).Dot(d.normal);
			if ((sa < 0.f && sb < 0.f) || (sa > 0.f && sb > 0.f))
				continue;
			if (!IntersectsPane(a, b, d.pane))
				continue;
			if (!bDirectional)
				return true;
			const uint8_t uDir = (sa < 0.f && sb >= 0.f) ? kNavV2DoorFromNegative
				: (sa > 0.f && sb <= 0.f) ? kNavV2DoorFromPositive : 0u;
			if (!uDir || active.doorIndex >= m_doorAccess.size()
				|| (m_doorAccess[active.doorIndex].directions & uDir) == 0)
				return true;
		}
		return false;
	};
	const bool bHasHazards = !m_vStaticHazards.empty() || !m_vDynamicHazards.empty();
	Vector prev = vStart;
	for (const auto& wp : vWaypoints)
	{
		if (wp.m_uPosHandle || wp.m_uLandingHandle)
		{
			prev = wp.action ? wp.landing : wp.pos;
			continue;
		}
		if (fDoorBlocked(prev, wp.pos, false))
			return false;
		if (wp.action && fDoorBlocked(wp.pos, wp.landing, wp.action == kNavV2LinkDoor))
			return false;
		uint32_t uNode = kNavV2NoNode;
		Vector vSnap{};
		float flDist = 0.f;
		if (!graph.QueryNearestSurface(wp.pos.x, wp.pos.y, wp.pos.z - 72.f, wp.pos.z + graph.m_flStepHeight + 8.f,
			36.f, kNavV2NoNode, uNode, vSnap, flDist, m_floors, true))
			return false;
		if (uNode >= graph.m_vNodeKeep.size() || !graph.m_vNodeKeep[uNode])
			return false;
		if (bHasHazards && !std::isfinite(NavV2HazardCost(m_vStaticHazards, m_vDynamicHazards, m_iLocalTeam, wp.pos)))
			return false;
		prev = wp.action ? wp.landing : wp.pos;
	}
	return true;
}

bool CNavEngineV2::FindNearestPath(const Vector& vStart, std::span<const Vector> vGoals, size_t& uOutGoalIndex,
	std::vector<NavV2Waypoint_t>& vOutPath, float& flOutCost) const
{
	uOutGoalIndex = SIZE_MAX;
	vOutPath.clear();
	flOutCost = std::numeric_limits<float>::infinity();
	if (vGoals.empty() || !DoorTopologyUsable())
		return false;
	const auto& graph = m_cutGraph ? *m_cutGraph : *this;
	if (!graph.IsReady() || !graph.m_uNodeCount || graph.m_offsets.size() != graph.m_uNodeCount + 1)
		return false;
	if (m_doorAccess.size() != graph.m_uDoorRegistryCount)
		return false;

	uint32_t src = kNavV2NoNode;
	Vector a{};
	if (!graph.SnapToRoutingSurface(vStart, src, a))
		return false;

	struct Target_t { size_t m_uIndex; uint32_t m_uNode; Vector m_vPos; };
	std::vector<Target_t> vTargets;
	vTargets.reserve(vGoals.size());
	const int iStartPad = NavV2AttachedPadOwner(graph.m_pAttachedRuntime.get(), src);
	for (size_t gi = 0; gi < vGoals.size(); ++gi)
	{
		uint32_t dst = kNavV2NoNode;
		Vector b{};
		if (!graph.SnapToRoutingSurface(vGoals[gi], dst, b, 72.f, UINT32_MAX, iStartPad, true)
			&& !graph.SnapToRoutingSurface(vGoals[gi], dst, b, 256.f, UINT32_MAX, iStartPad, true))
			continue;
		const bool bStartPad = iStartPad >= 0;
		const bool bDstPad = NavV2AttachedPadOwner(graph.m_pAttachedRuntime.get(), dst) >= 0;
		const bool bPotential = (!bStartPad && !bDstPad && src < graph.m_vNodeComp.size() && dst < graph.m_vNodeComp.size()
				&& graph.m_vNodeComp[src] == graph.m_vNodeComp[dst])
			|| src == dst || NavV2OverlayReachable(graph.m_pAttachedRuntime.get(), graph.m_vNodeComp, src, dst);
		if (!bPotential)
			continue;
		vTargets.push_back({ gi, dst, b });
	}
	if (vTargets.empty())
		return false;

	auto fHeuristic = [&](const Vector& p) -> float
	{
		float flBest = std::numeric_limits<float>::infinity();
		for (const auto& t : vTargets)
			flBest = std::min(flBest, (p - t.m_vPos).Length());
		return flBest;
	};

	auto& tScratch = NavV2PathScratch();
	const uint32_t uNodes = graph.m_uNodeCount;
	if (tScratch.m_vStamp.size() < uNodes)
	{
		const size_t uOld = tScratch.m_vStamp.size();
		tScratch.m_vCost.resize(uNodes);
		tScratch.m_vStamp.resize(uNodes);
		std::fill(tScratch.m_vStamp.begin() + ptrdiff_t(uOld), tScratch.m_vStamp.end(), 0u);
	}
	if (++tScratch.m_uGeneration == 0)
	{
		std::fill(tScratch.m_vStamp.begin(), tScratch.m_vStamp.end(), 0u);
		tScratch.m_uGeneration = 1;
	}
	const uint32_t uGen = tScratch.m_uGeneration;
	static thread_local std::vector<Vector> vNodePos;
	if (vNodePos.size() < uNodes)
		vNodePos.resize(uNodes);
	auto& vHeap = tScratch.m_vHeap;
	vHeap.clear();
	auto fCmp = [](const NavV2PathHeapEntry_t& x, const NavV2PathHeapEntry_t& y) { return x.m_flF > y.m_flF; };
	auto tri = [&](uint32_t n) -> const NavV2Tri_t& { return graph.m_vTiles[graph.m_vNodeTile[n]].m_vTris[graph.m_vNodeTri[n]]; };
	const auto pNodeHazards = GetNodeHazardCosts(graph);
	const bool bUseNodeHazards = pNodeHazards && pNodeHazards->size() == uNodes;
	const bool bHasHazards = bUseNodeHazards;

	// Generation-stamped intrusive per-node target lists (zero per-call allocs)
	// so multiple goals on one triangle are evaluated using their exact final leg.
	static thread_local std::vector<size_t> vGoalHead;
	static thread_local std::vector<uint32_t> vGoalStamp;
	static thread_local std::vector<size_t> vGoalNext;
	static thread_local uint32_t uGoalGen = 0;
	if (vGoalStamp.size() < uNodes)
	{
		const size_t uOld = vGoalStamp.size();
		vGoalHead.resize(uNodes, SIZE_MAX);
		vGoalStamp.resize(uNodes, 0u);
		std::fill(vGoalStamp.begin() + ptrdiff_t(uOld), vGoalStamp.end(), 0u);
	}
	if (++uGoalGen == 0)
	{
		std::fill(vGoalStamp.begin(), vGoalStamp.end(), 0u);
		uGoalGen = 1;
	}
	vGoalNext.resize(vTargets.size());
	for (size_t ti = 0; ti < vTargets.size(); ++ti)
	{
		const uint32_t n = vTargets[ti].m_uNode;
		if (n < uNodes)
		{
			vGoalNext[ti] = (vGoalStamp[n] == uGoalGen) ? vGoalHead[n] : SIZE_MAX;
			vGoalHead[n] = ti;
			vGoalStamp[n] = uGoalGen;
		}
	}

	size_t uFoundGoal = SIZE_MAX;
	float flFoundCost = std::numeric_limits<float>::infinity();
	tScratch.m_vStamp[src] = uGen;
	tScratch.m_vCost[src] = 0.f;
	vNodePos[src] = a;
	vHeap.push_back({ fHeuristic(a), 0.f, src });
	std::push_heap(vHeap.begin(), vHeap.end(), fCmp);

	while (!vHeap.empty())
	{
		std::pop_heap(vHeap.begin(), vHeap.end(), fCmp);
		const NavV2PathHeapEntry_t cur = vHeap.back();
		vHeap.pop_back();
		if (cur.m_flF >= flFoundCost)
			break;
		const uint32_t n = cur.m_uId;
		if (tScratch.m_vStamp[n] != uGen || cur.m_flG != tScratch.m_vCost[n])
			continue;
		const Vector p = vNodePos[n];
		const float flSrcScale = tri(n).m_iArea == kNavV2AreaCrouch ? 1.5f : 1.f;
		for (size_t ti = (vGoalStamp[n] == uGoalGen ? vGoalHead[n] : SIZE_MAX); ti != SIZE_MAX; ti = vGoalNext[ti])
		{
			const float flCand = cur.m_flG + (p - vTargets[ti].m_vPos).Length() * flSrcScale;
			if (flCand < flFoundCost)
			{
				flFoundCost = flCand;
				uFoundGoal = vTargets[ti].m_uIndex;
			}
		}
		if (cur.m_flF >= flFoundCost)
			break;
		NavV2ForEachOutgoingArc(n, uNodes, graph.m_offsets, graph.m_arcs, graph.m_pAttachedRuntime.get(),
			[&](uint32_t, const Arc& arc) -> bool
			{
				if (arc.to >= uNodes || !graph.m_vNodeKeep[arc.to])
					return true;
				if (!graph.DoorArcAllowed(arc, m_doorAccess))
					return true;
				const Vector enter = arc.action ? arc.left : (arc.left + arc.right) * 0.5f;
				const Vector exit = arc.action ? arc.right : enter;
				const float penalty = arc.action == kNavV2LinkDuckJump ? 60.f
					: arc.action == kNavV2LinkJump ? 48.f
					: (arc.action == kNavV2LinkDrop ? 16.f : 0.f);
				const float flStep = arc.action ? (exit - enter).Length() : 0.f;
				const float ngBase = cur.m_flG + (p - enter).Length() * flSrcScale + flStep + penalty;
				if (tScratch.m_vStamp[arc.to] == uGen && ngBase >= tScratch.m_vCost[arc.to])
					return true;
				float ng = ngBase;
				if (bHasHazards)
				{
					const float flHazard = (*pNodeHazards)[arc.to];
					if (!std::isfinite(flHazard))
						return true;
					if (flHazard > 0.f)
					{
						ng = ngBase + std::min(flHazard * 0.25f, 2000.f);
						if (tScratch.m_vStamp[arc.to] == uGen && ng >= tScratch.m_vCost[arc.to])
							return true;
					}
				}
				tScratch.m_vStamp[arc.to] = uGen;
				tScratch.m_vCost[arc.to] = ng;
				vNodePos[arc.to] = exit;
				vHeap.push_back({ ng + fHeuristic(exit), ng, arc.to });
				std::push_heap(vHeap.begin(), vHeap.end(), fCmp);
				return true;
			});
	}
	if (uFoundGoal == SIZE_MAX)
		return false;
	uOutGoalIndex = uFoundGoal;
	flOutCost = flFoundCost;
	return FindPath(vStart, vGoals[uFoundGoal], vOutPath);
}

bool CNavEngineV2::FindPath(const Vector& start, const Vector& goal, std::vector<NavV2Waypoint_t>& path) const
{
	if (!DoorTopologyUsable())
		return false;
	const auto& graph = m_cutGraph ? *m_cutGraph : *this;
	const auto pNodeHazards = GetNodeHazardCosts(graph);
	if (!graph.FindPathImpl(start, goal, path, m_vStaticHazards, m_vDynamicHazards, m_iLocalTeam, m_doorAccess, nullptr, pNodeHazards.get())) return false;
	// Only emitted waypoints need the live height. A* and funnel stay on the base layer.
	if (!m_floors.empty())
	{
		for (auto& point : path)
		{
			// Moving anchors carry platform-local coordinates resolved by the
			// attachment system; static floor lifts must not disturb them.
			if (!point.m_uPosHandle)
				point.pos.z = NavV2FloorHeight(point.pos, m_floors);
			if (point.action && !point.m_uLandingHandle)
				point.landing.z = NavV2FloorHeight(point.landing, m_floors);
		}
	}
	return true;
}

bool CNavEngineV2::HasNavmeshNear(const Vector& vPos, float flXYTolerance, float flZTolerance) const
{
	if (!IsReady())
		return false;
	const auto& graph = m_cutGraph ? *m_cutGraph : *this;
	if (!graph.m_uNodeCount || graph.m_offsets.size() != graph.m_uNodeCount + 1)
		return false;
	uint32_t uNode = kNavV2NoNode;
	Vector vPoint{};
	float flDist = 0.f;
	if (!graph.QueryNearestSurface(vPos.x, vPos.y, vPos.z - flZTolerance, vPos.z + flZTolerance, flXYTolerance,
		kNavV2NoNode, uNode, vPoint, flDist, m_floors, true))
		return false;
	return true;
}

bool CNavEngineV2::SnapToRoutingSurface(const Vector& p, uint32_t& node, Vector& point, float flDrop,
	uint32_t uOnlyComp, int iAllowPad, bool bDestination, float flRadiusXY) const
{
	if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
	const auto* pAttached = m_pAttachedRuntime.get();
	const bool bHasAttached = pAttached && !pAttached->m_vPads.empty();
	if ((m_iSpatialW <= 0 || m_iSpatialH <= 0 || m_vSpatialOffsets.empty()) && !bHasAttached) return false;
	const float flMinZ = p.z - flDrop;
	const float flMaxZ = p.z + m_flStepHeight + 4.f;
	float flBest2 = flRadiusXY * flRadiusXY + 1.f;
	float flBestDz = FLT_MAX;
	bool bFound = false;
	auto fConsider = [&](uint32_t uNode)
	{
		if (uNode >= m_vNodeKeep.size() || !m_vNodeKeep[uNode] || uNode >= m_vNodeTile.size())
			return;
		if (uOnlyComp != UINT32_MAX)
		{
			// Component fallback is static-only; attached pads have overlay-local
			// reachability and must not be matched by their placeholder component.
			if (NavV2AttachedPadOwner(m_pAttachedRuntime.get(), uNode) >= 0 || uNode >= m_vNodeComp.size() || m_vNodeComp[uNode] != uOnlyComp)
				return;
		}
		if (bDestination && pAttached)
		{
			const int iPad = NavV2AttachedPadOwner(m_pAttachedRuntime.get(), uNode);
			if (iPad >= 0 && iPad != iAllowPad && !pAttached->m_vPads[size_t(iPad)].m_bHasIncoming)
				return;
		}
		const uint32_t uTile = m_vNodeTile[uNode];
		const uint32_t uTri = m_vNodeTri[uNode];
		if (uTile >= m_vTiles.size() || uTri >= m_vTiles[uTile].m_vTris.size())
			return;
		const ClosestPoint_t cp = ClosestPointOnTriangleXY(m_vTiles[uTile].m_vTris[uTri], p.x, p.y);
		if (cp.m_flZ < flMinZ || cp.m_flZ > flMaxZ)
			return;
		const float flDz = std::fabs(cp.m_flZ - p.z);
		const float flEps = 1e-3f;
		const bool bBetter = cp.m_flDist2 < flBest2 - flEps
			|| (std::fabs(cp.m_flDist2 - flBest2) <= flEps && flDz < flBestDz - flEps);
		if (!bBetter)
			return;
		if (CrossesDoor(p, {cp.m_flX, cp.m_flY, cp.m_flZ})) return;
		flBest2 = cp.m_flDist2;
		flBestDz = flDz;
		node = uNode;
		point = { cp.m_flX, cp.m_flY, cp.m_flZ };
		bFound = true;
	};
	if (bHasAttached)
		for (const auto& pad : pAttached->m_vPads)
			for (uint32_t n = pad.m_uNodeBase; n < pad.m_uNodeBase + pad.m_uNodeCount; ++n)
				fConsider(n);
	if (m_iSpatialW > 0 && m_iSpatialH > 0 && !m_vSpatialOffsets.empty())
	{
		const int x0 = std::clamp(int(std::floor((p.x - flRadiusXY - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		const int x1 = std::clamp(int(std::floor((p.x + flRadiusXY - m_flSpatialMinX) / kSpatialCell)), 0, m_iSpatialW - 1);
		const int y0 = std::clamp(int(std::floor((p.y - flRadiusXY - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
		const int y1 = std::clamp(int(std::floor((p.y + flRadiusXY - m_flSpatialMinY) / kSpatialCell)), 0, m_iSpatialH - 1);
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
	return bFound;
}

bool CNavEngineV2::FindPathImpl(const Vector& start, const Vector& goal, std::vector<NavV2Waypoint_t>& path,
	const std::vector<NavV2HazardBox_t>& vStaticHazards, const std::vector<NavV2HazardBox_t>& vDynamicHazards, int iLocalTeam,
	const std::vector<DoorAccess_t>& access, const std::atomic<bool>* pCancel,
	const std::vector<float>* pNodeHazardCosts) const
{
	path.clear();
	if (access.size() != m_uDoorRegistryCount) return false;
	if (!IsReady() || !m_uNodeCount || m_offsets.size() != m_uNodeCount + 1) return false;
	auto tri = [&](uint32_t n) -> const NavV2Tri_t& { return m_vTiles[m_vNodeTile[n]].m_vTris[m_vNodeTri[n]]; };
	auto fPadIndexForNavNode = [&](uint32_t uNode) -> int
	{
		return NavV2AttachedPadOwner(m_pAttachedRuntime.get(), uNode);
	};
	auto snap = [&](const Vector& p, uint32_t& node, Vector& point, float flDrop = 72.f, uint32_t uOnlyComp = UINT32_MAX,
		int iAllowPad = -1, bool bDestination = false, float flRadiusXY = 48.f) -> bool
	{
		return SnapToRoutingSurface(p, node, point, flDrop, uOnlyComp, iAllowPad, bDestination, flRadiusXY);
	};
	uint32_t src, dst;
	Vector a, b;
	// Goal positions can be model centers above their walkable floor (e.g. a
	// payload cart origin ~97hu above the track). Try the normal drop window
	// first, then a downward-only fallback for elevated world objectives.
	// Keep XY snap tight (48hu) so cut-away/blocked regions fail closed instead
	// of silently snapping onto an adjacent floor across a cut gap.
	if (!snap(start, src, a)) return false;
	const int iStartPad = fPadIndexForNavNode(src);
	if (!snap(goal, dst, b, 72.f, UINT32_MAX, iStartPad, true)
		&& !snap(goal, dst, b, 256.f, UINT32_MAX, iStartPad, true))
		return false;
	{
		const bool bStartPad = fPadIndexForNavNode(src) >= 0;
		const bool bDstPad = fPadIndexForNavNode(dst) >= 0;
		bool bPotential = false;
		if (!bStartPad && !bDstPad && src < m_vNodeComp.size() && dst < m_vNodeComp.size()
			&& m_vNodeComp[src] == m_vNodeComp[dst])
			bPotential = true;
		else if (src == dst || NavV2OverlayReachable(m_pAttachedRuntime.get(), m_vNodeComp, src, dst))
			bPotential = true;
		if (!bPotential)
		{
			// Objectives often sit on a small decorative pedestal/stand surface
			// whose navmesh island is disconnected from playable floor (e.g. a CTF
			// flag on a raised stand). Only when the intended destination is
			// incompatible do we prefer a nearby surface in the start component.
			uint32_t uAltNode = kNavV2NoNode;
			Vector vAltPoint{};
			if (!bStartPad
				&& (snap(goal, uAltNode, vAltPoint, 72.f, m_vNodeComp[src], iStartPad, true)
					|| snap(goal, uAltNode, vAltPoint, 256.f, m_vNodeComp[src], iStartPad, true)))
			{
				dst = uAltNode;
				b = vAltPoint;
			}
			else
				return false;
		}
	}
	// Incoming arc is the state: arriving via different sides of a long triangle
	// must not discard the cheaper exit. Midpoints are used only for search cost.
	// Scratch buffers are reused per thread with generation stamps so a query
	// only touches the states it actually visits.
	auto& tScratch = NavV2PathScratch();
	const uint32_t root = uint32_t(m_arcs.size());
	const uint32_t uStates = root + 1;
	if (tScratch.m_vStamp.size() < uStates)
	{
		const size_t uOld = tScratch.m_vStamp.size();
		tScratch.m_vCost.resize(uStates);
		tScratch.m_vParent.resize(uStates);
		tScratch.m_vStamp.resize(uStates);
		std::fill(tScratch.m_vStamp.begin() + ptrdiff_t(uOld), tScratch.m_vStamp.end(), 0u);
	}
	if (++tScratch.m_uGeneration == 0)
	{
		std::fill(tScratch.m_vStamp.begin(), tScratch.m_vStamp.end(), 0u);
		tScratch.m_uGeneration = 1;
	}
	const uint32_t uGen = tScratch.m_uGeneration;
	auto fSeen = [&](uint32_t id) { return tScratch.m_vStamp[id] == uGen; };
	auto fSet = [&](uint32_t id, float flCost, uint32_t uParent)
	{
		tScratch.m_vStamp[id] = uGen;
		tScratch.m_vCost[id] = flCost;
		tScratch.m_vParent[id] = uParent;
	};
	auto& vHeap = tScratch.m_vHeap;
	vHeap.clear();
	auto fHeapCmp = [](const NavV2PathHeapEntry_t& x, const NavV2PathHeapEntry_t& y) { return x.m_flF > y.m_flF; };
	auto fPush = [&](float flF, float flG, uint32_t id)
	{
		vHeap.push_back({ flF, flG, id });
		std::push_heap(vHeap.begin(), vHeap.end(), fHeapCmp);
	};
	fSet(root, 0.f, kNavV2NoNode);
	fPush((a-b).Length(), 0.f, root);
	const bool bUseNodeHazards = pNodeHazardCosts && pNodeHazardCosts->size() == m_uNodeCount;
	const bool bHasHazards = bUseNodeHazards || !vStaticHazards.empty() || !vDynamicHazards.empty();
	uint32_t last = kNavV2NoNode;
	uint32_t uPops = 0;
	while (!vHeap.empty())
	{
		if (pCancel && (uPops++ & 63u) == 0 && pCancel->load(std::memory_order_relaxed))
			return false;
		std::pop_heap(vHeap.begin(), vHeap.end(), fHeapCmp);
		const NavV2PathHeapEntry_t tEntry = vHeap.back();
		vHeap.pop_back();
		const uint32_t id = tEntry.m_uId;
		const float g = tEntry.m_flG;
		if (!fSeen(id) || g != tScratch.m_vCost[id]) continue;
		const uint32_t n = id == root ? src : m_arcs[id].to;
		if (n == dst) { last = id; break; }
		const Vector p = id == root ? a : (m_arcs[id].action ? m_arcs[id].right : (m_arcs[id].left + m_arcs[id].right) * .5f);
		const float flSrcScale = tri(n).m_iArea == kNavV2AreaCrouch ? 1.5f : 1.f;
		auto fVisitArc = [&](uint32_t i)
		{
			const auto& arc = m_arcs[i];
			if (!DoorArcAllowed(arc, access)) return;
			const Vector enter = arc.action ? arc.left : (arc.left + arc.right) * 0.5f;
			const Vector exit = arc.action ? arc.right : enter;
			const float penalty = arc.action == kNavV2LinkDuckJump ? 60.f : arc.action == kNavV2LinkJump ? 48.f : (arc.action == kNavV2LinkDrop ? 16.f : 0.f);
			const float flStep = arc.action ? (exit - enter).Length() : 0.f;
			const float ngBase = g + (p - enter).Length() * flSrcScale + flStep + penalty;
			if (fSeen(i) && ngBase >= tScratch.m_vCost[i]) return;
			float ng = ngBase;
			if (bHasHazards)
			{
				float flHazard = 0.f;
				if (bUseNodeHazards)
					flHazard = (*pNodeHazardCosts)[arc.to];
				else
				{
					const auto& tDest = tri(arc.to);
					const Vector vDestCenter = (tDest.m_vA + tDest.m_vB + tDest.m_vC) / 3.f;
					flHazard = NavV2HazardCost(vStaticHazards, vDynamicHazards, iLocalTeam, vDestCenter);
				}
				if (!std::isfinite(flHazard))
					return;
				if (flHazard > 0.f)
				{
					ng = ngBase + std::min(flHazard * 0.25f, 2000.f);
					if (fSeen(i) && ng >= tScratch.m_vCost[i]) return;
				}
			}
			fSet(i, ng, id);
			fPush(ng + (exit-b).Length(), ng, i);
		};
		NavV2ForEachOutgoingArc(n, m_uNodeCount, m_offsets, m_arcs, m_pAttachedRuntime.get(),
			[&](uint32_t i, const Arc&) -> bool
			{
				fVisitArc(i);
				return true;
			});	}
	if (last == kNavV2NoNode) return false;
	auto& route = tScratch.m_vRoute;
	route.clear();
	for (; last != root; last = tScratch.m_vParent[last]) route.push_back(last);
	std::reverse(route.begin(), route.end());
	bool crouch = tri(src).m_iArea == kNavV2AreaCrouch;
	auto& portals = tScratch.m_vPortals;
	portals.clear();
	auto fPadOwner = [&](uint32_t uNode) -> int
	{
		return NavV2AttachedPadOwner(m_pAttachedRuntime.get(), uNode);
	};
	bool anchorsValid = true;
	auto fAnchorOwner = [&](int iPad, const Vector& vWorld, uint32_t& uHandle, Vector& vLocal)
	{
		uHandle = 0;
		vLocal = {};
		if (iPad < 0)
			return;
		const auto& pad = m_pAttachedRuntime->m_vPads[size_t(iPad)];
		if (pad.m_bValid && pad.m_uHandle && NavV2WorldToAttachedLocal(pad.m_tLastTransform, vWorld, vLocal))
			uHandle = pad.m_uHandle;
		else
			anchorsValid = false;
	};
	auto fPushPoint = [&](const Vector& vPos, int iOwner, bool bCrouch)
	{
		NavV2Waypoint_t wp{};
		wp.pos = vPos;
		wp.crouch = bCrouch;
		fAnchorOwner(iOwner, vPos, wp.m_uPosHandle, wp.m_vPosLocal);
		path.push_back(wp);
	};
	int iCurOwner = fPadOwner(src);
	auto flush = [&](const Vector& end, int iEndOwner)
	{
		portals.push_back({ end, end, iEndOwner });
		Vector apex = a, left = a, right = a;
		int iLeftOwner = iCurOwner;
		int iRightOwner = iCurOwner;
		size_t li = 0, ri = 0;
		for (size_t i = 0; i < portals.size(); ++i)
		{
			const Vector& l = portals[i].m_vLeft;
			const Vector& r = portals[i].m_vRight;
			const int iPortalOwner = portals[i].m_iOwnerPad;
			if (NavTurn(apex, right, r) >= 0.f)
			{
				if (apex.DistTo2D(right) < .01f || NavTurn(apex, left, r) < 0.f)
				{
					right = r; ri = i; iRightOwner = iPortalOwner;
				}
				else
				{
					fPushPoint(left, iLeftOwner, crouch);
					apex = right = left; iRightOwner = iLeftOwner;
					i = ri = li; continue;
				}
			}
			if (NavTurn(apex, left, l) <= 0.f)
			{
				if (apex.DistTo2D(left) < .01f || NavTurn(apex, right, l) > 0.f)
				{
					left = l; li = i; iLeftOwner = iPortalOwner;
				}
				else
				{
					fPushPoint(right, iRightOwner, crouch);
					apex = left = right; iLeftOwner = iRightOwner;
					i = li = ri;
				}
			}
		}
		const uint32_t owner = iEndOwner < 0 ? 0 : m_pAttachedRuntime->m_vPads[size_t(iEndOwner)].m_uHandle;
		if (path.empty() || path.back().action || path.back().m_uPosHandle != owner || (path.back().pos-end).Length() > .01f)
			fPushPoint(end, iEndOwner, crouch);
		portals.clear();
		a = end;
		iCurOwner = iEndOwner;
	};
	uint32_t uFromNode = src;
	for (auto id : route)
	{
		const auto& arc = m_arcs[id];
		const uint32_t uToNode = arc.to;
		const int iFromOwner = fPadOwner(uFromNode);
		const int iToOwner = fPadOwner(uToNode);
		const bool nextCrouch = tri(arc.to).m_iArea == kNavV2AreaCrouch;
		if (arc.action == kNavV2LinkStep && iFromOwner < 0 && iToOwner < 0)
		{
			portals.push_back({ arc.left, arc.left, iFromOwner });
			portals.push_back({ arc.right, arc.right, iToOwner });
			if (nextCrouch != crouch)
			{
				flush(arc.right, iToOwner);
				path.back().crouch = true;
			}
		}
		else if (arc.action)
		{
			flush(arc.left, iFromOwner);
			// Keep both sides of a moving step, even when the two surfaces coincide.
			path.back().action = arc.action;
			path.back().landing = arc.right;
			fAnchorOwner(iToOwner, arc.right, path.back().m_uLandingHandle, path.back().m_vLandingLocal);
			path.back().crouch |= nextCrouch || arc.action == kNavV2LinkDuckJump;
			a = arc.right;
			iCurOwner = iToOwner;
			fPushPoint(a, iToOwner, nextCrouch);
		}
		else if (nextCrouch != crouch)
		{
			const int iEdgeOwner = iFromOwner >= 0 ? iFromOwner : iToOwner;
			flush((arc.left + arc.right) * .5f, iEdgeOwner);
			path.back().crouch = true;
		}
		else
		{
			// Navmesh is eroded by the exact 24 hu hull half-width, so raw portal
			// corners sit flush against walls. Inset walk portals by 1 hu so a
			// funnel corner never grazes a wall/corner edge. Jump/drop links keep
			// their raw anchor points above.
			Vector left = arc.left, right = arc.right;
			const float flWidth = (right - left).Length2D();
			if (flWidth > 0.01f)
			{
				constexpr float kCornerPadding = 1.f;
				const float flPad = std::min(kCornerPadding, flWidth * 0.25f);
				const float t = flPad / flWidth;
				const Vector vDelta = right - left;
				left = left + vDelta * t;
				right = right - vDelta * t;
			}
			const int iEdgeOwner = iFromOwner >= 0 ? iFromOwner : iToOwner;
			portals.push_back({ left, right, iEdgeOwner });
		}
		crouch = nextCrouch;
		uFromNode = uToNode;
	}
	flush(b, fPadOwner(dst));
	if (!anchorsValid)
	{
		path.clear();
		return false;
	}
	path.erase(std::unique(path.begin(), path.end(), [](const auto& x, const auto& y)
	{
		return !x.action && !y.action && x.crouch == y.crouch
			&& x.m_uPosHandle == y.m_uPosHandle
			&& (x.pos - y.pos).Length() < .1f
			&& (!x.m_uPosHandle || (x.m_vPosLocal - y.m_vPosLocal).Length() < .1f);
	}), path.end());
	// Includes the zero-arc case, funnel shortcuts and every off-mesh landing.
	Vector previous = start;
	for (const auto& wp : path)
	{
		if (CrossesDoor(previous, wp.pos) || (wp.action && wp.action != kNavV2LinkDoor && CrossesDoor(wp.pos, wp.landing)))
		{
			path.clear();
			return false;
		}
		previous = wp.action ? wp.landing : wp.pos;
	}
	return true;
}

bool CNavEngineV2::ValidateAttachedTransition(uint8_t action, uint32_t fromHandle, const Vector& from,
	uint32_t toHandle, const Vector& to) const
{
	if (!m_cutGraph || !m_pAttachedRoot || !m_cutGraph->IsReady() || !action || fromHandle == toHandle)
		return false;
	const auto& graph = *m_cutGraph;
	const auto* rt = graph.m_pAttachedRuntime.get();
	if (!rt || rt->m_uDefsRevision != m_pAttachedRoot->m_uDefsRevision)
		return false;
	auto matchesOwner = [&](uint32_t node, uint32_t handle)
	{
		if (node >= graph.m_uNodeCount || node >= graph.m_vNodeKeep.size() || !graph.m_vNodeKeep[node])
			return false;
		const int owner = NavV2AttachedPadOwner(rt, node);
		if (owner < 0)
			return handle == 0;
		const auto& pad = rt->m_vPads[size_t(owner)];
		return handle && pad.m_uHandle == handle && pad.m_bValid && pad.m_bHasTransform;
	};
	auto nearEndpoint = [&](const Vector& point, const Vector& arcPoint, uint32_t handle)
	{
		// Half a 32 hu edge sample; allow two heightfield cells of vertical drift.
		const float z = handle ? arcPoint.z : NavV2FloorHeight(arcPoint, m_floors);
		return point.DistTo2DSqr(arcPoint) <= 16.f * 16.f && std::fabs(point.z - z) <= 2.f * kCellHeight;
	};
	for (uint32_t node : rt->m_vDynFrom)
	{
		if (node >= rt->m_vDynHead.size() || !matchesOwner(node, fromHandle))
			continue;
		for (uint32_t id = rt->m_vDynHead[node]; id != kNavV2NoNode; id = rt->m_vDynNext[id - rt->m_uBaseArcCount])
		{
			if (id < rt->m_uBaseArcCount || id >= graph.m_arcs.size() || id - rt->m_uBaseArcCount >= rt->m_vDynNext.size())
				return false;
			const auto& arc = graph.m_arcs[id];
			if (arc.action == action && matchesOwner(arc.to, toHandle)
				&& nearEndpoint(from, arc.left, fromHandle) && nearEndpoint(to, arc.right, toHandle))
				return true;
		}
	}
	return false;
}

std::string CNavEngineV2::RunBenchmark(int iIterations) const
{
	if (!IsReady() || !m_uNodeCount || m_vNodeTile.size() < m_uNodeCount)
		return "V2 not ready";
	iIterations = std::clamp(iIterations, 1, 20);
	const CNavEngineV2& active = m_cutGraph ? *m_cutGraph : *this;

	// Sample endpoints from the active graph's main connected region. Team
	// visualizer cuts intentionally seal enemy spawn rooms into small islands;
	// testing those as random route endpoints reports expected blockers as
	// pathfinder misses. Keep island count visible as a diagnostic.
	const uint32_t uActiveNodes = active.m_uNodeCount;
	std::vector<uint32_t> vParent(uActiveNodes), vRank(uActiveNodes, 0);
	for (uint32_t i = 0; i < uActiveNodes; ++i)
		vParent[i] = i;
	auto fFind = [&](uint32_t x)
	{
		while (vParent[x] != x)
		{
			vParent[x] = vParent[vParent[x]];
			x = vParent[x];
		}
		return x;
	};
	auto fUnite = [&](uint32_t a, uint32_t b)
	{
		a = fFind(a); b = fFind(b);
		if (a == b) return;
		if (vRank[a] < vRank[b]) std::swap(a, b);
		vParent[b] = a;
		if (vRank[a] == vRank[b]) ++vRank[a];
	};
	if (active.m_offsets.size() == size_t(uActiveNodes) + 1)
	{
		for (uint32_t u = 0; u < uActiveNodes; ++u)
			NavV2ForEachOutgoingArc(u, uActiveNodes, active.m_offsets, active.m_arcs, active.m_pAttachedRuntime.get(),
				[&](uint32_t, const Arc& arc) -> bool
				{
					if (arc.to < uActiveNodes && active.DoorArcAllowed(arc, m_doorAccess))
						fUnite(u, arc.to);
					return true;
				});
	}
	std::vector<uint32_t> vSizes(uActiveNodes, 0);
	for (uint32_t n = 0; n < uActiveNodes && n < active.m_vNodeKeep.size(); ++n)
		if (active.m_vNodeKeep[n])
			++vSizes[fFind(n)];
	uint32_t uMainRoot = kNavV2NoNode, uMainSize = 0;
	for (uint32_t n = 0; n < uActiveNodes; ++n)
		if (vSizes[n] > uMainSize)
		{
			uMainSize = vSizes[n];
			uMainRoot = n;
		}
	std::vector<uint8_t> vInMain(uActiveNodes, 0);
	size_t nIslandNodes = 0;
	for (uint32_t n = 0; n < uActiveNodes && n < active.m_vNodeKeep.size(); ++n)
	{
		if (!active.m_vNodeKeep[n])
			continue;
		if (fFind(n) == uMainRoot)
			vInMain[n] = 1;
		else
			++nIslandNodes;
	}

	std::vector<Vector> centers;
	std::vector<uint32_t> centerNodes;
	centers.reserve(active.m_uNodeCount);
	centerNodes.reserve(active.m_uNodeCount);
	for (uint32_t n = 0; n < active.m_uNodeCount; ++n)
	{
		if (n < active.m_vNodeKeep.size() && !active.m_vNodeKeep[n])
			continue;
		if (active.m_offsets.size() == size_t(active.m_uNodeCount) + 1
			&& n < vInMain.size() && !vInMain[n])
			continue;
		const uint32_t ti = active.m_vNodeTile[n], triI = active.m_vNodeTri[n];
		if (ti >= active.m_vTiles.size() || triI >= active.m_vTiles[ti].m_vTris.size())
			continue;
		const auto& t = active.m_vTiles[ti].m_vTris[triI];
		centers.push_back((t.m_vA + t.m_vB + t.m_vC) / 3.f);
		centerNodes.push_back(n);
	}
	if (centers.size() < 4)
		return "V2 too few walkable nodes";
	// Reused directed-reachability BFS: sample only pairs the drop/jump graph
	// can actually connect, so one-way drops do not look like pathfinder misses.
	std::vector<uint32_t> vSeen(active.m_uNodeCount ? active.m_uNodeCount : 0, 0);
	std::vector<uint32_t> vQueue;
	vQueue.reserve(active.m_uNodeCount);
	uint32_t uGeneration = 0;
	auto fReach = [&](uint32_t uFrom, uint32_t uTo) -> bool
	{
		if (uFrom >= active.m_uNodeCount || uTo >= active.m_uNodeCount
			|| active.m_offsets.size() < active.m_uNodeCount + 1)
			return false;
		if (++uGeneration == 0)
		{
			std::fill(vSeen.begin(), vSeen.end(), 0);
			uGeneration = 1;
		}
		vQueue.clear();
		vQueue.push_back(uFrom);
		vSeen[uFrom] = uGeneration;
		for (size_t i = 0; i < vQueue.size(); ++i)
		{
			const uint32_t u = vQueue[i];
			bool bFoundTarget = false;
			NavV2ForEachOutgoingArc(u, active.m_uNodeCount, active.m_offsets, active.m_arcs, active.m_pAttachedRuntime.get(),
				[&](uint32_t, const Arc& arc) -> bool
				{
					const uint32_t v = arc.to;
					if (v >= active.m_uNodeCount || vSeen[v] == uGeneration || !active.DoorArcAllowed(arc, m_doorAccess))
						return true;
					if (v == uTo)
					{
						bFoundTarget = true;
						return false;
					}
					vSeen[v] = uGeneration;
					vQueue.push_back(v);
					return true;
				});
			if (bFoundTarget)
				return true;
		}
		return false;
	};
	const int iPairs = std::min<int>(128, int(centers.size()));
	std::vector<std::pair<Vector, Vector>> pairs;
	pairs.reserve(size_t(iPairs));
	uint64_t uSeed = 0x9e3779b97f4a7c15ull;
	auto fNext = [&]() -> uint32_t
	{
		uSeed = uSeed * 6364136223846793005ull + 1442695040888963407ull;
		return uint32_t(uSeed >> 32);
	};
	for (int attempts = 0; attempts < iPairs * 32 && int(pairs.size()) < iPairs; ++attempts)
	{
		const uint32_t a = fNext() % uint32_t(centers.size());
		uint32_t b = fNext() % uint32_t(centers.size());
		if (b == a) b = (b + 1) % uint32_t(centers.size());
		if (!fReach(centerNodes[a], centerNodes[b]))
			continue;
		pairs.emplace_back(centers[a], centers[b]);
	}
	while (int(pairs.size()) < iPairs)
	{
		const uint32_t a = fNext() % uint32_t(centers.size());
		uint32_t b = fNext() % uint32_t(centers.size());
		if (b == a) b = (b + 1) % uint32_t(centers.size());
		pairs.emplace_back(centers[a], centers[b]);
	}
	auto& tScratch = NavV2PathScratch();
	const size_t nScratchBefore = tScratch.m_vCost.capacity() * sizeof(float)
		+ tScratch.m_vParent.capacity() * sizeof(uint32_t)
		+ tScratch.m_vStamp.capacity() * sizeof(uint32_t)
		+ tScratch.m_vHeap.capacity() * sizeof(NavV2PathHeapEntry_t)
		+ tScratch.m_vRoute.capacity() * sizeof(uint32_t)
		+ tScratch.m_vPortals.capacity() * sizeof(NavV2Portal_t);
	std::vector<NavV2Waypoint_t> path;
	path.reserve(64);
	for (int i = 0; i < std::min<int>(16, iPairs); ++i)
		FindPath(pairs[size_t(i)].first, pairs[size_t(i)].second, path);
	const size_t nScratchAfterWarm = tScratch.m_vCost.capacity() * sizeof(float)
		+ tScratch.m_vParent.capacity() * sizeof(uint32_t)
		+ tScratch.m_vStamp.capacity() * sizeof(uint32_t)
		+ tScratch.m_vHeap.capacity() * sizeof(NavV2PathHeapEntry_t)
		+ tScratch.m_vRoute.capacity() * sizeof(uint32_t)
		+ tScratch.m_vPortals.capacity() * sizeof(NavV2Portal_t);
	std::vector<double> times;
	times.reserve(pairs.size() * size_t(iIterations));
	std::vector<uint8_t> pairFailed(pairs.size(), 0);
	size_t nSuccess = 0, nWaypoints = 0;
	const auto tStart = std::chrono::steady_clock::now();
	for (int it = 0; it < iIterations; ++it)
	{
		for (size_t pi = 0; pi < pairs.size(); ++pi)
		{
			const auto& [a, b] = pairs[pi];
			const auto t0 = std::chrono::steady_clock::now();
			const bool bOk = FindPath(a, b, path);
			const auto t1 = std::chrono::steady_clock::now();
			times.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
			if (bOk)
			{
				++nSuccess;
				nWaypoints += path.size();
			}
			else
				pairFailed[pi] = 1;
		}
	}
	const auto tEnd = std::chrono::steady_clock::now();
	std::sort(times.begin(), times.end());
	auto fPct = [&](double flPct) -> double
	{
		if (times.empty()) return 0.0;
		const size_t uIdx = std::min(times.size() - 1, size_t(flPct * double(times.size() - 1)));
		return times[uIdx];
	};
	const double flMean = !times.empty() ? std::accumulate(times.begin(), times.end(), 0.0) / double(times.size()) : 0.0;
	// Classify each distinct failed pair once, outside the timed loop. A route
	// that is impossible in the directed drop graph is not a pathfinder miss.
	size_t nFailedPairs = 0, nUnreachable = 0, nEndpoint = 0, nComponent = 0, nOther = 0;
	for (size_t pi = 0; pi < pairs.size(); ++pi)
	{
		if (!pairFailed[pi])
			continue;
		++nFailedPairs;
		auto fSnap = [&](const Vector& p, uint32_t& uNode) -> bool
		{
			if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
				return false;
			Vector vPoint{};
			float flDist = 0.f;
			return active.QueryNearestSurface(p.x, p.y, p.z - 72.f, p.z + active.m_flStepHeight + 4.f, 48.f,
				kNavV2NoNode, uNode, vPoint, flDist)
				&& uNode < active.m_vNodeKeep.size() && active.m_vNodeKeep[uNode];
		};
		uint32_t uSrc = kNavV2NoNode, uDst = kNavV2NoNode;
		if (!fSnap(pairs[pi].first, uSrc) || !fSnap(pairs[pi].second, uDst))
			++nEndpoint;
		else
		{
			const bool bCompBridge = NavV2OverlayReachable(active.m_pAttachedRuntime.get(),
				active.m_vNodeComp, uSrc, uDst);
			if (active.m_vNodeComp[uSrc] != active.m_vNodeComp[uDst] && !bCompBridge)
				++nComponent;
			else if (!fReach(uSrc, uDst))
				++nUnreachable;
			else
				++nOther;
		}
	}
	size_t nTriangles = 0;
	for (const auto& tile : active.m_vTiles)
		nTriangles += tile.m_vTris.size();
	const size_t nGraphBytes = nTriangles * sizeof(NavV2Tri_t)
		+ active.m_vEdges.size() * sizeof(NavV2Edge_t)
		+ active.m_vExtraWalkPortals.size() * sizeof(WalkPortal_t)
		+ active.m_arcs.size() * sizeof(Arc)
		+ active.m_offsets.size() * sizeof(uint32_t)
		+ active.m_vTiles.size() * sizeof(NavV2Tile_t)
		+ active.m_vNodeTile.size() * sizeof(uint16_t)
		+ active.m_vNodeTri.size() * sizeof(uint16_t)
		+ active.m_vNodeComp.size() * sizeof(uint32_t)
		+ active.m_vNodeKeep.size() + active.m_vNodeTier.size()
		+ active.m_vSpatialOffsets.size() * sizeof(uint32_t)
		+ active.m_vSpatialNodes.size() * sizeof(uint32_t)
		+ active.m_vLinks.size() * sizeof(NavV2Link_t)
		+ active.m_vCutBaseStart.size() * sizeof(uint16_t)
		+ active.m_vCutBaseCount.size() * sizeof(uint16_t);
	size_t nBaseRetainedBytes = 0;
	if (m_cutGraph)
	{
		size_t nBaseTris = 0;
		for (const auto& tile : m_vTiles)
			nBaseTris += tile.m_vTris.size();
		nBaseRetainedBytes = nBaseTris * sizeof(NavV2Tri_t)
			+ m_vEdges.size() * sizeof(NavV2Edge_t)
			+ m_vExtraWalkPortals.size() * sizeof(WalkPortal_t)
			+ m_arcs.size() * sizeof(Arc)
			+ m_offsets.size() * sizeof(uint32_t)
			+ m_vLinks.size() * sizeof(NavV2Link_t)
			+ m_vTiles.size() * sizeof(NavV2Tile_t)
			+ m_vNodeTile.size() * sizeof(uint16_t)
			+ m_vNodeTri.size() * sizeof(uint16_t)
			+ m_vNodeComp.size() * sizeof(uint32_t)
			+ m_vNodeKeep.size()
			+ m_vNodeTier.size()
			+ m_vSpatialOffsets.size() * sizeof(uint32_t)
			+ m_vSpatialNodes.size() * sizeof(uint32_t);
	}
	size_t nMoveLinearDoorCuts = 0;
	if (I::ClientEntityList)
	{
		for (int index : m_closedDoors)
		{
			auto* pEnt = reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(index));
			if (pEnt && IsMoveLinearEntity(pEnt))
				++nMoveLinearDoorCuts;
		}
	}
	size_t nScriptCuts = 0;
	int nCutDoorAccess = 0, nCutDoorTrigger = 0;
	int nCutUnmatched = 0, nCutGone = 0, nCutDormant = 0, nCutStuck = 0, nCutTeamBlocked = 0;
	int nDoorLiveClear = 0;
	for (const auto& a : m_doorAccess)
		if (a.directions == (kNavV2DoorFromNegative | kNavV2DoorFromPositive)) ++nDoorLiveClear;
	CTFPlayer* pDiagLocal = H::Entities.GetLocal();
	for (size_t oi = 0; oi < m_vScriptObstacles.size(); ++oi)
	{
		const auto& ob = m_vScriptObstacles[oi];
		nScriptCuts += ob.m_bActiveCut ? 1 : 0;
		if (ob.m_bActiveCut && ob.m_bDoor && pDiagLocal && I::ClientEntityList)
		{
			auto* pEnt = reinterpret_cast<CBaseEntity*>(I::ClientEntityList->GetClientEntity(ob.m_iEntIndex));
			if (ClosedDoorOpenDirections(ob, int(oi), m_iLocalTeam))
				nCutDoorAccess++;
			if (std::any_of(m_vScriptTriggers.begin(), m_vScriptTriggers.end(), [&](const auto& t) {
				return std::find(t.m_vOpenObstacles.begin(), t.m_vOpenObstacles.end(), int(oi)) != t.m_vOpenObstacles.end(); }))
				nCutDoorTrigger++;
			if (ob.m_iEntIndex <= 0)
				nCutUnmatched++;
			else if (!pEnt || !ob.m_uEntHandle || uint32_t(pEnt->GetRefEHandle().ToInt()) != ob.m_uEntHandle)
				nCutGone++;
			else if (pEnt->IsDormant())
				nCutDormant++;
			if (std::find(m_closedDoors.begin(), m_closedDoors.end(), ob.m_iEntIndex) != m_closedDoors.end())
				nCutStuck++;
			if (DoorBlockedByTeamOwner(ob, int(oi), pDiagLocal->m_iTeamNum()))
				nCutTeamBlocked++;
		}
	}
	int nTrigTeam[4] = {};
	int nOpenTrig = 0, nOpenObs = 0;
	for (const auto& trig : m_vScriptTriggers)
	{
		if (trig.m_iTeam == 0) nTrigTeam[0]++;
		else if (trig.m_iTeam == 2) nTrigTeam[1]++;
		else if (trig.m_iTeam == 3) nTrigTeam[2]++;
		else nTrigTeam[3]++;
		if (!trig.m_vOpenObstacles.empty())
		{
			nOpenTrig++;
			nOpenObs += int(trig.m_vOpenObstacles.size());
		}
	}
	std::string sCutModels;
	for (const auto& ob : m_vScriptObstacles)
	{
		if (!ob.m_bActiveCut)
			continue;
		if (!sCutModels.empty())
			sCutModels += ',';
		sCutModels += ob.m_sModel;
	}
	std::string sPads;
	if (m_cutGraph && !m_cutGraph->m_vCutPadRefs.empty())
	{
		const auto& g = *m_cutGraph;
		struct PadSum { double z = 0; int n = 0; int keep = 0; };
		std::unordered_map<uint32_t, PadSum> sums;
		std::vector<uint8_t> isPad(g.m_uNodeCount, 0);
		for (const auto& ref : g.m_vCutPadRefs)
		{
			if (ref.m_uTile >= g.m_vTiles.size())
				continue;
			const auto& tile = g.m_vTiles[ref.m_uTile];
			for (uint32_t j = 0; j < ref.m_uCount; ++j)
			{
				const uint32_t uNode = tile.m_uNodeBase + ref.m_uStart + j;
				if (uNode >= g.m_uNodeCount)
					continue;
				isPad[uNode] = 1;
				auto& s = sums[ref.m_uTop];
				const auto& tr = tile.m_vTris[ref.m_uStart + j];
				s.z += (tr.m_vA.z + tr.m_vB.z + tr.m_vC.z) / 3.0;
				s.n++;
				s.keep += g.m_vNodeKeep[uNode] ? 1 : 0;
			}
		}
		int nPadLinks = 0;
		for (const auto& l : g.m_vLinks)
			if (l.m_uFrom < isPad.size() && l.m_uTo < isPad.size() && (isPad[l.m_uFrom] || isPad[l.m_uTo]))
				++nPadLinks;
		sPads = std::format(" pads={} padLinks={} [", sums.size(), nPadLinks);
		bool bFirst = true;
		for (const auto& [uTop, s] : sums)
		{
			if (!bFirst) sPads += ';';
			bFirst = false;
			sPads += std::format("{:.0f}:{}/{}", s.n ? s.z / s.n : 0.0, s.keep, s.n);
		}
		sPads += ']';
	}
	size_t nFloorProps = 0, nFlatCaps = 0, nCapProps = 0;
	std::string capBounds;
	for (const auto& [id, prop] : m_trackedCutEnts)
	{
		nFloorProps += prop.m_bWalkableFloor;
		const Vector center = (prop.m_tCut.mins + prop.m_tCut.maxs) * 0.5f;
		for (const auto& cp : m_vControlPoints)
		{
			if (center.DistTo2DSqr(cp.m_vPos) > 16.f * 16.f || std::fabs(prop.m_tCut.maxs.z - cp.m_vPos.z) > m_flStepHeight)
				continue;
			++nCapProps;
			nFlatCaps += prop.m_bWalkableFloor;
			if (capBounds.empty())
			{
				const Vector size = prop.m_vMaxs - prop.m_vMins;
				capBounds = std::format(" capSize={:.1f}x{:.1f}x{:.1f} capZ={:.2f}", size.x, size.y, size.z, prop.m_tCut.maxs.z);
			}
			break;
		}
	}
	const NavV2AttachedRoot_t* pAttachedRoot = m_pAttachedRoot.get();
	const NavV2AttachedRuntime_t* pAttachedActive = active.m_pAttachedRuntime.get();
	return std::format("V2 map={} team={} nodes={} tris={} arcs={} links={} tiles={} graphKB={:.1f} baseKB={:.1f} scratchKB={:.1f} scratchGrew={} paths={} iters={} ok={} avgWaypoints={:.1f} totalMs={:.2f} meanUs={:.1f} p50Us={:.1f} p95Us={:.1f} cacheHit={} loadMs={:.2f} bakeMs={:.2f} finalizeMs={:.2f} cutGraph={} cuts={} tops={} doorCuts={} mlDoorCuts={} mlModels={} scriptObs={} scriptTrig={} scriptCuts={} cutModels={} trigT={}/{}/{}/{} openT={}/{} cutOpen={}/{} cutWhy={}/{}/{}/{}/{}{} entityNotify={} doorWake={} doorRemoved={} doorReleased={} doorRebind={} cutWorkers={} doorLiveClear={} doorProbe={}/{} islands={} floorProps={} flatCaps={}/{} failed={} unreachable={} endpoint={} component={} other={} attachNotify={} attachApply={} attachReconcile={} attachWorkerBuilds={} attachPads={} attachDynArcs={} attachConnectedPads={} hullRej={} dynRej={} dynValUs={:.1f} walkSlopeRej={} walkClearRej={} candFloors={} geoRej={} step={}/{} jump={}/{} drop={}/{} hullTraces={} coldStarts={}",
		m_sMapStem, m_iLocalTeam, active.m_uNodeCount, nTriangles, active.m_arcs.size(), active.m_vLinks.size(), active.m_vTiles.size(),
		double(nGraphBytes) / 1024.0, double(nBaseRetainedBytes) / 1024.0, double(nScratchAfterWarm) / 1024.0,
		(nScratchBefore != nScratchAfterWarm) ? 1 : 0,
		int(times.size()), iIterations, nSuccess,
		nSuccess ? double(nWaypoints) / double(nSuccess) : 0.0,
		std::chrono::duration<double, std::milli>(tEnd - tStart).count(),
		flMean, fPct(0.50), fPct(0.95), m_bCacheHit ? 1 : 0,
		m_flCacheMs, m_flBakeMs, m_flFinalizeMs, m_cutGraph ? 1 : 0, m_cuts.size(), m_tops.size(), m_closedDoors.size(), nMoveLinearDoorCuts, m_vMoveLinearModels.size(), m_vScriptObstacles.size(), m_vScriptTriggers.size(), nScriptCuts, sCutModels, nTrigTeam[0], nTrigTeam[1], nTrigTeam[2], nTrigTeam[3], nOpenTrig, nOpenObs, nCutDoorAccess, nCutDoorTrigger, nCutUnmatched, nCutGone, nCutDormant, nCutStuck, nCutTeamBlocked, sPads, m_uEntityNotifyCount, m_uDoorLifecycleWakes, m_uDoorLifecycleRemovals, m_uDoorLifecycleReleases, m_uDoorRebinds, m_uCutWorkerBuilds, nDoorLiveClear, g_doorProbePass, g_doorProbeCalls, nIslandNodes, nFloorProps, nFlatCaps, nCapProps,
		nFailedPairs, nUnreachable, nEndpoint, nComponent, nOther,
		pAttachedRoot ? pAttachedRoot->m_uNotifyCount : 0ull,
		pAttachedActive ? pAttachedActive->m_uApplyCount : 0ull,
		pAttachedRoot ? pAttachedRoot->m_uReconcileReads : 0ull,
		pAttachedRoot ? pAttachedRoot->m_uWorkerBuilds : 0ull,
		pAttachedActive ? pAttachedActive->m_vPads.size() : 0ull,
		pAttachedActive ? pAttachedActive->m_vDynNext.size() : 0ull,
		pAttachedActive ? uint64_t(std::count_if(pAttachedActive->m_vPads.begin(), pAttachedActive->m_vPads.end(),
			[](const NavV2AttachedPadRuntime_t& p) { return p.m_bValid && (p.m_bHasIncoming || p.m_bHasOutgoing); })) : 0ull,
		pAttachedActive ? pAttachedActive->m_uHullRejects : 0ull,
		pAttachedActive ? pAttachedActive->m_uDynRejected : 0ull,
		pAttachedActive ? pAttachedActive->m_flDynValidationUs : 0.0,
		pAttachedActive ? pAttachedActive->m_uWalkFailSlope : 0ull,
		pAttachedActive ? pAttachedActive->m_uWalkFailClear : 0ull,
		pAttachedActive ? pAttachedActive->m_uCandFloors : 0ull,
		pAttachedActive ? pAttachedActive->m_uGeoRejects : 0ull,
		pAttachedActive ? pAttachedActive->m_uStepAttempts : 0ull,
		pAttachedActive ? pAttachedActive->m_uStepAccepted : 0ull,
		pAttachedActive ? pAttachedActive->m_uJumpAttempts : 0ull,
		pAttachedActive ? pAttachedActive->m_uJumpAccepted : 0ull,
		pAttachedActive ? pAttachedActive->m_uDropAttempts : 0ull,
		pAttachedActive ? pAttachedActive->m_uDropAccepted : 0ull,
		pAttachedActive ? pAttachedActive->m_uHullTraces : 0ull, m_uColdStartScans) + capBounds
		+ (m_pVisualCache
			? std::format(" visualFloods={} visualVisited={} visualArcs={} visualSelected={} visualPublishedTris={} visualPublishedLinks={} visualGen={} visualBudgetHit={}",
				m_pVisualCache->m_uFloods, m_pVisualCache->m_uVisitedStates, m_pVisualCache->m_uVisitedArcs,
				m_pVisualCache->m_uSelectedNodes, m_pVisualCache->m_uPublishedTris, m_pVisualCache->m_uPublishedLinks,
				m_pVisualCache->m_uSnapshotGeneration, m_pVisualCache->m_uBudgetHit)
			: std::string(" visualFloods=0 visualVisited=0 visualArcs=0 visualSelected=0 visualPublishedTris=0 visualPublishedLinks=0 visualGen=0 visualBudgetHit=0"));
}
