// Simulation-owned visualization state. The render thread never touches this
// cache or the navigation graph; it only receives immutable snapshots.
struct CNavEngineV2::VisualCache_t
{
	struct Selection_t
	{
		uint32_t m_uNode = kNavV2NoNode;
		float m_flDistance = 0.f;
		Vector m_vAttachA = {};
		Vector m_vAttachB = {};
		uint32_t m_uParentNode = kNavV2NoNode;
		Vector m_vParentBaryA = {};
		Vector m_vParentBaryB = {};
		bool m_bHasParentSeam = false;
	};
	struct Entry_t
	{
		NavV2Tri_t m_tBase{};
		NavV2Tri_t m_tStart{};
		NavV2Tri_t m_tCollapsed{};
		Vector m_vAttachA = {};
		Vector m_vAttachB = {};
		uint32_t m_uParentNode = kNavV2NoNode;
		Vector m_vParentBaryA = {};
		Vector m_vParentBaryB = {};
		bool m_bHasParentSeam = false;
		uint8_t m_iStyle = kNavV2AreaStand;
		uint8_t m_iBoundary = 0;
		float m_flProgress = 0.f;
		float m_flTarget = 0.f;
		float m_flStartProgress = 0.f;
		float m_flDelay = 0.f;
		bool m_bSelected = false;

		void BindSeam(const Selection_t& sel)
		{
			m_vAttachA = sel.m_vAttachA;
			m_vAttachB = sel.m_vAttachB;
			m_uParentNode = sel.m_uParentNode;
			m_vParentBaryA = sel.m_vParentBaryA;
			m_vParentBaryB = sel.m_vParentBaryB;
			m_bHasParentSeam = sel.m_bHasParentSeam;
		}

		void RestoreSeam(const Selection_t& sel)
		{
			// Parent IDs are graph-local. Reconnect an unfolding child only
			// when the current flood entered through the same portal.
			if (!sel.m_bHasParentSeam || m_flTarget <= 0.f || m_flStartProgress > 0.f || m_flProgress >= 1.f)
				return;
			const auto& a = sel.m_vAttachA;
			const auto& b = sel.m_vAttachB;
			if ((a.DistToSqr(m_vAttachA) == 0.f && b.DistToSqr(m_vAttachB) == 0.f)
				|| (a.DistToSqr(m_vAttachB) == 0.f && b.DistToSqr(m_vAttachA) == 0.f))
				BindSeam(sel);
		}
	};
	struct GeometryKey_t
	{
		std::array<uint32_t, 9> m_aVertices{};
		uint8_t m_iArea = 0;
		bool operator==(const GeometryKey_t&) const = default;
	};
	struct GeometryHash_t
	{
		size_t operator()(const GeometryKey_t& key) const
		{
			size_t h = 2166136261u;
			for (uint32_t v : key.m_aVertices)
				h = (h ^ v) * 16777619u;
			return (h ^ key.m_iArea) * 16777619u;
		}
	};
	static GeometryKey_t GeometryKey(const NavV2Tri_t& tri)
	{
		GeometryKey_t key;
		const Vector points[] = { tri.m_vA, tri.m_vB, tri.m_vC };
		for (size_t i = 0; i < 3; ++i)
			for (size_t axis = 0; axis < 3; ++axis)
			{
				const float v = points[i][int(axis)];
				key.m_aVertices[i * 3 + axis] = std::bit_cast<uint32_t>(v == 0.f ? 0.f : v);
			}
		key.m_iArea = tri.m_iArea;
		return key;
	}
	static NavV2Tri_t CollapseToEdge(const NavV2Tri_t& tri, const Vector& a, const Vector& b)
	{
		const Vector edge = b - a;
		const float length2 = edge.LengthSqr();
		auto project = [&](const Vector& p)
		{
			return length2 > 1e-6f ? a + edge * std::clamp((p - a).Dot(edge) / length2, 0.f, 1.f) : a;
		};
		NavV2Tri_t out = tri;
		out.m_vA = project(tri.m_vA);
		out.m_vB = project(tri.m_vB);
		out.m_vC = project(tri.m_vC);
		return out;
	}
	static NavV2Tri_t AnimatedTriangle(const Entry_t& e)
	{
		const float span = e.m_flTarget > 0.f ? 1.f - e.m_flStartProgress : e.m_flStartProgress;
		float t = span > 1e-6f ? std::fabs(e.m_flProgress - e.m_flStartProgress) / span : 1.f;
		t = std::clamp(t, 0.f, 1.f);
		const float s = t * t * (3.f - 2.f * t);
		const auto& target = e.m_flTarget > 0.f ? e.m_tBase : e.m_tCollapsed;
		NavV2Tri_t out = e.m_tBase;
		out.m_vA = e.m_tStart.m_vA + (target.m_vA - e.m_tStart.m_vA) * s;
		out.m_vB = e.m_tStart.m_vB + (target.m_vB - e.m_tStart.m_vB) * s;
		out.m_vC = e.m_tStart.m_vC + (target.m_vC - e.m_tStart.m_vC) * s;
		return out;
	}
	static NavV2Tri_t ResolveAnimatedTriangle(const Entry_t& e,
		const std::unordered_map<uint32_t, Entry_t>& mEntries, int iDepth = 0)
	{
		if (!e.m_bHasParentSeam || e.m_flTarget <= 0.f || e.m_flStartProgress > 0.f || iDepth >= 8)
			return AnimatedTriangle(e);
		const auto itParent = mEntries.find(e.m_uParentNode);
		if (itParent == mEntries.end())
			return AnimatedTriangle(e);
		const Entry_t& parent = itParent->second;
		if (parent.m_flTarget <= 0.f || parent.m_flProgress >= 1.f)
			return AnimatedTriangle(e);
		const NavV2Tri_t parentAnim = ResolveAnimatedTriangle(parent, mEntries, iDepth + 1);
		auto evalBary = [](const NavV2Tri_t& t, const Vector& b) -> Vector
		{
			return t.m_vA * b.x + t.m_vB * b.y + t.m_vC * b.z;
		};
		const Vector liveA = evalBary(parentAnim, e.m_vParentBaryA);
		const Vector liveB = evalBary(parentAnim, e.m_vParentBaryB);
		const float span = 1.f - e.m_flStartProgress;
		float t = span > 1e-6f ? std::clamp(e.m_flProgress / span, 0.f, 1.f) : 1.f;
		const float s = t * t * (3.f - 2.f * t);
		const Vector restEdge = e.m_vAttachB - e.m_vAttachA;
		const float restLen2 = restEdge.LengthSqr();
		auto resolveVert = [&](const Vector& baseV, const Vector& startV) -> Vector
		{
			const float alpha = restLen2 > 1e-6f
				? std::clamp((startV - e.m_vAttachA).Dot(restEdge) / restLen2, 0.f, 1.f)
				: 0.f;
			const Vector liveAnchor = liveA + (liveB - liveA) * alpha;
			return liveAnchor + (baseV - startV) * s;
		};
		NavV2Tri_t out = e.m_tBase;
		out.m_vA = resolveVert(e.m_tBase.m_vA, e.m_tStart.m_vA);
		out.m_vB = resolveVert(e.m_tBase.m_vB, e.m_tStart.m_vB);
		out.m_vC = resolveVert(e.m_tBase.m_vC, e.m_tStart.m_vC);
		return out;
	}
	static void RebaseEntry(Entry_t& e, const NavV2Tri_t& tri)
	{
		if (GeometryKey(e.m_tBase) == GeometryKey(tri))
			return;
		// Attached surfaces move in-place. Carry animation geometry with the
		// same pushed triangle transform, not its previous world-space pose.
		const auto old = e.m_tBase;
		const Vector u = old.m_vB - old.m_vA, v = old.m_vC - old.m_vA;
		const float uu = u.Dot(u), uv = u.Dot(v), vv = v.Dot(v);
		const float den = uu * vv - uv * uv;
		auto rebase = [&](const Vector& p)
		{
			if (std::fabs(den) < 1e-6f)
				return p + tri.m_vA - old.m_vA;
			const Vector q = p - old.m_vA;
			const float b = (q.Dot(u) * vv - q.Dot(v) * uv) / den;
			const float c = (q.Dot(v) * uu - q.Dot(u) * uv) / den;
			return tri.m_vA + (tri.m_vB - tri.m_vA) * b + (tri.m_vC - tri.m_vA) * c;
		};
		for (auto* t : { &e.m_tStart, &e.m_tCollapsed })
		{
			t->m_vA = rebase(t->m_vA);
			t->m_vB = rebase(t->m_vB);
			t->m_vC = rebase(t->m_vC);
		}
		e.m_vAttachA = rebase(e.m_vAttachA);
		e.m_vAttachB = rebase(e.m_vAttachB);
	}
	void RetainEntries()
	{
		// Graph-local node IDs may be reassigned. Retain owned geometry only;
		// a new directed flood must admit a matching triangle before it is reused.
		for (auto& [uNode, e] : m_mEntries)
		{
			e.m_uParentNode = kNavV2NoNode;
			e.m_bHasParentSeam = false;
			m_mRetainedEntries.insert_or_assign(GeometryKey(e.m_tBase), std::move(e));
		}
		m_mEntries.clear();
		m_vSelection.clear();
		m_vLinkEdges.clear();
		m_vLinkLookup.clear();
		m_bLinkLookupValid = false;
		m_bLinksDirty = true;
		m_vCachedGhosts.clear();
		m_bGhostCacheValid = false;
		m_bNeedFlood = true;
		m_bNeedPublish = true;
	}
	struct HeapItem_t
	{
		float m_flDistance = 0.f;
		uint32_t m_uState = 0;
	};

	std::unordered_map<uint32_t, Entry_t> m_mEntries;
	std::unordered_map<GeometryKey_t, Entry_t, GeometryHash_t> m_mRetainedEntries;
	std::vector<Selection_t> m_vSelection;
	std::vector<std::pair<Vector, Vector>> m_vLinkEdges;
	std::vector<std::pair<uint32_t, uint32_t>> m_vLinkLookup;
	struct GhostTri_t
	{
		Vector m_vA = {};
		Vector m_vB = {};
		Vector m_vC = {};
		uint8_t m_iBoundary = 7;
	};
	std::vector<GhostTri_t> m_vCachedGhosts;
	const CNavEngineV2* m_pGhostCutGraph = nullptr;
	uint32_t m_uGhostRevision = 0;
	size_t m_uGhostCutCount = 0;
	uint64_t m_uGhostCutsHash = 0;
	Vector m_vGhostMin{};
	Vector m_vGhostMax{};
	bool m_bGhostCacheValid = false;

	std::vector<float> m_vStateDist;
	std::vector<uint32_t> m_vStateStamp;
	std::vector<uint32_t> m_vStateParent;
	std::vector<uint32_t> m_vNodeStamp;
	std::vector<HeapItem_t> m_vHeap;
	uint32_t m_uFloodGeneration = 0;

	const CNavEngineV2* m_pGraph = nullptr;
	uint32_t m_uRevision = 0;
	uint32_t m_uSourceNode = kNavV2NoNode;
	Vector m_vSourcePoint{};
	uint64_t m_uHardHazardRevision = 0;
	int m_iHazardTeam = 0;
	float m_flDrawDistance = -1.f;
	bool m_bInitialized = false;
	bool m_bHidden = false;
	bool m_bNeedFlood = true;
	bool m_bNeedPublish = true;
	bool m_bLinksDirty = true;
	bool m_bLinkLookupValid = false;
	double m_dLastUpdateTime = 0.0;
	double m_dSnapLostSince = 0.0;

	uint64_t m_uFloods = 0;
	uint64_t m_uVisitedStates = 0;
	uint64_t m_uVisitedArcs = 0;
	uint64_t m_uSelectedNodes = 0;
	uint64_t m_uPublishedTris = 0;
	uint64_t m_uPublishedLinks = 0;
	uint64_t m_uSnapshotGeneration = 0;
	uint64_t m_uBudgetHit = 0;
};

CNavEngineV2::CNavEngineV2() = default;
