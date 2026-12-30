// Object-attached walkable top definitions/runtime owned by CNavEngineV2.
// Root owns discovered definitions and latest pushed poses; each cut graph owns
// its node bindings, validity and dynamic arc tables.
struct NavV2Transform_t
{
	float m[3][4] = {};
};
struct NavV2AttachedPadDef_t
{
	uint32_t m_uHandle = 0;
	int m_iEntIndex = 0;
	Vector m_vLocalTris[6] = {};
	uint8_t m_iArea = kNavV2AreaStand;
};
struct NavV2AttachedCachedLink_t
{
	uint32_t m_uFrom = kNavV2NoNode;
	uint32_t m_uTo = kNavV2NoNode;
	Vector m_vFrom = {};
	Vector m_vTo = {};
	uint8_t m_iType = 0;
};
struct NavV2AttachedPadRuntime_t
{
	uint32_t m_uDefIndex = 0;
	uint32_t m_uHandle = 0;
	uint32_t m_uTile = 0;
	uint32_t m_uNodeBase = 0;
	uint32_t m_uNodeCount = 0;
	matrix3x4 m_tLastTransform{};
	Vector m_vLastCenter = {};
	bool m_bHasTransform = false;
	bool m_bValid = false;
	bool m_bHasIncoming = false;
	bool m_bHasOutgoing = false;
	bool m_bLinksDirty = true;
	std::vector<NavV2AttachedCachedLink_t> m_vLinks;
};
struct NavV2AttachedRuntime_t
{
	uint32_t m_uDefsRevision = 0;
	uint32_t m_uBaseArcCount = 0;
	uint64_t m_uApplyCount = 0;
	uint64_t m_uDynRejected = 0;
	uint64_t m_uWalkFailSlope = 0;
	uint64_t m_uWalkFailClear = 0;
	uint64_t m_uCandFloors = 0;
	uint64_t m_uGeoRejects = 0;
	uint64_t m_uHullRejects = 0;
	uint64_t m_uStepAttempts = 0, m_uStepAccepted = 0;
	uint64_t m_uJumpAttempts = 0, m_uJumpAccepted = 0;
	uint64_t m_uDropAttempts = 0, m_uDropAccepted = 0;
	uint64_t m_uHullTraces = 0;
	double m_flDynValidationUs = 0.0;
	std::unordered_map<uint32_t, uint32_t> m_mCompNode;
	std::vector<std::vector<uint32_t>> m_vOverlayAdj;
	std::vector<NavV2AttachedPadRuntime_t> m_vPads;
	std::vector<uint32_t> m_vDynHead;
	std::vector<uint32_t> m_vDynNext;
	std::vector<uint32_t> m_vDynFrom;
};
struct NavV2AttachedRoot_t
{
	std::vector<NavV2AttachedPadDef_t> m_vDefs;
	std::vector<NavV2Transform_t> m_vTransforms;
	std::vector<uint8_t> m_vTransformValid;
	uint64_t m_uNotifyCount = 0;
	uint64_t m_uReconcileReads = 0;
	uint64_t m_uWorkerBuilds = 0;
	uint32_t m_uDefsRevision = 0;
};

// Lock-free per-entity mailbox shared by engine mutation hooks and the
// simulation-thread drain. Hooks only do atomic slot operations; all entity
// reads, geometry evaluation and container mutation stay in UpdateCuts.
struct NavV2EntityMailbox_t
{
	std::array<std::atomic<uint32_t>, 4096> watched{};
	std::array<std::atomic<uint64_t>, 64> dirtyBits{};
	std::array<std::atomic<uint64_t>, 64> rebuildBits{};
	std::array<std::atomic<uint64_t>, 64> discoverBits{};
	std::atomic<uint64_t> dirtySummary{ 0 };
	std::atomic<uint64_t> rebuildSummary{ 0 };
	std::atomic<uint64_t> discoverSummary{ 0 };
	std::atomic<uint64_t> notifyCount{ 0 };

	NavV2EntityMailbox_t()
	{
		for (auto& value : watched) value.store(0, std::memory_order_relaxed);
		for (auto& value : dirtyBits) value.store(0, std::memory_order_relaxed);
		for (auto& value : rebuildBits) value.store(0, std::memory_order_relaxed);
		for (auto& value : discoverBits) value.store(0, std::memory_order_relaxed);
	}
};
using NavV2AttachedMailbox_t = NavV2EntityMailbox_t;
static_assert(std::atomic<uint32_t>::is_always_lock_free);
static_assert(std::atomic<uint64_t>::is_always_lock_free);
NavV2EntityMailbox_t g_attachedMailbox;
NavV2EntityMailbox_t g_dynamicMailbox;
NavV2EntityMailbox_t g_scriptMailbox;
std::vector<int> g_vActiveDynWatches;
std::vector<int> g_vActiveScrWatches;

void NavV2MarkMailboxBits(std::array<std::atomic<uint64_t>, 64>& bits,
	std::atomic<uint64_t>& summary, int iIndex)
{
	if (iIndex <= 0 || iIndex >= 4096)
		return;
	const unsigned uWord = unsigned(iIndex) >> 6;
	bits[uWord].fetch_or(1ull << (iIndex & 63), std::memory_order_release);
	summary.fetch_or(1ull << uWord, std::memory_order_release);
}
void NavV2MarkAttachedBits(std::array<std::atomic<uint64_t>, 64>& bits,
	std::atomic<uint64_t>& summary, int iIndex)
{
	NavV2MarkMailboxBits(bits, summary, iIndex);
}

void NavV2ResetMailbox(NavV2EntityMailbox_t& mailbox)
{
	for (auto& value : mailbox.watched) value.store(0, std::memory_order_release);
	for (auto& value : mailbox.dirtyBits) value.store(0, std::memory_order_release);
	for (auto& value : mailbox.rebuildBits) value.store(0, std::memory_order_release);
	for (auto& value : mailbox.discoverBits) value.store(0, std::memory_order_release);
	mailbox.dirtySummary.store(0, std::memory_order_release);
	mailbox.rebuildSummary.store(0, std::memory_order_release);
	mailbox.discoverSummary.store(0, std::memory_order_release);
	mailbox.notifyCount.store(0, std::memory_order_release);
}
void NavV2ClearMailboxWatches(NavV2EntityMailbox_t& mailbox)
{
	for (auto& value : mailbox.watched) value.store(0, std::memory_order_release);
}
void NavV2ResetAttachedMailbox()
{
	NavV2ResetMailbox(g_attachedMailbox);
}
void NavV2ResetEntityMailboxes()
{
	NavV2ResetMailbox(g_attachedMailbox);
	NavV2ResetMailbox(g_dynamicMailbox);
	NavV2ResetMailbox(g_scriptMailbox);
	g_vActiveDynWatches.clear();
	g_vActiveScrWatches.clear();
}
void NavV2ClearEntityWatches()
{
	NavV2ClearMailboxWatches(g_attachedMailbox);
	NavV2ClearMailboxWatches(g_dynamicMailbox);
	NavV2ClearMailboxWatches(g_scriptMailbox);
	g_vActiveDynWatches.clear();
	g_vActiveScrWatches.clear();
}

void NavV2PublishAttachedWatches(const std::vector<NavV2AttachedPadDef_t>& vDefs)
{
	NavV2ClearMailboxWatches(g_attachedMailbox);
	for (const auto& def : vDefs)
		if (def.m_iEntIndex > 0 && def.m_iEntIndex < 4096 && def.m_uHandle)
			g_attachedMailbox.watched[size_t(def.m_iEntIndex)].store(def.m_uHandle, std::memory_order_release);
}


// Attached node ownership is a static property of the runtime binding and must
// not depend on current transform validity: an invalidated pad still owns its
// node range so it can never be mistaken for a static nav node.
static int NavV2AttachedPadOwner(const NavV2AttachedRuntime_t* pRuntime, uint32_t uNode)
{
	if (!pRuntime)
		return -1;
	for (size_t pi = 0; pi < pRuntime->m_vPads.size(); ++pi)
	{
		const auto& pad = pRuntime->m_vPads[pi];
		if (uNode >= pad.m_uNodeBase && uNode < pad.m_uNodeBase + pad.m_uNodeCount)
			return int(pi);
	}
	return -1;
}

static bool NavV2TransformAttachedPoint(const matrix3x4& mat, const Vector& local, Vector& world)
{
	world = {
		mat[0][0] * local.x + mat[0][1] * local.y + mat[0][2] * local.z + mat[0][3],
		mat[1][0] * local.x + mat[1][1] * local.y + mat[1][2] * local.z + mat[1][3],
		mat[2][0] * local.x + mat[2][1] * local.y + mat[2][2] * local.z + mat[2][3]
	};
	return std::isfinite(world.x) && std::isfinite(world.y) && std::isfinite(world.z);
}

static bool NavV2WorldToAttachedLocal(const matrix3x4& mat, const Vector& world, Vector& local)
{
	const float a = mat[0][0], b = mat[0][1], c = mat[0][2];
	const float d = mat[1][0], e = mat[1][1], f = mat[1][2];
	const float g = mat[2][0], h = mat[2][1], i = mat[2][2];
	const float det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
	if (!std::isfinite(det) || std::fabs(det) < 1e-8f)
		return false;
	const float invDet = 1.f / det;
	const float inv00 = (e * i - f * h) * invDet;
	const float inv01 = (c * h - b * i) * invDet;
	const float inv02 = (b * f - c * e) * invDet;
	const float inv10 = (f * g - d * i) * invDet;
	const float inv11 = (a * i - c * g) * invDet;
	const float inv12 = (c * d - a * f) * invDet;
	const float inv20 = (d * h - e * g) * invDet;
	const float inv21 = (b * g - a * h) * invDet;
	const float inv22 = (a * e - b * d) * invDet;
	const float dx = world.x - mat[0][3];
	const float dy = world.y - mat[1][3];
	const float dz = world.z - mat[2][3];
	local = {
		inv00 * dx + inv01 * dy + inv02 * dz,
		inv10 * dx + inv11 * dy + inv12 * dz,
		inv20 * dx + inv21 * dy + inv22 * dz
	};
	return std::isfinite(local.x) && std::isfinite(local.y) && std::isfinite(local.z);
}

bool CNavEngineV2::ResolveAttachedPoint(uint32_t uHandle, const Vector& vLocal, Vector& vWorld) const
{
	if (!uHandle || !m_pAttachedRoot)
		return false;
	const auto& root = *m_pAttachedRoot;
	for (size_t di = 0; di < root.m_vDefs.size(); ++di)
	{
		if (root.m_vDefs[di].m_uHandle != uHandle)
			continue;
		if (di >= root.m_vTransforms.size() || di >= root.m_vTransformValid.size()
			|| !root.m_vTransformValid[di])
			return false;
		if (const auto* pRt = m_cutGraph ? m_cutGraph->m_pAttachedRuntime.get() : nullptr)
		{
			// During a cut-graph replacement the published runtime may still be
			// the previous or freshly-built revision. Root definitions/transforms
			// are authoritative; only enforce runtime pad validity when revisions
			// match, so stable anchors survive graph swaps.
			if (pRt->m_uDefsRevision == root.m_uDefsRevision)
			{
				bool bFoundPad = false;
				for (const auto& pad : pRt->m_vPads)
				{
					if (pad.m_uDefIndex != uint32_t(di))
						continue;
					bFoundPad = true;
					if (!pad.m_bValid)
						return false;
					break;
				}
				if (!bFoundPad)
					return false;
			}
		}
		matrix3x4 mat{};
		std::memcpy(mat, root.m_vTransforms[di].m, sizeof(matrix3x4));
		return NavV2TransformAttachedPoint(mat, vLocal, vWorld);
	}
	return false;
}
