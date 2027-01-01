// -----------------------------------------------------------------------------
// Async V2 path query worker (immutable cut-graph / guarded base-graph queries)
// -----------------------------------------------------------------------------
struct CNavEngineV2::V2PathWorker_t
{
	struct Request_t
	{
		uint64_t m_uRequestId = 0;
		uint64_t m_uWorldGeneration = 0;
		uint32_t m_uRevision = 0;
		int m_iPriority = 0;
		bool m_bRepathOnFail = false;
		bool m_bIgnoreTraces = false;
		Vector m_vStart = {};
		Vector m_vGoal = {};
		const CNavEngineV2* m_pOwner = nullptr;
		std::shared_ptr<const CNavEngineV2> m_pCutSnapshot;
		bool m_bOnBase = false;
		std::shared_ptr<const std::vector<float>> m_pNodeHazardCosts;
		std::vector<DoorAccess_t> m_vDoorAccess;
		std::vector<NavV2Floor_t> m_vFloors;
		int m_iLocalTeam = 0;
		std::shared_ptr<std::atomic<bool>> m_pCancel;
	};

	struct ReachRequest_t
	{
		uint32_t m_uRequestId = 0;
		uint32_t m_uRevision = 0;
		Vector m_vStart = {};
		std::vector<Vector> m_vGoals;
		const CNavEngineV2* m_pOwner = nullptr;
		std::shared_ptr<const CNavEngineV2> m_pCutSnapshot;
		bool m_bOnBase = false;
		std::shared_ptr<const std::vector<float>> m_pNodeHazardCosts;
		std::vector<DoorAccess_t> m_vDoorAccess;
		int m_iLocalTeam = 0;
		std::shared_ptr<std::atomic<bool>> m_pCancel;
	};

	std::thread m_tThread;
	std::mutex m_tPendingMutex;
	std::condition_variable m_tCv;
	std::optional<Request_t> m_oPending;
	std::optional<ReachRequest_t> m_oPendingReach;
	std::shared_ptr<std::atomic<bool>> m_pActiveCancel;
	std::atomic<bool> m_bRunning{ false };
	std::atomic<bool> m_bBusyOnBase{ false };

	std::mutex m_tCompletedMutex;
	std::deque<V2PathResult_t> m_vCompleted;
	std::optional<V2ReachResult_t> m_oCompletedReach;

	~V2PathWorker_t() { Stop(); }

	void Start()
	{
		if (m_bRunning.load(std::memory_order_acquire))
			return;
		m_bRunning.store(true, std::memory_order_release);
		try
		{
			m_tThread = std::thread([this] { Run(); });
		}
		catch (...)
		{
			m_bRunning.store(false, std::memory_order_release);
		}
	}

	void CancelAll()
	{
		std::lock_guard<std::mutex> lock(m_tPendingMutex);
		if (m_pActiveCancel)
			m_pActiveCancel->store(true, std::memory_order_release);
		if (m_oPending && m_oPending->m_pCancel)
			m_oPending->m_pCancel->store(true, std::memory_order_release);
		m_oPending.reset();
	}

	void Stop()
	{
		m_bRunning.store(false, std::memory_order_release);
		CancelAll();
		{
			std::lock_guard<std::mutex> lock(m_tPendingMutex);
			m_oPendingReach.reset();
		}
		m_tCv.notify_all();
		if (m_tThread.joinable())
			m_tThread.join();
		{
			std::lock_guard<std::mutex> lock(m_tPendingMutex);
			m_oPending.reset();
			m_oPendingReach.reset();
			m_pActiveCancel.reset();
		}
		{
			std::lock_guard<std::mutex> lock(m_tCompletedMutex);
			m_vCompleted.clear();
			m_oCompletedReach.reset();
		}
		m_bBusyOnBase.store(false, std::memory_order_release);
	}

	bool Submit(Request_t tReq)
	{
		if (!m_bRunning.load(std::memory_order_acquire))
			Start();
		if (!m_bRunning.load(std::memory_order_acquire))
			return false;
		tReq.m_pCancel = std::make_shared<std::atomic<bool>>(false);
		{
			std::lock_guard<std::mutex> lock(m_tPendingMutex);
			if (m_pActiveCancel)
				m_pActiveCancel->store(true, std::memory_order_release);
			if (m_oPending && m_oPending->m_pCancel)
				m_oPending->m_pCancel->store(true, std::memory_order_release);
			m_oPending = std::move(tReq);
		}
		m_tCv.notify_one();
		return true;
	}

	bool SubmitReach(ReachRequest_t tReq)
	{
		if (!m_bRunning.load(std::memory_order_acquire))
			Start();
		if (!m_bRunning.load(std::memory_order_acquire))
			return false;
		{
			std::lock_guard<std::mutex> lock(m_tPendingMutex);
			m_oPendingReach = std::move(tReq);
		}
		m_tCv.notify_one();
		return true;
	}

	bool Poll(V2PathResult_t& out)
	{
		std::lock_guard<std::mutex> lock(m_tCompletedMutex);
		if (m_vCompleted.empty())
			return false;
		out = std::move(m_vCompleted.front());
		m_vCompleted.pop_front();
		return true;
	}

	bool PollReach(V2ReachResult_t& out)
	{
		std::lock_guard<std::mutex> lock(m_tCompletedMutex);
		if (!m_oCompletedReach)
			return false;
		out = std::move(*m_oCompletedReach);
		m_oCompletedReach.reset();
		return true;
	}

	bool HasBaseWork()
	{
		std::lock_guard<std::mutex> lock(m_tPendingMutex);
		return m_bBusyOnBase.load(std::memory_order_acquire)
			|| (m_oPending && m_oPending->m_bOnBase)
			|| (m_oPendingReach && m_oPendingReach->m_bOnBase);
	}

	void Run()
	{
		while (m_bRunning.load(std::memory_order_acquire))
		{
			std::optional<Request_t> oReq;
			std::optional<ReachRequest_t> oReach;
			{
				std::unique_lock<std::mutex> lock(m_tPendingMutex);
				m_tCv.wait(lock, [this] { return !m_bRunning.load(std::memory_order_acquire) || m_oPending.has_value() || m_oPendingReach.has_value(); });
				if (!m_bRunning.load(std::memory_order_acquire))
					return;
				// Path requests always take priority over reachability fields.
				if (m_oPending)
				{
					oReq = std::move(*m_oPending);
					m_oPending.reset();
					m_pActiveCancel = oReq->m_pCancel;
					m_bBusyOnBase.store(oReq->m_bOnBase, std::memory_order_release);
				}
				else if (m_oPendingReach)
				{
					oReach = std::move(*m_oPendingReach);
					m_oPendingReach.reset();
					oReach->m_pCancel = std::make_shared<std::atomic<bool>>(false);
					m_pActiveCancel = oReach->m_pCancel;
					m_bBusyOnBase.store(oReach->m_bOnBase, std::memory_order_release);
				}
				else
					continue;
			}

			if (oReq)
			{
				auto& tReq = *oReq;
				V2PathResult_t tRes;
				tRes.m_uRequestId = tReq.m_uRequestId;
				tRes.m_uWorldGeneration = tReq.m_uWorldGeneration;
				tRes.m_uRevision = tReq.m_uRevision;
				tRes.m_iPriority = tReq.m_iPriority;
				tRes.m_bRepathOnFail = tReq.m_bRepathOnFail;
				tRes.m_bIgnoreTraces = tReq.m_bIgnoreTraces;
				tRes.m_vStart = tReq.m_vStart;
				tRes.m_vDestination = tReq.m_vGoal;

				const CNavEngineV2* pGraph = tReq.m_pCutSnapshot ? tReq.m_pCutSnapshot.get() : tReq.m_pOwner;
				if (pGraph && !tReq.m_pCancel->load(std::memory_order_relaxed))
				{
					static const std::vector<NavV2HazardBox_t> s_vNoHazards;
					tRes.m_bOk = pGraph->FindPathImpl(tReq.m_vStart, tReq.m_vGoal, tRes.m_vPath,
						s_vNoHazards, s_vNoHazards, tReq.m_iLocalTeam,
						tReq.m_vDoorAccess, tReq.m_pCancel.get(), tReq.m_pNodeHazardCosts.get());
					if (tRes.m_bOk && !tReq.m_vFloors.empty())
					{
						for (auto& point : tRes.m_vPath)
						{
							if (!point.m_uPosHandle)
								point.pos.z = NavV2FloorHeight(point.pos, tReq.m_vFloors);
							if (point.action && !point.m_uLandingHandle)
								point.landing.z = NavV2FloorHeight(point.landing, tReq.m_vFloors);
						}
					}
				}
				tRes.m_bCancelled = !pGraph || tReq.m_pCancel->load(std::memory_order_relaxed);

				{
					std::lock_guard<std::mutex> lock(m_tPendingMutex);
					if (m_pActiveCancel == tReq.m_pCancel)
						m_pActiveCancel.reset();
					m_bBusyOnBase.store(false, std::memory_order_release);
				}
				std::lock_guard<std::mutex> lock(m_tCompletedMutex);
				while (m_vCompleted.size() >= 2)
					m_vCompleted.pop_front();
				m_vCompleted.push_back(std::move(tRes));
			}
			else if (oReach)
			{
				auto& tReq = *oReach;
				V2ReachResult_t tRes;
				tRes.m_uRequestId = tReq.m_uRequestId;
				tRes.m_uRevision = tReq.m_uRevision;
				tRes.m_vStart = tReq.m_vStart;
				tRes.m_vReachable.assign(tReq.m_vGoals.size(), 0);
				bool bCancelled = tReq.m_pCancel && tReq.m_pCancel->load(std::memory_order_relaxed);
				const CNavEngineV2* pGraph = tReq.m_pCutSnapshot ? tReq.m_pCutSnapshot.get() : tReq.m_pOwner;
				if (!bCancelled && pGraph && pGraph->IsReady() && pGraph->m_uNodeCount
					&& tReq.m_vDoorAccess.size() == pGraph->m_uDoorRegistryCount)
				{
					uint32_t src = kNavV2NoNode;
					Vector a{};
					if (pGraph->SnapToRoutingSurface(tReq.m_vStart, src, a))
					{
						tRes.m_bOk = true;
						std::vector<uint32_t> vGoalNodes(tReq.m_vGoals.size(), kNavV2NoNode);
						std::vector<uint32_t> vTargetNodes;
						vTargetNodes.reserve(tReq.m_vGoals.size());
						const int iStartPad = NavV2AttachedPadOwner(pGraph->m_pAttachedRuntime.get(), src);
						for (size_t i = 0; i < tReq.m_vGoals.size(); ++i)
						{
							uint32_t dst = kNavV2NoNode;
							Vector b{};
							if (!pGraph->SnapToRoutingSurface(tReq.m_vGoals[i], dst, b, 72.f, UINT32_MAX, iStartPad, true)
								&& !pGraph->SnapToRoutingSurface(tReq.m_vGoals[i], dst, b, 256.f, UINT32_MAX, iStartPad, true))
								continue;
							const bool bStartPad = iStartPad >= 0;
							const bool bDstPad = NavV2AttachedPadOwner(pGraph->m_pAttachedRuntime.get(), dst) >= 0;
							const bool bPotential = (!bStartPad && !bDstPad
									&& src < pGraph->m_vNodeComp.size() && dst < pGraph->m_vNodeComp.size()
									&& pGraph->m_vNodeComp[src] == pGraph->m_vNodeComp[dst])
								|| src == dst
								|| (pGraph->m_pAttachedRuntime != nullptr);
							if (!bPotential)
								continue;
							vGoalNodes[i] = dst;
							vTargetNodes.push_back(dst);
						}
						// Skip Dijkstra completely if every goal is off-mesh or disconnected.
						if (!vTargetNodes.empty())
						{
							std::vector<float> vCosts;
							static const std::vector<NavV2HazardBox_t> s_vNoHazards;
							if (pGraph->ComputeCostFieldImpl(tReq.m_vStart, vCosts,
								s_vNoHazards, s_vNoHazards, tReq.m_iLocalTeam,
								tReq.m_vDoorAccess, FLT_MAX, tReq.m_pCancel.get(), vTargetNodes,
								tReq.m_pNodeHazardCosts.get()))
							{
								for (size_t i = 0; i < vGoalNodes.size(); ++i)
								{
									const uint32_t dst = vGoalNodes[i];
									if (dst != kNavV2NoNode && dst < vCosts.size() && std::isfinite(vCosts[dst]))
										tRes.m_vReachable[i] = 1;
								}
							}
							else
							{
								bCancelled = tReq.m_pCancel && tReq.m_pCancel->load(std::memory_order_relaxed);
								tRes.m_bOk = false;
							}
						}
					}
				}
				{
					std::lock_guard<std::mutex> lock(m_tPendingMutex);
					if (m_pActiveCancel == tReq.m_pCancel)
						m_pActiveCancel.reset();
					m_bBusyOnBase.store(false, std::memory_order_release);
					// Resume a preempted reachability pass after higher-priority path work
					// unless a newer reachability request or shutdown superseded it.
					if (bCancelled && m_bRunning.load(std::memory_order_acquire) && !m_oPendingReach)
					{
						tReq.m_pCancel.reset();
						m_oPendingReach = std::move(tReq);
					}
				}
				if (!bCancelled)
				{
					std::lock_guard<std::mutex> lock(m_tCompletedMutex);
					m_oCompletedReach = std::move(tRes);
				}
			}
		}
	}
};

bool CNavEngineV2::HasActiveAttachedPads() const
{
	return m_cutGraph && m_cutGraph->m_pAttachedRuntime && !m_cutGraph->m_pAttachedRuntime->m_vPads.empty();
}

bool CNavEngineV2::IsPathWorkerBusyOnBase() const
{
	return m_pPathWorker && m_pPathWorker->HasBaseWork();
}

void CNavEngineV2::StopPathWorker()
{
	if (m_pPathWorker)
		m_pPathWorker->Stop();
	m_bReleaseBaseDeferred = false;
}

bool CNavEngineV2::SubmitPath(uint64_t uRequestId, uint64_t uWorldGeneration, const Vector& vStart, const Vector& vGoal,
	int iPriority, bool bRepathOnFail, bool bIgnoreTraces, const char** ppFailReason)
{
	if (ppFailReason)
		*ppFailReason = "V2 path worker unavailable";
	if (!DoorTopologyRevisionCurrent())
	{
		if (ppFailReason) *ppFailReason = "Updating door graph";
		return false;
	}
	if (!DoorTopologyUsable())
	{
		if (ppFailReason) *ppFailReason = "Door registry mismatch";
		return false;
	}
	if (HasActiveAttachedPads())
	{
		if (ppFailReason) *ppFailReason = "Attached pad active";
		return false;
	}
	if (!m_pPathWorker)
		m_pPathWorker = std::make_unique<V2PathWorker_t>();
	V2PathWorker_t::Request_t tReq;
	tReq.m_uRequestId = uRequestId;
	tReq.m_uWorldGeneration = uWorldGeneration;
	tReq.m_uRevision = m_revision;
	tReq.m_iPriority = iPriority;
	tReq.m_bRepathOnFail = bRepathOnFail;
	tReq.m_bIgnoreTraces = bIgnoreTraces;
	tReq.m_vStart = vStart;
	tReq.m_vGoal = vGoal;
	tReq.m_pOwner = this;
	if (m_cutGraph)
	{
		tReq.m_pCutSnapshot = m_cutGraph;
		tReq.m_bOnBase = false;
	}
	else
	{
		tReq.m_bOnBase = true;
	}
	tReq.m_pNodeHazardCosts = GetNodeHazardCosts(m_cutGraph ? *m_cutGraph : *this);
	tReq.m_vDoorAccess.resize(m_doorAccess.size());
	for (size_t i = 0; i < m_doorAccess.size(); ++i)
		tReq.m_vDoorAccess[i].directions = m_doorAccess[i].directions;
	tReq.m_vFloors = m_floors;
	tReq.m_iLocalTeam = m_iLocalTeam;
	return m_pPathWorker->Submit(std::move(tReq));
}

bool CNavEngineV2::SubmitReachability(const Vector& vStart, const std::vector<Vector>& vGoals, uint32_t uRequestId)
{
	if (!DoorTopologyUsable() || HasActiveAttachedPads())
		return false;
	if (!m_pPathWorker)
		m_pPathWorker = std::make_unique<V2PathWorker_t>();
	V2PathWorker_t::ReachRequest_t tReq;
	tReq.m_uRequestId = uRequestId;
	tReq.m_uRevision = m_revision;
	tReq.m_vStart = vStart;
	tReq.m_vGoals = vGoals;
	tReq.m_pOwner = this;
	if (m_cutGraph)
	{
		tReq.m_pCutSnapshot = m_cutGraph;
		tReq.m_bOnBase = false;
	}
	else
	{
		tReq.m_bOnBase = true;
	}
	tReq.m_pNodeHazardCosts = GetNodeHazardCosts(m_cutGraph ? *m_cutGraph : *this);
	tReq.m_vDoorAccess.resize(m_doorAccess.size());
	for (size_t i = 0; i < m_doorAccess.size(); ++i)
		tReq.m_vDoorAccess[i].directions = m_doorAccess[i].directions;
	tReq.m_iLocalTeam = m_iLocalTeam;
	return m_pPathWorker->SubmitReach(std::move(tReq));
}

bool CNavEngineV2::PollReachability(V2ReachResult_t& outResult)
{
	return m_pPathWorker && m_pPathWorker->PollReach(outResult);
}

bool CNavEngineV2::PollPath(V2PathResult_t& outResult)
{
	return m_pPathWorker && m_pPathWorker->Poll(outResult);
}

void CNavEngineV2::CancelPathQueries()
{
	if (m_pPathWorker)
		m_pPathWorker->CancelAll();
}
