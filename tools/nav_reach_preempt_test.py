import subprocess, tempfile
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
import nav_door_test as doors

ENGINE = (ROOT / "Unibox/src/Features/NavBotV2/NavEngineV2.cpp").read_text(encoding="utf-8")
HEADER = (ROOT / "Unibox/src/Features/NavBotV2/NavEngineV2.h").read_text(encoding="utf-8")

worker_src = doors.fundamentals.excerpt(ENGINE, "struct CNavEngineV2::V2PathWorker_t", "// -----------------------------------------------------------------------------\n// Lifecycle")
result_src = doors.fundamentals.excerpt(HEADER, "\tstruct V2PathResult_t", "\tbool FindPath(")

src = r'''
#include <atomic>
#include <cassert>
#include <cfloat>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <thread>
#include <vector>

struct Vector { float x=0,y=0,z=0; };
constexpr uint32_t kNavV2NoNode = UINT32_MAX;
struct NavV2Floor_t { Vector top{}; };
inline float NavV2FloorHeight(const Vector& p, const std::vector<NavV2Floor_t>& floors) {
    return floors.empty() ? p.z : floors[0].top.z;
}
struct NavV2Waypoint_t { Vector pos{}, landing{}; uint8_t action=0; bool crouch=false; uint32_t m_uPosHandle=0, m_uLandingHandle=0; };
struct NavV2HazardBox_t { int v=0; };
struct NavV2AttachedRuntime_t { std::vector<int> m_vPads; };
static int NavV2AttachedPadOwner(const NavV2AttachedRuntime_t*, uint32_t) { return -1; }

struct CNavEngineV2 {
    struct DoorAccess_t { uint8_t directions = 0; std::vector<uint32_t> triggers; };
''' + result_src + r'''
    struct V2PathWorker_t;
    std::unique_ptr<V2PathWorker_t> m_pPathWorker;
    bool m_bReleaseBaseDeferred = false;
    std::shared_ptr<CNavEngineV2> m_cutGraph;
    std::unique_ptr<NavV2AttachedRuntime_t> m_pAttachedRuntime;
    std::vector<NavV2HazardBox_t> m_vStaticHazards, m_vDynamicHazards;
    std::vector<DoorAccess_t> m_doorAccess;
    std::vector<uint32_t> m_vNodeComp = {0, 0};
    uint32_t m_uNodeCount = 2;
    uint32_t m_uDoorRegistryCount = 0;
    std::vector<NavV2Floor_t> m_floors;
    int m_iLocalTeam = 2;
    uint32_t m_revision = 5;
    bool m_bReady = true;
    bool m_bDoorUsable = true;
    mutable std::atomic<int> m_iReachRuns{0};
    mutable std::atomic<int> m_iReachCancelled{0};
    mutable std::atomic<bool> m_bInReach{false};
    mutable std::atomic<int> m_iSawEmptyTriggers{0};
    mutable std::atomic<bool> m_bPathRanBeforeReachFinished{false};
    mutable std::atomic<bool> m_bReachCompletedOnce{false};

    bool IsReady() const { return m_bReady; }
    bool DoorTopologyUsable() const { return m_bDoorUsable; }
    bool IsPathWorkerBusyOnBase() const;
    void StopPathWorker();

    bool SnapToRoutingSurface(const Vector& p, uint32_t& node, Vector& point, float = 72.f,
        uint32_t = UINT32_MAX, int = -1, bool = false) const {
        node = p.x < 50.f ? 0u : 1u;
        point = p;
        return true;
    }

    std::shared_ptr<const std::vector<float>> GetNodeHazardCosts(const CNavEngineV2&) const { return nullptr; }
    bool ComputeCostFieldImpl(const Vector&, std::vector<float>& vOutCosts,
        const std::vector<NavV2HazardBox_t>&, const std::vector<NavV2HazardBox_t>&, int,
        const std::vector<DoorAccess_t>& access, float, const std::atomic<bool>* pCancel,
        std::span<const uint32_t>, const std::vector<float>* = nullptr) const {
        if (!access.empty() && access[0].triggers.empty())
            m_iSawEmptyTriggers.fetch_add(1);
        const int run = m_iReachRuns.fetch_add(1);
        m_bInReach.store(true, std::memory_order_release);
        for (int i = 0; i < (run == 0 ? 120 : 2); ++i) {
            if (pCancel && pCancel->load(std::memory_order_relaxed)) {
                m_iReachCancelled.fetch_add(1);
                m_bInReach.store(false, std::memory_order_release);
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        m_bInReach.store(false, std::memory_order_release);
        m_bReachCompletedOnce.store(true, std::memory_order_release);
        vOutCosts = {0.f, 100.f};
        return true;
    }

    bool FindPathImpl(const Vector& start, const Vector& goal, std::vector<NavV2Waypoint_t>& path,
        const std::vector<NavV2HazardBox_t>&, const std::vector<NavV2HazardBox_t>&, int,
        const std::vector<DoorAccess_t>& access, const std::atomic<bool>*,
        const std::vector<float>* = nullptr) const {
        if (!access.empty() && access[0].triggers.empty())
            m_iSawEmptyTriggers.fetch_add(1);
        if (!m_bReachCompletedOnce.load(std::memory_order_acquire))
            m_bPathRanBeforeReachFinished.store(true, std::memory_order_release);
        path.push_back({start, {}, 0, false, 0, 0});
        path.push_back({goal, {}, 0, false, 0, 0});
        return true;
    }
};
''' + worker_src + r'''

int main() {
    CNavEngineV2 g;
    g.m_uDoorRegistryCount = 2;
    g.m_doorAccess = { {3u, {10, 20, 30}}, {1u, {40, 50}} };

    // 1. Submit slow reachability pass, wait until it's actively running.
    assert(g.SubmitReachability({0,0,0}, {{100,0,0}}, 42u));
    for (int i = 0; i < 100 && !g.m_bInReach.load(std::memory_order_acquire); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    assert(g.m_bInReach.load(std::memory_order_acquire));

    // 2. Submit urgent path query -> MUST preempt oReach, run BEFORE oReach completes,
    //    AND oReach MUST auto-requeue and complete with m_uRequestId == 42u!
    assert(g.SubmitPath(7, 1, {0,0,0}, {100,0,0}, 1, false, false));

    CNavEngineV2::V2PathResult_t pRes;
    bool gotPath = false;
    for (int i = 0; i < 500 && !gotPath; ++i) {
        if (g.PollPath(pRes) && pRes.m_uRequestId == 7)
            gotPath = true;
        else
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    assert(gotPath && pRes.m_bOk && !pRes.m_bCancelled);
    assert(g.m_iReachCancelled.load() >= 1);
    assert(g.m_bPathRanBeforeReachFinished.load());

    CNavEngineV2::V2ReachResult_t rRes;
    bool gotReach = false;
    for (int i = 0; i < 500 && !gotReach; ++i) {
        if (g.PollReachability(rRes) && rRes.m_uRequestId == 42u)
            gotReach = true;
        else
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    assert(gotReach && rRes.m_bOk && rRes.m_vReachable.size() == 1 && rRes.m_vReachable[0] == 1);
    assert(g.m_iSawEmptyTriggers.load() >= 2); // Neither SubmitPath nor SubmitReachability copied triggers!
    g.StopPathWorker();
    std::cout << "PASS reach preemption + auto-requeue + trigger-free door copy\n";
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="v2-preempt-") as td:
    cpp = Path(td) / "test.cpp"
    exe = Path(td) / "test.exe"
    cpp.write_text(src, encoding="utf-8")
    subprocess.run(["g++", "-std=c++20", "-O1", "-pthread", str(cpp), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
