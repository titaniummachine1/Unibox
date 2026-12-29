#include "NavHull.h"
#include <algorithm>
#include <array>

namespace NavHull
{
	bool SweepHull(ITraceFilter* pFilter, const Vector& vFrom, const Vector& vTo, float flHalfWidth, float flTop, CGameTrace& tTrace)
	{
		SDK::TraceHull(vFrom, vTo, { -flHalfWidth, -flHalfWidth, 0.f }, { flHalfWidth, flHalfWidth, flTop }, MASK_PLAYERSOLID, pFilter, &tTrace);
		return !tTrace.startsolid && !tTrace.allsolid && tTrace.fraction >= 1.f;
	}

	bool DropHullToFloor(ITraceFilter* pFilter, const Vector& vRaised, float flHalfWidth, float flTop, float flLowestZ, Vector& vFloor)
	{
		CGameTrace tTrace{};
		SDK::TraceHull(vRaised, { vRaised.x, vRaised.y, flLowestZ }, { -flHalfWidth, -flHalfWidth, 0.f }, { flHalfWidth, flHalfWidth, flTop }, MASK_PLAYERSOLID, pFilter, &tTrace);
		if (tTrace.startsolid || tTrace.allsolid || tTrace.fraction >= 1.f)
			return false;
		vFloor = tTrace.endpos;
		return true;
	}

	namespace
	{
		// Detailed ground-following fallback. Used only when the cheap lifted
		// hull sweep or floor probes see complex stairs/slopes/gaps.
		bool WalkHullDetailed(ITraceFilter* pFilter, const Vector& vFrom, const Vector& vTo, float flHalfWidth, bool bAllowCrouch,
			bool bInitialCrouch, bool& bCrouch, PathHullSegment_t& tSegment, CBaseEntity*& pHit)
		{
			const Vector vStepUp = { 0.f, 0.f, PLAYER_STEP_HEIGHT };
			tSegment.m_vProfile.clear();
			Vector vDir = vTo - vFrom;
			vDir.z = 0.f;
			const float flLength = vDir.Normalize();
			const float flFloorMin = std::min(vFrom.z, vTo.z) - kHullSurfaceTolerance;
			const float flFloorMax = std::max(vFrom.z, vTo.z) + kHullSurfaceTolerance;
			bool bWorkCrouch = bInitialCrouch;
			Vector vPos = vFrom;
			Vector vFloor{};
			if (DropHullToFloor(pFilter, vFrom + vStepUp, flHalfWidth, bWorkCrouch ? kHullDuckTop : kHullStandTop, vFrom.z - kHullSurfaceTolerance, vFloor))
				vPos = vFloor;
			tSegment.m_vProfile.push_back(vPos);

			const int nSteps = std::max(static_cast<int>(std::ceil(flLength / kHullWalkStep)), 1);
			for (int iStep = 1; iStep <= nSteps; ++iStep)
			{
				const float flT = std::min(static_cast<float>(iStep) * kHullWalkStep, flLength);
				const Vector vRaised = vPos + vStepUp;
				const Vector vRaisedNext = { vFrom.x + vDir.x * flT, vFrom.y + vDir.y * flT, vRaised.z };

				CGameTrace tTrace{};
				if (!SweepHull(pFilter, vRaised, vRaisedNext, flHalfWidth, bWorkCrouch ? kHullDuckTop : kHullStandTop, tTrace))
				{
					CGameTrace tDuckTrace{};
					if (bWorkCrouch || !bAllowCrouch || !SweepHull(pFilter, vRaised, vRaisedNext, flHalfWidth, kHullDuckTop, tDuckTrace))
					{
						tSegment.m_bBlocked = true;
						tSegment.m_vHit = tTrace.endpos - vStepUp;
						pHit = tTrace.m_pEnt;
						bCrouch = bWorkCrouch;
						return false;
					}
					bWorkCrouch = true;
				}

				if (!DropHullToFloor(pFilter, vRaisedNext, flHalfWidth, bWorkCrouch ? kHullDuckTop : kHullStandTop, std::min(vPos.z - PLAYER_STEP_HEIGHT, flFloorMin), vFloor)
					|| vFloor.z > flFloorMax)
				{
					tSegment.m_bGap = true;
					tSegment.m_vHit = vRaisedNext - vStepUp;
					bCrouch = bWorkCrouch;
					return false;
				}

				vPos = vFloor;
				tSegment.m_vProfile.push_back(vPos);
			}
			bCrouch = bWorkCrouch;
			return true;
		}
	}

	bool WalkHull(ITraceFilter* pFilter, const Vector& vFrom, const Vector& vTo, float flHalfWidth, bool bAllowCrouch,
		bool& bCrouch, PathHullSegment_t& tSegment, CBaseEntity*& pHit)
	{
		tSegment.m_vProfile.clear();
		tSegment.m_bBlocked = false;
		tSegment.m_bGap = false;
		tSegment.m_vHit = {};
		pHit = nullptr;

		const Vector vStepUp = { 0.f, 0.f, PLAYER_STEP_HEIGHT };
		const bool bInitialCrouch = bCrouch;
		const Vector vDelta = vTo - vFrom;
		const float flLength2D = std::hypot(vDelta.x, vDelta.y);

		// Fast path: one lifted full-hull sweep plus sparse downward floor rays.
		// The lifted hull clears <=18hu steps/stairs; clear routes avoid the
		// much more expensive per-10hu step-and-drop profile.
		bool bFastCrouch = bInitialCrouch;
		CGameTrace tSweep{};
		bool bSweepOK = SweepHull(pFilter, vFrom + vStepUp, vTo + vStepUp, flHalfWidth,
			bFastCrouch ? kHullDuckTop : kHullStandTop, tSweep);
		if (!bSweepOK && !bFastCrouch && bAllowCrouch)
		{
			CGameTrace tDuck{};
			if (SweepHull(pFilter, vFrom + vStepUp, vTo + vStepUp, flHalfWidth, kHullDuckTop, tDuck))
			{
				bFastCrouch = true;
				bSweepOK = true;
			}
		}
		if (bSweepOK)
		{
			bool bFloorOk = true;
			if (flLength2D > 4.f)
			{
				const int iSamples = std::max(1, static_cast<int>(std::ceil(flLength2D / 24.f)));
				const float flMinZ = std::min(vFrom.z, vTo.z) - kHullSurfaceTolerance;
				const float flMaxZ = std::max(vFrom.z, vTo.z) + kHullSurfaceTolerance;
				for (int i = 0; i <= iSamples; ++i)
				{
					const float flT = static_cast<float>(i) / static_cast<float>(iSamples);
					const Vector vP = vFrom + vDelta * flT;
					CGameTrace tFloor{};
					SDK::Trace(vP + Vector(0.f, 0.f, PLAYER_STEP_HEIGHT), vP - Vector(0.f, 0.f, PLAYER_STEP_HEIGHT * 3.f),
						MASK_PLAYERSOLID, pFilter, &tFloor);
					if (tFloor.startsolid || tFloor.allsolid || tFloor.fraction >= 1.f
						|| tFloor.plane.normal.z < 0.7f
						|| tFloor.endpos.z < flMinZ || tFloor.endpos.z > flMaxZ)
					{
						bFloorOk = false;
						break;
					}
				}
			}
			if (bFloorOk)
			{
				bCrouch = bFastCrouch;
				return true;
			}
		}

		// Complex geometry (slopes/stairs/obstacles/gaps): accurate fallback.
		return WalkHullDetailed(pFilter, vFrom, vTo, flHalfWidth, bAllowCrouch, bInitialCrouch, bCrouch, tSegment, pHit);
	}

	static bool CanDropAt(ITraceFilter* pFilter, const Vector& vFrom, const Vector& vDrop, const CNavArea& tTarget, float flMargin, float flTop, Vector& vLanding)
	{
		if (!tTarget.IsOverlapping(vDrop, kDropReach))
			return false;

		const Vector vStepUp = { 0.f, 0.f, PLAYER_STEP_HEIGHT };
		const float flFloor = tTarget.GetNearestPoint(Vector2D(vDrop.x, vDrop.y)).z;
		if (!DropHullToFloor(pFilter, vDrop + vStepUp, HALF_PLAYER_WIDTH + flMargin, flTop, flFloor - kHullSurfaceTolerance, vLanding)
			|| vLanding.z > flFloor + kHullSurfaceTolerance)
			return false;

		CGameTrace tTrace{};
		if (!SweepHull(pFilter, vFrom + vStepUp, vDrop + vStepUp, NAV_GEN_HALF_WIDTH, flTop, tTrace))
			return false;
		if (tTarget.IsOverlapping(vLanding))
			return true;

		return SweepHull(pFilter, vLanding + vStepUp, GetSafePointOnArea(&tTarget, vLanding) + vStepUp, NAV_GEN_HALF_WIDTH, flTop, tTrace);
	}

	static float FitDropAxis(ITraceFilter* pFilter, const Vector& vDrop, const Vector& vAxis, float flValue)
	{
		constexpr float flInset = HALF_PLAYER_WIDTH + kDropEdgeMargin;
		auto Clearance = [&](float flSign)
			{
				CGameTrace tTrace{};
				SDK::TraceHull(vDrop, vDrop + vAxis * (kDropReach * flSign), { -1.f, -1.f, -PLAYER_STEP_HEIGHT }, { 1.f, 1.f, -1.f }, MASK_PLAYERSOLID, pFilter, &tTrace);
				return tTrace.fraction * kDropReach + 1.f;
			};

		const float flLow = Clearance(-1.f);
		const float flHigh = Clearance(1.f);
		if (flLow + flHigh <= flInset * 2.f)
			return flValue + (flHigh - flLow) * 0.5f;
		return std::clamp(flValue, flValue - flLow + flInset, flValue + flHigh - flInset);
	}

	bool FitDrop(ITraceFilter* pFilter, const Vector& vFrom, const Vector& vDeparture, const CNavArea& tTarget, bool bCrouch, Vector& vLanding, bool& bMoved)
	{
		constexpr float flSeedStep = 16.f;
		constexpr int nSeedRadius = 5;
		constexpr std::array aMargins = { kDropEdgeMargin, kDropEdgeMargin * 0.5f, 0.f };
		const float flTop = bCrouch ? kHullDuckTop : kHullStandTop;

		bMoved = false;
		if (CanDropAt(pFilter, vFrom, vDeparture, tTarget, kDropEdgeMargin, flTop, vLanding))
			return true;

		std::vector<Vector> vSeeds;
		vSeeds.reserve((nSeedRadius * 2 + 1) * (nSeedRadius * 2 + 1));
		for (int iX = -nSeedRadius; iX <= nSeedRadius; ++iX)
		{
			for (int iY = -nSeedRadius; iY <= nSeedRadius; ++iY)
				vSeeds.push_back(vDeparture + Vector(iX * flSeedStep, iY * flSeedStep, 0.f));
		}
		std::ranges::sort(vSeeds, {}, [&](const Vector& vSeed) { return vSeed.DistTo2DSqr(vDeparture); });

		size_t iBest = aMargins.size();
		for (const Vector& vSeed : vSeeds)
		{
			if (!tTarget.IsOverlapping(vSeed, kDropReach))
				continue;

			Vector vFloor{};
			const float flFloor = tTarget.GetNearestPoint(Vector2D(vSeed.x, vSeed.y)).z;
			if (!DropHullToFloor(pFilter, vSeed + Vector(0.f, 0.f, PLAYER_STEP_HEIGHT), 1.f, flTop, flFloor - kHullSurfaceTolerance, vFloor)
				|| vFloor.z > flFloor + kHullSurfaceTolerance)
				continue;

			Vector vDrop = vSeed;
			vDrop.x = FitDropAxis(pFilter, vDrop, { 1.f, 0.f, 0.f }, vDrop.x);
			vDrop.y = FitDropAxis(pFilter, vDrop, { 0.f, 1.f, 0.f }, vDrop.y);
			for (size_t iMargin = 0; iMargin < iBest; ++iMargin)
			{
				if (!CanDropAt(pFilter, vFrom, vDrop, tTarget, aMargins[iMargin], flTop, vFloor))
					continue;

				iBest = iMargin;
				vLanding = vFloor;
				break;
			}
			if (iBest == 0)
				break;
		}

		bMoved = iBest < aMargins.size();
		return bMoved;
	}
}
