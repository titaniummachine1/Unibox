#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace ProjectileFlight
{
	inline float DirectChance(float flError, float flHalfWidth)
	{
		if (flError <= 0.f)
			return 1.f;
		const float flAxis = std::erf(std::max(flHalfWidth, 0.f) / flError);
		return flAxis * flAxis;
	}

	inline float SplashChance(float flError, float flRadius, float flDistance)
	{
		const float flReach = flRadius - flDistance;
		if (flReach <= 0.f)
			return 0.f;
		return flError > 0.f ? 1.f - std::exp(-(flReach * flReach) / (flError * flError)) : 1.f;
	}

	inline float SplashValue(float flError, float flRadius, float flDistance)
	{
		if (flRadius <= 0.f)
			return 0.f;
		const float flFalloff = std::min((flDistance + flError * 0.6f) / flRadius, 1.f);
		return SplashChance(flError, flRadius, flDistance) * (1.f - 0.5f * flFalloff);
	}

	template <typename TVector>
	bool SegmentHitsBox(const TVector& vStart, const TVector& vEnd, const TVector& vMins, const TVector& vMaxs)
	{
		float flEnter = 0.f, flLeave = 1.f;
		for (int i = 0; i < 3; i++)
		{
			const float flDelta = vEnd[i] - vStart[i];
			if (std::abs(flDelta) < 1e-6f)
			{
				if (vStart[i] < vMins[i] || vStart[i] > vMaxs[i])
					return false;
				continue;
			}
			const float flFirst = (vMins[i] - vStart[i]) / flDelta, flSecond = (vMaxs[i] - vStart[i]) / flDelta;
			flEnter = std::max(flEnter, std::min(flFirst, flSecond));
			flLeave = std::min(flLeave, std::max(flFirst, flSecond));
		}
		return flEnter <= flLeave;
	}

	template <typename TVector>
	bool PathHitsMover(const std::vector<TVector>& vPath, int iFirstTick, float flLead, const TVector& vOrigin, const TVector& vVelocity, const TVector& vMins, const TVector& vMaxs, float flInterval)
	{
		for (size_t i = std::max(iFirstTick, 1); i < vPath.size(); i++)
		{
			const TVector vAt = vOrigin + vVelocity * ((float(i) + flLead) * flInterval);
			if (SegmentHitsBox<TVector>(vPath[i - 1], vPath[i], vAt + vMins, vAt + vMaxs))
				return true;
		}
		return false;
	}

	template <typename TItem, typename TOpen>
	void KeepReachable(std::vector<TItem>& vItems, size_t uLimit, TOpen fOpen)
	{
		if (vItems.size() <= uLimit)
			return;
		std::vector<char> vReachable(vItems.size());
		std::transform(vItems.begin(), vItems.end(), vReachable.begin(), fOpen);
		const size_t uOpen = size_t(std::count(vReachable.begin(), vReachable.end(), 1));
		size_t uBlocked = uLimit - std::min(uOpen, uLimit - uLimit / 2);
		size_t uKept = 0;
		for (size_t i = 0; i < vItems.size() && uKept < uLimit; i++)
		{
			if (!vReachable[i] && !uBlocked)
				continue;
			uBlocked -= !vReachable[i];
			if (uKept != i)
				vItems[uKept] = std::move(vItems[i]);
			uKept++;
		}
		vItems.erase(vItems.begin() + uKept, vItems.end());
	}

	inline bool Arc(double dRangeSqr, double dHeight, double dSpeed, double dGravity, bool bLob, double& dTime)
	{
		if (!(dSpeed > 0.) || !(dRangeSqr >= 0.) || !std::isfinite(dRangeSqr) || !std::isfinite(dHeight)
			|| !std::isfinite(dSpeed) || !std::isfinite(dGravity))
			return false;

		const double dSpeedSqr = dSpeed * dSpeed;
		const double dDistanceSqr = dRangeSqr + dHeight * dHeight;
		if (dGravity == 0.)
		{
			dTime = std::sqrt(dDistanceSqr) / dSpeed;
			return std::isfinite(dTime);
		}

		const double dDisc = dSpeedSqr * dSpeedSqr - dGravity * (dGravity * dRangeSqr + 2. * dHeight * dSpeedSqr);
		if (dDisc < 0.)
			return false;

		const double dSum = dSpeedSqr - dGravity * dHeight + std::sqrt(dDisc);
		if (!(dSum > 0.))
			return false;
		dTime = std::sqrt(bLob ? 2. * dSum / (dGravity * dGravity) : 2. * dDistanceSqr / dSum);
		return std::isfinite(dTime);
	}

	inline bool Angle(double dRange, double dHeight, double dSpeed, double dGravity, bool bLob, float& flPitch, float& flTime)
	{
		double dTime;
		if (!(dRange >= 0.) || !Arc(dRange * dRange, dHeight, dSpeed, dGravity, bLob, dTime))
			return false;
		flPitch = float(std::atan2(dHeight + 0.5 * dGravity * dTime * dTime, dRange));
		flTime = float(dTime);
		return std::isfinite(flPitch) && std::isfinite(flTime);
	}

	template <typename TVector>
	bool Launch(const TVector& vDelta, double dSpeed, const TVector& vAdd, double dGravity, bool bLob,
		TVector& vOut, float& flTime, double dDrag)
	{
		if (!(dSpeed > 0.) || !std::isfinite(dSpeed) || !std::isfinite(dGravity) || !std::isfinite(dDrag)
			|| !std::isfinite(vDelta.x) || !std::isfinite(vDelta.y) || !std::isfinite(vDelta.z)
			|| !std::isfinite(vAdd.x) || !std::isfinite(vAdd.y) || !std::isfinite(vAdd.z))
			return false;

		constexpr double dMaxTime = 6.;
		double dRoot = -1.;
		if (dDrag <= 0. && vAdd.x == 0.f && vAdd.y == 0.f && vAdd.z == 0.f)
		{
			const double dRangeSqr = double(vDelta.x) * vDelta.x + double(vDelta.y) * vDelta.y;
			if ((bLob && dGravity == 0.) || !Arc(dRangeSqr, vDelta.z, dSpeed, dGravity, bLob, dRoot))
				return false;
		}
		else
		{
			struct Sample
			{
				double t, error, slope;
			};
			auto fSample = [&](double t)
			{
				const double x = vDelta.x - vAdd.x * t;
				const double y = vDelta.y - vAdd.y * t;
				const double z = vDelta.z - vAdd.z * t + 0.5 * dGravity * t * t;
				const double dReach = dDrag > 0. ? std::log1p(dDrag * dSpeed * t) / dDrag : dSpeed * t;
				const double dRate = dDrag > 0. ? dSpeed / (1. + dDrag * dSpeed * t) : dSpeed;
				const double dLengthSqr = x * x + y * y + z * z;
				const double dError = dLengthSqr - dReach * dReach;
				const double dTolerance = 32. * std::numeric_limits<double>::epsilon() * (dLengthSqr + dReach * dReach);
				return Sample{ t, std::abs(dError) <= dTolerance ? 0. : dError,
					-x * vAdd.x - y * vAdd.y + z * (dGravity * t - vAdd.z) - dReach * dRate };
			};
			auto fBracket = [&](Sample a, Sample b)
			{
				if (bLob ? a.error >= 0. || b.error < 0. : a.error <= 0. || b.error > 0.)
					return;
				if (b.error == 0.)
				{
					dRoot = b.t;
					return;
				}
				for (int i = 0; i < 32; ++i)
				{
					const auto mid = fSample(0.5 * (a.t + b.t));
					if ((mid.error < 0.) == bLob)
						a = mid;
					else
						b = mid;
				}
				dRoot = 0.5 * (a.t + b.t);
			};

			auto a = fSample(0.);
			constexpr int iSteps = 600;
			for (int i = 1; i <= iSteps; ++i)
			{
				const auto b = fSample(dMaxTime * i / iSteps);
				if ((a.slope < 0. && b.slope >= 0.) || (a.slope > 0. && b.slope <= 0.))
				{
					auto left = a, right = b;
					for (int j = 0; j < 32; ++j)
					{
						const auto mid = fSample(0.5 * (left.t + right.t));
						if ((mid.slope < 0.) == (a.slope < 0.))
							left = mid;
						else
							right = mid;
					}
					const auto extremum = fSample(0.5 * (left.t + right.t));
					if (extremum.error == 0.)
						dRoot = extremum.t;
					else
					{
						fBracket(a, extremum);
						fBracket(extremum, b);
					}
				}
				else
					fBracket(a, b);
				if (!bLob && dRoot > 0.)
					break;
				a = b;
			}
		}

		if (!(dRoot > 0. && dRoot <= dMaxTime))
			return false;
		const double x = vDelta.x - vAdd.x * dRoot;
		const double y = vDelta.y - vAdd.y * dRoot;
		const double z = vDelta.z - vAdd.z * dRoot + 0.5 * dGravity * dRoot * dRoot;
		const double dLength = std::sqrt(x * x + y * y + z * z);
		if (!(dLength > 0.) || !(float(dRoot) > 0.f))
			return false;
		vOut = TVector{ float(x / dLength), float(y / dLength), float(z / dLength) };
		flTime = float(dRoot);
		return true;
	}

	constexpr double RAD_TO_DEG = 57.29577951308232;

	struct FlightTable
	{
		struct Sample
		{
			float reach = 0.f, drop = 0.f, lateral = 0.f;
		};
		static constexpr int Rows = 17;
		static constexpr int MaxTicks = 192;
		static constexpr float PitchStep = 10.f;

		Sample samples[Rows][MaxTicks + 1] = {};
		float speed = 0.f;
		float gravity = 0.f;
		float pitch_fix = 0.f;
		float interval = 0.f;
		bool level_body = false;

		static constexpr float RowPitch(int iRow)
		{
			return (iRow - Rows / 2) * PitchStep;
		}

		template <typename TVector>
		void Store(int iRow, int iTick, const TVector& vPos)
		{
			const double dPitch = RowPitch(iRow) / RAD_TO_DEG;
			samples[iRow][iTick] = { float(vPos.x / std::cos(dPitch)), float(vPos.x * std::tan(dPitch) - vPos.z), vPos.y };
		}

		bool Solve(float flDist, float flHeight, bool bLob, float& flPitch, float& flTime,
			float flForward = 0.f, float flUp = 0.f, float flSide = 0.f, float* pYaw = nullptr) const
		{
			if (!(flDist > 0.f) || !std::isfinite(flDist) || !std::isfinite(flHeight) || !std::isfinite(flTime))
				return false;

			constexpr float flStep = float(PitchStep / RAD_TO_DEG);
			float flTick = std::min(flTime / interval, float(MaxTicks));
			float flAngle = flPitch;
			for (int j = 0; j < 10; ++j)
			{
				if (!(flTick > 0.f && flTick <= MaxTicks) || !std::isfinite(flAngle))
					return false;
				const float flRow = std::clamp(flAngle / flStep + Rows / 2, 0.f, float(Rows - 1));
				int i = std::clamp(int(flRow + 0.5f), 1, Rows - 2);
				if (level_body && i == Rows / 2)
					i += flRow < i ? -1 : 1;
				const float u = flRow - i;
				const int n = std::min(int(flTick), MaxTicks - 1);
				auto fSample = [&](int k, Sample& tSlope) -> Sample
				{
					const auto& a = samples[i - 1][k];
					const auto& b = samples[i][k];
					const auto& c = samples[i + 1][k];
					auto fBlend = [u](float flLeft, float flMid, float flRight, float& flSlope)
					{
						const float flLinear = 0.5f * (flRight - flLeft);
						const float flQuadratic = 0.5f * (flLeft - 2.f * flMid + flRight);
						flSlope = (flLinear + 2.f * flQuadratic * u) / flStep;
						return flMid + u * (flLinear + u * flQuadratic);
					};
					return { fBlend(a.reach, b.reach, c.reach, tSlope.reach), fBlend(a.drop, b.drop, c.drop, tSlope.drop),
						fBlend(a.lateral, b.lateral, c.lateral, tSlope.lateral) };
				};
				Sample da, db;
				const Sample a = fSample(n, da), b = fSample(n + 1, db);
				const float f = flTick - n;
				auto fLerp = [f](float x, float y) { return x + (y - x) * f; };
				const float flReach = fLerp(a.reach, b.reach) + flForward, flDrop = fLerp(a.drop, b.drop);
				const float dr = fLerp(da.reach, db.reach), dd = fLerp(da.drop, db.drop);
				const float s = std::sin(flAngle), c = std::cos(flAngle);
				const float x = flReach * c - flUp * s, z = flReach * s + flUp * c;
				const float flLateral = pYaw ? flSide - fLerp(a.lateral, b.lateral) : 0.f;
				const float flRange = pYaw ? std::sqrt(std::max(0.f, flDist * flDist - flLateral * flLateral)) : flDist;
				if (!(flRange > 0.f))
					return false;

				const float dx = flRange - x, dz = flHeight + flDrop - z;
				const float xt = (b.reach - a.reach) * c - flLateral / flRange * (b.lateral - a.lateral);
				const float zt = (b.reach - a.reach) * s - (b.drop - a.drop);
				const float xp = dr * c - z - flLateral / flRange * fLerp(da.lateral, db.lateral);
				const float zp = dr * s + x - dd;
				const float flDet = xt * zp - xp * zt;
				if (!std::isfinite(flDet) || (bLob ? flDet >= 0.f : flDet <= 0.f))
					return false;
				if (dx * dx + dz * dz < 0.0001f)
				{
					flPitch = flAngle;
					flTime = flTick * interval;
					if (pYaw)
						*pYaw = std::atan2(flLateral, flRange);
					return true;
				}
				flTick += (dx * zp - dz * xp) / flDet;
				flAngle += (xt * dz - zt * dx) / flDet;
				if (std::fabs(flAngle) > 1.5707964f)
					return false;
			}
			return false;
		}

		template <typename TVector>
		bool Muzzle(const TVector& vDelta, const TVector& vOffset, bool bLob, float& flPitch, float& flYaw, float& flTime) const
		{
			const double dDistSqr = double(vDelta.x) * vDelta.x + double(vDelta.y) * vDelta.y;
			const double dRangeSqr = dDistSqr - double(vOffset.y) * vOffset.y;
			if (!(dRangeSqr > 0.))
				return false;
			const float flFix = float(pitch_fix / RAD_TO_DEG);
			const float flForward = vOffset.x * std::cos(flFix) - vOffset.z * std::sin(flFix);
			const float flUp = vOffset.x * std::sin(flFix) + vOffset.z * std::cos(flFix);
			float flAngle, flYawOffset;
			if (!Angle(std::max(std::sqrt(dRangeSqr) - flForward, 0.), vDelta.z - flUp, speed, gravity, bLob, flAngle, flTime)
				|| !Solve(float(std::sqrt(dDistSqr)), vDelta.z, bLob, flAngle, flTime, flForward, flUp, vOffset.y, &flYawOffset))
				return false;
			flPitch = float(-flAngle * RAD_TO_DEG) - pitch_fix;
			flYaw = float(std::remainder((std::atan2(vDelta.y, vDelta.x) + flYawOffset) * RAD_TO_DEG, 360.));
			return std::fabs(flPitch) <= 89.f;
		}
	};

	template <typename TVector>
	bool Muzzle(const TVector& vDelta, const TVector& vOffset, float flRedirect, float flPitchFix, double dSpeed, double dGravity, bool bLob,
		float& flPitch, float& flYaw, float& flTime)
	{
		if (!(dSpeed > 0.) || (bLob && !dGravity) || !std::isfinite(vDelta.x) || !std::isfinite(vDelta.y) || !std::isfinite(vDelta.z))
			return false;

		double dDir[3] = { std::cos(flPitchFix / RAD_TO_DEG), 0., -std::sin(flPitchFix / RAD_TO_DEG) };
		if (flRedirect)
		{
			const double x = flRedirect - vOffset.x, y = -vOffset.y, z = -vOffset.z;
			const double dLength = std::sqrt(x * x + y * y + z * z);
			if (!(dLength > 0.))
				return false;
			dDir[0] = x / dLength, dDir[1] = y / dLength, dDir[2] = z / dLength;
		}
		const double dRangeSqr = double(vDelta.x) * vDelta.x + double(vDelta.y) * vDelta.y;
		const double dAlong = vOffset.x * dDir[0] + vOffset.y * dDir[1] + vOffset.z * dDir[2];
		const double dDistance = dRangeSqr + double(vDelta.z) * vDelta.z
			- (double(vOffset.x) * vOffset.x + double(vOffset.y) * vOffset.y + double(vOffset.z) * vOffset.z);
		if (!(dDistance > 0.))
			return false;

		double dTime = (std::sqrt(dAlong * dAlong + dDistance) - dAlong) / dSpeed;
		if (dGravity)
		{
			if (bLob && !Arc(dRangeSqr, vDelta.z, dSpeed, dGravity, true, dTime))
				return false;
			const double dLinear = 2. * dSpeed * dAlong, dQuadratic = dSpeed * dSpeed - dGravity * vDelta.z;
			for (int i = 0; i < 12; ++i)
			{
				const double dFall = dGravity * dGravity * dTime * dTime;
				const double dError = (dQuadratic - 0.25 * dFall) * dTime * dTime + dLinear * dTime - dDistance;
				const double dSlope = (2. * dQuadratic - dFall) * dTime + dLinear;
				if (bLob ? dSlope >= 0. : dSlope <= 0.)
					return false;
				if (std::fabs(dError) < 0.001)
					break;
				dTime -= dError / dSlope;
				if (i == 11 || !(dTime > 0.))
					return false;
			}
		}

		const double x = vOffset.x + dDir[0] * dTime * dSpeed, y = vOffset.y + dDir[1] * dTime * dSpeed, z = vOffset.z + dDir[2] * dTime * dSpeed;
		const double dForwardSqr = dRangeSqr - y * y;
		if (!(dForwardSqr > 0.) || !std::isfinite(dTime))
			return false;
		const double dForward = std::sqrt(dForwardSqr);
		flPitch = float((std::atan2(z, x) - std::atan2(vDelta.z + 0.5 * dGravity * dTime * dTime, dForward)) * RAD_TO_DEG);
		flYaw = float(std::remainder((std::atan2(vDelta.y, vDelta.x) + std::atan2(y, dForward)) * RAD_TO_DEG, 360.));
		flTime = float(dTime);
		return std::fabs(flPitch) <= 89.f && std::isfinite(flTime);
	}
}
