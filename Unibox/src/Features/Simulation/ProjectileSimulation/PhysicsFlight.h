#pragma once

#include "../../../SDK/Definitions/Types.h"
#include "../../../Utils/Hash/FNV1A.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

struct PhysicsObject_t
{
	Vec3 m_vOrigin = {};
	Vec3 m_vVelocity = {};

	double m_adCenter[3] = {};
	float m_afSpeed[3] = {};
	float m_afRotSpeed[3] = {};
	double m_adQuat[4] = { 0.0, 0.0, 0.0, 1.0 };
	Vec3 m_vMassOffset = {};
	Vec3 m_vDragBasis = {};
	Vec3 m_vAngDragBasis = {};
	float m_flSpinCoupling = 0.f;
	float m_flAngularDamping = 0.f;
	float m_flGravityIVP = 0.f;
	float m_flDragCoeff = 0.f;
	float m_flMaxVelIVP = 0.f;
	float m_flMaxAngVelIVP = 0.f;
};

namespace PhysicsFlight
{
	constexpr float MetersPerInch = 0.0254f;
	constexpr float InchesPerMeter = 1.f / MetersPerInch;
	constexpr float AirDensity = 2.f;
	constexpr int LaunchLead = 1;
	constexpr float DefaultPipeYawSpin = -2400.f;
	constexpr float DefaultStickyYawSpin = -1560.f;
	constexpr float DefaultBallSpin = 50.f;

	namespace Model
	{
		constexpr char FestiveJar[] = "models/weapons/c_models/c_xms_urinejar.mdl";
		constexpr char DecoratedJar[] = "models/weapons/c_models/urinejar_festivizer_projectile.mdl";
		constexpr char DecoratedMilk[] = "models/workshop/weapons/c_models/c_madmilk/c_madmilk_festivizer_projectile.mdl";
		constexpr char DecoratedBread[] = "models/weapons/c_models/c_breadmonster/c_breadmonster_festivizer_projectile.mdl";
		constexpr char DecoratedBreadMilk[] = "models/weapons/c_models/c_breadmonster/c_breadmonster_milk_festivizer_projectile.mdl";
		constexpr char DecoratedCleaver[] = "models/workshop_partner/weapons/c_models/c_sd_cleaver/c_sd_cleaver_festivizer_projectile.mdl";
		constexpr char DecoratedGas[] = "models/weapons/c_models/c_gascan/c_gascan_festivizer_projectile.mdl";
	}

	enum class Kind { Straight, Grenade, Cleaver, Ball, Jar };

	struct Shape_t
	{
		Kind m_eKind = Kind::Straight;
		Vec3 m_vDragBasis = {};
		Vec3 m_vAngDragBasis = {};
		Vec3 m_vMassOffset = {};
		float m_flSpinCoupling = 0.f;
		float m_flAngularDamping = 0.f;
	};

	struct Launch_t
	{
		Vec3 m_vVelocity = {};
		Vec3 m_vAngularVelocity = {};
		float m_flDrag = 0.f;
		Vec3 m_vDragBasis = {};
		Vec3 m_vAngDragBasis = {};
		Vec3 m_vMassOffset = {};
		float m_flSpinCoupling = 0.f;
		float m_flAngularDamping = 0.f;
		float m_flMaxVelocity = 1000000.f;
		float m_flMaxAngularVelocity = 1000000.f;

		void SetShape(const Shape_t& tShape)
		{
			m_vDragBasis = tShape.m_vDragBasis;
			m_vAngDragBasis = tShape.m_vAngDragBasis;
			m_vMassOffset = tShape.m_vMassOffset;
			m_flSpinCoupling = tShape.m_flSpinCoupling;
			m_flAngularDamping = tShape.m_flAngularDamping;
		}
	};

	inline Shape_t GetShape(uint32_t uType)
	{
		using FNV1A::Hash32Const;
		switch (uType)
		{
		case Hash32Const("models/weapons/w_models/w_grenade_grenadelauncher.mdl"):
		case Hash32Const("models/workshop/weapons/c_models/c_quadball/w_quadball_grenade.mdl"):
			return { Kind::Grenade, { 0.003902333f, 0.009962365f, 0.009962363f }, { 0.003618490f, 0.001514323f, 0.001514323f }, { -0.516421f, 0.f, 0.f }, 1.f - 0.010636721f / 0.036975173f };
		case Hash32Const("models/weapons/w_models/w_stickybomb.mdl"):
		case Hash32Const("models/workshop/weapons/c_models/c_kingmaker_sticky/w_kingmaker_stickybomb.mdl"):
		case Hash32Const("models/weapons/w_models/w_stickybomb_d.mdl"):
			return { Kind::Grenade, { 0.007491376f, 0.007491376f, 0.007305639f }, { 0.002776991f, 0.002842489f, 0.002811848f } };
		case Hash32Const("models/weapons/w_models/w_stickybomb2.mdl"):
			return { Kind::Grenade, { 0.007394054f, 0.007394054f, 0.007099600f }, { 0.002654363f, 0.002716814f, 0.002708289f } };
		case Hash32Const("models/weapons/w_models/w_cannonball.mdl"):
			return { Kind::Grenade, { 0.020971043f, 0.019420026f, 0.020971043f }, { 0.012996834f, 0.013495914f, 0.013714014f }, { 0.f, 0.0207911f, 0.f } };
		case Hash32Const("models/workshop_partner/weapons/c_models/c_sd_cleaver/c_sd_cleaver.mdl"):
			return { Kind::Cleaver, { 0.022287412f, 0.005207747f, 0.110696726f }, { 0.013981557f, 0.043243038f, 0.003464761f }, { 2.0269f, -0.347142f, 6.7897f } };
		case Hash32Const(Model::DecoratedCleaver):
			return { Kind::Cleaver, { 0.006578870f, 0.017678715f, 0.110699445f }, { 0.042899314f, 0.014014496f, 0.002928690f }, { -6.78968f, -0.041429f, 1.67982f } };
		case Hash32Const("models/weapons/w_models/w_baseball.mdl"):
			return { Kind::Ball, { 0.006645148f, 0.006580632f, 0.006709664f }, { 0.002233215f, 0.002245916f, 0.002206292f }, { 0.000979f, 0.002187f, 0.002532f } };
		case Hash32Const("models/weapons/c_models/c_xms_festive_ornament.mdl"):
			return { Kind::Ball, { 0.010867029f, 0.010872662f, 0.010803525f }, { 0.002081375f, 0.002161945f, 0.002069316f } };
		case Hash32Const("models/weapons/c_models/urinejar.mdl"):
			return { Kind::Jar, { 0.005127196f, 0.002925191f, 0.004336738f }, { 0.000640789f, 0.001349761f, 0.000717155f }, { -0.0040384f, 0.00282407f, 1.42204f } };
		case Hash32Const(Model::FestiveJar):
			return { Kind::Jar, { 0.005082988f, 0.002930334f, 0.004501499f }, { 0.000770731f, 0.001576037f, 0.000809278f }, { 0.0865752f, -0.202566f, 1.72504f } };
		case Hash32Const(Model::DecoratedJar):
			return { Kind::Jar, { 0.005128581f, 0.002895666f, 0.004203268f }, { 0.000618853f, 0.001301709f, 0.000707424f }, { 0.00176526f, 0.00388829f, 1.39051f } };
		case Hash32Const("models/workshop/weapons/c_models/c_madmilk/c_madmilk.mdl"):
			return { Kind::Jar, { 0.005514078f, 0.002313107f, 0.005557581f }, { 0.000684370f, 0.001439245f, 0.000680285f }, { -0.0242963f, -0.00767109f, -0.462116f }, 0.f, 4.f };
		case Hash32Const(Model::DecoratedMilk):
			return { Kind::Jar, { 0.002331356f, 0.005514081f, 0.005514081f }, { 0.001434528f, 0.000681608f, 0.000681770f }, { 0.460017f, -0.00822634f, -0.0230303f }, 0.f, 4.f };
		case Hash32Const("models/weapons/c_models/c_breadmonster/c_breadmonster.mdl"):
		case Hash32Const(Model::DecoratedBread):
			return { Kind::Jar, { 0.002208090f, 0.001639624f, 0.002187194f }, { 0.000798604f, 0.001514887f, 0.000879001f }, { 0.0395081f, 0.00444798f, 3.62629f } };
		case Hash32Const("models/weapons/c_models/c_breadmonster/c_breadmonster_milk.mdl"):
			return { Kind::Jar, { 0.002335449f, 0.001960148f, 0.001919872f }, { 0.000671912f, 0.001063609f, 0.000746691f }, { 0.000348526f, -0.00108088f, 1.57332f } };
		case Hash32Const(Model::DecoratedBreadMilk):
			return { Kind::Jar, { 0.002335449f, 0.001960147f, 0.001919874f }, { 0.000671754f, 0.001063654f, 0.000746510f }, { 0.000074496f, -0.000959639f, 1.5724f } };
		case Hash32Const("models/weapons/c_models/c_gascan/c_gascan.mdl"):
			return { Kind::Jar, { 0.026457872f, 0.021752154f, 0.058396488f }, { 0.035107002f, 0.031449116f, 0.023302286f }, { 7.86499f, -0.525539f, -3.13173f } };
		case Hash32Const(Model::DecoratedGas):
			return { Kind::Jar, { 0.026397895f, 0.021779817f, 0.058978599f }, { 0.035035399f, 0.031220171f, 0.022943336f }, { 7.88864f, -0.548476f, -3.15433f } };
		}
		return {};
	}

	inline void QuatToMatrix(const double q[4], double m[3][3])
	{
		const double x2 = q[0] + q[0], y2 = q[1] + q[1], z2 = q[2] + q[2];
		const double xx = q[0] * x2, xy = q[0] * y2, xz = q[0] * z2;
		const double yy = q[1] * y2, yz = q[1] * z2, zz = q[2] * z2;
		const double wx = q[3] * x2, wy = q[3] * y2, wz = q[3] * z2;

		m[0][0] = 1.0 - (yy + zz), m[0][1] = xy - wz, m[0][2] = xz + wy;
		m[1][0] = xy + wz, m[1][1] = 1.0 - (xx + zz), m[1][2] = yz - wx;
		m[2][0] = xz - wy, m[2][1] = yz + wx, m[2][2] = 1.0 - (xx + yy);
	}

	inline void MatrixToQuat(const double m[3][3], double q[4])
	{
		const double dTrace = m[0][0] + m[1][1] + m[2][2];
		if (dTrace > 0.0)
		{
			double s = std::sqrt(dTrace + 1.0);
			q[3] = s * 0.5;
			s = 0.5 / s;
			q[0] = (m[2][1] - m[1][2]) * s;
			q[1] = (m[0][2] - m[2][0]) * s;
			q[2] = (m[1][0] - m[0][1]) * s;
		}
		else
		{
			static constexpr int aNext[3] = { 1, 2, 0 };
			int i = 0;
			if (m[1][1] > m[0][0])
				i = 1;
			if (m[2][2] > m[i][i])
				i = 2;
			const int j = aNext[i], k = aNext[j];

			double s = std::sqrt((m[i][i] - (m[j][j] + m[k][k])) + 1.0);
			q[i] = s * 0.5;
			if (s != 0.0)
				s = 0.5 / s;
			q[3] = (m[k][j] - m[j][k]) * s;
			q[j] = (m[j][i] + m[i][j]) * s;
			q[k] = (m[k][i] + m[i][k]) * s;
		}

		const double dNormSqr = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
		if (dNormSqr > 1e-19)
		{
			const double dInverse = 1.0 / std::sqrt(dNormSqr);
			for (int i = 0; i < 4; i++)
				q[i] *= dInverse;
		}
	}

	inline void QuatMult(const double a[4], const double b[4], double out[4])
	{
		const double x = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
		const double y = a[3] * b[1] + a[1] * b[3] + a[2] * b[0] - a[0] * b[2];
		const double z = a[3] * b[2] + a[2] * b[3] + a[0] * b[1] - a[1] * b[0];
		const double w = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
		out[0] = x, out[1] = y, out[2] = z, out[3] = w;
	}

	inline void NormalizeQuat(double q[4])
	{
		const double dLengthSqr = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
		if (std::fabs(1.0 - dLengthSqr) <= 1e-12)
			return;

		const double dInverse = 1.0 / std::sqrt(dLengthSqr);
		for (int i = 0; i < 4; i++)
			q[i] *= dInverse;
	}

	inline void RotationQuat(const float aAngles[3], double dFactor, double q[4])
	{
		const double dHalf = dFactor * 0.5;
		for (int i = 0; i < 3; i++)
			q[i] = std::sin(double(aAngles[i]) * dHalf);

		double dSqr = q[0] * q[0] + q[1] * q[1] + q[2] * q[2];
		if (dSqr > 1.0)
		{
			const double dScale = 0.999999999 / std::sqrt(dSqr);
			for (int i = 0; i < 3; i++)
				q[i] *= dScale;
			dSqr = q[0] * q[0] + q[1] * q[1] + q[2] * q[2];
		}
		q[3] = std::sqrt(std::max(0.0, 1.0 - dSqr));
	}

	inline double LengthSqr(const float v[3])
	{
		return double(v[0]) * v[0] + double(v[1]) * v[1] + double(v[2]) * v[2];
	}

	inline Vec3 ToSource(const float v[3])
	{
		return { v[0] * InchesPerMeter, v[2] * InchesPerMeter, -v[1] * InchesPerMeter };
	}

	inline Vec3 RotatedOffset(const double m[3][3], const Vec3& vOffset)
	{
		float aOut[3];
		for (int i = 0; i < 3; i++)
			aOut[i] = float(m[i][0] * vOffset.x - m[i][1] * vOffset.z + m[i][2] * vOffset.y);
		return { aOut[0], aOut[2], -aOut[1] };
	}

	inline void ClampLength(float v[3], float flMax)
	{
		const double dLength = std::sqrt(LengthSqr(v));
		if (flMax <= 0.f || float(dLength) <= flMax)
			return;

		const double dScale = double(flMax) / dLength;
		for (int i = 0; i < 3; i++)
			v[i] = float(double(v[i]) * dScale);
	}

	inline void Init(PhysicsObject_t& tObj, const Launch_t& tLaunch, const Vec3& vPos, const Vec3& vForward, const Vec3& vRight, const Vec3& vUp, float flGravity)
	{
		tObj = {};
		tObj.m_vOrigin = vPos;

		const Vec3& vVel = tLaunch.m_vVelocity;
		tObj.m_afSpeed[0] = float(double(vVel.x) * double(MetersPerInch));
		tObj.m_afSpeed[1] = float(-double(vVel.z) * double(MetersPerInch));
		tObj.m_afSpeed[2] = float(double(vVel.y) * double(MetersPerInch));

		const Vec3& vSpin = tLaunch.m_vAngularVelocity;
		tObj.m_afRotSpeed[0] = Math::Deg2Rad(vSpin.x);
		tObj.m_afRotSpeed[1] = -Math::Deg2Rad(vSpin.z);
		tObj.m_afRotSpeed[2] = Math::Deg2Rad(vSpin.y);

		tObj.m_flMaxVelIVP = tLaunch.m_flMaxVelocity * MetersPerInch;
		tObj.m_flMaxAngVelIVP = Math::Deg2Rad(tLaunch.m_flMaxAngularVelocity);
		ClampLength(tObj.m_afSpeed, tObj.m_flMaxVelIVP);
		ClampLength(tObj.m_afRotSpeed, tObj.m_flMaxAngVelIVP);
		tObj.m_vVelocity = ToSource(tObj.m_afSpeed);

		const double m[3][3] = {
			{ double(vForward.x), double(-vUp.x), double(-vRight.x) },
			{ double(-vForward.z), double(vUp.z), double(vRight.z) },
			{ double(vForward.y), double(-vUp.y), double(-vRight.y) }
		};
		MatrixToQuat(m, tObj.m_adQuat);

		tObj.m_vMassOffset = tLaunch.m_vMassOffset;
		const Vec3 vOffset = RotatedOffset(m, tObj.m_vMassOffset);
		tObj.m_adCenter[0] = double(vPos.x) + vOffset.x;
		tObj.m_adCenter[1] = double(vPos.y) + vOffset.y;
		tObj.m_adCenter[2] = double(vPos.z) + vOffset.z;

		tObj.m_flSpinCoupling = tLaunch.m_flSpinCoupling;
		tObj.m_flAngularDamping = tLaunch.m_flAngularDamping;
		tObj.m_flGravityIVP = flGravity * MetersPerInch;
		tObj.m_flDragCoeff = tLaunch.m_flDrag;
		tObj.m_vDragBasis = tLaunch.m_vDragBasis;
		tObj.m_vAngDragBasis = tLaunch.m_vAngDragBasis;
	}

	inline void AdvanceRotation(PhysicsObject_t& tObj, double dDelta)
	{
		float* pSpin = tObj.m_afRotSpeed;
		double qRotation[4] = { 0.0, 0.0, 0.0, 1.0 };
		if (tObj.m_flSpinCoupling && pSpin[0] && (pSpin[1] || pSpin[2]))
		{
			const double dSpeed = std::sqrt(LengthSqr(pSpin));
			const int iSteps = 1 + int(std::min(12.0 * dSpeed * dDelta, 63.0));
			const double dStep = dDelta / iSteps;
			const float flTurn = float(dStep * tObj.m_flSpinCoupling * pSpin[0]);
			for (int i = 0; i < iSteps; i++)
			{
				double qStep[4];
				RotationQuat(pSpin, dStep, qStep);
				QuatMult(qStep, qRotation, qRotation);
				const float flOld = pSpin[1];
				pSpin[1] += pSpin[2] * flTurn;
				pSpin[2] -= flOld * flTurn;
			}
		}
		else
			RotationQuat(pSpin, dDelta, qRotation);
		QuatMult(tObj.m_adQuat, qRotation, tObj.m_adQuat);
		NormalizeQuat(tObj.m_adQuat);
	}

	inline void Damp(float v[3], float flDrag, double dScale, float flDelta)
	{
		const float flForce = std::max(float(dScale * double(flDrag) * double(AirDensity) * flDelta), -1.f);
		if (flForce < 0.f)
		{
			for (int i = 0; i < 3; i++)
				v[i] += v[i] * flForce;
		}
	}

	inline void Limit(float v[3], float flMax, double dKeep)
	{
		const double dLengthSqr = LengthSqr(v), dMax = flMax;
		if (flMax <= 0.f || dLengthSqr <= dMax * dMax)
			return;

		const float flScale = float(dMax * dKeep / std::sqrt(dLengthSqr));
		for (int i = 0; i < 3; i++)
			v[i] *= flScale;
	}

	inline void Step(PhysicsObject_t& tObj, float flDelta)
	{
		double m[3][3];
		QuatToMatrix(tObj.m_adQuat, m);

		float* pSpeed = tObj.m_afSpeed;
		float* pSpin = tObj.m_afRotSpeed;
		pSpeed[1] += tObj.m_flGravityIVP * flDelta;

		float aLocal[3];
		for (int i = 0; i < 3; i++)
			aLocal[i] = float(m[0][i] * double(pSpeed[0]) + m[1][i] * double(pSpeed[1]) + m[2][i] * double(pSpeed[2]));

		Damp(pSpeed, tObj.m_flDragCoeff * (std::fabs(aLocal[0] * tObj.m_vDragBasis.x) + std::fabs(aLocal[1] * tObj.m_vDragBasis.y) + std::fabs(aLocal[2] * tObj.m_vDragBasis.z)), -0.5, flDelta);

		if (tObj.m_flAngularDamping)
		{
			for (int i = 0; i < 3; i++)
				pSpin[i] *= std::max(0.f, 1.f - tObj.m_flAngularDamping * flDelta);
		}
		Damp(pSpin, tObj.m_flDragCoeff * (std::fabs(pSpin[0] * tObj.m_vAngDragBasis.x) + std::fabs(pSpin[1] * tObj.m_vAngDragBasis.y) + std::fabs(pSpin[2] * tObj.m_vAngDragBasis.z)), -1.0, flDelta);

		Limit(pSpin, tObj.m_flMaxAngVelIVP, 0.9);
		Limit(pSpeed, tObj.m_flMaxVelIVP, 0.99);

		AdvanceRotation(tObj, flDelta);
		QuatToMatrix(tObj.m_adQuat, m);
		const Vec3 vOffset = RotatedOffset(m, tObj.m_vMassOffset);
		tObj.m_vVelocity = ToSource(pSpeed);
		tObj.m_adCenter[0] += double(tObj.m_vVelocity.x) * flDelta;
		tObj.m_adCenter[1] += double(tObj.m_vVelocity.y) * flDelta;
		tObj.m_adCenter[2] += double(tObj.m_vVelocity.z) * flDelta;
		tObj.m_vOrigin = { float(tObj.m_adCenter[0] - vOffset.x), float(tObj.m_adCenter[1] - vOffset.y), float(tObj.m_adCenter[2] - vOffset.z) };
	}
}
