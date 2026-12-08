#pragma once
#include "../../../SDK/SDK.h"

class CAutoTrickstab
{
private:
	struct DirResult_t
	{
		Vec3 vDir = {};
		Vec3 vEnd = {};
		std::vector<Vec3> vPath = {};
		bool bValid = false;
		bool bHitWall = false;
		bool bHittable = false;
		float flScore = -1.f;
		int iHitTick = -1;
		int iHitCount = 0;
		std::vector<char> vHits = {};
		Vec3 vHitPos = {};
		Vec3 vHitEye = {};
		Vec3 vHitFoe = {};
	};

	bool SimDir(CTFPlayer* pLocal, float flYawDeg, int iTicks, const Vec3& vLeadPos, const Vec3& vOMin, const Vec3& vOMax, const Vec3& vTMin, const Vec3& vTMax, DirResult_t& tOut);
	bool ResolveNeutral(CTFPlayer* pLocal, int iTicks, Vec3& vOut);
	float Wishdir(const Vec3& vResolved, const Vec3& vMyPos, const Vec3& vLeadPos, const Vec3& vCorner);
	bool StabAt(const Vec3& vSimEye, const Vec3& vFoePos, float flFoeYaw, float flFoeDeltaYaw, float flRange, const Vec3& vSwingMins, const Vec3& vSwingMaxs, CTFPlayer* pLocal, CTFPlayer* pTarget);
	float ScorePath(CTFPlayer* pLocal, CTFPlayer* pTarget, const std::vector<Vec3>& vPath, const std::vector<Vec3>& vFoePath, const Vec3& vLeadPos, const Vec3& vLeadEye, float flFoeYaw, float flFoeDeltaYaw, float flRange, const Vec3& vSwingMins, const Vec3& vSwingMaxs, Vec3& vHitPosOut, Vec3& vHitEyeOut, Vec3& vHitFoeOut, int& iHitTickOut, int& iHitCountOut, std::vector<char>& vHitsOut);
	void PlantMoves(CTFPlayer* pLocal, CUserCmd* pCmd, const Vec3& vWishDir);
	void PlantStrafeOnly(CTFPlayer* pLocal, CUserCmd* pCmd, const Vec3& vWishDir);

public:
	void Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd);
	bool IsCommitting() const { return m_bCommitting; }
	bool IsOldCommit() const { return m_bCommitOld; }
	int GetCommitLeft() const { return m_iCommitLeft; }
	int GetBonusLeft() const { return m_iBonusLeft; }

	Vec3 m_vBestDir = {};
	bool m_bHasBest = false;
	bool m_bBestHittable = false;
	int m_iTotalPoints = 0;
	int m_iMinTicks = -1;

private:
	bool m_bCommitting = false;
	bool m_bCommitOld = false;
	int m_iClaimTick = 0;
	Vec3 m_vCommitDir = {};
	int m_iCommitLeft = 0;
	int m_iCommitAge = 0;
	int m_iBonusLeft = 0;
};

ADD_FEATURE(CAutoTrickstab, AutoTrickstab);
