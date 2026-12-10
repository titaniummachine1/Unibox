#pragma once

#include "../../../SDK/SDK.h"

struct MoveStorage;

struct FakePeekPlanStep_t
{
	Vec3 m_vFeet = {};
	float m_flForward = 0.f;
	float m_flSide = 0.f;
	Vec3 m_vWorldMove = {};
};

struct FakePeekGeometryPlan_t
{
	std::array<FakePeekPlanStep_t, MAX_NEW_COMMANDS> m_aSteps = {};
	int m_iSteps = 0;
	int m_iTarget = 0;
	int m_iHitbox = -1;
	Vec3 m_vAim = {};
	float m_flTargetSimTime = 0.f;
	bool m_bBacktrack = false;
};

// Only geometry is selected here; weapon timing and packet commitment
// belong to the caller. Record-dependent data is copied into the result.
bool FakePeekBuildGeometryPlan(CTFPlayer* pLocal, CTFWeaponBase* pWeapon,
	const CUserCmd* pCmd, const MoveStorage& tAnchor, const Vec3& vEyeOffset,
	int iSide, int iMaxTicks, FakePeekGeometryPlan_t& tPlan);

// Reproject the simulated world input onto the command's actual yaw. Call
// after selecting the command's final view angles, including the shot angle.
bool FakePeekApplyPlanStep(CUserCmd* pCmd, const FakePeekPlanStep_t& tStep);
