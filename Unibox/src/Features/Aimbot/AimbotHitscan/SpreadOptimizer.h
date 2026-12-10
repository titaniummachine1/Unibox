#pragma once
#include "../../../SDK/SDK.h"

// CSpreadOptimizer: exact spread coverage search for hitscan.
//
// The engine takes the shot's spread offset from a seed, and the effective seed
// is (seed & 255) - see CBaseEntity::GetPredictionRandomSeed in
// game/shared/baseentity_shared.cpp and the &255 at baseentity_shared.cpp:1689,
// tf_weaponbase_gun.cpp:511. So there are exactly 256 possible offsets for a
// single-bullet weapon, and the 256-entry kernel built by SpreadTable() is the
// WHOLE outcome space, not a sample: m_flHits / m_flOpenHits is the exact
// probability that this shot lands, not an estimate.
//
// That makes the acceptance threshold in Vars::Aimbot::Hitscan::SpreadHitChance
// meaningful as a guarantee: >= 100 means every seed in the space lands, i.e.
// spread cannot make the shot miss. The per-pellet caveat is real though: the
// kernel aggregates every bullet of a multi-pellet weapon, so "all pellets hit
// for all seeds" is not a usable bar for a shotgun - the guarantee is a
// single-bullet statement, and multi-pellet hits stay the job of
// NoSpread/SpreadMath's pellet choice.
class CSpreadOptimizer
{
private:
	static constexpr int MaskSize = 64;
	static constexpr int MaskHalf = MaskSize / 2;
	static constexpr int MaxHitboxes = 32;

	struct KernelEntry_t
	{
		float m_flX = 0.f;
		float m_flY = 0.f;
		float m_flWeight = 0.f;
	};

	struct Rect_t
	{
		float m_flLowU = 0.f, m_flLowV = 0.f;
		float m_flHighU = 0.f, m_flHighV = 0.f;
		bool m_bValid = false;
	};

	enum class Cell_t : uint8_t
	{
		Unknown,
		Miss,
		Blocked,
		Hit
	};

	struct Score_t
	{
		float m_flHits = 0.f;
		float m_flOpenHits = 0.f;
		float m_flMeanI = 0.f;
		float m_flMeanJ = 0.f;
		// Fraction of the 256 seeds with at least one pellet landing. For a
		// single-bullet weapon this equals Hits/OpenHits; for a multi-pellet
		// weapon it is the only meaningful guarantee, because requiring every
		// pellet of every seed to land is unreachable and would refuse every
		// shotgun shot.
		float m_flGuarantee = 0.f;
	};

	// One (seed, pellet) pair. The marginal kernel above merges pairs with an
	// identical offset and loses which pellets co-occur for a seed; this keeps
	// the joint so a per-shot statement (">= 1 pellet lands") is possible.
	struct SeedPellet_t
	{
		int m_iSeed = 0;
		float m_flX = 0.f;
		float m_flY = 0.f;
	};

	bool BuildKernel(CTFPlayer* pLocal, CTFWeaponBase* pWeapon);
	bool SetupMask(CBaseEntity* pTarget, const matrix3x4* aBones, float flModelScale, const Vec3& vHullMins, const Vec3& vHullMaxs, const Vec3& vEye);
	bool Project(const Vec3& vPoint, float& flU, float& flV) const;
	Vec3 Point(float flI, float flJ) const;
	Cell_t Ray(const Vec3& vDirection, float flU, float flV);
	Cell_t Cell(int iI, int iJ);
	Score_t Score(float flA, float flB);
	Score_t Refine(float& flA, float& flB, Score_t tBest);

	std::vector<KernelEntry_t> m_vKernel = {};
	// Joint pattern space, built only for multi-pellet weapons with non-fixed
	// spread (i.e. exactly the case m_bPrior covers, so scoring stays on the
	// cached grid and never consumes the trace budget).
	std::vector<SeedPellet_t> m_vSeedPellets = {};
	float m_flKernelWeight = 0.f;
	int m_iKernelBullets = 0, m_iKernelFirst = -1;
	bool m_bKernelFixed = false;
	float m_flSpread = 0.f;
	float m_flRange = 0.f;
	bool m_bPrior = false;

	ITraceFilter* m_pTraceFilter = nullptr;
	const matrix3x4* m_aBones = nullptr;
	const mstudiohitboxset_t* m_pSet = nullptr;
	int m_iHitboxes = 0;
	float m_flModelScale = 1.f;

	Vec3 m_vEye = {};
	Vec3 m_vCentre = {};
	Vec3 m_vForward = {}, m_vRight = {}, m_vUp = {};
	Vec3 m_vHullMins = {}, m_vHullMaxs = {};
	float m_flCell = 0.f;
	float m_flDistance = 0.f;
	Rect_t m_aRects[MaxHitboxes] = {};
	Cell_t m_aCells[MaskSize * MaskSize] = {};
	int m_iTraces = 0;
	int m_iTraceLimit = 0;
	int* m_pRemainingTraces = nullptr;
	float m_flOpenHits = 0.f;
	// Exact probability that the last optimized aim lands, over the whole seed
	// space (m_flHits / m_flOpenHits). 0 when there was nothing to score.
	float m_flCoverage = 0.f;
	// Fraction of seeds with >= 1 pellet landing (see Score_t::m_flGuarantee).
	float m_flGuarantee = 0.f;

public:
	// Coverage of the last accepted aim, in [0, 1]. Exposed so a caller can gate
	// or log the guarantee instead of only asking yes/no.
	float GetCoverage() const { return m_flCoverage; }
	// Per-shot guarantee: fraction of the 256 seeds for which at least one
	// pellet lands (single bullet: the same as GetCoverage()).
	float GetGuarantee() const { return m_flGuarantee; }
	bool Applies(CTFPlayer* pLocal, CTFWeaponBase* pWeapon);
	bool Optimize(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CBaseEntity* pTarget, const matrix3x4* aBones, float flModelScale, const Vec3& vHullMins, const Vec3& vHullMaxs, const Vec3& vEye, Vec3& vAimPos, ITraceFilter& tTraceFilter, int& iRemainingTraces);
};

ADD_FEATURE(CSpreadOptimizer, SpreadOptimizer);
