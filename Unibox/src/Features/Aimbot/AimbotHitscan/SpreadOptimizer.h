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
// spread cannot make the shot miss.
//
// When the seed is knowable exactly (NoSpreadHitscan::Corrects: fixed pattern,
// client seed, or a synced server-seed prediction where the float ULP at the
// server's uptime exceeds 1 ms) the 256-entry space collapses to the single
// pattern the shot will actually fire, and the score becomes a deterministic
// pellet count instead of an average. See m_bDeterministic.
//
// Multi-pellet weapons carry two different statements, because "the shot lands"
// and "the shot connects" are not the same thing:
//   >= 1 pellet lands  -> reachable at any range; this gates the shot.
//   ALL pellets land   -> the full-damage guarantee. Reachable, but only while
//                         the target's angular silhouette is wider than the
//                         spread cone, i.e. up close. Reported by GetPerfect().
// The kernel aggregates every bullet, so the raw pellet fraction
// (Hits/OpenHits) is never 100% at range and must not be used as the gate;
// per-seed joint statements (SeedPellet_t) are what make the gate honest.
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
		// Fraction of the 256 seeds with at least one pellet landing. The safety
	// floor: for a multi-pellet weapon this is the statement that is reachable at
	// ANY range, so it is what the fire gate uses.
		float m_flGuarantee = 0.f;
		// Fraction of the 256 seeds where EVERY pellet of that seed lands. This
		// is the full-damage guarantee and it is reachable: at close range the
		// target's angular silhouette is wider than the spread cone, so all
		// pellets land for every seed. 0 at range, 1 at point blank.
		float m_flPerfect = 0.f;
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

	bool BuildKernel(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, int iSeedOverride = INT_MIN);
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
	// When the seed for this shot is known (client-seeded, fixed spread, or a
	// synced server-seed prediction), the pattern is not a distribution: it is
	// one concrete set of pellets. Then the kernel holds that single pattern and
	// the score is a deterministic pellet count, not an average over 256.
	bool m_bDeterministic = false;
	int m_iDeterministicSeed = -1;
	// Number of consecutive seeds the kernel represents (1 = exact, 256 = nothing
	// known) and the first one. A clock prediction is not trusted as a single seed:
	// the seed advances by one per float ULP, so a clock uncertainty spans a
	// bounded candidate set and we score all of them.
	int m_iSeeds = int(256);
	int m_iSeedBase = -1;
	// The accepted aim, kept so the FINAL command state can be re-checked. The seed
	// is not safe to assume: CritHack rewrites command_number and random_seed at
	// Createmove :219 and :873, both after Aimbot.Run. A shot verified for one
	// spread pattern must never be fired under another.
	Vec3 m_vScoredAim = {}, m_vScoredEye = {};
	int m_iScoredSeed = -1;
	int m_iScoredSeeds = 0;
	CTFWeaponBase* m_pScoredWeapon = nullptr;
	// Coverage from a finished Score_t (handles the deterministic and the
	// distribution cases identically, so Optimize and RevalidateSeed can't drift).
	float CoverageFrom(const Score_t& tScore);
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
	// Fraction of seeds where every pellet lands (see Score_t::m_flPerfect).
	float m_flPerfect = 0.f;

public:
	// Coverage of the last accepted aim, in [0, 1]. Exposed so a caller can gate
	// or log the guarantee instead of only asking yes/no.
	float GetCoverage() const { return m_flCoverage; }
	// Per-shot guarantee: fraction of the 256 seeds for which at least one
	// pellet lands (single bullet: the same as GetCoverage()).
	float GetGuarantee() const { return m_flGuarantee; }
	// Full-damage guarantee: fraction of seeds for which every pellet lands.
	// Reaches 1 at close range; that is the shot worth firing a shotgun for.
	float GetPerfect() const { return m_flPerfect; }
	// True when the last score was computed for one known seed's exact pattern
	// rather than averaged over the whole seed space.
	bool IsDeterministic() const { return m_bDeterministic; }
	// How many seeds this shot's score is really over: 1 when the seed is exact
	// (client seed / fixed pattern), up to 256 when nothing is known. Useful as a
	// live "how well do we know the seed" readout.
	int GetCandidateCount() const { return m_iSeeds; }
	// Last line of defence, called after every other CreateMove module: is the
	// aim we accepted still valid for the seed this command will actually send?
	// Returns false when the shot must not be fired. Fails open when nothing was
	// scored (no spread work was done for this command).
	bool RevalidateSeed(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd);
	bool Applies(CTFPlayer* pLocal, CTFWeaponBase* pWeapon);
	bool Optimize(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CBaseEntity* pTarget, const matrix3x4* aBones, float flModelScale, const Vec3& vHullMins, const Vec3& vHullMaxs, const Vec3& vEye, Vec3& vAimPos, ITraceFilter& tTraceFilter, int& iRemainingTraces);
};

ADD_FEATURE(CSpreadOptimizer, SpreadOptimizer);
