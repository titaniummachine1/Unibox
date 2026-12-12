#include "CritHack.h"
#include "CritRefillSettings.h"

#include "../Ticks/Ticks.h"
#include "../Aimbot/AimbotMelee/AimbotMelee.h"
#include "../Aimbot/AimbotMelee/AutoTrickstab.h"
#include "../Aimbot/AimbotMelee/CombatTelemetry.h"
#include "../PacketManip/PacketBuffer/PacketBuffer.h"
#include "../AntiCheatCompatibility/AntiCheatCompatibility.h"
#include "../ImGui/IndicatorPanel.h"
#ifndef TEXTMODE
#include "../ImGui/Menu/Menu.h"
#endif

#define WEAPON_RANDOM_RANGE				10000
#define TF_DAMAGE_CRIT_MULTIPLIER		3.0f
#define TF_DAMAGE_CRIT_CHANCE			0.02f
#define TF_DAMAGE_CRIT_CHANCE_RAPID		0.02f
#define TF_DAMAGE_CRIT_CHANCE_MELEE		0.15f
#define TF_DAMAGE_CRIT_DURATION_RAPID	2.0f

#define HISTORY_SETTLE 1.25f

#define SEED_ATTEMPTS 4096
#define BUCKET_ATTEMPTS 1000

// Exact server crit-bucket simulation (client bucket netvar is frozen):
// reset to tf_weapon_criticals_bucket_default on weapon create/respawn,
// +base damage per CalcIsAttackCritical (every swing), spend on granted.
static float s_flSimBucket = -1.f;
static void* s_pSimWeapon = nullptr;
static bool s_bSimWasAlive = false;
// Last booked swing awaiting its server outcome (player_hurt reconcile).
static bool s_bTxnPending = false;
static bool s_bTxnGrant = false;
static bool s_bTxnRolledCrit = false;
static bool s_bTxnCharge = false;
static int s_iTxnWeaponID = 0;
static float s_flTxnBefore = 0.f;

int CCritHack::GetCritCommand(CTFWeaponBase* pWeapon, int iCommandNumber, bool bCrit, bool bSafe)
{
	for (int i = iCommandNumber; i < iCommandNumber + SEED_ATTEMPTS; i++)
	{
		if (IsCritCommand(i, pWeapon, bCrit, bSafe))
			return i;
	}
	return 0;
}

bool CCritHack::IsCritCommand(int iCommandNumber, CTFWeaponBase* pWeapon, bool bCrit, bool bSafe)
{
	int iSeed = CommandToSeed(iCommandNumber);
	return IsCritSeed(iSeed, pWeapon, bCrit, bSafe);
}

bool CCritHack::IsCritSeed(int iSeed, CTFWeaponBase* pWeapon, bool bCrit, bool bSafe)
{
	if (iSeed == pWeapon->m_iCurrentSeed())
		return false;

	SDK::RandomSeed(iSeed);
	int iRandom = SDK::RandomInt(0, WEAPON_RANDOM_RANGE - 1);

	if (bSafe)
	{
		int iLower, iUpper;
		if (m_bMelee)
			iLower = 1500, iUpper = 6000;
		else if (pWeapon->IsRapidFire())
			iLower = 102, iUpper = 435;
		else
			iLower = 200, iUpper = 800;
		iLower *= m_flMultCritChance, iUpper *= m_flMultCritChance;

		if (bCrit ? iLower >= 0 : iUpper < WEAPON_RANDOM_RANGE)
			return bCrit ? iRandom < iLower : !(iRandom < iUpper);
	}

	int iRange = m_flCritChance * WEAPON_RANDOM_RANGE;
	return bCrit ? iRandom < iRange : !(iRandom < iRange);
}

int CCritHack::CommandToSeed(int iCommandNumber)
{
	int iSeed = MD5_PseudoRandom(iCommandNumber) & std::numeric_limits<int>::max();
	int iMask = m_bMelee
		? m_iEntIndex << 16 | I::EngineClient->GetLocalPlayer() << 8
		: m_iEntIndex << 8 | I::EngineClient->GetLocalPlayer();
	return iSeed ^ iMask;
}



void CCritHack::UpdateWeaponInfo(CTFPlayer* pLocal, CTFWeaponBase* pWeapon)
{
	m_iEntIndex = pWeapon->entindex();
	m_bMelee = pWeapon->GetSlot() == SLOT_MELEE;
	if (m_bMelee)
		m_flCritChance = TF_DAMAGE_CRIT_CHANCE_MELEE * pLocal->GetCritMult();
	else if (pWeapon->IsRapidFire())
	{
		float flTotalCritChance = std::clamp(TF_DAMAGE_CRIT_CHANCE_RAPID * pLocal->GetCritMult(), 0.01f, 0.99f);
		float flNonCritDuration = (TF_DAMAGE_CRIT_DURATION_RAPID / flTotalCritChance) - TF_DAMAGE_CRIT_DURATION_RAPID;
		m_flCritChance = 1.f / flNonCritDuration;
	}
	else
		m_flCritChance = TF_DAMAGE_CRIT_CHANCE * pLocal->GetCritMult();
	m_flMultCritChance = SDK::AttribHookValue(1.f, "mult_crit_chance", pWeapon);
	m_flCritChance *= m_flMultCritChance;



	static CTFWeaponBase* pStaticWeapon = nullptr;
	const CTFWeaponBase* pOldWeapon = pStaticWeapon;
	pStaticWeapon = pWeapon;

	static float flStaticBucket = 0.f;
	static float flStaticSimBucket = -999.f;
	const float flLastBucket = flStaticBucket;
	const float flBucket = pWeapon->m_flCritTokenBucket();
	flStaticBucket = flBucket;

	static int iStaticCritChecks = 0;
	const int iLastCritChecks = iStaticCritChecks;
	const int iCritChecks = pWeapon->m_nCritChecks();
	iStaticCritChecks = iCritChecks;

	static int iStaticCritSeedRequests = 0;
	const int iLastCritSeedRequests = iStaticCritSeedRequests;
	const int iCritSeedRequests = pWeapon->m_nCritSeedRequests();
	iStaticCritSeedRequests = iCritSeedRequests;

	if (pWeapon == pOldWeapon && flBucket == flLastBucket && iCritChecks == iLastCritChecks && iCritSeedRequests == iLastCritSeedRequests && s_flSimBucket == flStaticSimBucket)
		return;

	// Server resets the bucket ONLY in the weapon constructor
	// (basecombatweapon_shared.cpp:104): respawn re-equips the same
	// entity and keeps the drained bucket. Mirror must key on weapon
	// identity (pointer change, or crit-checks restart at 1 after
	// pointer reuse), never on respawn - the old alive-transition
	// reset inflated the sim by up to 300 and predicted crits the
	// server denied (ent8: non-crit hit with available=7).
	if (s_flSimBucket < 0.f || pWeapon != s_pSimWeapon || iCritChecks < iLastCritChecks)
	{
		static auto pBucketDef = H::ConVars.FindVar("tf_weapon_criticals_bucket_default");
		const bool bWasInit = s_flSimBucket < 0.f;
		// Fresh weapon (constructor sets checks=1): server bucket is the
		// convar default. Pre-existing weapon at DLL load: the true bucket
		// persisted across reloads and drained - init LOW (0). Overstating
		// is the killer (snapshot available>1 + server denial); understating
		// is safe (snapshot<=1, refill deposits + outcome reconciliation
		// heal the sim upward to truth).
		s_flSimBucket = bWasInit && iCritChecks > 1 ? 0.f : (pBucketDef ? pBucketDef->GetFloat() : 300.f);
		s_pSimWeapon = pWeapon;
		g_CombatTelemetry.LogEventNow("CRIT_RESET", std::format(
			"{{\"why\":\"{}\",\"bucket\":{:.1f},\"checks\":{},\"lastChecks\":{}}}",
			bWasInit ? "init" : iCritChecks < iLastCritChecks ? "checks_drop" : "weapon",
			s_flSimBucket, iCritChecks, iLastCritChecks));
	}
	s_bSimWasAlive = pLocal->IsAlive();
	const float flBucketSim = s_flSimBucket;

	static auto tf_weapon_criticals_bucket_cap = H::ConVars.FindVar("tf_weapon_criticals_bucket_cap");
	const float flBucketCap = tf_weapon_criticals_bucket_cap->GetFloat();
	bool bRapidFire = pWeapon->IsRapidFire();
	float flFireRate = pWeapon->GetFireRate();

	float flDamage = pWeapon->GetDamage();
	int nProjectilesPerShot = pWeapon->GetBulletsPerShot(false);
	if (!m_bMelee && nProjectilesPerShot > 0)
		nProjectilesPerShot = SDK::AttribHookValue(nProjectilesPerShot, "mult_bullets_per_shot", pWeapon);
	else
		nProjectilesPerShot = 1;
	flDamage *= nProjectilesPerShot;
	const float flBaseDamage = flDamage;
	if (bRapidFire)
	{
		flDamage *= TF_DAMAGE_CRIT_DURATION_RAPID / flFireRate;
		if (flDamage * TF_DAMAGE_CRIT_MULTIPLIER > flBucketCap)
			flDamage = flBucketCap / TF_DAMAGE_CRIT_MULTIPLIER;
	}

	float flMult = m_bMelee ? 0.5f : Math::RemapVal(float(iCritSeedRequests + 1) / (iCritChecks + 1), 0.1f, 1.f, 1.f, 3.f);
	float flCost = flDamage * TF_DAMAGE_CRIT_MULTIPLIER;

	float flDivisor = TF_DAMAGE_CRIT_MULTIPLIER * flDamage / (m_bMelee ? 2.f : 1.f) - flBaseDamage;
	int iPotentialCrits = flDivisor > 0.f ? (std::max(flBucketCap, flBucket) - flBaseDamage) / flDivisor : 0;
	int iAvailableCrits = 0;
	{
		int iTestShots = iCritChecks, iTestCrits = iCritSeedRequests;
		float flTestBucket = flBucketSim;
		for (int i = 0; i < BUCKET_ATTEMPTS; i++)
		{
			iTestShots++; iTestCrits++;

			float flTestMult = m_bMelee ? 0.5f : Math::RemapVal(float(iTestCrits) / iTestShots, 0.1f, 1.f, 1.f, 3.f);
			if (flTestBucket < flBucketCap)
				flTestBucket = std::min(flTestBucket + flBaseDamage, flBucketCap);
			flTestBucket -= flCost * flTestMult;
			if (flTestBucket < 0.f)
				break;

			iAvailableCrits++;
		}
	}

	int iNextCrit = 0;
	if (iAvailableCrits != iPotentialCrits)
	{
		int iTestShots = iCritChecks, iTestCrits = iCritSeedRequests;
		float flTestBucket = flBucketSim;
		float flTickBase = I::GlobalVars->curtime;
		float flLastRapidFireCritCheckTime = pWeapon->m_flLastRapidFireCritCheckTime();
		for (int i = 0; i < BUCKET_ATTEMPTS; i++)
		{
			int iCrits = 0;
			{
				int iTestShots2 = iTestShots, iTestCrits2 = iTestCrits;
				float flTestBucket2 = flTestBucket;
				for (int j = 0; j < BUCKET_ATTEMPTS; j++)
				{
					iTestShots2++; iTestCrits2++;

					float flTestMult = m_bMelee ? 0.5f : Math::RemapVal(float(iTestCrits2) / iTestShots2, 0.1f, 1.f, 1.f, 3.f);
					if (flTestBucket2 < flBucketCap)
						flTestBucket2 = std::min(flTestBucket2 + flBaseDamage, flBucketCap);
					flTestBucket2 -= flCost * flTestMult;
					if (flTestBucket2 < 0.f)
						break;

					iCrits++;
				}
			}
			if (iAvailableCrits < iCrits)
				break;

			if (!bRapidFire)
				iTestShots++;
			else
			{
				flTickBase += std::ceilf(flFireRate / TICK_INTERVAL) * TICK_INTERVAL;
				if (flTickBase >= flLastRapidFireCritCheckTime + 1.f || !i && flTestBucket == flBucketCap)
				{
					iTestShots++;
					flLastRapidFireCritCheckTime = flTickBase;
				}
			}

			if (flTestBucket < flBucketCap)
				flTestBucket = std::min(flTestBucket + flBaseDamage, flBucketCap);

			iNextCrit++;
		}
	}

	m_flDamage = flBaseDamage;
	m_flCost = flCost * flMult;
	m_iPotentialCrits = iPotentialCrits;
	m_iAvailableCrits = iAvailableCrits;
	m_iNextCrit = iNextCrit;
	flStaticSimBucket = s_flSimBucket;
}

int CritTotals_t::Total() const
{
	return m_iRanged + m_iMelee;
}

float CritTotals_t::Observed() const
{
	const float flNormalized = float(m_iCrit) * (1.f / 3.f);
	return m_iRanged > 0 ? flNormalized / (flNormalized + float(m_iRanged - m_iCrit)) : 0.f;
}

int CritTotals_t::CritForObserved(float flObserved) const
{
	const double dInferred = 3.0 * flObserved * m_iRanged / (1.0 + 2.0 * flObserved);
	int iBest = std::min(int(dInferred), m_iRanged);
	CritTotals_t tTrial = *this;
	tTrial.m_iCrit = iBest;
	const float flError = tTrial.Observed() - flObserved;
	if (iBest < m_iRanged)
	{
		tTrial.m_iCrit++;
		const float flNext = tTrial.Observed() - flObserved;
		if (fabsf(flNext) < fabsf(flError))
			iBest++;
	}
	return iBest;
}

void CCritHistory::Reset(int iPreviousServer, float flNow)
{
	const int iRound = m_iRound + 1;
	*this = {};
	m_iRound = iRound;
	m_iResetServer = iPreviousServer;
	m_flResetTime = flNow;
	m_bWaitServer = iPreviousServer > 0;
}

void CCritHistory::Settle(float flNow)
{
	while (m_iCount > 0)
	{
		const Event_t& tEvent = m_aPending[m_iHead];
		if (flNow - tEvent.m_flTime < HISTORY_SETTLE && m_iCount < 256)
			break;

		m_tBase.m_iRanged += tEvent.m_tDamage.m_iRanged;
		m_tBase.m_iCrit += tEvent.m_tDamage.m_iCrit;
		m_tBase.m_iMelee += tEvent.m_tDamage.m_iMelee;
		m_iHead = (m_iHead + 1) % 256;
		m_iCount--;
	}
}

void CCritHistory::Add(int iDamage, bool bMelee, bool bCrit, float flNow)
{
	if (iDamage <= 0)
		return;

	Settle(flNow);
	const CritTotals_t tDelta = { bMelee ? 0 : iDamage, !bMelee && bCrit ? iDamage : 0, bMelee ? iDamage : 0 };
	const int iLast = (m_iHead + m_iCount + 255) % 256;
	if (m_iCount > 0 && m_aPending[iLast].m_flTime == flNow)
	{
		m_aPending[iLast].m_tDamage.m_iRanged += tDelta.m_iRanged;
		m_aPending[iLast].m_tDamage.m_iCrit += tDelta.m_iCrit;
		m_aPending[iLast].m_tDamage.m_iMelee += tDelta.m_iMelee;
	}
	else
	{
		m_aPending[(m_iHead + m_iCount) % 256] = { tDelta, flNow };
		m_iCount++;
	}
	m_tEvents.m_iRanged += tDelta.m_iRanged;
	m_tEvents.m_iCrit += tDelta.m_iCrit;
	m_tEvents.m_iMelee += tDelta.m_iMelee;

	m_iResidual = std::max(m_iResidual - iDamage, 0);
	Record();
}

void CCritHistory::Reconcile(int iServer, float flNow)
{
	m_iPreviousUpdateStart = m_iUpdateStart;
	m_iUpdateStart = m_iRecorded;
	if (iServer < 0)
		return;

	if (m_bWaitServer)
	{
		if (iServer == m_iResetServer || iServer > m_iResetServer && flNow - m_flResetTime < HISTORY_SETTLE)
			return;
		m_bWaitServer = false;
	}
	else if (iServer < m_iServer)
		Reset(0, flNow);

	m_iServer = iServer;
	Settle(flNow);
	const int iOldTotal = m_tBase.Total();
	m_iResidual = std::min(m_iResidual, std::max(iServer - iOldTotal, 0));
	if (iOldTotal > iServer)
	{
		const CritTotals_t tOld = m_tBase;
		m_tBase.m_iMelee = int(int64_t(tOld.m_iMelee) * iServer / iOldTotal);
		m_tBase.m_iRanged = iServer - m_tBase.m_iMelee;
		m_tBase.m_iCrit = tOld.m_iRanged > 0 ? int(int64_t(tOld.m_iCrit) * m_tBase.m_iRanged / tOld.m_iRanged) : 0;
		m_tEvents.m_iMelee += m_tBase.m_iMelee - tOld.m_iMelee;
		m_tEvents.m_iRanged += m_tBase.m_iRanged - tOld.m_iRanged;
		m_tEvents.m_iCrit += m_tBase.m_iCrit - tOld.m_iCrit;
		m_iCritCorrection = 0;

		for (auto& tSample : m_aSamples)
			tSample = {};
		m_iPreviousUpdateStart = m_iRecorded + 1;
		m_iUpdateStart = m_iRecorded + 1;
	}

	m_iResidual += std::max(iServer - m_tEvents.Total() - m_iResidual, 0);
	Record();
}

void CCritHistory::PushState(const CritTotals_t& tState)
{
	const CritTotals_t& tLast = m_aStates[(m_iRecorded + 255) % 256];
	if (m_iRecorded > 0 && tLast.m_iRanged == tState.m_iRanged && tLast.m_iCrit == tState.m_iCrit)
		return;

	m_aStates[m_iRecorded % 256] = tState;
	m_iRecorded++;
}

void CCritHistory::Record()
{
	if (m_iResidual > 0)
	{
		CritTotals_t tEvents = m_tEvents;
		tEvents.m_iCrit = std::min(std::max(tEvents.m_iCrit + m_iCritCorrection, 0), tEvents.m_iRanged);
		PushState(tEvents);
	}

	PushState(Totals());
}

CritTotals_t CCritHistory::Totals() const
{
	CritTotals_t tOut = m_tEvents;
	tOut.m_iRanged += m_iResidual;
	tOut.m_iCrit = std::min(std::max(tOut.m_iCrit + m_iCritCorrection, 0), tOut.m_iRanged);
	return tOut;
}

void CCritHistory::Sample(float flObserved, float flNow)
{
	Sample_t* pSlot = m_aSamples;
	for (auto& tEntry : m_aSamples)
	{
		if (tEntry.m_flValue < 0.f)
		{
			pSlot = &tEntry;
			break;
		}

		if (tEntry.m_flTime < pSlot->m_flTime)
			pSlot = &tEntry;
	}

	*pSlot = { flObserved, flNow, std::max(m_iPreviousUpdateStart - 1, 0) };
}

bool CCritHistory::Explains(const Sample_t& tSample) const
{
	for (int i = std::max(tSample.m_iFrom, m_iRecorded - 256); i < m_iRecorded; i++)
	{
		const CritTotals_t& tState = m_aStates[i % 256];
		if (tState.m_iRanged > 0 && tState.Observed() == tSample.m_flValue)
			return true;
	}

	return false;
}

int CCritHistory::ExactCorrection(const Sample_t& tSample) const
{
	int iBest = 0;
	for (int i = std::max(tSample.m_iFrom, m_iRecorded - 256); i < m_iRecorded; i++)
	{
		const CritTotals_t& tState = m_aStates[i % 256];
		CritTotals_t tFitted = tState;
		tFitted.m_iCrit = tState.CritForObserved(tSample.m_flValue);
		const int iCorrection = tFitted.m_iCrit - tState.m_iCrit;
		if (tState.m_iRanged > 0 && tFitted.Observed() == tSample.m_flValue
			&& (!iBest || abs(iCorrection) < abs(iBest)))
			iBest = iCorrection;
	}

	return iBest;
}

bool CCritHistory::Resolve(float flNow)
{
	bool bCorrected = false;
	for (auto& tSample : m_aSamples)
	{
		if (tSample.m_flValue < 0.f)
			continue;

		if (Explains(tSample))
		{
			tSample = {};
			continue;
		}

		if (flNow - tSample.m_flTime < HISTORY_SETTLE)
			continue;

		const int iCorrection = ExactCorrection(tSample);
		tSample = {};
		if (!iCorrection)
			continue;

		for (int i = std::max(m_iRecorded - 256, 0); i < m_iRecorded; i++)
		{
			CritTotals_t& tState = m_aStates[i % 256];
			tState.m_iCrit = std::min(std::max(tState.m_iCrit + iCorrection, 0), tState.m_iRanged);
		}

		m_iCritCorrection += iCorrection;
		Record();
		bCorrected = true;
	}

	return bCorrected;
}

void CCritHack::ResetHistory()
{
	auto pResource = H::Entities.GetResource();
	m_tHistory.Reset(pResource ? pResource->m_iDamage(I::EngineClient->GetLocalPlayer()) : 0, I::GlobalVars->realtime);
	m_iObservedWeapon = 0;
	m_flObservedValue = -1.f;
}

void CCritHack::StoreHistory(CTFPlayer* pLocal)
{
	auto pResource = H::Entities.GetResource();
	if (!pLocal || !pResource)
		return;

	const float flNow = I::GlobalVars->realtime;
	m_tHistory.Reconcile(pResource->m_iDamage(I::EngineClient->GetLocalPlayer()), flNow);

	auto pEntity = pLocal->m_hActiveWeapon().Get();
	auto pWeapon = pEntity ? pEntity->As<CTFWeaponBase>() : nullptr;
	const int iWeapon = pWeapon ? pWeapon->entindex() : 0;
	const float flObserved = pWeapon ? pWeapon->m_flObservedCritChance() : -1.f;
	if (iWeapon != m_iObservedWeapon || m_iObservedRound != m_tHistory.m_iRound)
	{
		m_iObservedWeapon = iWeapon;
		m_iObservedRound = m_tHistory.m_iRound;
		m_flObservedValue = flObserved;
	}
	else if (pWeapon && flObserved != m_flObservedValue)
	{
		m_flObservedValue = flObserved;
		if (flObserved >= 0.f && flObserved <= 1.f)
			m_tHistory.Sample(flObserved, flNow);
	}

	m_tHistory.Resolve(flNow);
}

void CCritHack::UpdateInfo(CTFPlayer* pLocal, CTFWeaponBase* pWeapon)
{
	UpdateWeaponInfo(pLocal, pWeapon);

	const CritTotals_t tTotals = m_tHistory.Totals();
	m_iRangedDamage = tTotals.m_iRanged;
	m_iCritDamage = tTotals.m_iCrit;
	m_iMeleeDamage = tTotals.m_iMelee;

	m_bCritBanned = false;
	m_flDamageTilFlip = 0;
	if (!m_bMelee)
	{
		const float flNormalizedDamage = m_iCritDamage / TF_DAMAGE_CRIT_MULTIPLIER;
		float flCritChance = m_flCritChance + 0.1f;
		if (m_iRangedDamage && m_iCritDamage)
		{
			const float flObservedCritChance = flNormalizedDamage / (flNormalizedDamage + m_iRangedDamage - m_iCritDamage);
			m_bCritBanned = flObservedCritChance > flCritChance;
		}

		if (m_bCritBanned)
			m_flDamageTilFlip = flNormalizedDamage / flCritChance + flNormalizedDamage * 2 - m_iRangedDamage;
		else
			m_flDamageTilFlip = TF_DAMAGE_CRIT_MULTIPLIER * (flNormalizedDamage - flCritChance * (flNormalizedDamage + m_iRangedDamage - m_iCritDamage)) / (flCritChance - 1);
	}
}

bool CCritHack::WeaponCanCrit(CTFWeaponBase* pWeapon, bool bWeaponOnly)
{
	if (!pWeapon)
		return false;
	if (I::ClientEntityList->GetClientEntity(pWeapon->entindex()) != pWeapon)
		return false;

	if ((!bWeaponOnly && !pWeapon->AreRandomCritsEnabled()) || SDK::AttribHookValue(1.f, "mult_crit_chance", pWeapon) <= 0.f)
		return false;

	switch (pWeapon->GetWeaponID())
	{
	case TF_WEAPON_PDA:
	case TF_WEAPON_PDA_ENGINEER_BUILD:
	case TF_WEAPON_PDA_ENGINEER_DESTROY:
	case TF_WEAPON_PDA_SPY:
	case TF_WEAPON_PDA_SPY_BUILD:
	case TF_WEAPON_BUILDER:
	case TF_WEAPON_INVIS:
	case TF_WEAPON_JAR_MILK:
	case TF_WEAPON_LUNCHBOX:
	case TF_WEAPON_BUFF_ITEM:
	case TF_WEAPON_FLAME_BALL:
	case TF_WEAPON_ROCKETPACK:
	case TF_WEAPON_JAR_GAS:
	case TF_WEAPON_LASER_POINTER:
	case TF_WEAPON_MEDIGUN:
	case TF_WEAPON_SNIPERRIFLE:
	case TF_WEAPON_SNIPERRIFLE_DECAP:
	case TF_WEAPON_SNIPERRIFLE_CLASSIC:
	case TF_WEAPON_COMPOUND_BOW:
	case TF_WEAPON_JAR:
	case TF_WEAPON_KNIFE:
	case TF_WEAPON_PASSTIME_GUN:
		return false;
	}

	return true;
}

void CCritHack::Reset()
{
	m_iCritDamage = 0;
	m_iRangedDamage = 0;
	m_iMeleeDamage = 0;
	m_tHistory = {};
	m_iObservedWeapon = 0;
	m_flObservedValue = -1.f;
	m_iObservedRound = 0;

	m_bCritBanned = false;
	m_flDamageTilFlip = 0;

	m_mHealthHistory.clear();

}



static constexpr float MeleeRefillReadyWindow(float flSwing, float flFireDelay)
{
	return std::max(2.f * flSwing, flFireDelay);
}
static_assert(MeleeRefillReadyWindow(0.2f, 0.8f) >= 0.8f);
static_assert(MeleeRefillReadyWindow(0.3f, 0.1f) >= 0.6f);

static constexpr float MeleeRefillSafetyRadius(float flRange, float flHullRadius, float flTargetRadius,
	float flLocalSpeed, float flTargetSpeed, float flWindow)
{
	return flRange + flHullRadius + flTargetRadius + (flLocalSpeed + flTargetSpeed) * flWindow;
}
static_assert(MeleeRefillSafetyRadius(48.f, 0.f, 0.f, 300.f, 300.f, 1.f) == 648.f);

// Only refill when the current swing is clear and no known target could be
// reached before the weapon is ready to begin its next swing.
struct MeleeRefillCheck_t
{
	const char* m_szReason = "ready";
	int m_iEntity = -1;
	float m_flDistance = 0.f;
	float m_flReach = 0.f;
	float m_flWindow = 0.f;
};

static bool IsMeleeRefillSafe(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd, MeleeRefillCheck_t& tCheck)
{
	const float flSwing = pWeapon->GetSmackDelay();
	const float flFireDelay = pWeapon->GetFireRate();
	if (!std::isfinite(flSwing) || !std::isfinite(flFireDelay) || flSwing <= 0.f || flFireDelay <= 0.f)
	{
		tCheck.m_szReason = "invalid_weapon_timing";
		return false;
	}

	float flLatency = 0.f;
	if (auto pNetChan = I::EngineClient->GetNetChannelInfo())
		flLatency = std::max(pNetChan->GetLatency(FLOW_OUTGOING), 0.f) + std::max(pNetChan->GetLatency(FLOW_INCOMING), 0.f);
	if (!std::isfinite(flLatency))
	{
		tCheck.m_szReason = "invalid_latency";
		return false;
	}
	tCheck.m_flWindow = MeleeRefillReadyWindow(flSwing, flFireDelay)
		+ std::clamp(flLatency, 0.f, 1.f)
		+ TICKS_TO_TIME(std::max(I::ClientState->chokedcommands, 0));

	float flRange = SDK::AttribHookValue(float(pWeapon->GetSwingRange()), "melee_range_multiplier", pWeapon);
	float flHull = SDK::AttribHookValue(18.f, "melee_bounds_multiplier", pWeapon);
	const float flScale = std::max(pLocal->m_flModelScale(), 1.f);
	flRange *= flScale;
	flHull *= flScale;
	const float flLocalSpeed = std::max(pLocal->CalculateMaxSpeed(), pLocal->m_vecVelocity().Length2D());
	if (!std::isfinite(flRange) || !std::isfinite(flHull) || !std::isfinite(flLocalSpeed)
		|| flRange <= 0.f || flHull < 0.f || flLocalSpeed < 0.f)
	{
		tCheck.m_szReason = "invalid_movement";
		return false;
	}

	const Vec3 vEye = pLocal->GetShootPos();
	constexpr float kSqrt2 = 1.414214f;
	for (const auto eGroup : { EntityEnum::PlayerEnemy, EntityEnum::BuildingEnemy, EntityEnum::WorldNPC })
	{
		for (auto pTarget : H::Entities.GetGroup(eGroup))
		{
			if (!pTarget || pTarget == pLocal || pTarget->IsDormant())
				continue;
			if (pTarget->IsPlayer())
			{
				auto pPlayer = pTarget->As<CTFPlayer>();
				if (!pPlayer->IsAlive() || pPlayer->IsAGhost())
					continue;
			}

			const Vec3 vOffset = pTarget->m_vecOrigin() - vEye;
			const Vec3 vTargetVelocity = pTarget->GetAbsVelocity();
			const Vec3 vMins = pTarget->m_vecMins(), vMaxs = pTarget->m_vecMaxs();
			const float flRadius = kSqrt2 * std::max({ fabsf(vMins.x), fabsf(vMins.y), fabsf(vMaxs.x), fabsf(vMaxs.y) });
			if (!std::isfinite(vTargetVelocity.x) || !std::isfinite(vTargetVelocity.y) || !std::isfinite(flRadius)
				|| !std::isfinite(vOffset.x) || !std::isfinite(vOffset.y))
			{
				tCheck.m_szReason = "invalid_target";
				return false;
			}
			const float flDistance = vOffset.Length2D();
			if (!std::isfinite(flDistance))
			{
				tCheck.m_szReason = "invalid_target";
				return false;
			}
			const float flApproachSpeed = flDistance > 0.f
				? std::max(-(vOffset.x * vTargetVelocity.x + vOffset.y * vTargetVelocity.y) / flDistance, 0.f) : 0.f;
			const float flReach = MeleeRefillSafetyRadius(flRange, kSqrt2 * flHull, flRadius,
				std::max(flLocalSpeed, 0.f), flApproachSpeed, tCheck.m_flWindow);
			if (vOffset.Length2DSqr() <= flReach * flReach)
			{
				tCheck.m_szReason = "target_near";
				tCheck.m_iEntity = pTarget->entindex();
				tCheck.m_flDistance = flDistance;
				tCheck.m_flReach = flReach;
				return false;
			}
		}
	}

	Vec3 vForward;
	Math::AngleVectors(pCmd->viewangles, &vForward);
	const Vec3 vEnd = vEye + vForward * flRange;
	CTraceFilterCollideable tFilter(pLocal);
	tFilter.m_iPlayer = PLAYER_ALL;
	tFilter.m_bMisc = true;
	CGameTrace tTrace = {};
	SDK::TraceHull(vEye, vEnd, {}, {}, MASK_SOLID, &tFilter, &tTrace);
	if (tTrace.fraction < 1.f || tTrace.startsolid || tTrace.allsolid)
	{
		tCheck.m_szReason = "line_blocked";
		return false;
	}
	SDK::TraceHull(vEye, vEnd, { -flHull, -flHull, -flHull }, { flHull, flHull, flHull }, MASK_SOLID, &tFilter, &tTrace);
	if (tTrace.fraction < 1.f || tTrace.startsolid || tTrace.allsolid)
	{
		tCheck.m_szReason = "hull_blocked";
		return false;
	}
	return true;
}

static void LogMeleeRefillStatus(CTFWeaponBase* pWeapon, int iAvailable, int iTarget, int iPotential,
	const MeleeRefillCheck_t& tCheck)
{
	static float flLastStatus = -1.f;
	const float flNow = I::GlobalVars->realtime;
	if (flNow < flLastStatus)
		flLastStatus = -1.f;
	if (flLastStatus >= 0.f && flNow - flLastStatus < 1.f)
		return;
	flLastStatus = flNow;
	g_CombatTelemetry.LogEvent("CRIT_REFILL_STATUS", std::format(
		"{{\"reason\":\"{}\",\"available\":{},\"target\":{},\"potential\":{},\"bucket\":{:.1f},\"entity\":{},\"distance\":{:.1f},\"reach\":{:.1f},\"window\":{:.3f}}}",
		tCheck.m_szReason, iAvailable, iTarget, iPotential, pWeapon->m_flCritTokenBucket(),
		tCheck.m_iEntity, tCheck.m_flDistance, tCheck.m_flReach, tCheck.m_flWindow));
}

int CCritHack::GetCritRequest(CUserCmd* pCmd, CTFPlayer* pLocal, CTFWeaponBase* pWeapon)
{
	bool bCanCrit = m_iAvailableCrits > 0 && !m_bCritBanned;

	bool bForce = bCanCrit && (Vars::CritHack::ForceCrits.Value || m_bForce);
	if (bCanCrit && m_bMelee && Vars::CritHack::AlwaysMeleeCrit.Value
		&& (Vars::Aimbot::General::AutoShoot.Value ? pCmd->buttons & IN_ATTACK && !(G::OriginalCmd.buttons & IN_ATTACK) : Vars::Aimbot::General::AimType.Value)
		&& G::AimTarget.m_iEntIndex)
	{
		auto pEntity = I::ClientEntityList->GetClientEntity(G::AimTarget.m_iEntIndex)->As<CBaseEntity>();
		if (pEntity && pEntity->IsPlayer() && (SDK::FriendlyFire() || pLocal->m_iTeamNum() != pEntity->m_iTeamNum()))
			bForce = true;
	}

	bool bSkip = Vars::CritHack::AvoidRandomCrits.Value;
	bool bDesync = CommandToSeed(pCmd->command_number) == pWeapon->m_iCurrentSeed();

	return bForce ? CritRequestEnum::Crit : bSkip || bDesync ? CritRequestEnum::Skip : CritRequestEnum::Any;
}

// Monotonic renumber window state (cpp-local: avoids CritHack.h blast
// radius). After a forward renumber to a crit command number, following
// cmds keep the offset so the server's command_number dedup does not
// drop them (dropped windup cmds starve server eye travel - ent10/ent14
// measured whiffs).
static int s_iCmdShiftOffset = 0;
static int s_iCmdShiftPressSeq = 0;
static int s_iCmdShiftUntilSeq = 0;

void CCritHack::Run(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	if (!pWeapon || !pLocal->IsAlive() || pLocal->IsAGhost())
		return;

	// Shift-window application (before every early return below, incl.
	// the !bAttacking one - windup cmds carry no attack):
	if (s_iCmdShiftOffset > 0)
	{
		if (pCmd->command_number > s_iCmdShiftUntilSeq)
			s_iCmdShiftOffset = 0;
		else if (pCmd->command_number > s_iCmdShiftPressSeq)
			pCmd->command_number += s_iCmdShiftOffset;
	}

	UpdateInfo(pLocal, pWeapon);
	const bool bCritBoosted = pLocal->IsCritBoosted();
	const bool bCritWindow = pWeapon->m_flCritTime() > I::GlobalVars->curtime;
	const bool bCanCrit = WeaponCanCrit(pWeapon);
	const bool bKnife = pWeapon->GetWeaponID() == TF_WEAPON_KNIFE;
	// Spy knife never banks melee crits: a refill swing only burns cloak time
	// and reveals position for zero payoff, so it stays off unconditionally.
	const bool bRefillEnabled = m_bMelee && !bKnife && Vars::CritHack::MeleeRefillEnabled.Value;
	const int iRequestedTarget = std::clamp(Vars::CritHack::MeleeRefillTarget.Value, 0, 20);
	if (bCritBoosted || bCritWindow || !bCanCrit)
	{
		if (bRefillEnabled)
		{
			MeleeRefillCheck_t tCheck;
			tCheck.m_szReason = bCritBoosted ? "crit_boosted" : bCritWindow ? "crit_window" : "weapon_cannot_crit";
			LogMeleeRefillStatus(pWeapon, m_iAvailableCrits, iRequestedTarget, m_iPotentialCrits, tCheck);
		}
		return;
	}

	bool bMenuOpen = false;
#ifndef TEXTMODE
	bMenuOpen = F::Menu.m_bIsOpen;
#endif
	static auto tf_weapon_criticals_melee = H::ConVars.FindVar("tf_weapon_criticals_melee");
	if (!tf_weapon_criticals_melee)
		tf_weapon_criticals_melee = H::ConVars.FindVar("tf_weapon_criticals_melee");
	static float flLastRefillTime = -1.f, flNextRefillTime = 0.f;
	const float flRealTime = I::GlobalVars->realtime;
	if (flLastRefillTime >= 0.f && flRealTime < flLastRefillTime)
		flLastRefillTime = -1.f, flNextRefillTime = 0.f;
	const int iRefillTarget = std::min(iRequestedTarget, m_iPotentialCrits);
	if (m_bMelee && bKnife && Vars::CritHack::MeleeRefillEnabled.Value)
	{
		MeleeRefillCheck_t tCheck;
		tCheck.m_szReason = "spy_knife";
		LogMeleeRefillStatus(pWeapon, m_iAvailableCrits, iRequestedTarget, m_iPotentialCrits, tCheck);
	}
	if (bRefillEnabled)
	{
		MeleeRefillCheck_t tCheck;
		if (!iRequestedTarget) tCheck.m_szReason = "target_zero";
		else if (iRefillTarget <= 0) tCheck.m_szReason = "no_potential";
		else if (m_iAvailableCrits >= iRefillTarget) tCheck.m_szReason = "target_reached";
		else if (bMenuOpen || I::EngineVGui->IsGameUIVisible() || I::EngineClient->Con_IsVisible() || !SDK::IsGameWindowInFocus())
			tCheck.m_szReason = "menu_or_focus";
		else if (!tf_weapon_criticals_melee || tf_weapon_criticals_melee->GetInt() == 0)
			tCheck.m_szReason = "melee_crits_disabled";
		else if (pLocal->m_iNextMeleeCrit() != 0) tCheck.m_szReason = "charge_crit_reserved";
		else if (flRealTime < flNextRefillTime) tCheck.m_szReason = "refill_cooldown";
		else if (F::AntiCheatCompatibility.Active()) tCheck.m_szReason = "compatibility_mode";
		else if (F::Ticks.m_bWarp || F::Ticks.m_bDoubletap || F::Ticks.m_bRecharge
			|| F::AimbotMelee.IsWarpActive() || F::AimbotMelee.IsChargeBusy() || F::AutoTrickstab.IsCommitting())
			tCheck.m_szReason = "shift_or_charge";
		else if (F::AimbotMelee.m_bFiringSolution || F::PacketBuffer.HasPendingMeleeSwing()
			|| pLocal->InCond(TF_COND_SHIELD_CHARGE) || (pCmd->buttons & (IN_ATTACK | IN_ATTACK2)) || pCmd->weaponselect)
			tCheck.m_szReason = "combat_or_input";
		else if (!pLocal->CanAttack() || !G::CanPrimaryAttack || !pWeapon->CanPrimaryAttack()
			|| pWeapon->m_flSmackTime() >= 0.f)
			tCheck.m_szReason = "weapon_cooldown";
		else if (pWeapon->GetDamage() <= 0.f || SDK::AttribHookValue(0, "hit_self_on_miss", pWeapon) > 0)
			tCheck.m_szReason = "unsafe_weapon";
		else if (IsMeleeRefillSafe(pLocal, pWeapon, pCmd, tCheck))
		{
			// Refill must never spend the crit it is trying to bank.
			const int iNonCrit = GetCritCommand(pWeapon, pCmd->command_number, false);
			if (iNonCrit)
			{
				const int iOrigNum = pCmd->command_number;
				pCmd->buttons |= IN_ATTACK;
				pCmd->command_number = iNonCrit;
				if (iNonCrit > iOrigNum)
					s_iCmdShiftOffset = iNonCrit - iOrigNum, s_iCmdShiftPressSeq = iOrigNum, s_iCmdShiftUntilSeq = iOrigNum + 16;
				pCmd->random_seed = MD5_PseudoRandom(iNonCrit) & std::numeric_limits<int>::max();
				flLastRefillTime = flRealTime;
				flNextRefillTime = flRealTime + std::max(pWeapon->GetFireRate(), pWeapon->GetSmackDelay()) + TICK_INTERVAL;
				if (s_flSimBucket >= 0.f)
				{
					static auto pCapR = H::ConVars.FindVar("tf_weapon_criticals_bucket_cap");
					const float flCapR = pCapR ? pCapR->GetFloat() : 1000.f;
					if (s_flSimBucket < flCapR)
						s_flSimBucket = std::min(s_flSimBucket + m_flDamage, flCapR);
				}
				g_CombatTelemetry.LogEventNow("CRIT_REFILL_SWING", std::format(
					"{{\"cmd\":{},\"available\":{},\"target\":{},\"potential\":{},\"bucket\":{:.1f},\"window\":{:.3f},\"sim\":{:.1f}}}",
					iNonCrit, m_iAvailableCrits, iRefillTarget, m_iPotentialCrits,
					pWeapon->m_flCritTokenBucket(), tCheck.m_flWindow, s_flSimBucket));
				return;
			}
			tCheck.m_szReason = "no_noncrit_seed";
		}
		LogMeleeRefillStatus(pWeapon, m_iAvailableCrits, iRequestedTarget, m_iPotentialCrits, tCheck);
	}

	if (pWeapon->GetWeaponID() == TF_WEAPON_MINIGUN && pCmd->buttons & IN_ATTACK)
		pCmd->buttons &= ~IN_ATTACK2;

	bool bAttacking = G::Attacking || F::Ticks.m_bDoubletap;
	if (m_bMelee)
	{
		bAttacking = G::CanPrimaryAttack && pCmd->buttons & IN_ATTACK;
		if (!bAttacking && pWeapon->GetWeaponID() == TF_WEAPON_FISTS)
			bAttacking = G::CanPrimaryAttack && pCmd->buttons & IN_ATTACK2;
	}
	else if (pWeapon->GetWeaponID() == TF_WEAPON_MINIGUN && !(G::LastUserCmd->buttons & IN_ATTACK))
		bAttacking = false;
	else if (!bAttacking)
	{
		switch (pWeapon->GetWeaponID())
		{
		case TF_WEAPON_ROCKETLAUNCHER:
		case TF_WEAPON_ROCKETLAUNCHER_DIRECTHIT:
			if (pWeapon->IsInReload() && G::CanPrimaryAttack && SDK::AttribHookValue(0, "can_overload", pWeapon))
			{
				int iClip1 = pWeapon->m_iClip1();
				if (pWeapon->m_bRemoveable() && iClip1 > 0)
					bAttacking = true;
				else if (iClip1 >= pWeapon->GetMaxClip1() || iClip1 > 0 && pLocal->GetAmmoCount(pWeapon->m_iPrimaryAmmoType()) == 0)
					bAttacking = true;
			}
		}
	}
	if (!bAttacking || pWeapon->IsRapidFire() && I::GlobalVars->curtime < pWeapon->m_flLastRapidFireCritCheckTime() + 1.f)
		return;

	int iRequest = GetCritRequest(pCmd, pLocal, pWeapon);
	if (iRequest == CritRequestEnum::Any)
		return;

	if (!F::AntiCheatCompatibility.Active())
	{
		if (int iCommand = GetCritCommand(pWeapon, pCmd->command_number, iRequest == CritRequestEnum::Crit))
		{
			const int iOrigNum = pCmd->command_number;
			pCmd->command_number = iCommand;
			pCmd->random_seed = MD5_PseudoRandom(iCommand) & std::numeric_limits<int>::max();
			if (iCommand > iOrigNum)
				s_iCmdShiftOffset = iCommand - iOrigNum, s_iCmdShiftPressSeq = iOrigNum, s_iCmdShiftUntilSeq = iOrigNum + 16;
		}
		// Exact bucket transaction (server order: deposit base damage, roll
		// from FINAL wire number, withdraw iff granted+afforded). Charge crits
		// (cond survives initiation) bypass deposit+bucket entirely. Shared
		// with the RC stamp path so every swing books exactly once.
		if (bAttacking && pWeapon->m_flSmackTime() < 0.f)
			BookSwingTransaction(pCmd->command_number, iRequest, pLocal, pWeapon);
	}
	else if (Vars::Misc::Game::AntiCheatCritHack.Value)
	{
		if (!IsCritCommand(pCmd->command_number, pWeapon, iRequest == CritRequestEnum::Crit, false))
		{
			pCmd->buttons &= ~IN_ATTACK;
			pCmd->viewangles = G::OriginalCmd.viewangles;
			G::PSilentAngles = false;
		}
	}
}

void CCritHack::BookSwingTransaction(int iWireCmdNumber, int iRequest, CTFPlayer* pLocal, CTFWeaponBase* pWeapon)
{
	if (!pLocal || !pWeapon || s_flSimBucket < 0.f)
		return;
	bool bChargeCrit = false;
	if (pLocal->InCond(TF_COND_SHIELD_CHARGE))
	{
		bool bCancels = true;
		auto& vWear = pLocal->m_hMyWearables();
		for (int i = 0; i < vWear.Count(); ++i)
		{
			auto pW = vWear[i].Get();
			if (pW && pW->GetClassID() == ETFClassID::CTFWearableDemoShield)
				bCancels = SDK::AttribHookValue(0, "attack_not_cancel_charge", pW) <= 0;
		}
		bChargeCrit = !bCancels;
	}
	s_bTxnPending = true;
	s_bTxnCharge = bChargeCrit;
	s_bTxnGrant = bChargeCrit;
	s_bTxnRolledCrit = bChargeCrit;
	s_iTxnWeaponID = pWeapon->GetWeaponID();
	s_flTxnBefore = s_flSimBucket;
	if (bChargeCrit)
	{
		g_CombatTelemetry.LogEventNow("CRIT_TXN", std::format(
			"{{\"wire\":{},\"req\":{},\"roll\":-1,\"grant\":1,\"dep\":0.0,\"cost\":0.0,\"before\":{:.1f},\"after\":{:.1f},\"charge\":1}}",
			iWireCmdNumber, iRequest, s_flSimBucket, s_flSimBucket));
		return;
	}
	static auto pBucketCap = H::ConVars.FindVar("tf_weapon_criticals_bucket_cap");
	static auto pBucketBottom = H::ConVars.FindVar("tf_weapon_criticals_bucket_bottom");
	const float flCapS = pBucketCap ? pBucketCap->GetFloat() : 1000.f;
	const float flBefore = s_flSimBucket;
	if (s_flSimBucket < flCapS)
		s_flSimBucket = std::min(s_flSimBucket + m_flDamage, flCapS);
	SDK::RandomSeed(CommandToSeed(iWireCmdNumber));
	const int iRoll = SDK::RandomInt(0, WEAPON_RANDOM_RANGE - 1);
	s_bTxnRolledCrit = IsCritCommand(iWireCmdNumber, pWeapon, true, false);
	const bool bGrant = s_bTxnRolledCrit && m_flCost <= s_flSimBucket;
	if (bGrant)
	{
		s_flSimBucket -= m_flCost;
		s_flSimBucket = std::max(s_flSimBucket, pBucketBottom ? pBucketBottom->GetFloat() : -250.f);
	}
	s_bTxnGrant = bGrant;
	g_CombatTelemetry.LogEventNow("CRIT_TXN", std::format(
		"{{\"wire\":{},\"req\":{},\"roll\":{},\"grant\":{},\"dep\":{:.1f},\"cost\":{:.1f},\"before\":{:.1f},\"after\":{:.1f},\"charge\":0}}",
		iWireCmdNumber, iRequest, iRoll, bGrant ? 1 : 0, m_flDamage, m_flCost, flBefore, s_flSimBucket));
}

int CCritHack::PredictCmdNum(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	auto fGetCmdNum = [&](int iCommandNumber)
	{
		if (!pWeapon || !pLocal->IsAlive() || !I::EngineClient->IsInGame() || F::AntiCheatCompatibility.Active()
			|| pLocal->IsCritBoosted() || pWeapon->m_flCritTime() > I::GlobalVars->curtime || !WeaponCanCrit(pWeapon))
			return iCommandNumber;

		UpdateInfo(pLocal, pWeapon);
		if (pWeapon->IsRapidFire() && I::GlobalVars->curtime < pWeapon->m_flLastRapidFireCritCheckTime() + 1.f)
			return iCommandNumber;

		int iRequest = GetCritRequest(pCmd, pLocal, pWeapon);
		if (iRequest == CritRequestEnum::Any)
			return iCommandNumber;

		if (int iCommand = GetCritCommand(pWeapon, iCommandNumber, iRequest == CritRequestEnum::Crit))
			return iCommand;
		return iCommandNumber;
	};

	static int iCommandNumber = 0; // cache, don't constantly test

	static int iStaticCommand = 0;
	static CTFWeaponBase* pStaticWeapon = nullptr;
	if (pCmd->command_number != iStaticCommand || pWeapon != pStaticWeapon)
	{
		iCommandNumber = fGetCmdNum(pCmd->command_number);
		iStaticCommand = pCmd->command_number;
		pStaticWeapon = pWeapon;
	}

	return iCommandNumber;
}

bool CCritHack::ShouldForceEffects(CTFPlayer* pLocal)
{
	if (!pLocal || !Vars::CritHack::CritEffects.Value || !pLocal->IsAlive() || pLocal->IsAGhost() || pLocal->IsCritBoosted())
		return false;

	auto pWeapon = H::Entities.GetWeapon();
	if (!pWeapon || !WeaponCanCrit(pWeapon))
		return false;

	const float flTickBase = TICKS_TO_TIME(pLocal->m_nTickBase());
	if (pWeapon->m_flCritTime() > flTickBase)
		return true;
	if (m_bCritBanned || m_iAvailableCrits <= 0)
		return false;
	if (Vars::CritHack::ForceCrits.Value || m_bForce)
		return true;

	// Melee autocrit: GetCritRequest forces the crit seed on any aimbot swing
	// at an enemy player (AlwaysMeleeCrit), but the effect gate never checked
	// that path - forced melee crits landed with no crit glow at all. Mirror
	// the forcing condition as a preview: glow while the NEXT swing will be
	// forced (aimbot holds an enemy aim target, or manual aim with AutoShoot
	// off), so red means exactly "this swing crits".
	if (m_bMelee && Vars::CritHack::AlwaysMeleeCrit.Value)
	{
		if (G::AimTarget.m_iEntIndex)
		{
			if (auto pEntity = I::ClientEntityList->GetClientEntity(G::AimTarget.m_iEntIndex)->As<CBaseEntity>())
			{
				if (pEntity->IsPlayer() && (SDK::FriendlyFire() || pLocal->m_iTeamNum() != pEntity->m_iTeamNum()))
					return true;
			}
		}
		else if (!Vars::Aimbot::General::AutoShoot.Value && Vars::Aimbot::General::AimType.Value)
			return true;
	}
	return false;
}

void CCritHack::Event(IGameEvent* pEvent, uint32_t uHash, CTFPlayer* pLocal)
{
	switch (uHash)
	{
	case FNV1A::Hash32Const("player_hurt"):
	{
		if (!pLocal)
			return;

		int iVictim = I::EngineClient->GetPlayerForUserID(pEvent->GetInt("userid"));
		int iAttacker = I::EngineClient->GetPlayerForUserID(pEvent->GetInt("attacker"));
		bool bCrit = pEvent->GetBool("crit");
		int iDamage = pEvent->GetInt("damageamount");
		int iHealth = pEvent->GetInt("health");
		int iWeaponID = pEvent->GetInt("weaponid");

		if (m_mHealthHistory.contains(iVictim))
		{
			auto& tHistory = m_mHealthHistory[iVictim];
			CTFPlayer* pVictim = nullptr;
			auto pVictimEntity = iVictim > 0 && iVictim <= I::EngineClient->GetMaxClients() ? I::ClientEntityList->GetClientEntity(iVictim) : nullptr;
			if (uintptr_t(pVictimEntity) > 0x10000 && pVictimEntity->GetClassID() == ETFClassID::CTFPlayer)
				pVictim = pVictimEntity->As<CTFPlayer>();

			if (!iHealth)
			{
				iDamage = std::clamp(iDamage, 0, tHistory.m_iNewHealth);
				tHistory.m_iSpawnCounter = -1;
			}
			else if (pVictim && (pVictim->m_bFeignDeathReady() || pVictim->InCond(TF_COND_FEIGN_DEATH))) // damage number is spoofed upon sending, correct it
			{
				int iOldHealth = (tHistory.m_mHistory.contains(iHealth) ? tHistory.m_mHistory[iHealth].m_iOldHealth : tHistory.m_iNewHealth) % 32768;
				if (iHealth > iOldHealth)
				{
					for (auto& tOldHealth : tHistory.m_mHistory | std::views::values)
					{
						int iOldHealth2 = tOldHealth.m_iOldHealth % 32768;
						if (iOldHealth2 > iHealth)
							iOldHealth = iHealth > iOldHealth ? iOldHealth2 : std::min(iOldHealth, iOldHealth2);
					}
				}
				iDamage = std::clamp(iOldHealth - iHealth, 0, iDamage);
			}
		}
		if (iHealth)
			StoreHealthHistory(iVictim, iHealth);

		if (iVictim == iAttacker || iAttacker != I::EngineClient->GetLocalPlayer())
			return;

		if (auto pGameRules = I::TFGameRules())
		{
			auto pMatchDesc = pGameRules->GetMatchGroupDescription();
			if (pMatchDesc && pGameRules->m_iRoundState() != GR_STATE_RND_RUNNING)
			{
				switch (pMatchDesc->m_eMatchType)
				{
				case MATCH_TYPE_COMPETITIVE:
				case MATCH_TYPE_CASUAL:
					return;
				}
			}

			const int iInsanePlayerDamage = pGameRules->m_bPlayingMannVsMachine() ? 5000 : 1500;
			if (iDamage > iInsanePlayerDamage)
				return;
		}

		CTFWeaponBase* pWeapon = nullptr;
		for (int i = 0; i < MAX_WEAPONS; i++)
		{
			auto pWeapon2 = pLocal->GetWeaponFromSlot(i);
			if (!pWeapon2 || pWeapon2->GetWeaponID() != iWeaponID)
				continue;

			pWeapon = pWeapon2;
			break;
		}

		// Bucket outcome reconciliation: the server verdict on our last
		// booked swing pins the sim bucket to a consistent range (the
		// true bucket is unobservable client-side; init/reset drift).
		if (pWeapon && pWeapon->GetSlot() == SLOT_MELEE && s_bTxnPending && s_iTxnWeaponID == iWeaponID && !pLocal->IsCritBoosted())
		{
			s_bTxnPending = false;
			const float flSimBefore = s_flSimBucket;
			if (bCrit && !s_bTxnGrant && !s_bTxnCharge)
			{
				// Server granted a crit the sim denied: force its withdraw.
				static auto pBucketBottomR = H::ConVars.FindVar("tf_weapon_criticals_bucket_bottom");
				s_flSimBucket -= m_flCost;
				s_flSimBucket = std::max(s_flSimBucket, pBucketBottomR ? pBucketBottomR->GetFloat() : -250.f);
			}
			else if (!bCrit && s_bTxnGrant && !s_bTxnCharge)
			{
				// Server denied a crit the sim granted: true post-swing
				// bucket is below the withdraw cost.
				s_flSimBucket = std::min(s_flSimBucket, m_flCost - 1.f);
			}
			if (s_flSimBucket != flSimBefore)
			{
				g_CombatTelemetry.LogEventNow("CRIT_RECONCILE", std::format(
					"{{\"crit\":{},\"grantBooked\":{},\"rolled\":{},\"before\":{:.1f},\"after\":{:.1f}}}",
					bCrit ? 1 : 0, s_bTxnGrant ? 1 : 0, s_bTxnRolledCrit ? 1 : 0, flSimBefore, s_flSimBucket));
			}
		}
		m_tHistory.Add(iDamage, pWeapon && pWeapon->GetSlot() == SLOT_MELEE, bCrit && !pLocal->IsCritBoosted(), I::GlobalVars->realtime);
		return;
	}
	case FNV1A::Hash32Const("player_spawn"):
	{
		int iIndex = I::EngineClient->GetPlayerForUserID(pEvent->GetInt("userid"));

		if (m_mHealthHistory.contains(iIndex))
		{
			auto& tHistory = m_mHealthHistory[iIndex];

			tHistory.m_iSpawnCounter = -1;
		}

		return;
	}
	case FNV1A::Hash32Const("stats_resetround"):
	{
		ResetHistory();
		return;
	}
	case FNV1A::Hash32Const("client_beginconnect"):
	case FNV1A::Hash32Const("client_disconnect"):
	case FNV1A::Hash32Const("game_newmap"):
	{
		Reset();
	}
	}
}

void CCritHack::Store()
{
	for (int n = 1; n <= I::EngineClient->GetMaxClients(); n++)
	{
		CTFPlayer* pPlayer = nullptr;
		auto pEntity = I::ClientEntityList->GetClientEntity(n);
		if (uintptr_t(pEntity) > 0x10000 && pEntity->GetClassID() == ETFClassID::CTFPlayer)
			pPlayer = pEntity->As<CTFPlayer>();

		if (pPlayer && pPlayer->IsAlive() && !pPlayer->IsAGhost())
			StoreHealthHistory(n, pPlayer->m_iHealth(), pPlayer);
	}

	StoreHistory(H::Entities.GetLocal());
}

void CCritHack::StoreHealthHistory(int iIndex, int iHealth, CTFPlayer* pPlayer)
{
	bool bContains = m_mHealthHistory.contains(iIndex);
	auto& tHistory = m_mHealthHistory[iIndex];

	if (bContains && pPlayer)
	{	// deal with instant respawn damage desync better
		if (pPlayer->IsDormant())
			tHistory.m_iSpawnCounter = -1;
		else if (tHistory.m_iSpawnCounter == -1)
			tHistory.m_iSpawnCounter = pPlayer->m_iSpawnCounter();
		else if (tHistory.m_iSpawnCounter != pPlayer->m_iSpawnCounter())
			return; // wait for spawn
	}

	if (!bContains)
		tHistory = { iHealth, iHealth };
	else if (iHealth != tHistory.m_iNewHealth)
	{
		tHistory.m_iOldHealth = std::max(tHistory.m_iNewHealth, iHealth);
		tHistory.m_iNewHealth = iHealth;
	}

	tHistory.m_mHistory[iHealth % 32768] = { tHistory.m_iOldHealth, float(SDK::PlatFloatTime()) };
	while (tHistory.m_mHistory.size() > 3)
	{
		int iIndex2; float flMin = std::numeric_limits<float>::max();
		for (auto& [i, tStorage] : tHistory.m_mHistory)
		{
			if (tStorage.m_flTime < flMin)
				flMin = tStorage.m_flTime, iIndex2 = i;
		}
		tHistory.m_mHistory.erase(iIndex2);
	}
}

#ifdef SERVER_CRIT_DATA

static void* s_pCTFGameStats = nullptr;
MAKE_HOOK(CTFGameStats_FindPlayerStats, S::CTFGameStats_FindPlayerStats(), void*,
	void* rcx, CBasePlayer* pPlayer)
{
	DEBUG_RETURN(CTFGameStats_FindPlayerStats, rcx, pPlayer);

	s_pCTFGameStats = rcx;
	return CALL_ORIGINAL(rcx, pPlayer);
}
#endif

void CCritHack::CacheDrawInfo(CTFPlayer* pLocal)
{
	m_bCachedForceEffects = ShouldForceEffects(pLocal);

	if (!(Vars::Menu::Indicators.Value & Vars::Menu::IndicatorsEnum::CritHack) || !I::EngineClient->IsInGame())
	{
		std::lock_guard<std::mutex> lock(m_tDrawMutex);
		m_tDrawCache = {};
		return;
	}

	if (!pLocal)
		return;

	auto pWeapon = H::Entities.GetWeapon();
	if (!pWeapon || !pLocal->IsAlive() || pLocal->IsAGhost())
	{
		std::lock_guard<std::mutex> lock(m_tDrawMutex);
		m_tDrawCache = {};
		return;
	}

	std::string sLeftText = "Calculating";
	std::string sRightText = "";
	Color_t tLeftColor = Vars::Menu::Theme::Active.Value;
	Color_t tRightColor = Vars::Menu::Theme::Active.Value;
	Color_t tBarColor = Color_t(0, 255, 100, 255);
	float flTargetProgress = 0.f;

	if (!WeaponCanCrit(pWeapon, true))
	{
		sLeftText = "Cannot crit";
		sRightText = "DISABLED";
		tLeftColor = Color_t(255, 255, 255, 255);
		tRightColor = Color_t(200, 40, 40, 255);
		tBarColor = Color_t(200, 40, 40, 255);
		flTargetProgress = 1.f;
	}
	else
	{
		const float flTickBase = TICKS_TO_TIME(pLocal->m_nTickBase());
		if (!pWeapon->AreRandomCritsEnabled())
		{
			sLeftText = "Random crits";
			sRightText = "DISABLED";
			tRightColor = Color_t(200, 40, 40, 255);
			tBarColor = Color_t(200, 40, 40, 255);
			flTargetProgress = 1.f;
		}
		else if (F::AntiCheatCompatibility.Active())
		{
			sLeftText = "Anticheat";
			sRightText = "COMPAT";
			tRightColor = Color_t(255, 150, 0, 255);
			tBarColor = Color_t(255, 150, 0, 255);
			flTargetProgress = 1.f;
		}
		else if (pWeapon->m_flCritTime() > flTickBase)
		{
			const float flTime = pWeapon->m_flCritTime() - flTickBase;
			sLeftText = std::format("Crits: {} / {}", std::max(0, m_iAvailableCrits), m_iPotentialCrits);
			sRightText = "STREAMING";
			tRightColor = Color_t(100, 255, 255, 255);
			tBarColor = Color_t(100, 255, 255, 255);
			flTargetProgress = std::clamp(flTime / TF_DAMAGE_CRIT_DURATION_RAPID, 0.f, 1.f);
		}
		else if (pLocal->IsCritBoosted())
		{
			sLeftText = "Crit Boosted";
			sRightText = "READY";
			tRightColor = Color_t(100, 255, 255, 255);
			tBarColor = Color_t(100, 255, 255, 255);
			flTargetProgress = 1.f;
		}
		else if (!m_bCritBanned || m_bMelee)
		{
			sLeftText = std::format("Crits: {} / {}", std::max(0, m_iAvailableCrits), m_iPotentialCrits);
			if (pWeapon->IsRapidFire() && flTickBase < pWeapon->m_flLastRapidFireCritCheckTime() + 1.f)
			{
				const float flTime = pWeapon->m_flLastRapidFireCritCheckTime() + 1.f - flTickBase;
				sRightText = std::format("WAIT {:.2f}s", flTime);
				tRightColor = m_iAvailableCrits > 0 ? Color_t(40, 200, 40, 255) : Color_t(200, 40, 40, 255);
				tBarColor = Color_t(255, 150, 0, 255);
				flTargetProgress = std::clamp(flTime, 0.f, 1.f);
			}
			else if (m_iAvailableCrits >= m_iPotentialCrits)
			{
				sRightText = "READY";
				tRightColor = Color_t(40, 200, 40, 255);
				flTargetProgress = 1.f;
			}
			else if (m_iPotentialCrits > 0)
			{
				const float flBucket = pWeapon->m_flCritTokenBucket();
				static auto bucketCap = H::ConVars.FindVar("tf_weapon_criticals_bucket_cap");
				const int iDamageNeeded = static_cast<int>(std::ceil(m_flCost - flBucket));
				sRightText = std::format("DMG: {}", std::max(0, iDamageNeeded));
				tRightColor = m_iAvailableCrits > 0 ? Color_t(40, 200, 40, 255) : Color_t(200, 40, 40, 255);
				flTargetProgress = bucketCap ? std::clamp(flBucket / bucketCap->GetFloat(), 0.f, 1.f) : 0.f;
			}
		}
		else
		{
			sLeftText = std::format("DMG: {}", static_cast<int>(std::ceil(m_flDamageTilFlip)));
			sRightText = "BANNED";
			tRightColor = Color_t(200, 40, 40, 255);
			tBarColor = Color_t(200, 40, 40, 255);
			flTargetProgress = 0.2f;
		}

		if (m_flDamage <= 0.f && sRightText.empty())
		{
			sLeftText = "Calculating";
			flTargetProgress = 0.f;
		}
	}

	CritDrawCache_t tCache = { sLeftText, sRightText, tLeftColor, tRightColor, tBarColor, flTargetProgress, F::Ticks.m_iWait > 0, true };
	std::lock_guard<std::mutex> lock(m_tDrawMutex);
	m_tDrawCache = tCache;
}

void CCritHack::Draw()
{
	static float flCurrentProgress = 0.f;
	static IndicatorAnim_t tAnim;
	static CritDrawCache_t s_tLastValidCache;

	CritDrawCache_t tCache;
	{
		std::lock_guard<std::mutex> lock(m_tDrawMutex);
		tCache = m_tDrawCache;
	}
	if (tCache.m_bValid)
		s_tLastValidCache = tCache;

	const bool bEnabled = (Vars::Menu::Indicators.Value & Vars::Menu::IndicatorsEnum::CritHack) != 0;
	const bool bVisible = bEnabled && I::EngineClient->IsInGame() && tCache.m_bValid;

	bool bOpening = true;
	const float flAnim = tAnim.Update(bVisible, bOpening);
	if (!tAnim.ShouldDraw(bVisible))
	{
		flCurrentProgress = 0.f;
		return;
	}

	const auto& tDraw = tCache.m_bValid ? tCache : s_tLastValidCache;
	flCurrentProgress = std::lerp(flCurrentProgress, tDraw.m_flTargetProgress, std::clamp(ImGui::GetIO().DeltaTime * 10.f, 0.f, 1.f));

	const ImVec2 vPanelPos =
	{
		static_cast<float>(Vars::Menu::CritsDisplay.Value.x) - H::Draw.IndicatorScale(180.f, Scale_Round) / 2.f,
		static_cast<float>(Vars::Menu::CritsDisplay.Value.y)
	};
	const float flPanelWidth = H::Draw.IndicatorScale(180.f, Scale_Round);
	const float flPanelHeight = H::Draw.IndicatorScale(29.f, Scale_Round);

	ImDrawList* pDrawList = ImGui::GetBackgroundDrawList();
	const int iVtxStart = pDrawList->VtxBuffer.Size;
	const int iCmdStart = pDrawList->CmdBuffer.Size;

	DrawIndicatorPanel(pDrawList, vPanelPos, flPanelWidth, flPanelHeight, tDraw.m_sLeftText.c_str(), tDraw.m_sRightText.c_str(), tDraw.m_tLeftColor, tDraw.m_tRightColor, tDraw.m_tBarColor, flCurrentProgress, tDraw.m_bDrawFooter, "Not Ready");

	TransformIndicatorVertices(pDrawList, iVtxStart, pDrawList->VtxBuffer.Size, iCmdStart, pDrawList->CmdBuffer.Size, flAnim, bOpening, ImGui::GetIO().DisplaySize);
}
