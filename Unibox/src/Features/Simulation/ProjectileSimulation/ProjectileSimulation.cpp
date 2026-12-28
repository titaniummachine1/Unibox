#include "ProjectileSimulation.h"

#include "../../EnginePrediction/EnginePrediction.h"
#include "../../NoSpread/NoSpreadProjectile/NoSpreadProjectile.h"
#include "../../CritHack/CritHack.h"
#include "../../Backtrack/Backtrack.h"
#include "../../Aimbot/AimbotProjectile/ProjProfiler.h"

static const char* GetPasstimeThrowSpeedCvar(CTFPlayer* pPlayer)
	{
		switch (pPlayer ? pPlayer->m_iClass() : TF_CLASS_UNDEFINED)
		{
		case TF_CLASS_SCOUT: return "tf_passtime_throwspeed_scout";
		case TF_CLASS_SOLDIER: return "tf_passtime_throwspeed_soldier";
		case TF_CLASS_PYRO: return "tf_passtime_throwspeed_pyro";
		case TF_CLASS_DEMOMAN: return "tf_passtime_throwspeed_demoman";
		case TF_CLASS_HEAVY: return "tf_passtime_throwspeed_heavy";
		case TF_CLASS_ENGINEER: return "tf_passtime_throwspeed_engineer";
		case TF_CLASS_MEDIC: return "tf_passtime_throwspeed_medic";
		case TF_CLASS_SNIPER: return "tf_passtime_throwspeed_sniper";
		case TF_CLASS_SPY: return "tf_passtime_throwspeed_spy";
		default: return "tf_passtime_throwspeed_scout";
		}
	}

static const char* GetPasstimeThrowArcCvar(CTFPlayer* pPlayer)
	{
		switch (pPlayer ? pPlayer->m_iClass() : TF_CLASS_UNDEFINED)
		{
		case TF_CLASS_SCOUT: return "tf_passtime_throwarc_scout";
		case TF_CLASS_SOLDIER: return "tf_passtime_throwarc_soldier";
		case TF_CLASS_PYRO: return "tf_passtime_throwarc_pyro";
		case TF_CLASS_DEMOMAN: return "tf_passtime_throwarc_demoman";
		case TF_CLASS_HEAVY: return "tf_passtime_throwarc_heavy";
		case TF_CLASS_ENGINEER: return "tf_passtime_throwarc_engineer";
		case TF_CLASS_MEDIC: return "tf_passtime_throwarc_medic";
		case TF_CLASS_SNIPER: return "tf_passtime_throwarc_sniper";
		case TF_CLASS_SPY: return "tf_passtime_throwarc_spy";
		default: return "tf_passtime_throwarc_scout";
		}
	}

const SpecialProjectile_t* CProjectileSimulation::GetSpecial(int iSpecial)
{
	static constexpr const char* sNade = "models/player/infection/w_grenade_emp.mdl";
	static constexpr float flNoLifetime = std::numeric_limits<float>::max();
	static const SpecialProjectile_t aSpecials[] = {
		{ "", 0, "", 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f },
		{ "Sniper spit", FNV1A::Hash32Const("zi/sniper_spit"), sNade, 2000.f, 0.f, 50.f, 0.f, 12.f, flNoLifetime, 130.f - 50.f * 0.70710678f, 130.f - 50.f * 0.70710678f, 0.5f },
		{ "Spy EMP", FNV1A::Hash32Const("zi/spy_emp"), sNade, 1500.f, 0.f, -20.f, 0.f, 0.f, 1.75f, 900.f, 450.f, 0.f },
		{ "Pyro spew", FNV1A::Hash32Const("zi/pyro_spew"), sNade, 1200.f, 0.f, 32.f, 0.f, 12.f, 5.f, 0.f, 0.f, 0.f },
		{ "Heavy rock", FNV1A::Hash32Const("zi/heavy_rock"), sNade, 1100.f, 350.f, 40.f, -10.f, 12.f, 6.f, 150.f, 150.f, 1.9f },
	};
	return iSpecial > ProjSpecialEnum::None && iSpecial <= ProjSpecialEnum::HeavyRock ? &aSpecials[iSpecial] : nullptr;
}

float CProjectileSimulation::GetSpecialHull(const SpecialProjectile_t* pSpecial)
{
	if (pSpecial->m_flHull)
		return pSpecial->m_flHull;

	const int iIndex = I::ModelInfoClient->GetModelIndex(pSpecial->m_sModel);
	const model_t* pModel = iIndex > 0 ? I::ModelInfoClient->GetModel(iIndex) : nullptr;
	if (!pModel)
		return 0.f;

	Vec3 vMins, vMaxs; I::ModelInfoClient->GetModelBounds(pModel, vMins, vMaxs);
	return std::max({ fabsf(vMins.x), fabsf(vMins.y), fabsf(vMins.z), fabsf(vMaxs.x), fabsf(vMaxs.y), fabsf(vMaxs.z) });
}

float CProjectileSimulation::GetSpecialDrag(const SpecialProjectile_t* pSpecial)
{
	if (!pSpecial)
		return 0.f;
	if (!m_pEnv)
	{
		m_pEnv = I::Physics->CreateEnvironment();
		if (m_pEnv)
			m_pEnv->SetAirDensity(AIR_DENSITY);
	}

	const int iSpecial = int(pSpecial - GetSpecial(ProjSpecialEnum::SniperSpit)) + ProjSpecialEnum::SniperSpit;
	if (iSpecial <= ProjSpecialEnum::None || iSpecial > ProjSpecialEnum::HeavyRock)
		return 0.f;
	if (m_pSpecialCollide && m_aSpecialDragFor[iSpecial] == m_pSpecialCollide)
		return m_aSpecialDrag[iSpecial];

	ProjectileInfo* pOldCurrent = m_pCurrent;
	const bool bOldPhysics = m_bPhysics;
	const bool bOldAngDrag = m_bAngDrag;
	const bool bOldVPhysics = m_bVPhysics;
	const PhysicsObject_t tOldObj = m_tObj;
	const SpecialProjectile_t* pOldSpecial = m_pSpecial;
	m_pSpecial = pSpecial;

	float flDrag = 0.f;
	ProjectileInfo tInfo = {};
	tInfo.m_uType = pSpecial->m_uType;
	tInfo.m_flVelocity = pSpecial->m_flSpeed;
	tInfo.m_flGravity = 0.f;
	if (Initialize(tInfo) && m_bPhysics && m_pSpecialCollide)
	{
		const float flSpeed = GetVelocity().Length();
		constexpr float flTimes[] = { 0.5f, 1.f };
		float aFit[2] = {};
		for (int i = 0, iTicks = 0; i < 2; i++)
		{
			const int iTarget = TIME_TO_TICKS(flTimes[i]);
			for (; iTicks < iTarget; iTicks++)
				RunTick(tInfo, false);

			const float flNow = GetVelocity().Length();
			aFit[i] = flNow > 0.f ? (flSpeed / flNow - 1.f) / (flSpeed * TICKS_TO_TIME(iTarget)) : 0.f;
		}
		flDrag = aFit[0];
		m_aSpecialDragFor[iSpecial] = m_pSpecialCollide;
		m_aSpecialDrag[iSpecial] = flDrag;

		if (Vars::Debug::Logging.Value)
			SDK::Output("ProjSim", std::format("{}: drag c={:.3e} (0.5s) {:.3e} (1s), basis {:.5f} {:.5f} {:.5f}", pSpecial->m_sName, aFit[0], aFit[1], m_pObj->m_dragBasis.x, m_pObj->m_dragBasis.y, m_pObj->m_dragBasis.z).c_str(), { 120, 200, 255 }, OUTPUT_CONSOLE | OUTPUT_DEBUG);
	}

	m_pSpecial = pOldSpecial;
	m_pCurrent = pOldCurrent;
	m_bPhysics = bOldPhysics;
	m_bAngDrag = bOldAngDrag;
	m_bVPhysics = bOldVPhysics;
	m_tObj = tOldObj;
	return flDrag;
}

static float ReadSolidValue(const char* sText, const char* sKey, float flDefault)
{
	if (!sText)
		return flDefault;

	const std::string sNeedle = std::format("\"{}\" \"", sKey);
	const char* sFound = strstr(sText, sNeedle.c_str());
	return sFound ? strtof(sFound + sNeedle.size(), nullptr) : flDefault;
}

static IPhysicsObject* CreateSpecialObject(IPhysicsEnvironment* pEnv, const SpecialProjectile_t* pSpecial, const objectparams_t& tDefault, const CPhysCollide*& pCollideOut, IPhysicsObject*& pObject)
{
	const int iIndex = I::ModelInfoClient->GetModelIndex(pSpecial->m_sModel);
	vcollide_t* pVCollide = iIndex > 0 ? I::ModelInfoClient->GetVCollide(iIndex) : nullptr;
	if (!pVCollide || !pVCollide->solidCount || !pVCollide->solids || !pVCollide->solids[0])
		return nullptr;

	if (pObject && pCollideOut != pVCollide->solids[0])
	{
		pEnv->DestroyObject(pObject);
		pObject = nullptr;
	}
	if (!pObject)
	{
		objectparams_t tParams = tDefault;
		tParams.mass = ReadSolidValue(pVCollide->pKeyValues, "mass", tParams.mass);
		tParams.inertia = ReadSolidValue(pVCollide->pKeyValues, "inertia", tParams.inertia);
		tParams.damping = ReadSolidValue(pVCollide->pKeyValues, "damping", tParams.damping);
		tParams.rotdamping = ReadSolidValue(pVCollide->pKeyValues, "rotdamping", tParams.rotdamping);
		tParams.volume = ReadSolidValue(pVCollide->pKeyValues, "volume", tParams.volume);
		tParams.enableCollisions = false;

		pObject = pEnv->CreatePolyObject(pVCollide->solids[0], 0, {}, {}, &tParams);
		pCollideOut = pVCollide->solids[0];
	}
	return pObject;
}

bool CProjectileSimulation::GetInfoMain(CTFPlayer* pPlayer, CTFWeaponBase* pWeapon, Vec3 vAngles, ProjectileInfo& tProjInfo, int iFlags, float flAutoCharge)
{
	if (!pPlayer || !pWeapon || !pPlayer->IsAlive() || pPlayer->IsAGhost() || pPlayer->IsTaunting())
		return false;

	m_tFireSetup = {};

	if (m_pSpecial)
	{
		Vec3 vForward; Math::AngleVectors(vAngles, &vForward);
		Vec3 vEye = iFlags & ProjSimEnum::Interp ? pPlayer->GetEyePosition() : pPlayer->GetShootPos();
		Vec3 vPos = vEye + vForward * m_pSpecial->m_flSpawnDist + Vec3(0.f, 0.f, m_pSpecial->m_flSpawnHeight);
		tProjInfo.Set(pPlayer, pWeapon, m_pSpecial->m_uType, vPos, vAngles, Vec3::Get(GetSpecialHull(m_pSpecial)), m_pSpecial->m_flSpeed, SDK::GetGravity(), m_pSpecial->m_flLifetime, 0, pPlayer->m_vecVelocity() + Vec3(0.f, 0.f, m_pSpecial->m_flLift));
		return true;
	}

	bool bRedirect = iFlags & ProjSimEnum::Redirect;
	bool bInterp = iFlags & ProjSimEnum::Interp;
	bool bMaxSpeed = iFlags & ProjSimEnum::MaxSpeed;
	bool bPredictCmdNum = iFlags & ProjSimEnum::PredictCmdNum;
	bool bNoRandomAngles = iFlags & ProjSimEnum::NoRandomAngles;
	const bool bSampleSpread = !bInterp && G::CurrentUserCmd;
	const bool bCorrectRandomAngles = bSampleSpread && (iFlags & ProjSimEnum::CorrectRandomAngles);
	auto GetCommandNumber = [&]() { return bPredictCmdNum ? F::CritHack.PredictCmdNum(pPlayer, pWeapon, G::CurrentUserCmd) : G::CurrentUserCmd->command_number; };
	int iCmdNum = 0;

	Vec3 vPos, vAngle;

	if (bCorrectRandomAngles)
	{
		int iOriginalAttacking = G::Attacking;
		bool bOriginalSilent = G::PSilentAngles;

		G::DummyCmd.viewangles = vAngles;
		iCmdNum = GetCommandNumber();
		G::DummyCmd.command_number = iCmdNum;
		G::Attacking = 1;
		F::NoSpreadProjectile.Run(pPlayer, pWeapon, &G::DummyCmd);
		vAngles = G::DummyCmd.viewangles;

		G::Attacking = iOriginalAttacking;
		G::PSilentAngles = bOriginalSilent;
	}

	if (Vars::Visuals::Trajectory::Override.Value)
	{
		SDK::GetProjectileFireSetup(pPlayer, vAngles, { Vars::Visuals::Trajectory::OffsetX.Value, Vars::Visuals::Trajectory::OffsetY.Value, Vars::Visuals::Trajectory::OffsetZ.Value }, vPos, vAngle, bRedirect ? Vars::Visuals::Trajectory::ForwardRedirect.Value : 0.f, Vars::Visuals::Trajectory::ForwardCutoff.Value, bInterp, true, &m_tFireSetup);

		auto uType = FNV1A::Hash32Const("custom");
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { Vars::Visuals::Trajectory::Hull.Value, Vars::Visuals::Trajectory::Hull.Value, Vars::Visuals::Trajectory::Hull.Value }, Vars::Visuals::Trajectory::Speed.Value, Vars::Visuals::Trajectory::Gravity.Value, Vars::Visuals::Trajectory::LifeTime.Value);
		return true;
	}

	const int iWeaponID = pWeapon->GetWeaponID();
	const bool bUsesGrenadeRand = iWeaponID == TF_WEAPON_GRENADELAUNCHER || iWeaponID == TF_WEAPON_PIPEBOMBLAUNCHER || iWeaponID == TF_WEAPON_CANNON;

	if (bSampleSpread && (!bNoRandomAngles || bUsesGrenadeRand))
	{
		switch (iWeaponID)
		{
		case TF_WEAPON_ROCKETLAUNCHER:
		case TF_WEAPON_ROCKETLAUNCHER_DIRECTHIT:
		case TF_WEAPON_PARTICLE_CANNON:
		case TF_WEAPON_RAYGUN:
		case TF_WEAPON_DRG_POMSON:
		case TF_WEAPON_GRENADELAUNCHER:
		case TF_WEAPON_PIPEBOMBLAUNCHER:
		case TF_WEAPON_CANNON:
		case TF_WEAPON_FLAREGUN:
		case TF_WEAPON_FLAREGUN_REVENGE:
		case TF_WEAPON_COMPOUND_BOW:
		case TF_WEAPON_CROSSBOW:
		case TF_WEAPON_SHOTGUN_BUILDING_RESCUE:
		case TF_WEAPON_SYRINGEGUN_MEDIC:
		case TF_WEAPON_GRAPPLINGHOOK:
		{
			if (!bCorrectRandomAngles)
				iCmdNum = GetCommandNumber();
			const int iTick = I::GlobalVars->tickcount;
			const int iTickBase = pPlayer->m_nTickBase();
			if (m_tSpreadCache.m_iTick != iTick
				|| m_tSpreadCache.m_iTickBase != iTickBase
				|| m_tSpreadCache.m_iCmdNum != iCmdNum
				|| m_tSpreadCache.m_iWeaponID != iWeaponID
				|| m_tSpreadCache.m_pPlayer != pPlayer
				|| m_tSpreadCache.m_pWeapon != pWeapon)
			{
				const float flOldCurrentTime = I::GlobalVars->curtime;
				I::GlobalVars->curtime = TICKS_TO_TIME(iTickBase);

				SDK::RandomSeed(SDK::SeedFileLineHash(MD5_PseudoRandom(iCmdNum) & 0x7FFFFFFF, "SelectWeightedSequence", 0));
				for (int i = 0; i < 6; ++i)
					SDK::RandomFloat();

				Vec3 vAngAdd = pWeapon->GetSpreadAngles() - pPlayer->EyeAngles();
				if (iWeaponID == TF_WEAPON_SYRINGEGUN_MEDIC)
				{
					vAngAdd.x += SDK::RandomFloat(-1.5f, 1.5f);
					vAngAdd.y += SDK::RandomFloat(-1.5f, 1.5f);
				}

				m_tSpreadCache.m_iTick = iTick;
				m_tSpreadCache.m_iTickBase = iTickBase;
				m_tSpreadCache.m_iCmdNum = iCmdNum;
				m_tSpreadCache.m_iWeaponID = iWeaponID;
				m_tSpreadCache.m_pPlayer = pPlayer;
				m_tSpreadCache.m_pWeapon = pWeapon;
				m_tSpreadCache.m_vAngAdd = vAngAdd;
				if (bUsesGrenadeRand)
				{
					m_tSpreadCache.m_tGrenadeSpread = { SDK::RandomFloat(-10.f, 10.f), SDK::RandomFloat(-10.f, 10.f), SDK::RandomInt(-1200, 1200), true };
				}

				I::GlobalVars->curtime = flOldCurrentTime;
			}
			if (!bNoRandomAngles)
				vAngles += m_tSpreadCache.m_vAngAdd;
		}
		}
	}

	const auto GetLaunchHeight = [pPlayer]() { return pPlayer->m_fFlags() & FL_DUCKING ? 8.f : -3.f; };
	switch (iWeaponID)
	{
	case TF_WEAPON_ROCKETLAUNCHER:
	case TF_WEAPON_ROCKETLAUNCHER_DIRECTHIT:
	{
		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 23.5f, int(SDK::AttribHookValue(0, "centerfire_projectile", pWeapon)) == 1 ? 0.f : 12.f, GetLaunchHeight() }, vPos, vAngle, bRedirect ? 2000.f : 0.f, 0.1f, bInterp, true, &m_tFireSetup);
		
		auto uType = FNV1A::Hash32Const("models/weapons/w_models/w_rocket.mdl");
		float flSpeed = SDK::AttribHookValue(1100.f, "mult_projectile_speed", pWeapon);
		if (const int iSpecialist = SDK::AttribHookValue(0, "rocket_specialist", pPlayer); iSpecialist > 0)
			flSpeed = std::min(flSpeed * Math::RemapVal(float(iSpecialist), 1.f, 4.f, 1.15f, 1.6f), 3000.f);
		if (pPlayer->InCond(TF_COND_RUNE_PRECISION))
			flSpeed = 3000.f;
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 0.f, 0.f, 0.f }, flSpeed, 0.f);
		return true;
	}
	case TF_WEAPON_LASER_POINTER:
	{
		auto pSentryGun = pPlayer->GetObjectOfType(OBJ_SENTRYGUN)->As<CObjectSentrygun>();
		if (pSentryGun && !pSentryGun->IsDormant() && pSentryGun->GetAttachment(pSentryGun->LookupAttachment("rocket_l"), vPos))
		{
			auto uType = FNV1A::Hash32Const("models/buildables/sentry3_rockets.mdl");
			float flSpeed = pPlayer->InCond(TF_COND_RUNE_PRECISION) ? 3000.f : SDK::AttribHookValue(1100.f, "mult_projectile_speed", pWeapon);

			if (auto pEnemy = pSentryGun->m_hAutoAimTarget().Get()) vAngle = Math::CalcAngle(vPos, pEnemy->GetCenter());
			else if (auto pLaserDot = H::Entities.GetLaserDot()) vAngle = Math::CalcAngle(vPos, pLaserDot->GetAbsOrigin());
			else break;

			tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 0.f, 0.f, 0.f }, flSpeed, 0.f);
			return true;
		}
		break;
	}
	case TF_WEAPON_MECHANICAL_ARM:
	{
		auto pOwner = pWeapon->m_hOwner().Get()->As<CTFPlayer>();
		if (pOwner && pOwner->IsPlayer() && pOwner->m_iMetalCount() >= 65)
		{
			auto uType = FNV1A::Hash32Const("models/weapons/w_models/w_drg_ball.mdl");
			SDK::GetProjectileFireSetup(pPlayer, vAngles, { 40.f, 15.f, -10.f }, vPos, vAngle, 0.f, 0.f, bInterp, true, &m_tFireSetup);
			tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, Vec3::Get(1.f), 700.f, 0.f, 1.2f);
			return true;
		}
		break;
	}
	case TF_WEAPON_PARTICLE_CANNON:
	case TF_WEAPON_RAYGUN:
	case TF_WEAPON_DRG_POMSON:
	{
		bool bCowMangler = iWeaponID == TF_WEAPON_PARTICLE_CANNON;

		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 23.5f, -8.f, GetLaunchHeight() }, vPos, vAngle, bRedirect ? 2000.f : 0.f, 0.1f, bInterp, true, &m_tFireSetup);
		if (iWeaponID == TF_WEAPON_DRG_POMSON)
			vPos.z -= 13.f, m_tFireSetup.m_flHeight = -13.f;

		auto uType = FNV1A::Hash32Const("models/weapons/w_models/w_drg_ball.mdl");
		Vec3 vHull = bCowMangler ? Vec3() : Vec3(1.f, 1.f, 1.f);
		float flSpeed = bCowMangler ? 1100.f : 1200.f;
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, vHull, flSpeed, 0.f);
		return true;
	}
	case TF_WEAPON_GRENADELAUNCHER:
	case TF_WEAPON_CANNON:
	{
		bool bCannon = iWeaponID == TF_WEAPON_CANNON;
		float flMortar = bCannon ? SDK::AttribHookValue(0.f, "grenade_launcher_mortar_mode", pWeapon) : 0.f;

		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 16.f, 8.f, -6.f }, vPos, vAngle, 0.f, 0.f, bInterp, true, &m_tFireSetup);
		
		auto uType = bCannon ? FNV1A::Hash32Const("models/weapons/w_models/w_cannonball.mdl") : FNV1A::Hash32Const("models/weapons/w_models/w_grenade_grenadelauncher.mdl");
		float flSpeed = SDK::AttribHookValue(pPlayer->InCond(TF_COND_RUNE_PRECISION) ? 3000.f : SDK::AttribHookValue(1200.f, "mult_projectile_speed", pWeapon), "mult_projectile_range", pWeapon);
		const float flDetonateTime = flMortar ? pWeapon->As<CTFGrenadeLauncher>()->m_flDetonateTime() : 0.f;
		float flLifeTime = flMortar
			? (flDetonateTime > 0.f ? flDetonateTime - I::GlobalVars->curtime : flMortar)
			: SDK::AttribHookValue(2.f, "fuse_mult", pWeapon);
		flLifeTime = ceilf(flLifeTime / GRENADE_CHECK_INTERVAL) * GRENADE_CHECK_INTERVAL + GetDesync();
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, Vec3::Get(bCannon ? 6.f : 5.f), flSpeed, SDK::GetGravity(), flLifeTime);
		tProjInfo.CaptureGrenadeSpin();
		if (!bCannon && tProjInfo.m_bGrenadeNoSpin)
			tProjInfo.m_vHull = Vec3::Get(4.f);
		if (bSampleSpread)
			tProjInfo.m_tGrenadeSpread = m_tSpreadCache.m_tGrenadeSpread;
		return true;
	}
	case TF_WEAPON_PIPEBOMBLAUNCHER:
	{
		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 16.f, 8.f, -6.f }, vPos, vAngle, 0.f, 0.f, bInterp, true, &m_tFireSetup);
		
		const bool bPractice = SDK::AttribHookValue(0, "override_projectile_type", pWeapon) == float(TF_PROJECTILE_PIPEBOMB_PRACTICE);
		const auto uType = bPractice ? FNV1A::Hash32Const("models/weapons/w_models/w_stickybomb2.mdl")
			: FNV1A::Hash32Const("models/weapons/w_models/w_stickybomb.mdl");
		float flCharge = 1.f;
		if (!bMaxSpeed && flAutoCharge > 0.f && SDK::AttribHookValue(1, "mult_dmg", pWeapon))
			flCharge = std::min(flAutoCharge, 1.f);
		else if (!bMaxSpeed)
		{
			const float flBegin = pWeapon->As<CTFPipebombLauncher>()->m_flChargeBeginTime();
			flCharge = flBegin > 0.f ? Math::RemapVal(I::GlobalVars->curtime - flBegin, 0.f,
				SDK::AttribHookValue(4.f, "stickybomb_charge_rate", pWeapon), 0.f, 1.f) : 0.f;
		}
		const float flSpeed = SDK::AttribHookValue(900.f + 1500.f * flCharge, "mult_projectile_range", pWeapon);
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 5.f, 5.f, 5.f }, flSpeed, SDK::GetGravity());
		tProjInfo.CaptureGrenadeSpin();
		if (bSampleSpread)
			tProjInfo.m_tGrenadeSpread = m_tSpreadCache.m_tGrenadeSpread;
		return true;
	}
	case TF_WEAPON_FLAREGUN:
	case TF_WEAPON_FLAREGUN_REVENGE:
	{
		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 23.5f, 12.f, GetLaunchHeight() }, vPos, vAngle, bRedirect ? 2000.f : 0.f, 0.1f, bInterp, true, &m_tFireSetup);
		
		auto uType = FNV1A::Hash32Const("models/weapons/w_models/w_flaregun_shell.mdl");
		float flSpeed = SDK::AttribHookValue(2000.f, "mult_projectile_speed", pWeapon);
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, {}, flSpeed, GetFlareGravity(flSpeed));
		return true;
	}
	case TF_WEAPON_COMPOUND_BOW:
	{
		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 23.5f, -8.f, -3.f }, vPos, vAngle, bRedirect ? 2000.f : 0.f, 0.1f, bInterp, true, &m_tFireSetup);

		auto uType = FNV1A::Hash32Const("models/weapons/w_models/w_arrow.mdl");
		float flRatio = 1.f;
		if (!bMaxSpeed)
		{
			auto pBow = pWeapon->As<CTFPipebombLauncher>();
			const float flBegin = pBow->m_flChargeBeginTime();
			flRatio = flBegin > 0.f ? Math::RemapVal(std::min(I::GlobalVars->curtime - flBegin, 1.f), 0.f, pBow->GetChargeMaxTime(), 0.f, 1.f) : 0.f;
		}
		const float flSpeed = 1800.f + 800.f * flRatio;
		const float flGravity = (0.5f - 0.4f * flRatio) * SDK::GetGravity();
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 1.f, 1.f, 1.f }, flSpeed, flGravity, 10.f);
		return true;
	}
	case TF_WEAPON_CROSSBOW:
	case TF_WEAPON_SHOTGUN_BUILDING_RESCUE:
	{
		bool bCrossbow = iWeaponID == TF_WEAPON_CROSSBOW;

		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 23.5f, -8.f, -3.f }, vPos, vAngle, bRedirect ? 2000.f : 0.f, 0.1f, bInterp, true, &m_tFireSetup);
		
		auto uType = bCrossbow ? FNV1A::Hash32Const("models/weapons/w_models/w_syringe_proj.mdl") : FNV1A::Hash32Const("models/weapons/w_models/w_repair_claw.mdl");
		Vec3 vHull = Vec3(1.f, 1.f, 1.f);
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, vHull, 2400.f, 0.2f * SDK::GetGravity(), 10.f);
		return true;
	}
	case TF_WEAPON_SYRINGEGUN_MEDIC:
	{
		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 16.f, 6.f, -8.f }, vPos, vAngle, bRedirect ? 2000.f : 0.f, 0.1f, bInterp, true, &m_tFireSetup);
		
		auto uType = FNV1A::Hash32Const("models/weapons/w_models/w_syringe_proj.mdl");
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 1.f, 1.f, 1.f }, 1000.f, 0.3f * SDK::GetGravity());
		return true;
	}
	case TF_WEAPON_FLAMETHROWER:
	{
		static auto tf_flamethrower_boxsize = H::ConVars.FindVar("tf_flamethrower_boxsize");
		const float flHull = tf_flamethrower_boxsize->GetFloat();

		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 40.f, 5.f, 0.f }, vPos, vAngle, 0.f, 0.f, bInterp, false, &m_tFireSetup);
		
		auto uType = FNV1A::Hash32Const("particles/flamethrower.pcf");
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { flHull, flHull, flHull }, 1000.f, 0.f, 0.285f);
		return true;
	}
	case TF_WEAPON_FLAME_BALL:
	{
		static auto tf_fireball_speed = H::ConVars.FindVar("tf_fireball_speed");
		static auto tf_fireball_distance = H::ConVars.FindVar("tf_fireball_distance");
		static auto tf_fireball_max_lifetime = H::ConVars.FindVar("tf_fireball_max_lifetime");

		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 3.f, 7.f, -9.f }, vPos, vAngle, bRedirect ? tf_fireball_distance->GetFloat() : 0.f, 1.f, bInterp, true, &m_tFireSetup);

		auto uType = FNV1A::Hash32Const("models/weapons/c_models/c_flameball/c_flameball.mdl");
		float flSpeed = tf_fireball_speed->GetFloat();
		float flLifeTime = std::min(tf_fireball_distance->GetFloat() / flSpeed, tf_fireball_max_lifetime->GetFloat());
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 1.f, 1.f, 1.f }, flSpeed, 0.f, flLifeTime);
		return true;
	}
	case TF_WEAPON_CLEAVER:
	{
		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 16.f, 8.f, -6.f }, vPos, vAngle, 0.f, 0.f, bInterp, true, &m_tFireSetup);
		
		const auto uType = SDK::AttribHookValue(0, "is_festivized", pWeapon) ? FNV1A::Hash32Const(PhysicsFlight::Model::DecoratedCleaver)
			: FNV1A::Hash32Const("models/workshop_partner/weapons/c_models/c_sd_cleaver/c_sd_cleaver.mdl");
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 1.f, 1.f, 10.f }, 3000.f, SDK::GetGravity(), 2.2f);
		return true;
	}
	case TF_WEAPON_BAT_WOOD:
	case TF_WEAPON_BAT_GIFTWRAP:
	{
		static auto tf_scout_stunball_base_speed = H::ConVars.FindVar("tf_scout_stunball_base_speed");
		const bool bWrapAssassin = iWeaponID == TF_WEAPON_BAT_GIFTWRAP;
		
		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 0.f, 0.f, 0.f }, vPos, vAngle, 0.f, 0.f, bInterp, true, &m_tFireSetup);
		
		auto uType = bWrapAssassin ? FNV1A::Hash32Const("models/weapons/c_models/c_xms_festive_ornament.mdl") : FNV1A::Hash32Const("models/weapons/w_models/w_baseball.mdl");
		const float flScale = pPlayer->m_flModelScale();
		const Vec3 vOrigin = bInterp ? pPlayer->GetAbsOrigin() : pPlayer->m_vecOrigin();
		Vec3 vForward; Math::AngleVectors(vAngle, &vForward);
		vPos = vOrigin + (Vec3(0, 0, 50) + vForward * 32.f) * flScale;
		m_tFireSetup = { vOrigin + Vec3(0.f, 0.f, 50.f * flScale), { 32.f * flScale, 0.f, 0.f }, 0.f, 0.f, 0.f, true };
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 3.f, 3.f, 3.f }, tf_scout_stunball_base_speed->GetFloat(), SDK::GetGravity(), bWrapAssassin ? 2.3f : 100.f);
		tProjInfo.m_vBodyAng = Vec3(0.f, vAngles.y, 0.f);
		return true;
	}
	case TF_WEAPON_JAR:
	case TF_WEAPON_JAR_MILK:
	{
		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 16.f, 8.f, -6.f }, vPos, vAngle, 0.f, 0.f, bInterp, true, &m_tFireSetup);
		
		const int iOverride = SDK::AttribHookValue(0, "override_projectile_type", pWeapon);
		const bool bDecorated = SDK::AttribHookValue(0, "is_festivized", pWeapon);
		const bool bBread = iOverride == TF_PROJECTILE_BREADMONSTER_JARATE || iOverride == TF_PROJECTILE_BREADMONSTER_MADMILK;
		uint32_t uType = bDecorated ? FNV1A::Hash32Const(PhysicsFlight::Model::DecoratedJar) : FNV1A::Hash32Const("models/weapons/c_models/urinejar.mdl");
		if (iWeaponID == TF_WEAPON_JAR_MILK)
		{
			if (bBread)
				uType = bDecorated ? FNV1A::Hash32Const(PhysicsFlight::Model::DecoratedBreadMilk) : FNV1A::Hash32Const("models/weapons/c_models/c_breadmonster/c_breadmonster_milk.mdl");
			else
				uType = bDecorated ? FNV1A::Hash32Const(PhysicsFlight::Model::DecoratedMilk) : FNV1A::Hash32Const("models/workshop/weapons/c_models/c_madmilk/c_madmilk.mdl");
		}
		else if (iOverride == TF_PROJECTILE_FESTIVE_JAR)
			uType = FNV1A::Hash32Const(PhysicsFlight::Model::FestiveJar);
		else if (bBread)
			uType = bDecorated ? FNV1A::Hash32Const(PhysicsFlight::Model::DecoratedBread) : FNV1A::Hash32Const("models/weapons/c_models/c_breadmonster/c_breadmonster.mdl");
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 3.f, 3.f, 3.f }, 1000.f, SDK::GetGravity(), 2.2f);
		return true;
	}
	case TF_WEAPON_JAR_GAS:
	{
		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 16.f, 8.f, -6.f }, vPos, vAngle, 0.f, 0.f, bInterp, true, &m_tFireSetup);
		
		const auto uType = SDK::AttribHookValue(0, "is_festivized", pWeapon) ? FNV1A::Hash32Const(PhysicsFlight::Model::DecoratedGas)
			: FNV1A::Hash32Const("models/weapons/c_models/c_gascan/c_gascan.mdl");
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 3.f, 3.f, 3.f }, 2000.f, SDK::GetGravity(), 2.2f);
		return true;
	}
	case TF_WEAPON_GRAPPLINGHOOK:
	{
		static auto tf_grapplinghook_projectile_speed = H::ConVars.FindVar("tf_grapplinghook_projectile_speed");
		static auto tf_grapplinghook_max_distance = H::ConVars.FindVar("tf_grapplinghook_max_distance");

		SDK::GetProjectileFireSetup(pPlayer, vAngles, { 23.5f, -8.f, -3.f }, vPos, vAngle, bRedirect ? 2000.f : 0.f, 0.1f, bInterp, true, &m_tFireSetup);
		
		auto uType = FNV1A::Hash32Const("models/weapons/c_models/c_grapple_proj/c_grapple_proj.mdl");
		float flSpeed = tf_grapplinghook_projectile_speed->GetFloat();
		if (pPlayer->InCond(TF_COND_RUNE_AGILITY))
		{
			switch (pPlayer->m_iClass())
			{
			case TF_CLASS_SOLDIER:
			case TF_CLASS_HEAVY: flSpeed = 2600.f; break;
			default: flSpeed = 3000.f;
			}
		}
		float flLifeTime = tf_grapplinghook_max_distance->GetFloat() / flSpeed;
		tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 1.2f, 1.2f, 1.2f }, flSpeed, 0.f, flLifeTime);
		return true;
	}
	case TF_WEAPON_LUNCHBOX:
	{
		switch (pWeapon->m_iItemDefinitionIndex())
		{
		case Heavy_s_RoboSandvich:
		case Heavy_s_Sandvich:
		case Heavy_s_FestiveSandvich:
		case Heavy_s_Fishcake:
		case Heavy_s_TheDalokohsBar:
		case Heavy_s_SecondBanana:
		{
			SDK::GetProjectileFireSetup(pPlayer, vAngles, { 0.f, 0.f, -8.f }, vPos, vAngle, 0.f, 0.f, bInterp, true, &m_tFireSetup);

			auto uType = FNV1A::Hash32Const("models/weapons/c_models/c_sandwich/c_sandwich.mdl");
			tProjInfo.Set(pPlayer, pWeapon, uType, vPos, vAngle, { 17.f, 17.f, 7.f }, 500.f, SDK::GetGravity());
			return true;
		}
		}
		break;
	}
	case TF_WEAPON_PASSTIME_GUN:
	{
		static auto tf_passtime_throwspeed_velocity_scale = H::ConVars.FindVar("tf_passtime_throwspeed_velocity_scale");
		const auto pszSpeed = GetPasstimeThrowSpeedCvar(pPlayer);
		const auto pszArc = GetPasstimeThrowArcCvar(pPlayer);
		auto pThrowSpeed = H::ConVars.FindVar(pszSpeed);
		auto pThrowArc = H::ConVars.FindVar(pszArc);
		if (!pThrowSpeed || !pThrowArc)
			return false;

		Vec3 vForward = {};
		Math::AngleVectors(vAngles, &vForward);
		const float flArc = pThrowArc->GetFloat();
		Vec3 vLaunch = (vForward * (1.f - flArc) + Vec3(0.f, 0.f, flArc)).Normalized();

		vPos = bInterp ? pPlayer->GetEyePosition() : pPlayer->GetShootPos();
		vAngle = Math::VectorAngles(vLaunch);
		float flScale = tf_passtime_throwspeed_velocity_scale ? tf_passtime_throwspeed_velocity_scale->GetFloat() : 0.f;

		static auto tf_passtime_ball_sphere_radius = H::ConVars.FindVar("tf_passtime_ball_sphere_radius");
		static auto tf_passtime_ball_reset_time = H::ConVars.FindVar("tf_passtime_ball_reset_time");
		tProjInfo.Set(pPlayer, pWeapon, FNV1A::Hash32Const("models/passtime/ball/passtime_ball.mdl"), vPos, vAngle, Vec3::Get(tf_passtime_ball_sphere_radius->GetFloat()), pThrowSpeed->GetFloat(), SDK::GetGravity(), tf_passtime_ball_reset_time->GetFloat(), 0, vForward * (vForward.Dot(pPlayer->m_vecVelocity()) * flScale));
		return true;
	}
	}

	return false;
}

bool CProjectileSimulation::GetFireSetup(CTFPlayer* pPlayer, CTFWeaponBase* pWeapon, int iFlags, FireSetup_t& tSetup)
{
	tSetup = {};
	if (!pWeapon || m_pSpecial
		|| !(iFlags & ProjSimEnum::NoRandomAngles) || iFlags & ProjSimEnum::CorrectRandomAngles)
		return false;

	switch (pWeapon->GetWeaponID())
	{
	case TF_WEAPON_LASER_POINTER:
	case TF_WEAPON_PASSTIME_GUN:
		return false;
	}

	ProjectileInfo tProjInfo = {};
	if (!GetInfo(pPlayer, pWeapon, {}, tProjInfo, iFlags & ~ProjSimEnum::InitCheck))
		return false;

	tSetup = m_tFireSetup;
	return tSetup.m_bValid;
}

bool CProjectileSimulation::GetInfo(CTFPlayer* pPlayer, CTFWeaponBase* pWeapon, const Vec3& vAngles, ProjectileInfo& tProjInfo, int iFlags, float flAutoCharge)
{
	PROJ_ZONE(ProjGetInfo);

	bool bInitCheck = iFlags & ProjSimEnum::InitCheck;
	bool bInterp = iFlags & ProjSimEnum::Interp;
	bool bReturn = false;

	CTFPlayer* pTimePlayer = bInterp ? H::Entities.GetLocal()
		: (pPlayer && pPlayer->entindex() == I::EngineClient->GetLocalPlayer() ? pPlayer : nullptr);
	if (pTimePlayer)
	{
		const float flOldCurrentTime = I::GlobalVars->curtime;
		I::GlobalVars->curtime = TICKS_TO_TIME(pTimePlayer->m_nTickBase());
		bReturn = GetInfoMain(pPlayer, pWeapon, vAngles, tProjInfo, iFlags, flAutoCharge);
		I::GlobalVars->curtime = flOldCurrentTime;
	}
	else
		bReturn = GetInfoMain(pPlayer, pWeapon, vAngles, tProjInfo, iFlags, flAutoCharge);
	tProjInfo.m_iFlags = iFlags;

	if (!bReturn || !bInitCheck)
		return bReturn;

	if (tProjInfo.m_uType == FNV1A::Hash32Const("models/buildables/sentry3_rockets.mdl"))
		return true;

	CGameTrace trace = {};
	CTraceFilterWorldAndPropsOnly filter(pPlayer);

	Vec3 vStart = bInterp ? pPlayer->GetEyePosition() : pPlayer->GetShootPos();
	Vec3 vEnd = tProjInfo.m_vPos;

	SDK::TraceHull(vStart, vEnd, -tProjInfo.m_vHull, tProjInfo.m_vHull, MASK_SOLID, &filter, &trace);
	tProjInfo.m_vPos = trace.endpos;
	return !trace.allsolid;
}

void CProjectileSimulation::GetInfo(CBaseEntity* pProjectile, ProjectileInfo& tProjInfo)
{
	auto paEntities = GetEntities(pProjectile);
	Vec3 vVelocity = GetVelocity(pProjectile);

	const auto uType = FNV1A::Hash32(I::ModelInfoClient->GetModelName(pProjectile->GetModel()));
	tProjInfo.Set(paEntities.second, paEntities.first, uType, pProjectile->m_vecOrigin(), Math::VectorAngles(vVelocity),
		pProjectile->m_vecMaxs(), vVelocity.Length(), GetGravity(pProjectile, paEntities.first));
	switch (pProjectile->GetClassID())
	{
	case ETFClassID::CTFGrenadePipebombProjectile:
		tProjInfo.CaptureGrenadeSpin();
		[[fallthrough]];
	case ETFClassID::CTFStunBall:
	case ETFClassID::CTFBall_Ornament:
	case ETFClassID::CTFProjectile_Jar:
	case ETFClassID::CTFProjectile_Cleaver:
	case ETFClassID::CTFProjectile_JarGas:
	case ETFClassID::CTFProjectile_JarMilk:
		tProjInfo.m_vBodyAng = pProjectile->m_angRotation();
	}
}

static PhysicsFlight::Launch_t GetProjectileLaunch(const ProjectileInfo& tProjInfo, bool bWorld, bool bIsSpecial, bool bPreview, bool bSimulate = true)
{
	using PhysicsFlight::Kind;

	PhysicsFlight::Launch_t tLaunch;
	const auto uType = tProjInfo.m_bCustom ? FNV1A::Hash32Const("custom") : tProjInfo.m_uType;
	Vec3 vAngle = tProjInfo.m_vAng;
	if (!bWorld && uType == FNV1A::Hash32Const("models/weapons/c_models/c_sandwich/c_sandwich.mdl"))
		vAngle.x -= 10.f;
	Vec3 vForward, vRight, vUp;
	if (bWorld)
		Math::AngleVectors(vAngle, &vForward);
	else
		Math::AngleVectors(vAngle, &vForward, &vRight, &vUp);
	Vec3& vVelocity = tLaunch.m_vVelocity;
	vVelocity = vForward * tProjInfo.m_flVelocity;

	const auto tShape = PhysicsFlight::GetShape(uType);
	const Kind eKind = tShape.m_eKind;
	switch (uType)
	{
	case FNV1A::Hash32Const("custom"):
		if (!bWorld)
		{
			vVelocity += vUp * Vars::Visuals::Trajectory::UpVelocity.Value;
			tLaunch.m_vAngularVelocity = { Vars::Visuals::Trajectory::AngularVelocityX.Value, Vars::Visuals::Trajectory::AngularVelocityY.Value, Vars::Visuals::Trajectory::AngularVelocityZ.Value };
		}
		if (Vars::Visuals::Trajectory::MaxVelocity.Value)
			tLaunch.m_flMaxVelocity = Vars::Visuals::Trajectory::MaxVelocity.Value;
		if (Vars::Visuals::Trajectory::MaxAngularVelocity.Value)
			tLaunch.m_flMaxAngularVelocity = Vars::Visuals::Trajectory::MaxAngularVelocity.Value;
		tLaunch.m_flDrag = Vars::Visuals::Trajectory::Drag.Value;
		tLaunch.m_vDragBasis = { Vars::Visuals::Trajectory::DragX.Value, Vars::Visuals::Trajectory::DragY.Value, Vars::Visuals::Trajectory::DragZ.Value };
		tLaunch.m_vAngDragBasis = { Vars::Visuals::Trajectory::AngularDragX.Value, Vars::Visuals::Trajectory::AngularDragY.Value, Vars::Visuals::Trajectory::AngularDragZ.Value };
		break;
	case FNV1A::Hash32Const("particles/flamethrower.pcf"):
		if (bSimulate && !bWorld && tProjInfo.m_pOwner)
			vVelocity = vForward * (tProjInfo.m_flVelocity + vForward.Dot(tProjInfo.m_pOwner->m_vecVelocity()));
		break;
	}

	if (eKind != Kind::Straight)
	{
		tLaunch.SetShape(tShape);
		tLaunch.m_flDrag = 1.f;
	}
	if (bIsSpecial || eKind != Kind::Straight)
	{
		tLaunch.m_flMaxVelocity = k_flMaxVelocity;
		tLaunch.m_flMaxAngularVelocity = k_flMaxAngularVelocity;
	}

	switch (eKind)
	{
	case Kind::Grenade:
	{
		const auto& tSpread = tProjInfo.m_tGrenadeSpread;
		const bool bRandom = !bWorld && !(tProjInfo.m_iFlags & ProjSimEnum::Interp) && tSpread.m_bValid;
		if (!bWorld)
			vVelocity += vUp * 200.f;
		if (bRandom)
		{
			const Vec3 vRandom = vVelocity + vRight * tSpread.m_flRightRand + vUp * tSpread.m_flUpRand;
			vVelocity = tProjInfo.m_iFlags & ProjSimEnum::NoRandomAngles ? vVelocity.Normalized() * vRandom.Length() : vRandom;
		}
		if (bPreview)
			break;
		const bool bNoSpin = tProjInfo.m_bGrenadeSpinKnown ? tProjInfo.m_bGrenadeNoSpin
			: tProjInfo.m_pWeapon && SDK::AttribHookValue(0, "grenade_no_spin", tProjInfo.m_pWeapon);
		if (!bNoSpin)
		{
			const float flFallback = tLaunch.m_flSpinCoupling ? PhysicsFlight::DefaultPipeYawSpin : PhysicsFlight::DefaultStickyYawSpin;
			tLaunch.m_vAngularVelocity = bWorld ? Vec3(600.f, -1200.f, 0.f)
				: Vec3(1200.f, bRandom ? float(tSpread.m_iAngYawRand) * 2.f : flFallback, 0.f);
		}
		break;
	}
	case Kind::Cleaver:
	case Kind::Ball:
		if (!bWorld)
			vVelocity = (vForward * 10.f + vUp).Normalized() * tProjInfo.m_flVelocity;
		tLaunch.m_vAngularVelocity.y = eKind == Kind::Ball ? PhysicsFlight::DefaultBallSpin : (bWorld ? 500.f : 1000.f);
		break;
	case Kind::Jar:
		if (!bWorld)
			vVelocity += vUp * 200.f;
		tLaunch.m_vAngularVelocity.x = bWorld ? 300.f : 600.f;
		break;
	case Kind::Straight:
		break;
	}
	if (!bWorld)
		vVelocity += tProjInfo.m_vVelocityAdd;
	const float flMaxVelocity = tLaunch.m_flMaxVelocity;
	if ((bIsSpecial || (tLaunch.m_flDrag && tLaunch.m_vDragBasis)) && flMaxVelocity > 0.f && vVelocity.LengthSqr() > flMaxVelocity * flMaxVelocity)
		vVelocity = vVelocity.Normalized() * flMaxVelocity;
	return tLaunch;
}

static void InitFlight(PhysicsObject_t& tObj, const ProjectileInfo& tProjInfo, const PhysicsFlight::Launch_t& tLaunch)
{
	Vec3 vForward, vRight, vUp; Math::AngleVectors(tProjInfo.m_vBodyAng.value_or(tProjInfo.m_vAng), &vForward, &vRight, &vUp);
	PhysicsFlight::Init(tObj, tLaunch, tProjInfo.m_vPos, vForward, vRight, vUp, tProjInfo.m_flGravity);
}

bool CProjectileSimulation::Initialize(ProjectileInfo& tProjInfo, bool bSimulate, bool bWorld)
{
	PROJ_ZONE(ProjInit);
	const bool bIsSpecial = m_pSpecial && tProjInfo.m_uType == m_pSpecial->m_uType;
	auto tLaunch = GetProjectileLaunch(tProjInfo, bWorld, bIsSpecial, false, bSimulate);
	auto& [vVelocity, vAngularVelocity, flDrag, vDragBasis, vAngDragBasis, vMassOffset, flSpinCoupling, flAngularDamping, flMaxVelocity, flMaxAngularVelocity] = tLaunch;

	if (bSimulate && !bIsSpecial)
	{
		m_pCurrent = &tProjInfo;
		m_bPhysics = flDrag && vDragBasis;
		m_bAngDrag = flDrag && vAngDragBasis;
		m_bVPhysics = false;
		if (m_bPhysics)
			InitFlight(m_tObj, tProjInfo, tLaunch);
		else
		{
			vVelocity.z += tProjInfo.m_flGravity * TICK_INTERVAL / 2;
			m_tObj.m_vOrigin = tProjInfo.m_vPos;
			m_tObj.m_vVelocity = vVelocity;
		}
		if (tProjInfo.m_uType == FNV1A::Hash32Const("custom"))
			tProjInfo.m_uType = FNV1A::Hash32(Vars::Visuals::Trajectory::Type.Value.c_str());
		return true;
	}

	if (!m_pEnv)
	{
		m_pEnv = I::Physics->CreateEnvironment();
		if (m_pEnv)
			m_pEnv->SetAirDensity(AIR_DENSITY);
	}
	if (!m_pEnv)
		return false;

	if (!m_pObjBox)
	{
		CPhysCollide* pCollide = I::PhysicsCollision->BBoxToCollide({ -2.f, -2.f, -2.f }, { 2.f, 2.f, 2.f });
		objectparams_t tParams = m_tPhysDefaultObjectParams;
		tParams.damping = 0.f;
		tParams.rotdamping = 0.f;
		tParams.inertia = 0.f;
		tParams.rotInertiaLimit = 0.f;
		tParams.enableCollisions = false;

		m_pObjBox = m_pEnv->CreatePolyObject(pCollide, 0, tProjInfo.m_vPos, tProjInfo.m_vAng, &tParams);
	}

	bool bSpecialObject = false;
	m_pObj = m_pObjBox;
	if (bIsSpecial)
	{
		if (CreateSpecialObject(m_pEnv, m_pSpecial, m_tPhysDefaultObjectParams, m_pSpecialCollide, m_pObjSpecial))
			m_pObj = m_pObjSpecial, bSpecialObject = true;
	}

	if (!m_pObj)
		return false;

	if (m_pObj != m_pLastObj)
	{
		if (m_pObjBox && m_pObjBox != m_pObj)
			m_pObjBox->Sleep();
		if (m_pObjSpecial && m_pObjSpecial != m_pObj)
			m_pObjSpecial->Sleep();
		m_pObj->Wake();
		m_pLastObj = m_pObj;
	}

	m_pCurrent = &tProjInfo;

	if (bSpecialObject)
		flDrag = m_tPhysDefaultObjectParams.dragCoefficient;

	if (flDrag != m_pObj->m_dragCoefficient || !bSimulate)
		m_pObj->SetDragCoefficient(&flDrag, &flDrag);

	if (!bSpecialObject)
	{
		m_pObj->m_dragBasis = vDragBasis;
		m_pObj->m_angDragBasis = vAngDragBasis;
	}
	m_bPhysics = m_pObj->m_dragCoefficient && m_pObj->m_dragBasis;
	m_bAngDrag = m_pObj->m_dragCoefficient && m_pObj->m_angDragBasis;
	m_bVPhysics = m_bPhysics && bSpecialObject;

	if ((bSimulate || bWorld) && !m_bPhysics)
		vVelocity.z += tProjInfo.m_flGravity * TICK_INTERVAL / 2;

	if (m_bPhysics || !bSimulate)
	{
		m_pObj->SetPosition(tProjInfo.m_vPos, bSpecialObject ? QAngle() : tProjInfo.m_vAng, true);
		m_pObj->SetVelocity(&vVelocity, &vAngularVelocity);
	}
	m_tObj.m_vOrigin = tProjInfo.m_vPos;
	if (m_bPhysics && !bSpecialObject)
		InitFlight(m_tObj, tProjInfo, tLaunch);
	if (!m_bPhysics)
	{
		m_tObj.m_vVelocity = vVelocity;
		if (bIsSpecial && vVelocity.Length() > k_flMaxVelocity)
			m_tObj.m_vVelocity = vVelocity.Normalized() * k_flMaxVelocity;
	}

	{
		if (flMaxVelocity != m_flLastMaxVel || flMaxAngularVelocity != m_flLastMaxAngVel || !bSimulate)
		{
			physics_performanceparams_t params = {}; params.Defaults();
			params.maxVelocity = flMaxVelocity;
			params.maxAngularVelocity = flMaxAngularVelocity;
			m_pEnv->SetPerformanceSettings(&params);
			m_flLastMaxVel = flMaxVelocity;
			m_flLastMaxAngVel = flMaxAngularVelocity;
		}
		if (tProjInfo.m_flGravity != m_flLastGravity || !bSimulate)
		{
			m_pEnv->SetGravity({ 0.f, 0.f, -tProjInfo.m_flGravity });
			m_flLastGravity = tProjInfo.m_flGravity;
		}
		if (m_bPhysics || !bSimulate)
			m_pEnv->ResetSimulationClock();
	}

	if (tProjInfo.m_uType == FNV1A::Hash32Const("custom"))
		tProjInfo.m_uType = FNV1A::Hash32(Vars::Visuals::Trajectory::Type.Value.c_str());

	return true;
}

Vec3 CProjectileSimulation::GetLaunchVelocity(ProjectileInfo& tProjInfo, bool bWorld)
{
	const bool bIsSpecial = m_pSpecial && tProjInfo.m_uType == m_pSpecial->m_uType;
	const auto tLaunch = GetProjectileLaunch(tProjInfo, bWorld, bIsSpecial, true);
	m_pCurrent = &tProjInfo;
	m_bPhysics = bIsSpecial || (tLaunch.m_flDrag && tLaunch.m_vDragBasis);
	m_bAngDrag = tLaunch.m_flDrag && tLaunch.m_vAngDragBasis;
	m_bVPhysics = bIsSpecial;
	return tLaunch.m_vVelocity;
}

void CProjectileSimulation::RunTick(ProjectileInfo& tProjInfo, bool bPath)
{
	PROJ_ZONE(ProjTick);
	if (m_bPhysics)
		PROJ_COUNT(ProjTicksPhysics);
	else
		PROJ_COUNT(ProjTicksSimple);

	if (bPath)
		tProjInfo.m_vPath.push_back(m_tObj.m_vOrigin);

	if (m_bPhysics)
	{
		if (m_bVPhysics)
		{
			m_pEnv->Simulate(TICK_INTERVAL);
			m_pObj->GetPosition(&m_tObj.m_vOrigin, nullptr);
		}
		else
			PhysicsFlight::Step(m_tObj, TICK_INTERVAL);
	}
	else
	{
		Vec3& vOrigin = m_tObj.m_vOrigin;
		Vec3& vVelocity = m_tObj.m_vVelocity;

		if (tProjInfo.m_flGravity)
			vVelocity.z -= tProjInfo.m_flGravity * TICK_INTERVAL;

		vOrigin += vVelocity * TICK_INTERVAL;
	}
}

Vec3 CProjectileSimulation::GetOrigin()
{
	return m_tObj.m_vOrigin;
}

Vec3 CProjectileSimulation::GetVelocity()
{
	if (!m_bPhysics || !m_bVPhysics)
		return m_tObj.m_vVelocity;

	if (!m_pObj)
		return {};

	Vec3 vOut; m_pObj->GetVelocity(&vOut, nullptr);
	return vOut;
}

float CProjectileSimulation::GetDesync()
{
	if (I::EngineClient->IsPlayingDemo())
		return 0.f;

	return I::GlobalVars->curtime - TICKS_TO_TIME(I::ClientState->m_ClockDriftMgr.m_nServerTick) - F::Backtrack.GetReal();
}

void CProjectileSimulation::SetupTrace(CTraceFilterCollideable& filter, int& nMask, CTFWeaponBase* pWeapon, int nTick, bool bInterp)
{
	switch (nTick)
	{
	case 0:
		switch (pWeapon->GetWeaponID())
		{
		case TF_WEAPON_RAYGUN:
			filter.m_iObject = OBJECT_DEFAULT;
			break;
		case TF_WEAPON_FLAMETHROWER:
		case TF_WEAPON_FLAME_BALL:
			nMask |= CONTENTS_WATER;
			break;
		case TF_WEAPON_DRG_POMSON:
		case TF_WEAPON_SYRINGEGUN_MEDIC:
		case TF_WEAPON_BAT_GIFTWRAP:
			if (bInterp)
				filter.m_iPlayer = PLAYER_ALL;
		}
		break;
	case 16:
		if (bInterp)
		{
			switch (pWeapon->GetWeaponID())
			{
			case TF_WEAPON_RAYGUN:
			case TF_WEAPON_GRAPPLINGHOOK:
				break;
			default:
				filter.m_iPlayer = PLAYER_ALL;
			}
		}
	}

	if (m_bAngDrag)
		nMask |= CONTENTS_DISPSOLID;
}

void CProjectileSimulation::SetupTrace(CTraceFilterCollideable& filter, int& nMask, CBaseEntity* pProjectile)
{
	switch (pProjectile->GetClassID())
	{
	case ETFClassID::CTFProjectile_EnergyRing:
		filter.m_iObject = OBJECT_DEFAULT;
		break;
	case ETFClassID::CTFProjectile_BallOfFire:
		nMask |= CONTENTS_WATER;
	}
}
