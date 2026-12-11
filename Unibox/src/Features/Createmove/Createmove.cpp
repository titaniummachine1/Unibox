#include "Createmove.h"
#include "../../Utils/Profiler/Profiler.h"

#include "../Aimbot/Aimbot.h"
#include "../Aimbot/AimbotMelee/AimbotMelee.h"
#include "../Aimbot/AimbotMelee/AutoTrickstab.h"
#include "../Aimbot/AimbotMelee/MeleePreview.h"
#include "../Aimbot/AimbotMelee/CombatTelemetry.h"
#include "../Aimbot/AimbotMelee/MeleePlanningCapture.h"
#include "../Aimbot/AimbotMelee/MeleeSwingTrace.h"
#include "../Aimbot/AimbotHitscan/SpreadOptimizer.h"
#include "../Aimbot/AutoDetonate/AutoDetonate.h"
#include "../Backtrack/Backtrack.h"
#include "../CritHack/CritHack.h"
#include "../EnginePrediction/EnginePrediction.h"
#include "../Misc/Misc.h"
#include "../Misc/SmartAvoid.h"
#include "../NoSpread/NoSpread.h"
#include "../NoSpread/NoSpreadHitscan/NoSpreadHitscan.h"
#include "../PacketManip/PacketManip.h"
#include "../PacketManip/PacketBuffer/FakePeekCapture.h"
#include "../PacketManip/PacketBuffer/PacketBuffer.h"
#include "../Resolver/Resolver.h"
#include "../Ticks/Ticks.h"
#include "../Visuals/Visuals.h"
#ifndef TEXTMODE
#include "../Visuals/SkinChanger/SkinChanger.h"
#endif
#include "../Visuals/FakeAngle/FakeAngle.h"
#include "../Spectate/Spectate.h"
#include "../AntiCheatCompatibility/AntiCheatCompatibility.h"
#include "../NavBot/Objectives.h"
#include "../NavBot/NavBotCore.h"
#include "../NavBot/NavEngine.h"
#include "../FollowBot/FollowBot.h"
#include "../AutoJoin/AutoJoin.h"
#include "../Misc/AutoItem/AutoItem.h"
#include "../Misc/AutoVote/AutoVote.h"


void CCreateMove::UpdateInfo(CTFPlayer* pLocal, CTFWeaponBase* pWeapon, CUserCmd* pCmd)
{
	G::PSilentAngles = G::SilentAngles = G::Attacking = G::Throwing = false;
	G::LastUserCmd = G::CurrentUserCmd ? G::CurrentUserCmd : pCmd;
	G::CurrentUserCmd = pCmd;
	G::OriginalCmd = *pCmd;
	F::AimbotMelee.ClearAttackTickPush();

	if (!pWeapon)
		return;

	SDK::CanAttack(pLocal, pWeapon, pCmd, G::CanPrimaryAttack, G::CanSecondaryAttack, G::Reloading);
	G::Attacking = SDK::IsAttacking(pLocal, pWeapon, pCmd);
	G::PrimaryWeaponType = SDK::GetWeaponType(pWeapon, &G::SecondaryWeaponType);
	G::CanHeadshot = pWeapon->CanHeadshot() || pWeapon->AmbassadorCanHeadshot(TICKS_TO_TIME(pLocal->m_nTickBase()));
}

// The final word on movement for this command. Writers are listed in ascending
// priority and each one takes the whole movement domain through
// SetCommandMovement, so the command that reaches the server belongs to the
// highest-priority owner with nothing inherited from the others. FakePeek only
// holds a defensive anchor; a committed melee plan replays a validated path
// and therefore runs last. The game's own local prediction happens after
// CreateMove, so this is still ahead of it.
static void ApplyMovementPrecedence(CUserCmd* pCmd)
{
	F::PacketBuffer.FinalizePeekCommand(pCmd);
	F::AutoTrickstab.FinalizePlannedMovement(pCmd);
	F::AimbotMelee.FinalizePlannedMovement(pCmd);
}

// Dumps every scalar CVar once per inject so telemetry always carries the
// exact config a capture ran under. Complex types (colors, ranges, lists)
// are skipped; every behavior toggle is bool/int/float.
static void LogConfigSnapshot()
{
	std::string sOut = "{";
	bool bFirst = true;
	for (BaseVar* pBase : G::Vars())
	{
		if (!pBase || !pBase->Name())
			continue;
		std::string sVal;
		if (const auto* pB = pBase->As<bool>())
			sVal = pB->Value ? "true" : "false";
		else if (const auto* pI = pBase->As<int>())
			sVal = std::to_string(pI->Value);
		else if (const auto* pF = pBase->As<float>())
			sVal = std::format("{:.4g}", pF->Value);
		else
			continue;
		std::string sName = pBase->Name();
		for (char& c : sName)
		{
			if (c == '"' || c == '\\')
				c = '_';
		}
		if (!bFirst)
			sOut += ',';
		bFirst = false;
		sOut += std::format("\"{}\":{}", sName, sVal);
	}
	sOut += '}';
	g_CombatTelemetry.LogEvent("CONFIG", std::format("{{\"vars\":{}}}", sOut));
}

void CCreateMove::Run(int nSequenceNum, float flInputSampleFrametime)
{
	PERF_SCOPE("CreateMove");
	// One config snapshot per inject: identifies every capture that follows.
	static bool bConfigLogged = false;
	if (!bConfigLogged)
	{
		bConfigLogged = true;
		LogConfigSnapshot();
	}
	// CreateMove is a pipeline of writers ordered by priority: a module that
	// must own a field runs *after* the modules it overrides, and does not
	// test their state to decide whether it may write. Read this list before
	// inserting a call that touches movement, SendPacket or the command ring.
	//
	//   1. decisions   - UpdateInfo, FakePeek roll start/movement ownership
	//                    (PacketBuffer::PrePrediction), melee state capture.
	//   2. staging     - Ticks.Start, Aimbot::Run (decides and records the
	//                    world-space move plan; does not own the final word).
	//   3. packets     - FakeLag -> anti-aim veto -> FakePeek roll
	//                    (PacketManip::Run), then the warp/doubletap sender
	//                    (Ticks::CreateMove). A warp that is not the peek's own
	//                    takes the stream here. AntiCheatCompatibility still
	//                    rewrites G::SendPacket afterwards, so it, not the
	//                    sender, is the last packet writer.
	//   4. movement    - ApplyMovementPrecedence below: the last writer wins,
	//                    and each writer takes the whole movement domain.
	//   5. telemetry   - snapshot of exactly what is about to be sent.
	{
		PERF_SCOPE("Engine.CreateMove");
		char autoallow[16];
		S::C_BaseAnimating_AutoAllowBoneAccess.Call<void>(autoallow, true, false);
		I::MDLCache->BeginLock();
		I::Input->CreateMove(nSequenceNum, flInputSampleFrametime, !I::ClientState->IsPaused());
		I::MDLCache->EndLock();
		S::C_BaseAnimating_AutoAllowBoneAccessOnDelete.Call<void>(autoallow);
	}

#ifdef DEBUG_HOOKS
	if (!Vars::Hooks::CHLClient_CreateMove[DEFAULT_BIND])
		return;
#endif

	auto pLocal = H::Entities.GetLocal();
	if (!pLocal)
		return;

	auto pWeapon = H::Entities.GetWeapon();
	CUserCmd* pCmd = &I::Input->m_pCommands[nSequenceNum % MULTIPLAYER_BACKUP];
	{
		PERF_SCOPE("Engine.PredictionUpdate");
		I::Prediction->Update(I::ClientState->m_nDeltaTick, I::ClientState->m_nDeltaTick > 0, I::ClientState->last_command_ack, I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands);
	}

	UpdateInfo(pLocal, pWeapon, pCmd);
#ifdef TRICKSTAB_UNIT_TEST
	// Run the unit-test rig FIRST, before Ticks/Aimbot/everything else, so the vars it
	// forces (AutoWarp off, Doubletap+AntiWarp on for dt, etc.) and its approach movement
	// are what the aimbot / doubletap / antiwarp read and override. Running it last left
	// the features reading the loaded config, so dt never isolated (warp stayed on).
	{ PERF_SCOPE("AutoTrickstab.UnitTest"); F::AutoTrickstab.RunUnitTest(pLocal, pCmd); }
#endif
#ifndef TEXTMODE
	{ PERF_SCOPE("Spectate.CreateMove"); F::Spectate.CreateMove(pCmd); }
#endif
	{ PERF_SCOPE("Misc.Pre"); F::Misc.RunPre(pLocal, pCmd); }
	{ PERF_SCOPE("AutoJoin.Run"); F::AutoJoin.Run(pLocal); }
	{ PERF_SCOPE("AutoItem.Run"); F::AutoItem.Run(pLocal); }
	{ PERF_SCOPE("Triggers.Refresh"); SDK::RefreshTriggerStorage(); }
	{ PERF_SCOPE("Objectives.Update"); F::GameObjectiveController.Update(); }
	{ PERF_SCOPE("BotUtils.Run"); F::BotUtils.Run(pLocal, pWeapon, pCmd); }
	{ PERF_SCOPE("AutoVote.Run"); F::AutoVote.Run(pLocal); }
	{ PERF_SCOPE("Backtrack.CreateMove"); F::Backtrack.CreateMove(pLocal, pWeapon, pCmd); }

	F::PacketBuffer.PrePrediction(pLocal, pCmd);
	CaptureMeleePlanningState(pLocal, pWeapon, nSequenceNum);
	// Pre-move origin for the trickstab plan-index sync. Sampled here, before
	// Ticks::Start runs our own prediction on this command, so it is the one
	// position sample uncontaminated by anything planted later this tick.
	F::AutoTrickstab.NotePreMoveOrigin(pLocal->m_vecOrigin());
	if (g_CombatTelemetry.IsCapturing())
	{
		// Phase probe. This is the last point before Ticks::Start runs our own
		// EnginePrediction on this command, so both the origin and the command
		// fields here are uncontaminated by anything we plant at :174. Comparing
		// this origin against the plan's path[iStep] is the only comparison that
		// can prove the replay is aligned; the origin read inside the aimbot is
		// post-move and therefore one tick of travel away from path[iStep].
		const Vec3 vPreMove = pLocal->m_vecOrigin();
		const Vec3 vPreVel = pLocal->m_vecVelocity();
		g_CombatTelemetry.LogEvent("CREATEMOVE_PREMOVE", std::format(
			"{{\"seq\":{},\"cmd\":{},\"origin\":[{:.2f},{:.2f},{:.2f}],\"vel\":[{:.2f},{:.2f},{:.2f}],\"fwd\":{:.2f},\"side\":{:.2f},\"btn\":{},\"yaw\":{:.2f}}}",
			I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
			pCmd->command_number, vPreMove.x, vPreMove.y, vPreMove.z,
			vPreVel.x, vPreVel.y, vPreVel.z,
			pCmd->forwardmove, pCmd->sidemove, pCmd->buttons, pCmd->viewangles.y));
	}
	{ PERF_SCOPE("Ticks.Start"); F::Ticks.Start(pLocal, pCmd); }
	{
		// Immediate mode for the melee previews: drop last tick's lines before the
		// producers run, so exactly one tick's plan is ever on screen.
		MeleePreview::Tick();
		PERF_SCOPE("Aimbot.Run");
		F::Aimbot.Run(pLocal, pWeapon, pCmd);
	}
	{ PERF_SCOPE("Ticks.End"); F::Ticks.End(pLocal, pCmd); }
	{
		{ PERF_SCOPE("FollowBot.Run"); F::FollowBot.Run(pLocal, pCmd); }
		{ PERF_SCOPE("NavBot.Run"); F::NavBotCore.Run(pLocal, pWeapon, pCmd); }
		{ PERF_SCOPE("NavEngine.Run"); F::NavEngine.Run(pLocal, pWeapon, pCmd); }
		{ PERF_SCOPE("BotUtils.ApplySlot"); F::BotUtils.ApplySlot(pLocal, pCmd); }
		{ PERF_SCOPE("VSHController.RunBoss"); F::VSHController.RunBoss(pLocal, pCmd); }
		{ PERF_SCOPE("ZIController.CreateMove"); F::ZIController.CreateMove(pLocal, pCmd); }
		{ PERF_SCOPE("BotUtils.HandleSmartJump"); F::BotUtils.HandleSmartJump(pLocal, pCmd); }
		{ PERF_SCOPE("CritHack.Run"); F::CritHack.Run(pLocal, pWeapon, pCmd); }
		{ PERF_SCOPE("CritHack.CacheDrawInfo"); F::CritHack.CacheDrawInfo(pLocal); }
		{ PERF_SCOPE("NoSpread.Run"); F::NoSpread.Run(pLocal, pWeapon, pCmd); }
		{ PERF_SCOPE("AutoDetonate.Capture"); F::AutoDetonate.Capture(pLocal, pWeapon, pCmd); }
		{ PERF_SCOPE("Misc.Post"); F::Misc.RunPost(pLocal, pCmd); }
		{ PERF_SCOPE("Misc.AutoFaNJump"); F::Misc.AutoFaNJump(pLocal, pWeapon, pCmd); }
		{ PERF_SCOPE("PacketManip.Run"); F::PacketManip.Run(pLocal, pWeapon, pCmd); }
		{ PERF_SCOPE("Ticks.CreateMove"); F::Ticks.CreateMove(pLocal, pWeapon, pCmd); }
		{ PERF_SCOPE("AntiAim.Run"); F::AntiAim.Run(pLocal, pWeapon, pCmd); }
		{ PERF_SCOPE("Compatibility.CreateMove"); F::AntiCheatCompatibility.CreateMove(pCmd); }
#ifndef TEXTMODE
		{ PERF_SCOPE("SkinChanger.FakeTauntMove"); F::SkinChanger.FakeTauntMove(pLocal, pCmd); }
#endif
		
#ifndef TEXTMODE
		{ PERF_SCOPE("Visuals.CreateMove"); F::Visuals.CreateMove(pLocal, pWeapon, pCmd); }
		{ PERF_SCOPE("Visuals.LocalAnimations"); F::Visuals.LocalAnimations(pLocal, pWeapon, pCmd); }
#endif
	}
	// Movement precedence, lowest priority first; see ApplyMovementPrecedence.
	ApplyMovementPrecedence(pCmd);
	// Smart avoidance runs last and treats the precedence result (user or trickstab)
	// as its input wish, refining only forward/side to evade collisions in sync.
	{ PERF_SCOPE("Misc.SmartAvoid"); SmartAvoidRun(pLocal, pCmd); }
	// Attack tick is the LAST writer (Rijin interpolation_manager::post_create_move):
	// re-apply the registered backtrack rewind after every module has run, so no
	// later writer can undo the tick the swing was verified against.
	if (const int iAttackTick = F::AimbotMelee.GetAttackTickPush(); iAttackTick > 0)
		pCmd->tick_count = iAttackTick;
	// Spread seed is a last writer too: CritHack rewrites command_number AND
	// random_seed after Aimbot.Run (:219, :873), so a shot whose pellet pattern
	// was verified for one seed must be re-checked against the seed that actually
	// ships - and dropped if the pattern no longer passes the gate.
	if ((pCmd->buttons & IN_ATTACK) && !F::SpreadOptimizer.RevalidateSeed(pLocal, pWeapon, pCmd))
		pCmd->buttons &= ~IN_ATTACK;
	{
		CCombatTelemetry::TickSnap_t tSnap{};
		tSnap.m_iTickCount = I::GlobalVars->tickcount;
		tSnap.m_flCurTime = I::GlobalVars->curtime;
		tSnap.m_iCmdNum = pCmd->command_number;
		tSnap.m_iSequenceNum = nSequenceNum;
		tSnap.m_iCmdTickCount = pCmd->tick_count;
		tSnap.m_iTickBase = pLocal->m_nTickBase();
		tSnap.m_iShiftedTicks = F::Ticks.m_iShiftedTicks;
		tSnap.m_iShiftedGoal = F::Ticks.m_iShiftedGoal;
		tSnap.m_iChoked = I::ClientState->chokedcommands;
		tSnap.m_bWarp = F::Ticks.m_bWarp;
		tSnap.m_bSendPacket = G::SendPacket;
		tSnap.m_bPSilent = G::PSilentAngles;
		tSnap.m_iAttacking = G::Attacking;
		tSnap.m_iButtons = pCmd->buttons;
		tSnap.m_vLocalPos = pLocal->m_vecOrigin();
		tSnap.m_vLocalVel = pLocal->m_vecVelocity();
		tSnap.m_vCmdView = pCmd->viewangles;
		tSnap.m_vEngineView = I::EngineClient->GetViewAngles();
		tSnap.m_bInCharge = pLocal->InCond(TF_COND_SHIELD_CHARGE);
		tSnap.m_flChargeMeter = pLocal->m_flChargeMeter();
		tSnap.m_flSmackTime = pWeapon ? pWeapon->m_flSmackTime() : -1.f;
		tSnap.m_iChargeState = F::AimbotMelee.GetChargeStateInt();
		tSnap.m_bWarpCommit = F::AimbotMelee.IsWarpActive();
		tSnap.m_iWarpStep = F::AimbotMelee.GetWarpStep();
		tSnap.m_bTrickCommit = F::AutoTrickstab.IsCommitting();
		tSnap.m_iTrickLeft = F::AutoTrickstab.GetCommitLeft();
		tSnap.m_iTrickBonus = F::AutoTrickstab.GetBonusLeft();

		float flBestD2 = 1e30f;
		for (auto pE : H::Entities.GetGroup(EntityEnum::PlayerEnemy))
		{
			if (!pE || pE->IsDormant())
				continue;
			auto pFoe = pE->As<CTFPlayer>();
			if (!pFoe || !pFoe->IsAlive())
				continue;
			const float flD2 = tSnap.m_vLocalPos.DistToSqr(pFoe->m_vecOrigin());
			if (flD2 < flBestD2)
			{
				flBestD2 = flD2;
				tSnap.m_iTargetEnt = pFoe->entindex();
				tSnap.m_vTargetPos = pFoe->m_vecOrigin();
				tSnap.m_flTargetYaw = H::Entities.GetEyeAngles(pFoe->entindex()).y;
				tSnap.m_flTargetDist = sqrtf(flD2);
			}
		}
		const bool bBurst = F::Ticks.m_bWarp || F::AimbotMelee.IsWarpActive() || F::AimbotMelee.IsChargeBusy()
			|| F::AutoTrickstab.IsCommitting() || tSnap.m_bInCharge;
		g_CombatTelemetry.RecordTick(tSnap, bBurst);
	}
	{ PERF_SCOPE("EnginePrediction.End"); F::EnginePrediction.End(pLocal, pCmd); }
	if (g_CombatTelemetry.IsCapturing())
	{
		// Attack-state probe, sampled after every writer has had its say, so
		// `btn` is exactly what leaves this command. EnginePrediction::Simulate
		// runs ProcessMovement only - no ItemPostFrame - so our own presses
		// never advance m_flNextPrimaryAttack locally; it only moves when the
		// server's update lands, which a warp delays by the whole choke window.
		// That is why CanPrimaryAttack can still read true ticks after a press.
		// Latency is logged so a delayed PLAYER_HURT can be told apart from a
		// first swing that never reached the server.
		float flLatIn = 0.f, flLatOut = 0.f;
		if (auto pNetChan = I::EngineClient->GetNetChannelInfo())
		{
			flLatIn = std::max(pNetChan->GetLatency(FLOW_INCOMING), 0.f);
			flLatOut = std::max(pNetChan->GetLatency(FLOW_OUTGOING), 0.f);
		}
		const int iTickBase = pLocal->m_nTickBase();
		g_CombatTelemetry.LogEvent("CREATEMOVE_ATTACK_STATE", std::format(
			"{{\"seq\":{},\"cmd\":{},\"ctc\":{},\"origCtc\":{},\"send\":{},\"tickBase\":{},\"curTime\":{:.4f},\"nextPrimary\":{:.4f},\"nextAttack\":{:.4f},\"canPrimary\":{},\"btn\":{},\"attack\":{},\"smack\":{:.4f},\"latIn\":{:.4f},\"latOut\":{:.4f},\"choked\":{},\"commit\":{}}}",
			I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
			pCmd->command_number, pCmd->tick_count, G::OriginalCmd.tick_count, G::SendPacket ? 1 : 0,
			iTickBase, TICKS_TO_TIME(iTickBase),
			pWeapon ? pWeapon->m_flNextPrimaryAttack() : -1.f,
			pLocal->m_flNextAttack(), G::CanPrimaryAttack ? 1 : 0,
			pCmd->buttons, (pCmd->buttons & IN_ATTACK) ? 1 : 0,
			pWeapon ? pWeapon->m_flSmackTime() : -1.f,
			flLatIn, flLatOut, I::ClientState->chokedcommands,
			F::AutoTrickstab.IsCommitting() ? 1 : 0));
	}
		{ PERF_SCOPE("Resolver.CreateMove"); F::Resolver.CreateMove(); }
		{ PERF_SCOPE("NoSpreadHitscan.AskForPlayerPerf"); F::NoSpreadHitscan.AskForPlayerPerf(); }
	G::Choking = !G::SendPacket, G::LastUserCmd = pCmd;

	// End-of-tick warp execution truth (user): AFTER every writer has run, for
	// EVERY warp/commit/hold tick, so the exact execution sequence is logged as
	// it leaves the client - and the smack-tick swing trace uses the FINAL
	// angles against the resolved record, not a mid-tick snapshot.
	{
		const bool bTrick = F::AutoTrickstab.IsCommitting();
		const bool bWarp = F::AimbotMelee.IsWarpActive();
		const int iBonus = F::AutoTrickstab.GetBonusLeft();
		const bool bAny = bTrick || bWarp || iBonus > 0;
		// A warp commit RESETS on its smack tick, so the end-of-tick state is
		// already inactive there. Keep the last active identity and run the
		// truth on the "just ended" tick as well.
		static bool s_bWasActive = false;
		static bool s_bWasTrick = false;
		static int s_iWasEnt = -1;
		static float s_flWasSimT = 0.f;
		const bool bJustEnded = s_bWasActive && !bAny;
		if (bAny)
		{
			g_CombatTelemetry.LogEvent("WARP_TICK_FINAL", std::format(
				"{{\"seq\":{},\"cmd\":{},\"ctc\":{},\"send\":{},\"owner\":{},\"step\":{},\"left\":{},\"bonus\":{},\"view\":[{:.2f},{:.2f}],\"move\":[{:.1f},{:.1f}],\"btn\":{},\"tickBase\":{},\"smack\":{:.4f},\"pos\":[{:.2f},{:.2f},{:.2f}],\"vel\":[{:.1f},{:.1f},{:.1f}],\"psilent\":{},\"charge\":{}}}",
				I::ClientState->lastoutgoingcommand + I::ClientState->chokedcommands + 1,
				pCmd->command_number, pCmd->tick_count, G::SendPacket ? 1 : 0,
				bTrick ? 1 : (bWarp ? 2 : 3), F::AimbotMelee.GetWarpStep(), F::AutoTrickstab.GetCommitLeft(), iBonus,
				pCmd->viewangles.x, pCmd->viewangles.y, pCmd->forwardmove, pCmd->sidemove, pCmd->buttons,
				pLocal->m_nTickBase(), pWeapon ? pWeapon->m_flSmackTime() : -1.f,
				pLocal->m_vecOrigin().x, pLocal->m_vecOrigin().y, pLocal->m_vecOrigin().z,
				pLocal->m_vecVelocity().x, pLocal->m_vecVelocity().y, pLocal->m_vecVelocity().z,
				G::PSilentAngles ? 1 : 0, pLocal->InCond(TF_COND_SHIELD_CHARGE) ? 1 : 0));
			s_bWasTrick = bTrick;
			s_iWasEnt = bTrick ? F::AutoTrickstab.GetCommitTarget() : F::AimbotMelee.GetWarpEnt();
			s_flWasSimT = F::AimbotMelee.GetWarpSimTime();
		}
		s_bWasActive = bAny;

		// Swing truth on the SEND tick of an active warp while the swing is in flight
		// (smack armed) - the burst boundary where the queued commands reach the
		// server and the swing resolves. Post-commit send ticks are excluded.
		if (pWeapon && bAny && G::SendPacket && pWeapon->m_flSmackTime() > 0.f)
		{
			const bool bTrickT = bAny ? bTrick : s_bWasTrick;
			const int iEnt = bAny ? (bTrick ? F::AutoTrickstab.GetCommitTarget() : F::AimbotMelee.GetWarpEnt()) : s_iWasEnt;
			const float flSimT = bAny ? F::AimbotMelee.GetWarpSimTime() : s_flWasSimT;
			if (auto pE = I::ClientEntityList->GetClientEntity(iEnt))
				if (auto pT = pE->As<CTFPlayer>(); pT && pT->IsAlive())
				{
					// Resolved record: trickstab rewinds to the claim tick, warp to its sim time.
					const TickRecord* pRec = nullptr;
					static thread_local std::vector<TickRecord*> vRecs;
					vRecs.clear();
					if (F::Backtrack.GetRecords(pT, vRecs))
					{
						if (bTrickT)
						{
							const int iClaimT = F::AutoTrickstab.GetClaimCmdTick();
							for (auto pR : vRecs)
								if (pR && !pR->m_bInvalid && (!pRec || std::abs(pR->m_nTick - iClaimT) < std::abs(pRec->m_nTick - iClaimT)))
									pRec = pR;
						}
						else
						{
							for (auto pR : vRecs)
								if (pR && !pR->m_bInvalid && (!pRec || std::abs(pR->m_flSimTime - flSimT) < std::abs(pRec->m_flSimTime - flSimT)))
									pRec = pR;
						}
					}
					Vec3 vROrg = pT->m_vecOrigin(), vRAbs = pT->GetAbsOrigin();
					Vec3 vRMin = pT->m_vecMins(), vRMax = pT->m_vecMaxs();
					if (pRec)
					{
						pT->m_vecOrigin() = pRec->m_vOrigin;
						pT->SetAbsOrigin(pRec->m_vOrigin);
						pT->m_vecMins() = pRec->m_vMins + PLAYER_ORIGIN_COMPRESSION;
						pT->m_vecMaxs() = pRec->m_vMaxs - PLAYER_ORIGIN_COMPRESSION;
					}
					CGameTrace tr{};
					MeleeGameSwingTraceRaw(pWeapon, pLocal, pLocal->GetShootPos(), pCmd->viewangles, tr);
					const int iHitEnt = tr.m_pEnt ? tr.m_pEnt->entindex() : -1;
					const Vec3 vRecPos = pRec ? pRec->m_vOrigin : vROrg;
					const Vec3 vEyeT = pLocal->GetShootPos();
					g_CombatTelemetry.LogEvent("WARP_SWING_TRUTH_FINAL", std::format(
						"{{\"ent\":{},\"owner\":{},\"hitEnt\":{},\"isTgt\":{},\"frac\":{:.3f},\"dist\":{:.1f},\"range\":{:.1f},\"aim\":[{:.2f},{:.2f}],\"eye\":[{:.2f},{:.2f},{:.2f}],\"recPos\":[{:.2f},{:.2f},{:.2f}],\"livePos\":[{:.2f},{:.2f},{:.2f}],\"netErr\":{:.2f}}}",
						iEnt, bTrickT ? 1 : 2, iHitEnt, (tr.m_pEnt == pT) ? 1 : 0,
						tr.fraction, tr.startpos.DistTo(tr.endpos), float(pWeapon->GetSwingRange()),
						pCmd->viewangles.x, pCmd->viewangles.y,
						vEyeT.x, vEyeT.y, vEyeT.z,
						vRecPos.x, vRecPos.y, vRecPos.z, vROrg.x, vROrg.y, vROrg.z,
						(vRecPos - vROrg).Length()));
					pT->m_vecOrigin() = vROrg;
					pT->SetAbsOrigin(vRAbs);
					pT->m_vecMins() = vRMin;
					pT->m_vecMaxs() = vRMax;
				}
		}
	}
}
