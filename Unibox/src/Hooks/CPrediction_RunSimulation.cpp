#include "../SDK/SDK.h"
#include "../Utils/Profiler/Profiler.h"

#include "../Features/EnginePrediction/EnginePrediction.h"
#include "../Features/EnginePrediction/Doors.h"
#include "../Features/NetworkFix/NetworkFix.h"
#include "../Features/Ticks/Ticks.h"
#include "../Features/Aimbot/AimbotMelee/CombatTelemetry.h"
#include "../Features/Aimbot/AimbotMelee/AimbotMelee.h"


MAKE_HOOK(CPrediction_RunSimulation, S::CPrediction_RunSimulation(), void,
	void* rcx, int current_command, float curtime, CUserCmd* cmd, CTFPlayer* localPlayer)
{
	DEBUG_RETURN(CPrediction_RunSimulation, rcx, current_command, curtime, cmd, localPlayer);
	PERF_SCOPE("Hook.RunSimulation");

	if (G::Unload)
	{
		PERF_ENGINE_SCOPE("Engine.RunSimulation");
		return CALL_ORIGINAL(rcx, current_command, curtime, cmd, localPlayer);
	}

	if (F::Ticks.AdjustTickbase(localPlayer, current_command))
		curtime = TICKS_TO_TIME(localPlayer->m_nTickBase());

	// Server-snapshot capture (forecast init): at the first RunSimulation
	// call of each tick (prediction pass start), entity state is the server
	// state at the last acked command, before replay steps it forward.
	// Seq-discontinuity detection alone misses seq-continuous passes and
	// leaves a stale snapshot (ent10 warp: seeded 170hu from server truth).
	{
		static int s_iLastRunSeq = -1;
		auto& tSnap = MeleeGetServerSnapshot();
		if (localPlayer && cmd && (current_command != s_iLastRunSeq + 1 || I::GlobalVars->tickcount != tSnap.m_iTick))
		{
			tSnap.m_bValid = true;
			tSnap.m_iTick = I::GlobalVars->tickcount;
			tSnap.m_iAckSeq = current_command - 1;
			tSnap.m_vOrigin = localPlayer->m_vecOrigin();
			tSnap.m_vAbsOrigin = localPlayer->GetAbsOrigin();
			tSnap.m_vVel = localPlayer->m_vecVelocity();
			tSnap.m_vAbsVel = localPlayer->GetAbsVelocity();
			tSnap.m_nFlags = localPlayer->m_fFlags();
			tSnap.m_iGroundEnt = localPlayer->m_hGroundEntity().Get() ? localPlayer->m_hGroundEntity().Get()->entindex() : -1;
			tSnap.m_iGroundSerial = localPlayer->m_hGroundEntity().GetSerialNumber();
			tSnap.m_flSurfaceFriction = localPlayer->m_surfaceFriction();
			tSnap.m_nCond = localPlayer->m_nPlayerCond();
			tSnap.m_nCondBits = localPlayer->_condition_bits();
			tSnap.m_nTickBase = localPlayer->m_nTickBase();
			tSnap.m_flMaxspeed = localPlayer->m_flMaxspeed();
			tSnap.m_bDucked = localPlayer->m_bDucked();
			tSnap.m_bDucking = localPlayer->m_bDucking();
			tSnap.m_flDucktime = localPlayer->m_flDucktime();
			tSnap.m_flDuckJumpTime = localPlayer->m_flDuckJumpTime();
			tSnap.m_flDuckTimer = localPlayer->m_flDuckTimer();
			tSnap.m_iAirDucked = localPlayer->m_nAirDucked();
			tSnap.m_vViewOffset = localPlayer->m_vecViewOffset();
			// Full state via the game's own prediction-copy transfer.
			if (auto pMap = localPlayer->GetPredDescMap(); pMap && I::MemAlloc)
			{
				const size_t iSize = localPlayer->GetIntermediateDataSize();
				if (!tSnap.m_pData)
					tSnap.m_pData = reinterpret_cast<byte*>(I::MemAlloc->Alloc(iSize)), tSnap.m_iSize = iSize;
				else if (tSnap.m_iSize != iSize)
					tSnap.m_pData = reinterpret_cast<byte*>(I::MemAlloc->Realloc(tSnap.m_pData, iSize)), tSnap.m_iSize = iSize;
				if (tSnap.m_pData && tSnap.m_iSize == iSize)
				{
					CPredictionCopy tSave = { PC_EVERYTHING, tSnap.m_pData, PC_DATA_PACKED, localPlayer, PC_DATA_NORMAL };
					tSave.TransferData("ServerSnapshotCapture", localPlayer->entindex(), pMap);
				}
			}
		}
		if (localPlayer && cmd)
			s_iLastRunSeq = current_command;
	}

	F::Doors.Pose(current_command);
	F::EnginePrediction.AdjustPlayers(localPlayer);
	const bool bTel = g_CombatTelemetry.IsCapturing() && localPlayer && cmd && I::GlobalVars;
	Vec3 vRealPre{}, vRealPreVel{};
	if (bTel)
	{
		vRealPre = localPlayer->m_vecOrigin();
		vRealPreVel = localPlayer->m_vecVelocity();
		// The real command's execution inputs, logged at the same point the
		// planner's engine tick runs, so the two can be diffed field by field.
		g_CombatTelemetry.LogEventNow("REAL_ENGINE_STEP", std::format(
			"{{\"seq\":{},\"pre\":[{:.3f},{:.3f},{:.3f}],\"preVel\":[{:.2f},{:.2f},{:.2f}],\"maxSpeed\":{:.2f},\"fwd\":{:.2f},\"side\":{:.2f},\"yaw\":{:.2f},\"pitch\":{:.3f},\"btn\":{},\"flags\":{},\"groundEnt\":{},\"friction\":{:.4f},\"tickBase\":{},\"curTime\":{:.4f},\"frameTime\":{:.5f},\"ducked\":{}}}",
			current_command,
			vRealPre.x, vRealPre.y, vRealPre.z,
			vRealPreVel.x, vRealPreVel.y, vRealPreVel.z,
			localPlayer->m_flMaxspeed(), cmd->forwardmove, cmd->sidemove, cmd->viewangles.y, cmd->viewangles.x, cmd->buttons,
			localPlayer->m_fFlags(), localPlayer->m_hGroundEntity().Get() ? localPlayer->m_hGroundEntity().Get()->entindex() : -1,
			localPlayer->m_surfaceFriction(), localPlayer->m_nTickBase(), I::GlobalVars->curtime, I::GlobalVars->frametime,
			localPlayer->IsDucking() ? 1 : 0));
	}
	{
		PERF_ENGINE_SCOPE("Engine.RunSimulation");
		CALL_ORIGINAL(rcx, current_command, curtime, cmd, localPlayer);
	}
	if (bTel)
	{
		g_CombatTelemetry.LogEventNow("REAL_ENGINE_POST", std::format(
			"{{\"seq\":{},\"post\":[{:.3f},{:.3f},{:.3f}],\"postVel\":[{:.2f},{:.2f},{:.2f}]}}",
			current_command,
			localPlayer->m_vecOrigin().x, localPlayer->m_vecOrigin().y, localPlayer->m_vecOrigin().z,
			localPlayer->m_vecVelocity().x, localPlayer->m_vecVelocity().y, localPlayer->m_vecVelocity().z));
	}
	F::EnginePrediction.RestorePlayers();
	F::Doors.RecordPredicted(current_command, localPlayer);
	F::Doors.Restore();

	F::NetworkFix.StorePredicted(localPlayer, current_command);
}
