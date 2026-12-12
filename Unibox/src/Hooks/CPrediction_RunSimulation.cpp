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

	// Server-snapshot capture lives in FRAME_NET_UPDATE_END
	// (MeleeCaptureServerSnapshot): at this hook's entry the engine has not
	// yet restored the ack state (restore happens inside the original), so
	// capturing here reads the burst prediction chain, not server truth.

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
