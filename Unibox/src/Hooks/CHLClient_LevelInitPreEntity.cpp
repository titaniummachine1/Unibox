#include "../SDK/SDK.h"
#include "../Utils/Log/Log.h"
#include "../Utils/Profiler/Profiler.h"
#include "../Features/NavBotV2/NavEngineV2.h"

// IVClient vtable: 0 Init, 1 PostInit, 2 Shutdown, 3 ReplayInit,
// 4 ReplayPostInit, 5 LevelInitPreEntity, 6 LevelInitPostEntity, 7 LevelShutdown.
// The map entity string is discarded at the end of signon, so capture it here.
MAKE_HOOK(CHLClient_LevelInitPreEntity, U::Memory.GetVirtual(I::Client, 5), void,
	void* rcx, const char* pMapName)
{
	DEBUG_RETURN(CHLClient_LevelInitPreEntity, rcx, pMapName);
	PERF_SCOPE("Hook.LevelInitPreEntity");

	F::NavEngineV2.OnLevelInitPreEntity(pMapName, I::EngineClient ? I::EngineClient->GetMapEntitiesString() : nullptr);

	{
		PERF_ENGINE_SCOPE("Engine.LevelInitPreEntity");
		CALL_ORIGINAL(rcx, pMapName);
	}
}
