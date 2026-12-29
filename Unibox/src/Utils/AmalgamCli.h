#pragma once

namespace AmalgamCli
{
	void Initialize();
	void Shutdown();
	void ProcessGameThread();
	void ProcessNavSimulation();
	void NotifyLevelShutdown();
	void ProcessPresent();
}
