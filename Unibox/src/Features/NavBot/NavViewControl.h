#pragma once
#include "../../SDK/SDK.h"

namespace NavViewControl
{
	inline int Mode()
	{
		return Vars::Misc::Movement::NavEngine::LookAtPath.Value;
	}

	inline bool IsEnabled()
	{
		return Mode() != Vars::Misc::Movement::NavEngine::LookAtPathEnum::Off;
	}

	inline bool IsSilent()
	{
		const int iMode = Mode();
		return iMode == Vars::Misc::Movement::NavEngine::LookAtPathEnum::Silent
			|| iMode == Vars::Misc::Movement::NavEngine::LookAtPathEnum::LegitSilent;
	}

	inline bool IsLegit()
	{
		const int iMode = Mode();
		return iMode == Vars::Misc::Movement::NavEngine::LookAtPathEnum::Legit
			|| iMode == Vars::Misc::Movement::NavEngine::LookAtPathEnum::LegitSilent;
	}
}
