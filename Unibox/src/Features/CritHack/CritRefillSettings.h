#pragma once
#include "../../SDK/SDK.h"

namespace Vars::CritHack
{
	CVar(MeleeRefillEnabled, "Auto melee crit refill", false);
	CVar(MeleeRefillTarget, "Melee crit target", 0, SLIDER_CLAMP, 0, 20, 1);
}
