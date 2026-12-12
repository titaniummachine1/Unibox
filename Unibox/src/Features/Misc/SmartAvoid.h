#pragma once
#include "../../SDK/SDK.h"

// Smart avoidance toggle. Registered by REOPENING Vars::Misc::Movement here in a
// narrow header instead of editing the widely-included Vars.h, so only the few
// TUs that include this file rebuild (no full rebuild). ConfigVar self-registers
// into G::Vars(); the menu/config pick it up by Section() like any other var.
namespace Vars { namespace Misc { namespace Movement {
	CVar(SmartAvoid, "Smart avoid", false);
} } }

// Just-in-time collision evasion (walls + enemy players) that bends the current
// movement around obstacles via directional air-strafe. Runs AFTER the movement
// precedence chain, treating whatever wrote the command (user or AutoTrickstab)
// as the input wish, so it cooperates with the trickstab instead of fighting it.
void SmartAvoidRun(CTFPlayer* pLocal, CUserCmd* pCmd);