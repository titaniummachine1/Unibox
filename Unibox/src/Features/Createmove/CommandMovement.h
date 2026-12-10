#pragma once

// Movement is one value, not a bag of independent fields: the three numeric
// moves plus the buttons that mirror two of them must always agree. So it is
// written by one function that always writes the whole domain, which makes
// "the last writer owns movement" true by construction - a later writer cannot
// inherit a stale bit from an earlier one.
//
// IN_DUCK is deliberately not part of the domain: crouching is a stance input,
// not movement, and a module that freezes movement has no business releasing
// your crouch.
//
// Expects the SDK types (CUserCmd, Vec2, IN_*) to be declared already. It is
// kept dependency-free so tools/tests/command_movement.cpp can unit-test the
// exact production function.
inline void SetCommandMovement(CUserCmd* pCmd, const Vec2& vCommandMove, bool bJump = false)
{
	if (!pCmd)
		return;

	pCmd->forwardmove = vCommandMove.x;
	pCmd->sidemove = vCommandMove.y;
	pCmd->upmove = 0.f;
	pCmd->buttons &= ~(IN_JUMP | IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT);
	if (bJump)
		pCmd->buttons |= IN_JUMP;

	if (pCmd->forwardmove > 1.f)
		pCmd->buttons |= IN_FORWARD;
	else if (pCmd->forwardmove < -1.f)
		pCmd->buttons |= IN_BACK;
	if (pCmd->sidemove > 1.f)
		pCmd->buttons |= IN_MOVERIGHT;
	else if (pCmd->sidemove < -1.f)
		pCmd->buttons |= IN_MOVELEFT;
}

// Movement-only writer for features that steer forward/side but do NOT own
// stance. Unlike SetCommandMovement it leaves IN_JUMP (and IN_DUCK) exactly as
// the previous writer set them, so AutoJump's bhop edge survives. Use this when
// a module only modifies movement and must never touch jump or duck.
inline void SetCommandMovementOnly(CUserCmd* pCmd, const Vec2& vCommandMove)
{
	if (!pCmd)
		return;

	pCmd->forwardmove = vCommandMove.x;
	pCmd->sidemove = vCommandMove.y;
	pCmd->upmove = 0.f;
	pCmd->buttons &= ~(IN_FORWARD | IN_BACK | IN_MOVELEFT | IN_MOVERIGHT);

	if (pCmd->forwardmove > 1.f)
		pCmd->buttons |= IN_FORWARD;
	else if (pCmd->forwardmove < -1.f)
		pCmd->buttons |= IN_BACK;
	if (pCmd->sidemove > 1.f)
		pCmd->buttons |= IN_MOVERIGHT;
	else if (pCmd->sidemove < -1.f)
		pCmd->buttons |= IN_MOVELEFT;
}
