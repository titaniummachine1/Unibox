#pragma once

class CTFPlayer;
class CTFWeaponBase;
struct MoveStorage;
class Vec3;

// A plan beginning with the current command must start before that command
// has been predicted, not after its movement has already been applied.
void CaptureMeleePlanningState(CTFPlayer* local, CTFWeaponBase* weapon, int sequence);
bool GetMeleePlanningState(CTFPlayer* local, int sequence, MoveStorage& out);
// One neutral-input tick, without collision traces or state mutation.
Vec3 MeleeRcsCoastNoCollision(const MoveStorage& state);
