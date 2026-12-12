# Melee pipeline — architecture (for porting to another client)

Branch `feat/melee-warp-buffer`. C++17, no behavior depends on the unit-test rig.

## Files

| File | Role |
|------|------|
| `Features/Aimbot/AimbotMelee/AimbotMelee.cpp` | Melee aimbot `Run()`, `CanHit()` (verified swing), `RunAutoWarp()` (warp planning + replay), `SolveWarpAim`, `WarpHitAt`, charge machine |
| `Features/Aimbot/AimbotMelee/AutoTrickstab.cpp` | Knife AutoTrickstab: orbit search, claim/commit state machine, assist steering, unit-test rig |
| `Features/Aimbot/AimbotMelee/MeleeSwingTrace.h` | The game's own `DoSwingTrace` (vtable 460) run on a posed player. **The only hit oracle.** |
| `Features/Ticks/Ticks.cpp` | Tick shifting; melee DT early-returns (one owner) |
| `Features/Createmove/Createmove.cpp` | Tick end: `WARP_TICK_FINAL` / `WARP_SWING_TRUTH_FINAL` telemetry |
| `output/combat_telemetry.jsonl` | Per-tick execution log (see Telemetry) |

## Per-tick order (AimbotMelee::Run)

1. Active warp/commit → verbatim replay, `return` (nothing else owns the tick).
2. Build target list.
3. Packet-buffer melee instant swing (no sim).
4. Target loop: `CanHit()` — DoSwingTrace against the exact backtrack record, press + windup aim. If anything hits → `bHitAny`.
5. Only if `!bHitAny`: `RunAutoWarp()` plans a warp (plain first, charge after).

Feature toggles never force each other: AutoWarp off = no warp; AntiWarp off = DT just
doesn't freeze walking during the swing; SwingPrediction alone = verified hit at the
rewound record.

## AutoTrickstab state machine (knife)

- **Search** (`SimWalkTick`): real engine ticks (`SetupMove→ProcessMovement→FinishMove`)
  along orbit directions, steer = `TrickstabSteerDir` (padded Minkowski AABB corner
  routing). Verifies with `StabAt` → DoSwingTrace + behind-dot.
- **Claim**: only when a path is verified (`m_bBestHittable`), `behind >= 0.5`,
  `CanPrimaryAttack`, `smack < 0`, packet budget. Latches the plan, sets warp ownership.
- **Commit**: verbatim replay of the saved moves, closest-AABB aim, stance latched;
  aborts on facing / foe moved / arrival-fail.
- **Hold** (`m_iBonusLeft`): one swing per commit; assist and homing stay off.
- **Assist** (movement only): runs only when no viable warp (`!m_bBestHittable`);
  targets the foe's behind-back spot, auto shorter-corner side, live-time lead,
  never writes view/jump/duck; releases on 90° counter-push.
- **Rig homing** (test only): disabled while viable warp / commit / bonus.

## AutoWarp state machine (pan/other melee)

- Gate: no planning while `smackTime >= 0 || !CanPrimaryAttack` (also resets the
  one-tick plain pass).
- Passes: **plain** (base range, capped to instant P=0 on the charge-ready first
  tick) → **charge** (`bPlanCharge`, range 128, charge speed in the sim).
  Search extends the pre-swing budget until a verified hit exists.
- Charge timings: **Early** presses IN_ATTACK2 at `P + kEarlyChargePressStep` then
  rides charge speed → maximum reach; **Late** presses just before the smash →
  128 range gate at impact, minimal acceleration.
- Skip-plain state: after the dual first tick, plain is skipped until the attack
  gate re-enables (charge-only in between).
- Commit: verbatim `m_vWarpPlanCmds` replay, closest-AABB aim, charge press planted
  at the plan step, cond predicted client-side, backtrack rewind at the swing tick.

## Invariants (do not break when porting)

- **Verified-hit-only**: never commit/swing without `StabAt`/`WarpHitAt` success.
- **Frozen time is the contract**: choke + verbatim replay + backtrack rewind make
  `sim == execution == server`. Live re-aim inside a commit breaks it.
- **Movement-only assist**: `SetCommandMovementOnly`, never view/jump/duck.
- **One press owner**: melee DT is armed only at the press site; Ticks early-returns.
- **Nearest-safe bias**: a rejected stab is free; a graze commit is not.

## Telemetry (output/combat_telemetry.jsonl)

| Tag | Meaning |
|-----|---------|
| `TRICKSTAB_CLAIM` / `TRICKSTAB_ABORT` / `TRICKSTAB_COMMIT_END` | claim latch, abort reason, commit duration |
| `AUTOWARP_COMMIT` / `AUTOWARP_END` | plan latched (`chgReady`=charge plan), commit end |
| `WARP_TICK_FINAL` | **end of tick, after every writer**: final cmd per warp tick |
| `WARP_SWING_TRUTH_FINAL` | send-tick trace vs the **resolved record** (claim tick / warp simtime) |
| `MELEE_SWING_TRUTH` | dt/pan press: resolved-record trace + `dt`, `bank`, `netErr` |
| `KNIFE_ATTACK` / `KNIFE_FINAL` / `KNIFE_TRUTH` | knife press, commit aim, posed vs record |
| `PLAYER_HURT` / `PLAYER_DEATH` | server-confirmed damage |

Reading rule: `isTgt:1` = the swing trace connected; `frac` = trace fraction (1.0 =
full-range miss); `netErr` = resolved record vs live origin at that tick.

## Tuning constants

`TRICKSTAB_MIN_BEHIND` (0.5), `TRICKSTAB_EXTENSION` (450), `TRICKSTAB_MINK_PAD` (1),
`kChargeReachDistance` (128), `kEarlyChargePressStep` (3), `CHARGE_REACH` band pad
(36), swing margin (range − 2 in MeleeSwingTrace.h).

## Target module boundary (next refactor)

The planner is currently inline in `RunAutoWarp`. The agreed target separates it
from the engine with injected callbacks so it can be reused across projects:

```cpp
struct WarpPlanInput
{
    MeleePose_t self;            // eye, feet, mins, maxs, velocity, bank
    MeleePose_t target;          // origin/mins/maxs/eye angles + record
    float flRange, flHull;       // base swing range + hull
    int iMaxPacket, iSmackTicks; // choke budget + windup
    bool bChargeReady, bEarly;   // ChargeReach availability/timing
    bool bPlainPass;             // dual-sim first tick vs charge-only
};

struct WarpSimOps                  // injected by the client
{
    bool (*StepTick)(void* pCtx, MoveStorage& tState);     // F::MoveSim / MeleeEngineStep
    bool (*SwingTrace)(void* pCtx, CTFPlayer* pTarget,
        const Vec3& vEye, const Vec3& vAim, float flRange); // DoSwingTrace (vtable 460)
    void* pCtx;
};

struct WarpPlan
{
    bool bValid;                 // verified hit only
    int iTargetEnt, iTotalTicks, iPressStep, iChargePressStep;
    bool bUsesCharge, bEarlyCharge, bBacktrack;
    float flLaunchYaw, flEffectiveRange, flTargetSimTime;
    Vec3 vDest, vImpactAim;
    std::vector<Vec3> vPath, vWorldMoves;
    std::vector<StepCmd> vCmds;  // replayed verbatim by the executor
};

WarpPlan PlanMeleeWarp(const WarpPlanInput& in, const WarpSimOps& ops);
```

Executor contract (unchanged): replay `vCmds[step]` verbatim; plant the charge
press at `iChargePressStep`; rewind tick_count to the record on the swing tick;
never re-aim or re-steer inside a commit.