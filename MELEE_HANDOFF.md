# Melee tiers — handoff (session of 2026-12-10)

Branch `feat/melee-warp-buffer`, remote `myunibox`. Last pushed commit `690531fe`
(refactor stage 2). ALL melee changes committed.

## Margin ablation (763f68ed)
- TRICKSTAB_MIN_BEHIND 0.5 -> 0.6; TrickstabBehindLegal (>0) -> >= 0.15
  (single caller: fnArrivalLive).
- stab rig (18 attempts): 16 commits, 16 deaths (100% of committed swings),
  2/18 no-claim (same as 0.5 baseline), 2 aborts: 1 `foe_moved` at left:1
  (graze -> clean pre-press abort, free retry), 1 `target_killed`.
- Harness: acquisition unchanged, graze whiff eliminated. Small sample - no
  <=1% reliability claim (needs ~300 clean trials; see statistical notes).
- AutoWarp raw window (strict slice): 19 COMMIT rows / 9 END (all swung=1
  smacked=1, zero swung=0) / 9 PLAYER_HURT. Completed swings: 9/9 damage.
  PLAYER_HURT lands on sid:0 outside capture - match by time, not sid.
- Stage 1 (`f82d57da`): named constants (BEHIND_EPS, CHARGE_ARM_DIST, TRICKSTAB_*).
- Stage 2 (`690531fe`): `MeleeStepToward` / `MeleeStartChargeSim` extracted.
- Stage 3A (`3e5cd05d`): `PlanMeleeWarp(MeleeWarpParams_t) -> MeleeWarpPlan_t`
  (search only; preview/telemetry in caller). StepCmd parity: record origin.
- Stage 3B (`e5c4bf34`): `ReplayWarp()` thin executor. RunAutoWarp is now
  gates -> ReplayWarp -> PlanMeleeWarp -> latch. Transit ticks keep the sim yaw
  (Early Charge locks to viewangles.y); the impact tick replays vSolvedAngle.
  No post-plan truths; PlantAttackTick unconditional per replay tick.
- Optional 3C (portability): replace `SolveWarpAimPub` with an injected
  SwingTrace callback so the planner is fully engine-agnostic.
- Verification after 3A: 23 commits (7 charge/5 plain), 9/12 truth hits.
  After 3B (strict slice): 19 commits, 9 truths/6 hits, 9 hurts, 3 deaths.

## Telemetry (7536b904) — user: log at END of tick, after every writer
- `WARP_TICK_FINAL`: final cmd per warp/commit/hold tick (view/move/btn/ctc/
  send/step/smack/pos/vel/psilent/charge) — full execution sequence reconstructable.
- `WARP_SWING_TRUTH_FINAL`: send-tick trace vs the RESOLVED record (claim tick
  for stab, warp simtime for warp) = burst boundary where the server resolves.
  Old mid-tick truth traced the LIVE foe → fake frac-1.0 whiffs.
- `AUTOWARP_SWING_TRUTH`/`KNIFE_TRUTH` posed captures use the resolved record.
- `MELEE_SWING_TRUTH` for dt/pan (after solved aim applied, not IsCapturing-gated).

## ChargeReach gating (7536b904)
- No warp planning while unable to attack (smack/cooldown) — existing gate kept.
- Charge ready: ONE plain probe tick per readiness window (charge needs a prep
  tick; plain clears huggers free, shield preserved), then charge-only.
- Warp commits never arm DT (press site requires !m_bWarp).
- warp rig 15:47: 21 commits, 7 deaths/12, 11 hurts, truth hits 8/11 (rest are
  mid-burst samples), plain 10 / charge 2 — huggers get the free plain clear.

## LATEST VERIFIED (d09fd609, build 14:23:38)
- **stab: 17 kills / 20 attempts, 0 aborts, 73 s** (eba0d2c1 had 133 s with stalls).
  User live-play confirm: "much much better".
- Rescue fixes in d09fd609:
  1. `bInside` tangent sign was INVERTED vs exterior routing (iWant<0 = CW around foe
     = tangent (ny,-nx)). Crossing flH reversed the path 180° = cyan U-turn + 40 s
     `no_valid_path` stall. Signs matched; reroute only when heading INTO the face.
  2. Frontal flank waypoint `flFlankW = flClear + 8` (was 50, inside padded hull 51-53).
  3. SmartAvoid stays ON during assist/bonus — gate ONLY on IsCommitting/IsWarpActive
     (Misc.cpp original gate restored). It prevents walking into oncoming faces.
  4. Assist leads foe origin+yaw to intercept (live time), routes around half-lead hull.
- Earlier eba0d2c1: warp-owned assist gating (!m_bBestHittable), assist target pExec
  fallback, Minkowski corner steer, behind-back assist dest, target_killed label.
- Rejected Gemini proposals (verified wrong/redundant): claim-gate reorder (assist can
  never write on a claimable tick now), straight-warp entry 0.85 (morning-good 9280a387
  has the same 0.5 gate; straight warp IS engine-simulated with collision + StabAt).

## Earlier this session
- **dt** (melee Doubletap+AntiWarp): swings reliably, 4 kills/12. Was 0 attempts.
- **warp** (AutoWarp plain/charge): 7 kills/12. Charge connects at range 128, plain at 48.
- **stab** (knife AutoTrickstab): 18 knife kills/14 with the OLD assist; dropped to 9
  when the assist oscillated. Assist fix in progress (below).

## Fixes already committed (004a53a4)
1. `AimbotMelee.cpp` `MeleeAvailableShiftTicks()` — DT prediction uses the POTENTIAL bank,
   not send-tick-gated `CTicks::GetTicks` (which returned 0 off send ticks → prediction flickered).
2. `Ticks.cpp` `CTicks::Doubletap` — early-return for MELEE: melee DT has ONE owner (the
   press site). Removed the competing send-tick latch.
3. Press site (`AimbotMelee.cpp` ~2275) — Rijin rule: AutoShoot + validated target +
   readiness gates (`smack<0 && CanPrimaryAttack`); suppression is KNIFE-ONLY
   (`bKnifeHold`), so the pan is never blocked by `ShouldSuppressPress`.
4. `RunAutoWarp` — removed the unvalidated closest-approach fallback (~1763). Warp now
   commits/swings ONLY on a verified `fTryHit`. First-valid swing-start P preserves bank.
5. `Createmove.cpp` — rig runs FIRST (after UpdateInfo, before Ticks/Aimbot).
6. `AutoTrickstab.cpp` — dt rig `TrickstabTestHug` (stop ≤40 hu 2D), diag phase/vars.

## OPEN: stab assist hugs the foe's side / oscillates, never gets behind
User's rule (from their auto-trickstab Lua):
- Walk in the DIRECTION of the optimal stab corner, NOT exactly to it.
- Project the destination 400 hu along the direction from the PRE-COAST position
  (`vMyPos`) to the optimal point. Steering still runs from `vCoast` toward that far point.
- No fancy anti-hug logic; the overshoot carries around the foe.

Applied in `AutoTrickstab.cpp` assist block (~2040):
- Projection: `vDest = vMyPos + normalize(vDest - vMyPos) * 400` (anchor = vMyPos, pre-coast).
- Assist uses `TrickstabSteerDir(vCoast, vDest, foe, ...)` (restored — removing it caused
  a straight side-hug because the hull blocks forward progress; the tangent slides around).

ROOT CAUSE of left/right oscillation (FIXED, ~line 225):
`TrickstabSteerDir` chose the tangent side by ABSOLUTE world-Y
(`((vP1.y - vFoe.y) < 0) ? -1 : 1 == iWant`). As the player circles, that world-Y relation
flips each tick → tangent flips → oscillation. Replaced with stable approach-relative
`bTake1 = (iWant < 0)` (vT1 = CCW/left of coast->foe approach, vT2 = CW/right).
Result: stab 9 → 14 knife kills/20. This function is shared with the commit orbit path.

REMAINING (user live test vs a turning player): assist "walks alongside" instead of getting
behind. The orbit target `vAssistHitL/R = aRes[k].vHitPos` comes from `ScorePath` along a
`SimWalkTick` orbit toward the far corner `vCorners[iCorner^3]` + `vBackOff`. Against a player
who turns, the orbit re-plans each tick and the tangent steer can keep the spy alongside.
Next investigation: whether the assist should steer DIRECTLY at the projected behind-point
(user's Lua) vs the tangent steer — direct steer hugged the hull side, tangent walks alongside;
the true fix likely needs the target constrained to a backstab-legal BEHIND position and a
steer that commits to it. Do NOT guess again — reproduce vs a turning target first.

## Build / test (sanctioned)
- Build: `powershell -NoProfile -ExecutionPolicy Bypass -File C:\gitProjects\amalgam-unibox\tools\fast-build.ps1 -UnitTest`
  (`-RestoreLastGood` only after a failed build; pre-approved).
- Inject: `tools\inject-unibox.ps1` (scheduled task UniboxInject). TF2 PID CHANGED to 17908
  (was 2752) — user restarted via Steam; never direct-launch.
- Mode: `output\unittest_mode.txt` = stab|warp|dt. Clear `output\combat_telemetry.jsonl`
  and `test_attempts.txt` before each run. Finish line: `output\trickstab_unit_test.txt`.
- Kills = `PLAYER_DEATH` rows in telemetry. `AUTOWARP_SWING_TRUTH` samples fixed step 20,
  NOT the impact tick — under-reports hits; use kills as the measure.
- F11 unload = keybd_event 0x7A, needs TF2 foreground.

## Traps
- Don't gate the melee press on `ShouldSuppressPress` globally (knife-only hold blocks pan).
- Don't remove the assist tangent steer (side-hug); fix its side selection instead.
- Don't commit a warp on an unvalidated approach (range-48 frac-1.0 whiffs).
- The prewipe skill targets titanium-ataxx docs — WRONG project for this Unibox work.
