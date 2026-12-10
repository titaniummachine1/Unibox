# Melee tiers — handoff (session of 2026-12-10)

Branch `feat/melee-warp-buffer`, remote `myunibox`. Last pushed commit `004a53a4`
(dt + warp fixes). AutoTrickstab.cpp assist changes below are UNCOMMITTED.

## Verified this session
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
