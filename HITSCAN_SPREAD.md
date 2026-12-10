# Hitscan spread — why a shot can be *proven* to hit

Branch: `feat/spread-guarantee`. Work here, merge to `master` only after a green
build and a live check. `master` stays the verified baseline.

## 1. The engine facts (verified in game/shared, source-sdk tree)

| Fact | Source |
|---|---|
| Shot spread offset = `dir + right*spread*x + up*spread*y` | `shot_manipulator.h:59-91` (HL2/CS path), TF2 uses the triangular form below |
| TF2 spread: `x = U(-0.5,0.5)+U(-0.5,0.5)`, same for `y`, RNG reseeded per shot | `SpreadMath.h:33-67` (our reimplementation of `FX_FireBullets`) |
| The per-shot seed is **truncated to 8 bits**: `GetPredictionRandomSeed(...) & 255` | `baseentity_shared.cpp:1689`, `tf_weaponbase_gun.cpp:511` |
| The seed is **the client's usercmd**: `m_nPredictionRandomSeed = cmd->random_seed` | `baseentity_shared.cpp:646-648` |
| TF2 weapons default `m_bUseServerRandomSeed = false` | `shareddefs.h:695, 714` |
| Ground snap after an unduck/move is 2u, only on walkable planes, never above `zvel > 140` | `gamemovement.cpp:3798, 3833, 3844` |

**Consequence:** there are exactly **256** possible spread offsets per shot. So
enumerating all 256 is not sampling — it is the complete outcome space. Any
coverage number computed over it is an exact probability, and
`coverage == 100%` means *spread cannot make this shot miss*.

## 2. What Unibox already has

| Piece | Where | Status |
|---|---|---|
| 256-seed kernel = whole seed space | `SpreadOptimizer.cpp:7, 15-33` | done |
| Exact coverage score, per-pellet weighted | `SpreadOptimizer.cpp:270-315` | done |
| Hitbox grid mask + slab ray test | `SpreadOptimizer.cpp:40-64, 165-224` | done |
| Refine / shift / polish search | `SpreadOptimizer.cpp:317+` | done |
| Multi-point hitbox offsets (7: centre ±x ±y ±z) | `AimbotHitscan.cpp:32-37` | done, **off** |
| Point clamped inside the shrunk box | `AimbotHitscan.cpp:650-665, 700-703` | done |
| Entry-point occlusion trace, budgeted | `AimbotHitscan.cpp:576-691` | done |
| Backtrack records + correct-tick rewind | `Backtrack.cpp:198-219`, `AimbotHitscan.cpp:1133` | done |
| Pellet algebra (`ChoosePellet`, `SolveAngles`) | `SpreadMath.h:33-124` | done, one pellet |
| Verified-then-replayed shot (the template) | `MeleeSwingTrace.h:16-69`, `PlanMeleeWarp`/`ReplayWarp` | done |

Layout check: stage 0 tests the hitbox **centre** only; stage 1 tests the 7
offsets *after* the centre fails (`AimbotHitscan.cpp:595, 681, 697`). Turning
multipoint on is therefore purely additive — it can only accept shots that are
already verified, never accept an unverified one.

## 3. Defects, in impact order

1. **Zero coverage was accepted.** `Optimize()` only tested
   `coverage >= SpreadHitChance`, and that threshold defaults to `0.f`, so an aim
   with *no* seed landing anywhere passed. Fixed on `master` (`4bfe45df`):
   refuse when there are no open hits or no hits at all, and expose
   `GetCoverage()`.
2. **Spread is absent from the hit test.** `CanHit` traces
   `AngleVectors(vAngles + vPunch)` (`AimbotHitscan.cpp:714`) with no pellet
   term, so a spread weapon is verified as if it were a laser. `NoSpread` and
   `SpreadOptimization` are both default-off (`Vars.h:327, 371`).
3. **Region is a two-toggle switch.** Multipoint needs `MultipointScale > 0`
   **and** a non-empty `Multipoint hitboxes` mask; both default to off/`0b00000`
   (`Vars.h:368-369`, `AimbotGlobal.cpp:295-303`).
4. **Seed ordering.** The aimbot reads `cmd->random_seed`, but `CritHack`
   rewrites `command_number` *and* the seed afterwards (`CritHack.cpp:873`,
   `Createmove.cpp:205` vs `216`), so `NoSpreadHitscan::GetSeed`
   (`NoSpreadHitscan.cpp:54-62`) can read a seed the aim never saw.
5. **Anti-aim perturbs the sent ray.** `AntiAim.cpp:135-142` runs after the
   aimbot: `x = 180-x, y += 180`. Same direction, different floats — its own
   comment says it "messes with nospread accuracy".
6. **Punch is stale in a multi-command packet.** `EnginePrediction::Simulate`
   runs `ProcessMovement` only, no `ItemPostFrame`
   (`Createmove.cpp:301-305`), so commands 2..N are aimed with a punch value the
   server already changed → angular error on every shot after the first.
7. **Backtrack rewind can fall outside the server window.** `tick_count` is
   computed from our latency/interp estimate (`AimbotHitscan.cpp:1134`,
   `Backtrack.cpp:198`); if the server clamps it, the verified record is fiction
   and nothing re-verifies against the clamped tick.
8. **Multi-pellet needs two metrics, not one.** The kernel aggregates every
   bullet, so the raw pellet fraction is never 100% at range and is unusable as a
   gate. The reachable statements are per-seed: ">= 1 pellet lands" (any range,
   the safety floor) and "ALL pellets land" (the full-damage guarantee — reachable
   whenever the target's angular silhouette is wider than the spread cone, i.e.
   up close). Both are now computed; `GetGuarantee()` / `GetPerfect()`. Still
   missing: a configurable "require full pattern" fire mode, which needs a var
   (`Vars.h` is a wide-build file, so it waits for its own change).

## 4. Verification protocol (no vibes)

- Build through `tools/fast-build.ps1` only; `Complete:` required before merging.
- Any change that alters aim must show `git diff` limited to the aim files.
- Add coverage/margin telemetry **before** changing a default: log per shot
  `coverage`, chosen point margin, `GetWeaponSpread()`, and whether the shot was
  refused. Decide the threshold from that data, not from feel.
- A change is "objectively better" only if it removes a listed defect and does
  not add an unverified acceptance path.

## 5. The target shape

`Vars::Aimbot::Hitscan::SpreadHitChance` is the fire gate, and it always means
**the probability that at least one projectile of the shot hits**:

| Slider | Meaning |
|---|---|
| `100` | fire only when a hit is guaranteed — every seed in the space lands (single bullet), or every one of the 256 seeds lands at least one pellet (multi-pellet) |
| `0` (default) | fire whenever any seed lands — still refuses aims with zero coverage |
| between | confidence threshold: high = fewer, safer shots |

`GetPerfect()` is the stricter statement (the *whole* pattern lands), reachable
only while the target's silhouette exceeds the spread cone. Making it selectable
needs its own var, so it is not wired to the slider.

Verify the exact thing that will be sent, then send only that — the model melee
already uses (`bHitClosest` before `IN_ATTACK`, `PlanMeleeWarp` replay,
`tick_count` pinned last). For hitscan the equivalent is now in place: seed
resolved (or enumerated), pattern scored, and `RevalidateSeed()` re-checks the
aim against the command's final seed before the packet leaves.