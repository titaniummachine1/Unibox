---
name: fix-diary
description: Fix diary - lookup before debugging or changing anything. Load BEFORE debugging/fixing (melee aimbot, RC, warp, backtrack, packet buffer, crits, sigs/load failures, simulation mismatches, build issues). Lookup symptom -> root cause -> proven fix -> verify here first; do not reinvent the wheel. Append a short entry for every fix.
---

# Fix diary

Short lookup before fixing: symptom → root cause → the fix that worked →
how to verify. Add an entry for every fix (this file is canonical;
`docs/melee-diary.md` in amalgam-unibox is a pointer).

## First checks (in order)

0. **Misses → verify lagcomp against the TF2 server source first.** When a
   swing/warp verified client-side still misses, assume the server posed the
   foe differently until proven otherwise. Check actual source, not memory
   (`C:\gitProjects\tf2-source-code`):
   - `game/server/player_lagcompensation.cpp` — `targettick =
     cmd->tick_count - lerpTicks` (~line 385), the >200 ms guard that
     discards the planted tick and substitutes processing-time pose
     (~line 388), `correct = outgoingLatency + lerpTicks` clamped to
     `sv_maxunlag`, and the between-records interpolation (~line 490).
   - `game/shared/usercmd.cpp:280` — server recomputes crit seed from
     `MD5(command_number)`; the client seed field alone is never trusted.
   - `game/shared/tf/tf_weaponbase_melee.cpp` — smack resolve timing
     (strict `>` ~line 382), swing trace/hull behaviour.
   - `game/shared/tf/tf_player_shared.cpp` — crit conds/effects
     (`UpdateCritBoostEffect`, `IsCritBoosted`).
   Then compare: planted tick vs server-corrected time, client-verified
   pose vs the pose the server actually used. Guarantee hits the server
   happily accepts: planted tick inside the accepted window OR forecast
   pose at processing time (both paths verified). For planner/aim patterns
   whose TF2-side behaviour is unclear, cross-check the Rijin reference
   (closest-AABB exclusive aim, engine-step planning) before inventing a
   new approximation. If still unknown, say so and read more source —
   never guess constants.
1. **Telemetry first.** `output/combat_telemetry.jsonl` tags
   (`MELEE_TOGGLES`, `AUTOWARP_NOPLAN`, `AUTOWARP_SWING_TRUTH`,
   `MELEE_HOLD_STAMP`, `CRIT_REFILL_*`) say what the code actually read and
   did this tick. Menu/config lies; telemetry doesn't.
2. **Simulation correctness.** If a plan/forecast is wrong, check *which*
   simulation produced it before touching constants:
   - Real engine movement = `MeleeEngineStep` (SetupMove → ProcessMovement →
     FinishMove on the copied player). Use for walk segments.
   - `F::MoveSim.RunTick` is an approximation. Never trust its arrival
     without an engine check.
   - Charge segment is still custom MoveSim until an engine charge press is
     verified against the server. Primer forecast uses the engine accel rule.
3. **One variable at a time.** Ladder phases (`ladd-*` in
   `output/unittest_mode.txt`) isolate: plain → DT → swing pred → +RC →
   +RC/DT → +AutoWarp → +ChargeReach. 12 kills pass, a no-damage swing fails.

## Entries

### Warp swing misses a moving foe it verified against
- Cause: server lagcomp discards planted ticks >200 ms older than
  latency-corrected time (`player_lagcompensation.cpp:388` guard) and poses
  the foe at processing time. A warp burst is almost always older, so the
  plan-start record the planner verified against was never used server-side.
- Fix: verify against the foe *forecast* at processing time (record age +
  candidate length + outgoing ping) and plant that tick. Both server paths
  (accepted tick / guard override) then pose the verified foe.
- Verify: `AUTOWARP_SWING_TRUTH` hit rate; client truth posed at the record
  must match where the foe actually was at burst time.

### Smack-tick aim exactly [0.00, 0.00], swing traces world-east
- Cause: eye inside the target box → closest point = the eye itself →
  `CalcAngle(eye, eye)` = {0,0}.
- Fix: degenerate guard (`MeleeAimPoint`): aim at box centre instead.
  Applied wherever closest-point aim is computed.
- Verify: no `[0.00, 0.00]` aims in telemetry at point-blank arrivals.

### Crit sound loop plays but no glow
- Cause: the crit effect attaches to the viewmodel and is destroyed by any
  engine `UpdateCritBoostEffect` call made while not crit-boosted. The
  preview cond is transient (restored immediately), so between frames the
  effect dies; a create-once gate left only the persistent sound.
- Fix: refresh every frame while effects are active (re-add transient cond +
  update), not only when the sound loop is missing.
- Verify: red glow visible whenever a forced melee crit will land
  (`ShouldForceEffects` mirrors the `AlwaysMeleeCrit` forcing condition).

### RC-stamped swing doesn't crit / bucket indicator drifts
- Cause: server recomputes `random_seed = MD5(command_number)` on receipt
  (`usercmd.cpp:280`); the seed field alone never reaches the server. Also
  `m_flCritTokenBucket` is neither networked nor prediction-copied.
- Fix: renumber the press command to CritHack's found crit number
  (`PredictCmdNum`), search at 1.0× multiplier (crits at any server
  multiplier), skip candidates equal to the weapon's current seed
  (no-reseed guard), and mirror the bucket transaction client-side
  (deposit, then withdraw iff the written seed rolls crit and affords it).
- Verify: `MELEE_HOLD_STAMP` seed crits server-side; indicator matches.

### RC window opens but stamp never fires / hug instead of instant hit
- Causes found: (a) recharge choke cycles kept the stream dirty while the
  primer wanted a window; (b) acquisition radius lacked the RC forecast
  horizon, so the primer band was unreachable; (c) window opened when a
  backdated press was physically impossible.
- Fix: `Recharge` pauses (keeps) the bank while a hold is open or the primer
  forecast wants a window; reach includes hold-horizon travel; primer gate
  requires optimistic-earliest contact ≥ windup (14) and ≤ depth.
- Verify: stamps open on a clean stream shortly after entering range
  ("instantly when they enter range", no hugging).

### Movement warps / re-simulates during RC hold or planning
- Causes: forced re-prediction of the choke after a button-only patch;
  `AdjustTickbase` rewriting tickbase for hold batches; planning leaking
  tickbase (`m_nTickBase` is not in the prediction copy map).
- Fix: movement is never re-simulated for a stamp (attack bit + crit renumber
  only); hold/batch windows exempt from `RecordFix`/`AdjustTickbase`;
  `MeleeEngineBegin/End` save/restore tickbase; no warp ticks at all while
  FakeLagBuffer+RC owns the stream.
- Verify: `TICKBASE_ADJUST` absent during holds; player position matches
  commanded movement tick-for-tick.

### Planner refuses plans vs moving foes / aims where the eye never was
- Cause: `SolveWarpAim` validated against a 13-tick-stale record window.
- Fix: validate against current records (tick 0); verify body-closest then
  hull-expanded aim and replay the exact verified aim on the smack tick.
- Verify: `AUTOWARP_NOPLAN` reasons (`solveFail`/`hitFail`/`stepFail`,
  closest dist) shrink to pure range geometry.

### Tier conflicts (DT/warp firing during RC, AutoWarp starved by RC)
- Fix: strict hierarchy — AutoWarp verified commit owns the tick (cancels any
  open hold); else RC stamp first refusal; if the stamp can't fire, the
  ordinary press runs the same tick (DT if armed, else swing prediction,
  else regular aimbot). No-shift gates key on `FakeLagOwnsStream()`, which
  yields to an active AutoWarp/trickstab commit or armed DT spend.
- Verify: `MELEE_TOGGLES` per-second log matches intended tier ownership.

### RC primer arms a window that can never stamp (ladd-rc FAIL)
- Symptom: `MELEE_HOLD_PRIME` at forecast contact 18, window fills to depth
  and releases unstamped; fallback swing then whiffs. Kills before it worked
  because bots walked into reach on their own.
- Cause: `MeleeContactIn` forecast assumed optimal acceleration toward the
  target and closing-only target motion (1-D). Real approach is engine
  movement (accel curves, air cap, friction) and targets strafe laterally.
- Fix: primer forecast via `MeleeEngineStep` (real ProcessMovement from the
  captured planning state), target posed with its FULL velocity vector per
  tick (`MeleeContactInEngine`). Same rule as the planner: never forecast
  approach with an approximation when the game sim is available.
- Verify: `MELEE_HOLD_PRIME` contacts now actually stamp (`MELEE_HOLD_STAMP`
  follows within the window); `ladd-rc` 12/12.

### Warp commits to a phantom forecast pose (target stops/changes velocity)
- Symptom: verified plan, aim replayed exactly, still whiffs — client truth
  trace also misses (`AUTOWARP_SWING_TRUTH hitEnt=-1`), aim ~46° off the
  live target. ladd-charge FAIL 9/12.
- Cause: forecast-pose lagcomp verification extrapolates record velocity
  linearly over record-age + plan-length + ping (~0.39 s). A bot stopping
  at its path end (or a player turning) makes the forecast pose nonexistent;
  the server poses the record covering the planted tick, ~100 hu away.
- Fix: execution-time re-verify at the press tick — `WarpHitAt` from the
  real eye against the record nearest the planted simtime; re-aim if it
  connects (reproject after plan-cmd replay), hold/abort the press while it
  misses (retry next tick, warp ends harmlessly). Plan aim stays default;
  re-aim only corrects when execution reality diverged. Refinement: at press
  time the planted record may not exist yet client-side — trace the nearest
  record EXTRAPOLATED to the planted simtime first, live pose second; press
  if either connects (single stale-pose tracing over-aborts).
- Verify: `AUTOWARP_REVERIFY` events show hit/reaim/abort instead of whiffs;
  ladder charge+warp green across repeated runs.

### ChargeReach never hits in real play, burns charge + warp ticks
- Symptom (user report): charge path whiffs everything outside the ladder,
  meter and bank spent for nothing. Ladder passed because rig bots walk
  straight at a stationary player (zero steering needed).
- Causes (all server-source verified): (1) planner charge sim turned
  instantly (`flSimTurnCap = 360`/tick) while the server clamps charge yaw
  in `CTFPlayerMove::SetupMove` (`tf_playermove.cpp:86`) to
  `CalculateChargeCap()*2.5` ≈ 1.16°/cmd — any steering plan was fiction.
  (2) Execution yaw ≠ planner yaw: planCmds recomputed forecast-aim yaw
  for charge ticks and the final verbatim-replay block overwrote the
  planner-yaw steering; the server moves along cmd `viewangles.y` while
  charging (`ChargeMove` forces 750 forward). (3) `IN_ATTACK2` planted at
  the plan step even when re-verify held the swing press — charge burned
  with no swing. (4) Standalone machine: Early had NO base-hit skip (Late
  only), so every Early swing at full meter dumped the charge.
  (5) `MeleeReach` counted charge usable at meter > 20; server
  `CanCharge` requires meter == 100 exactly
  (`tf_wearable_item_demoshield.cpp`).
- Server mechanics that constrain everything: melee `PrimaryAttack` calls
  `EndClassSpecialSkill()` FIRST (`tf_weaponbase_melee.cpp:199`) — swinging
  cancels an active charge and zeroes the meter (unless
  `attack_not_cancel_charge`), so charge must start AFTER the swing press;
  `GetSwingRange()` = 128 only while `TF_COND_SHIELD_CHARGE` at smack time.
  Rotating to launch yaw on the press tick itself is legal (cond inactive
  during that cmd's SetupMove, yaw unclamped) — user confirmed same-tick
  rotate-then-charge is fine, no wasted rotate tick needed.
- Fix: charge sim turn cap = `CalcChargeTurnCap()*0.95` (planner refuses
  cleanly — zero spent — when the charge cannot physically steer there);
  planCmds charge steps replay planner yaw verbatim, press-step cmd
  carries launch yaw; plant gated on `m_bWarpSwung` (local cond forcing
  gated on actual plant); standalone base-hit skip for Early too;
  phase-2 full-budget plain fallback when no charge plan validates;
  reach meter gate `>= 100`; Early timing requires smackTicks ≥ 4.
- Verify: `ladd-charge` PASS 12/12 (attempts 6/11/PASS — bot-turn whiffs
  at snapNear 57–177 hu are the known residual class); `ladd-warp` PASS
  12/12 regression (1/6/2/PASS). Residual honesty: ladder still cannot
  exercise a steering charge vs a strafing target; the guarantee now is
  sim==server yaw + clean refusal instead of burned ticks/meter.

### Charge segment sim divergence (MoveSim vs server PlayerMove)
- Symptom: charge warp commits verify in planner, smack traces at range
  128 (cond alive) but whiff `frac 1.0` — arrival eye ≠ server arrival.
  User telemetry: 13 commits, mean len 16 (mode 14 = first-hit minimum),
  4 hits / 8 whiffs; plain-warp misses proven forecast-only (walk ticks
  engine-exact, plan-step divergence 0.0), charge misses additionally
  carried local divergence.
- Cause: charge ticks were the last custom-model segment
  (`MoveSim.RunTick`, accel/friction ordering ≠ server `PlayerMove`).
  Margin-preferred candidate scanning (deepest arrival instead of
  first-hit) was tried and REVERTED: warp 0/8 post-margin vs PASS
  pre-margin — longer leads enlarge forecast error vs stopping/turning
  foes, and cross-target scan state interfered. First-hit restored.
- Fix: engine-step charge ticks too — force `TF_COND_SHIELD_CHARGE`
  (both cond words, saved/restored per tick) during `MeleeEngineStep`
  so client `ChargeMove` (same shared `tf_gamemovement` code the server
  runs: forced 750 forward along view yaw) integrates identically.
  Yaw already capped to server charge cap in `MeleeStepToward`.
  Fallback to MoveSim unchanged when no engine session.
- Server sequence verified in source (the exact contract): swing press
  first (`PrimaryAttack` → `EndClassSpecialSkill` cancels any active
  charge, meter=0) → rotate to launch yaw (same tick OK, clamp inactive
  until cond) → `IN_ATTACK2` edge (`ItemBusyFrame`/`SecondaryAttack`
  semi-auto) → `CanCharge` needs meter==100 (`tf_wearable_item_demoshield`)
  → cond 1.5 s → `ChargeMove` forced movement, yaw clamp
  `CalculateChargeCap()*2.5` ≈1.16°/cmd (`tf_playermove.cpp:86`) →
  smack 14 cmds after press at 128 iff cond alive
  (`tf_weaponbase_melee.cpp:162`).
- Also fixed: standalone Tracking/Aim no longer armed at warp presses
  (raced deterministic plant; double-fire then swing-cancel zeroed meter
  mid-charge, telemetry meter 89→0.1).
- Verify: `ladd-charge` PASS 12/12 on engine-charge build (9/4/PASS);
  `ladd-warp` ecology flaky independent (ghost presses, snapAlive 0–3).

### Clean abort definition (no resources wasted)
- A clean abort spends NOTHING: no warp ticks used net, no swing cooldown
  started, no vulnerability window. Aborts after execution began (warp ticks
  already shifted, movement already replayed) are NOT clean no matter how
  sensible the withheld press feels.
- Consequence: verification belongs at COMMIT time (planner dual-pose gate:
  forecast pose AND live-extrapolated pose must both connect from the
  arrival eye, else refuse before spending). Execution-time re-verify may
  only re-aim; it must never block the press of an already-spent warp.
- Ladder rig mirrors this: swing windows open at commit/press edges; a
  planner refusal opens none.

### AutoTrickstab assist guidance (side selection, foe progression)
- Plan only the near side: simulate the entry corner nearest the player
  (player left of foe → right-entry plan only and vice versa). The far-side
  orbit crosses the foe's front and is guaranteed-fail work; re-planning
  every tick flips selection optimally as the player walks around.
- Behind the foe (cone / `TrickstabBehind >= 0.5`): direct-walk segment
  (dest = behind spot, no orbit switch) runs as a sim candidate so the plan
  closes distance and can find a valid stab instead of only orbiting.
- Assist owns ground guidance: SmartAvoid returns early while grounded with
  an assist target (air evasion still runs); assist rides 2× the warp-plan
  Minkowski pad, and the foe's lead point comes from stepping its movement
  sim (friction/air), not linear velocity extrapolation (bots stop/turn).
- Rig rule (ladder): a swing window opens on actual press edges only
  (smack/DT latch). An aborted warp press (re-verify held it) is not a miss.

### Viewmodel/third-person animation out of sync after RC stamp
- Fix: cosmetic sync at stamp — recreate the weapon state `PrimaryAttack`
  set on the press tick (smack time = press + delay) and resimulate the
  third-person animstate over the rewritten ticks only.
- Verify: swing animation lands in sync with the server resolve.

### Cheat won't load after a TF2 update
- Method: scan every pattern in `Signatures.h` against the on-disk **x64**
  binaries (not the 32-bit ones in `tf\bin` root). Fix only the misses
  (last update: `CMapLoadHelper` only). In-process failures name the sig in
  the loader output — fix that pattern against the loaded module's bytes.
- Verify: loader clean in-process; pattern hits exactly once.

### Build gate refuses / link fails (DLL in use)
- Only sanctioned compile: `tools\fast-build.ps1` (skill `unibox-build`).
  Never MSBuild/cl/link directly. DLL must be unmapped at link time —
  unload in game with F11 first.
- Wide gate: header changes to `Vars.h`/`Signatures.h`/`Globals.h` invalidate
  nearly all ~285 TUs = effectively a full rebuild, tens of minutes. The gate
  lists changed headers + sample TUs and refuses without `-AllowWide`
  (explicit per-build approval). Report the TU count honestly vs 277-file
  baseline; a 1-file change is ~9 s on the PCH, no-change ~4 s.
- F11 foreground trick when `SetForegroundWindow` alone fails:
  AttachThreadInput to the foreground thread + SetForegroundWindow + SendKeys
  `{F11}`. TF2 never needs closing for unload. Agent-side helper:
  `C:\Users\…\Temp\opencode\unload-unibox.ps1` (keybd_event F11 down 0x7A /
  up 0x0003, then prove the unload by opening the DLL with
  `FileShare.None` — the file lock is ground truth, not the keystroke).
- Never inject a stale DLL after a failed build. Inject only after the build
  printed `Complete:`. Agent injections are NATIVE only
  (`inject-unibox.ps1 -Native`): manual-map is reserved for the user
  personally (F11 cannot free a manual-mapped image; native unloads cleanly
  between rig runs). Standing approvals: `-RestoreLastGood` after
  failed/interrupted builds, `-UnitTest` builds, injection via
  `tools\inject-unibox.ps1` (scheduled task, no UAC). `-RecoverTracking` and
  full rebuilds still need asking. 2-minute ceiling: say so before starting a
  build that would exceed it.

### Unit-test rig runs but never starts (no SETUP / LADDER lines at all)
- Symptom: injection prints LOAD_OK and telemetry advances
  (`MELEE_TOGGLES`/`SHIFT_BURST` flowing), but `trickstab_unit_test.txt` gains
  nothing while `test_setup_diag.txt` repeats `stage=2 phase=9 ready=0` with
  the same weapon id forever.
- Cause: a SetupPhase branch that `return false` while the equipped melee is
  not the wanted one, plus a one-shot action guard — so the branch re-entered
  every tick and never returned true.
- Fix: every setup step that returns false must be time-bounded and logged
  (deadline state machine, N tries, then GIVE UP and run the phase anyway).
  Silence (no SETUP line) means SetupPhase never returned true — not that the
  DLL failed to load. Read `output\test_setup_diag.txt` first.

### The stock Bottle cannot be forced from code (spawn loadout is backend-driven)
- Symptom: rig audits `meleeDef=172` (Skullcutter) no matter what the client
  does; `BOTTLE_FORCE … uuids=0`.
- Chain, source-verified: `CTFPlayer::GetLoadoutItem` (server,
  `tf_player.cpp:4685`) reads the *server-side per-player* `m_Inventory`;
  `CTFPlayer::UpdateInventory` fills it via
  `TFInventoryManager()->SteamRequestInventory` (Steam/GC backend), NOT from
  the client inventory. `CTFInventoryManager::EquipItemInLoadout` only edits
  the client copy and sends `k_EMsgGCAdjustItemEquippedState`; both the equip
  and the clear path leave `m_LoadoutItems` untouched upstream (TODO
  Prediction) and stock weapons are not inventory items at all (uuids=0), so
  there is nothing to equip. `joinclass demoman` on a live Demoman is also a
  no-op (`tf_player.cpp:6667`), so no respawn happens either.
- Only server-side route that yields base items: training mode
  (`IsInTraining() || IsInItemTestingMode()` → `GetBaseItemForClass`), which
  needs the map's `tf_logic_training_mode` entity or `itemtest` (breaks
  spawns). `item_testitem`/`verifyloadout` are STAGING_ONLY/DEBUG-only.
- Fix (practical): set the stock Bottle in the Demoman melee slot once in the
  loadout UI (backend), then the rig's audit reads `meleeDef=1 speed=280` on
  every run. Keep the audit so any run states its weapon honestly.
- Verify: `SETUP phase=… meleeDef=1 bottle=1 … speed=280`.

### Packet-verbatim execution replays one tick late
- Symptom: plan verified in sim, execution drifts ~1 tick (arrival eye and
  movement path shifted), whiffs that the simulation did not predict.
- Cause: `FinalizePlannedMovement` runs AFTER the press in the same command
  (`Createmove.cpp` ApplyMovementPrecedence) but the replay index started at
  1 ("packet 0 = press tick, executed by press block") — it is not: packet 0
  is the forecast's first stepped tick = the tick being built, so the press
  command itself must carry packet 0. Index 1 shifted every packet one tick
  ahead of the simulation.
- Fix: start at index 0; keep the resolve-tick yaw/pitch patch (solved aim =
  trace direction, all other packets bit-identical to sim inputs).
- Rule: for verbatim replay, bind packet index to the tick the *command*
  represents, not to the tick the press block "already handled".
- Follow-on (same ladder session): forecast packets must cover the smack
  cmd. Horizon is 13 sim ticks but the server smack runs on press+14
  (`ResolveCommands`), so packets floor at `ResolveCommands+1` and the aim
  patch goes on BOTH the forecast resolve packet (idx13) and the smack
  packet (idx14). On low DT bank the packet vector was 13 long and the
  smack cmd carried live rig yaw.

### Crit renumber forward drops the next k windup cmds (eye starvation)
- Symptom: full-spend DT press, foe pose exact (`err=0`), forecast geometry
  validated with tens of hu slack, still zero damage. `MOVE_PACKET` showed
  the press cmd renumbered +6 (`cmd 2157189` amid seq 2157183), following
  cmds back at normal numbers.
- Cause: CritHack renumbers the press cmd forward to a crit seed
  (`PredictCmdNum`/`GetCritCommand`). The server dedups by command_number:
  after accepting the renumbered press (2189), cmds 2184-2189 arrive <= last
  and are DROPPED. ~k ticks of windup movement never reach the server eye,
  while the forecast assumes all 14 cmds travel. Marginal geometry flips to
  a miss (ent10 needed ~40 hu, lost ~67 hu).
- Fix: monotonic shift window — after a forward renumber, following cmds
  within a 16-seq window keep the same offset (state is cpp-local statics
  in `CritHack.cpp`; header members trip the wide-build gate at 15 TUs).
  Post-window natural cmds briefly drop until engine seq catches up
  (k-1 ticks, post-smack, reconciles before the next swing).
- Verify: `MOVE_PACKET` shows monotonic cmd numbers across the burst;
  smack-tick `eyeErr` collapses toward the per-cmd-travel expectation.

### Partial DT burst validates against the wrong foe tick
- Symptom: pred press at bank 10 whiffs; sim pose y=1598 validated, server
  posed the foe ~11 ticks (≈37 hu) elsewhere; eye above the box with ~4 hu
  expanded-hull slack — graze miss.
- Cause: only full-spend bursts (`bank >= resolve+lerp+1`) selected the
  press−lerp record. Partial bursts validated against the +14 sim pose,
  but the server rewinds to `resolvingCmd.tick_count − lerp`, and burst
  cmds freeze tick_count while natural cmds after the burst resume +1
  each: foe tick = `press − lerp + max(0, resolve − spend + 1)`.
- Fix: unified foe-tick rule for every DT-transported press (record
  selected by that tick, never closest-by-distance); press site always
  drains the bank (`goal=0`) so spend == bank mirrors exactly; sim record
  no longer doubles as a fallback validation for DT presses.
- Verify: partial-bank presses (`dt=1 bank<17`) land at the same rate as
  full-spend; `MELEE_SMACK_TRUTH fcHit` agrees with damage.
- SUPERSEDED for bank ≥ ~15 by the 200 ms guard entry below (the planted
  tick is discarded server-side; foe is posed at processing time).

### 200 ms lagcomp guard discards full-burst planted ticks
- Symptom: full-spend press (bank 22), foe pose exact at press (`err=0`),
  client dual trace hits from BOTH live and forecast eyes at the smack
  tick, transport monotonic — server still deals zero damage.
- Cause (source: `player_lagcompensation.cpp:388-395`): burst cmds are
  generated 1/tick, so a bank-N burst ARRIVES ~N ticks after its frozen
  tick_count. Age = N + lerp ticks; when
  `correct − age·TICK < −0.2s` the guard discards `targettick =
  cmd.tick_count − lerpTicks` and poses the foe at processing time
  (`tickcount − correct`). For N ≥ ~15 the planted press−lerp record is
  never used server-side — the foe is posed ~N ticks later, walking out
  of the validated trace cone (ent16). Small banks and approaching foes
  mask it (processing pose ends up closer, still hits).
- Fix: compute the guard from the source formula in `UpdateInfo`
  (`m_iDTGuardFoeOff`: age vs correct incl. outgoing latency). When
  fired, validate against the foe sim record at
  `press + spend − correctTicks` (target sim extended to that horizon;
  pred margin applies automatically). Non-fired bursts keep the
  tick-selected record.
- Same disease, separate path: deep RC stamps (depth ≳14) also trip the
  guard at release — `ladd-rc` passes today only because walkway foes
  approach into the trace. Stamp validation needs the same
  processing-time treatment before relying on it vs evasive targets.
- Verify: bank ≥15 presses land at small-bank rate; `MELEE_TRUTH err`
  (posed = sim-at-processing vs live at smack) collapses to prediction
  error only.

### Exact-rewind melee (Rijin): plant record tick on the smack cmd
- User rule: no slack — simulation must be exact or the server refuses
  it. Fractional trace margins (50/70/90%) were hiding pose divergence.
- Rijin (`tf2_win64/features/melee_aimbot.cpp:470`,
  `interpolation_manager.h`): validates against a REAL lagcomp record via
  the game's `swing_trace` at FULL swing range (`dist < range − 2`), then
  on the smack command (`will_fire_this_tick` for slot-2 melee:
  `smack_time > 0 && curtime > smack_time`) writes
  `cmd->tick_count = TIME_TO_TICKS(record.simtime) + interp_ticks`.
  Server: `targettick = tick_count − lerpTicks = recordTick` → foe posed
  exactly at the traced record. Its swing prediction only shifts the
  LOCAL eye (entity prediction x swing_ticks); the foe pose is never
  forecast. It also refuses to fire while `TF_COND_SHIELD_CHARGE`.
- Port: ordinary presses keep the newest real record (full-range trace,
  forecast append suppressed when exact), press the swing, and plant
  `tick_count = recTick + TIME_TO_TICKS(G::Lerp)` on the resolving cmd
  (never overwriting DT-frozen tick_count). The smack cmd comes from
  held packets, so the plant must be written at the smack tick in Run,
  not at press time.
- DT spend cap (transport accuracy): spend ≤ `13 + latencyTicks` keeps
  bursts inside the 200 ms guard budget (age−correct ≤ 13 ticks), so
  DT presses also validate against an exact near-present record instead
  of a 20-tick extrapolation (measured 43–54 hu foe error vs ~41 hu
  slack). Deeper bursts still work via the guard-sim path as fallback.
- Verify: `ladd-charge` kills climb toward 12/12 with `pred=0` captures;
  `MELEE_TRUTH err` ≈ snapshot noise on planted presses.

### Cooldown-boundary press eaten server-side (ready margin < 1 tick)
- Symptom: exact press, ±1-tick brackets all-hit, transport clean — zero
  damage. Attack-state rows: `nextPrimary` margin 0.77 tick at press.
- Cause: client prediction accepts the swing at margin ≥ 0, but the
  server processes the press cmd on its own tickbase, which clock
  correction can hold 1 tick behind client time. Margin < 1 tick →
  `PrimaryAttack` rejected server-side: no swing at all. Re-engaging the
  same foe makes boundary presses routine (next press ≈ cooldown expiry).
- Fix: press gate requires `m_flNextPrimaryAttack + TICK_INTERVAL <=
  curtime` (≥1 full tick of ready margin); the press revalidates next
  tick at no accuracy cost.
- Diagnostic rule: when geometry is proven exact (±1 brackets all-hit)
  but damage is zero, check the ready margin in
  `CREATEMOVE_ATTACK_STATE` before touching poses.

### RC primer: save-point rule (open on optimistic contact, never late)
- User model: the FakeLagBuffer is a temporal save point — you can go
  back locally, rewrite history, redo anything inside the rewind window.
  When a hit inside the next windup (13 ticks + this one) is physically
  possible under the optimistic flat-out assumption, start rolling the
  window immediately so enough ticks are choked for the retrograde stamp
  to rewrite the attack bit a full windup back.
- Previous gates refused opening when earliest/forecast contact < lead
  (fill-incomplete fear) — exactly backwards: opening early is never
  wrong (stamp legality is gated on `held >= lead`, ordinary press is
  the fallback), opening late is unstampable forever.
- Fix: open iff engine contact forecast within depth+lead AND
  `MeleeEarliestContact ≤ 2·lead−1` (fill completes exactly as the press
  slot `contact−lead` enters the held set) AND forecast contact ≥
  `lead−1` (slot not yet passed). Opening at contact 11 (first attempt)
  made the stamp impossible — press slot predates the window, fallback
  press fires instead. The server never saw held cmds, so rewrites are
  invisible to it; only slot legality (recorded eligibility) and the
  200 ms arrival budget constrain the stamp.
- Cooperation audit (tickbase vs buffer): `AdjustTickbase` already
  exempt during holds/batches/fakelag ownership
  (`MeleeHoldTickbaseExempt`, `FakeLagOwnsStream`); `PrimeMeleeHold`
  requires a clean stream + no swing in flight, so no hold can open
  mid-windup and delay a smack cmd. DT bursts only perturb client
  prediction visuals (wire tick_count unaffected).

### Crit bucket mirror must simulate the server bucket exactly
- Symptom: swing hits for base damage with "crits banked" per the client
  mirror; rig asserts non-crit = CritHack broken. Geometry/plant were
  innocent (hits land).
- Cause: client `m_flCritTokenBucket` is frozen (server-only shared code,
  `#ifdef TF_DLL`); the mirror seeded availability from that frozen value
  and assumed +damage deposit per swing. Server truth
  (`basecombatweapon_shared.cpp:1097,1597-1624`): bucket starts at
  `tf_weapon_criticals_bucket_default` (300), DEPOSITS base damage on
  EVERY crit check (every swing, hit or whiff), spends
  `damage×3×0.5` (melee) only when the seed rolls crit AND affordable,
  floor `bucket_bottom` (−250), cap 1000. Forced crits on whiffs still
  spend — mirror drifted upward through a whiff-heavy session.
- Fix: simulate exactly in CritHack — reset to the convar default on
  weapon create/respawn, deposit per swing, roll from the FINAL wire
  command number (post-renumber), withdraw on granted crit; charge
  crits (cond survives initiation) bypass deposit+spend entirely
  (`CalcIsAttackCritical` returns before deposit). Availability loops
  seed from the simulated bucket.
- Verify: rig crit assertion passes on hits after whiff streaks;
  `available` in `CRIT_REFILL_STATUS` tracks server affordability.
- Localhost guard nuance (measured): with `correct ≈ 15 ms` (zero ping),
  even an exact plant ages 16 ticks (arrival press+14, record press−2) =
  0.242 s → delta −0.227 s → guard FIRES and discards the plant. Rijin
  never sees this online (latency ≥ ~30 ms pushes delta inside ±0.2 s).
  Fix: plant `recTick + lerp + 4` (age ~12 ticks, delta ≈ −0.166 s) and
  validate against the foe extrapolated to `recTick+4` — the server
  interpolates real records there, so the pose is still server-exact up
  to 4-tick velocity extrapolation error (bots ≪1 hu/tick²). DT-selected
  records need no offset (tick-selection already lands in budget with
  capped spend).

### willArm mirror diverges from the press-site DT arm gate
- Symptom: capture row `bank=9 willArm=0 guard=-1 recTick=sim+14` yet
  swing truth `dt=1` — DT armed anyway; validation ran on the +14 sim
  pose while the server posed the foe at press+4 (partial-burst tick).
- Cause: the arm-truth mirror gated on capped POTENTIAL
  (`m_iDoubletapTicks > 0`, min of TickLimit/bank/choke caps) while the
  press site arms on raw `m_iShiftedTicks > 0`. Any cap binding to 0
  (e.g. TickLimit config) desyncs validation from execution silently.
  Compounding: the mirror was computed AFTER `UpdateInfo`'s early
  return, so windup ticks validated against the PREVIOUS tick's flag.
- Fix: mirror on raw bank + the press gate's ready terms
  (`m_flSmackTime < 0`, `G::CanPrimaryAttack`); early return clears
  `m_bWillArmDT`.
- Rule: any "will X happen" predicate must be a verbatim copy of the
  gating expression at the site that does X, on the same inputs —
  potential caps are for horizons, never for arm truth.
- Related: smack-cmd aim-apply during windup re-evaluates targets from
  lagging live prediction and overwrites the validated aim. Press-
  captured aim (`m_vTruthAim`) owns the smack cmd; warp commits keep
  live re-aim. Dual-trace diagnostics must read wire (packet) angles,
  not pre-Finalize `pCmd` angles.

### Validation trace must run under resolution-time cond (charge cancel)
- Symptom: client trace hits at 113.9 hu (frac 0.89), server deals zero
  damage on a charging press.
- Cause: `MeleeGameSwingTrace` posed the local player with press-time
  cond; the game's `DoSwingTrace` reads `GetSwingRange()` internally —
  128 while charging. But swing initiation cancels the charge server-side
  (`PrimaryAttack` → `EndClassSpecialSkill`, unless
  `attack_not_cancel_charge`), so the smack resolves at BASE range.
- Fix: `bClearChargeCond` on the trace helpers clears
  `TF_COND_SHIELD_CHARGE` (both cond words, save/restore) during CanHit
  validation + swing-truth traces when charging && shield cancels &&
  not warp-solving (warp plans re-initiate charge after the press, cond
  legitimately alive at smack).
- Rule (user): validate with the swing trace that resolves melee, under
  the state that exists at resolution — never press-time state.

### Builds are slow / errors surface late
- Cause: pure GitLab base has no PCH adoption — every TU pays full SDK header
  parse (full rebuild took 37 min vs ~10 expected), and recovery batches
  compiled alphabetically, so melee errors surfaced last.
- Fix: transplant PCH adoption (`Unibox/pch.h`, `pch.cpp` Create item,
  `PchAdoption.props` import generated by fast-build; adopt a few files per
  build). Order TUs AB-style in `fast-build.ps1` (`Get-TuSortKey`): tier 0
  critical core first (Core, Hooks, SDK, EnginePrediction, Createmove,
  pch.cpp — breakage there crashes/destabilizes, debug it first), tier 1
  melee/RC cluster, tier 2 dependents, tier 3 rest; within a tier smallest
  file first (fastest objects fail fastest). The vcxproj `ClCompile` item
  order mirrors the same key for the single-MSBuild final path. Adaptive:
  `Invoke-MsBuild` parses its log on failure and records erroring TUs in
  `fast-recovery/failed-tus.txt`, cleared after a verified success. Priority:
  freshly-modified TUs (mtime > last DLL) FIRST (newest information), then
  learned failures, then tiers. (Script batches/PCH adoption use the full
  adaptive key; the vcxproj final path is static tier+size.)
- Verify: first recovery batch contains the melee TUs; per-file times drop to
  ~9 s once a TU is on the PCH.
- Debug info is opt-in: at `/Od` the frontend+PDB writes dominate, not
  codegen. `fast-build.ps1` passes `DebugInformationFormat=None` +
  `GenerateDebugInformation=false` by default; pass `-DebugInfo` only when a
  crash actively needs symbols. (Check effective flags in
  `build\x64\Release\Unibox.tlog\CL.command.1.tlog` — project files lie,
  tlog doesn't. `/Od` here comes from the absent `<Optimization>` element,
  not a `UniboxFastDev` property.)

### `-RestoreLastGood` destroys the current branch's cache / rerun blocked
- Cause chain: last-good backup saved ONLY on success, single unscoped slot.
  A failed FINAL build (compile error) with complete current tracking still
  blocked plain reruns (marker throw + recovery fingerprint checkpoint), so
  the only sanctioned way past was `-RestoreLastGood` — which reverted the
  tlog a whole generation (280/285 fresh objects back into recompile).
- Fix in `fast-build.ps1`: backups branch-scoped
  (`tracking-last-good.<branch>.zip`, cross-branch restore refused); marker
  throw fires only on explicit `-RecoverTracking`; batches-complete
  checkpoint clears instead of fingerprint-throwing; restore candidates
  prefer the newest meta-validated (branch+fingerprint sidecar)
  `tracking-prebuild-*.zip` snapshot — taken seconds before every final
  build, current-branch by construction. Anticipate compile failure: the
  prebuild snapshot is the backup, not the last success.
- Verify: after a failed final build, a plain `-AllowWide` rerun compiles
  only the failed/changed TUs.
- Sealed-tlog layer (added after losing a 37-min build to a kill + restore):
  `Seal-Tlog` copies the verified tlog to `tlog-sealed/` with branch+
  fingerprint meta — before every final build, on final-build failure
  (captures partial progress), and forced after success. A restored backup
  generation sets `tlog-foreign.flag` so it can never overwrite a good seal
  until a successful build re-earns it. On rerun, auto-heal detects a torn
  live tlog and restores the sealed copy (same branch only) with zero flags.
  Rule: progress is sealed at every step; a kill costs at most the TUs
  changed since the last seal — never the cache.
- Sealed tlog ≠ object cache: seals are prebuild/post-success snapshots, so a
  hard kill mid-build still loses that build's unsealed compiles (objects
  remain on disk, but MSBuild's tlog records are torn and it recompiles).
  The real cache is content-addressed (sccache keyed by input hash):
  kill-proof and branch-switch-proof. Needs `/MP` off + MSBuild `/m` across
  TUs instead (sccache can't wrap MP workers), best with debug info off.

### Injected build doesn't load / one sig null after TF2 update
- Cause: patterns rot every update. Scan ALL patterns in `Signatures.h`
  against the **x64** binaries on disk (`tf\bin\x64\client.dll`,
  `bin\x64\engine.dll`) — the 32-bit copies in `tf\bin` root give 413/416
  phantom misses. Handle `??` wildcard tokens in scanners.
- Fix only the misses (2026-12 update: `CMapLoadHelper` prologue changed;
  multi-DLL shader pattern is a scanner artifact, not a miss). Verify each
  new pattern hits exactly once in the new binary before building.
- Loaded-process mismatch: a running TF2 keeps the binaries it started with;
  new patterns won't match in-process until restart. In-process loader output
  names failed sigs — fix patterns against the loaded module's bytes.

### RC mechanics (the numbers that must stay consistent)
- Press is written to `cmd[T-14]`; aim + record `tick_count` go on `cmd[T]`;
  `resolve = cmd + 14`. Authority: `SmackResolveCommands()` = 13 (delay),
  `ResolveCommands()` = 14 (press→smack distance, strict `>` at
  `tf_weaponbase_melee.cpp:382`).
- `PacketTiming::MaxHeld()` = `sv_maxusrcmdprocessticks - 1` = 23 by default
  (not 14; 14 is the stamp offset). Primer depth 22, stamp at held ≥ 14.
- ONLY the attack bit (and crit seed/command number) may be written into
  backdated commands. Movement is never re-simulated — you delay packets,
  you don't live in that past locally. Button-only patch ⇒ no forced
  re-prediction of the choke.
- Lagcomp timestamps must snap to integer ticks (`TIME_TO_TICKS`) before
  stamping `cmd->tick_count`; float times are rejected by the server clamp.
- `PlantAttackTick` plants record tick + `TIME_TO_TICKS(GetFakeInterp())`
  (default fake interp 0.015 = 1 tick).

### Server crit roll details (why seed-only stamps failed)
- Server recomputes `random_seed = MD5_PseudoRandom(command_number)` on
  receipt (`game/shared/usercmd.cpp:280`). Seed field alone never crits.
- No-reseed guard: if candidate seed == weapon's current seed, server skips
  reseeding and the roll diverges. Never reuse the same seed twice in a row
  either (server current becomes seed^mask).
- Bucket: `m_flCritTokenBucket` is neither networked nor prediction-copied.
  Mirror the server transaction on the client weapon at stamp: deposit
  damage, then withdraw melee crit cost iff the written seed rolls crit at
  the 1.0× bound (exact roll test; crits at any server multiplier) and the
  bucket affords it — same order as the server helper, including the
  found==press case.

### Crit forcing truth table (not unconditional)
- Requires: bucket affords (`m_iAvailableCrits > 0`, not crit-banned), enemy
  aim target, swing edge (AutoShoot) or AimType on (manual). Renumber via
  CritHack's safe `GetCritCommand` search. AntiCheatCompatibility mode strips
  the attack instead. "Crit effects" toggle defaults OFF (`Vars.h:576`) —
  glow needs it plus `ShouldForceEffects`.
- Persistent crit cond would break forcing (`IsCritBoosted` early-out in
  `CritHack::Run`); the preview cond must stay transient.

### Planner sims diverge from server movement
- Three sims exist, know which one is talking: AutoWarp planner (custom
  `MoveSim.RunTick` reimplementation — approximation), AutoTrickstab (real
  engine `MeleeEngineStep`: SetupMove→ProcessMovement→FinishMove),
  acquisition/primer coasts (cheap 1D models). A plan verified in MoveSim can
  arrive somewhere the server never puts you.
- Rule (user): process movement exclusively for planning warps — walk
  segments on the engine step; charge segment stays custom until an engine
  charge press is verified against the server.
- `MeleeEngineBegin/End` must save/restore `m_nTickBase` (not in the
  prediction copy map) or planning permanently shifts the real tickbase
  (the "in-range warp"). It also restores abs origin/velocity caches, or
  movement feels dragged/sunk.
- Target sim must step to the resolve tick; shrinking it by banked
  doubletap ticks kills the forecast record at full bank.

### Telemetry file grows forever, sessions wipe context
- `combat_telemetry.jsonl` has 66-tick pre/post ring captures per session.
  Cap at 1 MB: keep newest ~512 KB (drop oldest lines from the top).
- **Trim retention was broken in practice (user test session vanished):**
  direction was right (seek to size−keep, read tail) but (a) the seek used
  the in-memory `DiskBytes()` counter, which fallback-path (relative)
  writes also increment — any desync seeks past EOF, reads an empty tail,
  and the rewrite wipes the whole file; failure path blindly reset the
  counter to `kDiskKeep`; (b) `MELEE_DECIDE` logged every tick even with
  no targets, flooding the newest-512KB window in ~25 s so real combat
  rows from minutes earlier dropped as "oldest". Fix: seek from real
  `file_size`, resync counter from the file on every failure/early-out,
  idle DECIDE throttled to 1 Hz, keep raised to 4 MB (trim at 8 MB).
  Verify: play >2 min, unload, combat rows (presses/truths) still present.
- Rig/ops facts: unit-test build = `fast-build.ps1 -UnitTest` (define
  `TRICKSTAB_UNIT_TEST` on 3 files, ~29 s); mode file
  `output\unittest_mode.txt` selects `stab`/`warp`/`dt` (legacy) and
  `ladd-*` (ladder); rig needs the game window focused, teleports to a fixed
  spot on `tr_walkway_rc2`, unloads itself at finish/fail. Diagnostics:
  `output\trickstab_unit_test.txt`, `output\test_setup_diag.txt`,
  `output\test_attempts.txt`.

### Migration/rebase onto a diverged fork goes wrong
- Check ancestry before rebasing: our melee history was grafted onto Amalgam
  (`origin/rei-2`) instead of Unibox — merge-base revealed the wrong base.
  Pure base = `gitlab/master` (jamesfunction), diverged from Gato
  `unibox/master` at `0f21d164`.
- Transplant method that worked: branch from upstream, wholesale-checkout
  feature-owned files from the donor tree, 3-way patch (`git diff
  base..donor -- <shared paths>` + `git apply --3way`) for shared files.
  "Ours/theirs" labels in `--3way` conflicts flip depending on blob source —
  verify each side with `git show <ref>:<path>` before resolving.
- Keep upstream improvements inside shared hunks (e.g. GitLab's
  `SecondaryReadyForDoubletap` gate and `m_iWait` in Ticks; its chams path
  replacing hybrid `ForcedMaterialOverride` batching).
- CRLF trap (bit us): Python `read_text/write_text` universal-newline
  translation turns `\r\n` into `\r\r\n` then blank lines on re-read. Always
  use `newline=""` IO or binary reads/writes for CRLF files, and normalize
  `\r\n`→`\n` only in memory with byte-level writeback.
- New `.cpp` files need explicit `ClCompile` entries in `Unibox.vcxproj`
  (no wildcards). Unit-test define goes in a property-conditioned
  `ClCompile Update` ItemGroup (`TRICKSTAB_UNIT_TEST` on the rig files only).

### ML data pipeline (amalgam workspace, when it comes up)
- `movesim.load_csv_live` is the semantic reference; for speed use
  `ml/csv_cache.py` (pyarrow→columnar npz: cold ~1.8 s/file, warm ~0.15 s/file
  vs ~14.5 s live; verified identical on 619k rows). Never parse text per run.
- Gaps are bridged, forces truncate: missing row = W=0 hole + re-anchor
  (`ANC`); only water/teleport/blast truncate (`VLEN`). Sidecar schema v7:
  `A W GR_GEO JMP DTK ANC P P0 VLEN`. Targets MUST come from the sidecar
  (rollout `POS` is zeroed after the first gap). Anchor velocity =
  `(P[k]-P0[k])/DT`, never `P[k]/DT`.
- Before training: `python ml/preflight_dataset.py` (PASS required) and
  `python ml/audit_training_data.py ml/train_all.txt 6 8` (currently CLEAN).
- Optimizer: Muon (2-D) + aux Adam wins paired overfit tests (`ACC_OPT=muon`).
- Inference budget is hard: 5 ms per 132-tick rollout on the shipped trunk
  (3.3 ms @2 threads). Batch is NOT free (b2=6.3 ms, b16=39 ms) ⇒ capacity
  capped; 66 ticks/5 ms is the realistic tier. Accuracy limit = feature
  information, not model size.
- Origins quantise to 1/8 hu (STV 3-bit fraction); parity floor ~0.06–0.09 hu.
  Air cap is 30 (`tf_gamemovement.cpp`). Fixed tick DT=0.015, no interpolation.
- Heuristics: optimise before brute force (if a step projects ≥15 min and an
  optimisation beats it, write the optimisation first); report real timings;
  engine stays C++/Rust.

### Own-movement start state must come from the server snapshot, not prediction replay
- Symptom: warp presses validate, execution packet-verbatim, same engine
  stepping — server eye still 7–105 hu off the forecast eye.
- Cause: forecast storage initialized from the prediction-REPLAYED entity.
  Prediction replay diverges from the server over the unacked window
  (charge air-accel surface-friction state, cond onset timing): velocity
  off by whole accel steps (ent14: prediction (29.8,49.9) vs server
  (13.2,27.6)), origin off 65–170 hu (ent7/ent10). Own movement is planned,
  not extrapolated — any deviation is a critical bug (user rule).
- Fix: capture the server snapshot at the first `CPrediction_RunSimulation`
  call per tick (full pred-copy buffer + caches: origin/vel/flags/ground/
  surfaceFriction/cond/tickbase/duck, in `MeleeGetServerSnapshot`), restore
  it at forecast init via the game's own transfer (backwards in time), then
  engine-replay the unacked sent cmds with their real ring buttons;
  cond transitions land at weapon-tick boundaries (attack2 edge → charge
  next tick, swing initiation → off next tick). Freshness in SEQ space
  (`seq−ack ≤ 32`, captured ≤16 ticks): tickcount-equality and ack-equality
  guards were sporadic because the capture clock lags Createmove by a
  constant under DT shift and the prediction pass runs after Createmove in
  a frame. Snapshot state at ack is frame-independent server truth.
- Verify: `SNAPSHOT_SEED` at press ticks; capture `sOrg/sVel` == seed end
  (≠ prediction vel); `fcAge=0`.

### Forecast must be fresh at the press tick (no stale plan execution)
- Symptom: press executes a packet plan computed 3 ticks earlier (~34 hu
  start offset at charge speed, ent15 warp; slack was 2.1 hu).
- Cause: UpdateInfo gate `(!SwingPrediction || !simTicks) && !dtTicks`
  skipped the forecast on warp-owned ticks (dtTicks=0); the press block
  reused cached packets/eye/start origin.
- Fix: forecast runs whenever a press is physically possible
  (`CanPrimaryAttack && smackTime<0`); the forecast packets ARE the
  execution plan (packet-verbatim), so freshness is mandatory. The RC
  save-point forecast stays exclusive by contrast — primer opens
  FakeLagBuffer only when a hit inside one windup is physically possible;
  that gate governs choking, not local plan freshness.
- Verify: `fcAge` in `MELEE_TRUTH_CAPTURE` == 0 on every press.

### Engine-step fidelity: doors, CMoveData carry-over, world ground handle
- Doors: `EnginePrediction::Simulate` poses doors around ProcessMovement
  per tick; `MeleeEngineStep` didn't — forecast traces collided with doors
  at live-render state (ent7: forecast eye 87 hu ahead of blocked server
  origin). Mirror Simulate exactly (Pose → SetupMove → Process → Finish →
  RecordPredicted → Restore).
- `m_nOldButtons`: real prediction keeps a persistent CMoveData; storage
  Initialize carried the prediction-era latch into snapshot replay, so
  replay jumps were edge-blocked (`gamemovement.cpp:2407`, ent8 vel_z 0 vs
  actual 259). Seed oldbuttons from the ack cmd's buttons before replay;
  MeleeEngineStep carries it across steps like the engine does.
- World ground handle: worldspawn ground is entindex **0** (valid);
  restore treated `0` as none (`Term()`) → `GetGroundEntity()==NULL`
  blocked replay jumps (`gamemovement.cpp:2395`) and stripped live ground
  after every guarded forecast. Restore on `>= 0` (snapshot restore +
  engine End).
- Diagnostics refuted: `MeleeEngineBegin` never fails at press ticks
  (`FORECAST_NOGUARD` probe, 0 rows) — guard-off was not the seed-skip cause;
  seq-space freshness was.

### Interp sync at the source (fakeInterp must track sent cl_interp)
- Server `lerpTicks = TIME_TO_TICKS(m_fLerpTime)`
  (`player_lagcompensation.cpp:376`) and `m_fLerpTime` follows the sent
  `cl_interp` = `GetWishLerp()`. Ordinary plant uses GetWishLerp ✓, but the
  warp plant + `GetRewindTick` read `GetFakeInterp()`, which only synced on
  player_spawn → pose tick off by (fake−wish) ticks whenever the interp var
  changed per rig phase. Fix: `m_flFakeInterp = flTarget` in `SendLerp`
  where sent interp updates (single source of truth).

### Known-history foe pose (never extrapolate a seen tick)
- Exact pose extrapolated `rec+K` from the chosen record even when a record
  exists at `rec+K` (ent12 warp, K=1, slack 2.6 hu). Fix in CanHit: if a
  record at the pose tick exists in the candidate set, pose from it exactly;
  velocity/accel extrapolation only covers ticks with no record yet
  (user doctrine: extrapolation only for unseen ticks; aligned means 0.0).

## Planned optimizations (after ladder green)

- **AutoWarp during swing cooldown:** today planning refuses while the weapon
  is on cooldown (`m_flNextPrimaryAttack > curtime`). Instead, simulate the
  remaining cooldown ticks at the head of the plan (approach movement runs
  during the wait; shifted/warp ticks also consume cooldown), and press the
  tick it expires if wait + approach + smack fits the packet budget
  (24-tick warp excess). The sequence starts before the swing can legally
  initiate, as long as sufficient ticks are banked.

## Ladder results

(Append per-phase results here as they happen; the matching
`test(ladd-*): ...` commits on `migration/pure-unibox-melee` carry the
same numbers.)

- `ladd-plain` PASS 12/12 (27 s first try; 22 s final-build rerun)
- `ladd-dt` PASS 12/12 (17 s first try; 19 s final-build rerun)
- `ladd-swing` PASS 12/12 (17 s first try; 27 s engine-sim rerun)
- `ladd-rc` FAIL 3/12 (1-D primer forecast armed unstamppable window) →
  engine-step primer → FAIL 1/12 (jump-tick whiff) → PASS 18 s →
  PASS 22 s first-try on engine swing-pred build
- `ladd-rcdt` FAIL 7/12 (jump-tick whiff) → PASS 16 s → PASS 16 s
  first-try on engine swing-pred build
- `ladd-warp` PASS/PASS on early builds; gated builds whiffed on bot turns
  until measured-record stability + continuous re-aim + teleport-abort +
  post-smack-only cooldown spanning → PASS 18 s final build
- `ladd-charge` FAIL 9/12 (phantom forecast pose) → execution re-verify →
  PASS 17 s; teleport-abort build PASS 24 s first try; final build PASS
  17 s (attempt 3, two respawn-ghost whiffs recorded)
- `ladd-charge-angle` PASS 12/12 in 35 s (attempt 2; off-lane +330x
  stationary, bots cross lane, charge must steer under server yaw cap —
  the coverage whose absence let the broken charge sequence pass
  straight-lane `ladd-charge` all night)
- 2026-12-12 packet-verbatim build: `ladd-charge` 1/12 → **6/12** after
  fixing the replay index (press command carries packet 0; Finalize runs
  after the press). Both misses are long charge-reach presses (foe 111-137 hu
  at press, 128 trace, foe left during the 14-tick smack window); charge hits
  at 110-115 hu landed. Weapon was still the Skullcutter (meleeDef=172,
  72 range): stock Bottle is backend-loadout driven and cannot be forced
  client-side — see the loadout entry above.
- 2026-12-12 exactness campaign (each step measured, `ladd-charge`):
  resolution-cond trace → 3/12; DT foe-tick → 4/12; renumber monotonic
  window → 3/12 (ent16 guard); 200 ms guard validation (bank≥15 sim) →
  3/12 (ent8 eyeErr 1.9 ✓); willArm raw-bank mirror → 1/12 (ent11,
  most-failing geometry of the day); brace fix → 1/12 (ent11 err 43 hu
  over 20-tick guard horizon); Rijin exact-rewind → **7/12** (ent3
  guard-sim); spend cap 13 → 1/12 (ent12 exact press, localhost guard
  fired on the plant itself); plant+4 → pending. High run variance is
  first-whiff stopping: kills-before-first-miss ranges 1–7 across runs
  on the same build.
- Legacy `stab` (assist-spec build): 20/20 attempts, 94 s
- Known issue (fixed after warp pass): MoveSim swing prediction assumes
  ground acceleration from the captured state; on random-jump ticks the
  real player is airborne and the predicted press whiffs (~50% first-attempt
  in RC phases). Fix: local-player forecast ticks run `MeleeEngineStep`
  (real ProcessMovement, jump seeded from the current cmd via
  `m_bBunnyHop`); charge ticks stay custom, target sims stay MoveSim
  (engine step is local-player only). Jumps are a robustness requirement,
  not variance to handwave.
- Remaining whiff class: target turns/stops at path end during the smack
  window (target-side future pose wrong). Press gate that SURVIVED bisect:
  velocity+yaw stability holds only (record vs live diverge → hold press).
  A dual-pose TRACE requirement on the ordinary path regressed passes
  (0/4 warp with it, pass without — delayed presses land in worse geometry
  than the presses they replaced). Planner commit gate keeps dual-pose
  traces (there the alternative is spending warp ticks, so refusal is right).

### Forecast engine-step raced at charge speed after cancel (eyeErr ~90)
- Symptom: forecast eye ~60-90 hu from live eye at smack on every press
  class (plain/charge/RC), forecast consistently HIGHER (walkway eye
  z=-384.5 vs live pit eye -452.5) and FARTHER traveled. PKT_FORECAST vs
  PKT_WRITE proved replay bit-identical; sOrg/sVel == live at press
  (x3) proved start state identical. ent4 airborne proof: forecast avg
  483 hu/s vs live 220 from the same start+inputs.
- Root: tick-0 cancel fixed only STORAGE (maxspeed =
  CalculateMaxSpeed(true)=238). Engine-step (MeleeEngineStep ->
  SetupMove) derives maxspeed from the ENTITY cond: still charging
  client-side until prediction processes the press, so wish-speed
  stayed 825 (tf_player_shared.cpp:10422) for all 14 forecast steps.
- Fix: per-step cond pose in the forecast loop: if storage charging
  != entity cond, set/clear both cond words for the step (and write
  storage maxspeed into m_flMaxspeed netvar when canceling), restore
  immediately after. No-op when they agree; warp branch untouched.
- Verify: ent12 dEye z 68 -> 0.8 hu, eyeErr 90 -> 27 (Run-level TRUTH);
  ent4 eyeErr 15.8 server hit. Residual ~15-27 hu = emit timing
  (prev-cmd eye) + foe pose error (next entry class).

### Crit bucket: server resets ONLY in weapon constructor
- Symptom: hit landed NON-CRIT with mirror available=7 (rig assertion
  "CritHack undefined behavior", ladd-plain 1/12). Renumbered seeds
  rolled crit client-side (R<1500) yet server denied.
- Root: mirror reset s_flSimBucket=300 on respawn-alive transitions.
  Server assignment exists ONLY in the base weapon constructor
  (basecombatweapon_shared.cpp:104); respawn re-equips the same entity
  and keeps the drained bucket. Mirror overstated by up to +300.
- Fix: reset keys on weapon pointer change or crit-checks restart
  (pointer reuse), never respawn. CRIT_TXN/CRIT_RESET LogEventNow
  trace added (deposit/roll/withdraw/reset per swing).
- Verify: CRIT_TXN grants (dep 78 / cost 117 Skullcutter) all granted
  server-side; ladd-plain 5/12 twice with zero crit assertions.
  Note: melee server order is deposit -> 15% seed roll ->
  withdraw-if-afforded (NO CanFireRandomCriticalShot in melee path);
  charge crits (NextMeleeCrit) bypass before deposit.

### Exact presses: K=0 (pose foe AT the record, no extrapolation)
- Symptom: ent12-class whiffs with fcHit=1, fcDist 39.6 (slack 32) yet
  server miss; TRUTH foe err 36-44 hu.
- Root: plant K=2 posed foe at record+vel*2 (extrapolation). Foe turns
  inside 2 ticks (bot waypoints) cost up to ~44 hu vs the server's
  interpolated history pose at targettick.
- Fix: K=0. Plant tick_count = rec + lerp + 0 so server targettick ==
  rec and it poses the foe at the record origin itself; validation and
  truth pose = record origin verbatim. Zero extrapolation. Guard age
  14t -> 12t (delta -0.181s -> -0.151s localhost). Rijin-equivalent.
- Verify: ladd-plain 5/12 -> 8/12 (then crit fix) -> PASS 12/12.

### Crit sim: low init for pre-existing weapons + unified stamp booking
- Symptom: non-crit hits with available=7 late in runs (8/12 ent11);
  stamp swings never booked withdraws.
- Roots: (1) mirror init-reset 300 per DLL load while server bucket
  persists drained across reloads (weapon checks=786, constructor-only
  reset); refill never fires because sim thinks available=7.
  (2) RC stamp booked the frozen client NETVAR bucket, not the sim.
  (3) UpdateInfo availability stale: early-return ignored sim changes.
- Fix: init sim=0 when checks>1 (fresh weapon checks<=1 still gets
  convar default) - understatement is safe (snapshot<=1 passes rig
  assertion; refill deposits + player_hurt reconciliation heal it).
  Factored BookSwingTransaction shared by Run() and stamp; stamp
  netvar block deleted. Availability recomputes on sim change.
  player_hurt reconciliation: server grant the sim denied -> force
  withdraw; server denial the sim granted -> clamp sim below cost.
- Verify: ladd-plain PASS 12/12, zero crit assertions after low-init;
  CRIT_TXN trajectory tracks deposits/grants from 0 upward.

### TF2 Dec 24 update breaks loader window gate + 7 sigs
- Symptom: DLL fails to load "timed out waiting for TF2 window" (60 s
  ModulesLoaded gate); modal dialog blocks the game thread - no
  CreateMove, no diag, no telemetry despite LOAD_OK injection.
- Cause: TF2 buildid 27630387 (binaries Dec 24) dropped the
  "- Direct3D 9 - 64 Bit" window-title suffix; SDKPlatform's matcher
  required that exact title and can never match now. Same update
  rotated 5 signature patterns and made 2 more ambiguous (old pattern
  multi-hits: GetEconItemViewByLoadoutSlot x3, InsertAndColorizeText x2).
- Fix: transplant upstream jamesfunction/unibox (GitLab) verbatim:
  8917a3a6 window matcher (window CLASS Valve001, not title) +
  4c7239e5 seven Signatures.h patterns (BoneSetup_CalcBoneAdj,
  CTFPlayerSharedUtils_GetEconItemViewByLoadoutSlot,
  CBaseHudChatLine_InsertAndColorizeText,
  Protobuf_RepeatedStrings_NewElement/Reserve,
  CEconItemSchema_GetAttributeDefinition, CBaseFlex_SetupWeights).
- Verify: full-pattern scan (416 patterns vs x64 binaries) - upstream
  replacements each hit exactly once, old ones 0 or ambiguous; build
  Complete 587.3 s (Signatures.h wave); loader proceeds at menu title.
- Rule (diary): on TF2 update, check gitlab/master FIRST - upstream
  ships same-week sig/matcher fixes; diff Signatures.h names, scan,
  transplant only misses.

### Build speed: fast-dev flags were lost; shareable fast-compile package
- Symptom: 5-TU incremental build 59 s (CL 38 s), Signatures wave 587 s,
  link 12-27 s, script overhead ~3.5 s/build.
- Cause: migrated Unibox.vcxproj has NO fast-dev settings - every TU
  compiled /O2 /Oi /Gy /GL /Zi + PDB; link /LTCG /DEBUG /OPT. The
  script's /p:DebugInformationFormat=None is a no-op (vcxproj uses
  literal metadata). Recovery skips Update-PchAdoption (80 TUs raw
  headers). Script hot paths: Get-FileHash 1.5 s, Test-Tracking 292 x
  5 MB Contains ~330 ms/call, Get-ChildItem header scan 375 ms, git
  spawn, duplicate seals/zips, MSBuild run even on no-op.
- Fix (tracked baddcbd2 + bbc3a331): tools/fast-compile/FastCompile.
  props/.targets imported by root Directory.Build.props/targets:
  PreferredToolArchitecture=x64 (Hostx64 cl), Optimization Disabled
  (/Od), /Oi- /Gy- /GF-, no /GL, DebugInformationFormat None (no
  /Zi), GenerateDebugInformation=false, LinkTimeCodeGeneration=Default
  (no /LTCG), LinkIncremental=true (/INCREMENTAL), /OPT:NOREF/NOICF;
  NDEBUG + /MT kept; opt-out /p:UniboxSlowRelease=true. fast-build.ps1:
  .NET SHA256 + EnumerateFiles fingerprint, HashSet '^'-line tracking
  check, .NET header scan, .git HEAD branch read, Fastest zips,
  Seal-Tlog -Verified, PchAdoption fast-skip, no-op fingerprint fast
  path (skip MSBuild), per-build-only log timing print, dynamic root
  from PSScriptRoot, FASTBUILD_PROFILE=1 phase profile.
  Fresh recovery worktree: recovery skips PCH adoption - put the PCH
  Update list in root Directory.Build.targets (outside Unibox/ so the
  recovery fingerprint is unchanged).
- Verify: 292-TU wave 587.3 s -> 137.4 s (CL 562.7->128.5, Link
  16.4->3.9); no-op wall 5.8 -> 1.2-1.6 s (fast path); 1-TU edit
  Complete ~4.5 s / wall ~5.1 s; recovery upstream build resumed at
  ~40 TUs/min (was ~8/min); PCH tiny-TU 1.1 s vs non-PCH 5.5 s.
- Remaining ideas: PCH trim (320 MB), sccache (viable now no-PDB;
  needs UseMultiToolTask + no /MP), unity builds, /Bt+, lld-link
  (not installed), Defender exclusion (no AV product registered).

- PCH trim (2026-12-25): removed 17 rarely-needed std headers from
  Unibox/pch.h (chrono/filesystem/format/fstream/future/iomanip/iostream/
  list/queue/random/ranges/set/shared_mutex/sstream/stdexcept/variant);
  PCH 320.7 -> 275.6 MB (-14%), 292-TU wave clean; full-wave CL
  128.5 -> 113.5 s on quiet run (~12%).

- Build governor helper (2026-12-25): tools/fast-compile/FastBuildHelper.cs
  compiled on demand to build\x64\Release\fast-recovery\FastBuildHelper.dll
  (Assembly.LoadFile 30 ms): manifest-cached fingerprint (~60 ms warm vs
  ~520 ms PS), C# tracking validation (seal-post 300->44 ms), in-memory
  zip validation (backup-validate 600->113 ms). No-op wall 1.17 s; 1-TU
  edit Complete 4.5 s under load; script overhead ~1.2 s.
