# Reverse causality swing — target design and state

Status: hold window (open / retain / one staged press / release / Source-native replay) is
implemented and independent of swing prediction. This file records the law, the corrected
timing, and what is deliberately NOT done.

## Law (structural, not a toggle)

- A command number `<= lastoutgoingcommand` may never be edited. Backdating is only legal
  inside the unsent hold window. Enforced in `PatchVerifiedCmd`, single point.
- The client is never allowed to disagree with the history it sends: a successful patch sets
  `I::Prediction->m_nCommandsPredicted = 0`, so the engine replays the patched commands with
  their own inputs. No private snapshot ring: movement is never rewritten, so Source's own
  replay is the correct one (and the one the engine will do anyway).

## Timing (corrected — this is the number the whole feature hangs on)

`CTFWeaponBaseMelee::PrimaryAttack()` sets `m_flSmackTime = curtime + SmackDelay`
(tf_weaponbase_melee.cpp:324) and `ItemPostFrame` runs `Smack()` only when
`curtime > m_flSmackTime` — **strict** (tf_weaponbase_melee.cpp:382). The server advances
curtime by exactly one `TICK_INTERVAL` per processed command
(player_command.cpp:341 `gpGlobals->curtime = m_nTickBase * TICK_INTERVAL`;
:467 `m_nTickBase++` after each command).

No weapon script overrides `SmackDelay`, so tf_weapon_parse.cpp:96's default `0.2f` applies
(verified by scanning all 118 `scripts/*.txt` in `tf2_misc_dir.vpk`).

    k = 13 commands: curtime = +0.195  -> 0.195 > 0.2 is FALSE
    k = 14 commands: curtime = +0.210  -> 0.210 > 0.2 is TRUE

Therefore:

- `MeleeTiming::SmackResolveCommands()` = `TIME_TO_TICKS(0.2)` = **13** is the delay in
  ticks. It is the simulation horizon, not a command distance.
- `MeleeTiming::ResolveCommands()` = **14** is the distance from the press command to the
  command on which `Smack()` runs. Every command index (stamp offset, hold depth, resolve
  tick) must use this one.
- The repo's own `SDK::IsAttacking` agrees: it flags `TIME_TO_TICKS(m_flSmackTime) ==
  m_nTickBase - 1`, i.e. press tick + 14.

Consequence: the old "13 back" stamp would have placed the press one command too late. The
smack would then run on the first command of the NEXT packet, with live angles and a live
`tick_count` — a whiff by construction, no matter how well `CanHit` validated.

## What the hold is

- `PrimeMeleeHold(need)` opens only on a clean stream (`chokedcommands == 0`) and only on a
  tick where a swing could legally start (`G::CanPrimaryAttack`, smack idle,
  `m_flNextPrimaryAttack <= curtime`). Buffering through cooldown only adds latency to the
  swing that follows.
- Depth is exactly `ResolveCommands()` (14 at 0.2 s), never the capacity
  (`sv_maxusrcmdprocessticks - 1`). Holding longer is pure latency; the user rejected it.
- One command per tick is retained, and each retained command records
  `{sequence, weapon entindex, bCanPrimary}` at creation time.
- A press is never held: if `IN_ATTACK` appears on a tick while no stamp is staged (the
  player's own click, or the aimbot's ordinary press), the window closes and the packet goes
  immediately. That is also the under-buffered fallback — an available swing always wins.
- The hold owns the send decision while open and ALWAYS releases: on depth, on the stamp
  (same tick, `m_iMeleeHoldDepth = 1`), on `MaxHeld()`, or when stale
  (`3 * depth + 30` ticks). It cannot starve the stream.

## The stamp (three rules, two commands)

1. `cmd[T - 14]` — the press command — gets **only** `buttons |= IN_ATTACK` (plus the
   verified-command CRC). `PrimaryAttack()` on it just arms `m_flSmackTime`; it does not
   trace. Do not touch its angles or `tick_count`.
2. `cmd[T]` — the leaving command, the one that is the current CreateMove — carries
   `viewangles = proven aim` (psilent) and `tick_count = record tick`
   (`TIME_TO_TICKS(record.m_flSimTime) + TIME_TO_TICKS(F::Backtrack.GetFakeInterp())`, the
   same convention `PlantAttackTick` uses). `Smack()` → `DoSwingTrace()` →
   `StartLagCompensation()` reads exactly this command's angles and `tick_count`
   (player_lagcompensation.cpp:385-395, `targettick = cmd->tick_count - lerpTicks`, with a
   ±200 ms clamp).
3. `FixMovement(pCmd, original command angles, aim)` uses the angles captured BEFORE any aim
   code wrote to the command. Using the current value is aim→aim and rotates the player's
   wish direction with the aim.

## Eligibility (why a stamp can be refused)

`cmd[T - 14]` only arms `m_flSmackTime` on the server if the player could legally
primary-attack on that command: same melee weapon equipped, cooldown elapsed, no smack in
flight. Those are properties of a past tick, so they are recorded when the command is
retained (`MeleeHoldSlotEligible`), never inferred at stamp time. A refused slot falls back to
an ordinary press on the leaving command with the player's own view — never a proven-record
angle without a press.

## Commit rule

`CanMeleeBufferSwing` returns true only when all of the following hold on the same tick:
toggles on, weapon legal, attack-ready now, the window is at full depth, the backdated slot
is still unsent, and that slot was attack-eligible. Only then does the aimbot run `CanHit`
against `tTarget.m_pRecord` and request the stamp. No real backtrack record → no stamp.
Under-buffered → the ordinary press is allowed to win.

## Movement cost (accepted, bounded)

Retaining 14 commands means the server receives 14 ticks of real movement at release; local
catch-up is the visible forward shift. The swing never rewrites movement, so the server
applies exactly what the player did. Holding less means no backdate path at all; holding more
(the review's `MaxHeld` window) widens the instant-hit window at the cost of more held
movement, which the user explicitly rejected ("exact duration of the swing, no longer").

## Naming

The buffer toggle is **`Fakelag -> Fake lag buffer`** (`Vars::Fakelag::FakeLagBuffer`). It is
named after what actually owns the mechanism: the fakelag (client-side choke) buffer. It is
NOT Backtrack's **`Fake latency`** slider (`Vars::Backtrack::Latency`, milliseconds), which
only spoofs the incoming sequence presentation (`CBacktrack::AdjustPing`) and never holds a
command. Renaming it "Fake latency" was wrong and was reverted; telemetry key is
`fakeLagBuf`.