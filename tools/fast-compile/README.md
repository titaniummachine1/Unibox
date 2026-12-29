# Unibox fast-compile package

Shareable build-speed optimization for this Unibox tree. Everything lives in
this folder; the repo-root `Directory.Build.props` / `Directory.Build.targets`
just import it (MSBuild auto-imports those at the repo root). Measured on the
`migration/pure-unibox-melee` branch, 8 logical CPUs, VS2022 BuildTools 14.44.

## What it does

### MSBuild flags (`FastCompile.props` / `FastCompile.targets`)

| Setting | Effect |
|---|---|
| `PreferredToolArchitecture=x64` | Uses `Hostx64\x64\cl.exe` instead of the default 32-bit host cross compiler `HostX86\x64\cl.exe` (critical with a 320 MB PCH). |
| `Optimization=Disabled` (`/Od`) | No optimizer passes (Release dev policy). |
| `IntrinsicFunctions=false` (`/Oi-`), `FunctionLevelLinking=false` (`/Gy-`), `StringPooling=false` (`/GF-`) | Removed codegen/link prep. |
| `WholeProgramOptimization=false` (no `/GL`) | No whole-program analysis. |
| `DebugInformationFormat=None` (no `/Zi`), `GenerateDebugInformation=false` (no `/DEBUG`/PDB) | No PDB writes; MS docs: "if no debug information format is specified, the compiler produces no debugging information, so compilation is faster". |
| `LinkTimeCodeGeneration=Default` (no `/LTCG`) | Removes `LINK : /LTCG specified but no code generation required ...` warning + LTCG link overhead. |
| `LinkIncremental=true` (`/INCREMENTAL` `/ILK`) | Incremental link (needs no `/DEBUG`, no `/LTCG`, no `/OPT:REF/ICF`). |
| `EnableCOMDATFolding=false`, `OptimizeReferences=false` (`/OPT:NOICF /OPT:NOREF`) | Required for incremental link; faster link. |
| `NDEBUG`, `/MT` kept | Release runtime semantics preserved; **never** switch to Debug config (crashes in Amalgam). |

Opt out for a normal optimized Release build: add `/p:UniboxSlowRelease=true`.

### Build governor (`tools/fast-build.ps1`, tracked alongside)

- PCH adoption (`Unibox/pch.h` + `pch.cpp` + generated `Unibox/PchAdoption.props`):
  279 of 292 TUs compile with `/Yu pch.h` (only `NeuralPrediction.cpp`, `bitbuf.cpp`,
  `NetVars.cpp`, `Log.cpp`, `Profiler.cpp`, `.c` files and `pch.cpp` excluded).
  Must be present before the flag change (recovery branch of the script skips
  `Update-PchAdoption`; for a fresh worktree use a root `Directory.Build.targets`
  with the same `<ClCompile Update="..."><PrecompiledHeader>Use</PrecompiledHeader>...` rule).
- Recovery batches of ≤8 TUs with 8 parallel `cl` (`MultiProcessorCompilation`).
- TU ordering tiers (freshly modified → learned failures → core/sdk/pch →
  melee cluster → other features → rest, smallest first).
- Script hot-path optimizations (measured profile on a no-op):
  - `.NET` streaming SHA256 fingerprint (same hash as `Get-FileHash`): 1.5 s → 0.22 s.
  - Fingerprint file enumeration via `Directory.EnumerateFiles` + extension filter: ~460 ms → ~30 ms.
  - `Test-Tracking`: `^`-prefixed source lines of `CL.command.1.tlog` into a
    `HashSet` (was 292 × 5 MB substring scans ≈ 330 ms per call, called ~4×/build).
  - Header blast-radius scan via .NET enumeration: ~375 ms → ~30 ms.
  - Branch name read from `.git`/HEAD directly instead of spawning `git.exe`.
  - `ZipFile.CreateFromDirectory(..., Fastest)` for tracking snapshots.
  - `Seal-Tlog -Verified` skips the duplicate `Test-Tracking` pass.
  - Fast path: fingerprint (`Unibox/**` + root `Directory.Build.*` + targets + sln)
    unchanged vs `last-success.json` and full `Test-Tracking` ok → skip MSBuild
    entirely and print `Up to date`.
  - `-Profile` env var: `FASTBUILD_PROFILE=1` prints a per-phase millisecond table.
  - Plain-text success marker (`last-success.txt`: `fingerprint|dllTicks|variant`)
    read/written with `[IO.File]` (no `Get-Content`/`ConvertFrom-Json`/`Get-Item`);
    top path setup + `.git`/HEAD branch slug use pure .NET (`Path.Combine`/
    `IO.File.Exists`/`ReadAllText`) — avoids ~200 ms PowerShell cmdlet cold start.
  - **Compiled hot-path helper** (`tools/fast-compile/FastBuildHelper.cs`):
    compiled on first use / source change into
    `build\x64\Release\fast-recovery\FastBuildHelper.dll` and loaded with
    `Assembly.LoadFile` (~30 ms). Provides manifest-cached fingerprint
    (per-file SHA256 reused when size+mtime match → warm ~60 ms vs ~520 ms PS),
    tracking validation (292 items in C# vs PowerShell Test-Path/Get-Item loops
    → `seal-post` 300 ms → 44 ms), and in-memory zip validation
    (`backup-validate` 600 ms → 113 ms). Falls back to pure PowerShell if the
    helper cannot load.

## Measured results (same machine)

| Build | Before | After |
|---|---|---|
| 292-TU full wave (first build after flag change) | 587.3 s (CL 562.7 s, Link 16.4 s) | 162.7 s (CL 147.6 s, Link 6.4 s) → after x64 host 137.4 s (CL 128.5 s) |
| No-op build wall | 5.8 s | 1.17–1.26 s (fast path + compiled helper + text marker; MSBuild skipped) |
| No-op through MSBuild (no fast path) | 5.2 s Complete | 3.2-3.5 s Complete (MSBuild eval alone ~1.7-2.2 s) |
| 1-TU edit build | ~10.7 s Complete | 4.5 s Complete / 5.3 s wall (was ~6.9-7.6 s before helper; load-dependent) |
| Script overhead per build | ~3.5 s | ~1.2 s (preflight 110 ms, branch/JIT 200 ms cold, helper 34 ms, fastpath 290 ms, seals 100 ms, snapshot 145 ms, backup 180 ms) |
| Link step | 12-27 s | 3.9 s full, 1.4-1.7 s incremental |

Compile rate in recovery: ~8 TUs/min cold (no PCH during `-RecoverTracking`) →
~40 TUs/min with PCH adoption + x64 host.

## Using it in another clone / branch

1. Copy this `tools/fast-compile/` folder into the checkout.
2. Copy the repo-root `Directory.Build.props` and `Directory.Build.targets`
   (they simply `<Import>` the two files here), or run `enable.ps1` from the
   repo root.
3. Ensure `Unibox/pch.h`, `Unibox/pch.cpp`, the `pch.cpp` ClCompile entry and
   the `PchAdoption.props` import exist in `Unibox.vcxproj`.
4. Restore NuGet package `boost.1.87.0` into `packages/` if missing.
5. Build: `powershell -NoProfile -ExecutionPolicy Bypass -File tools\fast-build.ps1`.

## PCH trim (applied)

`Unibox/pch.h` std include block trimmed from ~55 headers to the widely used
core; removed headers the compiler no longer needs pre-parsed per TU: `chrono`,
`filesystem`, `format`, `fstream`, `future`, `iomanip`, `iostream`, `list`,
`queue`, `random`, `ranges`, `set`, `shared_mutex`, `sstream`, `stdexcept`,
`variant` (files that use them include them themselves or get them transitively).
Result: `Uniboxx64Release.pch` **320.7 MB -> 275.6 MB (-14%)**, full 292-TU
wave compiles clean (zero errors), CL wave 128.5 s -> 113.5 s on a quiet
measurement (~12%; later numbers under external CPU load). Every `pch.h` edit
still costs a ~2-minute 292-TU wave — batch such edits.

## Known remaining opportunities (not yet applied)
- **sccache** content-addressed object cache (MSVC support requires
  `UseMultiToolTask=true`, no `/MP`, wrapper `cl.exe`; our no-PDB config makes
  this viable) — big win for clean/branch-switch rebuilds.
- **Unity/jumbo builds** for small stable TU groups (ImGui, hooks, NavBot) —
  removes per-TU PCH validation overhead (~25% in MS blog measurements).
- **`/Bt+`** per-file front/back-end timing if deeper profiling is needed.
- **LLD linker** (`lld-link`) if LLVM tools are installed — not present here.
- Windows Defender exclusion for `build\` and `output\` if AV is enabled.
