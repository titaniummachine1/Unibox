param(
    [int]$BatchSize = 8,
    [switch]$RecoverTracking,
    [switch]$RestoreLastGood,
    [switch]$AllowWide,
    [switch]$UnitTest,
    [switch]$DebugInfo
)
$ErrorActionPreference = 'Stop'
$script:ProfSw = [Diagnostics.Stopwatch]::StartNew()
$script:ProfLast = 0
function Prof([string]$label) {
    if (!$env:FASTBUILD_PROFILE) { return }
    $now = $script:ProfSw.ElapsedMilliseconds
    Write-Host ("[prof] {0,-22} {1,5} ms" -f $label, ($now - $script:ProfLast))
    $script:ProfLast = $now
}
Prof 'startup'

# Repo root derived from the script location (tools\fast-build.ps1 -> parent),
# so the toolchain is portable to any clone instead of a hardcoded path.
$root = [IO.Directory]::GetParent($PSScriptRoot).FullName
# -UnitTest builds the in-game trickstab self test into the DLL.
$unitTestArgs = @()
if ($UnitTest.IsPresent) { $unitTestArgs = @('/p:UniboxUnitTest=true') }
$project = [IO.Path]::Combine($root, 'Unibox\Unibox.vcxproj')
$solution = [IO.Path]::Combine($root, 'Unibox.sln')
$targets = [IO.Path]::Combine($root, 'tools\Unibox.FastBuild.targets')
$msbuild = 'C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\MSBuild\Current\Bin\MSBuild.exe'
$build = [IO.Path]::Combine($root, 'build\x64\Release')
$tlog = [IO.Path]::Combine($build, 'Unibox.tlog')
$run = [IO.Path]::Combine($build, 'fast-recovery')
$statePath = [IO.Path]::Combine($run, 'state.json')
# Last-good tracking backups are scoped to the current git branch. Restoring
# a backup written on another branch reverts the tlog a generation and
# forces MSBuild to revalidate/recompile everything it disagrees with,
# destroying the warm cache of the current branch (observed 2026-12-12:
# 280/285 fresh objects thrown back into recompile by a cross-branch restore).
# Fast branch read: parse .git (worktree file or dir) HEAD directly instead
# of spawning git.exe (~150 ms saved per build); fall back to git if unusual.
function Get-BranchSlugFast([string]$repo) {
    try {
        $gitPath = [IO.Path]::Combine($repo, '.git')
        $gitDir = $gitPath
        if ([IO.File]::Exists($gitPath)) {
            $line = [IO.File]::ReadAllText($gitPath).Trim()
            if ($line.StartsWith('gitdir:')) { $gitDir = $line.Substring(7).Trim() }
        }
        if (-not [IO.Path]::IsPathRooted($gitDir)) { $gitDir = [IO.Path]::Combine($repo, $gitDir) }
        $head = [IO.File]::ReadAllText([IO.Path]::Combine($gitDir, 'HEAD')).Trim()
        if ($head.StartsWith('ref: refs/heads/')) { return ($head.Substring(16) -replace '[^A-Za-z0-9._-]', '_') }
        return 'detached'
    } catch { return $null }
}
Prof 'slug-fn'
$script:BranchSlug = Get-BranchSlugFast $root
if ([string]::IsNullOrWhiteSpace($script:BranchSlug)) {
    $script:BranchSlug = ((& git -C $root branch --show-current 2>$null) -replace '[^A-Za-z0-9._-]', '_')
}
if ([string]::IsNullOrWhiteSpace($script:BranchSlug)) { $script:BranchSlug = 'detached' }
Prof 'branch-slug'
$lastGoodName = "tracking-last-good.$($script:BranchSlug).zip"
# Sealed tlog: a verified copy of the tracking dir, immune to torn writes
# from a killed/failed build. Auto-heal restores it on rerun so progress
# is never lost to a mid-build kill or a compile error.
$sealedDir = Join-Path $run 'tlog-sealed'
$sealedMeta = Join-Path $run 'tlog-sealed.meta.json'
$foreignFlag = Join-Path $run 'tlog-foreign.flag'
# Adaptive fail-fast ordering: TUs that errored last build are recorded
# here and jump to the absolute front of the next build's order.
$failListPath = Join-Path $run 'failed-tus.txt'
$dll = Join-Path $root 'output\x64\Release\Uniboxx64Release.dll'
$stop = Join-Path $run 'STOP'
$globalStop = 'C:\gitProjects\STOP_ALL'
$baseArgs = @('/p:Configuration=Release', '/p:Platform=x64', '/p:WholeProgramOptimization=false', '/m:1', '/nologo') + $unitTestArgs
# Debug symbols matter only when actively needed: off by default (full PDB
# writes per TU were a large share of /Od compile time). Pass -DebugInfo
# when a crash actually needs symbols.
if (!$DebugInfo.IsPresent) { $baseArgs += '/p:DebugInformationFormat=None'; $baseArgs += '/p:GenerateDebugInformation=false' }

function Assert-NotStopped {
    if ((Test-Path -LiteralPath $stop) -or (Test-Path -LiteralPath $globalStop)) {
        throw "Stop requested; completed batches are retained in $statePath."
    }
}

function Assert-DllAvailable {
    if (Test-Path -LiteralPath $dll) {
        try {
            $stream = [IO.File]::Open($dll, [IO.FileMode]::Open, [IO.FileAccess]::ReadWrite, [IO.FileShare]::None)
            $stream.Dispose()
        } catch {
            throw "Output DLL is in use or inaccessible: $dll. Unload it before linking."
        }
    }
}

function Get-TuSortKey([string]$path) {
    # AB move ordering for compilation, fail-fast first:
    #  00 = freshly modified since the last successful DLL (just-touched code
    #       carries the newest information; its errors surface first);
    #  01 = learned failures from the previous build (failed-tus.txt);
    #  02 = critical core (Core, Hooks, SDK, EnginePrediction, Createmove,
    #       pch.cpp): breakage there crashes or destabilizes everything;
    #  03 = melee/RC cluster; 04 = dependents; 05 = the rest.
    # Within a group: smallest file first (fastest objects fail fastest).
    if ($null -eq $script:_FailSet) {
        $script:_FailSet = @{}
        if (Test-Path -LiteralPath $failListPath) {
            foreach ($l in @(Get-Content -LiteralPath $failListPath)) {
                if ($l.Trim()) { $script:_FailSet[$l.Trim()] = $true }
            }
        }
    }
    $p = $path.ToLowerInvariant()
    $full = Join-Path $root ('Unibox\' + $path)
    $size = 0
    $fresh = $false
    if (Test-Path -LiteralPath $full) {
        $item = Get-Item -LiteralPath $full
        $size = $item.Length
        if ($null -eq $script:_DllTime) {
            $script:_DllTime = if (Test-Path -LiteralPath $dll) { (Get-Item -LiteralPath $dll).LastWriteTime } else { [datetime]::MinValue }
        }
        if ($script:_DllTime -ne [datetime]::MinValue -and $item.LastWriteTime -gt $script:_DllTime) { $fresh = $true }
    }
    if ($fresh) { return ('00|{0:D10}|{1}' -f $size, $p) }
    if ($script:_FailSet.ContainsKey($path)) { return ('01|{0:D10}|{1}' -f $size, $p) }
    $tier = 5
    if ($p -match '^pch\.cpp$') { $tier = 2 }
    elseif ($p.StartsWith('src\core\') -or $p.StartsWith('src\hooks\') -or $p.StartsWith('src\sdk\') -or $p.Contains('engineprediction') -or $p.Contains('createmove')) { $tier = 2 }
    elseif ($p.Contains('aimbotmelee') -or $p.Contains('packetbuffer') -or $p.Contains('packetmanip') -or $p.Contains('\ticks\') -or $p.Contains('crithack') -or $p.Contains('backtrack')) { $tier = 3 }
    elseif ($p.Contains('features\aimbot') -or $p.Contains('features\visuals') -or $p.Contains('features\misc') -or $p.Contains('features\simulation')) { $tier = 4 }
    return ('{0:D2}|{1:D10}|{2}' -f $tier, $size, $p)
}

function Get-InputFingerprint {
    if ($script:_FingerprintCache) { return $script:_FingerprintCache }
    $uniboxDir = Join-Path $root 'Unibox'
    $extras = @($targets, $msbuild, $solution)
    foreach ($bf in @((Join-Path $root 'Directory.Build.props'), (Join-Path $root 'Directory.Build.targets'))) {
        if (Test-Path -LiteralPath $bf) { $extras += $bf }
    }
    # Compiled helper (manifest-cached): warm ~60 ms vs ~520 ms pure PowerShell.
    if ($script:HelperLoaded) {
        $script:_FingerprintCache = [UniboxFastBuild.FastBuildHelper]::Fingerprint($uniboxDir, [string[]]$extras, (Join-Path $run 'fp-manifest.txt'))
        return $script:_FingerprintCache
    }
    # Raw .NET enumeration (Get-ChildItem -Recurse -Include on Unibox cost
    # ~460 ms; EnumerateFiles + extension filter ~30 ms). Same file set/order.
    $list = New-Object System.Collections.Generic.List[System.IO.FileInfo]
    foreach ($f in [IO.Directory]::EnumerateFiles($uniboxDir, '*', [IO.SearchOption]::AllDirectories)) {
        $ext = [IO.Path]::GetExtension($f).ToLowerInvariant()
        if ($ext -eq '.cpp' -or $ext -eq '.c' -or $ext -eq '.h' -or $ext -eq '.hpp' -or $ext -eq '.inl' -or
            $ext -eq '.vcxproj' -or $ext -eq '.props' -or $ext -eq '.targets') {
            $list.Add([IO.FileInfo]::new($f))
        }
    }
    $files = @($list | Sort-Object FullName)
    $files += Get-Item -LiteralPath $targets, $msbuild, $solution
    # Build-flag files live at the repo root (outside Unibox/): include them so
    # a fast-dev flag change invalidates the fingerprint too.
    foreach ($bf in @((Join-Path $root 'Directory.Build.props'), (Join-Path $root 'Directory.Build.targets'))) {
        if (Test-Path -LiteralPath $bf) { $files += Get-Item -LiteralPath $bf }
    }
    # .NET streaming SHA256 (same hex string as Get-FileHash, ~7x faster:
    # 217 ms vs 1515 ms for the full tree; this runs on every build).
    $sha = [Security.Cryptography.SHA256]::Create()
    try {
        $text = foreach ($file in $files) {
            $fs = [IO.File]::OpenRead($file.FullName)
            try { $hash = [BitConverter]::ToString($sha.ComputeHash($fs)).Replace('-', '') } finally { $fs.Dispose() }
            '{0}|{1}' -f $file.FullName, $hash
        }
        $script:_FingerprintCache = [BitConverter]::ToString($sha.ComputeHash([Text.Encoding]::UTF8.GetBytes(($text -join "`n")))).Replace('-', '')
        return $script:_FingerprintCache
    } finally {
        $sha.Dispose()
    }
}

function Save-State($value) {
    $temp = "$statePath.tmp"
    $bytes = [Text.Encoding]::UTF8.GetBytes(($value | ConvertTo-Json -Compress))
    $file = [IO.File]::Open($temp, [IO.FileMode]::Create, [IO.FileAccess]::Write, [IO.FileShare]::None)
    try { $file.Write($bytes, 0, $bytes.Length); $file.Flush($true) } finally { $file.Dispose() }
    if (Test-Path -LiteralPath $statePath) {
        [IO.File]::Replace($temp, $statePath, "$statePath.previous")
    } else {
        [IO.File]::Move($temp, $statePath)
    }
    $saved = Get-Content -Raw -LiteralPath $statePath | ConvertFrom-Json
    if ($saved.Fingerprint -ne $value.Fingerprint -or $saved.NextIndex -ne $value.NextIndex) {
        throw "Checkpoint verification failed: $statePath"
    }
}

function Invoke-MsBuild([string[]]$arguments, [string]$label) {
    Assert-NotStopped
    $stdout = Join-Path $run "$label.stdout.log"
    $stderr = Join-Path $run "$label.stderr.log"
    $watch = [Diagnostics.Stopwatch]::StartNew()
    $proc = Start-Process -FilePath $msbuild -ArgumentList $arguments -NoNewWindow -PassThru `
        -RedirectStandardOutput $stdout -RedirectStandardError $stderr
    $null = $proc.Handle
    while (!$proc.WaitForExit(1000)) {
        if ((Test-Path -LiteralPath $stop) -or (Test-Path -LiteralPath $globalStop)) {
            & taskkill.exe /T /F /PID $proc.Id | Out-Null
            $proc.WaitForExit()
            throw "Stop requested during $label; this batch will be retried on resume."
        }
    }
    $proc.Refresh()
    $watch.Stop()
    if (Test-Path -LiteralPath $stdout) { Get-Content -LiteralPath $stdout }
    if (Test-Path -LiteralPath $stderr) { Get-Content -LiteralPath $stderr }
    Write-Host ("{0}: exit {1}; {2:N1}s" -f $label, $proc.ExitCode, $watch.Elapsed.TotalSeconds)
    if ($proc.ExitCode -ne 0) {
        try {
            $errFiles = @()
            foreach ($line in [IO.File]::ReadAllLines($stdout)) {
                if ($line -match '^(.+?\.(?:cpp|c))\(\d+,\d+\): error ') {
                    $errFiles += ($matches[1] -replace [regex]::Escape("$root\Unibox\"), '' -replace '/', '\')
                }
            }
            if ($errFiles.Count) {
                $existing = @()
                if (Test-Path -LiteralPath $failListPath) { $existing = @(Get-Content -LiteralPath $failListPath) }
                @($existing + $errFiles | Sort-Object -Unique) | Set-Content -LiteralPath $failListPath -Encoding UTF8
                Write-Host ("Recorded {0} failing TU(s) at front of next build order: {1}" -f $errFiles.Count, ($errFiles -join ', '))
            }
        } catch { }
        throw "MSBuild failed in $label. Progress is preserved; see $stdout and $stderr."
    }
}

function Test-Tracking([switch]$IgnoreMarker, [switch]$SkipObjectCheck, [string]$TlogDir = '') {
    if ([string]::IsNullOrEmpty($TlogDir)) { $TlogDir = $tlog }
    if ($script:HelperLoaded) {
        return [UniboxFastBuild.FastBuildHelper]::TrackingValid($TlogDir, $IgnoreMarker.IsPresent, $SkipObjectCheck.IsPresent)
    }
    if (!$IgnoreMarker -and (Test-Path -LiteralPath (Join-Path $TlogDir 'unsuccessfulbuild'))) { return $false }
    foreach ($name in @('Cl.items.tlog', 'CL.command.1.tlog', 'CL.read.1.tlog', 'CL.write.1.tlog')) {
        $path = Join-Path $TlogDir $name
        if (!(Test-Path -LiteralPath $path) -or (Get-Item -LiteralPath $path).Length -eq 0) { return $false }
    }
    # Source paths are the '^'-prefixed lines of CL.command.1.tlog (one per
    # compiled item; verified 292/292 on this project). HashSet membership is
    # O(1) instead of 292 x 5 MB substring scans (~330 ms -> <10 ms).
    $sourceSet = [Collections.Generic.HashSet[string]]::new()
    foreach ($clLine in [IO.File]::ReadAllLines((Join-Path $TlogDir 'CL.command.1.tlog'))) {
        if ($clLine.Length -gt 1 -and $clLine[0] -eq '^') { [void]$sourceSet.Add($clLine.Substring(1).ToUpperInvariant()) }
    }
    $items = [IO.File]::ReadAllLines((Join-Path $TlogDir 'Cl.items.tlog'))
    if ($items.Count -eq 0) { return $false }
    foreach ($line in $items) {
        $parts = $line -split ';', 2
        # Restore mode (-SkipObjectCheck) only needs well-formed tracking lines: a
        # failed compile deletes/interrupts an object, so requiring it to exist (or
        # the command-log membership) rejected good backups and forced full
        # recoveries. MSBuild rebuilds the touched stale sources after restore.
        # Full validation (normal build gate) still checks existence + commands.
        if ($parts.Count -ne 2 -or
            (!$SkipObjectCheck -and (!(Test-Path -LiteralPath $parts[1]) -or (Get-Item -LiteralPath $parts[1]).Length -eq 0)) -or
            (!$SkipObjectCheck -and !$sourceSet.Contains($parts[0].ToUpperInvariant()))) { return $false }
    }
    return $true
}

function Test-TrackingZip([string]$ZipPath) {
    if ($script:HelperLoaded) {
        return [UniboxFastBuild.FastBuildHelper]::TrackingZipValid($ZipPath)
    }
    # Validate a tracking zip IN MEMORY (same contract as Test-Tracking:
    # required entries present/non-empty, every Cl.items.tlog object exists on
    # disk and non-empty, every item source appears in CL.command.1.tlog).
    # Replaces extract-to-disk + Test-Tracking on the extraction (~250 ms).
    Add-Type -AssemblyName System.IO.Compression.FileSystem -ErrorAction SilentlyContinue
    $zip = $null
    try {
        $zip = [IO.Compression.ZipFile]::OpenRead($ZipPath)
        $entries = @{}
        foreach ($e in $zip.Entries) { $entries[$e.FullName.ToLowerInvariant()] = $e }
        foreach ($name in @('cl.items.tlog', 'cl.command.1.tlog', 'cl.read.1.tlog', 'cl.write.1.tlog')) {
            if (!$entries.ContainsKey($name) -or $entries[$name].Length -eq 0) { $zip.Dispose(); return $false }
        }
        $readEntry = {
            param($entry)
            $s = $entry.Open()
            try { $sr = New-Object IO.StreamReader($s); $t = $sr.ReadToEnd(); $sr.Dispose(); return $t } finally { try { $s.Dispose() } catch { } }
        }
        $cmdText = & $readEntry $entries['cl.command.1.tlog']
        $itemsText = & $readEntry $entries['cl.items.tlog']
        $srcSet = [Collections.Generic.HashSet[string]]::new()
        foreach ($clLine in ($cmdText -split "`r?`n")) {
            if ($clLine.Length -gt 1 -and $clLine[0] -eq '^') { [void]$srcSet.Add($clLine.Substring(1).ToUpperInvariant()) }
        }
        $items = @($itemsText -split "`r?`n" | Where-Object { $_ })
        if ($items.Count -eq 0) { $zip.Dispose(); return $false }
        foreach ($line in $items) {
            $parts = $line -split ';', 2
            if ($parts.Count -ne 2 -or !(Test-Path -LiteralPath $parts[1]) -or (Get-Item -LiteralPath $parts[1]).Length -eq 0 -or !$srcSet.Contains($parts[0].ToUpperInvariant())) {
                $zip.Dispose(); return $false
            }
        }
        $zip.Dispose()
        return $true
    } catch {
        if ($zip) { try { $zip.Dispose() } catch { } }
        return $false
    }
}

function Seal-Tlog([switch]$Force, [switch]$Verified) {
    # Seal the current tlog as the last-known-good copy. Non-force seals are
    # skipped while the tlog is flagged foreign (just restored from a backup
    # generation): a foreign tlog must never overwrite a good seal. Post-
    # success seals force, which also clears the foreign flag. -Verified: the
    # caller just ran Test-Tracking on this exact tlog (avoid re-reading 5 MB).
    if (!$Force -and (Test-Path -LiteralPath $foreignFlag)) { return }
    if (!$Verified -and !(Test-Tracking -IgnoreMarker -SkipObjectCheck)) { return }
    if (Test-Path -LiteralPath $sealedDir) { Remove-Item -LiteralPath $sealedDir -Recurse -Force }
    Copy-Item -LiteralPath $tlog -Destination $sealedDir -Recurse
    $meta = [pscustomobject]@{ Branch = $script:BranchSlug; Fingerprint = (Get-InputFingerprint); Time = (Get-Date -Format o) }
    $meta | ConvertTo-Json -Compress | Set-Content -LiteralPath $sealedMeta -Encoding UTF8
    if ($Force -and (Test-Path -LiteralPath $foreignFlag)) { Remove-Item -LiteralPath $foreignFlag -Force }
    Write-Host 'Sealed tlog copy (last-known-good tracking).'
}

function Assert-RecoveryApproved([bool]$NeedsRecovery, [bool]$Approved) {
    if ($NeedsRecovery -and !$Approved) {
        throw 'Build tracking is incomplete or a recovery checkpoint exists. Stopped without recompiling. Inspect the failure and request explicit approval before using -RecoverTracking.'
    }
}

function Assert-HeaderBlastRadius([bool]$AllowWide) {
    # Hard gate: refuse to compile when not-yet-built header changes would
    # force a wide rebuild. Redesign into .cpp-local state or a narrow header
    # instead. Compares header mtimes against the last built DLL, so already-
    # compiled headers never trip it. Skipped entirely on a fresh tree.
    if (!(Test-Path -LiteralPath $dll)) { return }
    $dllTimeUtc = [IO.File]::GetLastWriteTimeUtc($dll)
    # Raw .NET enumeration: Get-ChildItem -Recurse + Where-Object over the src
    # tree cost ~375 ms per build; EnumerateFiles + File timestamp check ~30 ms.
    # Only real .h/.hpp files (folders whose mtime bumped do not count).
    $headersList = New-Object System.Collections.Generic.List[string]
    foreach ($pat in @('*.h', '*.hpp')) {
        foreach ($hf in [IO.Directory]::EnumerateFiles((Join-Path $root 'Unibox\src'), $pat, [IO.SearchOption]::AllDirectories)) {
            if ([IO.File]::GetLastWriteTimeUtc($hf) -gt $dllTimeUtc) { $headersList.Add($hf) }
        }
    }
    $headers = $headersList.ToArray()
    if ($headers.Count -eq 0) { return }
    $affected = @{}
    $headerSet = @{}
    foreach ($h in $headers) { $headerSet[[IO.Path]::GetFileName($h)] = $true }
    # Single pass over all TUs collecting #include basenames (the old loop ran
    # a full-tree Select-String per header: 55 headers x 285 files of IO).
    foreach ($cpp in @(Get-ChildItem -LiteralPath (Join-Path $root 'Unibox\src') -Recurse -File -ErrorAction SilentlyContinue |
        Where-Object { $_.Extension -eq '.cpp' })) {
        foreach ($line in [IO.File]::ReadAllLines($cpp.FullName)) {
            if ($line -match '#include\s*"([^"]+)"' -and $headerSet.ContainsKey([IO.Path]::GetFileName($matches[1]))) {
                $affected[$cpp.FullName] = $true
                break
            }
        }
    }
    if ($affected.Count -le 10) { return }
    $msg = "Header blast radius too large: $($headers.Count) unbuilt header(s) affect $($affected.Count) TUs (limit 10). Redesign .cpp-local or use a narrow header, or pass -AllowWide with explicit approval.`nHeaders:`n"
    $msg += ($headers | ForEach-Object { "  $_" }) -join "`n"
    $sample = @($affected.Keys | Sort-Object | Select-Object -First 15)
    $msg += "`nSample TUs:`n" + (($sample | ForEach-Object { "  $_" }) -join "`n")
    if (!$AllowWide) { throw $msg }
    Write-Host ("WARNING: wide rebuild approved (--allow-wide): {0} headers, {1} TUs." -f $headers.Count, $affected.Count)
}

if ($BatchSize -lt 1 -or $BatchSize -gt 8) { throw 'BatchSize must be between 1 and 8.' }
foreach ($file in @($msbuild, $project, $solution, $targets)) {
    if (!(Test-Path -LiteralPath $file)) { throw "Required file is missing: $file" }
}
Prof 'funcdefs'
if (Get-Process MSBuild, cl, link -ErrorAction SilentlyContinue) {
    throw 'A build process is already running. Check it before starting another build.'
}
Prof 'proc-check'
Assert-HeaderBlastRadius $AllowWide.IsPresent
Prof 'preflight'
New-Item -ItemType Directory -Force -Path $run | Out-Null
# Compiled hot-path helper (tools/fast-compile/FastBuildHelper.cs): compiled to
# the build dir on first use / source change, then loaded via LoadFile (~30 ms).
$script:HelperLoaded = $false
try {
    $helperSrc = Join-Path $root 'tools\fast-compile\FastBuildHelper.cs'
    $helperDll = Join-Path $run 'FastBuildHelper.dll'
    if (Test-Path -LiteralPath $helperSrc) {
        $needBuild = !(Test-Path -LiteralPath $helperDll) -or ([IO.File]::GetLastWriteTimeUtc($helperSrc) -gt [IO.File]::GetLastWriteTimeUtc($helperDll))
        if ($needBuild) {
            Add-Type -TypeDefinition ([IO.File]::ReadAllText($helperSrc)) -ReferencedAssemblies 'System.IO.Compression','System.IO.Compression.FileSystem','System.Core','System.dll' -OutputAssembly $helperDll -ErrorAction Stop
        }
        try { [void][Reflection.Assembly]::LoadFile($helperDll) } catch { }
        $null = [UniboxFastBuild.FastBuildHelper]::TrackingValid('C:\nonexistent-fastbuild-probe', $true, $true)
        $script:HelperLoaded = $true
    }
} catch { $script:HelperLoaded = $false }
Prof 'helper-load'
Assert-NotStopped
Assert-DllAvailable

$totalWatch = [Diagnostics.Stopwatch]::StartNew()
Prof 'pre-setup'
# A plain failed compile leaves the marker with complete tracking. Only an
# explicitly approved -RestoreLastGood may proceed past that; it reverts to the
# verified backup so the rebuild is limited to genuinely stale objects.
if ((Test-Path -LiteralPath (Join-Path $tlog 'unsuccessfulbuild')) -and
    !$RestoreLastGood.IsPresent -and $RecoverTracking.IsPresent -and
    !(Test-Path -LiteralPath $statePath) -and (Test-Tracking -IgnoreMarker)) {
    throw 'The previous build was interrupted or failed, but tracking appears complete. Refusing a needless full recovery: inspect the previous build and any modified objects first.'
}
# Marker + complete tracking + no checkpoint: a previous FINAL build failed
# (e.g. a compile error). Plain reruns proceed incrementally; MSBuild clears
# the marker on success. Blocking plain reruns here forced cross-branch
# restores that destroyed the current branch's cache.
$needsRecovery = (Test-Path -LiteralPath $statePath) -or !(Test-Tracking -SkipObjectCheck -IgnoreMarker)
if ($needsRecovery -and (Test-Path -LiteralPath $statePath)) {
    # Recovery batches already finished (a previous FINAL build failed, not a
    # batch): the checkpoint is spent. Clear it and let the incremental final
    # build handle changed inputs, instead of the fingerprint throw that used
    # to force a cache-destroying cross-generation restore.
    try {
        $existingState = Get-Content -Raw -LiteralPath $statePath | ConvertFrom-Json
        if ([int]$existingState.NextIndex -ge [int]$existingState.Total) {
            Remove-Item -LiteralPath $statePath -Force
            $needsRecovery = !(Test-Tracking -SkipObjectCheck -IgnoreMarker)
            Write-Host 'Recovery batches already complete; proceeding with incremental final build.'
        }
    } catch { }
}
if ($needsRecovery -and !$RecoverTracking.IsPresent -and !$RestoreLastGood.IsPresent -and (Test-Path -LiteralPath $sealedDir) -and (Test-Path -LiteralPath $sealedMeta)) {
    # Auto-heal: the live tlog is torn/missing (killed build) or a checkpoint
    # blocks. The sealed copy is verified current-branch tracking; restoring
    # it makes the rerun a plain incremental with zero flags and zero recompiles
    # beyond genuinely changed inputs.
    try {
        $sealMeta = Get-Content -Raw -LiteralPath $sealedMeta | ConvertFrom-Json
        if ($sealMeta.Branch -eq $script:BranchSlug -and (Test-Tracking -TlogDir $sealedDir -SkipObjectCheck -IgnoreMarker)) {
            Get-ChildItem -LiteralPath $tlog -Force -ErrorAction SilentlyContinue | Remove-Item -Recurse -Force
            Get-ChildItem -LiteralPath $sealedDir -Force | Copy-Item -Destination $tlog -Recurse -Force
            Remove-Item -LiteralPath (Join-Path $tlog 'unsuccessfulbuild') -Force -ErrorAction SilentlyContinue
            if (Test-Path -LiteralPath $statePath) { Remove-Item -LiteralPath $statePath -Force }
            $needsRecovery = !(Test-Tracking -SkipObjectCheck -IgnoreMarker)
            Write-Host ("Auto-healed tlog from sealed copy (branch {0}, sealed {1})." -f $sealMeta.Branch, $sealMeta.Time)
        }
    } catch { }
}
if ($RestoreLastGood.IsPresent -and $RecoverTracking.IsPresent) {
    throw 'Choose one repair: -RestoreLastGood (revert to the verified backup) or -RecoverTracking (full rebuild). Never both.'
}
if ($RestoreLastGood.IsPresent) {
    $lastGood = Join-Path $run $lastGoodName
    if (!(Test-Path -LiteralPath $lastGood)) {
        throw "No verified tracking backup for branch '$($script:BranchSlug)' ($lastGood). Refusing any cross-branch restore: it would revert this branch's tracking a generation and destroy its warm object cache. Run a plain incremental build instead, or request -RecoverTracking explicitly."
    }
    if (!$needsRecovery) {
        throw 'Tracking is already complete; a restore would only force recompiles. Refusing.'
    }
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    $tmpRestore = Join-Path $run 'restore-tmp'
    # Try the newest verified backup first, then the previous generation. A single
    # malformed backup must not force a full recovery while a good older one exists.
    $prevGood = Join-Path $run "tracking-last-good.prev.$($script:BranchSlug).zip"
    # Anticipate compile failure: the prebuild snapshot taken seconds before
    # the last final build is current-branch tracking by construction and at
    # most one build behind. Prefer the newest snapshot whose sidecar matches
    # this branch over the last-good generation (which may predate the branch
    # entirely). Meta-less legacy snapshots are skipped: unknown generation.
    $candidates = @()
    $prebuilds = @(Get-ChildItem -LiteralPath $run -Filter 'tracking-prebuild-*.zip' -ErrorAction SilentlyContinue | Sort-Object LastWriteTime -Descending)
    foreach ($pb in $prebuilds) {
        $metaPath = "$($pb.FullName).meta.json"
        if (!(Test-Path -LiteralPath $metaPath)) { continue }
        try {
            $meta = Get-Content -Raw -LiteralPath $metaPath | ConvertFrom-Json
            if ($meta.Branch -eq $script:BranchSlug) { $candidates += $pb.FullName }
        } catch { }
    }
    $candidates += $lastGood
    if (Test-Path -LiteralPath $prevGood) { $candidates += $prevGood }
    $restoredFrom = $null
    foreach ($cand in $candidates) {
        if (Test-Path -LiteralPath $tmpRestore) { Remove-Item -LiteralPath $tmpRestore -Recurse -Force }
        New-Item -ItemType Directory -Force -Path $tmpRestore | Out-Null
        [IO.Compression.ZipFile]::ExtractToDirectory($cand, $tmpRestore)
        # A build killed mid-compile leaves an empty or missing object. Its source
        # is touched so MSBuild recompiles exactly that file instead of refusing.
        foreach ($line in @(Get-Content -LiteralPath (Join-Path $tmpRestore 'Cl.items.tlog'))) {
            if (-not $line.Trim()) { continue }
            $pair = $line -split ';', 2
            if (!(Test-Path -LiteralPath $pair[1]) -or (Get-Item -LiteralPath $pair[1]).Length -eq 0) {
                if (Test-Path -LiteralPath $pair[0]) { (Get-Item -LiteralPath $pair[0]).LastWriteTime = Get-Date }
                Write-Host ("Interrupted object, its source will recompile: {0}" -f $pair[0])
            }
        }
        if (Test-Tracking -TlogDir $tmpRestore -SkipObjectCheck) { $restoredFrom = $cand; break }
        Write-Host ("Backup malformed, trying previous generation: {0}" -f $cand)
    }
    if (!$restoredFrom) {
        Remove-Item -LiteralPath $tmpRestore -Recurse -Force
        throw 'All verified backups failed validation (items do not resolve to real objects). Refusing to restore: a full recovery (-RecoverTracking) is the only repair.'
    }
    if ($restoredFrom -ne $lastGood) { Write-Host ("Restoring from previous-generation backup: {0}" -f $restoredFrom) }
    Get-ChildItem -LiteralPath $tlog -Force | Remove-Item -Recurse -Force
    Get-ChildItem -LiteralPath $tmpRestore -Force | Move-Item -Destination $tlog -Force
    Remove-Item -LiteralPath $tmpRestore -Recurse -Force
    # This tlog is a restored generation, not lineage of the sealed copy:
    # quarantine it from sealing until a successful build re-earns the seal.
    New-Item -ItemType File -Force -Path $foreignFlag | Out-Null
    Remove-Item -LiteralPath (Join-Path $tlog 'unsuccessfulbuild') -Force -ErrorAction SilentlyContinue
    Remove-Item -LiteralPath $statePath -Force -ErrorAction SilentlyContinue
    Remove-Item -LiteralPath "$statePath.previous" -Force -ErrorAction SilentlyContinue
    Remove-Item -LiteralPath (Join-Path $run 'batch.txt') -Force -ErrorAction SilentlyContinue
    $needsRecovery = (Test-Path -LiteralPath $statePath) -or !(Test-Tracking -SkipObjectCheck -IgnoreMarker)
    if ($needsRecovery) {
        throw 'Restore completed but tracking still fails verification. Inspect before any recovery.'
    }
    Write-Host 'Restored verified tracking backup; proceeding incrementally.'
}
if ($needsRecovery -and !$RecoverTracking.IsPresent -and !$RestoreLastGood.IsPresent -and (Test-Path -LiteralPath (Join-Path $run $lastGoodName))) {
    Write-Host 'A verified read-only tracking backup exists. Re-run with -RestoreLastGood to revert to it instead of a full recovery. Full recovery is only needed when no verified backup exists.'
}
Assert-RecoveryApproved $needsRecovery $RecoverTracking.IsPresent
Prof 'tracking-state'
if ($needsRecovery) {
    $queryArgs = @($project) + $baseArgs + @("/p:SolutionDir=$root\", '-getItem:ClCompile')
    $raw = & $msbuild @queryArgs
    if ($LASTEXITCODE -ne 0) { throw 'Could not evaluate the project compile items.' }
    $json = ($raw -join "`n") | ConvertFrom-Json
    $sources = @($json.Items.ClCompile | Where-Object { $_.ExcludedFromBuild -ne 'true' } |
        ForEach-Object { $_.Identity } | Sort-Object { Get-TuSortKey $_ })
    if ($sources.Count -eq 0 -or @($sources | Select-Object -Unique).Count -ne $sources.Count) {
        throw 'Project compile items are empty or duplicated.'
    }
    $fingerprint = Get-InputFingerprint
    if (Test-Path -LiteralPath $statePath) {
        $state = Get-Content -Raw -LiteralPath $statePath | ConvertFrom-Json
        if ($state.Fingerprint -ne $fingerprint -or $state.Total -ne $sources.Count) {
            throw "Inputs changed since recovery started; preserved checkpoint $statePath requires investigation."
        }
    } else {
        $state = [pscustomobject]@{ Fingerprint = $fingerprint; Total = $sources.Count; NextIndex = 0 }
        Save-State $state
    }
    Write-Host ("Recovering Release dev tracking: {0}/{1} items complete; batches of {2}." -f $state.NextIndex, $state.Total, $BatchSize)
    while ($state.NextIndex -lt $sources.Count) {
        Assert-NotStopped
        if ((Get-InputFingerprint) -ne $fingerprint) {
            throw 'Inputs changed during recovery. Completed batches are preserved; investigate before resuming.'
        }
        $start = [int]$state.NextIndex
        $end = [Math]::Min($start + $BatchSize, $sources.Count)
        $batch = Join-Path $run 'batch.txt'
        $sources[$start..($end - 1)] | Set-Content -LiteralPath $batch -Encoding UTF8
        $args = @($project, '/t:ClCompile') + $baseArgs + @(
            "/p:SolutionDir=$root\",
            "/p:ForceImportAfterCppTargets=$targets",
            "/p:UniboxBatchFile=$batch",
            '/p:ForceRebuild=true',
            '/v:minimal'
        )
        Invoke-MsBuild $args ("batch-{0:D3}-{1:D3}" -f ($start + 1), $end)
        $state.NextIndex = $end
        Save-State $state
        Write-Host ("Saved {0}/{1} compiled items to disk." -f $end, $sources.Count)
    }
    Assert-DllAvailable
    if ((Get-InputFingerprint) -ne $fingerprint) {
        throw 'Inputs changed before final link. Completed batches are preserved.'
    }
}

function Update-PchAdoption([int]$MaxNew = 4) {
    # The precompiled header changes a file's compiler command line, so a file
    # recompiles once when it is switched over. Switching a few files per build
    # means no build is ever a full rebuild. Idempotent once every file is in.
    $props = Join-Path $root 'Unibox\PchAdoption.props'
    $pchHeader = Join-Path $root 'Unibox\pch.h'
    if (!(Test-Path -LiteralPath $pchHeader)) { return 0 }
    $excludeFile = Join-Path $root 'tools\pch-exclude.txt'
    # Fast skip: the generated props is at least as new as every input that
    # can change the eligible ClCompile list (project file, remove list) and
    # bulk adoption (MaxNew >= all) is in effect -> the file already holds the
    # complete list; scanning 292 items + regex filtering costs ~200-400 ms.
    if ($MaxNew -ge 999999 -and (Test-Path -LiteralPath $props)) {
        $propsUtc = [IO.File]::GetLastWriteTimeUtc($props)
        $projUtc = [IO.File]::GetLastWriteTimeUtc($project)
        $exclUtc = if (Test-Path -LiteralPath $excludeFile) { [IO.File]::GetLastWriteTimeUtc($excludeFile) } else { [DateTime]::MinValue }
        if ($propsUtc -ge $projUtc -and $propsUtc -ge $exclUtc) { return 0 }
    }
    # (Feature sources, ImGui and the files already on it adopt the header.)
    # Files that must never use the precompiled header. pch-exclude.txt lists the
    # ones that were already compiled without it (changing them back would force
    # a recompile) and the ones that break with it. Only ever ADD to it, one
    # file per failure.
    $skip = '\.c$|minimp3_impl\.cpp$|\\Log\.cpp$|\\Profiler\.cpp$|NeuralPrediction\.cpp$|^pch\.cpp$'
    $excluded = @()
    if (Test-Path -LiteralPath $excludeFile) {
        $excluded = @(Get-Content -LiteralPath $excludeFile | Where-Object { $_ } | ForEach-Object { $_.ToLowerInvariant() })
    }
    $eligible = @([regex]::Matches([IO.File]::ReadAllText($project), '<ClCompile Include="([^"]+)"') |
        ForEach-Object { $_.Groups[1].Value } | Where-Object { $_ -notmatch $skip -and $excluded -notcontains $_.ToLowerInvariant() } | Select-Object -Unique)
    # Ordering only matters when selecting a gradual MaxNew subset; mass
    # adoption (999999) needs no Get-TuSortKey stats over all TUs (~500 ms).
    if ($MaxNew -ge $eligible.Count) { $all = $eligible }
    else { $all = @($eligible | Sort-Object -Property { Get-TuSortKey $_ }) }
    $adopted = @()
    if (Test-Path -LiteralPath $props) {
        $m = [regex]::Match([IO.File]::ReadAllText($props), '<ClCompile Update="([^"]*)"')
        if ($m.Success) { $adopted = @($m.Groups[1].Value -split ';' | Where-Object { $_ }) }
    }
    # A file on the exclusion list is dropped from the adopted list.
    $kept = @($adopted | Where-Object { $_ -notmatch $skip -and $excluded -notcontains $_.ToLowerInvariant() })
    $dropped = $adopted.Count - $kept.Count
    $adopted = $kept
    $adoptedSet = [Collections.Generic.HashSet[string]]::new([StringComparer]::OrdinalIgnoreCase)
    foreach ($a in $adopted) { [void]$adoptedSet.Add($a) }
    $new = New-Object System.Collections.Generic.List[string]
    foreach ($e in $all) {
        if ($adoptedSet.Contains($e)) { continue }
        $new.Add($e)
        if ($new.Count -ge $MaxNew) { break }
    }
    if ($new.Count -eq 0 -and $dropped -eq 0) { return 0 }
    $list = (@($adopted) + @($new) | Sort-Object -Unique) -join ';'
    $text = '<Project xmlns="http://schemas.microsoft.com/developer/msbuild/2003">' + "`r`n" +
        '  <!-- Generated by tools\fast-build.ps1. Do not edit by hand. -->' + "`r`n" +
        '  <ItemGroup>' + "`r`n" +
        '    <ClCompile Update="' + $list + '">' + "`r`n" +
        '      <PrecompiledHeader>Use</PrecompiledHeader>' + "`r`n" +
        '      <PrecompiledHeaderFile>pch.h</PrecompiledHeaderFile>' + "`r`n" +
        '      <ForcedIncludeFiles>pch.h</ForcedIncludeFiles>' + "`r`n" +
        '    </ClCompile>' + "`r`n" +
        '  </ItemGroup>' + "`r`n" +
        '</Project>' + "`r`n"
    [IO.File]::WriteAllText($props, $text, (New-Object Text.UTF8Encoding($false)))
    return $new.Count
}

Assert-DllAvailable
# No-op fast path: when the content fingerprint of every compile input (and
# build-flag files) matches the last successful build, the DLL is unchanged
# since then, the build variant matches, and tracking/objects verify, skip
# MSBuild entirely (~1.7 s eval + ~1.5 s seals/zips on a no-op run).
$variantTag = "unit=$($UnitTest.IsPresent);debug=$($DebugInfo.IsPresent)"
if (!$needsRecovery) {
    # Plain-text marker (fingerprint|dllTicks|variant): ReadAllText + split
    # instead of Get-Content/ConvertFrom-Json/Get-Item cmdlets (~100 ms saved).
    $successPath = [IO.Path]::Combine($run, 'last-success.txt')
    if ([IO.File]::Exists($successPath) -and [IO.File]::Exists($dll)) {
        try {
            $mParts = [IO.File]::ReadAllText($successPath).Trim().Split('|')
            $dllTicks = [IO.File]::GetLastWriteTimeUtc($dll).Ticks
            if ($mParts.Length -ge 3 -and $mParts[0] -eq (Get-InputFingerprint) -and $mParts[1] -eq [string]$dllTicks -and $mParts[2] -eq $variantTag -and (Test-Tracking)) {
                Prof 'fastpath'
                Write-Host ("Up to date: inputs unchanged since last build ({0})" -f $dll)
                exit 0
            }
        } catch { }
    }
}
if (!$needsRecovery) {
    # Parse the SDK hub header ONCE into the PCH and memory-map it in every
    # eligible TU, instead of re-parsing it ~285 times per build. Adopting in
    # bulk costs each file one recompiled pass (the same pass a flag change
    # already forces); gradual adoption just spreads the same cost out while
    # keeping most TUs slow. Files that break under the PCH go on
    # tools\pch-exclude.txt, one entry per failure.
    $adopted = Update-PchAdoption -MaxNew 999999
    if ($adopted -gt 0) {
        Write-Host ("Precompiled header: switched {0} more file(s) over (each recompiles once)." -f $adopted)
    }
    Prof 'pch-adoption'
}
$buildLog = Join-Path $build 'unibox-fast.log'
$finalArgs = @($solution) + $baseArgs + @('/v:minimal', '/fl', "/flp:LogFile=$buildLog;Verbosity=minimal;PerformanceSummary")
if (!$needsRecovery) {
    Seal-Tlog -Verified
    Prof 'seal-pre'
    # Preserve genuine pre-build tracking for diagnosis if MSBuild fails.
    # Never restore it automatically: objects may have changed during the build.
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    $trackingBackup = Join-Path $run ("tracking-prebuild-" + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.zip')
    $backupWatch = [Diagnostics.Stopwatch]::StartNew()
    [IO.Compression.ZipFile]::CreateFromDirectory($tlog, $trackingBackup, [IO.Compression.CompressionLevel]::Fastest, $false)
    $backupWatch.Stop()
    try {
        $meta = [pscustomobject]@{ Branch = $script:BranchSlug; Fingerprint = (Get-InputFingerprint) }
        $meta | ConvertTo-Json -Compress | Set-Content -LiteralPath "$trackingBackup.meta.json" -Encoding UTF8
    } catch { }
    Write-Host ("Pre-build tracking snapshot: {0:N1}s; {1}" -f $backupWatch.Elapsed.TotalSeconds, $trackingBackup)
    Prof 'prebuild-snapshot'
}
try {
    # Only print timing lines from THIS build (the log appends across builds;
    # the old Select-String printed stale lines from every previous run).
    $logLenBefore = if (Test-Path -LiteralPath $buildLog) { (Get-Item -LiteralPath $buildLog).Length } else { 0 }
    Invoke-MsBuild $finalArgs ("final-build-" + (Get-Date -Format 'yyyyMMdd-HHmmss-fff'))
    if (Test-Path -LiteralPath $buildLog) {
        $fsLog = [IO.File]::Open($buildLog, [IO.FileMode]::Open, [IO.FileAccess]::Read, [IO.FileShare]::ReadWrite)
        try {
            if ($logLenBefore -gt 0 -and $fsLog.Length -gt $logLenBefore) {
                [void]$fsLog.Seek($logLenBefore, [IO.SeekOrigin]::Begin)
            } elseif ($logLenBefore -gt 0) {
                [void]$fsLog.Seek(0, [IO.SeekOrigin]::Begin)
            }
            $srLog = New-Object IO.StreamReader($fsLog)
            $newLogText = $srLog.ReadToEnd()
            $srLog.Dispose()
        } finally { $fsLog.Dispose() }
        foreach ($mLine in [regex]::Matches($newLogText, '(?m)^\s*\d+\s+ms\s+(?:CL|Link)\s+\d+\s+calls?\s*$')) {
            Write-Host $mLine.Value.Trim()
        }
    }
} catch {
    # Seal whatever tracking the failed build managed to write: succeeded TUs
    # stay succeeded on the rerun instead of being recompiled from scratch.
    Seal-Tlog
    throw
}
Prof 'msbuild'
if (!(Test-Path -LiteralPath $dll)) { throw "MSBuild succeeded but the DLL is missing: $dll" }
if (!(Test-Tracking)) { throw 'MSBuild succeeded, but tracking is incomplete; checkpoint retained for investigation.' }
if (Test-Path -LiteralPath $failListPath) { Remove-Item -LiteralPath $failListPath -Force }
if (Test-Path -LiteralPath $statePath) { Remove-Item -LiteralPath $statePath }
Seal-Tlog -Force -Verified
Prof 'seal-post'
try {
    # Double cache, second generation: the verified backup is read-only and is
    # replaced only here, after a fully verified successful build - never on
    # failure, never by recovery, never by hand.
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    $lastGood = Join-Path $run $lastGoodName
    $prevGood = Join-Path $run "tracking-last-good.prev.$($script:BranchSlug).zip"
    $tmpZip = Join-Path $run "tracking-last-good.new.$($script:BranchSlug).zip"
    if (Test-Path -LiteralPath $tmpZip) { Remove-Item -LiteralPath $tmpZip -Force }
    [IO.Compression.ZipFile]::CreateFromDirectory($tlog, $tmpZip, [IO.Compression.CompressionLevel]::Fastest, $false)
    # Validate the NEW snapshot before it may replace anything: verify the zip
    # entries in memory (required tlogs, items resolve to real objects, sources
    # present in the command log). A malformed backup must NEVER overwrite a
    # good one - that cascade is what forced a full recovery once.
    $newOk = Test-TrackingZip $tmpZip
    if (!$newOk) {
        Remove-Item -LiteralPath $tmpZip -Force
        Write-Host 'WARNING: new tracking snapshot is malformed; keeping the existing verified backup (no replacement).'
    } else {
        # Keep two generations: rotate the current last-good to prev before the
        # validated new one takes its place, so a single bad build cannot destroy
        # the only good backup.
        if (Test-Path -LiteralPath $lastGood) {
            $dest = Get-Item -LiteralPath $lastGood
            if ($dest.IsReadOnly) { $dest.IsReadOnly = $false }
            if (Test-Path -LiteralPath $prevGood) {
                $old = Get-Item -LiteralPath $prevGood
                if ($old.IsReadOnly) { $old.IsReadOnly = $false }
                Remove-Item -LiteralPath $prevGood -Force
            }
            Move-Item -LiteralPath $lastGood -Destination $prevGood -Force
            (Get-Item -LiteralPath $prevGood).IsReadOnly = $true
        }
        Move-Item -LiteralPath $tmpZip -Destination $lastGood -Force
        (Get-Item -LiteralPath $lastGood).IsReadOnly = $true
        Write-Host ("Verified tracking backed up (read-only, 2 generations): {0}" -f $lastGood)
    }
} catch {
    Write-Host ("WARNING: tracking backup failed (the build itself is complete): {0}" -f $_.Exception.Message)
}
Prof 'backup-validate'
try {
    $dllTicksOut = [IO.File]::GetLastWriteTimeUtc($dll).Ticks
    $markerText = (Get-InputFingerprint) + '|' + [string]$dllTicksOut + '|' + $variantTag
    [IO.File]::WriteAllText([IO.Path]::Combine($run, 'last-success.txt'), $markerText)
} catch { Write-Host ("WARNING: success marker write failed: {0}" -f $_.Exception.Message) }
$totalWatch.Stop()
Write-Host ("Complete: {0:N1}s; {1}" -f $totalWatch.Elapsed.TotalSeconds, $dll)
Get-Item -LiteralPath $dll | Select-Object FullName, Length, LastWriteTime
