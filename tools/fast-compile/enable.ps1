param([string]$Repo = (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)))
# Install the fast-compile package hooks into a Unibox checkout.
# Usage: powershell -File tools\fast-compile\enable.ps1 [-Repo C:\path\to\repo]
$ErrorActionPreference = 'Stop'
$pkg = Split-Path -Parent $MyInvocation.MyCommand.Path
if (-not (Test-Path (Join-Path $Repo 'Unibox\Unibox.vcxproj'))) { throw "Not a Unibox repo: $Repo" }
$target = Join-Path $Repo 'tools\fast-compile'
if ($target -ne $pkg) {
    New-Item -ItemType Directory -Force -Path $target | Out-Null
    Copy-Item (Join-Path $pkg '*') $target -Recurse -Force
}
@'
<Project xmlns="http://schemas.microsoft.com/developer/msbuild/2003">
  <Import Project="$(MSBuildThisFileDirectory)tools\fast-compile\FastCompile.props" Condition="Exists('$(MSBuildThisFileDirectory)tools\fast-compile\FastCompile.props')" />
</Project>
'@ | Set-Content (Join-Path $Repo 'Directory.Build.props') -Encoding UTF8
@'
<Project xmlns="http://schemas.microsoft.com/developer/msbuild/2003">
  <Import Project="$(MSBuildThisFileDirectory)tools\fast-compile\FastCompile.targets" Condition="Exists('$(MSBuildThisFileDirectory)tools\fast-compile\FastCompile.targets')" />
</Project>
'@ | Set-Content (Join-Path $Repo 'Directory.Build.targets') -Encoding UTF8
Write-Host "fast-compile enabled in $Repo (opt out with /p:UniboxSlowRelease=true)"
