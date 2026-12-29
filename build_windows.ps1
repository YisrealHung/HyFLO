# Builds HyFLO with g++ (MinGW) on Windows, without CMake.
# usage: powershell -ExecutionPolicy Bypass -File build_windows.ps1 [-Debug]
param([switch]$Debug)

$ErrorActionPreference = "Stop"
$root = $PSScriptRoot
$build = Join-Path $root "build"
New-Item -ItemType Directory -Force $build | Out-Null

# 32-bit MinGW defaults to x87 floating point; SSE2 is markedly faster.
$opt = if ($Debug) { "-O0", "-g" } else { "-O2", "-msse2", "-mfpmath=sse", "-march=native" }
$flags = @("-std=c++17", "-Wall", "-Wextra") + $opt + @("-I$root/include", "-I$root/sim")

$lib = Get-ChildItem "$root/src/*.cpp" | ForEach-Object { $_.FullName }
$sim = Get-ChildItem "$root/sim/*.cpp" | ForEach-Object { $_.FullName }
$tests = Get-ChildItem "$root/tests/*.cpp" | ForEach-Object { $_.FullName }

$targets = @(
  @{ name = "hyflo_tests";    src = $lib + $sim + $tests },
  @{ name = "hyflo_sim_eval"; src = $lib + $sim + @("$root/tools/sim_eval.cpp") },
  @{ name = "hyflo_run";      src = $lib + @("$root/tools/run_log.cpp") }
)

foreach ($t in $targets) {
  $out = Join-Path $build ($t.name + ".exe")
  Write-Host "g++ -> $out"
  & g++ @flags @($t.src) -o $out
  if ($LASTEXITCODE -ne 0) { throw "build failed: $($t.name)" }
}
Write-Host "done"
