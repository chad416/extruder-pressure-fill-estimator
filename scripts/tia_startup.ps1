<#
  TIA build of the start-up block on an S7-1517F, headless (no TIA window).
  1. scripts\tia_build.ps1: new project, CPU 6ES7 517-3FP00-0AB0 (S7-1517F-3 PN/DP, FW V2.9,
     order number assumed for the target line), generate FB_PressStartup, compile.
  2. scripts\tia_ob30.ps1: generate plc\tia\PressStartup_OB_DB.scl (recipe DB, I/O DB, the
     loop FB with the PID_Compact V2 multi-instance, OB30 at 100 ms) and compile.
  Logs: results\tia_compile_startup_fb.txt (stage 1), results\tia_compile_startup.txt (stage 2).
  Compile only: nothing is downloaded and no PLCSIM runs.

  Usage: powershell -ExecutionPolicy Bypass -File scripts\tia_startup.ps1 [-OutDir C:\TIA_xtrude]
#>
param(
    [string]$OutDir = "C:\TIA_xtrude",
    [string]$Cpu = "OrderNumber:6ES7 517-3FP00-0AB0/V2.9"
)
$ErrorActionPreference = "Stop"
$here = $PSScriptRoot
$out1 = & powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $here "tia_build.ps1") `
    -OutDir $OutDir -Cpu $Cpu -Blocks "FB_PressStartup" -Log "results\tia_compile_startup_fb.txt"
$out1
$line = $out1 | Where-Object { $_ -like "project: *" } | Select-Object -Last 1
if (-not $line) { throw "stage 1 gave no project path" }
$proj = $line.Substring(9).Trim()
& powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $here "tia_ob30.ps1") `
    -Project $proj -Sources "plc\tia\PressStartup_OB_DB.scl" -Log "results\tia_compile_startup.txt"
