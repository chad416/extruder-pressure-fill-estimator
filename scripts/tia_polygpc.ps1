<#
  TIA build of the polynomial and matrix controllers on an S7-1517F, headless (no TIA window).
  1. scripts\tia_build.ps1: new project, CPU 6ES7 517-3FP00-0AB0 (S7-1517F-3 PN/DP, FW V2.9,
     order number assumed for the target line), generate FB_PressureRST and FB_PressGPC, compile.
  2. scripts\tia_ob30.ps1: generate plc\tia\PressCtrlParams.scl (the coefficients the pipeline
     wrote) and plc\tia\PressCtrl_OB.scl (method selection with PID_Compact, OB30 at 100 ms).
  Logs: results\tia_compile_polygpc_fb.txt (stage 1), results\tia_compile_polygpc.txt (stage 2).
  Compile only: nothing is downloaded and no PLCSIM runs.

  Usage: powershell -ExecutionPolicy Bypass -File scripts\tia_polygpc.ps1 [-OutDir C:\TIA_xtrude]
#>
param(
    [string]$OutDir = "C:\TIA_xtrude",
    [string]$Cpu = "OrderNumber:6ES7 517-3FP00-0AB0/V2.9"
)
$ErrorActionPreference = "Stop"
$here = $PSScriptRoot
$out1 = & powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $here "tia_build.ps1") `
    -OutDir $OutDir -Cpu $Cpu -Blocks "FB_PressureRST,FB_PressGPC" -Log "results\tia_compile_polygpc_fb.txt"
$out1
$line = $out1 | Where-Object { $_ -like "project: *" } | Select-Object -Last 1
if (-not $line) { throw "stage 1 gave no project path" }
$proj = $line.Substring(9).Trim()
& powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $here "tia_ob30.ps1") `
    -Project $proj -Sources "plc\tia\PressCtrlParams.scl;plc\tia\PressCtrl_OB.scl" -Log "results\tia_compile_polygpc.txt"
