# Rebuild v2\v2_robert.dwg: copy of the original DWG + v2 views drawn by AutoCAD's core console.
#   1. python src\draw_v2.py        -> v2\build_v2.lsp (geometry, hatches, dimensions, tech text)
#   2. this script                  -> copies the original, runs the LISP inline (no SECURELOAD change), saves
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$v2 = Join-Path $root 'v2'
python (Join-Path $PSScriptRoot 'draw_v2.py') | Out-Host
Remove-Item (Join-Path $v2 'v2_robert.dxf') -ErrorAction SilentlyContinue
# base drawing: the original (if present) or the existing v2_robert.dwg - the views are erased and redrawn either way
$orig = Join-Path $root 'Ansamblu_Stoian_Alin.dwg'
if (Test-Path $orig) { Copy-Item $orig (Join-Path $v2 'v2_robert.dwg') -Force }
$lsp = Get-Content (Join-Path $v2 'build_v2.lsp') -Raw
[IO.File]::WriteAllText((Join-Path $v2 'build_v2.scr'), $lsp + "`r`n(rc:build)`r`n_.QSAVE`r`n", [Text.Encoding]::ASCII)
$acc = 'C:\Program Files\Autodesk\AutoCAD 2027\accoreconsole.exe'
$log = Join-Path $env:TEMP 'rc_v2_accore.log'
Start-Process $acc -ArgumentList "/i `"$v2\v2_robert.dwg`" /s `"$v2\build_v2.scr`" /l en-US" -NoNewWindow -Wait -RedirectStandardOutput $log
([IO.File]::ReadAllText($log, [Text.Encoding]::Unicode) -split "`n") | Where-Object { $_ -match 'RC:|error' }
Remove-Item (Join-Path $v2 'v2_robert.bak') -ErrorAction SilentlyContinue
