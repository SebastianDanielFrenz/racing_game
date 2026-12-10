<#
.SYNOPSIS
  Short headless drive that fails on any engine ERROR / SCRIPT ERROR line (catches e.g. "Can't add child 'VehicleAudio'" every frame).
.DESCRIPTION
  Starts the flat world headless (no window) for -Frames frames with an isolated APPDATA, BelowNormal priority, and counts lines starting
  with ERROR or SCRIPT ERROR (also those after a "Godot_...exe :" prefix). Exit 0 = none, 1 = errors (first ones printed), 2 = no Godot.
  Use -GameDir to point at another worktree's game folder.
#>
param([int]$Frames = 600, [string]$GameDir = (Join-Path $PSScriptRoot '..\game'), [string]$AppData = (Join-Path $env:TEMP 'rg_radio_error_check'))
$ErrorActionPreference = 'Continue'
$godot = Get-ChildItem "$env:USERPROFILE\AppData\Local\Microsoft\WinGet\Packages" -Filter 'Godot_v4*console.exe' -Recurse -ErrorAction SilentlyContinue | Select-Object -First 1
if (-not $godot) { Write-Host 'no Godot console exe found'; exit 2 }
New-Item -ItemType Directory -Force $AppData | Out-Null
$env:APPDATA = $AppData
$psi = New-Object System.Diagnostics.ProcessStartInfo
$psi.FileName = $godot.FullName
$psi.Arguments = "--headless --path `"$GameDir`" --quit-after $Frames -- --flat"
$psi.RedirectStandardOutput = $true; $psi.RedirectStandardError = $true; $psi.UseShellExecute = $false
$p = [System.Diagnostics.Process]::Start($psi)
try { $p.PriorityClass = 'BelowNormal' } catch {}
$out = $p.StandardOutput.ReadToEndAsync(); $err = $p.StandardError.ReadToEndAsync()
$p.WaitForExit()
$lines = (($out.Result + "`n" + $err.Result) -split "`r?`n")
$bad = @($lines | Where-Object { $_ -match '^\s*(SCRIPT ERROR|ERROR):' })
Write-Host ("radio_error_check: exit={0} error_lines={1}" -f $p.ExitCode, $bad.Count)
$bad | Select-Object -First 5 | ForEach-Object { Write-Host "  $_" }
if ($bad.Count -gt 0) { exit 1 }
exit 0
