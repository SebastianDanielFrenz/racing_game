# Shows Auto's mood events from user://radio_mood_log.csv (written by game/scripts/radio_player.gd).
#   tools\radio_mood_log.ps1               last 40 events
#   tools\radio_mood_log.ps1 -Switches     switches only
#   tools\radio_mood_log.ps1 -Last 200 -AppData D:\other   other APPDATA root (agent runs)
param([int]$Last = 40, [switch]$Switches, [string]$AppData = $env:APPDATA)
$f = Join-Path $AppData "Godot\app_userdata\racing_game R0\radio_mood_log.csv"
if (-not (Test-Path $f)) { Write-Host "no mood log yet: $f"; exit 1 }
$rows = Import-Csv $f
if ($Switches) { $rows = $rows | Where-Object { $_.event -eq 'switch' } }
$rows | Select-Object -Last $Last | Format-Table time, event, mood, candidate, speed_kph, speed_rel, aggression, drift_share, road, limit_kph, night, idle, track -AutoSize
Write-Host "file: $f"
