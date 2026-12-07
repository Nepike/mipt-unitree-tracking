<#
.SYNOPSIS
  Runs a script from this repo on the robot's PC2 over ssh, without copying anything to the robot.

.DESCRIPTION
  The script is streamed to `python3 -` on the robot through ssh stdin, so the robot always runs the version
  from your working copy. The robot-side environment (ROS 2 Humble + Unitree cyclonedds workspace, needed by
  unitree_sdk2py) is set up for the run.

  Robot address: -Robot, or the G1_ROBOT environment variable, or unitree@192.168.1.122.

.EXAMPLE
  .\scripts\run_on_robot.ps1 --duration 60
  Tracker, live, 60 s.

.EXAMPLE
  .\scripts\run_on_robot.ps1 --shadow --duration 20
  Tracker computes everything on live robot data but sends nothing.

.EXAMPLE
  .\scripts\run_on_robot.ps1 -Script tools\legs_diag2.py
  Runs a diagnostic tool instead of the tracker.
#>
[CmdletBinding(PositionalBinding = $false)]   # tracker flags like --duration must not bind to -Script/-Robot
param(
    [string]$Script = (Join-Path $PSScriptRoot "..\tracker\red_tracker.py"),
    [string]$Robot = $(if ($env:G1_ROBOT) { $env:G1_ROBOT } else { "unitree@192.168.1.122" }),
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$ScriptArgs
)

if (-not (Test-Path $Script)) {
    Write-Error "Script not found: $Script"
    exit 1
}

# Single quotes: $HOME / $PYTHONPATH must be expanded by the robot's shell, not by PowerShell.
$envSetup = 'source ~/ros2_humble/ros2-linux/setup.bash >/dev/null 2>&1; ' +
            'source ~/unitree_ros2/cyclonedds_ws/install/setup.bash >/dev/null 2>&1; ' +
            'export PYTHONPATH=$HOME/unitree_sdk2_python:$PYTHONPATH; cd /tmp; '
$remote = $envSetup + 'python3 -u - ' + ($ScriptArgs -join ' ')

Write-Host "robot: $Robot | script: $(Split-Path $Script -Leaf) $($ScriptArgs -join ' ')"
Write-Host "stop: any button on the Unitree remote (instant) or Ctrl+C here (robot stops within ~1 s)"
Get-Content -Raw $Script | ssh $Robot $remote
