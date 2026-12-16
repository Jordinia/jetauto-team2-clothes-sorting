<#
.SYNOPSIS
One-command Team 2 lab launcher: starts mission (auto map -> patrol -> pick -> return & drop at 0,0,0),
opens WSL2 RViz2 + rosbridge relay, and opens the live camera + rejection overlay in your browser.
#>
param(
    [string]$RobotIp = "10.29.174.240",
    [string]$MapName = "arena_dec2",
    [switch]$Deploy,
    [switch]$WaitEnter,
    [switch]$ReturnAfterMap,
    [switch]$StopAfterPick,
    [ValidateSet("basket", "home")]
    [string]$DeliveryMode = "basket",
    [double]$MarkerSize = 0.10,
    [double]$BasketStopDist = 0.75,
    [double]$BasketFrontStop = 0.22,
    [double]$BasketMaxYawDeg = 35.0,
    [double]$BasketExcludeRadius = 0.55,
    [ValidateSet("basket", "low", "full-horiz", "high-basket")]
    [string]$DropPreset = "basket",
    [int]$ExploreTimeout = 120,
    [string]$WristExposure = "auto",
    [switch]$ViewersOnly,
    [switch]$FinishMap,
    [switch]$Stop,
    [switch]$NoBrowser,
    [switch]$NoRviz
)

$ErrorActionPreference = "Stop"
$RepoWin = Split-Path -Parent $MyInvocation.MyCommand.Path
if ($RepoWin -match '^([A-Za-z]):\\(.*)$') {
    $RepoWsl = "/mnt/$($Matches[1].ToLower())/$($Matches[2] -replace '\\', '/')"
} else {
    $RepoWsl = "/mnt/d/JOB/NTU/Projects/Class/Robotics/team2_clothes_sorting"
}
$StreamUrl = "http://${RobotIp}:8080/stream_viewer?topic=/team2_mission/image_result"

function Format-Invariant {
    param([double]$Value)
    return $Value.ToString([System.Globalization.CultureInfo]::InvariantCulture)
}

function Invoke-SshCmd {
    param([string]$RemoteCmd, [switch]$Tty)
    if ($Tty) {
        & ssh -t "jetauto@$RobotIp" $RemoteCmd
    } else {
        & ssh "jetauto@$RobotIp" $RemoteCmd
    }
    if ($LASTEXITCODE -ne 0) {
        throw "SSH command failed (exit $LASTEXITCODE): $RemoteCmd"
    }
}

function Start-RvizWindow {
    $wslScript = @"
source /opt/ros/jazzy/setup.bash
python3 "$RepoWsl/tools/wsl2_slam_rviz2_bridge.py" --ip $RobotIp &
BRIDGE_PID=`$!
trap 'kill `$BRIDGE_PID 2>/dev/null || true' EXIT
rviz2 -d "$RepoWsl/rviz/jetauto_slam_ros2.rviz"
"@ -replace "`r`n", "`n"
    $b64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($wslScript))
    Start-Process powershell -ArgumentList @(
        "-NoExit",
        "-Command",
        "wsl -d Ubuntu-24.04 -- bash -lc 'echo $b64 | base64 -d | bash'"
    ) | Out-Null
    Write-Host "[VIEWER] Launched WSL2 RViz2 + rosbridge relay in a new window."
}

function Start-BrowserWatcher {
    param([switch]$Immediate)
    if ($Immediate) {
        Start-Process $StreamUrl | Out-Null
        Write-Host "[VIEWER] Opened browser stream: $StreamUrl"
        return
    }
    $waitScript = @"
`$deadline = (Get-Date).AddSeconds(90)
while ((Get-Date) -lt `$deadline) {
    try {
        `$c = New-Object System.Net.Sockets.TcpClient
        `$ar = `$c.BeginConnect('$RobotIp', 8080, `$null, `$null)
        if (`$ar.AsyncWaitHandle.WaitOne(500, `$false) -and `$c.Connected) {
            `$c.EndConnect(`$ar)
            `$c.Close()
            Start-Process '$StreamUrl'
            break
        }
        `$c.Close()
    } catch {}
    Start-Sleep -Milliseconds 800
}
"@
    $encoded = [Convert]::ToBase64String([Text.Encoding]::Unicode.GetBytes($waitScript))
    Start-Process powershell -WindowStyle Hidden -ArgumentList @("-NoProfile", "-EncodedCommand", $encoded) | Out-Null
    Write-Host "[VIEWER] Browser will open automatically once :8080 is ready: $StreamUrl"
}

if ($Stop) {
    Invoke-SshCmd "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py stop'"
    exit 0
}

if ($FinishMap) {
    Invoke-SshCmd "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py finish-map $MapName'"
    exit 0
}

if ($ViewersOnly) {
    if (-not $NoRviz) { Start-RvizWindow }
    if (-not $NoBrowser) { Start-BrowserWatcher -Immediate }
    exit 0
}

Write-Host "[1/4] Checking JetAuto devices and stopping factory app..."
Invoke-SshCmd -Tty "sudo systemctl stop start_app_node && echo on | sudo tee /sys/bus/usb/devices/1-2*/power/control >/dev/null && ls -l /dev/rrc /dev/usb_cam /dev/lidar /dev/ttyUSB*"

$masterCheck = & ssh "jetauto@$RobotIp" "zsh -c 'source ~/.zshrc; rosnode list 2>&1'"
if ($LASTEXITCODE -eq 0) {
    Write-Warning "Existing ROS master detected on $RobotIp; close stale roslaunch processes first if startup fails."
}

if ($Deploy) {
    Write-Host "[2/4] Deploying scripts and team2_autonomous_mission to $RobotIp..."
    Push-Location $RepoWin
    try {
        & scp scripts/team2_garment_pick.py scripts/team2_garment_macro_backup.py scripts/team2_manual_arm_wasd.py scripts/team2_return_and_drop_basket.py "jetauto@${RobotIp}:/home/jetauto/team2_ws/scripts/"
        if ($LASTEXITCODE -ne 0) { throw "scp scripts failed" }
        & scp -r team2_autonomous_mission "jetauto@${RobotIp}:/home/jetauto/team2_ws/src/"
        if ($LASTEXITCODE -ne 0) { throw "scp team2_autonomous_mission failed" }
    } finally {
        Pop-Location
    }
    Invoke-SshCmd -Tty "zsh -c 'source ~/.zshrc; sed -i '\''s/\r$//'\'' ~/team2_ws/scripts/*.py ~/team2_ws/src/team2_autonomous_mission/scripts/team2_mission.py && chmod +x ~/team2_ws/scripts/*.py ~/team2_ws/src/team2_autonomous_mission/scripts/team2_mission.py; cd ~/team2_ws && catkin_make && python3 ~/team2_ws/scripts/team2_garment_pick.py --self-check && python3 ~/team2_ws/src/team2_autonomous_mission/scripts/team2_mission.py --self-check'"
} else {
    Write-Host "[2/4] Skipping deploy (pass -Deploy to upload local changes first)."
}

Write-Host "[3/4] Starting laptop viewers (browser video + WSL2 RViz2)..."
if (-not $NoRviz) { Start-RvizWindow }
if (-not $NoBrowser) { Start-BrowserWatcher }

$missionFlags = @(
    "auto", $MapName,
    "--rosbridge",
    "--delivery-mode", $DeliveryMode,
    "--marker-size", (Format-Invariant $MarkerSize),
    "--basket-stop-dist", (Format-Invariant $BasketStopDist),
    "--basket-front-stop", (Format-Invariant $BasketFrontStop),
    "--basket-max-yaw-deg", (Format-Invariant $BasketMaxYawDeg),
    "--basket-exclude-radius", (Format-Invariant $BasketExcludeRadius),
    "--drop-preset", $DropPreset,
    "--wrist-exposure", $WristExposure,
    "--explore-timeout", $ExploreTimeout
)
if ($WaitEnter) { $missionFlags += "--wait-enter" }
if ($ReturnAfterMap) { $missionFlags += "--return-origin" }
if ($StopAfterPick) { $missionFlags += "--stop-after-pick" }
$flagStr = $missionFlags -join " "

Write-Host "[4/4] Launching mission on JetAuto: team2_mission.py $flagStr"
Write-Host "      End mapping early: .\run_lab_demo.ps1 -FinishMap -MapName $MapName"
Write-Host "      Emergency stop   : .\run_lab_demo.ps1 -Stop"
Invoke-SshCmd -Tty "zsh -c 'source ~/.zshrc; source ~/team2_ws/devel/setup.zsh; rosrun team2_autonomous_mission team2_mission.py $flagStr'"
