# Everything the laptop does with the robot, over the USB-C cable (or the robot's Wi-Fi).
#
#   powershell -ExecutionPolicy Bypass -File tools\robot.ps1 check      is this laptop ready, is the robot there, what code is on it
#   ... robot.ps1 open       the setup page on this laptop, through the cable (the laptop keeps its internet)
#   ... robot.ps1 results    copies the newest result of every setup step to setup-results\ and prints it
#   ... robot.ps1 update     builds the code in this folder and installs it
#   ... robot.ps1 install    installs what's already built (needs no internet)
#   ... robot.ps1 fresh      the robot was taken apart: puts the old results away so every step counts as not done
#
# On a Mac do the same with adb by hand, see .claude/skills/robot-setup/SKILL.md
param([Parameter(Position = 0)][ValidateSet("check", "open", "results", "update", "install", "fresh")][string]$Do = "check", [switch]$NoBrowser)
$ErrorActionPreference = "Stop"
$repo = Split-Path -Parent $PSScriptRoot
$app = "com.qualcomm.ftcrobotcontroller"
$data = "/sdcard/FIRST/data"
$apk = "$repo\TeamCode\build\outputs\apk\debug\TeamCode-debug.apk"

function Stop-Here($why) { Write-Host "STOP: $why"; exit 1 }

function Find-Sdk {
    $props = "$repo\local.properties"
    if (Test-Path $props) {
        $line = Get-Content $props | Where-Object { $_ -match '^sdk.dir=' } | Select-Object -First 1
        if ($line) { $dir = ($line -replace '^sdk.dir=', '') -replace '\\\\', '\' -replace '\\:', ':'; if (Test-Path $dir) { return $dir } }
    }
    foreach ($dir in @($env:ANDROID_HOME, "$env:LOCALAPPDATA\Android\Sdk")) {
        if ($dir -and (Test-Path "$dir\platform-tools\adb.exe")) {
            # Gradle needs this file, and a fresh clone doesn't have it
            [IO.File]::WriteAllText($props, "sdk.dir=" + ($dir -replace '\\', '\\' -replace ':', '\:') + "`n")
            return $dir
        }
    }
    return $null
}

function Find-Java {
    foreach ($dir in @($env:JAVA_HOME, "$env:ProgramFiles\Android\Android Studio\jbr", "$env:LOCALAPPDATA\Programs\Android Studio\jbr")) {
        if ($dir -and (Test-Path "$dir\bin\java.exe")) { return $dir }
    }
    return $null
}

$sdk = Find-Sdk
$adb = if ($env:ROBOT_ADB) { $env:ROBOT_ADB } elseif ($sdk) { "$sdk\platform-tools\adb.exe" } else { $null }

# The Control Hub's serial number, or $null. A phone that's plugged in too doesn't count, and the cable beats Wi-Fi.
function Find-Hub {
    $serials = @(& $adb devices | Where-Object { $_ -match '\tdevice\s*$' } | ForEach-Object { ($_ -split "\t")[0] })
    if (-not $serials) {
        & $adb connect 192.168.43.1:5555 | Out-Null
        $serials = @(& $adb devices | Where-Object { $_ -match '\tdevice\s*$' } | ForEach-Object { ($_ -split "\t")[0] })
    }
    $hubs = @($serials | Where-Object { "$(& $adb -s $_ shell getprop ro.product.model)" -match 'Control Hub' })
    return $hubs | Sort-Object { $_ -match ':' } | Select-Object -First 1
}

function Get-Hub {
    if (-not $adb) { Stop-Here "Android Studio isn't installed (or was never opened). Install it from developer.android.com/studio and open it once." }
    $hub = Find-Hub
    if (-not $hub) { Stop-Here "Can't see the robot. Turn it on, wait 30 seconds, and plug the cable into the Control Hub's USB-C port. If it's plugged in, try another cable: some only charge." }
    return $hub
}

function Get-Commit { Push-Location $repo; try { $c = "$(git rev-parse --short HEAD)"; if (git status --porcelain -- TeamCode) { $c += " + changes" }; return $c } finally { Pop-Location } }

function Install-App {
    if (-not (Test-Path $apk)) { Stop-Here "Nothing built yet. Run: tools\robot.ps1 update" }
    $hub = Get-Hub
    Write-Host "Installing, about 30 seconds..."
    & $adb -s $hub install -r $apk
    if ($LASTEXITCODE -ne 0) { Stop-Here "Install failed." }
    & $adb -s $hub shell "mkdir -p $data; echo '$(Get-Commit)' > $data/installed.txt" | Out-Null
    Restart-App $hub
    Write-Host "Done. The robot app restarted, give it 15 seconds."
}

function Restart-App($hub) {
    & $adb -s $hub shell am force-stop $app | Out-Null
    & $adb -s $hub shell monkey -p $app -c android.intent.category.LAUNCHER 1 | Out-Null
}

switch ($Do) {
    "check" {
        $java = Find-Java
        Write-Host "Android Studio's tools: $(if ($sdk) { 'OK' } else { 'MISSING. Install Android Studio and open it once' })"
        Write-Host "Java:                   $(if ($java) { 'OK' } else { 'MISSING. It comes with Android Studio' })"
        Write-Host "Code in this folder:    $(Get-Commit)"
        if (-not $adb) { exit 1 }
        $hub = Get-Hub
        Write-Host "Robot:                  connected by $(if ($hub -match ':') { 'Wi-Fi' } else { 'cable' })"
        $on = "$(& $adb -s $hub shell "cat $data/installed.txt 2>/dev/null")".Trim()
        Write-Host "Code on the robot:      $(if ($on) { $on } else { 'unknown, run: tools\robot.ps1 update' })"
    }
    "open" {
        $hub = Get-Hub
        foreach ($port in 10158, 12649, 8000, 8080) {
            & $adb -s $hub forward "tcp:$port" "tcp:$port" | Out-Null
            if ($LASTEXITCODE -ne 0) { Stop-Here "Port $port is in use on this laptop. Close the practice page (preview.py) if it's running." }
        }
        $url = "http://127.0.0.1:10158"
        $up = $false
        for ($i = 0; $i -lt 10 -and -not $up; $i++) {
            try { $up = (Invoke-WebRequest -UseBasicParsing -TimeoutSec 3 "$url/api/tuners").StatusCode -eq 200 } catch { Start-Sleep -Seconds 2 }
        }
        if (-not $up) { Stop-Here "The robot is connected but the setup page doesn't answer. Run: tools\robot.ps1 update" }
        Write-Host "Setup page: $url   (works while the cable is in)"
        Write-Host "On a phone: http://192.168.43.1:10158   (on the robot's Wi-Fi, needed for steps that drive)"
        if (-not $NoBrowser) { Start-Process $url }
    }
    "results" {
        $hub = Get-Hub
        $out = "$repo\setup-results"
        New-Item -ItemType Directory -Force $out | Out-Null
        $names = @(& $adb -s $hub shell "ls $data" | ForEach-Object { $_.Trim() } | Where-Object { $_ -match '^Setup_.*_\d{8}_\d{6}\.txt$' })
        if (-not $names) { Stop-Here "No setup step has been run yet." }
        foreach ($step in $names | Group-Object { $_ -replace '_\d{8}_\d{6}\.txt$', '' }) {
            $newest = $step.Group | Sort-Object { ($_ -replace '^.*_(\d{8}_\d{6})\.txt$', '$1') } | Select-Object -Last 1
            & $adb -s $hub pull "$data/$newest" "$out\$newest" | Out-Null
            Write-Host "===== $newest"
            Get-Content "$out\$newest" -Encoding UTF8 | Write-Host
        }
    }
    "update" {
        if (-not $sdk) { Stop-Here "Android Studio isn't installed (or was never opened). Install it from developer.android.com/studio and open it once." }
        $java = Find-Java
        if ($java) { $env:JAVA_HOME = $java }
        Write-Host "Building. The first time takes a few minutes and needs internet..."
        Push-Location $repo
        try { & .\gradlew.bat :TeamCode:assembleDebug -q } finally { Pop-Location }
        if ($LASTEXITCODE -ne 0) { Stop-Here "The code doesn't build, so nothing was installed." }
        Install-App
    }
    "install" { Install-App }
    "fresh" {
        $hub = Get-Hub
        & $adb -s $hub shell "mkdir -p $data/old && mv $data/Setup_*.txt $data/old/ 2>/dev/null; ls $data | grep -c Setup_" | Out-Null
        Restart-App $hub
        Write-Host "Every step counts as not done now. The old results are on the robot in $data/old. Give it 15 seconds."
    }
}
