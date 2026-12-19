# Installs the already-built robot app on the Control Hub. Needs no internet, so it works
# while the laptop is on the robot's Wi-Fi. Build first (Android Studio or
# ./gradlew :TeamCode:assembleDebug) while you still have internet.
# Run:  powershell -ExecutionPolicy Bypass -File tools\install-robot.ps1
$ErrorActionPreference = "Stop"
$repo = Split-Path -Parent $PSScriptRoot
$sdk = ((Get-Content "$repo\local.properties" | Where-Object { $_ -match '^sdk.dir=' }) -replace '^sdk.dir=', '') -replace '\\\\', '\' -replace '\\:', ':'
$adb = Join-Path $sdk "platform-tools\adb.exe"
$apk = "$repo\TeamCode\build\outputs\apk\debug\TeamCode-debug.apk"
if (-not (Test-Path $apk)) { throw "No built app at $apk. Build it first." }
$devices = & $adb devices | Select-String "\tdevice$"
if (-not $devices) {
    Write-Host "No hub on USB, trying the robot Wi-Fi (192.168.43.1)..."
    & $adb connect 192.168.43.1:5555 | Write-Host
    Start-Sleep -Seconds 1
    $devices = & $adb devices | Select-String "\tdevice$"
}
if (-not $devices) { throw "Can't see the hub. Join the robot Wi-Fi or plug in USB-C, then run this again." }
Write-Host "Installing (takes ~30 s)..."
& $adb install -r $apk
if ($LASTEXITCODE -ne 0) { throw "Install failed." }
& $adb shell am force-stop com.qualcomm.ftcrobotcontroller
& $adb shell monkey -p com.qualcomm.ftcrobotcontroller -c android.intent.category.LAUNCHER 1 | Out-Null
Write-Host "Done. The robot app restarted. Pick the OpMode on the Driver Station."
