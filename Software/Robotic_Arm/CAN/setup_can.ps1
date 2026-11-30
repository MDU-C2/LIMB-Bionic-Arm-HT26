[CmdletBinding()]
param(
    [ValidateSet('Orin', 'TestElbow', 'Listen', 'Build', 'Flash', 'Monitor')]
    [string] $Action = 'Orin',

    [ValidatePattern('^(?!-)[\w.@:\[\]-]+$')]
    [string] $Orin = 'bigboyorin@192.168.55.1',

    [switch] $RecoverCan0,

    [ValidateSet('Elbow', 'Shoulder', 'HandMotor', 'HandPressure')]
    [string] $Module = 'Elbow',

    [ValidatePattern('^COM[1-9][0-9]*$')]
    [string] $Port,

    [string] $IdfPath = 'C:\esp\v6.1\esp-idf',

    [string] $IdfToolsPath = 'C:\Espressif'
)

$ErrorActionPreference = 'Stop'

if ($Action -in 'Orin', 'TestElbow', 'Listen') {
    $setupPath = Join-Path $PSScriptRoot 'agx_setup_can.sh'
    $setup = [IO.File]::ReadAllText($setupPath).Replace("`r`n", "`n")

    if ($RecoverCan0) {
        # Recover a controller whose transmit queue stopped after bus-off.
        $recovery = @'
set -eu
dev=c310000.mttcan
device="/sys/bus/platform/devices/$dev"
test "$(readlink -f /sys/class/net/can0/device)" = "$(readlink -f "$device")"
driver=$(readlink -f "$device/driver")
test -w "$driver/unbind" && test -w "$driver/bind" || exit 1
ip link set can0 down
printf '%s\n' "$dev" > "$driver/unbind"
printf '%s\n' "$dev" > "$driver/bind"
test "$(readlink -f /sys/class/net/can0/device)" = "$(readlink -f "$device")"
'@
        $setup = $recovery.Replace("`r`n", "`n") + "`n" + $setup
    }

    $setupPayload = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($setup))
    $remoteCommand = "sudo -v && printf %s $setupPayload | base64 -d | sudo -n sh -s can0 && ip -d -s link show dev can0"

    if ($Action -eq 'TestElbow') {
        $testPath = Join-Path $PSScriptRoot 'test_elbow_can.py'
        $testPayload = [Convert]::ToBase64String([IO.File]::ReadAllBytes($testPath))
        $remoteCommand += " && printf %s $testPayload | base64 -d | python3 - --no-setup"
    } elseif ($Action -eq 'Listen') {
        $remoteCommand += " && exec candump -e -x can0,0:0,#FFFFFFFF"
    }

    # A terminal lets sudo prompt on Orin while the script arrives on stdin.
    & ssh -t $Orin $remoteCommand
    if ($LASTEXITCODE -ne 0) {
        throw "Orin action $Action failed with exit code $LASTEXITCODE. See the SSH output above."
    }
    return
}

if ($RecoverCan0) {
    throw '-RecoverCan0 applies to actions on Orin.'
}
if ($Action -in 'Flash', 'Monitor' -and -not $Port) {
    throw "Specify the ESP serial port with -Port (for example COM10)."
}

$projectName, $target = switch ($Module) {
    'Elbow'        { 'robot_elbow_module', 'esp32c3' }
    'Shoulder'     { 'robot_shoulder_module', 'esp32' }
    'HandMotor'    { 'robot_hand_motor_module', 'esp32c3' }
    'HandPressure' { 'robot_hand_pressure_module', 'esp32c3' }
}

$versionFile = Join-Path $IdfPath 'tools\cmake\version.cmake'
if (-not (Test-Path -LiteralPath $versionFile -PathType Leaf)) {
    throw "ESP-IDF v6.1 was not found at $IdfPath. Use -IdfPath to select its installation directory."
}
$idfVersion = Get-Content -Raw -LiteralPath $versionFile
if ($idfVersion -notmatch 'set\(IDF_VERSION_MAJOR\s+6\)' -or
    $idfVersion -notmatch 'set\(IDF_VERSION_MINOR\s+1\)' -or
    $idfVersion -notmatch 'set\(IDF_VERSION_PATCH\s+0\)') {
    throw "Expected ESP-IDF v6.1 at $IdfPath."
}

$projectPath = Join-Path $PSScriptRoot $projectName
$buildPath = Join-Path $projectPath 'build\can-setup-v6.1'
$buildConfig = Join-Path $buildPath 'sdkconfig'
$sourceConfig = Join-Path $projectPath 'sdkconfig'
if ($Action -eq 'Monitor' -and -not (Test-Path -LiteralPath (Join-Path $buildPath 'project_description.json'))) {
    throw "Build $Module with this script before starting its monitor."
}
if ($Action -in 'Build', 'Flash') {
    New-Item -ItemType Directory -Path $buildPath -Force | Out-Null
    if (Test-Path -LiteralPath $sourceConfig -PathType Leaf) {
        $configTarget = Select-String -LiteralPath $sourceConfig -Pattern '^CONFIG_IDF_TARGET="([^"]+)"' | Select-Object -First 1
        if ($configTarget -and $configTarget.Matches[0].Groups[1].Value -ne $target) {
            throw "The project sdkconfig targets $($configTarget.Matches[0].Groups[1].Value), expected $target for $Module."
        }
        Copy-Item -LiteralPath $sourceConfig -Destination $buildConfig -Force
    }
}

$settings = @{
    CAN_SETUP_IDF = (Resolve-Path -LiteralPath $IdfPath).Path
    CAN_SETUP_PROJECT = $projectPath
    CAN_SETUP_BUILD = $buildPath
    CAN_SETUP_CONFIG = $buildConfig
    CAN_SETUP_TARGET = $target
    CAN_SETUP_PORT = $Port
    IDF_TOOLS_PATH = $IdfToolsPath
    IDF_TARGET = $null
    PYTHONUTF8 = '1'
}
$managedVenv = Join-Path $IdfToolsPath 'tools\python\v6.1\venv'
$settings.IDF_PYTHON_ENV_PATH = $null
if (Test-Path -LiteralPath (Join-Path $managedVenv 'Scripts\python.exe') -PathType Leaf) {
    $settings.IDF_PYTHON_ENV_PATH = $managedVenv
    # ESP-IDF Installation Manager uses this venv without a root-level constraints file.
    if (-not (Test-Path -LiteralPath (Join-Path $IdfToolsPath 'espidf.constraints.v6.1.txt'))) {
        $settings.IDF_PYTHON_CHECK_CONSTRAINTS = 'no'
    }
}

$savedSettings = @{}
try {
    foreach ($name in $settings.Keys) {
        $savedSettings[$name] = [Environment]::GetEnvironmentVariable($name, 'Process')
        [Environment]::SetEnvironmentVariable($name, $settings[$name], 'Process')
    }

    $command = 'call "%CAN_SETUP_IDF%\export.bat" && python "%CAN_SETUP_IDF%\tools\idf.py" --version && python "%CAN_SETUP_IDF%\tools\idf.py" -C "%CAN_SETUP_PROJECT%" -B "%CAN_SETUP_BUILD%" -D "IDF_TARGET=%CAN_SETUP_TARGET%" -D "SDKCONFIG=%CAN_SETUP_CONFIG%"'
    switch ($Action) {
        'Build'   { $command += ' build' }
        'Flash'   { $command += ' -p "%CAN_SETUP_PORT%" flash' }
        'Monitor' { $command += ' -p "%CAN_SETUP_PORT%" monitor' }
    }

    Write-Host "$Action $Module ($target), ESP-IDF v6.1"
    & cmd.exe /d /c $command
    if ($LASTEXITCODE -ne 0) {
        throw "ESP-IDF action $Action failed with exit code $LASTEXITCODE."
    }
} finally {
    foreach ($name in $savedSettings.Keys) {
        [Environment]::SetEnvironmentVariable($name, $savedSettings[$name], 'Process')
    }
}
