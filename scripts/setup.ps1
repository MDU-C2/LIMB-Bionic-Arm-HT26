# Majd
param(
    [switch]$Start,
    [switch]$NoLaunch
)

# Windows 10/11: bootstrap without requiring Python, Conda, or admin access.
$ErrorActionPreference = 'Stop'
$repository = Split-Path -Parent $PSScriptRoot
$projectState = Join-Path $repository '.aurora'
# Micromamba's Windows command wrapper requires ASCII command arguments.
# Use a relative script path; Python itself handles the Unicode clone path.
$setupScript = 'scripts/setup_project.py'
$env:PYTHONUTF8 = '1'
$env:PYTHONIOENCODING = 'utf-8'

try {
    Set-Location -LiteralPath $repository
    if ($Start) {
        $runtimeFile = Join-Path $projectState 'runtime.json'
        if (-not (Test-Path -LiteralPath $runtimeFile)) {
            throw 'Run Setup.bat once before using Start.bat.'
        }
        $savedRuntime = Get-Content -LiteralPath $runtimeFile -Raw | ConvertFrom-Json
        $python = Join-Path $savedRuntime.prefix 'python.exe'
        if (-not (Test-Path -LiteralPath $python)) {
            throw 'The project Python is missing. Run Setup.bat to restore it.'
        }
        $env:PATH = (Join-Path $savedRuntime.prefix 'Library/bin') + ';' +
            (Join-Path $savedRuntime.prefix 'Scripts') + ';' + $env:PATH
        $env:AURORA_SETUP_DIRECTORY = Split-Path -Parent $savedRuntime.prefix
        & $python $setupScript --launch
        exit $LASTEXITCODE
    }
    if (-not [Environment]::Is64BitOperatingSystem -or
        $env:PROCESSOR_ARCHITECTURE -eq 'ARM64' -or
        $env:PROCESSOR_ARCHITEW6432 -eq 'ARM64') {
        throw 'This setup requires 64-bit Intel/AMD Windows 10 or 11.'
    }

    # Some native installers cannot open non-ASCII paths, even through junctions.
    # Use a separate cache for each clone under the current user's local data.
    # This requires no admin rights and leaves global Python installs untouched.
    $runtimeRoot = $env:AURORA_RUNTIME_ROOT
    if (-not $runtimeRoot) { $runtimeRoot = Join-Path $env:LOCALAPPDATA 'aurora' }
    if ($runtimeRoot -match '[^\x00-\x7F]|\s' -or -not [IO.Path]::IsPathRooted($runtimeRoot)) {
        throw 'Set AURORA_RUNTIME_ROOT to an absolute writable ASCII path without spaces and retry.'
    }
    $hasher = [Security.Cryptography.SHA256]::Create()
    try {
        $cloneHash = ([BitConverter]::ToString($hasher.ComputeHash([Text.Encoding]::UTF8.GetBytes($repository)))).Replace('-', '').Substring(0, 16)
    }
    finally { $hasher.Dispose() }
    New-Item -ItemType Directory -Path $projectState -Force | Out-Null
    New-Item -ItemType Directory -Path $runtimeRoot -Force | Out-Null
    $stateDirectory = Join-Path $runtimeRoot $cloneHash
    New-Item -ItemType Directory -Path $stateDirectory -Force | Out-Null
    # Pin the manager too: newer cache layouts can exceed Windows path limits.
    $micromamba = Join-Path $stateDirectory 'micromamba-2.3.3.exe'
    $prefix = Join-Path $stateDirectory 'env'
    $environmentFile = Join-Path $stateDirectory 'environment.yml'
    $env:MAMBA_ROOT_PREFIX = Join-Path $stateDirectory 'mamba'
    $env:AURORA_SETUP_DIRECTORY = $stateDirectory

    if (-not (Test-Path -LiteralPath $micromamba)) {
        Write-Host 'Downloading the local Python environment manager...'
        [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
        $download = "$micromamba.download"
        Invoke-WebRequest -UseBasicParsing -Uri 'https://github.com/mamba-org/micromamba-releases/releases/download/2.3.3-0/micromamba-win-64' -OutFile $download
        Move-Item -LiteralPath $download -Destination $micromamba -Force
    }

    Write-Host 'Installing Python and preparing the AURORA environment...'
    Copy-Item -LiteralPath (Join-Path $repository 'environment.yml') -Destination $environmentFile -Force
    $operation = 'create'
    if (Test-Path -LiteralPath (Join-Path $prefix 'conda-meta\history')) { $operation = 'install' }
    & $micromamba --no-rc $operation -y -p $prefix -f $environmentFile
    if ($LASTEXITCODE -ne 0) { throw 'Python environment installation failed.' }

    & $micromamba --no-rc run -p $prefix python $setupScript --install
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    # Keep a working Start.bat configuration if setup fails.
    @{ prefix = $prefix } | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $projectState 'runtime.json') -Encoding UTF8
    if ($NoLaunch) { exit 0 }
    & $micromamba --no-rc run -p $prefix python $setupScript --launch
    exit $LASTEXITCODE
}
catch {
    Write-Host $_.Exception.Message -ForegroundColor Red
    if (-not $Start) { Write-Host 'Setup needs an internet connection and free disk space.' }
    exit 1
}
