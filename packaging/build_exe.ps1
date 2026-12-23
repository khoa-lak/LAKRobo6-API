# One-command build script for LAKRobo6 3D OLP Studio (.exe + optional Inno Setup installer)
param(
    [switch]$SkipVendorDownload,
    [switch]$AllowCDN,
    [switch]$KeepTestData,
    [switch]$SkipInstaller
)

$ErrorActionPreference = "Stop"
$RepoRoot = Resolve-Path (Join-Path $PSScriptRoot "..")
Set-Location $RepoRoot

Write-Host "=== [1/4] Checking Python & PyInstaller ===" -ForegroundColor Cyan
function Test-PythonImports {
    param([string[]]$Modules)
    $ModList = ($Modules | ForEach-Object { "'$_'" }) -join ","
    $Code = "import importlib.util, sys; mods=[$ModList]; missing=[m for m in mods if importlib.util.find_spec(m) is None]; sys.exit(1 if missing else 0)"
    $PrevPref = $ErrorActionPreference
    $ErrorActionPreference = "Continue"
    try {
        & python -c $Code | Out-Null
        return ($LASTEXITCODE -eq 0)
    } finally {
        $ErrorActionPreference = $PrevPref
    }
}

if (-not (Get-Command python -ErrorAction SilentlyContinue)) {
    throw "Python not found in PATH. Install Python 3.11+ and add it to PATH."
}

$RequiredMods = @("fastapi", "uvicorn", "websockets", "serial", "numpy", "webview", "requests")
if (-not (Test-PythonImports -Modules $RequiredMods)) {
    Write-Host "Installing dependencies from requirements.txt..." -ForegroundColor Yellow
    $ErrorActionPreference = "Continue"
    & python -m pip install -r requirements.txt
    if ($LASTEXITCODE -ne 0) { throw "Failed to install requirements.txt" }
    $ErrorActionPreference = "Stop"
}
if (-not (Test-PythonImports -Modules @("PyInstaller"))) {
    Write-Host "Installing PyInstaller..." -ForegroundColor Yellow
    $ErrorActionPreference = "Continue"
    & python -m pip install pyinstaller
    if ($LASTEXITCODE -ne 0) { throw "Failed to install PyInstaller" }
    $ErrorActionPreference = "Stop"
}

Write-Host "=== [2/4] Ensuring offline Three.js vendor files ===" -ForegroundColor Cyan
$VendorDir = Join-Path $RepoRoot "frontend\vendor"
$HasThree = (Test-Path (Join-Path $VendorDir "three.min.js")) -and
            (Test-Path (Join-Path $VendorDir "OrbitControls.js")) -and
            (Test-Path (Join-Path $VendorDir "TransformControls.js")) -and
            (Test-Path (Join-Path $VendorDir "STLLoader.js"))

if (-not $HasThree -and -not $SkipVendorDownload) {
    & (Join-Path $PSScriptRoot "download_vendor.ps1")
}

Write-Host "=== [3/4] Staging release frontend & clean default user_data ===" -ForegroundColor Cyan
$PrepArgs = @((Join-Path $PSScriptRoot "prepare_release_assets.py"))
if (-not $AllowCDN) { $PrepArgs += "--require-offline" }
if ($KeepTestData) { $PrepArgs += "--keep-test-data" }
$ErrorActionPreference = "Continue"
& python @PrepArgs
if ($LASTEXITCODE -ne 0) { throw "Asset preparation failed" }
$ErrorActionPreference = "Stop"

Write-Host "=== [4/4] Building LAKRobo6Studio.exe (PyInstaller --onedir) ===" -ForegroundColor Cyan
$RunningApp = Get-Process -Name "LAKRobo6Studio" -ErrorAction SilentlyContinue
if ($RunningApp) {
    Write-Host "Closing running LAKRobo6Studio.exe instance before updating files..." -ForegroundColor Yellow
    $RunningApp | Stop-Process -Force -ErrorAction SilentlyContinue
    Start-Sleep -Milliseconds 800
}

$ExePath = Join-Path $RepoRoot "dist\LAKRobo6Studio\LAKRobo6Studio.exe"
$DistAppDir = Join-Path $RepoRoot "dist\LAKRobo6Studio"
$DistUserData = Join-Path $DistAppDir "user_data"
$PreservedUserData = Join-Path $RepoRoot "build\_preserved_dist_user_data"

# Preserve existing user_data inside dist\LAKRobo6Studio\ BEFORE PyInstaller wipes dist\LAKRobo6Studio!
if (Test-Path $PreservedUserData) {
    Remove-Item -Path $PreservedUserData -Recurse -Force -ErrorAction SilentlyContinue
}
if (Test-Path $DistUserData) {
    Write-Host "[Preserve] Backing up existing user_data (settings, custom models, exports) before rebuild..." -ForegroundColor Cyan
    Copy-Item -Path $DistUserData -Destination $PreservedUserData -Recurse -Force
}

$ErrorActionPreference = "Continue"
& python -m PyInstaller --clean --noconfirm (Join-Path $PSScriptRoot "LAKRobo6.spec")
if ($LASTEXITCODE -ne 0) { throw "PyInstaller build failed" }
$ErrorActionPreference = "Stop"

# Consolidate .exe + STLs + robot JSON library in ONE self-contained folder (portable mode)
New-Item -ItemType File -Force -Path (Join-Path $DistAppDir "portable.flag") | Out-Null
if (Test-Path $PreservedUserData) {
    Copy-Item -Path $PreservedUserData -Destination $DistUserData -Recurse -Force
    Remove-Item -Path $PreservedUserData -Recurse -Force -ErrorAction SilentlyContinue
    Write-Host "[Preserve] Restored existing user_data (settings & models) into rebuilt dist\LAKRobo6Studio\user_data!" -ForegroundColor Green
} elseif (-not (Test-Path $DistUserData)) {
    Copy-Item -Path (Join-Path $RepoRoot "build\default_user_data") -Destination $DistUserData -Recurse -Force
}
New-Item -ItemType Directory -Force -Path (Join-Path $DistUserData "exports") | Out-Null
Write-Host "[OK] Built unified portable app: $ExePath" -ForegroundColor Green
Write-Host "     All STLs & robot JSON models live in: $DistUserData\robot_models" -ForegroundColor Green

if (-not $SkipInstaller) {
    $IsccCandidates = @(
        (Get-Command ISCC.exe -ErrorAction SilentlyContinue | Select-Object -ExpandProperty Source),
        "${env:ProgramFiles(x86)}\Inno Setup 6\ISCC.exe",
        "$env:ProgramFiles\Inno Setup 6\ISCC.exe"
    ) | Where-Object { $_ -and (Test-Path $_) }

    if ($IsccCandidates.Count -gt 0) {
        $Iscc = $IsccCandidates[0]
        Write-Host "=== Building Setup Installer with Inno Setup ===" -ForegroundColor Cyan
        $ErrorActionPreference = "Continue"
        & $Iscc (Join-Path $PSScriptRoot "installer.iss")
        if ($LASTEXITCODE -ne 0) { throw "Inno Setup compilation failed" }
        $ErrorActionPreference = "Stop"
        Write-Host "[OK] Setup installer created inside dist\" -ForegroundColor Green
    } else {
        Write-Host "[Note] Inno Setup (ISCC.exe) not found. Install Inno Setup 6 to generate LAKRobo6_Setup.exe." -ForegroundColor Yellow
        Write-Host "       You can still zip and share: dist\LAKRobo6Studio\" -ForegroundColor Yellow
    }
}
