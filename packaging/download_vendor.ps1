# Downloads pinned Three.js r128 dependencies into frontend/vendor/
# so the packaged desktop app runs 100% offline without CDN access.
$ErrorActionPreference = "Stop"

$RepoRoot = Resolve-Path (Join-Path $PSScriptRoot "..")
$VendorDir = Join-Path $RepoRoot "frontend\vendor"
New-Item -ItemType Directory -Force -Path $VendorDir | Out-Null

$Files = @(
    @{
        Name = "three.min.js"
        Url  = "https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"
    },
    @{
        Name = "OrbitControls.js"
        Url  = "https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"
    },
    @{
        Name = "TransformControls.js"
        Url  = "https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/TransformControls.js"
    },
    @{
        Name = "STLLoader.js"
        Url  = "https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/loaders/STLLoader.js"
    }
)

foreach ($item in $Files) {
    $OutPath = Join-Path $VendorDir $item.Name
    Write-Host "[Vendor] Downloading $($item.Name)..." -ForegroundColor Cyan
    Invoke-WebRequest -Uri $item.Url -OutFile $OutPath -UseBasicParsing
    if (-not (Test-Path $OutPath) -or (Get-Item $OutPath).Length -lt 1024) {
        throw "Downloaded file looks invalid: $OutPath"
    }
}

Write-Host "[Vendor] All offline Three.js assets saved to: $VendorDir" -ForegroundColor Green
