#Requires -Version 5.1
<#
  构建 AutoEditor 前端到 auto-editor/web/dist
  用法: pwsh -File auto-editor/scripts/build-web.ps1
#>
$ErrorActionPreference = 'Stop'

$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$webDir = Join-Path (Split-Path -Parent $scriptDir) 'web'

Push-Location $webDir
try {
    if (-not (Test-Path (Join-Path $webDir 'node_modules'))) {
        Write-Host '[auto-editor] node_modules 缺失，先 npm install ...' -ForegroundColor Yellow
        & cmd /c "npm install --no-audit --no-fund"
        if ($LASTEXITCODE -ne 0) { throw "npm install 失败 (exit $LASTEXITCODE)" }
    }

    Write-Host '[auto-editor] tsc --noEmit ...' -ForegroundColor Cyan
    & cmd /c "node_modules\.bin\tsc.cmd --noEmit"
    if ($LASTEXITCODE -ne 0) { throw "类型检查失败 (exit $LASTEXITCODE)" }

    Write-Host '[auto-editor] vite build ...' -ForegroundColor Cyan
    & cmd /c "node_modules\.bin\vite.cmd build"
    if ($LASTEXITCODE -ne 0) { throw "构建失败 (exit $LASTEXITCODE)" }

    $dist = Join-Path $webDir 'dist'
    $size = (Get-ChildItem $dist -Recurse -File | Measure-Object -Property Length -Sum).Sum
    Write-Host ("[auto-editor] OK -> {0}  ({1:N0} bytes)" -f $dist, $size) -ForegroundColor Green
}
finally {
    Pop-Location
}
