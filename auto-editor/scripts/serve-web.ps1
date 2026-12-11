#Requires -Version 5.1
<#
  本地静态预览 web/dist（没有机器人时看效果用）。
  默认端口 5273，避免和 DSH Web GUI(3080) / dashboard(8000) / 机器人(8081) 冲突。

  用法:
    pwsh -File auto-editor/scripts/serve-web.ps1
    pwsh -File auto-editor/scripts/serve-web.ps1 -Port 6000
    pwsh -File auto-editor/scripts/serve-web.ps1 -Build   # 先构建再预览
#>
param(
    [int]$Port = 5273,
    [switch]$Build,
    [switch]$Open
)

$ErrorActionPreference = 'Stop'

$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$root     = Split-Path -Parent $scriptDir
$webDir   = Join-Path $root 'web'
$dist     = Join-Path $webDir 'dist'

if ($Build) {
    & (Join-Path $scriptDir 'build-web.ps1')
    if ($LASTEXITCODE -ne 0) { throw 'build-web.ps1 失败' }
}
if (-not (Test-Path (Join-Path $dist 'index.html'))) {
    throw "dist 不存在: $dist（加 -Build 或先跑 build-web.ps1）"
}

Push-Location $webDir
try {
    $url = "http://127.0.0.1:$Port/auto/"
    Write-Host "[auto-editor] 预览 $url  (Ctrl+C 停止)" -ForegroundColor Green
    if ($Open) { Start-Process $url }
    & cmd /c "node_modules\.bin\vite.cmd preview --port $Port --strictPort"
}
finally {
    Pop-Location
}
