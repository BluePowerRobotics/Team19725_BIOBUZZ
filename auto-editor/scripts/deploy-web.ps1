#Requires -Version 5.1
<#
  把 auto-editor/web/dist 拷到 TeamCode/src/main/assets/auto/
  这样机器人上的 8080/auto 就能直接打开界面。

  用法:
    pwsh -File auto-editor/scripts/deploy-web.ps1            # 先构建再拷贝
    pwsh -File auto-editor/scripts/deploy-web.ps1 -SkipBuild # 只拷贝已有 dist
#>
param(
    [switch]$SkipBuild
)

$ErrorActionPreference = 'Stop'

$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$root     = Split-Path -Parent $scriptDir
$dist     = Join-Path $root 'web\dist'
$assets   = Join-Path (Split-Path -Parent $root) 'TeamCode\src\main\assets\auto'

if (-not $SkipBuild) {
    & (Join-Path $scriptDir 'build-web.ps1')
    if ($LASTEXITCODE -ne 0) { throw 'build-web.ps1 失败' }
}

if (-not (Test-Path $dist)) { throw "dist 不存在: $dist（先跑 build-web.ps1）" }

if (Test-Path $assets) {
    Write-Host "[auto-editor] 清空旧产物 $assets" -ForegroundColor Yellow
    Get-ChildItem $assets -Force | Remove-Item -Recurse -Force
} else {
    New-Item -ItemType Directory -Force -Path $assets | Out-Null
}

Copy-Item -Path (Join-Path $dist '*') -Destination $assets -Recurse -Force

$indexHtml = Join-Path $assets 'index.html'
if (-not (Test-Path $indexHtml)) { throw "拷贝后缺 index.html: $indexHtml" }

$count = (Get-ChildItem $assets -Recurse -File | Measure-Object).Count
Write-Host "[auto-editor] 已部署 $count 个文件 -> $assets" -ForegroundColor Green
Write-Host '[auto-editor] 装到机器人后访问 http://<robot-ip>:8080/auto/' -ForegroundColor Green
