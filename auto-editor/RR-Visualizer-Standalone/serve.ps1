<#
  RR Visualizer standalone launcher (Road Runner edition of Pedro Pathing Visualizer).
  Serves this folder over local HTTP and opens the browser.
  No Node.js / Python / admin rights required. Works with Windows PowerShell 5.1+ and PowerShell 7.

  Usage:  .\serve.ps1 [-Port 8000] [-NoOpen]
#>
param(
  [int]$Port = 8000,
  [switch]$NoOpen
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Split-Path -Parent $MyInvocation.MyCommand.Path)).Path

$mime = @{
  '.html' = 'text/html; charset=utf-8'
  '.js'   = 'text/javascript; charset=utf-8'
  '.css'  = 'text/css; charset=utf-8'
  '.json' = 'application/json; charset=utf-8'
  '.webmanifest' = 'application/manifest+json'
  '.svg'  = 'image/svg+xml'
  '.png'  = 'image/png'
  '.jpg'  = 'image/jpeg'
  '.jpeg' = 'image/jpeg'
  '.webp' = 'image/webp'
  '.ico'  = 'image/x-icon'
  '.woff' = 'font/woff'
  '.woff2'= 'font/woff2'
  '.map'  = 'application/json'
  '.txt'  = 'text/plain; charset=utf-8'
}

function Send-Response($stream, [int]$code, [string]$reason, [string]$contentType, [byte[]]$body, [bool]$headOnly) {
  $hdr = "HTTP/1.1 $code $reason`r`n" +
         "Content-Type: $contentType`r`n" +
         "Content-Length: $($body.Length)`r`n" +
         "Cache-Control: no-store`r`n" +
         "Connection: close`r`n`r`n"
  $hb = [System.Text.Encoding]::ASCII.GetBytes($hdr)
  $stream.Write($hb, 0, $hb.Length)
  if (-not $headOnly -and $body.Length -gt 0) { $stream.Write($body, 0, $body.Length) }
  $stream.Flush()
}

$listener = $null
for ($p = $Port; $p -lt $Port + 30; $p++) {
  try {
    $l = New-Object System.Net.Sockets.TcpListener([System.Net.IPAddress]::Loopback, $p)
    $l.Start()
    $listener = $l
    $Port = $p
    break
  } catch { }
}
if ($null -eq $listener) {
  Write-Host "Could not find a free local port near $Port." -ForegroundColor Red
  exit 1
}

$url = "http://localhost:$Port/"
Write-Host ""
Write-Host " RR Visualizer (Road Runner edition) is running at:" -ForegroundColor Green
Write-Host "   $url" -ForegroundColor Cyan
Write-Host " Keep this window open while using it. Press Ctrl+C to stop." -ForegroundColor DarkGray
Write-Host ""
if (-not $NoOpen) {
  try { Start-Process $url } catch { }
}

try {
  while ($true) {
    $client = $listener.AcceptTcpClient()
    try {
      $client.ReceiveTimeout = 5000
      $client.SendTimeout = 5000
      $stream = $client.GetStream()
      $reader = New-Object System.IO.StreamReader($stream, [System.Text.Encoding]::ASCII, $false, 4096, $true)
      $requestLine = $reader.ReadLine()
      if ([string]::IsNullOrWhiteSpace($requestLine)) { $client.Close(); continue }
      while ($true) {
        $h = $reader.ReadLine()
        if ([string]::IsNullOrEmpty($h)) { break }
      }
      $parts = $requestLine -split ' '
      $method = $parts[0].ToUpperInvariant()
      $rawTarget = $parts[1]

      $headOnly = ($method -eq 'HEAD')
      if ($method -ne 'GET' -and -not $headOnly) {
        Send-Response $stream 405 'Method Not Allowed' 'text/plain; charset=utf-8' ([System.Text.Encoding]::UTF8.GetBytes('Method Not Allowed')) $false
        $client.Close(); continue
      }

      $path = [System.Uri]::UnescapeDataString(($rawTarget -split '\?')[0])
      if ([string]::IsNullOrEmpty($path) -or $path -eq '/') { $path = '/index.html' }
      $rel = $path.TrimStart('/').Replace('/', [System.IO.Path]::DirectorySeparatorChar)
      $full = [System.IO.Path]::GetFullPath((Join-Path $root $rel))

      if (-not $full.StartsWith($root + [System.IO.Path]::DirectorySeparatorChar, [System.StringComparison]::OrdinalIgnoreCase)) {
        Send-Response $stream 403 'Forbidden' 'text/plain; charset=utf-8' ([System.Text.Encoding]::UTF8.GetBytes('Forbidden')) $false
        $client.Close(); continue
      }
      if (Test-Path -LiteralPath $full -PathType Container) {
        $full = Join-Path $full 'index.html'
      }
      if (-not (Test-Path -LiteralPath $full -PathType Leaf)) {
        Send-Response $stream 404 'Not Found' 'text/plain; charset=utf-8' ([System.Text.Encoding]::UTF8.GetBytes('Not Found')) $headOnly
        $client.Close(); continue
      }

      $ext = [System.IO.Path]::GetExtension($full).ToLowerInvariant()
      $ct = $mime[$ext]
      if (-not $ct) { $ct = 'application/octet-stream' }
      $bytes = [System.IO.File]::ReadAllBytes($full)
      Send-Response $stream 200 'OK' $ct $bytes $headOnly
    } catch {
      # keep the server alive on a bad request
    } finally {
      try { $client.Close() } catch { }
    }
  }
} finally {
  try { $listener.Stop() } catch { }
}
