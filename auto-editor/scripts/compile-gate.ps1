# Auto Studio compile gate (AC-05): exports the three golden fixtures through
# JavaPrinter into the generated source directory, then compiles the module
# so the generated @Autonomous classes must compile with the real robot code.
#
# Usage (from anywhere):
#   powershell -ExecutionPolicy Bypass -File auto-editor\scripts\compile-gate.ps1
#
# Environment:
#   JAVA_HOME  JDK 17/20 (JDK 20 at C:\Program Files\Java\jdk-20 is used when
#              JAVA_HOME is unset; JDK 25 is not supported by this Gradle/AGP).
param(
    [string]$JavaHome = $env:JAVA_HOME
)

$ErrorActionPreference = 'Stop'
$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$repoRoot = (Resolve-Path (Join-Path $scriptDir '..\..')).Path
Set-Location $repoRoot

if (-not $JavaHome -or -not (Test-Path (Join-Path $JavaHome 'bin\java.exe'))) {
    foreach ($candidate in @('C:\Program Files\Java\jdk-20', 'C:\Program Files\Java\jdk-17')) {
        if (Test-Path (Join-Path $candidate 'bin\java.exe')) {
            $JavaHome = $candidate
            break
        }
    }
}
if (-not $JavaHome -or -not (Test-Path (Join-Path $JavaHome 'bin\java.exe'))) {
    Write-Error 'No supported JDK found: set JAVA_HOME to a JDK 17 or 20 install.'
    exit 1
}
$env:JAVA_HOME = $JavaHome

$generated = Join-Path $repoRoot 'TeamCode\build\generated\auto-studio\java'
if (Test-Path $generated) {
    Remove-Item -Recurse -Force $generated
}

Write-Host '[1/3] Exporting golden fixtures and compiling them via StudioJavaPrinterTest...'
& (Join-Path $repoRoot 'gradlew.bat') ':TeamCode:testDebugUnitTest' `
    '--tests' 'org.firstinspires.ftc.teamcode.Auto.Studio.StudioJavaPrinterTest' '--console=plain'
if ($LASTEXITCODE -ne 0) {
    Write-Error "FAIL: StudioJavaPrinterTest failed (exit $LASTEXITCODE)"
    exit $LASTEXITCODE
}

Write-Host '[2/3] Compiling the TeamCode module including generated sources...'
& (Join-Path $repoRoot 'gradlew.bat') ':TeamCode:compileDebugJavaWithJavac' '--console=plain'
if ($LASTEXITCODE -ne 0) {
    Write-Error "FAIL: compileDebugJavaWithJavac failed (exit $LASTEXITCODE)"
    exit $LASTEXITCODE
}

Write-Host '[3/3] Verifying generated sources and compiled OpMode classes...'
$javaFiles = @(Get-ChildItem $generated -Recurse -Filter 'AutoStudio_*.java' -ErrorAction SilentlyContinue)
if ($javaFiles.Count -lt 3) {
    Write-Error "FAIL: expected >= 3 generated Auto Studio sources under $generated, found $($javaFiles.Count)"
    exit 1
}
$javacRoot = Join-Path $repoRoot 'TeamCode\build\intermediates\javac'
$classes = @(Get-ChildItem $javacRoot -Recurse -Filter 'AutoStudio_*.class' -ErrorAction SilentlyContinue |
    Where-Object { $_.Name -notlike '*$*' })
if ($classes.Count -lt 3) {
    Write-Error "FAIL: expected >= 3 compiled generated OpMode classes under $javacRoot"
    exit 1
}

Write-Host ("PASS: {0} generated Java files compiled into {1} OpMode classes." -f $javaFiles.Count, $classes.Count)
exit 0
