#!/usr/bin/env bash
# Auto Studio compile gate (AC-05); POSIX twin of compile-gate.ps1.
# Exports the three golden fixtures through JavaPrinter and compiles TeamCode.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

if [ -z "${JAVA_HOME:-}" ] || [ ! -x "${JAVA_HOME}/bin/java" ]; then
  for c in "/c/Program Files/Java/jdk-20" "/c/Program Files/Java/jdk-17"; do
    if [ -x "$c/bin/java" ] || [ -x "$c/bin/java.exe" ]; then
      export JAVA_HOME="$c"
      break
    fi
  done
fi

GEN="$ROOT/TeamCode/build/generated/auto-studio/java"
rm -rf "$GEN"

echo "[1/3] Exporting golden fixtures and compiling them via StudioJavaPrinterTest..."
./gradlew :TeamCode:testDebugUnitTest \
  --tests org.firstinspires.ftc.teamcode.Auto.Studio.StudioJavaPrinterTest --console=plain

echo "[2/3] Compiling the TeamCode module including generated sources..."
./gradlew :TeamCode:compileDebugJavaWithJavac --console=plain

echo "[3/3] Verifying generated sources are present..."
count="$(find "$GEN" -name 'AutoStudio_*.java' | wc -l | tr -d ' ')"
if [ "$count" -lt 3 ]; then
  echo "FAIL: expected >= 3 generated Auto Studio sources, found $count" >&2
  exit 1
fi
echo "PASS: ${count} generated Java files compiled."
