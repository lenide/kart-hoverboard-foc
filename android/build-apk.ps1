# Builds the LeTelemetryOS APK locally.
# Expects JDK 17, Gradle 8.11.1 and the Android SDK in $ToolRoot (default C:\Users\<you>\Android).
# Result: android\app\build\outputs\apk\release\app-release.apk (same signing key as the releases).
param(
    [string]$ToolRoot = "$env:USERPROFILE\Android",
    [string]$Task = "assembleRelease"
)
$ErrorActionPreference = "Stop"
$jdk = Get-ChildItem $ToolRoot -Directory -Filter "jdk-17*" | Select-Object -First 1
$gradle = Get-ChildItem $ToolRoot -Directory -Filter "gradle-8*" | Select-Object -First 1
if (-not $jdk -or -not $gradle -or -not (Test-Path "$ToolRoot\sdk\platforms")) {
    throw "JDK 17, Gradle oder Android-SDK fehlen in $ToolRoot"
}
$env:JAVA_HOME = $jdk.FullName
$env:ANDROID_HOME = "$ToolRoot\sdk"
$env:PATH = "$($jdk.FullName)\bin;$($gradle.FullName)\bin;$env:PATH"
& "$($gradle.FullName)\bin\gradle.bat" -p $PSScriptRoot $Task
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
$apk = Join-Path $PSScriptRoot "app\build\outputs\apk\release\app-release.apk"
if (Test-Path $apk) { Write-Host "APK: $apk" }
