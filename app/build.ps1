[CmdletBinding()]
param(
    [ValidateSet('Release', 'Debug')][string]$Configuration = 'Release',
    [string]$BuildDirectory,
    [switch]$SkipTests,
    [switch]$Smoke,
    [switch]$Package
)
Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'
$repoDirectory = Split-Path -Parent $PSScriptRoot
if (-not $BuildDirectory) { $BuildDirectory = Join-Path $repoDirectory '.build-all/windows-app' }
$BuildDirectory = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($BuildDirectory)
function Invoke-Checked([string]$Program, [string[]]$Arguments) {
    & $Program @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Program failed with exit code $LASTEXITCODE" }
}
$cmakeCommand = Get-Command cmake -ErrorAction SilentlyContinue
if (-not $cmakeCommand) { throw 'Install CMake 3.20+ and add cmake.exe to PATH.' }
$ctestCommand = Join-Path (Split-Path $cmakeCommand.Source) 'ctest.exe'
if (-not (Test-Path -LiteralPath $ctestCommand)) { throw 'ctest.exe was not found beside cmake.exe.' }
Invoke-Checked $cmakeCommand.Source @('-S', $PSScriptRoot, '-B', $BuildDirectory,
    '-G', 'Visual Studio 17 2022', '-A', 'x64', '-DORBVI_APP_BUILD_TESTS=ON')
Invoke-Checked $cmakeCommand.Source @('--build', $BuildDirectory, '--config', $Configuration, '--parallel', '4')
if (-not $SkipTests) {
    Invoke-Checked $ctestCommand @('--test-dir', $BuildDirectory, '-C', $Configuration, '--output-on-failure')
}
$executable = Join-Path $BuildDirectory "$Configuration/OrbviControl.exe"
if (-not (Test-Path -LiteralPath $executable)) { throw "Executable missing: $executable" }
if ($Smoke) {
    $smokeDirectory = Join-Path $BuildDirectory ('smoke/' + [Guid]::NewGuid().ToString('N'))
    $previousState = $env:ORBVI_APP_STATE_DIR
    try {
        $env:ORBVI_APP_STATE_DIR = Join-Path $smokeDirectory 'state'
        $process = Start-Process -FilePath $executable -ArgumentList @('--smoke', ('"{0}"' -f $smokeDirectory)) -WindowStyle Hidden -Wait -PassThru
        if ($process.ExitCode -ne 0) { throw "GUI smoke failed ($($process.ExitCode)); inspect $smokeDirectory" }
        $resultPath = Join-Path $smokeDirectory 'smoke-result.json'
        if (-not (Test-Path -LiteralPath $resultPath)) { throw 'GUI smoke did not produce its result.' }
        Get-Content -LiteralPath $resultPath -Raw -Encoding UTF8 | Write-Host
        Write-Host "Smoke artifacts: $smokeDirectory"
    } finally { $env:ORBVI_APP_STATE_DIR = $previousState }
}
if ($Package) {
    $packageDirectory = Join-Path $repoDirectory 'dist/OrbviControl-windows-x64'
    New-Item -ItemType Directory -Path $packageDirectory -Force | Out-Null
    Copy-Item -LiteralPath $executable -Destination $packageDirectory -Force
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'README.md') -Destination $packageDirectory -Force
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'docs') -Destination $packageDirectory -Recurse -Force
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'tools') -Destination $packageDirectory -Recurse -Force
    $checksums = foreach ($file in Get-ChildItem -LiteralPath $packageDirectory -File -Recurse | Sort-Object FullName) {
        if ($file.Name -eq 'SHA256SUMS') { continue }
        $relative = $file.FullName.Substring($packageDirectory.Length + 1).Replace('\', '/')
        '{0}  {1}' -f (Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256).Hash.ToLowerInvariant(), $relative
    }
    [IO.File]::WriteAllLines((Join-Path $packageDirectory 'SHA256SUMS'), [string[]]$checksums, [Text.UTF8Encoding]::new($false))
    $archive = Join-Path $repoDirectory 'dist/OrbviControl-windows-x64.zip'
    Compress-Archive -LiteralPath $packageDirectory -DestinationPath $archive -Force
    Write-Host "Package: $archive"
}
Write-Host "Executable: $executable"
