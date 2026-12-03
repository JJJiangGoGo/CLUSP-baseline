param(
    [string]$Toolchain = 'C:\CLUSP\runtime\msys64',
    [ValidateRange(1,16)][int]$Jobs = 2
)
$ErrorActionPreference = 'Stop'
if (-not $PSBoundParameters.ContainsKey('Toolchain') -and -not (Test-Path -LiteralPath $Toolchain)) { $Toolchain = 'C:\msys64' }
New-Item -ItemType Directory -Path (Join-Path $PSScriptRoot 'build') -Force | Out-Null
$bin = Join-Path $Toolchain 'mingw64\bin'
$python = Join-Path $bin 'python.exe'
foreach ($tool in @('python.exe','g++.exe','cmake.exe','ninja.exe')) {
    if (-not (Test-Path -LiteralPath (Join-Path $bin $tool))) { throw "Missing $tool under $bin" }
}
$ns3 = Join-Path $PSScriptRoot 'full\ns-3.37'
if (-not (Test-Path -LiteralPath (Join-Path $ns3 'src\core'))) {
    throw 'Run .\prepare-ns3.ps1 to copy the upstream dependency sources first'
}
$previousPath = $env:PATH
$previousPrefix = $env:CMAKE_PREFIX_PATH
$previousUtf8 = $env:PYTHONUTF8
$previousLocation = Get-Location
try {
    $env:PATH = $bin + ';' + (Join-Path $Toolchain 'usr\bin') + ';' + $previousPath
    $env:CMAKE_PREFIX_PATH = Join-Path $Toolchain 'mingw64'
    $env:PYTHONUTF8 = '1'
    Set-Location -LiteralPath $ns3
    & $python ns3 configure --enable-modules=UTCProject --disable-examples --disable-tests
    if ($LASTEXITCODE -ne 0) { throw 'ns-3 configure failed' }
    & $python ns3 build utc-sim -j $Jobs
    if ($LASTEXITCODE -ne 0) { throw 'ns-3 build failed' }
    $executable = Join-Path $ns3 'build\scratch\ns3.37-utc-sim-default.exe'
    $info = [ordered]@{
        compiler = Join-Path $bin 'g++.exe'
        compiler_version = (& (Join-Path $bin 'g++.exe') --version | Select-Object -First 1)
        executable = $executable
        executable_sha256 = (Get-FileHash -LiteralPath $executable -Algorithm SHA256).Hash.ToLowerInvariant()
        module_sha256 = (Get-FileHash -LiteralPath (Join-Path $ns3 'build\lib\libns3.37-UTCProject-default.dll') -Algorithm SHA256).Hash.ToLowerInvariant()
        backend = 'ns-3 core with Spectrum available'
        configured_module = 'UTCProject and dependencies'
    }
    $info | ConvertTo-Json | Set-Content -LiteralPath (Join-Path $PSScriptRoot 'build\full-native-build-info.json') -Encoding UTF8
} finally {
    Set-Location -LiteralPath $previousLocation.Path
    $env:PATH = $previousPath
    $env:CMAKE_PREFIX_PATH = $previousPrefix
    $env:PYTHONUTF8 = $previousUtf8
}
