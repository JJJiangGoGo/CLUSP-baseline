param([ValidateRange(1,4)][int]$Jobs=4)
$ErrorActionPreference = 'Stop'
$bin = 'C:/CLUSP/runtime/msys64/mingw64/bin'
$frozen = 'E:/Learning/CLUSP_Paper_20261029/frozen/lib'
$prior = $env:PATH
$build = Join-Path $PSScriptRoot 'build/ack_study'
$test = Join-Path $PSScriptRoot 'source/full/ns-3.37/contrib/UTCProject/test/ack-service-policy-test.cc'
try {
    $env:PATH = "$frozen;$bin;$prior"
    & "$bin/cmake.exe" -S $PSScriptRoot -B $build -G Ninja -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_COMPILER=$bin/g++.exe"
    if ($LASTEXITCODE -ne 0) { throw 'ACK study configure failed.' }
    & "$bin/cmake.exe" --build $build --parallel $Jobs
    if ($LASTEXITCODE -ne 0) { throw 'ACK study build failed.' }
    & "$bin/g++.exe" -std=c++17 -Wall -Wextra -Werror $test -o "$build/bin/ack-service-policy-test.exe"
    if ($LASTEXITCODE -ne 0) { throw 'ACK policy test compile failed.' }
    foreach ($name in 'ack-service-policy-test','reliability-domain-test') {
        & "$build/bin/$name.exe"
        if ($LASTEXITCODE -ne 0) { throw "$name failed." }
    }
} finally {
    $env:PATH = $prior
}
