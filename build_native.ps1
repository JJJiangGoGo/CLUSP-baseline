param([ValidateRange(1,4)][int]$Jobs=2)
$ErrorActionPreference='Stop'
$bin='C:\CLUSP\runtime\msys64\mingw64\bin'
$priorPath=$env:PATH
try {
  $env:PATH=$bin+';'+$priorPath
  & (Join-Path $bin 'cmake.exe') -S $PSScriptRoot -B (Join-Path $PSScriptRoot 'build') -G Ninja -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_COMPILER=$bin\g++.exe"
  if($LASTEXITCODE -ne 0){throw 'Native application configure failed'}
  & (Join-Path $bin 'cmake.exe') --build (Join-Path $PSScriptRoot 'build') --parallel $Jobs
  if($LASTEXITCODE -ne 0){throw 'Native application build failed'}
} finally { $env:PATH=$priorPath }
