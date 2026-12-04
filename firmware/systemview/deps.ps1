$ErrorActionPreference = 'Stop'
$cache = Join-Path $env:LOCALAPPDATA 'F401Bench/segger'
New-Item -ItemType Directory -Force -Path $cache | Out-Null

function Get-SeggerSource($name, $commit, $requiredFile) {
 $directory = Join-Path $cache "$name-$commit"
 if (!(Test-Path -LiteralPath (Join-Path $directory $requiredFile))) {
  $archive = Join-Path $cache "$name-$commit.zip"
  Invoke-WebRequest -Uri "https://codeload.github.com/SEGGERMicro/$name/zip/$commit" -OutFile $archive
  Expand-Archive -LiteralPath $archive -DestinationPath $cache -Force
 }
 if (!(Test-Path -LiteralPath (Join-Path $directory $requiredFile))) { throw "Incomplete SEGGER $name source." }
 $directory
}

Get-SeggerSource SystemView '92ca7a810c5765ba64911919acd511c61b6b083f' 'SYSVIEW/SEGGER_SYSVIEW.c'
Get-SeggerSource RTT '9106eaa39babe53e00994d7828c1afb29390cdc1' 'RTT/SEGGER_RTT.c'
