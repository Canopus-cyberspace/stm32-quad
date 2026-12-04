param(
 [string]$Elf = (Join-Path $PSScriptRoot '../firmware/build/quadcopter2-systemview/f401re-bench.elf'),
 [string]$OutputPath,
 [ValidateRange(100,1000)][int]$DurationMs = 600
)
$ErrorActionPreference = 'Stop'
$Elf = (Resolve-Path -LiteralPath $Elf).Path
if (!$OutputPath) {
 $OutputPath = Join-Path (Split-Path $Elf) ('f401-systemview-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.SVDat')
}
$OutputPath = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputPath)
if ($OutputPath -match '[{}\r\n]' -or [IO.Path]::GetExtension($OutputPath) -ine '.SVDat') {
 throw 'Provide a .SVDat path without braces or line breaks.'
}
if (Test-Path -LiteralPath $OutputPath) { throw "Recording already exists: $OutputPath" }
$directory = Split-Path $OutputPath
if (!(Test-Path -LiteralPath $directory -PathType Container)) { throw "Output directory does not exist: $directory" }
$symbols = & arm-none-eabi-nm --defined-only $Elf
if ($LASTEXITCODE) { throw "Could not read ELF symbols from $Elf" }
$match = $symbols | Select-String '^([a-fA-F\d]{8})\s+[Bb]\s+systemview_capture$'
if (!$match) { throw 'Use the ELF produced by the SystemView build.' }
$address = '0x' + $match.Matches[0].Groups[1].Value
$destination = $OutputPath.Replace('\','/')
$capture = @'
init
set info [read_memory $capture_address 32 6]
if {[lindex $info 0] != 0x53564431 || [lindex $info 2] == 1} {
 error "The running firmware has no available F401 SystemView recorder"
}
set buffer [lindex $info 3]
set capacity [lindex $info 4]
if {$buffer < 0x20000000 || $capacity != 32768 || $buffer + $capacity > 0x20018000} {
 error "Invalid SystemView buffer bounds"
}
mww [expr {$capture_address + 4}] $capture_ms
sleep [expr {$capture_ms + 200}]
set info [read_memory $capture_address 32 6]
set size [lindex $info 5]
if {[lindex $info 0] != 0x53564431 || [lindex $info 1] != 0 || [lindex $info 2] != 2 ||
    [lindex $info 3] != $buffer || $size < 16 || $size >= $capacity} {
 error "The capture did not finish or its length is invalid"
}
dump_image $capture_path $buffer $size
echo [format "SystemView capture: %u bytes" $size]
if {$size > $capacity - 1024} {
 echo "Trace stopped near buffer capacity. Use a shorter DurationMs for a complete time window."
}
shutdown
'@
$tempCapture = Join-Path $env:TEMP ('f401-systemview-' + [guid]::NewGuid().ToString('N') + '.cfg')
try {
 Set-Content -LiteralPath $tempCapture -Value $capture -Encoding ascii
 $argsCommand = "set capture_address $address; set capture_ms $DurationMs; set capture_path {$destination}"
 & openocd.exe -f interface/stlink.cfg -c 'transport select swd' -f target/stm32f4x.cfg `
  -c 'adapter speed 240; gdb port disabled; tcl port disabled; telnet port disabled' `
  -c $argsCommand -f $tempCapture
 if ($LASTEXITCODE -or !(Test-Path -LiteralPath $OutputPath)) { throw 'ST-LINK SystemView recording failed.' }
 $stream = [IO.File]::OpenRead($OutputPath)
 try {
  for ($i = 0; $i -lt 10; $i++) {
   if ($stream.ReadByte() -ne 0) { throw 'Invalid SystemView synchronization bytes.' }
  }
 } finally { $stream.Dispose() }
 Get-Item -LiteralPath $OutputPath
} finally {
 Remove-Item -LiteralPath $tempCapture -ErrorAction SilentlyContinue
}
