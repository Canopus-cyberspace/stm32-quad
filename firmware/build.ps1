param([switch]$SlotApp,[switch]$Quadcopter2,[int[]]$EscStopPulseUs=@(),[int]$RcLowUs=1000,
      [switch]$WirelessSlot,
      [ValidateSet('DualTimer','Exti')][string]$RcCh3Capture='DualTimer',[switch]$SystemView,[switch]$FastI2c,[switch]$LoadTest)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
$kernel = 'FreeRTOS-Kernel-11.1.0'
if (-not (Test-Path -LiteralPath "$kernel/include/FreeRTOS.h")) { throw 'Extract FreeRTOS-Kernel V11.1.0 here.' }
if ($SlotApp -and $Quadcopter2) { throw 'Quadcopter_2 master links at 0x08000000. Choose one build profile.' }
if ($WirelessSlot -and ($SlotApp -or !$Quadcopter2 -or $EscStopPulseUs.Count)) {
 throw 'WirelessSlot is for the Quadcopter_2 bench application with the ESC output disabled.'
}
$escStop = $EscStopPulseUs.Count -ne 0
if ($escStop -and (!$Quadcopter2 -or $EscStopPulseUs.Count -ne 4 -or @($EscStopPulseUs | Where-Object {$_ -lt 900 -or $_ -gt 1150}).Count -or $RcLowUs -lt 900 -or $RcLowUs -gt 2100)) {
 throw 'The Quadcopter_2 stop-pulse profile requires four explicit 900–1150 us pulses and a measured CH3 low point in the receiver capture range (900–2100 us).'
}
$out = if ($escStop) { 'build/quadcopter2-esc-stop' } elseif ($SlotApp) { 'build/slot-app' } elseif ($Quadcopter2) { 'build/quadcopter2' } else { 'build' }
if ($WirelessSlot) { $out += '-wireless-slot' }
if ($RcCh3Capture -eq 'Exti') {
 if (!$Quadcopter2) { throw 'CH3 capture selection applies only to Quadcopter_2.' }
 $out += '-exti'
}
if ($SystemView) {
 if (!$Quadcopter2 -or $escStop) { throw 'SystemView requires the Quadcopter_2 bench profile with ESC output disabled.' }
 $out += '-systemview'
}
if ($FastI2c) {
 if (!$Quadcopter2 -or $escStop) { throw 'Fast I2C requires the Quadcopter_2 bench profile with ESC output disabled.' }
 $out += '-fast-i2c'
}
if ($LoadTest) {
 if (!$SystemView -or $RcCh3Capture -ne 'DualTimer') { throw 'LoadTest requires the SystemView bench build with TIM2 CH3 capture.' }
 $out += '-load-test'
}
New-Item -ItemType Directory -Force -Path $out | Out-Null
$arch = @('-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard')
$layout = @()
if ($SlotApp) { $layout = @('-Xlinker','--defsym','-Xlinker','slot_app=1') }
if ($Quadcopter2) { $layout = @('-DQUADCOPTER_2') }
if ($WirelessSlot) { $layout += @('-DBENCH_WIRELESS_SLOT','-Xlinker','--defsym','-Xlinker','wireless_app=1') }
if ($RcCh3Capture -eq 'Exti') { $layout += '-DQ2_CH3_EXTI' }
if ($FastI2c) { $layout += '-DQ2_FAST_I2C' }
if ($LoadTest) { $layout += '-DBENCH_LOAD_TEST' }
if ($escStop) {
 $layout += @('-DQ2_ESC_STOP',"-DQ2_RC_LOW_US=$RcLowUs")
 for ($i=0;$i -lt 4;$i++) { $layout += "-DQ2_STOP_$($i+1)=$($EscStopPulseUs[$i])" }
}
$src = @('startup.c','board.c','main.c','core.c','vertical.c',"$kernel/tasks.c","$kernel/list.c","$kernel/queue.c","$kernel/portable/MemMang/heap_4.c","$kernel/portable/GCC/ARM_CM4F/port.c")
$traceInputs = @()
if ($SystemView) {
 $systemViewRepo,$rttRepo = & "$PSScriptRoot/systemview/deps.ps1"
 $bridge = "$systemViewRepo/Sample/FreeRTOSV11"
 $layout += @('-DBENCH_SYSTEMVIEW','-DSEGGER_SYSVIEW_RTT_BUFFER_SIZE=32768',
              "-I$systemViewRepo/SYSVIEW","-I$systemViewRepo/Config","-I$systemViewRepo/SEGGER","-I$bridge",
              "-I$rttRepo/RTT","-I$rttRepo/Config")
 $traceSrc = @('systemview/trace.c',"$systemViewRepo/SYSVIEW/SEGGER_SYSVIEW.c",
               "$rttRepo/RTT/SEGGER_RTT.c","$rttRepo/RTT/SEGGER_RTT_ASM_ARMv7M.S",
               "$bridge/SEGGER_SYSVIEW_FreeRTOS.c")
 $src += $traceSrc
 $traceInputs = @('systemview/deps.ps1',"$bridge/SEGGER_SYSVIEW_FreeRTOS.h") + $traceSrc
}
if ($Quadcopter2) {
 # Keep Quadcopter_2 within the same 64 KiB erase footprint.
 foreach ($unit in 'main','board') {
  & arm-none-eabi-gcc @arch -Os -std=c11 -ffunction-sections -fdata-sections -Wall -Wextra -I. "-I$kernel/include" "-I$kernel/portable/GCC/ARM_CM4F" @layout -c "$unit.c" -o "$out/$unit.o"
  if ($LASTEXITCODE) { throw "Quadcopter_2 $unit build failed" }
  $src = $src -ne "$unit.c"
  $src += "$out/$unit.o"
 }
}
# Keep the auxiliary sensor drivers within the existing flash sector footprint.
& arm-none-eabi-gcc @arch -Os -std=c11 -ffunction-sections -fdata-sections -Wall -Wextra -c bench_aux.c -o "$out/bench_aux.o"
if ($LASTEXITCODE) { throw 'Auxiliary sensor build failed' }
$src += "$out/bench_aux.o"
& arm-none-eabi-gcc @arch -O2 -std=c11 -ffunction-sections -fdata-sections -Wall -Wextra -I. "-I$kernel/include" "-I$kernel/portable/GCC/ARM_CM4F" @src @layout "-Wl,--gc-sections,-Map=$out/f401re-bench.map" -T f401re.ld -nostartfiles --specs=nano.specs --specs=nosys.specs -u _printf_float -u _scanf_float -lm -o "$out/f401re-bench.elf"
if ($LASTEXITCODE) { throw 'ARM build failed' }
& arm-none-eabi-objcopy -O ihex "$out/f401re-bench.elf" "$out/f401re-bench.hex"
if ($LASTEXITCODE) { throw 'HEX export failed' }
if ($WirelessSlot) {
 & arm-none-eabi-objcopy -O binary "$out/f401re-bench.elf" "$out/f401re-bench.bin"
 if ($LASTEXITCODE) { throw 'Wireless application BIN export failed' }
}
& arm-none-eabi-size "$out/f401re-bench.elf"
(@('core.c','core.h','pid_profile.h','vertical.c','vertical.h','bench_aux.c','bench_aux.h','main.c','board.c','board.h','startup.c','FreeRTOSConfig.h','f401re.ld','build.ps1','systemview/trace.h') + $traceInputs + @("$out/f401re-bench.elf","$out/f401re-bench.hex")) |
 ForEach-Object { "$( (Get-FileHash -LiteralPath $_ -Algorithm SHA256).Hash.ToLowerInvariant() ) $_" } |
 Set-Content -LiteralPath "$out/source.sha256" -Encoding ascii
