$ErrorActionPreference = "Stop"
$binDir = (Get-ChildItem "C:\ST\STM32CubeIDE_1.15.0" -Recurse -Filter "arm-none-eabi-g++.exe" | Select-Object -First 1).DirectoryName
$gpp = Join-Path $binDir "arm-none-eabi-g++.exe"
$gcc = Join-Path $binDir "arm-none-eabi-gcc.exe"
$objcopy = Join-Path $binDir "arm-none-eabi-objcopy.exe"
$size = Join-Path $binDir "arm-none-eabi-size.exe"

$root = "C:\Users\Ali\.gemini\antigravity\scratch\webhil-studio\firmware_stm32f407_usb"
$cmsis1 = "C:/Users/Ali/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.3/Drivers/CMSIS/Device/ST/STM32F4xx/Include"
$cmsis2 = "C:/Users/Ali/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.3/Drivers/CMSIS/Include"
$build = "$root\build"

$cflags = @("-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "-mthumb", "-DSTM32F407xx", "-DSTM32F407VGTx", "-DSTM32", "-O2", "-ffunction-sections", "-fdata-sections", "-Wall")
$cxxflags = $cflags + @("-std=gnu++14", "-fno-exceptions", "-fno-rtti", "-fno-use-cxa-atexit", "-I$root\Src", "-I$cmsis1", "-I$cmsis2")

& $gcc @cflags -x assembler-with-cpp -c "$root\Startup\startup_stm32f407vgtx.s" -o "$build\startup.o"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $gcc @cflags -std=gnu11 -c "$root\Src\syscalls.c" -o "$build\syscalls.o"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $gcc @cflags -std=gnu11 -c "$root\Src\sysmem.c" -o "$build\sysmem.o"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $gpp @cxxflags -c "$root\Src\usb_cdc_fs.cpp" -o "$build\usb_cdc_fs.o"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $gpp @cxxflags -c "$root\Src\main.cpp" -o "$build\main.o"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& $gpp -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb "-T$root\STM32F407VGTX_FLASH.ld" --specs=nosys.specs --specs=nano.specs "-Wl,--gc-sections" "-Wl,-Map=$build\webhil_stm32f407_usb.map" "$build\startup.o" "$build\syscalls.o" "$build\sysmem.o" "$build\usb_cdc_fs.o" "$build\main.o" -lc -lm -lstdc++ -lsupc++ -o "$build\webhil_stm32f407_usb.elf"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& $objcopy -O binary "$build\webhil_stm32f407_usb.elf" "$build\webhil_stm32f407_usb.bin"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $size "$build\webhil_stm32f407_usb.elf"
