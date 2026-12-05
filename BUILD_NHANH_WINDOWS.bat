@echo off
chcp 65001 >nul
setlocal
echo ============================================================================
echo  BUILD FIRMWARE 4-IN-1 (ILI9341 ^& ST7789) TRONG DUONG DAN ASCII AN TOAN
echo  (Tranh loi xtensa-esp32-elf-g++ khi thu muc chua dau Tieng Viet)
echo ============================================================================

set "SRC_DIR=%~dp0"
set "WORK_DIR=%TEMP%\esp32_zte4000_klara_4in1_build"

if not exist "%WORK_DIR%" mkdir "%WORK_DIR%"
robocopy "%SRC_DIR%include" "%WORK_DIR%\include" /MIR /NFL /NDL /NJH /NJS >nul
robocopy "%SRC_DIR%src" "%WORK_DIR%\src" /MIR /NFL /NDL /NJH /NJS >nul
copy /Y "%SRC_DIR%platformio.ini" "%WORK_DIR%\platformio.ini" >nul

pushd "%WORK_DIR%"
pio run -e cyd_ili9341
if errorlevel 1 (
    echo [LOI] Build cyd_ili9341 that bai!
    popd
    exit /b 1
)

pio run -e cyd_st7789
if errorlevel 1 (
    echo [LOI] Build cyd_st7789 that bai!
    popd
    exit /b 1
)
popd

if not exist "%SRC_DIR%release_bins" mkdir "%SRC_DIR%release_bins"
if not exist "%SRC_DIR%web\firmware\ili9341" mkdir "%SRC_DIR%web\firmware\ili9341"
if not exist "%SRC_DIR%web\firmware\st7789" mkdir "%SRC_DIR%web\firmware\st7789"

set "BOOT_APP0=%USERPROFILE%\.platformio\packages\framework-arduinoespressif32\tools\partitions\boot_app0.bin"

copy /Y "%WORK_DIR%\.pio\build\cyd_ili9341\bootloader.bin" "%SRC_DIR%web\firmware\ili9341\" >nul
copy /Y "%WORK_DIR%\.pio\build\cyd_ili9341\partitions.bin" "%SRC_DIR%web\firmware\ili9341\" >nul
copy /Y "%BOOT_APP0%" "%SRC_DIR%web\firmware\ili9341\boot_app0.bin" >nul
copy /Y "%WORK_DIR%\.pio\build\cyd_ili9341\firmware.bin" "%SRC_DIR%web\firmware\ili9341\" >nul

copy /Y "%WORK_DIR%\.pio\build\cyd_st7789\bootloader.bin" "%SRC_DIR%web\firmware\st7789\" >nul
copy /Y "%WORK_DIR%\.pio\build\cyd_st7789\partitions.bin" "%SRC_DIR%web\firmware\st7789\" >nul
copy /Y "%BOOT_APP0%" "%SRC_DIR%web\firmware\st7789\boot_app0.bin" >nul
copy /Y "%WORK_DIR%\.pio\build\cyd_st7789\firmware.bin" "%SRC_DIR%web\firmware\st7789\" >nul

python "%USERPROFILE%\.platformio\packages\tool-esptoolpy\esptool.py" --chip esp32 merge_bin -o "%SRC_DIR%release_bins\ESP32_4in1_ZTE_Klara_cyd_ili9341_merged_0x0.bin" --flash_mode dio --flash_freq 40m --flash_size 4MB 0x1000 "%WORK_DIR%\.pio\build\cyd_ili9341\bootloader.bin" 0x8000 "%WORK_DIR%\.pio\build\cyd_ili9341\partitions.bin" 0xe000 "%BOOT_APP0%" 0x10000 "%WORK_DIR%\.pio\build\cyd_ili9341\firmware.bin"
python "%USERPROFILE%\.platformio\packages\tool-esptoolpy\esptool.py" --chip esp32 merge_bin -o "%SRC_DIR%release_bins\ESP32_4in1_ZTE_Klara_cyd_st7789_merged_0x0.bin" --flash_mode dio --flash_freq 40m --flash_size 4MB 0x1000 "%WORK_DIR%\.pio\build\cyd_st7789\bootloader.bin" 0x8000 "%WORK_DIR%\.pio\build\cyd_st7789\partitions.bin" 0xe000 "%BOOT_APP0%" 0x10000 "%WORK_DIR%\.pio\build\cyd_st7789\firmware.bin"

copy /Y "%SRC_DIR%release_bins\*.bin" "%SRC_DIR%web\firmware\" >nul

echo [HOAN TAT] Da xuat day du file .bin trong release_bins\ va web\firmware\!
endlocal
