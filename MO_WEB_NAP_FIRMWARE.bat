@echo off
chcp 65001 >nul
echo Dang khoi dong Trang Web Nap Firmware 4-in-1 tai http://127.0.0.1:8790/index.html ...
echo Hay cam cap USB tu mach ESP32 2.8" CYD vao may tinh va bam nut NAP FIRMWARE tren Chrome/Edge!
start "" "http://127.0.0.1:8790/index.html"
python -m http.server 8790 --bind 127.0.0.1 --directory "%~dp0web"
