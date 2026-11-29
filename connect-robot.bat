@echo off
echo Connecting to REV Control Hub over Wi-Fi (192.168.43.1:5555)...
"%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe" connect 192.168.43.1:5555
pause
