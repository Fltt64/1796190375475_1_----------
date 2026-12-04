@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo.
echo   校园最短路径导航系统 - 正在启动后端...
echo   浏览器会自动打开 http://localhost:8080/
echo   关闭本窗口即停止服务（或按 Ctrl+C）
echo.
start "" /b cmd /c "timeout /t 2 >nul & start http://localhost:8080/"
main_msvc.exe --serve
pause
