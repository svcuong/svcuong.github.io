@echo off
rem Nhay dup file nay de cap nhat so trich dan tu Google Scholar va build lai trang.
chcp 65001 >nul
set PYTHONIOENCODING=utf-8
cd /d "%~dp0"
python tools\scholar.py
echo.
pause
