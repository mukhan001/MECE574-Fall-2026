@echo off
REM Bir kere calistir: proje klasorune .venv kurar ve numpy + robodk yukler.
REM RoboDK'daki "Scenario 1/2/3", "Stop", "Reset cell" programlari bu .venv'i otomatik bulur.
cd /d "%~dp0"

where py >nul 2>nul
if %errorlevel%==0 (
    py -3 -m venv .venv
) else (
    python -m venv .venv
)
if not exist ".venv\Scripts\python.exe" (
    echo.
    echo [HATA] Python bulunamadi. python.org'dan Python 3 kur ^(kurulumda "Add python.exe to PATH" isaretle^), sonra bu dosyayi tekrar calistir.
    pause
    exit /b 1
)

".venv\Scripts\python.exe" -m pip install --upgrade pip
".venv\Scripts\python.exe" -m pip install numpy robodk
".venv\Scripts\python.exe" -c "import numpy, robodk; print('OK: numpy', numpy.__version__)"
if %errorlevel% neq 0 (
    echo [HATA] Paketler kurulamadi, yukaridaki hataya bak.
    pause
    exit /b 1
)

echo.
echo Kurulum tamam. Simdi bu klasordeki "CNC Machine Tending Cell.rdk" dosyasina cift tikla.
pause
