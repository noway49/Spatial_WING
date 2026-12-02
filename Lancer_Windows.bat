@echo off
cd /d "%~dp0"
echo ========================================================
echo   IA-ROTATION OSC - BEHRINGER WING (Mode PC Windows)
echo ========================================================

python --version >nul 2>&1
if errorlevel 1 (
    echo [ERREUR] Python n'est pas installe sur ce PC.
    echo Telechargez Python depuis https://python.org
    echo (Pensez a cocher "Add Python to PATH" lors de l'installation)
    pause
    exit /b
)

echo Verification des dependances (Kivy & python-osc)...
python -c "import kivy, pythonosc" >nul 2>&1
if errorlevel 1 (
    echo Installation de Kivy et python-osc en cours...
    python -m pip install --upgrade pip
    python -m pip install kivy python-osc
)

echo Demarrage de IA-RotationOSC...
python IA_chaseRotationOSC.py
pause
