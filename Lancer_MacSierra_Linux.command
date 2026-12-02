#!/bin/bash
cd "$(dirname "$0")"

echo "========================================================"
echo "  IA-ROTATION OSC - BEHRINGER WING (macOS / Linux)"
echo "========================================================"

# Utilise python3.9 en priorité sur macOS High Sierra, sinon python3
if command -v python3.9 &> /dev/null; then
    PY_BIN="python3.9"
elif command -v python3 &> /dev/null; then
    PY_BIN="python3"
else
    echo "[ERREUR] Python 3 n'est pas installe."
    read -p "Appuyez sur Entree..."
    exit 1
fi

echo "Python detecte : $($PY_BIN --version)"

if [ ! -d ".venv_mac" ]; then
    echo "Creation de l'environnement virtuel local..."
    $PY_BIN -m venv .venv_mac
fi

source .venv_mac/bin/activate

if ! python -c "import kivy, pythonosc" &> /dev/null; then
    echo "Installation de Kivy (compatible macOS 10.13) et python-osc..."
    pip install --upgrade pip
    if [[ "$OSTYPE" == "darwin"* ]]; then
        pip install "kivy==2.1.0" python-osc
    else
        pip install kivy python-osc
    fi
fi

echo "Demarrage de IA-RotationOSC..."
python IA_chaseRotationOSC.py
read -p "Application fermee. Appuyez sur Entree..."
