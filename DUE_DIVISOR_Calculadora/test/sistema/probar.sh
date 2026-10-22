#!/bin/bash
# Compila el sketch real en el PC y ejecuta todos los escenarios del sistema.
# Necesita g++ (C++17) y python3. Uso: ./probar.sh [escenario...]
set -e
cd "$(dirname "$0")"
python3 prototipos.py ../../DUE_DIVISOR_Calculadora.ino > prototipos.h
g++ -std=c++17 -O2 -pthread -Wall -Wno-unused-function -Wno-unused-variable \
    -Istubs -o sistema sistema.cpp
TMP=$(mktemp -d)
ESC=("$@")
[ ${#ESC[@]} -eq 0 ] && ESC=(memoria reinicio calculadora sync_suave sync_clasico transiciones respuesta backlash_inv manual seguridad prueba_acel ruido avisos)
total=0; mal=0
for e in "${ESC[@]}"; do
  total=$((total+1))
  case $e in
    memoria)  FLASH_SALIDA=$TMP/flash.bin ./sistema $e || mal=$((mal+1)) ;;
    reinicio) FLASH_ENTRADA=$TMP/flash.bin ./sistema $e || mal=$((mal+1)) ;;
    *)        ./sistema $e || mal=$((mal+1)) ;;
  esac
  echo
done
rm -rf "$TMP"
echo "=== $total escenarios, $mal con fallos ==="
[ $mal -eq 0 ]
