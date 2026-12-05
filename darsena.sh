#!/usr/bin/env bash
# Dársena local en Linux y macOS: compila la web y la sirve en http://localhost:5190 (con aislamiento COOP/COEP) y
# abre el navegador. Necesita Node.js 22 o posterior. La primera vez instala las dependencias.
#   ./darsena.sh [--puerto 5190] [--sin-navegador]
set -e
cd "$(dirname "$0")"
if ! command -v node >/dev/null; then echo "Dársena necesita Node.js 22 o posterior: https://nodejs.org"; exit 1; fi
if [ "$(node -p 'process.versions.node.split(".")[0]')" -lt 22 ]; then echo "Dársena necesita Node.js 22 o posterior (tienes $(node -v))"; exit 1; fi
[ -d node_modules ] || { echo "· instalando dependencias (solo la primera vez)"; npm ci --no-audit --no-fund; }
exec npm run local -- "$@"
