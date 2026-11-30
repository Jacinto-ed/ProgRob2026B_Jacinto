#!/usr/bin/env bash
set -e
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec bash "$ROOT/INICIAR.sh" v2 --validar --sin-rviz
