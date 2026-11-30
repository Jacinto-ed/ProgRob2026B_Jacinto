#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
bash -n "$ROOT/INICIAR.sh"
cd "$ROOT/workspace/src/forkbot_final"
python3 - <<'PY'
from pathlib import Path
import ast
for p in Path('.').rglob('*.py'):ast.parse(p.read_text(),filename=str(p))
print('PASS: sintaxis Python y Bash')
PY
python3 tests/check_core.py
python3 tests/check_warehouse.py
