#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash

cd "$HOME/navigation_diagnostics"

NAME="demo_$(date +%Y%m%d_%H%M%S)"

python3 - "$NAME" <<'PY'
from pathlib import Path
import shutil
import sys
import ast

src = Path("phase15j")
dst = Path(sys.argv[1])
dst.mkdir(exist_ok=False)

for p in src.iterdir():
    if p.is_file() and (
        p.suffix in (".py", ".rviz", ".yaml", ".xml", ".config")
        or p.name in ("project.sha256", "offline-passed.ready")
    ):
        shutil.copy2(p, dst / p.name)

for p in dst.glob("*.py"):
    s = p.read_text().replace("phase15j", dst.name)
    ast.parse(s)
    p.write_text(s)

print("Demo directory:", dst.resolve())
print("PASS: Fresh demo prepared")
PY

cd "$NAME"

sha256sum -c project.sha256

python3 -u run.py 2>&1 | tee supervisor.log
