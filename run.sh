#!/usr/bin/env bash
# Viam module entrypoint: bootstrap a venv on first run, then exec the module.
#
#   ./run.sh <socket-path>   normal viam-server invocation
#   ./run.sh --check         bootstrap only, then verify the module imports (CI)
set -euo pipefail
cd "$(dirname "$0")"

VENV=".venv"
STAMP="$VENV/.deps-installed"
# The install only counts once the stamp exists: a process killed mid-install
# (viam-server restart racing a version upgrade) otherwise leaves a venv with a
# python but no packages, and every later start dies on import.
# motorbridge ships Linux/macOS wheels for CPython 3.10-3.13 only; on 3.14+ pip
# falls back to its sdist, which needs a Rust build and fails.
if [ ! -f "$STAMP" ] || [ requirements.txt -nt "$STAMP" ]; then
    rm -rf "$VENV"
    if command -v uv >/dev/null 2>&1; then
        uv venv --python ">=3.10,<3.14" "$VENV"
        uv pip install -p "$VENV/bin/python" -r requirements.txt
    else
        PY=python3
        for v in 3.13 3.12 3.11 3.10; do
            if command -v "python$v" >/dev/null 2>&1; then PY="python$v"; break; fi
        done
        "$PY" -m venv "$VENV"
        "$VENV/bin/pip" install -r requirements.txt
    fi
    touch "$STAMP"
fi

# macOS + PEAK PCAN-USB (B601-RS): motorbridge dlopens the MacCAN runtime by bare
# name only, so point the loader at the usual install location.
if [ "$(uname)" = "Darwin" ] && [ -f /usr/local/lib/libPCBUSB.dylib ]; then
    export DYLD_LIBRARY_PATH="/usr/local/lib${DYLD_LIBRARY_PATH:+:$DYLD_LIBRARY_PATH}"
fi

if [ "${1:-}" = "--check" ]; then
    exec "$VENV/bin/python" -c "import src.main; from src.rebot_b601.arm import B601Arm; assert not B601Arm.__abstractmethods__, sorted(B601Arm.__abstractmethods__); print('rebot-b601 module OK')"
fi

exec "$VENV/bin/python" -m src.main "$@"
