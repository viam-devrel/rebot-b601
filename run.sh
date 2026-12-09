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
# Without uv the fallback is `python -m venv`, which Debian/Ubuntu break by shipping
# ensurepip separately (python3.X-venv), so fetch uv into the module's own folder first.
UV_DIR="$PWD/.uv"
if ! command -v uv >/dev/null 2>&1 && [ -x "$UV_DIR/uv" ]; then PATH="$UV_DIR:$PATH"; fi
if [ ! -f "$STAMP" ] || [ requirements.txt -nt "$STAMP" ]; then
    rm -rf "$VENV"
    if ! command -v uv >/dev/null 2>&1; then
        echo "uv not found; installing it into $UV_DIR"
        if command -v curl >/dev/null 2>&1; then
            curl -LsSf https://astral.sh/uv/install.sh | env UV_INSTALL_DIR="$UV_DIR" UV_NO_MODIFY_PATH=1 sh || true
        elif command -v wget >/dev/null 2>&1; then
            wget -qO- https://astral.sh/uv/install.sh | env UV_INSTALL_DIR="$UV_DIR" UV_NO_MODIFY_PATH=1 sh || true
        fi
        if [ -x "$UV_DIR/uv" ]; then PATH="$UV_DIR:$PATH"; else echo "could not install uv; falling back to python -m venv"; fi
    fi
    if command -v uv >/dev/null 2>&1; then
        uv venv --python ">=3.10,<3.14" "$VENV"
        uv pip install -p "$VENV/bin/python" -r requirements.txt
    else
        PY=python3
        for v in 3.13 3.12 3.11 3.10; do
            if command -v "python$v" >/dev/null 2>&1; then PY="python$v"; break; fi
        done
        if ! "$PY" -m venv "$VENV"; then
            echo "$PY -m venv failed and uv could not be installed: install uv, or $PY-venv (apt install $PY-venv)" >&2
            exit 1
        fi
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
