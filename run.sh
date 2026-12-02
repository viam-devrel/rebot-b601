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
if [ ! -f "$STAMP" ] || [ requirements.txt -nt "$STAMP" ]; then
    rm -rf "$VENV"
    if command -v uv >/dev/null 2>&1; then
        uv venv "$VENV"
        uv pip install -p "$VENV/bin/python" -r requirements.txt
    else
        python3 -m venv "$VENV"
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
