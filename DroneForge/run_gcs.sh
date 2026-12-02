#!/usr/bin/env bash
# Start the GCS from this folder:  ./run_gcs.sh            (auto-picks the CP2102 radio dongle if plugged in, and connects)
#                                  ./run_gcs.sh --sim ...  (any nimbus_gcs option is passed through; --port overrides the auto pick)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$HERE/software/pc" || exit 1
ARGS=("$@")
if [[ " $* " != *" --port "* ]]; then
    PORT=$(ls /dev/serial/by-id/usb-Silicon_Labs_CP2102*-port0 2>/dev/null | head -n1)
    [[ -n "$PORT" ]] && ARGS=(--port "$PORT" --connect "${ARGS[@]}") || echo "run_gcs.sh: no CP2102 dongle found, starting disconnected" >&2
fi
exec python3 -m nimbus_gcs "${ARGS[@]}"
