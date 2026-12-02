#!/usr/bin/env bash
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LD_LIBRARY_PATH="/soc/lib:/opt/MVS/lib/aarch64:/usr/local/lib:/usr/lib/aarch64-linux-gnu:/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
status=0

require_file() {
    if [ ! -f "$1" ]; then
        echo "[MISSING] $1"
        status=1
    fi
}

for path in \
    /soc/lib/libax_engine.so \
    /soc/lib/libax_sys.so \
    /soc/lib/libax_interpreter.so \
    /opt/MVS/lib/aarch64/libMvCameraControl.so \
    "$ROOT/bin/infantry" \
    "$ROOT/bin/ax_engine_smoke" \
    "$ROOT/config/AXModel/infantry_v8n_20260726.axmodel" \
    "$ROOT/config/json/detect.json" \
    "$ROOT/config/json/sensors.json" \
    "$ROOT/config/json/track.json" \
    "$ROOT/samples/infantry_bgr_640x480.bin"; do
    require_file "$path"
done

for exe in "$ROOT/bin/infantry" "$ROOT/bin/ax_engine_smoke"; do
    if [ ! -f "$exe" ]; then
        continue
    fi
    echo "[LDD] $exe"
    if ! output="$(ldd "$exe" 2>&1)"; then
        echo "$output"
        status=1
        continue
    fi
    if grep -q 'not found' <<<"$output"; then
        grep 'not found' <<<"$output"
        status=1
    else
        echo "  all dynamic libraries resolved"
    fi
done

model="$ROOT/config/AXModel/infantry_v8n_20260726.axmodel"
if [ -f "$model" ] && command -v sha256sum >/dev/null; then
    expected="89a8fefd4d9deae036d67aa89f1abc5722e478e6c68c6b570d1bf2afa9c9c800"
    actual="$(sha256sum "$model" | cut -d' ' -f1)"
    if [ "$actual" != "$expected" ]; then
        echo "[MODEL SHA256 MISMATCH] $actual"
        status=1
    else
        echo "[MODEL] SHA256 OK"
    fi
fi

sample="$ROOT/samples/infantry_bgr_640x480.bin"
if [ -f "$sample" ] && [ "$(stat -c %s "$sample")" != "921600" ]; then
    echo "[SAMPLE] expected 921600 bytes"
    status=1
fi

if [ "$status" -eq 0 ]; then
    echo "ENV CHECK PASSED"
else
    echo "ENV CHECK FAILED: install/use the validated AX650 base environment before running."
fi
exit "$status"
