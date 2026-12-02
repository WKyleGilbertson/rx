#!/bin/bash
set -euo pipefail
shopt -s nullglob

OUT="src_rx.txt"
rm -f "$OUT"

FILES=(
    AGENTS.md
    Makefile
    docs/*.md
    systemd/*.service
    inc/*.h
    inc/*.hpp
    src/*.c
    src/*.cpp
    tests/*.h
    tests/*.hpp
    tests/*.c
    tests/*.cpp
    tools/*.py
    ../irq/spc.c
)

{
    echo "================================================================================"
    echo "L1IF SNAPSHOT MANIFEST"
    echo "================================================================================"
    echo "Generated : $(date -u +"%Y-%m-%dT%H:%M:%SZ")"
    echo "Host/Path : $(hostname):$(pwd)"
    echo "Git Branch: $(git rev-parse --abbrev-ref HEAD 2>/dev/null || echo 'unknown')"
    echo "Git Commit: $(git rev-parse HEAD 2>/dev/null || echo 'unknown')"
    echo "Git Describe: $(git describe --always --dirty --tags 2>/dev/null || echo 'unknown')"
    if [ -d /proc/device-tree/chosen/overlays ]; then
        GW_VER=$(tr -d '\0' < /proc/device-tree/chosen/overlays/L1IF-CAPE-GATEWARE 2>/dev/null || \
                 tr -d '\0' < /proc/device-tree/chosen/overlays/DEFAULT-CAPE-GATEWARE 2>/dev/null || \
                 echo "unknown")
        echo "Gateware  : $GW_VER"
    fi
    echo ""
    echo "--- Recent Commits (last 5) ---"
    git log -n 5 --oneline 2>/dev/null || true
    echo ""
    echo "--- Working Tree Status (git status -s) ---"
    git status -s 2>/dev/null || true
    echo ""
    echo "--- File Manifest (Line Count | Blob SHA-1 | Path) ---"
    for f in "${FILES[@]}"; do
        if [ -f "$f" ]; then
            LINES=$(awk 'END {print NR}' "$f")
            BLOB=$(git hash-object "$f" 2>/dev/null | cut -c1-10 || echo "untracked")
            printf "%6d lines | %10s | %s\n" "$LINES" "$BLOB" "$f"
        fi
    done
    echo ""
} >> "$OUT"

for f in "${FILES[@]}"; do
    if [ -f "$f" ]; then
        LINES=$(awk 'END {print NR}' "$f")
        BLOB=$(git hash-object "$f" 2>/dev/null | cut -c1-10 || echo "untracked")
        echo "================================================================================" >> "$OUT"
        echo "FILE: $f (Lines: $LINES | Blob: $BLOB)" >> "$OUT"
        echo "================================================================================" >> "$OUT"
        cat "$f" >> "$OUT"
        [ -n "$(tail -c1 "$f")" ] && echo "" >> "$OUT"
    fi
done

echo "Flattened cleanly to $OUT ($(awk 'END {print NR}' "$OUT") total lines)"
