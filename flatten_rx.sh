#!/bin/bash
OUT="src_rx.txt"
rm -f "$OUT"

for f in Makefile inc/*.h inc/*.hpp src/*.c src/*.cpp ../irq/spc.c; do
    if [ -f "$f" ]; then
        echo "================================================================================" >> "$OUT"
        echo "FILE: $f" >> "$OUT"
        echo "================================================================================" >> "$OUT"
        cat "$f" >> "$OUT"
        echo "" >> "$OUT"
    fi
done

echo "Flattened cleanly to $OUT"
EOF