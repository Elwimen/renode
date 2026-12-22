#!/bin/bash
# run1.sh SECONDS : boot the firmware headless for SECONDS of virtual time and summarise the log.
# EXTRA="monitor commands;" are run before quitting. RENODE overrides the Renode binary.
cd "$(dirname "$0")"
RENODE=${RENODE:-../renode}
mkdir -p out
./make_sd.sh
timeout ${TMO:-300} "$RENODE" --console --plain --disable-xwt -e "i @$(pwd)/scripts/h4.resc; emulation RunFor \"${1:-1}\"; cpu PC; ${EXTRA} q" 2>&1 | head -c 30000000 > out/run.log
grep -v '^\s*at ' out/run.log | grep -E 'rror|xception' | head -5
echo "--- unmapped accesses:"; grep -oE '(Read|Write)[A-Za-z]* (from|to) non existing peripheral at 0x[0-9A-Fa-f]+' out/run.log | sort | uniq -c | sort -rn | head -20
echo "--- warnings:"; grep -oE '\[WARNING\] [a-zA-Z0-9.]+: .{0,90}' out/run.log | sed -E 's/\(([0-9]+)\)$//; s/0x[0-9A-Fa-f]{6,}/ADDR/g' | sort | uniq -c | sort -rn | head -20
echo "--- PC:"; grep -E '^0x[0-9a-f]+$' out/run.log
