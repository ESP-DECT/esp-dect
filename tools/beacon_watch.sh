#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# Run the ESP beacon (registration open) and watch the carrier with a HackRF (hackrf_transfer) for our beacon and
# handset (PP) packets, decoded by host/dect_file (make -C host dect_file).
# usage: tools/beacon_watch.sh <seconds> [txgain] [carrier] [slot]; PPB (crystal correction, default 0), MODE (beacon|fp),
# OUT (log directory, default a new temporary one)
set -u
SECS=${1:-300}; G=${2:-8}; C=${3:-0}; SL=${4:-4}
S=${OUT:-$(mktemp -d)}
echo "logs in $S"
cd "$(dirname "$0")/.."
FK=$(( 1897344 - C * 1728 + 2000 ))
python3 tools/esp_cmd.py -t$((SECS + 60)) "ppb ${PPB:-0}" "${MODE:-beacon} $C $( [ "${MODE:-beacon}" = beacon ] && echo "$SL " )$SECS $G open" > $S/watch_esp.log 2>&1 &
sleep 2
: > $S/watch.log
end=$(( $(date +%s) + SECS - 6 ))
while [ "$(date +%s)" -lt "$end" ]; do
  hackrf_transfer -r $S/w.iq -f ${FK}000 -s 16000000 -l 32 -g 30 -a 0 -n 80000000 >/dev/null 2>&1
  host/dect_file $S/w.iq 16e6 -2e6 4 > $S/w.txt 2>/dev/null
  ours=$(grep -c "FP .*\(0123456780\|Qt\)" $S/w.txt)
  echo "$(date +%T) our beacon packets: $ours, other: $(grep -vc 'FP .*\(0123456780\|Qt\)' $S/w.txt)" >> $S/watch.log
  grep -m2 "FP .*0123456780" $S/w.txt | sed 's/^/ref /' >> $S/watch.log
  grep -v "FP .*\(0123456780\|Qt\)" $S/w.txt >> $S/watch.log
  rm -f $S/w.iq
done
wait
echo done >> $S/watch.log
