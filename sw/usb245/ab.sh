#!/bin/bash
# ab.sh <tag> <extra stream args...>: stream BBB, N (default 12) grabs, print speck totals. Needs grabwatch.py running on $GRABTMP/stream.log (default /tmp/sc64grab); grabs are triggered by fake JOY lines.
HERE=$(cd "$(dirname "$0")" && pwd); S=${GRABTMP:-/tmp/sc64grab}; mkdir -p $S; L=$S/stream.log; TAG=$1; shift
cd $HERE; export PATH=~/GBSC-Pro-I2C-wt/tools-venv/bin:$PATH
pkill -f run.sh; pkill -f stream.py; sleep 3
(nohup caffeinate -is ./run.sh ~/Movies/bbb/bbb-30s-1080p60.mp4 --interlaced --dct L --loop --anamorphic --port usb245 "$@" >> $L 2>&1 &)
sleep 12; n0=$(grep -c GRAB $S/grab.log)
for i in $(seq ${N:-12}); do echo "N64: JOY 2000" >> $L; sleep 0.2; echo "N64: JOY 0000" >> $L; sleep 2.3; done
sleep 1; files=$(grep GRAB $S/grab.log | tail -n +$((n0+1)) | awk '{print $3}')
python $HERE/speck.py $files | awk -v t=$TAG '{s+=$3; f+=$5} END {printf "%s: specks %d per Mpx %.1f (%d grabs)\n", t, s, s/f*1e6, NR}'
