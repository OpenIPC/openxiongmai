#!/bin/sh
# SPDX-License-Identifier: MIT
# Hardware smoke test of the encoder stack on an XM530/XM550 camera: encodes
# there with xmvenc-test and xmmpi-venc-test, and decodes here.
#
#   ./smoke.sh [-s WxH] ssh root@camera
#
# The words after the options are the command that runs a shell command on the
# camera. -s is the size of VI channel 0, majestic's main stream (1920x1080).
# Needs ffmpeg and ffprobe here, both tools built, and majestic running there,
# which is stopped for the test and started again. Nothing is written to the
# camera's flash. Exits 0 when every line says ok.
size=1920x1080
if [ "$1" = -s ]; then
  size=$2
  shift 2
fi
[ $# -gt 0 ] || { sed -n '3,13p' "$0"; exit 2; }
case $size in
*[!0-9x]* | x* | *x | *x*x*) size= ;;
*x*) ;;
*) size= ;;
esac
[ "$size" ] || { echo "-s takes WxH" >&2; exit 2; }
W=${size%x*} H=${size#*x}
here=$(cd "$(dirname "$0")" && pwd)
dir=$(mktemp -d) || exit 1
fail=0
finish() {
  ret=$?
  rm -rf "$dir"
  if ! "$@" "rm -rf /tmp/smoke; /etc/init.d/S95majestic start; sleep 2
             pidof majestic" >/dev/null 2>&1 </dev/null; then
    echo "FAIL majestic does not run again" >&2
    ret=1
  fi
  exit $ret
}
trap 'finish "$@"' EXIT
trap 'exit 1' INT TERM

"$@" "mkdir -p /tmp/smoke" </dev/null || exit 1
for t in "$here/xmvenc-test" "$here/../xmmpi-venc-test/xmmpi-venc-test"; do
  [ -x "$t" ] || { echo "$t is not built" >&2; exit 1; }
  "$@" "cat > /tmp/smoke/${t##*/}; chmod +x /tmp/smoke/${t##*/}" <"$t" || exit 1
done
# A start resets MMZ, whose blocks can't grow: the largest pictures first
"$@" "/etc/init.d/S95majestic restart; sleep 12; /etc/init.d/S95majestic stop
  while pidof majestic; do sleep 1; done" >/dev/null 2>&1 </dev/null

# check <name> <codec> <width> <height> <frames> <command>: the command writes
# /tmp/smoke/out. "60+" frames are 60 or more: a stop leaves those queued.
check() {
  name=$1 want=$2,$3,$4 frames=$5 cmd=$6
  shift 6
  if ! "$@" "cd /tmp/smoke && rm -f out && $cmd" >"$dir/log" 2>&1 </dev/null ||
     ! "$@" "cat /tmp/smoke/out" >"$dir/out" 2>/dev/null </dev/null; then
    echo "FAIL $name: $(tail -n 1 "$dir/log")"
    fail=1
    return
  fi
  got=$(ffprobe -v error -count_frames -show_entries \
    stream=codec_name,width,height,nb_read_frames -of csv=p=0 "$dir/out")
  errors=$(ffmpeg -v error -err_detect explode -i "$dir/out" -f null - 2>&1 | grep -c .)
  n=${got##*,}
  case $frames in
  *+) [ "${n:-0}" -ge "${frames%+}" ] 2>/dev/null && frames=$n ;;
  esac
  want=$want,$frames
  if [ "$got" = "$want" ] && [ "$errors" = 0 ]; then
    echo "ok   $name: $got, $(wc -c <"$dir/out") bytes"
  else
    echo "FAIL $name: $got, not $want; $errors decoder messages"
    fail=1
  fi
}

T=./xmvenc-test M=./xmmpi-venc-test
check "H.264 CAVLC, fixed QP" h264 1280 720 30 "$T -w 1280 -h 720 -q 30 -n 30 -g 15 -o out" "$@"
check "H.264 CABAC, bitrate, VUI and SEI" h264 1280 720 30 "$T -w 1280 -h 720 -c -b 1000 -n 30 -g 15 -t -u hello -o out" "$@"
if grep -qa 'xmvenc-test texthello' "$dir/out"; then
  echo "ok   the SEI's text is there"
else
  echo "FAIL no SEI text"; fail=1
fi
check "JPEG" mjpeg 1280 720 1 "$T -w 1280 -h 720 -j 80 -o out" "$@"
check "H.265, bitrate" hevc 1280 720 30 "$T -H -w 1280 -h 720 -b 1000 -n 30 -g 15 -o out" "$@"
check "H.264 from VI, pipe" h264 "$W" "$H" 60 "$T -v 0 -p -c -b 2000 -n 60 -g 40 -o out" "$@"
check "H.265 from VI, pipe" hevc "$W" "$H" 60 "$T -H -v 0 -p -b 2000 -n 60 -g 40 -o out" "$@"
check "XM_MPI_VENC H.264 and JPEG" h264 "$W" "$H" 60+ "rm -f /tmp/mpi.jpg; $M -w $W -h $H -j -n 60 -o out" "$@"
# its JPEG of the same run
check "XM_MPI_VENC, the JPEG" mjpeg "$W" "$H" 1 "mv /tmp/mpi.jpg out" "$@"
check "XM_MPI_VENC H.265" hevc "$W" "$H" 60+ "$M -w $W -h $H -H -n 60 -o out" "$@"
exit $fail
