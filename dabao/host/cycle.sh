#!/usr/bin/env bash
# Flash one benchmark, run it and return the board to boot1, without touching
# the board.
#
#   cycle.sh <name> <serial-port>
#
# <name> is a directory of dabao/out that holds a blob.uf2; the bare-metal
# image of dabao/build.sh (dabao/out/image/fcbench.uf2) is flashed with it and
# runs it:
#   ap-hal/<test>  the AP_HAL_Baochip tests of ap_hal_baochip (selftest, loop,
#                  rate, drivers, rate-dshot) and the whole vehicle (copter,
#                  copter-full and the other copter cases and variants); a live
#                  case, copter-ramwide-gcs*, runs until its ground station
#                  ends it, see ap_hal_baochip/copter/DEMO.md
#   freertos       the FreeRTOS latency test of dabao/freertos
#   io-baremetal   the I/O timing tests of dabao/io, with the
#                  ekf3-rvfplib-load blob as workload
#   anything else  an ArduPilot library benchmark of dabao/ardupilot.sh, such
#                  as ekf3-rvfplib
#
# Needs the board in boot1's UF2 mode (volume BAOCHIP mounted) with `bootwait`
# enabled, so that the reset at the end stops in boot1 again. macOS only.
set -euo pipefail

[[ $# -eq 2 ]] || {
  echo "usage: $0 <name of a directory in dabao/out> <serial-port>" >&2
  exit 64
}
variant=$1
port=$2
host_dir=$(cd "$(dirname "$0")" && pwd)
out_dir=$host_dir/../out/$variant
image_uf2=$host_dir/../out/image/fcbench.uf2
volume=/Volumes/BAOCHIP

silence=120
if [[ $variant == io-baremetal ]]; then
  images=("$image_uf2" "$host_dir/../out/ekf3-rvfplib-load/blob.uf2")
  command="fcbench io"
  report=$host_dir/../io/report.py
  # the 1 kHz interrupt runs print nothing for about two minutes
  silence=300
  mkdir -p "$out_dir"
  for image in "${images[@]}"; do
    [[ -f $image ]] || {
      echo "error: $image is missing; build the image (dabao/build.sh) and ekf3-rvfplib-load first" >&2
      exit 66
    }
  done
elif [[ $variant == freertos ]]; then
  images=("$image_uf2" "$out_dir/blob.uf2")
  command="fcbench rt"
  report=$host_dir/../freertos/report.py
  # a run prints nothing until it is over; the longest takes about two minutes
  silence=300
  for image in "${images[@]}"; do
    [[ -f $image ]] || {
      echo "error: $image is missing; build the image (dabao/build.sh) and dabao/freertos first" >&2
      exit 66
    }
  done
elif [[ $variant == ap-hal/* ]]; then
  images=("$image_uf2" "$out_dir/blob.uf2")
  command="fcbench rt"
  report=$host_dir/../../ap_hal_baochip/tests/report.py
  # output is kept in memory while a test runs; the longest runs three minutes
  silence=400
  if [[ $variant == ap-hal/copter* ]]; then
    report=$host_dir/../../ap_hal_baochip/copter/copter_report.py
  fi
  if [[ $variant == ap-hal/copter-ramwide-gcs* ]]; then
    # A live case prints nothing until its run ends: after LIVE_SECONDS (as
    # it was built, default 600) or when the ground station ends it.
    report=$host_dir/../../ap_hal_baochip/copter/live/live_report.py
    silence=$((${LIVE_SECONDS:-600} + 120))
  fi
  for image in "${images[@]}"; do
    [[ -f $image ]] || {
      echo "error: $image is missing; build the image (dabao/build.sh) and ap_hal_baochip first" >&2
      exit 66
    }
  done
elif [[ -f $out_dir/blob.uf2 ]]; then
  images=("$image_uf2" "$out_dir/blob.uf2")
  command="fcbench x"
  report=$host_dir/ardupilot_report.py
else
  echo "error: no blob.uf2 in $out_dir; build it first" >&2
  exit 66
fi

# The board re-enumerates under the same port name with another product name.
wait_for_product() { # <usb product name>
  local devices
  for _ in $(seq 1 40); do
    devices=$(ioreg -r -c IOUSBHostDevice -l -w 0)
    if [[ $devices == *"\"USB Product Name\" = \"$1\""* && -e $port ]]; then
      sleep 1
      return 0
    fi
    sleep 0.5
  done
  echo "error: USB device '$1' did not appear on $port" >&2
  exit 1
}

console() {
  uv run "$host_dir/console.py" "$port" "$@"
}

# Software reset through sysctrl's RCURST0 register, from the bare-metal REPL.
# A board whose watchdog has already reset it is in boot1 and needs nothing.
reset_to_boot1() {
  if [[ $(ioreg -r -c IOUSBHostDevice -l -w 0) == *'"USB Product Name" = "Dabao_Baremetal"'* ]]; then
    console --wait 1 "poke 40040080 55aa" >/dev/null
  fi
  wait_for_product Baochip_1x
}

# A board that is running the bare-metal image is sent back to boot1 first.
reset_to_boot1
wait_for_product Baochip_1x
for _ in $(seq 1 20); do
  [[ -d $volume ]] && break
  sleep 0.5
done
for image in "${images[@]}"; do
  # dd in 512-byte blocks: the blocks arrive in order and one at a time.
  # Retried after a remount: on one board the volume refuses to create the
  # second file after the first ("Input/output error").
  for try in 1 2 3 4 5 6; do
    dd if="$image" of="$volume/$(basename "$image")" bs=512 2>"$out_dir/dd.log" && break
    cat "$out_dir/dd.log" >&2
    [[ $try -lt 6 ]] || {
      echo "error: cannot write $(basename "$image") to $volume" >&2
      exit 1
    }
    # A fresh mount: macOS's view of the board's FAT is stale after a file.
    device=$(df "$volume" | awk 'END { print $1 }')
    diskutil unmount "$volume" >/dev/null && diskutil mount "$device" >/dev/null
    sleep 2
  done
  sync
  sleep 2
done
console audit | grep -E "Next stage|attack"
diskutil eject "$volume" >/dev/null
console --wait 1 boot >/dev/null
wait_for_product Dabao_Baremetal

# A run that hangs ends in a watchdog reset or in silence; its log is kept
# and reported all the same.
status=0
uv run "$host_dir/capture.py" --port "$port" --command "$command" --silence "$silence" \
  --out "$out_dir/board.log" >/dev/null || status=1
python3 "$report" "$out_dir" >"$out_dir/report.md" || status=1
head -3 "$out_dir/report.md"
grep -E "^## |identical|MISMATCH|DIFFER|PROBLEM|FAIL" "$out_dir/report.md" || true

sleep 3
reset_to_boot1
if ((status != 0)); then
  echo "$variant did not finish; the board is back in boot1" >&2
  exit 1
fi
echo "$variant done; the board is back in boot1"
