#!/usr/bin/env bash
# Fetch the upstream sources this repository builds against into third_party/,
# each at one pinned commit. Nothing in them is modified here, except that the
# board image build (dabao/build.sh) applies dabao/xous/baremetal.patch and
# dabao/io/baremetal-io.patch to third_party/xous-core.
#
#   scripts/fetch-sources.sh          everything
#   scripts/fetch-sources.sh twin     only what the QEMU twin builds need
#                                     (ArduPilot and FreeRTOS)
#
# A source that is already at its pinned commit is left alone; one that is at
# another commit stops the script.
set -euo pipefail

what=${1:-all}
case $what in
  all | twin) ;;
  *)
    echo "usage: $0 [all|twin]" >&2
    exit 64
    ;;
esac

root=$(cd "$(dirname "$0")/.." && pwd)
third_party=$root/third_party
mkdir -p "$third_party"

fetch() { # <directory> <url> <commit>
  local dir=$third_party/$1 url=$2 commit=$3 head
  if [[ -d $dir/.git ]]; then
    head=$(git -C "$dir" rev-parse HEAD)
    if [[ $head != "$commit" ]]; then
      echo "error: $dir is at $head, expected $commit; move it away and run again" >&2
      exit 1
    fi
    echo "$1: already at ${commit:0:12}"
    return
  fi
  echo "$1: fetching ${commit:0:12} from $url"
  git init -q "$dir"
  git -C "$dir" fetch -q --depth 1 "$url" "$commit"
  git -C "$dir" checkout -q --detach FETCH_HEAD
  head=$(git -C "$dir" rev-parse HEAD)
  [[ $head == "$commit" ]] || {
    echo "error: $dir is at $head after the fetch, expected $commit" >&2
    exit 1
  }
}

# ArduPilot, tag Copter-4.7.2. Of its submodules only MAVLink is needed (the
# message definitions and the generator of the C headers).
fetch ardupilot https://github.com/ArduPilot/ardupilot.git \
  fb773567896014da007bca58358704d4a0d8516f
git -C "$third_party/ardupilot" submodule --quiet update --init --recursive --depth 1 \
  modules/mavlink

# FreeRTOS kernel, tag V11.3.3.
fetch freertos-kernel https://github.com/FreeRTOS/FreeRTOS-Kernel.git \
  89592801dd8b73329a7583719b7e3567b50910e5

if [[ $what == all ]]; then
  # xous-core: the signed bare-metal image for the Dabao is built from it.
  fetch xous-core https://github.com/betrusted-io/xous-core.git \
    0b8b7b8d51e24314f04461e7865869506c1cdf63
  # xous-core's image signing tool embeds `git describe`, which needs a tag.
  if ! git -C "$third_party/xous-core" rev-parse -q --verify refs/tags/v0.0.0 >/dev/null; then
    git -C "$third_party/xous-core" -c user.name=fetch -c user.email=fetch@localhost \
      -c tag.gpgSign=false tag -a v0.0.0 -m "local tag so that xous-sign-image can embed a version"
  fi
fi

echo "sources are in $third_party"
