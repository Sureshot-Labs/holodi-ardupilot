# Run inside the pinned toolchain shell: `nix develop -c just <recipe>`.

root := justfile_directory()
recommended := "copter-ramwide-fxp-fastsf-fastm-micro"
demo := "copter-ramwide-gcs-fxp-fastsf-fastm-micro"

default:
    @just --list

# Fetch the pinned upstream sources into third_party/ (`just fetch twin`: ArduPilot and FreeRTOS only).
fetch what="all":
    {{ root }}/scripts/fetch-sources.sh {{ what }}

# Build one case and run it in the QEMU twin (see ap_hal_baochip/build.sh for the case names).
build case=recommended:
    {{ root }}/ap_hal_baochip/build.sh {{ case }}

# Build the ground-station demo case and run its twin.
demo-build:
    {{ root }}/ap_hal_baochip/build.sh {{ demo }}

# Fly the demo's command sequence against the twin, with checks; extra arguments go to twin_gcs.py.
demo-twin *args="":
    uv run {{ root }}/ap_hal_baochip/copter/live/twin_gcs.py {{ root }}/dabao/out/ap-hal/{{ demo }} {{ args }}

# Build the signed bare-metal image that starts a case on a Dabao (needs Rust, not the nix shell).
board-image:
    {{ root }}/dabao/build.sh

# Flash a built case, run it on the board and write its report. Run outside the nix shell.
board-run port case=recommended:
    {{ root }}/dabao/host/cycle.sh ap-hal/{{ case }} {{ port }}

# Host test of the quadcopter model and the bit-for-bit checks of the -micro items.
test:
    {{ root }}/ap_hal_baochip/copter/live/test/run.sh
    {{ root }}/ap_hal_baochip/copter/micro/test/run.sh

# ArduCopter's EKF3, attitude control and IMU processing as instruction-count benchmarks
# (harness/benches/ardupilot/README.md). `bench` is ekf3, control or imu.
ardupilot bench="" variant="":
    {{ root }}/harness/benches/ardupilot/run.sh {{ bench }} {{ variant }}

# Build release/: the board image and the two cases, with SHA256SUMS (needs Rust).
release:
    #!/usr/bin/env bash
    set -euo pipefail
    cd {{ root }}
    dabao/build.sh
    mkdir -p release/image
    cp dabao/out/image/fcbench.uf2 release/image/
    for case in {{ recommended }} {{ demo }}; do
      ap_hal_baochip/build.sh "$case"
      mkdir -p "release/ap-hal/$case"
      for file in blob.uf2 defaults.parm features.md size.md; do
        cp "dabao/out/ap-hal/$case/$file" "release/ap-hal/$case/"
      done
    done
    cd release
    find image ap-hal -type f | LC_ALL=C sort | xargs shasum -a 256 >SHA256SUMS

# Check release/ against SHA256SUMS and copy it to dabao/out/, where board-run looks for images.
release-install:
    #!/usr/bin/env bash
    set -euo pipefail
    cd {{ root }}/release
    shasum -a 256 -c SHA256SUMS
    mkdir -p ../dabao/out
    cp -R image ap-hal ../dabao/out/

lint:
    #!/usr/bin/env bash
    set -euo pipefail
    cd {{ root }}
    # The two build-lib.sh files are sourced libraries: shellcheck reads them
    # through the scripts that source them (-x).
    mapfile -t scripts < <(git ls-files '*.sh' | grep -v '/build-lib\.sh$')
    shellcheck -x "${scripts[@]}"
    shfmt -i 2 -ci -d "${scripts[@]}"
