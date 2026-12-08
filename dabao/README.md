# Running a blob on a Dabao

The ArduCopter builds of `../ap_hal_baochip` are position-fixed blobs (`blob.uf2`). They do
not boot by themselves. A small signed bare-metal image, built here from xous-core's
`baremetal` crate, boots the chip, owns the USB console, loads the blob from flash at
`0x600A0000` and gives it a table of functions for the hardware it needs (timer, interrupt
sources, SPI, UART2, BIO, watchdog, reset). This directory holds that image's additions, the
blob's start-up code and linker script, the QEMU twin's counterpart of the image, and the
host scripts that flash and run a blob over USB.

## Build the image

A prebuilt image is in `../release/image/` (`just release-install` copies it to
`dabao/out/image/`). To build it: `scripts/fetch-sources.sh` (all sources) and a Rust
toolchain with the `riscv32imac-unknown-none-elf` target
(`rustup target add riscv32imac-unknown-none-elf`); the image was built with rustc 1.98.1.
Rust is not part of the nix shell, and the build does not need the shell.

```bash
dabao/build.sh
```

Result: `dabao/out/image/fcbench.uf2`. The build applies `xous/baremetal.patch` and
`io/baremetal-io.patch` to `third_party/xous-core` and copies `xous/fcbench.rs`,
`io/iobench.rs` and `../ap_hal_baochip/host/halio.rs` into it.

The image's console command `fcbench` starts what is flashed next to it: `fcbench rt` a
FreeRTOS blob (every `ap-hal` case), `fcbench x` a benchmark blob, `fcbench io` the I/O
timing tests, `fcbench cal` the timer calibration, `fcbench wdt` the watchdog test.

## Run on a board

The image is signed with the xous-core **developer key**. Booting it puts a chip into
developer mode permanently and erases its factory secrets. Use only a board that is already
in developer mode.

The image replaces the Xous loader (same flash slot, `0x60060000`) and the blob overwrites
the start of the Xous kernel region. To get Xous back, flash the `loader.uf2`, `xous.uf2`
and `apps.uf2` of a Xous build.

One-time setup: hold `PROG` while plugging the Dabao into USB. A volume named `BAOCHIP`
and a serial port (the boot1 console, `/dev/cu.usbmodem<serial>1` on macOS) appear. Enable
`bootwait` in boot1 so that every reset stops there.

Then, for any built case of `dabao/out/ap-hal/`:

```bash
dabao/host/cycle.sh ap-hal/<case> /dev/cu.usbmodem<serial>1
```

`cycle.sh` (macOS only: it uses `ioreg` and `diskutil`) resets the board into boot1, copies
`fcbench.uf2` and the case's `blob.uf2` to the volume, boots, sends `fcbench rt`, captures
the console into `dabao/out/ap-hal/<case>/board.log`, writes `report.md` and resets the
board back into boot1. It needs `uv` (for pyserial) and `python3`; run it outside the nix
shell.

## The twin

Every build links the same objects a second time, 0x20000000 higher, for QEMU's `virt`
machine (`twin/`, `freertos/twin_rt_host.c`, `../ap_hal_baochip/port/twin_io_host.c`), and
checks that the two blobs have the same instruction sequence. QEMU runs with
`-icount shift=0`, so the twin's clock counts retired instructions: results and instruction
counts are exact, times are not the board's.

## Files

| Path | Purpose |
|---|---|
| `build.sh` | builds the signed bare-metal image |
| `ardupilot.sh` | builds one ArduPilot library benchmark (`ekf3`, `control`, `imu` of `../harness/benches/ardupilot`) as a blob with its twin |
| `blob/` | blob start-up code, linker script, platform layer with a small `printf`; `build-lib.sh` links a blob and its twin and runs the twin |
| `twin/` | QEMU-side start-up code and host for the benchmark blobs |
| `freertos/` | the host interface of a FreeRTOS blob (`rt_host.h`), its twin implementation, and the FreeRTOS latency test (`build.sh`, `rtbench.c`) |
| `xous/fcbench.rs`, `xous/baremetal.patch` | the `fcbench` console command, the blob loader and the memory map changes in xous-core's `baremetal` |
| `io/iobench.rs`, `io/baremetal-io.patch` | interrupt, SPI and BIO (DShot) access for the image, with their timing tests (`fcbench io`) |
| `host/cycle.sh`, `host/console.py`, `host/capture.py` | flash, run and reset over USB; send console commands; capture a run |
| `host/uf2.py`, `host/ardupilot_report.py`, `io/report.py` | wrap a binary in UF2 blocks for a flash address; the result tables |
