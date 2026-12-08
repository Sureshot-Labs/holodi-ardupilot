# Exhaustive check of the integer libm on the chip

The host tests of `../run.sh` run every input of the one-argument functions, and QEMU
shows that the rv32 code returns the host build's bits. This directory closes the last
gap: the same machine code the vehicle links, on a real Baochip-1x, on **all 2^32 inputs**
of `sinf`, `cosf`, `tanf`, `asinf`, `acosf`, `atanf` and on 2^31 pseudo-random pairs plus
an edge grid of `atan2f` and `fmodf`, compared with the host through a hash.

Status: built, and checked in QEMU on the first part of every function (2^26 inputs, 2^25
pairs and the edge grid; `build.sh`). **Not run on a board yet.** `run-on-board.sh` has
never run.

## What runs

A blob for `fcbench x` (the bare-metal image of `dabao/build.sh`, as for the ArduPilot benchmark
blobs of `dabao/ardupilot.sh`). It links the four objects `softfloat_libm_{trig,asin,atan,fmod}.o`
compiled from the frozen `../src` with the vehicle's flags (`-march=rv32imac_zicsr
-mabi=ilp32 -O2 -ffunction-sections -fdata-sections -fno-builtin`); `build.sh` checks that
their code and tables are identical to the objects of the vehicle build
`dabao/build/ap-hal/copter-ramwide-fastm` when that build is around. No newlib libm and no
soft float is in the blob.

Per function (`hash_plan.h` is the definition, shared by the blob and the host program):

- **One argument**: input number i is the bit pattern `i * 0x9e3779b1` (odd multiplier:
  every pattern exactly once), i = 0 .. 2^32 - 1, in 64 parts of 2^26. Every part has the
  same mix of exponents, so every part takes the same time and already the first part
  runs every code path.
- **`atan2f`, `fmodf`**: 2^31 pairs from a counter-based generator, in 64 parts of 2^25
  (a quarter uniform bit patterns; three eighths with exponents within 16 of each other;
  an eighth each: within three floats of each other, both subnormal or tiny, and both
  between 2^-7 and 2^9, where `fmodf` gets the divisors 2 pi and 360), then all 6,084
  pairs of 78 edge values (zeros, subnormals, the thresholds of the code, pi/4 .. 2 pi,
  360, large, infinities, NaNs).
- **Hash**: every result's bits go through two independent 32-bit multiply-xorshift
  mixers, a and b. Each step is a bijection of the state and injective in the value: one
  wrong result always changes both words, two swapped results too; several wrong results
  cancel with probability about 2^-64. For `asinf`, `acosf`, `atan2f` and `fmodf` a mark
  is folded in after every call that set `errno` (and `errno` is cleared).
- **Output**: one line per part with the hash of that part, one final line per function
  with the hash over the parts' hashes:

  ```text
  LIBMHASH begin functions=0x00000001 parts=64
  LIBMHASH fn=sinf part=0 a=f87eed4c b=db4408b5 ticks=0x00000001526835a8
  ...
  LIBMHASH fn=sinf final inputs=0x0000000100000000 a=... b=... ticks=0x...
  LIBMHASH done
  ```

  `ticks` is the time of the part: TIMER0 ticks (CPU cycles) on the board, instructions
  in QEMU. `expected.txt` holds all 522 expected lines (without `ticks`), computed on the
  host by `expected.c` from the same sources in the same order.

**Where the code executes.** Default (`ram`): the eight functions and the loops around
them are linked into `.data` (`RAM_CODE` of `dabao/blob/blob.ld.in`) and execute from
SRAM at `0x611...`, as the `*softfloat_*.o` objects of the vehicle's `copter-ramwide`
builds do; their tables stay in RRAM, as in the vehicle. The entry (`blob_entry.c`) stays
in RRAM and clears the instruction cache (`fence.i`) before the first jump to SRAM.
`build.sh xip` builds blobs that execute in place from RRAM instead
(`dabao/out/libm-hash/<selection>-xip/`); the hashes are the same.

**Watchdog, timeouts, interrupts.** `fcbench x` starts no watchdog (only `fcbench rt` blobs
get one), so there is nothing to feed. Interrupts stay on, as between the samples of the
benchmark blobs: the USB console keeps running. `cycle.sh` gives up after 120 s without
output; the longest part is estimated at 42 s (`tanf`), and every part line ends with a
newline, which flushes the console. The blob returns 0, `fcbench` prints `FCBENCH end`
and `FCBENCH done`, which ends the capture.

## Build and check in QEMU (no board)

```bash
nix develop -c experiments/libm-fast/board/build.sh              # ram; 4 minutes
nix develop -c experiments/libm-fast/board/build.sh xip sinf     # one blob, in place
```

`build.sh` regenerates `expected.txt` (all cores, a minute or two), builds one blob per
function and one with all eight into `dabao/out/libm-hash/<selection>/blob.uf2`, and for
each its QEMU twin (the same objects linked 0x20000000 higher, as `dabao/ardupilot.sh`
does). It fails unless:

- board blob and twin have the same instructions (whole `.text`, and the eight functions
  wherever they were placed), and the functions are in SRAM (`ram`) or RRAM (`xip`);
- every twin's log matches `expected.txt` (`check.py --partial`). The twin tells the blob
  that it is one (`empty_cost` of `fc_host.h`), and the blob then runs only the first
  part of every function: 2^26 inputs or 2^25 pairs, and the edge grid;
- a blob built from a copy of `../src` with a broken `asinf`/`acosf` kernel (last term of
  the polynomial dropped) is reported as `FAIL asinf`, `FAIL acosf`, `PASS atanf`.

Result of 2026-11-26: all nine twins (ram) and the two built for `xip` (`sinf`, `atan2f`)
pass; the broken blob fails as it must.

## Run on a board

Needs what every `dabao/host/cycle.sh` run needs: a Dabao in developer mode, in boot1's
UF2 mode (volume `BAOCHIP`) with `bootwait` enabled, and `dabao/out/image/fcbench.uf2`.
The blob goes to the start of the Xous kernel region (`0x600A0000`), where the ArduPilot
blobs go: it replaces whichever blob is there. Each run raises boot1's attack counter by
4, like every `cycle.sh` run. Keep the Mac awake for the length of the run.

One function at a time (nine separate runs, or pick a few):

```bash
port=/dev/cu.usbmodem<serial>
caffeinate -i experiments/libm-fast/board/run-on-board.sh sinf "$port"
```

for `sinf`, `cosf`, `tanf`, `asinf`, `acosf`, `atanf`, `atan2f`, `fmodf`; or everything in
one run:

```bash
caffeinate -i experiments/libm-fast/board/run-on-board.sh all "$port"
```

`run-on-board.sh <selection> <port>` is two steps, which can also be run by hand:

```bash
dabao/host/cycle.sh libm-hash/sinf "$port"      # flash, `fcbench x`, capture, reset to boot1
python3 experiments/libm-fast/board/check.py dabao/out/libm-hash/sinf/board.log
```

`cycle.sh` itself ends with `libm-hash/sinf did not finish; the board is back in boot1`
and exit status 1 also after a complete run: its report step (`ardupilot_report.py`)
looks for benchmark lines, which this blob does not print. The log
`dabao/out/libm-hash/<selection>/board.log` is complete all the same, and `check.py`
gives the verdict.

Expected duration, from the instruction counts of the twins and 1.7 cycles per
instruction at 350 MHz (the `-fastm` vehicle measured 1.74 to 1.80, so allow 5% more):

| selection | instructions per call, loop and hash included | per part | whole run |
|---|---:|---:|---:|
| `sinf` | 84.6 | 28 s | 29 min |
| `cosf` | 84.1 | 27 s | 29 min |
| `tanf` | 128.2 | 42 s | 45 min |
| `asinf` | 69.1 | 22 s | 24 min |
| `acosf` | 68.3 | 22 s | 24 min |
| `atanf` | 62.6 | 20 s | 22 min |
| `atan2f` (2^31 pairs) | 179.8 | 29 s | 31 min |
| `fmodf` (2^31 pairs) | 155.1 | 25 s | 27 min |
| `all` | | | 3 h 50 min |

plus about a minute per run for flashing and the two clock calibrations. The counts are
means over all bit patterns, not over flight arguments (`fmodf`'s includes the long
division of uniformly random exponents).

## Reading the result

```text
PASS sinf: all lines match; 143.8 cycles per call with the loop around it (411 ns at 350 MHz), ...
```

`check.py <log>` prints one line per function in the log and exits 0 only if all of them
pass:

- `PASS <fn>: all lines match`: all 64 part hashes (65 with the edge grid) and the final
  hash are the expected ones: the chip returned the host's bits for every input.
- `FAIL <fn>: first mismatch at '<part>'`: that part is the first with a wrong hash. Part
  k of a one-argument function holds the inputs `i * 0x9e3779b1` for i in
  [k 2^26, (k + 1) 2^26), part k of a two-argument function the pairs k 2^25 ..
  (k + 1) 2^25 - 1 of `pair_input()`. If only some parts fail, suspect the run (a bit
  error, a reset) before the code: run it again and compare which parts fail.
- `FAIL <fn>: line '<part>' is missing` or `the log does not end with 'LIBMHASH done'`: the
  run was cut short (silence timeout, USB disconnect, reset); the parts before it still
  count for what they cover.

The cycles per call that it prints (from `ticks`) are a by-product: the cost on the chip
over all bit patterns, including the loop, the hash and, for the pairs, the input
generator.

## Files

| file | what |
|---|---|
| `hash_plan.h` | inputs, their order, the hash: shared by blob and host |
| `blob_entry.c` | blob entry, stays in RRAM |
| `blob_main.c` | the loops and the output; selection by `-DLIBMHASH_FUNCTIONS=<mask>` |
| `expected.c` | host program that prints `expected.txt` |
| `expected.txt` | every expected part hash and final hash (generated; checked in so that a log can be checked without building) |
| `check.py` | log against `expected.txt`: PASS/FAIL per function |
| `build.sh` | builds everything and checks the chain in QEMU |
| `run-on-board.sh` | `cycle.sh` and `check.py` for one selection |
