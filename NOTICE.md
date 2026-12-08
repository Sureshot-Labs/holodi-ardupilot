# Notices

Copyright (C) 2026 Sureshot Labs.

This program is free software: you can redistribute it and/or modify it under the terms of
the GNU General Public License as published by the Free Software Foundation, either version
3 of the License, or (at your option) any later version. It is distributed in the hope that
it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See `LICENSE` for the full text.

The files that are compiled into xous-core's `baremetal` crate (`dabao/xous/`, `dabao/io/`
and `ap_hal_baochip/host/halio.rs`) may, at your option, be used under the Apache License
2.0 instead, the licence of xous-core.

## Code in this repository that derives from other projects

| Files | From | Licence |
|---|---|---|
| `ap_hal_baochip/shim/AP_HAL/board/empty.h` | ArduPilot, `libraries/AP_HAL/board/empty.h`, modified | GPL-3.0-or-later |
| `ap_hal_baochip/AP_HAL_Baochip/RCOutput.cpp` (PWM-to-DShot mapping, DShot packet), `Scheduler.*` (priority order), `SPIDevice.*` (bus thread) | follow ArduPilot's `AP_HAL_ChibiOS` | GPL-3.0-or-later |
| `dabao/xous/baremetal.patch`, `dabao/io/baremetal-io.patch` | patches to xous-core | Apache-2.0 |

## Components that are fetched, not copied (`scripts/fetch-sources.sh`, `flake.nix`)

| Component | Use | Licence |
|---|---|---|
| ArduPilot, Copter-4.7.2 | the vehicle and its libraries, linked into every image | GPL-3.0-or-later |
| MAVLink message definitions and generated C headers (ArduPilot's `modules/mavlink`) | compiled into every image | MIT (generated headers); the generator, pymavlink, is LGPL-3.0 and only runs at build time |
| FreeRTOS-Kernel V11.3.3 | linked into every image | MIT |
| RVfplib | soft-float routines, linked into every image | GPL-3.0 with the GCC Runtime Library Exception |
| newlib, libgcc, libstdc++ (from the nixpkgs cross toolchain) | linked into every image | BSD-style licences (newlib); GPL-3.0 with the GCC Runtime Library Exception (libgcc, libstdc++) |
| xous-core | the bare-metal image that starts a build on the board | Apache-2.0 |

An image built from this repository (`blob.uf2`, a twin ELF) combines ArduPilot, this HAL,
FreeRTOS and the libraries above and is covered by the GPL version 3 as a whole. Whoever
passes such an image on must offer its complete corresponding source, which is this
repository plus the fetched sources at the pinned commits.

The board image (`fcbench.uf2`) is built from xous-core (Apache-2.0) with the additions of
`dabao/`; it loads the ArduCopter image at run time.

`release/` holds such images, built from this repository: `ap-hal/*/blob.uf2` (GPL version
3 as a whole, as above) and `image/fcbench.uf2` (xous-core with the additions of `dabao/`).
Their source is this repository at the same commit plus the fetched sources at the pinned
commits.
