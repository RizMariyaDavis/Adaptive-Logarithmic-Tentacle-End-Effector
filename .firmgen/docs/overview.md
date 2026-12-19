<!-- FirmGen source overview v1 -->
# the tentacle

Source-based overview for the generated pack firmware. This page records the current source structure and statically identified interfaces. Building the firmware or generating this report does not establish runtime correctness.

Target: `RP2040`.

Application entry source: `hello_usb.c`.

## Modules and runtime entry points

- `firmgen_boards` — firmgen_boards (module, 1 source/header files).
- `include` — include (module, 2 source/header files).
- `src` — src (module, 1 source/header files).
- `src/platforms` — src/platforms (module, 1 source/header files).
- Runtime entry `main` — main in `hello_usb.c:12`.

## Pins and interfaces found in source

- `pins[i]` — pins[i] (gpio_output) at `src/platforms/controller.c:73`.

This is a static inventory, not verified wiring. Check the Firmware Topology panel and board wiring for unresolved connections.

## Build, flash, and documentation

Open this project in FirmGen and select its configured board/toolchain. Use **Build** to compile, **Flash** to program the connected board, and **Monitor** to inspect UART output. Debug/Production telemetry switching rebuilds and reflashes the firmware.

The API report is in `api/html/index.html` beside this overview. Review application behavior on hardware separately. Expand this overview with intended behavior, operating instructions, and validation evidence as these become available.

## Analyzed source inventory

- `firmgen_boards/glyph_2040.h`
- `firmgen_usb_console.c`
- `hello_usb.c`
- `include/app_config.h`
- `include/tentacle.h`
- `src/platforms/controller.c`
- `src/tentacle.c`
