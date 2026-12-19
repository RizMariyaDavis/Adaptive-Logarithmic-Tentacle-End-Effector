# Three-tendon tentacle controller

## Separate Arduino IDE application
The corrected Arduino replacement is `arduino/TentacleController/TentacleController.ino`, with configuration and commissioning instructions alongside it. Open that file in Arduino IDE using the Earle Philhower RP2040 core and the exact Glyph board definition. This Arduino application has NOT been compiled, uploaded or hardware-tested here. Its BEND syntax is magnitude-first (`BEND 30 0`), unlike the Pico SDK application below. It uses disabled-first SDK PWM rather than Servo.attach and preserves explicit arming. Physical calibration remains unset. See the Arduino README for supported commands, differences from the supplied sketch and remaining validation. The existing Pico SDK build artifacts do not contain the Arduino application.


## Purpose and organization
Starts from the Pico SDK hello_world/usb example, whose unchanged baseline compiled successfully. The modified application compiled successfully with no warnings reported on the final build. It has not been flashed or run on hardware.

- include/app_config.h: centralized geometry, pins and commissioning values.
- src/tentacle.c and include/tentacle.h: portable absolute constant-curvature prediction.
- src/platforms/controller.c: USB parser, cooperative trajectory and RP2040 PWM ownership.
- example.cmake: application target and libraries. Root USB wrapper and Glyph board header are preserved. The original hello_usb.c is not compiled.

## Geometry and commands
Look from tip toward base: A at 0 degrees, B at 120 clockwise, C at 240 clockwise. Servo 1/A uses GP1 (J1 pin 1); servo 2/B GP2 (J2 pin 1); servo 3/C GP3 (J3 pin 1). Header pin 2 is board 5 V and pin 3 ground.

Arm length 231 mm; tendon radius tapers from 12.5 to 2.4 mm. PROVISIONAL uniform-curvature model uses average radius 7.45 mm:

`delta_length_mm = -7.45 * bend_rad * cos(string_angle - direction)`

Negative means pull. Constant-radius, no-slip 65 mm diameter spool gives 0.567232 mm/degree. The taper average is valid for uniform curvature; actual segmented stiffness may invalidate this approximation. No achieved-angle or tension guarantee is provided.

USB CDC at 115200 terminal setting, newline terminated, uppercase commands:

- HELP
- STATUS
- BEND 0 30 (absolute target; about A=-3.901, B=+1.950, C=+1.950 mm)
- BEND 120 20 (toward B)
- NEUTRAL
- ARM NEUTRAL_CONFIRMED
- DISARM

While disarmed, BEND prints predictions only. Repeated absolute commands do not accumulate tendon offsets. Finite direction wraps modulo 360; negative bend is rejected. Commands above the configured mechanical bend limit are rejected. Servo travel limits proportionally reduce the entire target bend, not individual channels. Commands accepted while armed interpolate all servo angles with common progress and the configured maximum speed. Scheduling skips missed frames rather than issuing catch-up bursts. No movement is commanded on USB disconnect/reconnect; an already accepted trajectory continues. DISARM removes pulses, which does not guarantee that a loaded arm holds its pose.

## Physical commissioning required
Production settings intentionally leave pulse calibration, winding signs, approved speed and bend limit unset. ARM refuses output until these values are populated. Merely populating them is not evidence of validation: the operator must retain independent calibration evidence before arming. No numerical safe bend is inferred from the 10–170 degree servo travel.

With tendons disconnected and independent safeguards, establish each actual servo's pulse mapping at 10, 90 and 170 degrees using the manufacturer's documentation and controlled measurements. Record pulses in app_config.h; do not infer generic endpoints from the MG90S name. Establish which angle direction pulls each string (+1 means increasing angle pulls). Establish permitted speed and mechanism bend limit externally before loaded operation. No direct pulse sweep or calibration command is supplied. Physically establish the known neutral pose before each ARM; standard servos provide no feedback and arming can move a mismatched servo immediately.

Use a regulated servo supply sized from actual servo current requirements; join supply ground and board signal ground. Do not power servos from 3.3 V or assume USB/board 5 V can supply three loaded servos. Review backfeeding before joining any 5 V rails. Check signal voltage compatibility independently.

First measure 50 Hz pulses with servos disconnected, including GP2/GP3 independent duties on their shared slice, inactive startup and DISARM. Then validate tendon travel at small unloaded increments against the constant spool radius, direction mapping, neutral preload and geometric prediction in multiple directions. Check slack, friction and hysteresis. If predictions fail, replace the geometric mapping with measured coupling; do not increase limits to force agreement. Loaded commissioning is not performed in this coding run.

## Build and validation
Use the IDE Build / pack build operation. UF2 and ELF remain named hello_usb under build/. USB stdio/reset wrappers stay enabled; physical UART is disabled. Use manual BOOT recovery if application USB becomes unresponsive.

Target compilation passed. Strict diagnostics apply to application sources rather than SDK implementation units. Pending: host behavior tests via Artifacts → Unit Tests, pulse timing measurements, servo calibration, neutral alignment, and physical model validation. Test boundaries should cover direction wrapping, A/B/C and intermediate bends, zero/negative/nonfinite inputs, repeated absolute targets, proportional saturation, rate synchronization and retargeting, unset calibration, parser overflow and extra tokens, startup and disarm. No tests were executed during code generation.
