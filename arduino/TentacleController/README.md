# Arduino tentacle controller

Open TentacleController.ino in Arduino IDE. This is a fresh replacement implementing the supplied sketch's principal bending, calibration and preset functions, not a claim that its original code was compiled. Requires Earle Philhower arduino-pico core and its RP2040 Pico SDK headers. No Servo library is used: direct SDK PWM initialization avoids an uncalibrated attach pulse. This does not make an incorrect starting-pose confirmation safe.

## Verification status
Not compiled or uploaded here. Arduino IDE/core and the exact Glyph board definition have not been inspected or verified by this run. Select the exact Glyph 2040 definition when available, confirm the installed board's flash settings, and use Sketch > Verify. Do not substitute an unrelated board or treat the existing Pico SDK build/hello_usb.uf2 as this Arduino application. Report compilation diagnostics before uploading. Host tests, waveform measurements, servo tests and loaded commissioning are unperformed.

## Hardware retained from earlier supplied measurements
- Servo1/A GP1 (J1 pin 1), servo2/B GP2 (J2 pin 1), servo3/C GP3 (J3 pin 1).
- Connector pin 3 is ground; pin 2 is board 5 V, not an assurance of adequate servo power.
- A/B/C clockwise 0/120/240 degrees viewed tip toward base, equivalent to CCW viewed base toward tip.
- Arm length 231 mm; linearly tapered tendon radius 12.5 to 2.4 mm; effective radius 7.45 mm under uniform curvature.
- Spool diameter 65 mm, neutral 90 degrees, command bounds 10 to 170 degrees.

The later reference sketch conflicted on pins and dimensions. The earlier supplied values above are retained, not physically re-confirmed. Resolve these differences against the mechanism BEFORE enabling pulses. No GP0 output is used. Do not use analogWrite, tone, Servo or other libraries on the owned PWM slices. GP2/GP3 share a slice; it is configured once. Frequency uses the actual system clock with a quantized divider; measure actual waveforms.

Power servos from a regulated supply rated using the actual servos' voltage/current requirements. Join grounds, review possible board-power backfeeding, and verify signal compatibility. Do not assume board USB/5 V or 3.3 V can power three servos. Disconnect servo power while uploading.

## Model and limitations
`delta_mm[i] = -7.45 * bend_rad * cos(tendon_direction[i] - direction)`.
Negative length means pull. Spool travel is radius times servo rotation in radians. Sign +1 means increasing servo angle pulls; -1 means increasing angle releases. This DIR convention is opposite to the pasted reference sketch's sign convention.

All quantities are commanded or modelled, never measured. Constant curvature, linear radius taper, no slip and constant winding radius are PROVISIONAL. Length 231 mm cancels from this uniform-curvature tendon equation; it does not establish curvature distribution in a segmented arm. No tension sensor, collision interlock or load-position feedback is present.

Travel saturation reduces the complete absolute bend target proportionally. Requests above the configured mechanical bend limit are rejected rather than silently permitting more travel. Interpolation starts at the current commanded servo vector. Presets use common-vector speed limiting; actual movement can lag the ideal preset path.

## Commands (uppercase, newline, USB terminal 115200)
**Unlike the older Pico firmware, arguments are bend first, direction second.**

- HELP; STATUS; CAL DUMP
- BEND 30 0 : bend 30 degrees toward A. Disarmed: prints approximately -3.901,+1.950,+1.950 mm and does not move.
- BEND 20 120 2 : absolute bend toward B with at least two seconds to target, and the approved speed limit.
- HOME : coordinated return toward neutral while armed; preview only while disarmed.
- HOLD : cancel current trajectory and retain current commanded pulse position.
- STOP or DISARM : remove pulses and invalidate coordinated pose readiness.
- RESUME : enter streamed POSE mode from armed HOLD.
- POSE bend direction : accepted only after RESUME. One second without POSE holds the current command; explicit RESUME is required afterward. There is no automatic straightening.
- SWEEP peak_bend initial_direction period_seconds : rotate direction once per period.
- CURL peak_bend direction period_seconds : bend magnitude cycles from zero to peak and back.
- WAVE peak_bend initial_direction period_seconds : sinusoidal bend magnitude while direction rotates using the SAME period.
- BOOTLOADER : disable pulses, then enter RP2040 ROM USB boot.

This replacement intentionally does not implement uncharacterized pretension/slack-guard common pulling, arbitrary runtime MAP changes or exponential taper. A displacement-based guard is not tension protection. Mapping and geometry remain explicit in configuration/code. WAVE differs from the original two-period form; HOME has no optional ramp. No commands implicitly arm.

On USB terminal disconnect, hold is requested only if the core reports the connection loss; absence of that notification is not a safety interlock. Existing fixed BEND targets may complete if disconnect cannot be detected. No reconnect automatically resumes a preset. A scheduler gap above 100 ms cancels movement and retains the current command. Blocking serial writes can still delay control: that limit is detected AFTER the delay, not a real-time guarantee. Never rely on USB software for independent load protection.

HOLD does not establish actual position. DISARM does not guarantee relaxation or prevent a loaded arm falling. Choose physical supports and independent safeguards accordingly.

## Calibration (RAM only, rejected with outputs active)
No example physical values are supplied: they must come from documentation/measurements, not guessed endpoints.

- CAL PULSE servo_number pulse_at_10 pulse_at_90 pulse_at_170
- CAL DIR servo_number +1_or_-1
- CAL SPEED approved_degrees_per_second
- CAL LIMIT established_maximum_bend_degrees

Pulse triplets must be integer microseconds, nonzero, below the 20 ms frame and strictly monotonic. These are format/PWM checks ONLY, not proof the pulses are safe for an MG90S. The software does not determine mechanical limits. Speed and bend limit must be finite positive values; correctness must be independently established. Commands are volatile; reboot restores app_config.h settings. CAL DUMP reports all calibration fields, but does not persist them.

Before coordinated arming establish measured pulse mapping for all three servos, pulling signs, acceptable speed and mechanical bend limit with independent safeguards. Unknown values remain zero in app_config.h and inhibit arming. Calibration commands do NOT constitute verified evidence.

Unloaded individual control, only after pulse calibration and speed are established:
1. Disconnect ALL tendons and confirm actual starting angles independently.
2. COMMISSION TENDONS_DISCONNECTED angle1 angle2 angle3
3. RAW servo_number target_angle : rate-limited movement in 10–170 degrees.
4. DISARM before changing calibration or reconnecting tendons.

Initial commissioning attachment commands the stated starting angles immediately. A false confirmation can move a servo abruptly; software cannot measure its current position. Initial pulse calibration must be established externally; this sketch deliberately provides no blind pulse sweep.

For coordinated operation physically establish neutral and correct preload, support the mechanism and send ARM NEUTRAL_CONFIRMED. Arming resets command targets to neutral and NEVER executes a previously previewed target. A false neutral confirmation can cause movement. Re-establish pose after every disarm.

## Future validation and test cases
With servos disconnected, scope boot-inactive outputs, actual frequency and calibrated duty, GP2/GP3 independent operation, stop and bootloader shutdown. With tendons unloaded compare measured spool travel and bending across A/B/C and intermediate directions, including slack, friction, taper stiffness and hysteresis. Replace model mappings if these checks fail; do not enlarge protection limits to fit a demonstration.

Use Artifacts Unit Tests for geometry reference values, zero-sum lengths, wrapped directions, absolute repeatability, winding signs, proportional saturation, pulse interpolation, retargeting, timer wrap, missed ticks, timeout/resume, calibration atomicity and parser boundaries (NaN, infinity, trailing junk, overlong valid prefixes). No host tests were written or executed in this run. All mechanism performance and physical safety checks remain owed.
