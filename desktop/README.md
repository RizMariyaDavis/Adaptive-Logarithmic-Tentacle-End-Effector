# Mouse tentacle control

Requires Python 3 with Tkinter and pyserial. From this directory:

```
py -m pip install pyserial
py mouse_control.py
```

Open in offline simulation first (selected by default). Enter a finite positive display range, hold the left mouse button and drag in the circle. Right is A/0 degrees, lower left B/120, upper left C/240, clockwise viewed tip toward base. Distance selects bend magnitude; centre has a 3% dead zone. Release cancels streaming, NOT return to centre.

## Real board
Only for the corrected Arduino controller in ../arduino/TentacleController, not the old Pico SDK firmware or the original reference sketch. Verify and upload Arduino firmware separately. Calibration and independently established physical limits are still mandatory. Keep tendons disconnected for initial checks. No position/tension feedback exists.

1. Establish calibration, starting neutral and independent safeguards using Arduino README.
2. In Serial Monitor explicitly ARM NEUTRAL_CONFIRMED only when physically valid. Close Serial Monitor to release the COM port. Opening another application may reset some boards; if that happens, do not bypass arming or readiness.
3. Select COM port, Connect, then Take control (HOLD). This cancels existing motion and reads firmware STATUS. It does not arm.
4. Enter a maximum bend within the firmware's independently established limit. Uncheck simulation. Hold and drag to start a new RESUME/POSE session. Targets transmit at up to 20 Hz after the firmware acknowledgment.
5. Release, focus loss or UI-heartbeat loss requests HOLD. Reconnect never arms or restores an old trajectory. If needed click Take control again before a new drag.

DISARM removes pulses: it may drop a load or unwind strings. HOLD only retains current commanded position, not a measured mechanical pose. Program close attempts HOLD then closes within a bounded wait, without proving delivery. Link loss cannot deliver a stop: the firmware's one-second POSE timeout is the fallback. The desktop heartbeat detects GUI stalls at 250 ms, subject to serial timeout and OS scheduling; it is not an independent safety interlock. Do not use for hazardous unsupported loads.

## Validation and limitations
Code prepared, not executed or hardware-tested here. Python dependencies, GUI operation and serial handshakes remain unverified. No install, Arduino compile or flash was performed. Port opening uses pyserial defaults; some drivers may reset a board. Close competing serial applications. Runtime readiness uses numeric mode=1 (HOLD), coordinated_ready=1, pose_reference=1 and bend_limit from the corrected firmware STATUS. This is not a general-purpose client for other sketch variants.

Test offline geometry and dead-zone boundaries; then fake-serial rejection/timeout/late-ack handling, release during transmission, UI stalls and reconnect before unloaded hardware checks. STATUS parsing assumes orderly responses to the current connection; no protocol request IDs or cryptographic/session identity are provided. Mouse GUI is operator convenience, not a verified motion safety system.
