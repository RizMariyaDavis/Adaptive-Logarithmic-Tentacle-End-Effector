/* Mechanism geometry and physical commissioning settings; owns no hardware. */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#define APP_SERVO_COUNT 3U
#define APP_SERVO_PINS {1U, 2U, 3U}
#define APP_ARM_LENGTH_MM 231.0f
#define APP_RADIUS_BASE_MM 12.5f
#define APP_RADIUS_TIP_MM 2.4f
#define APP_SPOOL_DIAMETER_MM 65.0f
#define APP_NEUTRAL_DEG 90.0f
#define APP_MIN_DEG 10.0f
#define APP_MAX_DEG 170.0f
#define APP_FRAME_US 20000U
#define APP_LINE_BYTES 128U
/* Positive sign means increasing angle pulls; zero means not established. */
#define APP_WINDING_SIGNS {0, 0, 0}
/* Measured pulses at 10, 90 and 170 degrees, respectively; zero means unset. */
#define APP_PULSE_MIN_US {0U, 0U, 0U}
#define APP_PULSE_NEUTRAL_US {0U, 0U, 0U}
#define APP_PULSE_MAX_US {0U, 0U, 0U}
#define APP_RATE_DEG_S 0.0f /* Approved maximum commanded speed; unset. */
#define APP_BEND_LIMIT_DEG 0.0f /* Mechanically established bend limit; unset. */
#endif
