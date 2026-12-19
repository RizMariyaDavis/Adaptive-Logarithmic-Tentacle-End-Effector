/* Arduino mechanism configuration; values are not calibration evidence. */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#include <stdint.h>
#define APP_SERVO_COUNT 3U
#define APP_SERVO_PINS {1U, 2U, 3U}
#define APP_ARM_LENGTH_MM 231.0f
#define APP_RADIUS_BASE_MM 12.5f
#define APP_RADIUS_TIP_MM 2.4f
#define APP_SPOOL_RADIUS_MM 32.5f
#define APP_NEUTRAL_DEG 90.0f
#define APP_MIN_DEG 10.0f
#define APP_MAX_DEG 170.0f
#define APP_FRAME_US 20000UL
#define APP_STREAM_TIMEOUT_US 1000000UL
#define APP_MAX_STEP_US 100000UL
#define APP_LINE_BYTES 128U
/* Earlier supplied geometry is retained; resolve conflicting later values physically. */
#define APP_WINDING_SIGNS {0, 0, 0} // +1 increasing angle pulls; -1 releases; 0 unset.
#define APP_PULSE_10_US {0U, 0U, 0U} // Measured pulse at 10 degrees; zero unset.
#define APP_PULSE_90_US {0U, 0U, 0U} // Measured neutral pulse; zero unset.
#define APP_PULSE_170_US {0U, 0U, 0U} // Measured pulse at 170 degrees; zero unset.
#define APP_RATE_DEG_S 0.0f // Independently approved commanded speed; zero unset.
#define APP_BEND_LIMIT_DEG 0.0f // Established mechanical bend limit; zero unset.
#endif
