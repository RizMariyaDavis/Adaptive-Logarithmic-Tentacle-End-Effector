/* RP2040 console and servo output owner; cooperative single-core control. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "app_config.h"
#include "tentacle.h"

static const uint pins[3] = APP_SERVO_PINS;
static const int signs[3] = APP_WINDING_SIGNS;
static const uint16_t low_us[3] = APP_PULSE_MIN_US;
static const uint16_t mid_us[3] = APP_PULSE_NEUTRAL_US;
static const uint16_t high_us[3] = APP_PULSE_MAX_US;
static float current_deg[3] = {90.0f, 90.0f, 90.0f};
static float start_deg[3];
static float target_deg[3] = {90.0f, 90.0f, 90.0f};
static bool is_armed;
static uint64_t motion_start_us;
static float duration_s;
static float ticks_per_us;

/* Reject incomplete or implausible pulse mappings before any PWM output. */
static bool calibration_ready(void)
{
    if (!isfinite(APP_RATE_DEG_S) || (APP_RATE_DEG_S <= 0.0f) ||
        !isfinite(APP_BEND_LIMIT_DEG) || (APP_BEND_LIMIT_DEG <= 0.0f))
    {
        return false;
    }
    for (uint i = 0U; i < APP_SERVO_COUNT; ++i)
    {
        const bool increasing = (low_us[i] < mid_us[i]) && (mid_us[i] < high_us[i]);
        const bool decreasing = (low_us[i] > mid_us[i]) && (mid_us[i] > high_us[i]);
        if (((signs[i] != 1) && (signs[i] != -1)) ||
            (low_us[i] == 0U) || (mid_us[i] == 0U) || (high_us[i] == 0U) ||
            (low_us[i] >= APP_FRAME_US) || (mid_us[i] >= APP_FRAME_US) ||
            (high_us[i] >= APP_FRAME_US) || !(increasing || decreasing))
        {
            return false;
        }
    }
    return true;
}

/* Piecewise calibration preserves the independently measured neutral pulse. */
static void publish_angles(void)
{
    for (uint i = 0U; i < APP_SERVO_COUNT; ++i)
    {
        const bool lower = current_deg[i] <= APP_NEUTRAL_DEG;
        const float base = lower ? (float)low_us[i] : (float)mid_us[i];
        const float end = lower ? (float)mid_us[i] : (float)high_us[i];
        const float angle_base = lower ? APP_MIN_DEG : APP_NEUTRAL_DEG;
        const float angle_end = lower ? APP_NEUTRAL_DEG : APP_MAX_DEG;
        const float fraction = (current_deg[i] - angle_base) / (angle_end - angle_base);
        const float pulse_us = base + (end - base) * fraction;
        pwm_set_gpio_level(pins[i], (uint16_t)(pulse_us * ticks_per_us + 0.5f));
    }
}

/* Removing pulses does not guarantee a load holds position or releases safely. */
static void disarm(void)
{
    is_armed = false;
    duration_s = 0.0f;
    for (uint i = 0U; i < APP_SERVO_COUNT; ++i)
    {
        gpio_init(pins[i]);
        gpio_put(pins[i], false);
        gpio_set_dir(pins[i], GPIO_OUT);
        pwm_set_enabled(pwm_gpio_to_slice_num(pins[i]), false);
    }
}

/* Use actual clock and quantized divider; configure each shared slice once. */
static bool arm_outputs(void)
{
    const float clock_hz = (float)clock_get_hz(clk_sys);
    const float divider = roundf(clock_hz / 1000000.0f * 16.0f) / 16.0f;
    if (!calibration_ready() || (divider < 1.0f) || (divider >= 256.0f))
    {
        return false;
    }
    ticks_per_us = clock_hz / divider / 1000000.0f;
    const uint32_t period = (uint32_t)roundf(ticks_per_us * (float)APP_FRAME_US);
    if ((period < 2U) || (period > 65535U))
    {
        return false;
    }
    uint32_t mask = 0U;
    for (uint i = 0U; i < APP_SERVO_COUNT; ++i)
    {
        const uint slice = pwm_gpio_to_slice_num(pins[i]);
        const uint32_t bit = 1UL << slice;
        if ((mask & bit) == 0U)
        {
            pwm_config config = pwm_get_default_config();
            pwm_config_set_clkdiv(&config, divider);
            pwm_config_set_wrap(&config, (uint16_t)(period - 1U));
            pwm_init(slice, &config, false);
            mask |= bit;
        }
        current_deg[i] = APP_NEUTRAL_DEG;
        target_deg[i] = APP_NEUTRAL_DEG;
        start_deg[i] = APP_NEUTRAL_DEG;
    }
    publish_angles();
    for (uint i = 0U; i < APP_SERVO_COUNT; ++i)
    {
        gpio_set_function(pins[i], GPIO_FUNC_PWM);
    }
    pwm_set_mask_enabled(mask);
    is_armed = true;
    return true;
}

/* Retarget from the current commanded position with common trajectory progress. */
static void request_bend(float direction, float bend)
{
    float lengths[3];
    if (!tentacle_predict(direction, bend, lengths))
    {
        puts("ERROR invalid finite direction or nonnegative bend required");
        return;
    }
    printf("MODEL provisional delta_mm A=%.3f B=%.3f C=%.3f (negative=pull)\n",
           (double)lengths[0], (double)lengths[1], (double)lengths[2]);
    if (!is_armed)
    {
        puts("INHIBIT DISARMED: prediction only; no movement");
        return;
    }
    if (bend > APP_BEND_LIMIT_DEG)
    {
        puts("ERROR mechanical bend limit exceeded; no movement");
        return;
    }
    float offsets[3];
    float scale = 1.0f;
    const float mm_per_degree = APP_SPOOL_DIAMETER_MM * 0.008726646259971648f;
    for (uint i = 0U; i < APP_SERVO_COUNT; ++i)
    {
        offsets[i] = -lengths[i] / mm_per_degree * (float)signs[i];
        const float available = offsets[i] >= 0.0f ?
            APP_MAX_DEG - APP_NEUTRAL_DEG : APP_NEUTRAL_DEG - APP_MIN_DEG;
        if (fabsf(offsets[i]) > available)
        {
            scale = fminf(scale, available / fabsf(offsets[i]));
        }
    }
    duration_s = 0.0f;
    for (uint i = 0U; i < APP_SERVO_COUNT; ++i)
    {
        start_deg[i] = current_deg[i];
        target_deg[i] = APP_NEUTRAL_DEG + offsets[i] * scale;
        duration_s = fmaxf(duration_s,
            fabsf(target_deg[i] - start_deg[i]) / APP_RATE_DEG_S);
    }
    motion_start_us = time_us_64();
    printf("COMMAND modelled bend=%.3f scale=%.4f duration_s=%.3f\n",
           (double)(bend * scale), (double)scale, (double)duration_s);
}

/* Strict command framing rejects trailing tokens and never allocates memory. */
static void command_line(const char *line)
{
    char extra;
    float direction;
    float bend;
    if (strcmp(line, "HELP") == 0)
    {
        puts("HELP | STATUS | BEND direction_deg bend_deg | NEUTRAL | ARM NEUTRAL_CONFIRMED | DISARM");
    }
    else if (strcmp(line, "STATUS") == 0)
    {
        printf("Tentacle state=%s calibration=%s model=PROVISIONAL commanded_deg=%.2f,%.2f,%.2f\n",
               is_armed ? "ARMED" : "DISARMED", calibration_ready() ? "configured" : "UNSET",
               (double)current_deg[0], (double)current_deg[1], (double)current_deg[2]);
        puts("Requires measured pulses, winding signs, approved speed and bend limit; no position/tension feedback.");
    }
    else if (strcmp(line, "DISARM") == 0)
    {
        disarm();
        puts("DISARMED pulses disabled; pose must be re-established before ARM");
    }
    else if (strcmp(line, "ARM NEUTRAL_CONFIRMED") == 0)
    {
        if (is_armed)
        {
            puts("ERROR already armed");
        }
        else
        {
            puts(arm_outputs() ? "ARMED commanded neutral" : "INHIBIT CALIBRATION_UNSET_OR_INVALID");
        }
    }
    else if (strcmp(line, "NEUTRAL") == 0)
    {
        request_bend(0.0f, 0.0f);
    }
    else if (sscanf(line, "BEND %f %f %c", &direction, &bend, &extra) == 2)
    {
        request_bend(direction, bend);
    }
    else
    {
        puts("ERROR command syntax; type HELP");
    }
}

/** @brief Runs USB commands and 20 ms servo updates; never returns normally.
 * @return No normal return; owns PWM outputs GP1, GP2, GP3.
 */
int main(void)
{
    stdio_init_all();
    disarm();
    puts("Tentacle: DISARMED; model provisional; type HELP");
    char line[APP_LINE_BYTES];
    size_t used = 0U;
    bool overflow = false;
    uint64_t last_update_us = time_us_64();
    for (;;)
    {
        const uint64_t now_us = time_us_64();
        if (is_armed && ((now_us - last_update_us) >= APP_FRAME_US))
        {
            last_update_us = now_us;
            const float elapsed_s = (float)(now_us - motion_start_us) / 1000000.0f;
            const float progress = duration_s > 0.0f ? fminf(1.0f, elapsed_s / duration_s) : 1.0f;
            for (uint i = 0U; i < APP_SERVO_COUNT; ++i)
            {
                current_deg[i] = start_deg[i] + (target_deg[i] - start_deg[i]) * progress;
            }
            publish_angles();
        }
        /* Bound input work so a continuous host stream cannot starve motion. */
        for (uint budget = 0U; budget < 32U; ++budget)
        {
            const int input = getchar_timeout_us(0U);
            if (input < 0)
            {
                break;
            }
            if ((input == '\r') || (input == '\n'))
            {
                if (overflow)
                {
                    puts("ERROR line too long");
                }
                else if (used > 0U)
                {
                    line[used] = '\0';
                    command_line(line);
                }
                used = 0U;
                overflow = false;
            }
            else if ((input < 32) || (input > 126))
            {
                overflow = true;
            }
            else if (!overflow)
            {
                if (used < (sizeof(line) - 1U))
                {
                    line[used++] = (char)input;
                }
                else
                {
                    overflow = true;
                }
            }
        }
        sleep_ms(1U);
    }
}
