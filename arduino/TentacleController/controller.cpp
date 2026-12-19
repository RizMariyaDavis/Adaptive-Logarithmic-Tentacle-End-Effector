/* Three-tendon Arduino controller. Owns GP1/2/3 PWM and USB commands.
 * Requires Earle Philhower arduino-pico core. No Servo library required.
 * Geometry is provisional; commanded positions are not measured feedback.
 */
#include <Arduino.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "pico/bootrom.h"
#include "app_config.h"

enum class Mode { DISARMED, HOLD, BEND, POSE, SWEEP, CURL, WAVE, COMMISSION };
struct Calibration {
    uint16_t pulse[3][3];
    int sign[3];
    float rate_deg_s;
    float bend_limit_deg;
};
struct Motion {
    Mode mode;
    float angle[3];
    float target[3];
    float bend_deg;
    float direction_deg;
    float requested_deg;
    float applied_deg;
    float scale;
    float period_s;
    float elapsed_s;
    float minimum_s;
    uint32_t last_pose_us;
    bool pose_valid;
};
static const uint pins[3] = APP_SERVO_PINS;
static Calibration calibration;
static Motion motion;
static float ticks_per_us;
static uint32_t last_tick_us;
static char line_buffer[APP_LINE_BYTES];
static size_t line_used;
static bool discard_line;
static bool previous_usb;
static const float radians_per_degree = 0.017453292519943295f;

/* State is single-owner in loop(); interrupts never mutate application state. */
static bool outputs_active()
{
    return motion.mode != Mode::DISARMED;
}

/* Validate a complete token, including overflow and nonfinite representations. */
static bool parse_number(const char *text, float &value)
{
    if ((text == nullptr) || (*text == '\0')) { return false; }
    errno = 0;
    char *end = nullptr;
    value = strtof(text, &end);
    return (end != text) && (*end == '\0') && (errno != ERANGE) && isfinite(value);
}

/* Distinguish calibration readiness from mechanical validation by the operator. */
static bool ready(bool coordinated)
{
    if (!isfinite(calibration.rate_deg_s) || (calibration.rate_deg_s <= 0.0f)) { return false; }
    for (size_t i = 0U; i < 3U; ++i) {
        const uint16_t *p = calibration.pulse[i];
        const bool monotonic = ((p[0] < p[1]) && (p[1] < p[2])) ||
                               ((p[0] > p[1]) && (p[1] > p[2]));
        if (!monotonic) { return false; }
        for (size_t j = 0U; j < 3U; ++j) {
            if ((p[j] == 0U) || (p[j] >= APP_FRAME_US)) { return false; }
        }
        if (coordinated && (calibration.sign[i] != 1) && (calibration.sign[i] != -1)) { return false; }
    }
    return !coordinated || (isfinite(calibration.bend_limit_deg) &&
                            (calibration.bend_limit_deg > 0.0f));
}

/* Pulse removal is not guaranteed mechanical relaxation or load holding. */
static void disable_outputs()
{
    for (size_t i = 0U; i < 3U; ++i) {
        gpio_init(pins[i]);
        gpio_put(pins[i], false);
        gpio_set_dir(pins[i], GPIO_OUT);
        pwm_set_enabled(pwm_gpio_to_slice_num(pins[i]), false);
        motion.target[i] = motion.angle[i];
    }
    motion.mode = Mode::DISARMED;
    motion.pose_valid = false;
}

/* Cancel at the current command, without commanding a new physical pose. */
static void hold_command()
{
    if (outputs_active()) {
        for (size_t i = 0U; i < 3U; ++i) { motion.target[i] = motion.angle[i]; }
        if (motion.mode != Mode::COMMISSION) { motion.mode = Mode::HOLD; }
    }
}

/* Map measured calibration points piecewise; reject rather than clip failures. */
static bool publish()
{
    uint16_t levels[3];
    for (size_t i = 0U; i < 3U; ++i) {
        const float angle = motion.angle[i];
        if (!isfinite(angle) || (angle < APP_MIN_DEG) || (angle > APP_MAX_DEG)) { return false; }
        const size_t segment = angle <= APP_NEUTRAL_DEG ? 0U : 1U;
        const float base_angle = segment == 0U ? APP_MIN_DEG : APP_NEUTRAL_DEG;
        const float end_angle = segment == 0U ? APP_NEUTRAL_DEG : APP_MAX_DEG;
        const float fraction = (angle - base_angle) / (end_angle - base_angle);
        const float pulse = (float)calibration.pulse[i][segment] + fraction *
            ((float)calibration.pulse[i][segment + 1U] - (float)calibration.pulse[i][segment]);
        const float count = pulse * ticks_per_us;
        if (!isfinite(count) || (count <= 0.0f) || (count >= 65535.0f)) { return false; }
        levels[i] = (uint16_t)lroundf(count);
    }
    /* Updates latch at PWM wrap; channels are written consecutively, not atomically. */
    for (size_t i = 0U; i < 3U; ++i) { pwm_set_gpio_level(pins[i], levels[i]); }
    return true;
}

/* Prepare stopped slices and known starting pulses before connecting PWM pins. */
static bool enable_outputs()
{
    const float clock_hz = (float)clock_get_hz(clk_sys);
    const float divider = roundf(clock_hz / 1000000.0f * 16.0f) / 16.0f;
    if ((divider < 1.0f) || (divider >= 256.0f)) { return false; }
    ticks_per_us = clock_hz / divider / 1000000.0f;
    const float period = roundf(ticks_per_us * (float)APP_FRAME_US);
    if ((period < 2.0f) || (period > 65535.0f)) { return false; }
    uint32_t mask = 0U;
    for (size_t i = 0U; i < 3U; ++i) {
        const uint slice = pwm_gpio_to_slice_num(pins[i]);
        const uint32_t bit = 1UL << slice;
        if ((mask & bit) == 0U) {
            pwm_config config = pwm_get_default_config();
            pwm_config_set_clkdiv(&config, divider);
            pwm_config_set_wrap(&config, (uint16_t)(period - 1.0f));
            pwm_init(slice, &config, false);
            mask |= bit;
        }
    }
    if (!publish()) { return false; }
    for (size_t i = 0U; i < 3U; ++i) { gpio_set_function(pins[i], GPIO_FUNC_PWM); }
    pwm_set_mask_enabled(mask);
    last_tick_us = micros();
    return true;
}

/* Absolute model: negative tendon length means pull; +sign means angle pulls. */
static bool solve(float bend, float direction, bool apply)
{
    if (!isfinite(bend) || !isfinite(direction) || (bend < 0.0f)) { return false; }
    const float radius = (APP_RADIUS_BASE_MM + APP_RADIUS_TIP_MM) * 0.5f;
    const float magnitude = radius * (bend * radians_per_degree);
    if (!isfinite(magnitude)) { return false; }
    const float wrapped = fmodf(direction, 360.0f);
    float lengths[3];
    float offsets[3];
    float scale = 1.0f;
    for (size_t i = 0U; i < 3U; ++i) {
        lengths[i] = -magnitude * cosf(((float)i * 120.0f - wrapped) * radians_per_degree);
        if (!isfinite(lengths[i])) { return false; }
        if (apply) {
            offsets[i] = -lengths[i] / (APP_SPOOL_RADIUS_MM * radians_per_degree) *
                (float)calibration.sign[i];
            const float room = offsets[i] >= 0.0f ? APP_MAX_DEG - APP_NEUTRAL_DEG :
                APP_NEUTRAL_DEG - APP_MIN_DEG;
            if (fabsf(offsets[i]) > room) { scale = fminf(scale, room / fabsf(offsets[i])); }
        }
    }
    if (!apply) {
        Serial.printf("PREVIEW provisional delta_mm A=%.3f B=%.3f C=%.3f; no output\n",
                      (double)lengths[0], (double)lengths[1], (double)lengths[2]);
        return true;
    }
    if (bend > calibration.bend_limit_deg) { return false; }
    for (size_t i = 0U; i < 3U; ++i) { motion.target[i] = APP_NEUTRAL_DEG + offsets[i] * scale; }
    motion.requested_deg = bend;
    motion.applied_deg = bend * scale;
    motion.scale = scale;
    return true;
}

/* Actual elapsed time, common vector scaling, no catch-up bursts.
 * Unsigned 32-bit elapsed arithmetic supports intervals below one wrap (~71 min).
 */
static void control_tick(uint32_t now)
{
    const uint32_t elapsed_us = now - last_tick_us;
    if (elapsed_us < APP_FRAME_US) { return; }
    last_tick_us = now;
    if (!outputs_active()) { return; }
    if (elapsed_us > APP_MAX_STEP_US) {
        hold_command();
        Serial.println("HOLD scheduling gap; explicit new command required");
        return;
    }
    const float dt = (float)elapsed_us / 1000000.0f;
    if ((motion.mode == Mode::POSE) && ((uint32_t)(now - motion.last_pose_us) >= APP_STREAM_TIMEOUT_US)) {
        hold_command();
        Serial.println("HOLD POSE timeout; send RESUME before POSE");
    }
    if ((motion.mode == Mode::SWEEP) || (motion.mode == Mode::CURL) || (motion.mode == Mode::WAVE)) {
        motion.elapsed_s = fmodf(motion.elapsed_s + dt, motion.period_s);
        const float phase = motion.elapsed_s / motion.period_s;
        float bend = motion.bend_deg;
        float direction = motion.direction_deg;
        if (motion.mode == Mode::SWEEP) { direction += 360.0f * phase; }
        else if (motion.mode == Mode::CURL) { bend *= 0.5f * (1.0f - cosf(phase * 6.28318530718f)); }
        else { bend *= 0.5f * (1.0f + sinf(phase * 6.28318530718f)); direction += 360.0f * phase; }
        if (!solve(bend, direction, true)) { disable_outputs(); Serial.println("FAULT invalid model target; pulses disabled"); return; }
    }
    float maximum_delta = 0.0f;
    for (size_t i = 0U; i < 3U; ++i) { maximum_delta = fmaxf(maximum_delta, fabsf(motion.target[i] - motion.angle[i])); }
    const float max_step = calibration.rate_deg_s * dt;
    float progress = maximum_delta > max_step ? max_step / maximum_delta : 1.0f;
    if (motion.minimum_s > 0.0f) {
        progress = fminf(progress, fminf(1.0f, dt / motion.minimum_s));
        motion.minimum_s = fmaxf(0.0f, motion.minimum_s - dt);
    }
    for (size_t i = 0U; i < 3U; ++i) { motion.angle[i] += (motion.target[i] - motion.angle[i]) * progress; }
    if (!publish()) { disable_outputs(); Serial.println("FAULT pulse validation; pulses disabled"); }
}

/* Concise diagnostic snapshot; all positions are commanded, not measured. */
static void status()
{
    Serial.printf("mode=%u PWM=%s coordinated_ready=%u pose_reference=%u model=PROVISIONAL\n",
                  (unsigned int)motion.mode, outputs_active() ? "commanded" : "disabled",
                  (unsigned int)ready(true), (unsigned int)motion.pose_valid);
    Serial.printf("requested=%.3f applied=%.3f scale=%.4f rate=%.3f bend_limit=%.3f\n",
                  (double)motion.requested_deg, (double)motion.applied_deg, (double)motion.scale,
                  (double)calibration.rate_deg_s, (double)calibration.bend_limit_deg);
    for (size_t i = 0U; i < 3U; ++i) {
        Serial.printf("S%u GP%u angle_cmd=%.3f sign=%d pulses_10_90_170=%u,%u,%u\n",
            (unsigned int)(i + 1U), pins[i], (double)motion.angle[i], calibration.sign[i],
            (unsigned int)calibration.pulse[i][0], (unsigned int)calibration.pulse[i][1],
            (unsigned int)calibration.pulse[i][2]);
    }
}

/* Only complete, finite, exact-arity commands mutate state. */
static void process_line(char *line)
{
    char *words[8];
    size_t count = 0U;
    char *context = nullptr;
    char *word = strtok_r(line, " \t", &context);
    while (word != nullptr) {
        if (count == 8U) { Serial.println("ERR too many arguments"); return; }
        words[count++] = word;
        word = strtok_r(nullptr, " \t", &context);
    }
    if (count == 0U) { return; }
    const char *cmd = words[0];
    if ((strcmp(cmd, "HELP") == 0) && (count == 1U)) {
        Serial.println("STATUS | CAL DUMP | CAL PULSE n p10 p90 p170 | CAL DIR n sign | CAL SPEED speed | CAL LIMIT bend");
        Serial.println("ARM NEUTRAL_CONFIRMED | COMMISSION TENDONS_DISCONNECTED a1 a2 a3 | RAW n angle");
        Serial.println("BEND bend direction [minimum_seconds] | HOME | HOLD | STOP | DISARM | RESUME | POSE bend direction");
        Serial.println("SWEEP peak direction period | CURL peak direction period | WAVE peak direction period | BOOTLOADER");
        return;
    }
    if (((strcmp(cmd, "STATUS") == 0) && (count == 1U)) ||
        ((strcmp(cmd, "CAL") == 0) && (count == 2U) && (strcmp(words[1], "DUMP") == 0))) { status(); return; }
    if (((strcmp(cmd, "STOP") == 0) || (strcmp(cmd, "DISARM") == 0)) && (count == 1U)) {
        disable_outputs(); Serial.println("DISARMED pulses removed; load holding not guaranteed"); return;
    }
    if ((strcmp(cmd, "HOLD") == 0) && (count == 1U)) { hold_command(); Serial.println("HOLD current command; no position feedback"); return; }
    if ((strcmp(cmd, "BOOTLOADER") == 0) && (count == 1U)) {
        disable_outputs(); Serial.println("BOOTSEL; disconnect servo power"); Serial.flush(); reset_usb_boot(0U, 0U); return;
    }
    if (strcmp(cmd, "CAL") == 0) {
        if (outputs_active()) { Serial.println("ERR DISARM before calibration changes"); return; }
        if (count < 3U) { Serial.println("ERR CAL syntax"); return; }
        float values[4];
        if (count > 6U) { Serial.println("ERR CAL arguments"); return; }
        for (size_t i = 2U; i < count; ++i) { if (!parse_number(words[i], values[i - 2U])) { Serial.println("ERR numeric token"); return; } }
        bool accepted = false;
        if ((strcmp(words[1], "SPEED") == 0) && (count == 3U) && (values[0] > 0.0f)) {
            calibration.rate_deg_s = values[0]; accepted = true;
        } else if ((strcmp(words[1], "LIMIT") == 0) && (count == 3U) && (values[0] > 0.0f)) {
            calibration.bend_limit_deg = values[0]; accepted = true;
        } else if ((values[0] >= 1.0f) && (values[0] <= 3.0f) && (floorf(values[0]) == values[0])) {
            const size_t index = (size_t)values[0] - 1U;
            if ((strcmp(words[1], "DIR") == 0) && (count == 4U) && ((values[1] == 1.0f) || (values[1] == -1.0f))) {
                calibration.sign[index] = (int)values[1]; accepted = true;
            } else if ((strcmp(words[1], "PULSE") == 0) && (count == 6U)) {
                bool valid = true;
                for (size_t j = 1U; j <= 3U; ++j) { valid = valid && (values[j] >= 1.0f) && (values[j] < (float)APP_FRAME_US) && (floorf(values[j]) == values[j]); }
                const bool monotonic = ((values[1] < values[2]) && (values[2] < values[3])) || ((values[1] > values[2]) && (values[2] > values[3]));
                if (valid && monotonic) {
                    for (size_t j = 0U; j < 3U; ++j) { calibration.pulse[index][j] = (uint16_t)values[j + 1U]; }
                    accepted = true;
                }
            }
        }
        motion.pose_valid = false;
        Serial.println(accepted ? "CAL stored in RAM only; not proof of mechanical safety" : "ERR invalid calibration");
        return;
    }
    if ((strcmp(cmd, "ARM") == 0) && (count == 2U) && (strcmp(words[1], "NEUTRAL_CONFIRMED") == 0)) {
        if (outputs_active() || !ready(true)) { Serial.println("INHIBIT already active or calibration unset"); return; }
        for (size_t i = 0U; i < 3U; ++i) { motion.angle[i] = APP_NEUTRAL_DEG; motion.target[i] = APP_NEUTRAL_DEG; }
        motion.minimum_s = 0.0f;
        if (!enable_outputs()) { disable_outputs(); Serial.println("FAULT PWM setup"); return; }
        motion.mode = Mode::HOLD; motion.pose_valid = true;
        Serial.println("ARMED neutral command; feedback unavailable"); return;
    }
    if ((strcmp(cmd, "COMMISSION") == 0) && (count == 5U) && (strcmp(words[1], "TENDONS_DISCONNECTED") == 0)) {
        float angles[3] = {0.0f, 0.0f, 0.0f};
        bool valid = !outputs_active() && ready(false);
        for (size_t i = 0U; i < 3U; ++i) {
            valid = parse_number(words[i + 2U], angles[i]) && valid;
            valid = valid && (angles[i] >= APP_MIN_DEG) && (angles[i] <= APP_MAX_DEG);
        }
        if (!valid) { Serial.println("INHIBIT calibration or confirmed starting angles invalid"); return; }
        for (size_t i = 0U; i < 3U; ++i) { motion.angle[i] = angles[i]; motion.target[i] = angles[i]; }
        motion.minimum_s = 0.0f;
        if (!enable_outputs()) { disable_outputs(); Serial.println("FAULT PWM setup"); return; }
        motion.mode = Mode::COMMISSION; motion.pose_valid = false;
        Serial.println("COMMISSION commands enabled; tendons must remain disconnected"); return;
    }
    if ((strcmp(cmd, "RESUME") == 0) && (count == 1U) && (motion.mode == Mode::HOLD) && motion.pose_valid) {
        motion.mode = Mode::POSE; motion.last_pose_us = micros(); Serial.println("POSE resumed; awaiting targets"); return;
    }
    float values[3] = {0.0f, 0.0f, 0.0f};
    if (count > 4U) { Serial.println("ERR argument count"); return; }
    for (size_t i = 1U; i < count; ++i) { if (!parse_number(words[i], values[i - 1U])) { Serial.println("ERR numeric token"); return; } }
    if ((strcmp(cmd, "RAW") == 0) && (count == 3U) && (motion.mode == Mode::COMMISSION)) {
        if ((values[0] >= 1.0f) && (values[0] <= 3.0f) && (floorf(values[0]) == values[0]) &&
            (values[1] >= APP_MIN_DEG) && (values[1] <= APP_MAX_DEG)) {
            motion.target[(size_t)values[0] - 1U] = values[1]; Serial.println("RAW trajectory commanded"); return;
        }
    }
    const bool home = (strcmp(cmd, "HOME") == 0) && (count == 1U);
    const bool bend = (strcmp(cmd, "BEND") == 0) && ((count == 3U) || (count == 4U));
    const bool pose = (strcmp(cmd, "POSE") == 0) && (count == 3U);
    const bool sweep = (strcmp(cmd, "SWEEP") == 0) && (count == 4U);
    const bool curl = (strcmp(cmd, "CURL") == 0) && (count == 4U);
    const bool wave = (strcmp(cmd, "WAVE") == 0) && (count == 4U);
    if (!(home || bend || pose || sweep || curl || wave)) { Serial.println("ERR syntax or mode; HELP"); return; }
    if ((values[0] < 0.0f) || (values[2] < 0.0f) || ((sweep || curl || wave) && (values[2] <= 0.0f))) { Serial.println("ERR magnitude or timing"); return; }
    if (!outputs_active()) { if (!solve(values[0], values[1], false)) { Serial.println("ERR invalid prediction"); } return; }
    if (!motion.pose_valid || (motion.mode == Mode::COMMISSION)) { Serial.println("INHIBIT coordinated pose not established"); return; }
    if (pose && (motion.mode != Mode::POSE)) { Serial.println("ERR send RESUME before POSE"); return; }
    if (!solve(values[0], values[1], true)) { Serial.println("ERR bend exceeds approved limit or invalid model"); return; }
    motion.bend_deg = values[0]; motion.direction_deg = fmodf(values[1], 360.0f);
    motion.elapsed_s = 0.0f; motion.minimum_s = bend ? values[2] : 0.0f;
    motion.period_s = values[2]; motion.last_pose_us = micros();
    motion.mode = sweep ? Mode::SWEEP : curl ? Mode::CURL : wave ? Mode::WAVE : pose ? Mode::POSE : Mode::BEND;
    if (!pose) { Serial.println("Trajectory commanded; actual bend not measured"); }
}

/** @brief Initializes USB and inactive PWM pins; does not attach any servo. */
void setup()
{
    Serial.begin(115200);
    const uint16_t p10[3] = APP_PULSE_10_US;
    const uint16_t p90[3] = APP_PULSE_90_US;
    const uint16_t p170[3] = APP_PULSE_170_US;
    const int signs[3] = APP_WINDING_SIGNS;
    for (size_t i = 0U; i < 3U; ++i) {
        calibration.pulse[i][0] = p10[i]; calibration.pulse[i][1] = p90[i]; calibration.pulse[i][2] = p170[i];
        calibration.sign[i] = signs[i]; motion.angle[i] = APP_NEUTRAL_DEG; motion.target[i] = APP_NEUTRAL_DEG;
    }
    calibration.rate_deg_s = APP_RATE_DEG_S; calibration.bend_limit_deg = APP_BEND_LIMIT_DEG;
    disable_outputs(); last_tick_us = micros(); previous_usb = (bool)Serial;
}

/** @brief Services measured-time trajectories and bounded USB input without catch-up loops. */
void loop()
{
    control_tick(micros());
    const bool connected = (bool)Serial;
    if (previous_usb && !connected) { hold_command(); line_used = 0U; discard_line = false; }
    if (!previous_usb && connected) { Serial.println("Tentacle Arduino: HELP; no automatic arming or resume"); }
    previous_usb = connected;
    for (size_t budget = 0U; (budget < 32U) && (Serial.available() > 0); ++budget) {
        const int input = Serial.read();
        if (input < 0) { break; }
        if ((input == '\r') || (input == '\n')) {
            if (discard_line) { Serial.println("ERR entire invalid/overlong line discarded"); }
            else if (line_used > 0U) { line_buffer[line_used] = '\0'; process_line(line_buffer); }
            line_used = 0U; discard_line = false;
        } else if (!discard_line && ((input == 8) || (input == 127))) {
            if (line_used > 0U) { --line_used; }
        } else if ((input < 32) || (input > 126)) { discard_line = true; }
        else if (!discard_line) {
            if (line_used < sizeof(line_buffer) - 1U) { line_buffer[line_used++] = (char)input; }
            else { discard_line = true; }
        }
    }
    delay(1);
}
