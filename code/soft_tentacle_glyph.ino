/*
 * 3-Tendon Soft Tentacle — Arduino IDE Sketch for PCBCUPID Glyph RP2040
 * ============================================================================
 * Works with Arduino IDE + Earle Philhower "Raspberry Pi Pico/RP2040" core:
 *   Tools -> Board -> Pcbcupid -> Pcbcupid GLYPH 2040  (or GLYPH MINI 2040)
 *   (If that board is not listed, choose "Raspberry Pi Pico".)
 *   Flash Size: 8MB | CPU Speed: 133 MHz
 *
 * Hardware configuration used by this sketch:
 *   - Board: PCBCUPID Glyph RP2040 (RP2040 @ 3.3 V logic, USB-C)
 *   - Servos: MG90S x3
 *       Servo 1 signal -> GP0 -> tendon A
 *       Servo 2 signal -> GP1 -> tendon B
 *       Servo 3 signal -> GP2 -> tendon C
 *     (GP0 may also drive an onboard LED on some boards; that is harmless.)
 *   - Servo limits: 10 - 170 deg, neutral 90 deg, 50 Hz PWM (500 - 2500 us)
 *   - Tentacle: ~231 mm total, ~225 mm routed, 21 segments, 2 mm center channel
 *   - String hole radius taper: linear 13.4 mm (base) -> 2.3 mm (tip), r_eff = 7.85 mm
 *   - Tendon layout: 0, 120, 240 deg CCW (looking from base toward tip)  [ASSUMED - verify]
 *   - Spool: diameter 80 mm -> radius R = 40.0 mm for all three            [VERIFY at the string groove]
 *   - Max bend: alpha_max = 45 deg (initial safe limit; raise with CAL ALPHAMAX)
 *   - Slack guard OFF, 1.0 mm pretension on every string
 *
 * BOOTLOADER:
 *   Hold BOOT, press & release RESET, then release BOOT -> RPI-RP2 drive appears.
 *   (Or send 'BOOTLOADER' over Serial once this sketch is running.)
 *
 * SAFETY:
 *   - Power servos from an EXTERNAL regulated 5-6 V supply (>= 2 A peak) and
 *     connect its GND to the board's GND. NEVER power MG90S servos from 3.3 V.
 *   - Disconnect external servo power while uploading.
 *   - Servos stay detached (relaxed) on boot until you send a CAL or motion command.
 *   - CAL values are NOT saved: they reset on reboot. Copy final values into
 *     init_defaults() below (use CAL DUMP to print them).
 *   - First test, with the strings slack, Serial Monitor (115200 baud, Newline):
 *       CAL ON -> CAL RAW 1 90 -> CAL RAW 2 90 -> CAL RAW 3 90 -> STATUS
 *     Move each servo a few degrees, check which string tightens, fix with
 *     CAL DIR / CAL MAP / CAL ANGLE_DIR, then try BEND 20 0 and so on.
 *   - With R = 40 mm, 1 deg of servo turn is about 5 deg of tentacle bend,
 *     so use small steps.
 */

#include <Arduino.h>
#include <Servo.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#if defined(ARDUINO_ARCH_RP2040) && !defined(ARDUINO_ARCH_MBED)
  #define HAS_PICO_BOOTROM 1
  #include <pico/bootrom.h>
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ============================================================================
// CONFIGURATION
// ============================================================================
static const char *SERVO_MODEL = "MG90S";
static const uint8_t SERVO_PINS[3] = {0, 1, 2}; // GP0, GP1, GP2

static const float ROUTED_LENGTH_MM = 225.0f;
static const float R_BASE_MM = 13.4f;
static const float R_TIP_MM = 2.3f;
static const uint16_t NUM_SEGMENTS = 21;

enum TaperProfile {
  TAPER_LINEAR = 0,
  TAPER_LOG_EXP = 1
};

struct TentacleParams {
  float routed_length_mm;
  float r_base_mm;
  float r_tip_mm;
  uint16_t num_segments;
  TaperProfile taper_profile;

  float phi_offset_deg;
  float angle_dir;          // +1 = CCW, -1 = CW (looking base -> tip)
  float alpha_max_deg;

  int8_t servo_to_tendon[3]; // 0=A, 1=B, 2=C
  float spool_radius_mm[3];
  float neutral_deg[3];
  float servo_dir[3];       // +1 = angle increase pays out string; -1 = pulls in
  float servo_min_deg[3];
  float servo_max_deg[3];
  float min_us[3];          // pulse width for 0 deg
  float max_us[3];          // pulse width for 180 deg

  float pretension_mm[3];   // static baseline pull-in (mm)
  bool slack_guard_enabled; // equal co-pull to prevent payout past zero-slack
  float min_tension_mm;     // minimum pull-in offset (mm)
};

struct IKResult {
  float requested_alpha_deg;
  float applied_alpha_deg;
  float theta_deg;
  float r_eff_mm;
  float delta_l_geom_mm[3];
  float delta_l_cmd_mm[3];
  float delta_l_sum_mm;
  float co_tension_mm;
  float servo_angle_deg[3];
  bool alpha_limited_by_max;
  bool alpha_limited_by_servo;
  bool limit_exceeded;
  bool valid;
};

enum Preset {
  PRESET_HOME = 0,
  PRESET_HOLD,
  PRESET_SWEEP,
  PRESET_CURL,
  PRESET_WAVE,
  PRESET_POSE
};

struct PresetConfig {
  Preset preset;
  float target_alpha_deg;
  float target_theta_deg;
  float ramp_time_s;
  float sweep_period_s;
  float curl_period_s;
  float wave_alpha_min_deg;
  float wave_alpha_max_deg;
  float wave_osc_period_s;
};

struct Pose {
  float alpha_deg;
  float theta_deg;
};

struct RateLimiter {
  float current_deg[3];
  float smoothed_target_deg[3];
  float max_speed_deg_s;
  float smooth_tau_s;
  bool initialized;
};

// ============================================================================
// GLOBAL STATE
// ============================================================================
static TentacleParams g_params;
static PresetConfig g_preset;
static RateLimiter g_limiter;
static IKResult g_last_ik;
static Servo g_servos[3];
static bool g_attached[3] = {false, false, false};
static float g_last_deg[3] = {90.0f, 90.0f, 90.0f};
static float g_last_us[3] = {1500.0f, 1500.0f, 1500.0f};

static bool g_cal_mode = false;
static bool g_outputs_enabled = false;
static bool g_prev_limited = false;
static float g_preset_elapsed_s = 0.0f;
static Pose g_preset_start = {0.0f, 0.0f};
static unsigned long g_last_pose_ms = 0;

static const float CONTROL_HZ = 50.0f;
static const float DT_S = 1.0f / CONTROL_HZ;
static const unsigned long PERIOD_US = 20000UL;
static unsigned long g_next_tick_us = 0;

static char g_cmd_buf[128];
static uint16_t g_cmd_len = 0;

// ============================================================================
// MATH & KINEMATICS
// ============================================================================
static inline float deg_to_rad(float d) { return d * (float)(M_PI / 180.0); }
static inline float rad_to_deg(float r) { return r * (float)(180.0 / M_PI); }

static float wrap_deg_0_360(float deg) {
  float w = fmodf(deg, 360.0f);
  if (w < 0.0f) w += 360.0f;
  return w;
}

static float smoothstep01(float x) {
  if (x <= 0.0f) return 0.0f;
  if (x >= 1.0f) return 1.0f;
  return 0.5f * (1.0f - cosf((float)M_PI * x));
}

static void init_defaults() {
  g_params.routed_length_mm = ROUTED_LENGTH_MM;
  g_params.r_base_mm = R_BASE_MM;
  g_params.r_tip_mm = R_TIP_MM;
  g_params.num_segments = NUM_SEGMENTS;
  g_params.taper_profile = TAPER_LINEAR;

  g_params.phi_offset_deg = 0.0f;
  g_params.angle_dir = 1.0f;     // CCW (verify)
  g_params.alpha_max_deg = 45.0f;

  g_params.servo_to_tendon[0] = 0; // S1 -> A
  g_params.servo_to_tendon[1] = 1; // S2 -> B
  g_params.servo_to_tendon[2] = 2; // S3 -> C

  for (int i = 0; i < 3; ++i) {
    g_params.spool_radius_mm[i] = 40.0f;   // 80 mm spool diameter
    g_params.neutral_deg[i] = 90.0f;
    g_params.servo_dir[i] = 1.0f;
    g_params.servo_min_deg[i] = 10.0f;
    g_params.servo_max_deg[i] = 170.0f;
    g_params.min_us[i] = 500.0f;
    g_params.max_us[i] = 2500.0f;
    g_params.pretension_mm[i] = 1.0f;      // light pretension on every string
  }

  g_params.slack_guard_enabled = false;    // off: B and C release half of what A pulls
  g_params.min_tension_mm = 0.0f;

  g_preset.preset = PRESET_HOME;
  g_preset.target_alpha_deg = 45.0f;
  g_preset.target_theta_deg = 0.0f;
  g_preset.ramp_time_s = 1.2f;
  g_preset.sweep_period_s = 6.0f;
  g_preset.curl_period_s = 6.0f;
  g_preset.wave_alpha_min_deg = 15.0f;
  g_preset.wave_alpha_max_deg = 45.0f;
  g_preset.wave_osc_period_s = 2.0f;

  for (int i = 0; i < 3; ++i) {
    g_limiter.current_deg[i] = g_params.neutral_deg[i];
    g_limiter.smoothed_target_deg[i] = g_params.neutral_deg[i];
  }
  g_limiter.max_speed_deg_s = 90.0f;
  g_limiter.smooth_tau_s = 0.08f;
  g_limiter.initialized = true;

  memset(&g_last_ik, 0, sizeof(g_last_ik));
}

static float hole_radius_at(const TentacleParams &p, float s_mm) {
  float u = s_mm / p.routed_length_mm;
  if (u < 0.0f) u = 0.0f;
  if (u > 1.0f) u = 1.0f;
  if (p.taper_profile == TAPER_LOG_EXP) {
    return p.r_base_mm * powf(p.r_tip_mm / p.r_base_mm, u);
  }
  return p.r_base_mm + (p.r_tip_mm - p.r_base_mm) * u;
}

static float compute_r_eff(const TentacleParams &p) {
  uint32_t n = (p.num_segments > 0) ? (uint32_t)p.num_segments * 10u : 210u;
  if (n < 200u) n = 200u;
  double L = (double)p.routed_length_mm;
  double ds = L / (double)n;
  double sum = 0.5 * ((double)hole_radius_at(p, 0.0f) +
                      (double)hole_radius_at(p, p.routed_length_mm));
  for (uint32_t k = 1; k < n; ++k) {
    sum += (double)hole_radius_at(p, (float)(k * ds));
  }
  return (float)((sum * ds) / L);
}

static void get_tendon_angles_deg(const TentacleParams &p, float phi_deg[3]) {
  for (int i = 0; i < 3; ++i) {
    phi_deg[i] = wrap_deg_0_360(p.phi_offset_deg + p.angle_dir * (120.0f * (float)i));
  }
}

static bool solve_ik(const TentacleParams &p, float alpha_deg, float theta_deg, IKResult &out) {
  memset(&out, 0, sizeof(out));
  out.requested_alpha_deg = alpha_deg;
  out.theta_deg = wrap_deg_0_360(theta_deg);
  out.r_eff_mm = compute_r_eff(p);

  float alpha_use = alpha_deg;
  if (alpha_use < 0.0f) {
    alpha_use = -alpha_use;
    out.theta_deg = wrap_deg_0_360(out.theta_deg + 180.0f);
  }
  if (alpha_use > p.alpha_max_deg) {
    alpha_use = p.alpha_max_deg;
    out.alpha_limited_by_max = true;
  }

  float phi_deg[3];
  get_tendon_angles_deg(p, phi_deg);
  float th_rad = deg_to_rad(out.theta_deg);

  float c[3];
  for (int i = 0; i < 3; ++i) {
    c[i] = -out.r_eff_mm * cosf(deg_to_rad(phi_deg[i]) - th_rad);
  }

  float alpha_rad_limit = deg_to_rad(alpha_use);

  // Uniform alpha reduction when any servo would cross [min_deg, max_deg]
  for (int s = 0; s < 3; ++s) {
    int t = p.servo_to_tendon[s];
    float rest_l = -p.pretension_mm[t];
    float rest_ang = p.neutral_deg[s] + p.servo_dir[s] * rad_to_deg(rest_l / p.spool_radius_mm[s]);
    if (rest_ang < p.servo_min_deg[s] - 1e-4f || rest_ang > p.servo_max_deg[s] + 1e-4f) {
      alpha_rad_limit = 0.0f;
      out.alpha_limited_by_servo = true;
      break;
    }
    float gain = p.servo_dir[s] * rad_to_deg(c[t] / p.spool_radius_mm[s]);
    if (gain > 1e-7f) {
      float a_max = (p.servo_max_deg[s] - rest_ang) / gain;
      if (a_max < alpha_rad_limit) {
        alpha_rad_limit = a_max;
        out.alpha_limited_by_servo = true;
      }
    } else if (gain < -1e-7f) {
      float a_max = (p.servo_min_deg[s] - rest_ang) / gain;
      if (a_max < alpha_rad_limit) {
        alpha_rad_limit = a_max;
        out.alpha_limited_by_servo = true;
      }
    }
  }
  if (alpha_rad_limit < 0.0f) alpha_rad_limit = 0.0f;

  // Refine uniform limit if dynamic slack guard co-tension is active
  if (p.slack_guard_enabled) {
    float lo = 0.0f;
    float hi = alpha_rad_limit;
    bool hi_ok = true;
    for (int pass = 0; pass < 24; ++pass) {
      float a_test = (pass == 0) ? hi : 0.5f * (lo + hi);
      float max_payout = -1e9f;
      for (int i = 0; i < 3; ++i) {
        float dl_pre = a_test * c[i] - p.pretension_mm[i];
        if (dl_pre > max_payout) max_payout = dl_pre;
      }
      float co_t = (max_payout + p.min_tension_mm > 0.0f) ? (max_payout + p.min_tension_mm) : 0.0f;
      bool ok = true;
      for (int s = 0; s < 3; ++s) {
        int t = p.servo_to_tendon[s];
        float dl_cmd = a_test * c[t] - p.pretension_mm[t] - co_t;
        float ang = p.neutral_deg[s] + p.servo_dir[s] * rad_to_deg(dl_cmd / p.spool_radius_mm[s]);
        if (ang < p.servo_min_deg[s] - 1e-4f || ang > p.servo_max_deg[s] + 1e-4f) {
          ok = false;
          break;
        }
      }
      if (pass == 0) {
        hi_ok = ok;
        if (hi_ok) break;
      } else {
        if (ok) lo = a_test;
        else hi = a_test;
      }
    }
    if (!hi_ok) {
      alpha_rad_limit = lo;
      out.alpha_limited_by_servo = true;
    }
  }

  out.applied_alpha_deg = rad_to_deg(alpha_rad_limit);
  out.limit_exceeded = out.alpha_limited_by_max || out.alpha_limited_by_servo ||
                       (fabsf(out.applied_alpha_deg - alpha_deg) > 1e-3f && alpha_deg >= 0.0f);

  float sum_g = 0.0f;
  float max_dl_pre = -1e9f;
  for (int i = 0; i < 3; ++i) {
    out.delta_l_geom_mm[i] = alpha_rad_limit * c[i];
    sum_g += out.delta_l_geom_mm[i];
    float dl_pre = out.delta_l_geom_mm[i] - p.pretension_mm[i];
    if (dl_pre > max_dl_pre) max_dl_pre = dl_pre;
  }
  out.delta_l_sum_mm = sum_g;

  float co_t = 0.0f;
  if (p.slack_guard_enabled && (max_dl_pre + p.min_tension_mm > 0.0f)) {
    co_t = max_dl_pre + p.min_tension_mm;
  }
  out.co_tension_mm = co_t;

  for (int i = 0; i < 3; ++i) {
    out.delta_l_cmd_mm[i] = out.delta_l_geom_mm[i] - p.pretension_mm[i] - co_t;
  }

  for (int s = 0; s < 3; ++s) {
    int t = p.servo_to_tendon[s];
    float ang = p.neutral_deg[s] + p.servo_dir[s] * rad_to_deg(out.delta_l_cmd_mm[t] / p.spool_radius_mm[s]);
    if (ang < p.servo_min_deg[s]) ang = p.servo_min_deg[s];
    if (ang > p.servo_max_deg[s]) ang = p.servo_max_deg[s];
    out.servo_angle_deg[s] = ang;
  }

  out.valid = true;
  return true;
}

static Pose eval_preset(const PresetConfig &cfg, float t_s, const Pose &start) {
  Pose out = {0.0f, 0.0f};
  if (t_s < 0.0f) t_s = 0.0f;
  float ramp_t = (cfg.ramp_time_s > 1e-3f) ? cfg.ramp_time_s : 1e-3f;

  switch (cfg.preset) {
    case PRESET_HOME: {
      float u = smoothstep01(t_s / ramp_t);
      out.alpha_deg = start.alpha_deg * (1.0f - u);
      out.theta_deg = wrap_deg_0_360(start.theta_deg);
      break;
    }
    case PRESET_HOLD: {
      float u = smoothstep01(t_s / ramp_t);
      out.alpha_deg = start.alpha_deg + (cfg.target_alpha_deg - start.alpha_deg) * u;
      float dth = fmodf(cfg.target_theta_deg - start.theta_deg + 540.0f, 360.0f) - 180.0f;
      out.theta_deg = wrap_deg_0_360(start.theta_deg + dth * u);
      break;
    }
    case PRESET_SWEEP: {
      float T = (cfg.sweep_period_s > 0.1f) ? cfg.sweep_period_s : 6.0f;
      float u = smoothstep01(t_s / ramp_t);
      out.alpha_deg = start.alpha_deg + (cfg.target_alpha_deg - start.alpha_deg) * u;
      out.theta_deg = wrap_deg_0_360(cfg.target_theta_deg + (360.0f * t_s) / T);
      break;
    }
    case PRESET_CURL: {
      float T = (cfg.curl_period_s > 0.2f) ? cfg.curl_period_s : 6.0f;
      float phase = (2.0f * (float)M_PI * t_s) / T;
      out.alpha_deg = cfg.target_alpha_deg * 0.5f * (1.0f - cosf(phase));
      out.theta_deg = wrap_deg_0_360(cfg.target_theta_deg);
      break;
    }
    case PRESET_WAVE: {
      float T_osc = (cfg.wave_osc_period_s > 0.2f) ? cfg.wave_osc_period_s : 2.0f;
      float T_swp = (cfg.sweep_period_s > 0.5f) ? cfg.sweep_period_s : 10.0f;
      float mid = 0.5f * (cfg.wave_alpha_min_deg + cfg.wave_alpha_max_deg);
      float amp = 0.5f * (cfg.wave_alpha_max_deg - cfg.wave_alpha_min_deg);
      float wave = mid + amp * sinf((2.0f * (float)M_PI * t_s) / T_osc);
      float u = smoothstep01(t_s / ramp_t);
      out.alpha_deg = start.alpha_deg + (wave - start.alpha_deg) * u;
      out.theta_deg = wrap_deg_0_360(cfg.target_theta_deg + (360.0f * t_s) / T_swp);
      break;
    }
    case PRESET_POSE: {
      // Live joystick pose: follow the latest target directly (the rate limiter smooths it)
      out.alpha_deg = cfg.target_alpha_deg;
      out.theta_deg = wrap_deg_0_360(cfg.target_theta_deg);
      break;
    }
  }
  if (out.alpha_deg < 0.0f) out.alpha_deg = 0.0f;
  return out;
}

static void limiter_step(RateLimiter &lim, const float target[3], float dt_s, float out[3]) {
  float goal[3];
  if (lim.smooth_tau_s > 1e-4f) {
    float k = 1.0f - expf(-dt_s / lim.smooth_tau_s);
    for (int i = 0; i < 3; ++i) {
      lim.smoothed_target_deg[i] += k * (target[i] - lim.smoothed_target_deg[i]);
      goal[i] = lim.smoothed_target_deg[i];
    }
  } else {
    for (int i = 0; i < 3; ++i) {
      lim.smoothed_target_deg[i] = target[i];
      goal[i] = target[i];
    }
  }

  float delta[3];
  float max_abs = 0.0f;
  for (int i = 0; i < 3; ++i) {
    delta[i] = goal[i] - lim.current_deg[i];
    float a = fabsf(delta[i]);
    if (a > max_abs) max_abs = a;
  }

  float max_step = lim.max_speed_deg_s * dt_s;
  float scale = (max_abs > max_step && max_abs > 1e-7f) ? (max_step / max_abs) : 1.0f;
  for (int i = 0; i < 3; ++i) {
    lim.current_deg[i] += delta[i] * scale;
    out[i] = lim.current_deg[i];
  }
}

// ============================================================================
// SERVO PWM DRIVER (50 Hz, calibrated us per servo)
// ============================================================================
static void write_servo_deg(int idx, float angle_deg) {
  if (angle_deg < g_params.servo_min_deg[idx]) angle_deg = g_params.servo_min_deg[idx];
  if (angle_deg > g_params.servo_max_deg[idx]) angle_deg = g_params.servo_max_deg[idx];

  float us = g_params.min_us[idx] + (angle_deg / 180.0f) * (g_params.max_us[idx] - g_params.min_us[idx]);
  if (us < 400.0f) us = 400.0f;
  if (us > 2600.0f) us = 2600.0f;

  if (!g_attached[idx]) {
    g_servos[idx].attach(SERVO_PINS[idx], (int)g_params.min_us[idx], (int)g_params.max_us[idx]);
    g_attached[idx] = true;
  }
  g_servos[idx].writeMicroseconds((int)(us + 0.5f));
  g_last_deg[idx] = angle_deg;
  g_last_us[idx] = us;
}

static void disable_all_servos() {
  for (int i = 0; i < 3; ++i) {
    if (g_attached[i]) {
      g_servos[i].detach();
      g_attached[i] = false;
    }
  }
  g_outputs_enabled = false;
}

// ============================================================================
// USB SERIAL CLI
// ============================================================================
static void str_to_upper(char *s) {
  while (*s) {
    *s = (char)toupper((unsigned char)*s);
    ++s;
  }
}

static const char *preset_name(Preset p) {
  switch (p) {
    case PRESET_HOME:  return "HOME";
    case PRESET_HOLD:  return "BEND/HOLD";
    case PRESET_SWEEP: return "SWEEP";
    case PRESET_CURL:  return "CURL";
    case PRESET_WAVE:  return "WAVE";
    case PRESET_POSE:  return "POSE (joystick)";
    default:           return "UNKNOWN";
  }
}

static void print_help() {
  Serial.println();
  Serial.println(F("=== Soft Tentacle USB Serial CLI ==="));
  Serial.println(F("Motion commands:"));
  Serial.println(F("  BEND <alpha_deg> <theta_deg> [ramp_s]"));
  Serial.println(F("  SWEEP [alpha_deg] [period_s]"));
  Serial.println(F("  CURL [peak_alpha_deg] [theta_deg] [period_s]"));
  Serial.println(F("  WAVE [alpha_min] [alpha_max] [osc_period_s] [sweep_period_s]"));
  Serial.println(F("  HOME [ramp_s]"));
  Serial.println(F("  POSE <alpha_deg> <theta_deg>      (live joystick; send repeatedly, 1 s timeout -> relaxes to straight)"));
  Serial.println(F("  STOP                              (detach servos / relax torque)"));
  Serial.println(F("  BOOTLOADER                        (reboot into BOOTSEL mode)"));
  Serial.println(F("  STATUS                            (show pose, delta_l, angles, cal)"));
  Serial.println(F("Calibration commands (not saved; reset on reboot):"));
  Serial.println(F("  CAL ON | CAL OFF"));
  Serial.println(F("  CAL RAW <1..3> <deg>              (direct manual servo move)"));
  Serial.println(F("  CAL US <1..3> <min_us> <max_us>   (0..180 deg pulse endpoints)"));
  Serial.println(F("  CAL NEUTRAL <1..3> <deg>"));
  Serial.println(F("  CAL SPOOL <1..3> <R_mm>"));
  Serial.println(F("  CAL DIR <1..3> <+1|-1>"));
  Serial.println(F("  CAL PRE <1..3> <mm>"));
  Serial.println(F("  CAL SLACK <0|1> [min_tension_mm]"));
  Serial.println(F("  CAL SPEED <deg_per_s> [tau_s]"));
  Serial.println(F("  CAL ALPHAMAX <deg>                (max bend limit, 1..180)"));
  Serial.println(F("  CAL ANGLE_DIR <+1|-1>             (CCW=+1, CW=-1)"));
  Serial.println(F("  CAL MAP <0..2> <0..2> <0..2>      (A=0, B=1, C=2)"));
  Serial.println(F("  CAL DUMP                          (print summary to copy into sketch)"));
  Serial.println(F("  HELP"));
  Serial.println();
}

static void print_status() {
  Serial.println();
  Serial.println(F("--- Status ---"));
  Serial.print(F("Mode: ")); Serial.print(preset_name(g_preset.preset));
  Serial.print(F(" | Cal: ")); Serial.print(g_cal_mode ? F("ON") : F("OFF"));
  Serial.print(F(" | PWM: ")); Serial.println(g_outputs_enabled ? F("ENABLED") : F("DISABLED"));

  Serial.print(F("r_eff: ")); Serial.print(compute_r_eff(g_params), 3);
  Serial.print(F(" mm | alpha_max: ")); Serial.print(g_params.alpha_max_deg, 1);
  Serial.print(F(" deg | angle_dir: ")); Serial.print(g_params.angle_dir > 0 ? F("+1 (CCW)") : F("-1 (CW)"));
  Serial.print(F(" | slack_guard: ")); Serial.println(g_params.slack_guard_enabled ? 1 : 0);

  if (g_last_ik.valid) {
    Serial.print(F("Pose: req=")); Serial.print(g_last_ik.requested_alpha_deg, 2);
    Serial.print(F(" applied=")); Serial.print(g_last_ik.applied_alpha_deg, 2);
    Serial.print(F(" theta=")); Serial.print(g_last_ik.theta_deg, 2);
    Serial.println(g_last_ik.limit_exceeded ? F(" [LIMITED]") : F(""));

    Serial.print(F("delta_l geom (mm): A=")); Serial.print(g_last_ik.delta_l_geom_mm[0], 3);
    Serial.print(F(" B=")); Serial.print(g_last_ik.delta_l_geom_mm[1], 3);
    Serial.print(F(" C=")); Serial.print(g_last_ik.delta_l_geom_mm[2], 3);
    Serial.print(F(" (sum=")); Serial.print(g_last_ik.delta_l_sum_mm, 5); Serial.println(F(")"));

    Serial.print(F("delta_l cmd  (mm): A=")); Serial.print(g_last_ik.delta_l_cmd_mm[0], 3);
    Serial.print(F(" B=")); Serial.print(g_last_ik.delta_l_cmd_mm[1], 3);
    Serial.print(F(" C=")); Serial.print(g_last_ik.delta_l_cmd_mm[2], 3);
    Serial.print(F(" (co_t=")); Serial.print(g_last_ik.co_tension_mm, 3); Serial.println(F(")"));
  }

  for (int i = 0; i < 3; ++i) {
    Serial.print(F("S")); Serial.print(i + 1);
    Serial.print(F(" (GP")); Serial.print(SERVO_PINS[i]);
    Serial.print(F(") -> T")); Serial.print((char)('A' + g_params.servo_to_tendon[i]));
    Serial.print(F(" | R=")); Serial.print(g_params.spool_radius_mm[i], 2);
    Serial.print(F(" | n=")); Serial.print(g_params.neutral_deg[i], 1);
    Serial.print(F(" | dir=")); Serial.print(g_params.servo_dir[i] > 0 ? F("+1") : F("-1"));
    Serial.print(F(" | pre=")); Serial.print(g_params.pretension_mm[i], 2);
    Serial.print(F(" | cur=")); Serial.print(g_last_deg[i], 2);
    Serial.print(F(" deg (")); Serial.print(g_last_us[i], 0); Serial.println(F(" us)"));
  }
  Serial.println(F("--------------"));
}

static void print_cal_dump() {
  Serial.println(F("\n/* Calibrated values for init_defaults() */"));
  Serial.print(F("g_params.angle_dir = ")); Serial.print(g_params.angle_dir > 0 ? F("1.0f;") : F("-1.0f;")); Serial.println();
  Serial.print(F("g_params.alpha_max_deg = ")); Serial.print(g_params.alpha_max_deg, 1); Serial.println(F("f;"));
  for (int i = 0; i < 3; ++i) {
    Serial.print(F("S")); Serial.print(i + 1);
    Serial.print(F(": tendon=")); Serial.print(g_params.servo_to_tendon[i]);
    Serial.print(F(", R=")); Serial.print(g_params.spool_radius_mm[i], 3);
    Serial.print(F(", neutral=")); Serial.print(g_params.neutral_deg[i], 2);
    Serial.print(F(", dir=")); Serial.print(g_params.servo_dir[i] > 0 ? F("+1") : F("-1"));
    Serial.print(F(", pre=")); Serial.print(g_params.pretension_mm[i], 3);
    Serial.print(F(", us=[")); Serial.print(g_params.min_us[i], 0); Serial.print(F(", ")); Serial.print(g_params.max_us[i], 0); Serial.println(F("]"));
  }
  Serial.print(F("slack_guard=")); Serial.print(g_params.slack_guard_enabled ? 1 : 0);
  Serial.print(F(", min_tension=")); Serial.print(g_params.min_tension_mm, 3);
  Serial.print(F(", max_speed=")); Serial.print(g_limiter.max_speed_deg_s, 1);
  Serial.print(F(", smooth_tau=")); Serial.println(g_limiter.smooth_tau_s, 3);
  Serial.println();
}

static void start_preset(Preset p) {
  if (g_last_ik.valid) {
    g_preset_start.alpha_deg = g_last_ik.applied_alpha_deg;
    g_preset_start.theta_deg = g_last_ik.theta_deg;
  } else {
    g_preset_start.alpha_deg = 0.0f;
    g_preset_start.theta_deg = g_preset.target_theta_deg;
  }
  g_preset.preset = p;
  g_preset_elapsed_s = 0.0f;
  g_cal_mode = false;
  g_outputs_enabled = true;
}

static void handle_cal(char *rest) {
  char *sub = strtok(rest, " \t");
  if (!sub) {
    Serial.println(F("ERR: missing CAL subcommand. Try HELP."));
    return;
  }
  str_to_upper(sub);

  if (strcmp(sub, "ON") == 0) {
    g_cal_mode = true;
    g_outputs_enabled = true;
    Serial.println(F("OK: CAL mode ON (direct manual servo control)."));
  } else if (strcmp(sub, "OFF") == 0) {
    g_cal_mode = false;
    Serial.println(F("OK: CAL mode OFF."));
  } else if (strcmp(sub, "DUMP") == 0) {
    print_cal_dump();
  } else if (strcmp(sub, "RAW") == 0) {
    if (!g_cal_mode) {
      Serial.println(F("ERR: run 'CAL ON' first."));
      return;
    }
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    if (!a1 || !a2) { Serial.println(F("ERR: usage CAL RAW <1..3> <deg>")); return; }
    int idx = atoi(a1) - 1;
    float deg = strtof(a2, NULL);
    if (idx < 0 || idx > 2) { Serial.println(F("ERR: servo must be 1..3")); return; }
    write_servo_deg(idx, deg);
    g_limiter.current_deg[idx] = g_last_deg[idx];
    g_limiter.smoothed_target_deg[idx] = g_last_deg[idx];
    Serial.print(F("OK: S")); Serial.print(idx + 1);
    Serial.print(F(" -> ")); Serial.print(g_last_deg[idx], 2);
    Serial.print(F(" deg (")); Serial.print(g_last_us[idx], 0); Serial.println(F(" us)"));
  } else if (strcmp(sub, "NEUTRAL") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    if (!a1 || !a2) { Serial.println(F("ERR: usage CAL NEUTRAL <1..3> <deg>")); return; }
    int idx = atoi(a1) - 1;
    float deg = strtof(a2, NULL);
    if (idx < 0 || idx > 2 || deg < g_params.servo_min_deg[idx] || deg > g_params.servo_max_deg[idx]) {
      Serial.println(F("ERR: invalid servo or neutral outside [10, 170]"));
      return;
    }
    g_params.neutral_deg[idx] = deg;
    Serial.print(F("OK: S")); Serial.print(idx + 1); Serial.print(F(" neutral = ")); Serial.println(deg, 2);
  } else if (strcmp(sub, "SPOOL") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    if (!a1 || !a2) { Serial.println(F("ERR: usage CAL SPOOL <1..3> <R_mm>")); return; }
    int idx = atoi(a1) - 1;
    float r = strtof(a2, NULL);
    if (idx < 0 || idx > 2 || !(r > 0.0f)) { Serial.println(F("ERR: invalid servo or R <= 0")); return; }
    g_params.spool_radius_mm[idx] = r;
    Serial.print(F("OK: S")); Serial.print(idx + 1); Serial.print(F(" R = ")); Serial.println(r, 3);
  } else if (strcmp(sub, "DIR") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    if (!a1 || !a2) { Serial.println(F("ERR: usage CAL DIR <1..3> <+1|-1>")); return; }
    int idx = atoi(a1) - 1;
    float d = strtof(a2, NULL);
    if (idx < 0 || idx > 2 || !(d == 1.0f || d == -1.0f)) { Serial.println(F("ERR: dir must be +1 or -1")); return; }
    g_params.servo_dir[idx] = d;
    Serial.print(F("OK: S")); Serial.print(idx + 1); Serial.print(F(" dir = ")); Serial.println(d > 0 ? F("+1") : F("-1"));
  } else if (strcmp(sub, "US") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    char *a3 = strtok(NULL, " \t");
    if (!a1 || !a2 || !a3) { Serial.println(F("ERR: usage CAL US <1..3> <min_us> <max_us>")); return; }
    int idx = atoi(a1) - 1;
    float lo = strtof(a2, NULL);
    float hi = strtof(a3, NULL);
    if (idx < 0 || idx > 2 || !(hi > lo)) { Serial.println(F("ERR: invalid servo or pulse range")); return; }
    g_params.min_us[idx] = lo;
    g_params.max_us[idx] = hi;
    Serial.print(F("OK: S")); Serial.print(idx + 1);
    Serial.print(F(" PWM = [")); Serial.print(lo, 0); Serial.print(F(", ")); Serial.print(hi, 0); Serial.println(F("] us"));
  } else if (strcmp(sub, "PRE") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    if (!a1 || !a2) { Serial.println(F("ERR: usage CAL PRE <1..3> <mm>")); return; }
    int idx = atoi(a1) - 1;
    float mm = strtof(a2, NULL);
    if (idx < 0 || idx > 2 || mm < 0.0f) { Serial.println(F("ERR: invalid servo or pre < 0")); return; }
    g_params.pretension_mm[idx] = mm;
    Serial.print(F("OK: S")); Serial.print(idx + 1); Serial.print(F(" pre = ")); Serial.println(mm, 3);
  } else if (strcmp(sub, "SLACK") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    if (!a1) { Serial.println(F("ERR: usage CAL SLACK <0|1> [min_tension_mm]")); return; }
    g_params.slack_guard_enabled = (atoi(a1) != 0);
    if (a2) {
      float mt = strtof(a2, NULL);
      if (mt >= 0.0f) g_params.min_tension_mm = mt;
    }
    Serial.print(F("OK: slack_guard=")); Serial.print(g_params.slack_guard_enabled ? 1 : 0);
    Serial.print(F(" min_tension=")); Serial.println(g_params.min_tension_mm, 3);
  } else if (strcmp(sub, "SPEED") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    if (!a1) { Serial.println(F("ERR: usage CAL SPEED <deg_per_s> [tau_s]")); return; }
    float spd = strtof(a1, NULL);
    if (spd > 0.0f) g_limiter.max_speed_deg_s = spd;
    if (a2) {
      float tau = strtof(a2, NULL);
      if (tau >= 0.0f) g_limiter.smooth_tau_s = tau;
    }
    Serial.print(F("OK: max_speed=")); Serial.print(g_limiter.max_speed_deg_s, 1);
    Serial.print(F(" deg/s tau=")); Serial.println(g_limiter.smooth_tau_s, 3);
  } else if (strcmp(sub, "ALPHAMAX") == 0) {
    char *a1 = strtok(NULL, " \t");
    if (!a1) { Serial.println(F("ERR: usage CAL ALPHAMAX <deg>")); return; }
    float a = strtof(a1, NULL);
    if (!(a >= 1.0f && a <= 180.0f)) { Serial.println(F("ERR: alpha_max must be 1..180 deg")); return; }
    g_params.alpha_max_deg = a;
    Serial.print(F("OK: alpha_max = ")); Serial.print(a, 1); Serial.println(F(" deg (raise slowly)"));
  } else if (strcmp(sub, "ANGLE_DIR") == 0) {
    char *a1 = strtok(NULL, " \t");
    float d = a1 ? strtof(a1, NULL) : 0.0f;
    if (!(d == 1.0f || d == -1.0f)) { Serial.println(F("ERR: usage CAL ANGLE_DIR <+1|-1>")); return; }
    g_params.angle_dir = d;
    Serial.println(d > 0 ? F("OK: angle_dir = +1 (CCW)") : F("OK: angle_dir = -1 (CW)"));
  } else if (strcmp(sub, "MAP") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    char *a3 = strtok(NULL, " \t");
    if (!a1 || !a2 || !a3) { Serial.println(F("ERR: usage CAL MAP <0..2> <0..2> <0..2>")); return; }
    int8_t m[3] = {(int8_t)atoi(a1), (int8_t)atoi(a2), (int8_t)atoi(a3)};
    bool seen[3] = {false, false, false};
    bool ok = true;
    for (int i = 0; i < 3; ++i) {
      if (m[i] < 0 || m[i] > 2 || seen[m[i]]) ok = false;
      else seen[m[i]] = true;
    }
    if (!ok) { Serial.println(F("ERR: MAP must be a permutation of 0 1 2")); return; }
    for (int i = 0; i < 3; ++i) g_params.servo_to_tendon[i] = m[i];
    Serial.print(F("OK: MAP S1->")); Serial.print((char)('A' + m[0]));
    Serial.print(F(" S2->")); Serial.print((char)('A' + m[1]));
    Serial.print(F(" S3->")); Serial.println((char)('A' + m[2]));
  } else {
    Serial.println(F("ERR: unknown CAL subcommand. Try HELP."));
  }
}

static void process_line(char *line) {
  char *cmd = strtok(line, " \t");
  if (!cmd) return;
  str_to_upper(cmd);

  if (strcmp(cmd, "HELP") == 0) {
    print_help();
  } else if (strcmp(cmd, "STATUS") == 0) {
    print_status();
  } else if (strcmp(cmd, "STOP") == 0) {
    disable_all_servos();
    Serial.println(F("OK: Servos detached (relaxed)."));
  } else if (strcmp(cmd, "BOOTLOADER") == 0) {
    disable_all_servos();
#if defined(HAS_PICO_BOOTROM)
    Serial.println(F("OK: Rebooting into USB BOOTSEL mode (disconnect servo power first!)."));
    Serial.flush();
    delay(100);
    reset_usb_boot(0, 0);
#else
    Serial.println(F("INFO: BOOTLOADER command requires Earle Philhower arduino-pico core. Use BOOTSEL button instead."));
#endif
  } else if (strcmp(cmd, "HOME") == 0) {
    char *a1 = strtok(NULL, " \t");
    if (a1) g_preset.ramp_time_s = strtof(a1, NULL);
    start_preset(PRESET_HOME);
    Serial.println(F("OK: HOME"));
  } else if (strcmp(cmd, "POSE") == 0) {
    // Silent on success (the joystick app sends this ~20 times per second)
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    if (!a1 || !a2) { Serial.println(F("ERR: usage POSE <alpha_deg> <theta_deg>")); return; }
    float a = strtof(a1, NULL);
    float th = strtof(a2, NULL);
    if (a < 0.0f) a = 0.0f;
    if (g_preset.preset != PRESET_POSE || !g_outputs_enabled || g_cal_mode) {
      start_preset(PRESET_POSE);
    }
    g_preset.target_alpha_deg = a;
    g_preset.target_theta_deg = th;
    g_last_pose_ms = millis();
  } else if (strcmp(cmd, "BEND") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    char *a3 = strtok(NULL, " \t");
    if (!a1 || !a2) { Serial.println(F("ERR: usage BEND <alpha_deg> <theta_deg> [ramp_s]")); return; }
    g_preset.target_alpha_deg = strtof(a1, NULL);
    g_preset.target_theta_deg = strtof(a2, NULL);
    if (a3) g_preset.ramp_time_s = strtof(a3, NULL);
    start_preset(PRESET_HOLD);
    Serial.print(F("OK: BEND alpha=")); Serial.print(g_preset.target_alpha_deg, 1);
    Serial.print(F(" theta=")); Serial.println(g_preset.target_theta_deg, 1);
  } else if (strcmp(cmd, "SWEEP") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    if (a1) g_preset.target_alpha_deg = strtof(a1, NULL);
    if (a2) g_preset.sweep_period_s = strtof(a2, NULL);
    start_preset(PRESET_SWEEP);
    Serial.print(F("OK: SWEEP alpha=")); Serial.print(g_preset.target_alpha_deg, 1);
    Serial.print(F(" period=")); Serial.println(g_preset.sweep_period_s, 2);
  } else if (strcmp(cmd, "CURL") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    char *a3 = strtok(NULL, " \t");
    if (a1) g_preset.target_alpha_deg = strtof(a1, NULL);
    if (a2) g_preset.target_theta_deg = strtof(a2, NULL);
    if (a3) g_preset.curl_period_s = strtof(a3, NULL);
    start_preset(PRESET_CURL);
    Serial.print(F("OK: CURL peak=")); Serial.print(g_preset.target_alpha_deg, 1);
    Serial.print(F(" theta=")); Serial.print(g_preset.target_theta_deg, 1);
    Serial.print(F(" period=")); Serial.println(g_preset.curl_period_s, 2);
  } else if (strcmp(cmd, "WAVE") == 0) {
    char *a1 = strtok(NULL, " \t");
    char *a2 = strtok(NULL, " \t");
    char *a3 = strtok(NULL, " \t");
    char *a4 = strtok(NULL, " \t");
    if (a1) g_preset.wave_alpha_min_deg = strtof(a1, NULL);
    if (a2) g_preset.wave_alpha_max_deg = strtof(a2, NULL);
    if (a3) g_preset.wave_osc_period_s = strtof(a3, NULL);
    if (a4) g_preset.sweep_period_s = strtof(a4, NULL);
    start_preset(PRESET_WAVE);
    Serial.println(F("OK: WAVE"));
  } else if (strcmp(cmd, "CAL") == 0) {
    char *rest = strtok(NULL, "");
    handle_cal(rest ? rest : (char *)"");
  } else {
    Serial.println(F("ERR: unknown command. Type HELP."));
  }
}

static void poll_serial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (g_cmd_len > 0) {
        g_cmd_buf[g_cmd_len] = '\0';
        process_line(g_cmd_buf);
        g_cmd_len = 0;
      }
    } else if (c == '\b' || c == 127) {
      if (g_cmd_len > 0) --g_cmd_len;
    } else if (g_cmd_len < sizeof(g_cmd_buf) - 1) {
      g_cmd_buf[g_cmd_len++] = c;
    }
  }
}

// ============================================================================
// ARDUINO SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  unsigned long wait_start = millis();
  while (!Serial && (millis() - wait_start < 2000UL)) {
    delay(10);
  }

  init_defaults();
  g_next_tick_us = micros() + PERIOD_US;

  Serial.println();
  Serial.print(F("Soft Tentacle Ready (Servo: "));
  Serial.print(SERVO_MODEL);
  Serial.print(F(", pins GP"));
  Serial.print(SERVO_PINS[0]); Serial.print(F("/GP"));
  Serial.print(SERVO_PINS[1]); Serial.print(F("/GP"));
  Serial.print(SERVO_PINS[2]);
  Serial.print(F(", R=")); Serial.print(g_params.spool_radius_mm[0], 1);
  Serial.print(F(" mm, r_eff=")); Serial.print(compute_r_eff(g_params), 2);
  Serial.print(F(" mm, alpha_max=")); Serial.print(g_params.alpha_max_deg, 1);
  Serial.println(F(" deg)"));
  Serial.println(F("Servos start DETACHED. Run 'CAL ON' -> 'CAL RAW 1..3 90' first. Type HELP for commands."));
}

void loop() {
  poll_serial();

  unsigned long now_us = micros();
  if ((long)(now_us - g_next_tick_us) >= 0) {
    g_next_tick_us += PERIOD_US;
    if ((long)(now_us - g_next_tick_us) > (long)(PERIOD_US * 2UL)) {
      g_next_tick_us = now_us + PERIOD_US;
    }

    if (g_outputs_enabled && !g_cal_mode) {
      // Safety: if the joystick app stops sending, relax back to straight after 1 s
      if (g_preset.preset == PRESET_POSE && (millis() - g_last_pose_ms) > 1000UL) {
        g_preset.target_alpha_deg = 0.0f;
      }
      g_preset_elapsed_s += DT_S;
      Pose target_pose = eval_preset(g_preset, g_preset_elapsed_s, g_preset_start);
      solve_ik(g_params, target_pose.alpha_deg, target_pose.theta_deg, g_last_ik);

      if (g_last_ik.limit_exceeded && !g_prev_limited) {
        Serial.print(F("WARN: pose clamped to alpha="));
        Serial.print(g_last_ik.applied_alpha_deg, 2);
        Serial.print(F(" deg (req ")); Serial.print(g_last_ik.requested_alpha_deg, 2);
        Serial.print(F(") at theta=")); Serial.print(g_last_ik.theta_deg, 1);
        Serial.println(F(" deg to preserve direction"));
      }
      g_prev_limited = g_last_ik.limit_exceeded;

      float cmd_deg[3];
      limiter_step(g_limiter, g_last_ik.servo_angle_deg, DT_S, cmd_deg);
      for (int i = 0; i < 3; ++i) {
        write_servo_deg(i, cmd_deg[i]);
      }
    }
  }
}
