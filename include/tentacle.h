/* Portable absolute tendon geometry; no hardware ownership. */
#ifndef TENTACLE_H
#define TENTACLE_H
#include <stdbool.h>
/** @brief Predicts constant-curvature tendon changes without moving hardware.
 * @param[in] direction_deg Clockwise direction viewed tip to base, finite degrees.
 * @param[in] bend_deg Nonnegative finite total bend in degrees.
 * @param[out] length_mm Borrowed array of three lengths; negative means pull.
 * @return true on valid input; false on invalid input or null destination.
 * @note The geometric model is provisional, not a tension measurement.
 */
bool tentacle_predict(float direction_deg, float bend_deg, float length_mm[3]);
#endif
