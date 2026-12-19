/* Provisional constant-curvature tendon geometry, independent of the SDK. */
#include "tentacle.h"
#include <math.h>
#include <stddef.h>
#include "app_config.h"

bool tentacle_predict(float direction_deg, float bend_deg, float length_mm[3])
{
    const float radians_per_degree = 0.017453292519943295f;
    const float radius_mm = (APP_RADIUS_BASE_MM + APP_RADIUS_TIP_MM) * 0.5f;
    if ((length_mm == NULL) || !isfinite(direction_deg) ||
        !isfinite(bend_deg) || (bend_deg < 0.0f))
    {
        return false;
    }
    const float direction = fmodf(direction_deg, 360.0f);
    const float bend_rad = bend_deg * radians_per_degree;
    for (unsigned int index = 0U; index < APP_SERVO_COUNT; ++index)
    {
        const float alpha_deg = (float)index * 120.0f;
        const float length = -radius_mm * bend_rad *
            cosf((alpha_deg - direction) * radians_per_degree);
        if (!isfinite(length))
        {
            return false;
        }
        length_mm[index] = length;
    }
    return true;
}
