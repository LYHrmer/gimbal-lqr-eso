/* Optional, synthetic GM6020 Yaw study. See docs/yaw_frequency_response.md.
 * No automatic enable or live gain switching. Keep Pitch on its own profile. */
#ifndef GM6020_YAW_DELAY_SIMULATION_CONFIG_H
#define GM6020_YAW_DELAY_SIMULATION_CONFIG_H

#include "simulation_config.h"

static inline YawConfig gm6020_yaw_delay_simulation_config(void)
{
    YawConfig cfg = gm6020_simulation_config();
    cfg.k_position = 74.50258638f;
    cfg.k_velocity = 2.946853870f;
    cfg.k_integral = 149.0051728f;
    cfg.eso_bandwidth_rad_s = 60.0f;
    cfg.eso_gain = 0.6f;
    return cfg;
}

#endif
