#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#define APP_LOOP_PERIOD_MS                 10U
#define APP_LOG_PERIOD_MS                  100U
#define APP_HEARTBEAT_PERIOD_MS            500U

#define APP_MAIN_DEPLOY_ALTITUDE_M         600.0f
#define APP_APOGEE_MIN_TIME_MS             2000U
#define APP_APOGEE_MIN_ALTITUDE_M          50.0f
#define APP_APOGEE_VELOCITY_MPS           (-3.0f)
#define APP_MAIN_MIN_DELAY_AFTER_DROGUE_MS 1000U
#define APP_LAUNCH_ALTITUDE_M              15.0f
#define APP_LAUNCH_ACCEL_MPS2              29.4f
#define APP_LANDED_ALTITUDE_M              15.0f
#define APP_LANDED_VELOCITY_MPS            2.0f

#define APP_VERTICAL_AXIS_INDEX            2U
#define APP_GRAVITY_MPS2                   9.80665f

#define APP_DEPLOY_PULSE_MS                500U

/* Keep undefined for normal bring-up. GPIO commands remain low. */
/* #define ENABLE_DEPLOY_GPIO */

#endif
