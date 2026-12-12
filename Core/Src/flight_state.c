#include "flight_state.h"

#include "app_config.h"
#include <math.h>
#include <string.h>

#define APOGEE_CONFIRM_SAMPLES 5U
#define LANDED_CONFIRM_SAMPLES 500U

static void enter_state(flight_state_t *fsm, flight_state_id_t state, uint32_t now_ms)
{
  fsm->state = state;
  fsm->state_entered_ms = now_ms;
  fsm->apogee_confirm_count = 0U;
  fsm->landed_confirm_count = 0U;
}

void flight_state_init(flight_state_t *fsm, uint32_t now_ms)
{
  memset(fsm, 0, sizeof(*fsm));
  fsm->state = FLIGHT_STATE_CALIBRATING;
  fsm->state_entered_ms = now_ms;
}

flight_state_output_t flight_state_update(flight_state_t *fsm, const flight_state_input_t *in)
{
  flight_state_output_t out = {
    .state = fsm->state,
    .drogue_event = false,
    .main_event = false,
    .fault_event = false,
    .deployment_allowed = false
  };

  if (!in->sensors_ok && (fsm->state != FLIGHT_STATE_CALIBRATING) && (fsm->state != FLIGHT_STATE_FAULT)) {
    enter_state(fsm, FLIGHT_STATE_FAULT, in->time_ms);
    out.fault_event = true;
  }

  switch (fsm->state) {
    case FLIGHT_STATE_CALIBRATING:
      if (in->sensors_ok && ((in->time_ms - fsm->state_entered_ms) >= 3000U)) {
        enter_state(fsm, FLIGHT_STATE_ARMED_ON_PAD, in->time_ms);
      }
      break;

    case FLIGHT_STATE_ARMED_ON_PAD:
      out.deployment_allowed = true;
      if ((in->altitude_m >= APP_LAUNCH_ALTITUDE_M) || (in->acceleration_mps2 >= APP_LAUNCH_ACCEL_MPS2)) {
        fsm->launch_ms = in->time_ms;
        enter_state(fsm, FLIGHT_STATE_BOOST, in->time_ms);
      }
      break;

    case FLIGHT_STATE_BOOST:
      out.deployment_allowed = true;
      if ((in->time_ms - fsm->launch_ms) > 700U && in->velocity_mps > 20.0f) {
        enter_state(fsm, FLIGHT_STATE_COAST, in->time_ms);
      } else if ((in->time_ms - fsm->launch_ms) > 1500U) {
        enter_state(fsm, FLIGHT_STATE_COAST, in->time_ms);
      }
      break;

    case FLIGHT_STATE_COAST:
      out.deployment_allowed = true;
      if (((in->time_ms - fsm->launch_ms) >= APP_APOGEE_MIN_TIME_MS) &&
          (in->altitude_m >= APP_APOGEE_MIN_ALTITUDE_M) &&
          (in->velocity_mps <= APP_APOGEE_VELOCITY_MPS)) {
        fsm->apogee_confirm_count++;
      } else {
        fsm->apogee_confirm_count = 0U;
      }

      if ((fsm->apogee_confirm_count >= APOGEE_CONFIRM_SAMPLES) && !fsm->drogue_fired) {
        fsm->drogue_fired = true;
        fsm->drogue_ms = in->time_ms;
        out.drogue_event = true;
        enter_state(fsm, FLIGHT_STATE_DROGUE_DEPLOYED, in->time_ms);
      }
      break;

    case FLIGHT_STATE_DROGUE_DEPLOYED:
      out.deployment_allowed = true;
      if (!fsm->main_fired &&
          ((in->time_ms - fsm->drogue_ms) >= APP_MAIN_MIN_DELAY_AFTER_DROGUE_MS) &&
          (in->velocity_mps < -1.0f) &&
          (in->altitude_m <= APP_MAIN_DEPLOY_ALTITUDE_M)) {
        fsm->main_fired = true;
        fsm->main_ms = in->time_ms;
        out.main_event = true;
        enter_state(fsm, FLIGHT_STATE_MAIN_DEPLOYED, in->time_ms);
      }
      break;

    case FLIGHT_STATE_MAIN_DEPLOYED:
      out.deployment_allowed = true;
      if ((fabsf(in->velocity_mps) <= APP_LANDED_VELOCITY_MPS) && (in->altitude_m <= APP_LANDED_ALTITUDE_M)) {
        fsm->landed_confirm_count++;
      } else {
        fsm->landed_confirm_count = 0U;
      }
      if (fsm->landed_confirm_count >= LANDED_CONFIRM_SAMPLES) {
        enter_state(fsm, FLIGHT_STATE_LANDED, in->time_ms);
      }
      break;

    case FLIGHT_STATE_LANDED:
      break;

    case FLIGHT_STATE_FAULT:
    default:
      out.fault_event = true;
      break;
  }

  out.state = fsm->state;
  if (fsm->state == FLIGHT_STATE_FAULT) {
    out.deployment_allowed = false;
  }
  return out;
}

const char *flight_state_name(flight_state_id_t state)
{
  switch (state) {
    case FLIGHT_STATE_CALIBRATING:
      return "CALIBRATING";
    case FLIGHT_STATE_ARMED_ON_PAD:
      return "ARMED_ON_PAD";
    case FLIGHT_STATE_BOOST:
      return "BOOST";
    case FLIGHT_STATE_COAST:
      return "COAST";
    case FLIGHT_STATE_DROGUE_DEPLOYED:
      return "DROGUE_DEPLOYED";
    case FLIGHT_STATE_MAIN_DEPLOYED:
      return "MAIN_DEPLOYED";
    case FLIGHT_STATE_LANDED:
      return "LANDED";
    case FLIGHT_STATE_FAULT:
      return "FAULT";
    default:
      return "UNKNOWN";
  }
}
