#ifndef FLIGHT_STATE_H
#define FLIGHT_STATE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  FLIGHT_STATE_CALIBRATING = 0,
  FLIGHT_STATE_ARMED_ON_PAD,
  FLIGHT_STATE_BOOST,
  FLIGHT_STATE_COAST,
  FLIGHT_STATE_DROGUE_DEPLOYED,
  FLIGHT_STATE_MAIN_DEPLOYED,
  FLIGHT_STATE_LANDED,
  FLIGHT_STATE_FAULT
} flight_state_id_t;

typedef struct {
  uint32_t time_ms;
  float altitude_m;
  float velocity_mps;
  float acceleration_mps2;
  bool sensors_ok;
} flight_state_input_t;

typedef struct {
  flight_state_id_t state;
  bool drogue_event;
  bool main_event;
  bool fault_event;
  bool deployment_allowed;
} flight_state_output_t;

typedef struct {
  flight_state_id_t state;
  uint32_t state_entered_ms;
  uint32_t launch_ms;
  uint32_t drogue_ms;
  uint32_t main_ms;
  uint16_t apogee_confirm_count;
  uint16_t landed_confirm_count;
  bool drogue_fired;
  bool main_fired;
} flight_state_t;

void flight_state_init(flight_state_t *fsm, uint32_t now_ms);
flight_state_output_t flight_state_update(flight_state_t *fsm, const flight_state_input_t *in);
const char *flight_state_name(flight_state_id_t state);

#endif
