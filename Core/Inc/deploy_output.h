#ifndef DEPLOY_OUTPUT_H
#define DEPLOY_OUTPUT_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  bool armed;
  bool drogue_commanded;
  bool main_commanded;
  uint32_t drogue_started_ms;
  uint32_t main_started_ms;
} deploy_output_t;

void deploy_output_init(deploy_output_t *out);
void deploy_output_set_armed(deploy_output_t *out, bool armed);
void deploy_output_fire_drogue(deploy_output_t *out, uint32_t now_ms);
void deploy_output_fire_main(deploy_output_t *out, uint32_t now_ms);
void deploy_output_fault(deploy_output_t *out);
void deploy_output_update(deploy_output_t *out, uint32_t now_ms);

#endif
