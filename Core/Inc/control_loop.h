#ifndef CONTROL_LOOP_H
#define CONTROL_LOOP_H

#include "main.h"

void Control_SetTarget(float target);
uint8_t Control_SetSine(float i_pp, float freq_hz);
void Control_StopSine(void);
uint8_t Control_IsSineEnabled(void);
uint8_t Control_SetGains(float k_ff, float kp, float ki, float kd);
uint8_t Control_SetGainsRL(float r_ohm, float l_mh, float kp, float ki, float kd);
void Control_GetGains(float *k_ff, float *kp, float *ki, float *kd);
void Control_GetRL(float *r_ohm, float *l_mh);
void Control_UpdateLoop_ISR(void);

#endif /* CONTROL_LOOP_H */
