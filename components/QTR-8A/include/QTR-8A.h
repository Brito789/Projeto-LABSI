#pragma once
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif  

void qtr_sensor_init(void);
void qtr_check_or_calibrate(void);
bool qtr_is_calibrated(void);

float read_line_position(void);
float compute_pid_correction(float setpoint, float current_value);
void pid_reset(void);

#ifdef __cplusplus
}
#endif  