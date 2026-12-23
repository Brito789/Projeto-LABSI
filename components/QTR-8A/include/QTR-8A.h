#ifndef QTR_8A_H
#define QTR_8A_H

void qtr_sensor_init(void);
float read_line_position(void);
float compute_pid_correction(float setpoint, float current_value);
void pid_reset(void);
void qtr_debug_print(float position, float correction);

#endif // QTR_8A_H