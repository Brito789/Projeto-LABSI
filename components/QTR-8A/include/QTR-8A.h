#ifndef QTR_8A_H
#define QTR_8A_H

void qtr_sensor_init(void);
float read_line_position(void);
float compute_pid_correction(float setpoint, float current_value);
void pid_reset(void);

#endif // QTR_8A_H
