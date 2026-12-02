#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

void encoder_init(void);
int32_t encoder_get_count_right(void);
int32_t encoder_get_count_left(void);
void encoder_reset_counts(void);


#endif // ENCODER_H