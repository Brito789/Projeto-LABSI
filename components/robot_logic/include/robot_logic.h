#ifndef ROBOT_LOGIC_H
#define ROBOT_LOGIC_H

typedef enum {
    STATE_LINE_FOLLOWING,
    STATE_WALL_FOLLOWING
} robot_state_t;

void robot_logic_init(void);
void robot_logic_step(void);

#endif // ROBOT_LOGIC_H