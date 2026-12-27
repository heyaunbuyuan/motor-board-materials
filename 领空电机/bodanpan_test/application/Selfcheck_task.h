#ifndef _SELFCHECK_TASK_H
#define _SELFCHECK_TASK_H

#include "main.h"\
// Motor lost count threshold
#define LOST_CNT_THRESHOLD 20

// Self-check task period (ms)
#define SELFCHECK_TASK_PERIOD 100

// Task function declaration
void Selfcheck_task(void const * argument);

#endif