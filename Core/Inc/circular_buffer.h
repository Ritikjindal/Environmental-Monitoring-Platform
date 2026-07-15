#ifndef CIRCULAR_BUFFER_H
#define CIRCULAR_BUFFER_H

#include "stdint.h"
#include "stdbool.h"
#include "sensor_manager.h"
#define CB_SIZE 32

typedef struct
{
    SensorData_t buffer[CB_SIZE];
    uint16_t head;
    uint16_t tail;
    uint16_t count;
} CircularBuffer_t;

void CB_Init(CircularBuffer_t *cb);

bool CB_Push(CircularBuffer_t *cb, SensorData_t *data);

bool CB_Pop(CircularBuffer_t *cb, SensorData_t *data);

bool CB_GetAverage(CircularBuffer_t *cb, SensorData_t *avg);


#endif
