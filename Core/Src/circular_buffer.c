
#include "circular_buffer.h"

void CB_Init(CircularBuffer_t *cb)
{
    cb->head = 0;
    cb->tail = 0;
    cb->count = 0;
}

bool CB_Push(CircularBuffer_t *cb, SensorData_t *data)
{
    cb->buffer[cb->head] = *data;

    cb->head = (cb->head + 1) % CB_SIZE;

    if(cb->count < CB_SIZE)
    {
        cb->count++;
    }
    else
    {
        cb->tail = (cb->tail + 1) % CB_SIZE;
    }

    return true;
}

bool CB_Pop(CircularBuffer_t *cb, SensorData_t *data)
{
    if(cb->count == 0)
        return false;

    *data = cb->buffer[cb->tail];

    cb->tail = (cb->tail + 1) % CB_SIZE;

    cb->count--;

    return true;
}

bool CB_GetAverage(CircularBuffer_t *cb, SensorData_t *avg)
{
    if (cb->count == 0)
    {
        return false;
    }

    float sumTemp = 0.0f, sumHum = 0.0f, sumPres = 0.0f, sumGas = 0.0f, sumLux = 0.0f;
    uint16_t gasCount = 0;
    uint16_t idx = cb->tail;

    for (uint16_t i = 0; i < cb->count; i++)
    {
        sumTemp += cb->buffer[idx].temperature;
        sumHum  += cb->buffer[idx].humidity;
        sumPres += cb->buffer[idx].pressure;
        sumLux  += cb->buffer[idx].lux;

        if (cb->buffer[idx].gas_valid)
        {
            sumGas += cb->buffer[idx].gas_resistance;
            gasCount++;
        }

        idx = (idx + 1) % CB_SIZE;
    }

    avg->temperature = sumTemp / cb->count;
    avg->humidity    = sumHum  / cb->count;
    avg->pressure    = sumPres / cb->count;
    avg->lux         = sumLux  / cb->count;

    if (gasCount > 0)
    {
        avg->gas_resistance = sumGas / gasCount;
        avg->gas_valid      = true;
    }
    else
    {
        avg->gas_resistance = 0.0f;
        avg->gas_valid      = false;   /* no valid gas samples in the whole window yet */
    }

    return true;
}

