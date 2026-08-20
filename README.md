# Environmental Monitoring Platform

A low-power environmental monitoring system built on the STM32L476RG Nucleo-64 board, developed as part of PS-I (Practice School I) at C-DAC Hyderabad. Reads temperature, humidity, pressure, gas resistance, and ambient light, then logs and streams the data with FreeRTOS handling scheduling throughout.

The project went through three phases: DMA-driven sensor integration, power management and local storage, then wireless connectivity through a co-processor.

## Features

- **Sensors**: BME680 (temp/humidity/pressure/gas) and BH1750 (ambient light), both over I2C1 with DMA
- **RTOS**: FreeRTOS (CMSIS-RTOS v2) running three tasks — SensorTask, UARTTask, LogTask — synced with binary semaphores
- **Adaptive sampling**: 32-entry circular buffer computing moving averages, sample interval scales from 2s to 15s as readings stabilize
- **Low power**: STOP2 deep sleep between readings, woken via LPTIM1/LSI, with a custom `vPortSuppressTicksAndSleep` override to correct FreeRTOS tick counts after wake
- **Timestamps**: RTC clocked from LSE, backup registers guard against reinitializing on every reflash
- **Storage**: SD card logging over SPI2, using FatFs
- **Connectivity**: ESP32 co-processor over USART1, running NimBLE for BLE and Blynk for Wi-Fi/cloud streaming; USART2 kept free for debug output
- **Gas sensor burn-in**: 30-minute warm-up window tracked in RTC backup registers before gas readings are treated as valid

## Hardware

- STM32L476RG Nucleo-64 (MB1136 C-05)
- BME680 (environmental sensor)
- BH1750 (light sensor)
- ESP32 (BLE + Wi-Fi co-processor)
- microSD card + SPI breakout

## Firmware stack

- STM32CubeIDE / CubeMX, HAL drivers
- FreeRTOS (CMSIS-RTOS v2)
- FatFs
- Bosch bme68x driver (v4.4.8)
- ESP32 side: Arduino IDE, NimBLE 2.5.0, Blynk IoT

## Status

All three phases complete.
