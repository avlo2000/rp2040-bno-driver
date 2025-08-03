#ifndef _PINOUT_H_
#define _PINOUT_H_

#include <pico/stdlib.h>
#include <stdio.h>

#define IMU_I2C_PORT i2c1
#define IMU_SDA_PIN 26
#define IMU_SCL_PIN 27
#define IMU_I2C_FREQ 400000 // 400kHz

#define LED_PIN 23
#define LED_COUNT 1

#endif