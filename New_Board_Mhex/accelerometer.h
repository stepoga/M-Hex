#ifndef ACCELEROMETER_H
#define ACCELEROMETER_H

#include <stdint.h>
#include <stdbool.h>

#define ACCEL_ADDR   (0b0011110 << 1)
#define ACCEL_ADDR2  (0b0011101 << 1)

bool configure_ctrl1(void);
bool write_accel_reg(uint8_t reg, uint8_t value);
int16_t get_acceleration(void);

#endif