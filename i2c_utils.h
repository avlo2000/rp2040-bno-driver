#ifndef UTILS_H
#define UTILS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "hardware/i2c.h"

#define CONFIG_I2C_TIMEOUT_US 5000
void handle_i2c_error(i2c_inst_t *i2c_port);

void scan_i2c(i2c_inst_t *i2c_port);

#ifdef __cplusplus
}
#endif

#endif // UTILS_H
