#include "i2c_utils.h"
#include <stdio.h>
#include <pinout.h>

static bool reserved_addr(uint8_t addr) {
  return (addr & 0x78) == 0 || (addr & 0x78) == 0x78;
}

void handle_i2c_error(i2c_inst_t *i2c_port) { 
  printf("I2C Error\n"); 
  i2c_deinit(i2c_port);
  i2c_init(i2c_port, IMU_I2C_FREQ);
}

void scan_i2c(i2c_inst_t *i2c_port) {
  printf("\nI2C Bus Scan\n");
  printf("   0  1  2  3  4  5  6  7  8  9  A  B  C  D  E  F\n");

  for (int addr = 0; addr < (1 << 7); ++addr) {
    if (addr % 16 == 0) {
      printf("%02x ", addr);
    }

    int ret;
    uint8_t rxdata;
    if (reserved_addr(addr))
      ret = PICO_ERROR_GENERIC;
    else
      ret = i2c_read_blocking(i2c_port, addr, &rxdata, 1, false);

    printf(ret < 0 ? "." : "@");
    printf(addr % 16 == 15 ? "\n" : "  ");
  }
}
