#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "bno08x.h"
#include "pinout.h"
#include "i2c_utils.h"
#include "pico/binary_info.h"

#define RADIAL_ACCURACY_THRESHOLD 1.0f

typedef struct
{
    bno08x_t _dev;
    i2c_inst_t *_i2c;
} imu_device_t;

void init_gpio() {
  gpio_set_function(IMU_SDA_PIN, GPIO_FUNC_I2C);
  gpio_set_function(IMU_SCL_PIN, GPIO_FUNC_I2C);
  gpio_pull_up(IMU_SDA_PIN);
  gpio_pull_up(IMU_SCL_PIN);
  bi_decl(bi_2pins_with_func(IMU_SDA_PIN, IMU_SCL_PIN, GPIO_FUNC_I2C));
}

void imu_device_init(imu_device_t *device) {
  device->_i2c = IMU_I2C_PORT;
  while (!bno08x_begin(&device->_dev, 0x4A, device->_i2c)) {
    printf("BNO08x begin failed\n");
    sleep_ms(500);
    scan_i2c(device->_i2c);
  }

  while (!bno08x_set_calibration_config(&device->_dev, CALIBRATE_ACCEL | CALIBRATE_GYRO | CALIBRATE_MAG)) {
    printf("BNO08x calibration config failed\n");
    sleep_ms(500);
    scan_i2c(device->_i2c);
  }
  while (!bno08x_enable_report(&device->_dev, SH2_GAME_ROTATION_VECTOR, 5 * 1000, 0)) {
    printf("BNO08x report enabling failed\n");
    sleep_ms(200);
  }
  while (!bno08x_enable_report(&device->_dev, SH2_LINEAR_ACCELERATION, 1 * 1000, 0)) {
    printf("BNO08x report enabling failed\n");
    sleep_ms(200);
  }
}

void imu_device_spin(imu_device_t *device) {
  if (!bno08x_get_sensor_event(&device->_dev)) {
    return;
  }
  if (bno08x_get_sensor_event_id(&device->_dev) == SH2_GAME_ROTATION_VECTOR) {
    float q_x, q_y, q_z, q_w;
    bno08x_get_game_quat(&device->_dev, &q_x, &q_y, &q_z, &q_w);
  }
  if (bno08x_get_sensor_event_id(&device->_dev) == SH2_LINEAR_ACCELERATION) {
    float acc_x, acc_y, acc_z;
    bno08x_get_linear_acceleration(&device->_dev, &acc_x, &acc_y, &acc_z);

    // Get current timestamp in microseconds
    uint64_t timestamp_us = time_us_64();

    struct __attribute__((packed)) {
      uint64_t timestamp;
      float x;
      float y;
      float z;
    } acc_data = {timestamp_us, acc_x, acc_y, acc_z};
    
    uint8_t *bytes = (uint8_t*)&acc_data;
    for (int i = 0; i < sizeof(acc_data); i++) {
      printf("%02X ", bytes[i]);
    }
    printf("\n");
  }
}


int main()
{
    stdio_init_all();

    imu_device_t imu_device;
    init_gpio();
    imu_device_init(&imu_device);
    while (true) {
        imu_device_spin(&imu_device);
        sleep_ms(1);
    }
}
