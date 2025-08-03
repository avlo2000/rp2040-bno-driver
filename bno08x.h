#ifndef BNO08X_H
#define BNO08X_H

#ifdef __cplusplus
extern "C" {
#endif

#include "hardware/i2c.h"
#include "pico/stdlib.h"
#include "sh2.h"
#include "sh2_SensorValue.h"
#include "sh2_err.h"
#include <stdio.h>

#define BNO08X_DEFAULT_ADDRESS 0x4B

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
#define I2C_BUFFER_LENGTH 32
#endif

#define SHTP_REPORT_COMMAND_RESPONSE 0xF1
#define SHTP_REPORT_COMMAND_REQUEST 0xF2
#define SHTP_REPORT_FRS_READ_RESPONSE 0xF3
#define SHTP_REPORT_FRS_READ_REQUEST 0xF4
#define SHTP_REPORT_PRODUCT_ID_RESPONSE 0xF8
#define SHTP_REPORT_PRODUCT_ID_REQUEST 0xF9
#define SHTP_REPORT_BASE_TIMESTAMP 0xFB
#define SHTP_REPORT_SET_FEATURE_COMMAND 0xFD

#define EXECUTABLE_RESET_COMPLETE 0x1

#define COMMAND_ERRORS 1
#define COMMAND_COUNTER 2
#define COMMAND_TARE 3
#define COMMAND_INITIALIZE 4
#define COMMAND_DCD 6
#define COMMAND_ME_CALIBRATE 7
#define COMMAND_DCD_PERIOD_SAVE 9
#define COMMAND_OSCILLATOR 10
#define COMMAND_CLEAR_DCD 11

#define CALIBRATE_ACCEL 0
#define CALIBRATE_GYRO 1
#define CALIBRATE_MAG 2
#define CALIBRATE_PLANAR_ACCEL 3
#define CALIBRATE_ACCEL_GYRO_MAG 4
#define CALIBRATE_STOP 5

#define TARE_AXIS_ALL 0x07
#define TARE_AXIS_Z 0x04

#define TARE_ROTATION_VECTOR 0
#define TARE_GAME_ROTATION_VECTOR 1
#define TARE_GEOMAGNETIC_ROTATION_VECTOR 2
#define TARE_GYRO_INTEGRATED_ROTATION_VECTOR 3
#define TARE_AR_VR_STABILIZED_ROTATION_VECTOR 4
#define TARE_AR_VR_STABILIZED_GAME_ROTATION_VECTOR 5

typedef struct {
  uint16_t rawQuatI, rawQuatJ, rawQuatK, rawQuatReal, rawQuatRadianAccuracy,
      quatAccuracy;
  uint8_t tapDetector;
  uint32_t timeStamp;
  uint8_t stabilityClassifier;
  uint8_t activityClassifier;
  uint8_t calibrationStatus;
  int16_t rotationVector_Q1;
  int16_t rotationVectorAccuracy_Q1;
  int16_t accelerometer_Q1;
  int16_t linear_accelerometer_Q1;
  int16_t gyro_Q1;
  int16_t magnetometer_Q1;
  int16_t angular_velocity_Q1;
  int16_t gravity_Q1;
  sh2_ProductIds_t prodIds;
  sh2_SensorValue_t sensorValue;
  sh2_Hal_t _HAL;
} bno08x_t;

bool bno08x_begin(bno08x_t *dev, uint8_t deviceAddress, i2c_inst_t *i2c_port);
bool bno08x_is_connected(bno08x_t *dev);
void bno08x_hardware_reset(bno08x_t *dev);
bool bno08x_was_reset(bno08x_t *dev);
uint8_t bno08x_get_reset_reason(bno08x_t *dev);
bool bno08x_enable_report(bno08x_t *dev, sh2_SensorId_t sensor,
                         uint32_t interval_us, uint32_t sensorSpecific);
bool bno08x_get_sensor_event(bno08x_t *dev);
uint8_t bno08x_get_sensor_event_id(bno08x_t *dev);
bool bno08x_soft_reset(bno08x_t *dev);
bool bno08x_service_bus(bno08x_t *dev);
bool bno08x_mode_on(bno08x_t *dev);
bool bno08x_mode_sleep(bno08x_t *dev);
float bno08x_q_to_float(int16_t fixedPointValue, uint8_t qPoint);
void bno08x_get_game_quat(bno08x_t *dev, float *i, float *j, float *k, float *real);
void bno08x_get_quat(bno08x_t *dev, float *i, float *j, float *k, float *real, float *rad_accuracy, uint8_t *accuracy);
void bno08x_get_linear_acceleration(bno08x_t *dev, float *x, float *y, float *z);
bool bno08x_set_calibration_config(bno08x_t *dev, uint8_t sensors);
bool bno08x_save_calibration(bno08x_t *dev);
uint8_t bno08x_getStabilityClassifier(bno08x_t *dev);
uint8_t bno08x_getActivityClassifier(bno08x_t *dev);
uint8_t bno08x_getActivityConfidence(bno08x_t *dev, uint8_t activity);

#ifdef __cplusplus
}
#endif

#endif // BNO08X_H