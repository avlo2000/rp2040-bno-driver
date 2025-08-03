#include "bno08x.h"
#include "hardware/gpio.h"
#include "i2c_utils.h"
#include "pinout.h"
#include <math.h>
#include <string.h>

static int8_t _int_pin = -1, _reset_pin = -1;
static i2c_inst_t *_i2c_port = NULL;
static uint8_t _deviceAddress = BNO08X_DEFAULT_ADDRESS;
static sh2_SensorValue_t *_sensor_value = NULL;
static bool _reset_occurred = false;
static size_t _maxBufferSize = 32;

static int i2chal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len);
static int i2chal_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len,
                       uint32_t *t_us);
static void i2chal_close(sh2_Hal_t *self);
static int i2chal_open(sh2_Hal_t *self);
static uint32_t hal_get_time_us(sh2_Hal_t *self);
static void hal_callback(void *cookie, sh2_AsyncEvent_t *pEvent);
static void sensor_handler(void *cookie, sh2_SensorEvent_t *pEvent);
static bool i2c_write(const uint8_t *buffer, size_t len, bool stop,
                      const uint8_t *prefix_buffer, size_t prefix_len);
static bool i2c_read(uint8_t *buffer, size_t len, bool stop);
static bool _i2c_read(uint8_t *buffer, size_t len, bool stop);
static size_t max_buffer_size(void);

static bool bno08x_init(bno08x_t *dev);

bool bno08x_begin(bno08x_t *dev, uint8_t deviceAddress, i2c_inst_t *i2c_port) {
  _deviceAddress = deviceAddress;
  _i2c_port = i2c_port;
  i2c_init(i2c_port, IMU_I2C_FREQ);

  if (!bno08x_is_connected(dev)) {
    return false;
  }

  printf("I2C address found\n");

  dev->_HAL.open = i2chal_open;
  dev->_HAL.close = i2chal_close;
  dev->_HAL.read = i2chal_read;
  dev->_HAL.write = i2chal_write;
  dev->_HAL.getTimeUs = hal_get_time_us;

  return bno08x_init(dev);
}

void bno08x_get_quat(bno08x_t *dev, float *i, float *j, float *k, float *real,
                     float *rad_accuracy, uint8_t *accuracy) {
  *i = dev->sensorValue.un.rotationVector.i;
  *j = dev->sensorValue.un.rotationVector.j;
  *k = dev->sensorValue.un.rotationVector.k;
  *real = dev->sensorValue.un.rotationVector.real;
  if (rad_accuracy != NULL)
    *rad_accuracy = dev->sensorValue.un.rotationVector.accuracy;
  if (accuracy != NULL)
    *accuracy = dev->quatAccuracy;
}

void bno08x_get_game_quat(bno08x_t *dev, float *i, float *j, float *k, float *real) {
  *i = dev->sensorValue.un.gameRotationVector.i;
  *j = dev->sensorValue.un.gameRotationVector.j;
  *k = dev->sensorValue.un.gameRotationVector.k;
  *real = dev->sensorValue.un.gameRotationVector.real;
}

void bno08x_get_linear_acceleration(bno08x_t *dev, float *x, float *y, float *z) {
  *x = dev->sensorValue.un.linearAcceleration.x;
  *y = dev->sensorValue.un.linearAcceleration.y;
  *z = dev->sensorValue.un.linearAcceleration.z;
}

void bno08x_get_acceleration(bno08x_t *dev, float *x, float *y, float *z) {
  *x = dev->sensorValue.un.accelerometer.x;
  *y = dev->sensorValue.un.accelerometer.y;
  *z = dev->sensorValue.un.accelerometer.z;
}

uint8_t bno08x_getStabilityClassifier(bno08x_t *dev) {
  return dev->sensorValue.un.stabilityClassifier.classification;
}

uint8_t bno08x_getActivityClassifier(bno08x_t *dev) {
  return dev->sensorValue.un.personalActivityClassifier.mostLikelyState;
}

uint8_t bno08x_getActivityConfidence(bno08x_t *dev, uint8_t activity) {
  return dev->sensorValue.un.personalActivityClassifier.confidence[activity];
}

uint64_t bno08x_get_time_stamp(bno08x_t *dev) {
  return dev->sensorValue.timestamp;
}

bool bno08x_service_bus(bno08x_t *dev) {
  sh2_service();
  return true;
}

bool bno08x_soft_reset(bno08x_t *dev) {
  int status = sh2_devReset();
  return status == SH2_OK;
}

bool bno08x_mode_on(bno08x_t *dev) {
  int status = sh2_devOn();
  return status == SH2_OK;
}

bool bno08x_mode_sleep(bno08x_t *dev) {
  int status = sh2_devSleep();
  return status == SH2_OK;
}

uint8_t bno08x_get_reset_reason(bno08x_t *dev) {
  return dev->prodIds.entry[0].resetCause;
}

float bno08x_q_to_float(int16_t fixedPointValue, uint8_t qPoint) {
  float qFloat = fixedPointValue;
  qFloat *= pow(2, qPoint * -1);
  return qFloat;
}

bool bno08x_set_calibration_config(bno08x_t *dev, uint8_t sensors) {
  int status = sh2_setCalConfig(sensors);
  return status == SH2_OK;
}

bool bno08x_save_calibration(bno08x_t *dev) {
  int status = sh2_saveDcdNow();
  return status == SH2_OK;
}

bool bno08x_init(bno08x_t *dev) {
  int status;

  bno08x_hardware_reset(dev);

  status = sh2_open(&dev->_HAL, hal_callback, NULL);
  if (status != SH2_OK) {
    return false;
  }

  memset(&dev->prodIds, 0, sizeof(dev->prodIds));
  status = sh2_getProdIds(&dev->prodIds);
  if (status != SH2_OK) {
    return false;
  }

  sh2_setSensorCallback(sensor_handler, NULL);

  return true;
}

bool bno08x_was_reset(bno08x_t *dev) {
  bool x = _reset_occurred;
  _reset_occurred = false;
  return x;
}

bool bno08x_get_sensor_event(bno08x_t *dev) {
  _sensor_value = &dev->sensorValue;
  _sensor_value->timestamp = 0;
  sh2_service();
  return _sensor_value->timestamp != 0 ||
         _sensor_value->sensorId == SH2_GYRO_INTEGRATED_RV;
}

bool bno08x_enable_report(bno08x_t *dev, sh2_SensorId_t sensorId,
                          uint32_t interval_us, uint32_t sensorSpecific) {
  static sh2_SensorConfig_t config;

  config.changeSensitivityEnabled = false;
  config.wakeupEnabled = false;
  config.changeSensitivityRelative = false;
  config.alwaysOnEnabled = false;
  config.changeSensitivity = 0;
  config.batchInterval_us = 0;
  config.sensorSpecific = sensorSpecific;
  config.reportInterval_us = interval_us;

  int status = sh2_setSensorConfig(sensorId, &config);
  return status == SH2_OK;
}

static int i2chal_open(sh2_Hal_t *self) {
  uint8_t softreset_pkt[] = {5, 0, 1, 0, 1};
  bool success = false;
  for (uint8_t attempts = 0; attempts < 5; attempts++) {
    if (i2c_write(softreset_pkt, 5, true, NULL, 0)) {
      success = true;
      break;
    }
    sleep_ms(30);
  }
  if (!success) {
    return -1;
  }
  sleep_ms(300);
  return 0;
}

static void i2chal_close(sh2_Hal_t *self) {}

static int i2chal_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len,
                       uint32_t *t_us) {
  uint8_t header[4];
  if (!i2c_read(header, 4, true)) {
    return 0;
  }
  uint16_t packet_size = (uint16_t)header[0] | (uint16_t)header[1] << 8;
  packet_size &= ~0x8000;

  size_t i2c_buffer_max = max_buffer_size();

  if (packet_size > len) {
    return 0;
  }
  uint16_t cargo_remaining = packet_size;
  uint8_t i2c_buffer[i2c_buffer_max];
  uint16_t read_size;
  uint16_t cargo_read_amount = 0;
  bool first_read = true;

  while (cargo_remaining > 0) {
    if (first_read) {
      read_size = fmin(i2c_buffer_max, (size_t)cargo_remaining);
    } else {
      read_size = fmin(i2c_buffer_max, (size_t)cargo_remaining + 4);
    }

    if (!i2c_read(i2c_buffer, read_size, true)) {
      return 0;
    }

    if (first_read) {
      cargo_read_amount = read_size;
      memcpy(pBuffer, i2c_buffer, cargo_read_amount);
      first_read = false;
    } else {
      cargo_read_amount = read_size - 4;
      memcpy(pBuffer, i2c_buffer + 4, cargo_read_amount);
    }
    pBuffer += cargo_read_amount;
    cargo_remaining -= cargo_read_amount;
  }

  return packet_size;
}

static int i2chal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len) {
  size_t i2c_buffer_max = max_buffer_size();
  uint16_t write_size = fmin(i2c_buffer_max, len);

  if (!i2c_write(pBuffer, write_size, true, NULL, 0)) {
    return 0;
  }

  return write_size;
}

static void hal_hardwareReset(void) {
  if (_reset_pin != -1) {
    gpio_init(_reset_pin);
    gpio_set_dir(_reset_pin, GPIO_OUT);
    gpio_put(_reset_pin, 1);
    sleep_ms(10);
    gpio_put(_reset_pin, 0);
    sleep_ms(10);
    gpio_put(_reset_pin, 1);
    sleep_ms(10);
  }
}

static uint32_t hal_get_time_us(sh2_Hal_t *self) {
  uint64_t t = to_us_since_boot(get_absolute_time());
  return t;
}

static void hal_callback(void *cookie, sh2_AsyncEvent_t *pEvent) {
  if (pEvent->eventId == SH2_RESET) {
    _reset_occurred = true;
  }
}

static void sensor_handler(void *cookie, sh2_SensorEvent_t *event) {
  int rc = sh2_decodeSensorEvent(_sensor_value, event);
  if (rc != SH2_OK) {
    _sensor_value->timestamp = 0;
  }
}

void bno08x_hardware_reset(bno08x_t *dev) { hal_hardwareReset(); }

uint8_t bno08x_get_sensor_event_id(bno08x_t *dev) {
  return _sensor_value->sensorId;
}

bool bno08x_is_connected(bno08x_t *dev) {
  uint8_t dummy;
  int result = i2c_read_timeout_us(_i2c_port, _deviceAddress, &dummy, 1, false,
                                   CONFIG_I2C_TIMEOUT_US);

  if (result == PICO_ERROR_GENERIC || result == PICO_ERROR_TIMEOUT) {
    // printf("I2C Error %d\n", result);
    handle_i2c_error(_i2c_port);
  }

  return result > 0;
}

bool i2c_write(const uint8_t *buffer, size_t len, bool stop,
               const uint8_t *prefix_buffer, size_t prefix_len) {
  if ((len + prefix_len) > max_buffer_size()) {
    return false;
  }

  uint8_t combined_buffer[max_buffer_size()];
  size_t total_len = 0;

  if (prefix_len != 0 && prefix_buffer != NULL) {
    memcpy(combined_buffer, prefix_buffer, prefix_len);
    total_len += prefix_len;
  }

  memcpy(combined_buffer + total_len, buffer, len);
  total_len += len;

  int bytes_written =
      i2c_write_timeout_us(_i2c_port, _deviceAddress, combined_buffer, total_len,
                           !stop, CONFIG_I2C_TIMEOUT_US);

  if (bytes_written == PICO_ERROR_GENERIC ||
      bytes_written == PICO_ERROR_TIMEOUT) {
    handle_i2c_error(_i2c_port);
  }

  return bytes_written == total_len;
}

bool i2c_read(uint8_t *buffer, size_t len, bool stop) {
  size_t pos = 0;
  while (pos < len) {
    size_t read_len =
        (len - pos) > max_buffer_size() ? max_buffer_size() : (len - pos);
    bool read_stop = pos < (len - read_len) ? false : stop;
    if (!_i2c_read(buffer + pos, read_len, read_stop)) {
      return false;
    }
    pos += read_len;
  }
  return true;
}

bool _i2c_read(uint8_t *buffer, size_t len, bool stop) {
  int bytes_read = i2c_read_timeout_us(_i2c_port, _deviceAddress, buffer, len,
                                       !stop, CONFIG_I2C_TIMEOUT_US);

  if (bytes_read == PICO_ERROR_GENERIC || bytes_read == PICO_ERROR_TIMEOUT) {
    handle_i2c_error(_i2c_port);
  }

  return bytes_read == len;
}

size_t max_buffer_size(void) { return _maxBufferSize; }