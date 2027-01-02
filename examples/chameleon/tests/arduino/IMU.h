#pragma once
// The IMU of the OpenCR core, for a computer: at rest, upright
struct cIMU {
  struct {
    int16_t gyroADC[3]{0, 0, 0}, accADC[3]{0, 0, 16384};
    void gyro_cali_start() {}
    bool gyro_cali_get_done() { return true; }
  } SEN;
  float quat[4]{1, 0, 0, 0};
  void begin() {}
  void update() { std::this_thread::sleep_for(std::chrono::microseconds(200)); }
};
