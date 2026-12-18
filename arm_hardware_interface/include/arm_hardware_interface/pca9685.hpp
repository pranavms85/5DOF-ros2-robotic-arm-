#pragma once
#include <cstdint>
#include <string>

class PCA9685
{
public:
  PCA9685(const std::string & i2c_bus, uint8_t address);
  bool open();
  void close();

  // Set PWM frequency (Hz) - servos typically use 50Hz
  void setPWMFreq(double freq_hz);

  // Set pulse on/off ticks for a channel (0-15), 12-bit (0-4095)
  void setPWM(uint8_t channel, uint16_t on, uint16_t off);

  // Convenience: set pulse width in microseconds (typ. 500-2500us for servos)
  void setServoPulseUs(uint8_t channel, double pulse_us);

private:
  void writeReg(uint8_t reg, uint8_t value);
  uint8_t readReg(uint8_t reg);

  std::string bus_;
  uint8_t address_;
  int fd_{-1};
  double pwm_freq_{50.0};
};