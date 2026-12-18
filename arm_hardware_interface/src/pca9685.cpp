#include "arm_hardware_interface/pca9685.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <cmath>
#include <stdexcept>

namespace {
constexpr uint8_t MODE1 = 0x00;
constexpr uint8_t PRESCALE = 0xFE;
constexpr uint8_t LED0_ON_L = 0x06;
constexpr uint8_t MODE1_AI = 0x20;   // Auto-Increment bit - required for multi-byte writes in setPWM()
}

PCA9685::PCA9685(const std::string & i2c_bus, uint8_t address)
: bus_(i2c_bus), address_(address) {}

bool PCA9685::open()
{
  fd_ = ::open(bus_.c_str(), O_RDWR);
  if (fd_ < 0) return false;
  if (ioctl(fd_, I2C_SLAVE, address_) < 0) return false;

  // Normal mode, wake up, and enable register Auto-Increment.
  // Without AI set, the 4-byte block write in setPWM() doesn't advance the
  // internal register pointer between bytes, so ON/OFF values end up wrong.
  writeReg(MODE1, MODE1_AI);
  return true;
}

void PCA9685::close() { if (fd_ >= 0) ::close(fd_); }

void PCA9685::writeReg(uint8_t reg, uint8_t value)
{
  uint8_t buf[2] = {reg, value};
  if (write(fd_, buf, 2) != 2)
    throw std::runtime_error("PCA9685 I2C write failed");
}

uint8_t PCA9685::readReg(uint8_t reg)
{
  if (write(fd_, &reg, 1) != 1) throw std::runtime_error("PCA9685 I2C write failed");
  uint8_t val;
  if (read(fd_, &val, 1) != 1) throw std::runtime_error("PCA9685 I2C read failed");
  return val;
}

void PCA9685::setPWMFreq(double freq_hz)
{
  pwm_freq_ = freq_hz;
  double prescaleval = 25000000.0 / (4096 * freq_hz) - 1.0;
  uint8_t prescale = static_cast<uint8_t>(std::floor(prescaleval + 0.5));

  uint8_t oldmode = readReg(MODE1);
  uint8_t sleepmode = (oldmode & 0x7F) | 0x10;
  writeReg(MODE1, sleepmode);       // go to sleep to set prescale
  writeReg(PRESCALE, prescale);
  writeReg(MODE1, oldmode);
  usleep(5000);
  writeReg(MODE1, oldmode | 0x80);  // restart, auto-increment on
}

void PCA9685::setPWM(uint8_t channel, uint16_t on, uint16_t off)
{
  uint8_t reg = LED0_ON_L + 4 * channel;
  uint8_t buf[5] = {
    reg,
    static_cast<uint8_t>(on & 0xFF), static_cast<uint8_t>(on >> 8),
    static_cast<uint8_t>(off & 0xFF), static_cast<uint8_t>(off >> 8)
  };
  if (write(fd_, buf, 5) != 5)
    throw std::runtime_error("PCA9685 setPWM write failed");
}

void PCA9685::setServoPulseUs(uint8_t channel, double pulse_us)
{
  double period_us = 1e6 / pwm_freq_;
  uint16_t off = static_cast<uint16_t>((pulse_us / period_us) * 4096.0);
  setPWM(channel, 0, off);
}
