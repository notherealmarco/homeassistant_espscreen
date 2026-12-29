#include "xpt2046.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <algorithm>

namespace esphome::xpt2046 {

static const char *const TAG = "xpt2046";

void XPT2046Component::setup() {
  if (this->irq_pin_ != nullptr) {
    // The pin reports a touch with a falling edge. Unfortunately the pin goes also changes state
    // while the channels are read and wiring it as an interrupt is not straightforward and would
    // need careful masking. A GPIO poll is cheap so we'll just use that.

    this->irq_pin_->setup();  // INPUT
    this->irq_pin_->pin_mode(gpio::FLAG_INPUT | gpio::FLAG_PULLUP);
    this->irq_pin_->setup();
    this->attach_interrupt_(this->irq_pin_, gpio::INTERRUPT_FALLING_EDGE);
  }
  this->spi_setup();
  this->read_adc_(0xD0);  // ADC powerdown, enable PENIRQ pin
}

void XPT2046Component::update_touches() {
  int16_t data[6] = {}, x_raw, y_raw, z_raw;
  bool touch = false;

  enable();

  // The first answer after the chip slept is read before the film has settled: it is asked again and only logged.
  const int16_t first = this->read_adc_(0xB1 /* touch_pressure_1 */);
  int16_t touch_pressure_1 = this->read_adc_(0xB1 /* touch_pressure_1 */);
  int16_t touch_pressure_2 = this->read_adc_(0xC1 /* touch_pressure_2 */);
  z_raw = touch_pressure_1 + 0xfff - touch_pressure_2;
  ESP_LOGVV(TAG, "Touchscreen Update z = %d", z_raw);
  touch = (z_raw >= this->threshold_);
  if (touch) {
    read_adc_(0xD1 /* X */);  // dummy Y measure, 1st is always noisy
    data[0] = this->read_adc_(0x91 /* Y */);
    data[1] = this->read_adc_(0xD1 /* X */);  // make 3 x-y measurements
    data[2] = this->read_adc_(0x91 /* Y */);
    data[3] = this->read_adc_(0xD1 /* X */);
    data[4] = this->read_adc_(0x91 /* Y */);
  }

  data[5] = this->read_adc_(0xD0 /* X */);  // Last X touch power down

  disable();

  const bool pressed = touch;
  const Readings readings{touch_pressure_1, touch_pressure_2, {data[1], data[3], data[5]}, {data[0], data[2], data[4]}};
  touch = touch && readings.believable();

  // Test build only: every sample taken for a finger, and one in ten of the others, so the log slows the screen little.
  const uint32_t now = millis();
  static uint32_t last_poll = 0;
  static uint32_t polls = 0, refused = 0;
  const uint32_t gap = now - last_poll;
  last_poll = now;
  ++polls;
  if (pressed && !touch) ++refused;
  if (touch || polls % 10 == 0) {
    ESP_LOGI(TAG, "%s first=%d z1=%d z2=%d x=%d,%d,%d y=%d,%d,%d gap=%u polls=%u refused=%u", touch ? "finger" : "idle",
             first, touch_pressure_1, touch_pressure_2, data[1], data[3], data[5], data[0], data[2], data[4],
             (unsigned) gap, (unsigned) polls, (unsigned) refused);
  }

  if (touch) {
    x_raw = best_two_avg(data[1], data[3], data[5]);
    y_raw = best_two_avg(data[0], data[2], data[4]);

    ESP_LOGD(TAG, "Touchscreen Update [%d, %d], z = %d", x_raw, y_raw, z_raw);

    if (this->filter_.sample(true, x_raw, y_raw) == TouchFilter::POSITION) {
      this->add_raw_touch_position_(0,
          this->correction_.x(this->filter_.x(), this->filter_.y()),
          this->correction_.y(this->filter_.x(), this->filter_.y()), z_raw);
    } else {
      this->skip_update_ = true;
    }
  } else if (this->filter_.sample(false, 0, 0) == TouchFilter::HOLD) {
    this->skip_update_ = true;
  }
}

void XPT2046Component::dump_config() {
  ESP_LOGCONFIG(TAG,
                "XPT2046:\n"
                "  X min: %d\n"
                "  X max: %d\n"
                "  Y min: %d\n"
                "  Y max: %d\n"
                "  Swap X/Y: %s\n"
                "  Invert X: %s\n"
                "  Invert Y: %s\n"
                "  threshold: %d",
                this->x_raw_min_, this->x_raw_max_, this->y_raw_min_, this->y_raw_max_, YESNO(this->swap_x_y_),
                YESNO(this->invert_x_), YESNO(this->invert_y_), this->threshold_);
  LOG_PIN("  IRQ Pin: ", this->irq_pin_);
  LOG_UPDATE_INTERVAL(this);
}

// float XPT2046Component::get_setup_priority() const { return setup_priority::DATA; }

int16_t XPT2046Component::best_two_avg(int16_t value1, int16_t value2, int16_t value3) {
  int16_t delta_a, delta_b, delta_c;
  int16_t reta = 0;

  delta_a = (value1 > value2) ? value1 - value2 : value2 - value1;
  delta_b = (value1 > value3) ? value1 - value3 : value3 - value1;
  delta_c = (value3 > value2) ? value3 - value2 : value2 - value3;

  if (delta_a <= delta_b && delta_a <= delta_c) {
    reta = (value1 + value2) >> 1;
  } else if (delta_b <= delta_a && delta_b <= delta_c) {
    reta = (value1 + value3) >> 1;
  } else {
    reta = (value2 + value3) >> 1;
  }

  return reta;
}

int16_t XPT2046Component::read_adc_(uint8_t ctrl) {  // NOLINT
  // One transaction, as ESPHome's own driver reads: no pause between the question and the answer.
  uint8_t data[3] = {ctrl, 0, 0};
  this->transfer_array(data, sizeof(data));
  return encode_uint16(data[1], data[2]) >> 3;
}

}  // namespace esphome::xpt2046
