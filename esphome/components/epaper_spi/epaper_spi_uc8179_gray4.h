#pragma once

#include "epaper_spi_gray4.h"
#include "epaper_spi_uc8179.h"

namespace esphome::epaper_spi {

/**
 * Four-level grayscale for UC8179 panels (Waveshare 7.5" V2), following Waveshare's EPD_7in5_V2
 * 4-gray sample.
 *
 * The framebuffer packs 2 bits per pixel (4 per byte, most significant pixel first). A full update
 * selects the panel's OTP four-level waveform after power-on (booster soft start 0x06, 0xE0 = 0x02,
 * 0xE5 = 0x5F) and sends each level's low bit to DTM1 (0x10) and high bit to DTM2 (0x13), inverted
 * so white is 0 on the wire.
 *
 * With partial updates enabled (full_update_every > 1), a partial update uses the panel's OTP
 * black-and-white partial waveform (0x50 = 0xA9/0x07, 0xE5 = 0x6E, partial window). sent_ tracks
 * the 2-bit level each pixel currently shows on the panel: genuinely unchanged pixels (grays
 * included) get matching bits in DTM1 and DTM2 and are left undriven, while changed pixels —
 * including light-gray erased to white or dark-gray drawn to black — are actively driven to solid
 * black or white and recorded in sent_. Because the panel state is kept host-side, the panel is
 * deep slept after every update.
 */
class EPaperUC8179Gray4 : public EPaperGray4<EPaperUC8179> {
 public:
  using EPaperGray4::EPaperGray4;

 protected:
  static constexpr uint8_t CMD_BOOSTER_SOFT_START = 0x06;

  bool needs_previous_frame() const override { return true; }
  size_t sent_frame_length() const override { return this->buffer_length_; }
  bool reset() override;
  void set_gray4_mode_(bool partial);
  bool transfer_data() override;
  void power_off() override;
  // Every update writes both planes, so nothing in controller RAM needs to survive
  void deep_sleep() override { this->send_deep_sleep_(); }
};

}  // namespace esphome::epaper_spi
