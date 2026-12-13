#include "epaper_spi_uc8179_gray4.h"

#include <algorithm>

#include "esphome/core/hal.h"

namespace esphome::epaper_spi {

bool EPaperUC8179Gray4::reset() {
  if (!EPaperUC8179::reset())
    return false;
  this->init_previous_frame_();
  // Waveshare EPD_Reset waits 20 ms after releasing reset before sending commands
  this->next_delay_ = 20;
  return true;
}

// Sent after power-on, like Waveshare's EPD_7IN5_V2_Init_4Gray and EPaperUC8179's refresh mode,
// since the booster soft-start and forced-temperature waveform registers follow power-on.
void EPaperUC8179Gray4::set_gray4_mode_(bool partial) {
  if (partial) {
    // Panel's OTP black-and-white partial waveform with flipped data polarity (1 = white)
    this->cmd_data(CMD_CDI, {0xA9, 0x07});
    this->cmd_data(CMD_CCSET, {0x02});
    this->cmd_data(CMD_TSSET, {0x6E});
    this->set_partial_window(0, this->width_ - 1, 0, this->height_ - 1);
    return;
  }
  // Four-level OTP waveform, matching Waveshare's EPD_7IN5_V2_Init_4Gray
  this->cmd_data(CMD_BOOSTER_SOFT_START, {0x27, 0x27, 0x18, 0x17});
  this->cmd_data(CMD_CCSET, {0x02});
  this->cmd_data(CMD_TSSET, {0x5F});
}

// Full updates invert both planes (0 = white on the wire, as in Waveshare's EPD_7IN5_V2_Display_4Gray):
// DTM1 carries the low bits and DTM2 the high bits. Partial updates flip data polarity via CDI=0xA9
// (1 = white on the wire), sending the previous high bits to DTM1 and new high bits to DTM2 unmodified.
// sent_ keeps the non-inverted high bits (1 = light) of each frame sent.
bool HOT EPaperUC8179Gray4::transfer_data() {
  const uint32_t start_time = millis();
  const bool partial = this->is_partial_refresh_();
  const size_t plane_length = this->sent_frame_length();
  if (this->current_data_index_ == 0)
    this->set_gray4_mode_(partial);

  uint8_t bytes_to_send[MAX_TRANSFER_SIZE];
  while (this->current_data_index_ != 2 * plane_length) {
    const bool first_plane = this->current_data_index_ < plane_length;
    const size_t plane_start = first_plane ? 0 : plane_length;
    if (this->current_data_index_ == plane_start)
      this->command(first_plane ? CMD_DTM1 : CMD_DTM2);
    this->start_data_();
    while (this->current_data_index_ != plane_start + plane_length) {
      const size_t index = this->current_data_index_ - plane_start;
      const size_t length = std::min(MAX_TRANSFER_SIZE, plane_length - index);
      if (first_plane && partial) {
        for (size_t i = 0; i != length; i++)
          bytes_to_send[i] = this->sent_[index + i];
      } else {
        const bool high_bit = !first_plane;
        for (size_t i = 0; i != length; i++) {
          const size_t src = 2 * (index + i);
          bytes_to_send[i] = gray4_plane_byte(this->buffer_[src], this->buffer_[src + 1], high_bit);
        }
        if (high_bit)
          this->record_sent_(index, bytes_to_send, length);
        if (!partial) {
          for (size_t i = 0; i != length; i++)
            bytes_to_send[i] = (uint8_t) ~bytes_to_send[i];
        }
      }
      this->write_array(bytes_to_send, length);
      this->current_data_index_ += length;
      if (this->current_data_index_ != 2 * plane_length && millis() - start_time > MAX_TRANSFER_TIME) {
        // Let the main loop run and come back next loop
        this->disable();
        return false;
      }
    }
    this->disable();
  }
  this->current_data_index_ = 0;
  return true;
}

void EPaperUC8179Gray4::power_off() {
  // Float VCOM/border before powering off, matching Waveshare's EPD_7IN5_V2_Sleep
  this->cmd_data(CMD_CDI, {0xF7});
  EPaperUC8179::power_off();
}

}  // namespace esphome::epaper_spi
