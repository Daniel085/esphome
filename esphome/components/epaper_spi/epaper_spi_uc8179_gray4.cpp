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

namespace {

struct MonoPlanes {
  uint8_t old_bits;
  uint8_t new_bits;
};

// Compute one byte of DTM1 (old) and DTM2 (new) for a B/W partial update from 8 pixels' 2-bit
// shown and wanted levels (1 = white, 0 = black). A pixel that is unchanged, or already shows the
// solid black/white its new level rounds to, gets identical bits in both planes so it is left
// undriven (preserving unchanged grays). Any other pixel — including light-gray -> white and
// dark-gray -> black — is driven from the opposite color to its new B/W target, and shown is
// updated to that target.
MonoPlanes mono_planes(uint8_t shown[2], const uint8_t wanted[2]) {
  MonoPlanes planes{};
  for (uint8_t half = 0; half < 2; half++) {
    for (uint8_t shift = 6;; shift -= 2) {
      const uint8_t have = (shown[half] >> shift) & 0x03;
      const uint8_t want = (wanted[half] >> shift) & 0x03;
      const bool white = want >= 2;
      const uint8_t target = white ? 3 : 0;
      if (have == want || have == target) {
        const uint8_t bit = have >> 1;
        planes.old_bits = (uint8_t) ((planes.old_bits << 1) | bit);
        planes.new_bits = (uint8_t) ((planes.new_bits << 1) | bit);
      } else {
        planes.old_bits = (uint8_t) ((planes.old_bits << 1) | !white);
        planes.new_bits = (uint8_t) ((planes.new_bits << 1) | white);
        shown[half] = (uint8_t) ((shown[half] & ~(0x03 << shift)) | (target << shift));
      }
      if (shift == 0)
        break;
    }
  }
  return planes;
}

}  // namespace

// Full updates invert both planes (0 = white on the wire, as in Waveshare's EPD_7IN5_V2_Display_4Gray):
// DTM1 carries the low bits and DTM2 the high bits. Partial updates flip data polarity via CDI=0xA9
// (1 = white on the wire), comparing each pixel's 2-bit level in sent_ against buffer_ so unchanged
// grays stay untouched while changed grays (e.g. light-gray -> white) are driven cleanly.
bool HOT EPaperUC8179Gray4::transfer_data() {
  const uint32_t start_time = millis();
  const bool partial = this->is_partial_refresh_();
  const size_t plane_length = this->buffer_length_ / 2;
  if (this->current_data_index_ == 0)
    this->set_gray4_mode_(partial);

  uint8_t bytes_to_send[MAX_TRANSFER_SIZE];
  uint8_t shown_levels[2 * MAX_TRANSFER_SIZE];
  while (this->current_data_index_ != 2 * plane_length) {
    const bool first_plane = this->current_data_index_ < plane_length;
    const size_t plane_start = first_plane ? 0 : plane_length;
    if (this->current_data_index_ == plane_start)
      this->command(first_plane ? CMD_DTM1 : CMD_DTM2);
    this->start_data_();
    while (this->current_data_index_ != plane_start + plane_length) {
      const size_t index = this->current_data_index_ - plane_start;
      const size_t length = std::min(MAX_TRANSFER_SIZE, plane_length - index);
      const size_t src_start = 2 * index;
      if (partial) {
        for (size_t i = 0; i != length; i++) {
          const size_t src = src_start + 2 * i;
          uint8_t shown[2] = {this->sent_[src], this->sent_[src + 1]};
          const uint8_t wanted[2] = {this->buffer_[src], this->buffer_[src + 1]};
          if (shown[0] == wanted[0] && shown[1] == wanted[1]) {
            bytes_to_send[i] = gray4_plane_byte(shown[0], shown[1], true);
          } else {
            const MonoPlanes planes = mono_planes(shown, wanted);
            bytes_to_send[i] = first_plane ? planes.old_bits : planes.new_bits;
          }
          if (!first_plane) {
            shown_levels[2 * i] = shown[0];
            shown_levels[2 * i + 1] = shown[1];
          }
        }
        if (!first_plane)
          this->record_sent_(src_start, shown_levels, 2 * length);
      } else {
        const bool high_bit = !first_plane;
        for (size_t i = 0; i != length; i++) {
          const size_t src = src_start + 2 * i;
          const uint8_t first = this->buffer_[src];
          const uint8_t second = this->buffer_[src + 1];
          bytes_to_send[i] = (uint8_t) ~gray4_plane_byte(first, second, high_bit);
          if (high_bit) {
            shown_levels[2 * i] = first;
            shown_levels[2 * i + 1] = second;
          }
        }
        if (high_bit)
          this->record_sent_(src_start, shown_levels, 2 * length);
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
  // A draw between the two passes can leave DTM1, DTM2 and sent_ out of step
  if (this->drawn_since_hash_)
    this->request_full_update();
  return true;
}

void EPaperUC8179Gray4::power_off() {
  // Float VCOM/border before powering off, matching Waveshare's EPD_7IN5_V2_Sleep
  this->cmd_data(CMD_CDI, {0xF7});
  EPaperUC8179::power_off();
}

}  // namespace esphome::epaper_spi
