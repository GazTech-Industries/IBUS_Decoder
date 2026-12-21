/*
* Gaz Tech Industries
* FlySky iBUS receiver decoder for ESP32
*
* Frame sync
* ----------
* An iBUS receiver sends a 32-byte frame about every 7 ms with the line
* quiet in between. The usual way to find frames is to wait for a 0x20 0x40
* header in the byte stream, or to time the gap between bytes from loop().
* A slow loop() can't see the gap, and a decoder that searches the stream
* can lock onto a 0x20 0x40 inside a frame after a few bytes are lost (for
* example while the ESP32 writes to flash, which stalls the UART driver).
* The checksum stops a wrong line-up from being used, but such a decoder can
* still throw away frame after frame until it finds its way back.
*
* This decoder uses the quiet gap, measured by the UART hardware: its RX
* timeout fires once the line has been idle for GAP_SYMBOLS_ byte times, and
* the UART's event task calls OnBurst(), which takes everything that arrived
* since the last gap. Normally that's one frame. If the task was held up it
* may be a few, and the newest good one is used. A frame only counts if its
* first two bytes are 0x20 0x40 and its checksum is right; anything else is
* counted in bad_frames() and dropped. The next gap starts clean, so a lost
* byte costs one frame and can never shift the alignment.
*/

#include "ibus_decoder.h"  // NOLINT

namespace gti {

void IbusRx::Begin() {
  if (latest_ == nullptr) {
    latest_ = xQueueCreate(1, sizeof(IbusData));
  }
  xQueueReset(latest_);
  uart_->begin(BAUD_, SERIAL_8N1, rxpin_, txpin_, inverted_);
  uart_->setRxTimeout(GAP_SYMBOLS_);
  /* Only when the line goes quiet, not every time the FIFO fills */
  uart_->onReceive([this]() { OnBurst(); }, true);
}

/* On the UART's event task, after each quiet gap */
void IbusRx::OnBurst() {
  burst_.Clear();
  while (uart_->available() > 0) {
    const int c = uart_->read();
    if (c < 0) break;
    burst_.Add(uint8_t(c));
  }
  uint8_t frame[ibus::FRAME_LEN];
  const ibus::Burst::Result r = burst_.End(frame);
  if (r == ibus::Burst::EMPTY) return;
  if (r != ibus::Burst::GOOD) bad_frames_ = bad_frames_ + 1;
  if (r == ibus::Burst::BAD) return;
  IbusData f;
  ibus::Decode(frame, &f);
  xQueueOverwrite(latest_, &f);
}

bool IbusRx::Read() {
  if (latest_ == nullptr) return false;
  return xQueueReceive(latest_, &data_, 0) == pdTRUE;
}

}  // namespace gti
