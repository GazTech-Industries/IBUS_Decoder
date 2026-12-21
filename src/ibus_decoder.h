/*
* Gaz Tech Industries
* FlySky iBUS receiver decoder for ESP32
*
* Finds frames by the quiet gap the receiver leaves between them, and only
* takes a frame whose header and checksum are right. See ibus_decoder.cpp
* and the README.
*/

#ifndef GAZ_TECH_INDUSTRIES_IBUS_SRC_IBUS_DECODER_H_
#define GAZ_TECH_INDUSTRIES_IBUS_SRC_IBUS_DECODER_H_

#if !defined(ESP32)
#error "Gaz Tech Industries iBUS needs an ESP32 (it uses the ESP32 UART's RX timeout)"
#endif

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "ibus_frame.h"

namespace gti {

class IbusRx {
 public:
  /* rxpin -1 uses the UART's default RX pin. iBUS is idle high (not
  * inverted); pass inverted = true only for a line that goes through an
  * inverter. No TX pin is claimed unless one is given. */
  explicit IbusRx(HardwareSerial *bus, const int8_t rxpin = -1,
                  const int8_t txpin = -1, const bool inverted = false)
      : uart_(bus), rxpin_(rxpin), txpin_(txpin), inverted_(inverted) {}
  /* Starts the UART at 115200 8N1 and starts listening. It takes over the
  * UART's onReceive() callback. onReceiveError() is left free for you. */
  void Begin();
  /* Returns true if a new frame came in since the last call. Call it from
  * loop(); frames are collected in the background, so a slow loop() only
  * skips to the newest frame. */
  bool Read();
  /* The frame Read() last returned true for */
  inline IbusData data() const {return data_;}
  /* Bursts of bytes that weren't only whole, good frames (lost or garbled
  * bytes, a bad checksum). A burst that still held one good frame is used
  * and also counted here. A few during a flash write are normal; a count
  * that climbs all the time points at wiring, baud rate or noise. */
  inline uint32_t bad_frames() const {return bad_frames_;}

 private:
  /* Line quiet for this many symbols (bytes) ends a burst: about 0.7 ms at
  * 115200 baud. Bytes within a frame are back to back, and frames are
  * about 7 ms apart (a 32-byte frame takes 2.8 ms, so the gap is ~4 ms). */
  static constexpr uint8_t GAP_SYMBOLS_ = 8;
  static constexpr uint32_t BAUD_ = 115200;

  HardwareSerial *uart_;
  int8_t rxpin_, txpin_;
  bool inverted_;
  /* Holds the newest frame (overwritten), from the event task to Read() */
  QueueHandle_t latest_ = nullptr;
  ibus::Burst burst_;
  volatile uint32_t bad_frames_ = 0;
  IbusData data_ = {};

  void OnBurst();
};

}  // namespace gti

#endif  // GAZ_TECH_INDUSTRIES_IBUS_SRC_IBUS_DECODER_H_
