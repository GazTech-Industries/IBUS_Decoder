/*
* Gaz Tech Industries
* FlySky iBUS receiver decoder - example
*
* Wiring (ESP32):
*   Receiver iBUS servo port signal -> 1k resistor -> IBUS_RX_PIN
*   Receiver ground                 -> ESP32 GND
* Use the receiver's iBUS servo output, not its sensor port. ESP32 pins are
* 3.3 V only. Most receivers' iBUS output is 3.3 V, but check yours; if it
* is above 3.3 V, use a divider or level shifter.
*/

#include "ibus_decoder.h"

/* Any free GPIO works; the ESP32 can route a UART's RX to most pins */
constexpr int8_t IBUS_RX_PIN = 16;
gti::IbusRx ibus_rx(&Serial1, IBUS_RX_PIN);
gti::IbusData data;
uint32_t last_frame_ms = 0;
uint32_t last_print_ms = 0;

void setup() {
  /* Serial to display data */
  Serial.begin(115200);
  ibus_rx.Begin();
}

void loop() {
  if (ibus_rx.Read()) {
    data = ibus_rx.data();
    last_frame_ms = millis();
  }
  /* Printing every frame would block the loop; 10 Hz is plenty to watch */
  if (millis() - last_print_ms >= 100) {
    last_print_ms = millis();
    /* iBUS has no failsafe flag: a receiver that has lost the transmitter
    * either stops sending or sends the failsafe positions set on the
    * transmitter */
    if (millis() - last_frame_ms > 100) {
      Serial.printf("No iBUS signal (bad frames: %u)\n", ibus_rx.bad_frames());
      return;
    }
    for (int8_t i = 0; i < 10; i++) {
      Serial.print(data.ch[i]);
      Serial.print("\t");
    }
    Serial.print("bad frames: ");
    Serial.println(ibus_rx.bad_frames());
  }
}
