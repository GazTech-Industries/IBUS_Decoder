# Gaz Tech Industries iBUS

FlySky iBUS receiver decoder for ESP32 (Arduino core 3.x and later). It reads up to 18 channels as pulse widths in microseconds and counts broken frames.

It works the same way as the [Gaz Tech Industries SBUS](https://github.com/GazTech-Industries/SBUS_decoder) decoder: it finds frames by the **quiet gap** the receiver leaves between them, measured by the UART hardware, instead of searching the byte stream for the `0x20 0x40` header or timing bytes from `loop()`. On top of that, every frame has to pass the iBUS checksum. Lost bytes (for example while the ESP32 writes to flash) cost one frame and can never leave it locked onto the wrong byte. It was written for [PixelDrift](https://github.com/GazTech-Industries/PixelDrift).

The channel unpacking, including the 18-channel layout, matches [Betaflight's iBUS receiver](https://github.com/betaflight/betaflight/blob/master/src/main/rx/ibus.c) and [IBusBM](https://github.com/bmellink/IBusBM).

## Protocol

115200 baud, 8N1, not inverted (idle high). A receiver sends a 32-byte frame about every 7 ms on its iBUS servo port, with the line quiet in between (the frame takes 2.8 ms, so the gap is about 4 ms):

| Byte | Content |
|------|---------|
| 0 | Frame length, always `0x20` (32) |
| 1 | Command, `0x40` (servo channels) |
| 2-29 | 14 slots of 2 bytes, little-endian. The low 12 bits of each are CH1 to CH14 in µs |
| 30-31 | Checksum, little-endian: `0xFFFF` minus the sum of bytes 0 to 29 |

Receivers with 18 channels (AFHDS 2A, such as the FS-iA6B and FS-iA10B on newer firmware) put CH15 to CH18 in the top 4 bits of the slots, three slots per channel (slots 1-3, 4-6, 7-9 and 10-12). On a 14-channel receiver those read 0.

Channel values are about 1000 to 2000 µs at normal travel with 1500 at centre; transmitters with extended end points go further. Calibrate the ends for your own radio.

The old FS-iA6 "0x55" iBUS variant (no checksum) and the iBUS sensor (telemetry) port are not supported.

## Wiring (ESP32)

```
Receiver iBUS servo signal ── 1k ── any free GPIO (RX)
Receiver GND ────────────────────── ESP32 GND
```

Use the receiver's iBUS **servo** output, not the sensor port. ESP32 pins are 3.3 V only. Most receivers' iBUS output is 3.3 V, but check yours; if it is above 3.3 V, use a divider or level shifter.

## Installing

PlatformIO (`platformio.ini`), pinned to a release tag:

```ini
lib_deps =
    https://github.com/GazTech-Industries/IBUS_Decoder.git#v1.0.0
```

Arduino IDE: download the repository as a zip and use *Sketch > Include Library > Add .ZIP Library*.

## Usage

```cpp
#include "ibus_decoder.h"

gti::IbusRx ibus_rx(&Serial1, 16);  // UART, RX pin (TX is left unused)

void setup() {
  ibus_rx.Begin();
}

void loop() {
  if (ibus_rx.Read()) {
    gti::IbusData data = ibus_rx.data();
    // data.ch[0..17] are pulse widths in microseconds
  }
}
```

The full example is [examples/arduino/ibus_example](examples/arduino/ibus_example/ibus_example.ino).

| Call | Purpose |
|------|---------|
| `IbusRx(&SerialN, rx_pin, tx_pin = -1, inverted = false)` | Constructor. `rx_pin` -1 uses the UART's default pin. |
| `Begin()` | Starts the UART at 115200 8N1 and starts listening. It takes over the UART's `onReceive()` callback; `onReceiveError()` is still free for you, for example to count UART errors. |
| `Read()` | Returns true if a new frame came in since the last call. Frames are collected in the background, so a slow `loop()` just skips to the newest one. |
| `data()` | The latest frame: `ch[0..17]` in µs. |
| `bad_frames()` | Bursts that weren't only whole, good frames (lost or garbled bytes, a bad checksum). A burst that still held one good frame is used and also counted. A few during a flash write are normal; a count that climbs all the time points at wiring, baud rate or noise. |

### Signal loss

iBUS has no failsafe or lost-frame flag. When a FlySky receiver loses the transmitter, it does one of two things, depending on the receiver and how failsafe is set on the transmitter:

- **Stops sending frames.** Track the time since `Read()` last returned true, as the example does.
- **Sends the failsafe positions** set on the transmitter. These look like normal frames, so set failsafe on the transmitter to safe values (throttle at neutral or brake).

## How frames are found

The UART's RX timeout is set to 8 symbols (about 0.7 ms at 115200 baud). Once the line has been quiet that long, the UART's event task calls the decoder, which takes everything that arrived since the last gap. Bytes inside a frame are back to back and frames are about 4 ms apart, so normally that is exactly one frame.

The decoder then looks for the newest good frame in the burst: 32 bytes starting `0x20 0x40` with the right checksum. Usually that is the whole burst. If the event task was held up, the burst can hold a few frames and perhaps the start of the next, and the newest good one is used. If bytes were lost, the frame is dropped. Anything other than whole, good frames is counted in `bad_frames()`, and the next gap starts clean.

Searching inside a burst is safe here because of the checksum: a wrong line-up passes the header and the 16-bit checksum about once in 4 billion tries. SBUS has no checksum, which is why the SBUS decoder only takes whole bursts.

The newest frame is passed to `Read()` through a one-deep FreeRTOS queue, so `Read()` never blocks.

## Tests

The frame checks, the burst search and the channel unpacking are plain code in [src/ibus_frame.h](src/ibus_frame.h), so they can be tested on a PC:

```
cd test
g++ -std=c++11 -Wall -Wextra -I../src test_ibus_frame.cc -o test_ibus_frame
./test_ibus_frame
```

They check a real receiver frame, a round trip of 100,000 random 18-channel frames, that any one changed byte is caught, the burst cases above, and a 300,000-frame stream with lost, garbled and extra bytes and a late reader, where no wrong frame may get through and a clean frame must always be taken once the damage has passed.

GitHub Actions runs these tests and builds the example for an ESP32-S3 and an ESP32-C3 on every push.

## Licence

MIT, see [LICENSE](LICENSE).
