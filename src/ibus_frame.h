/*
* Gaz Tech Industries
* iBUS frame helpers
*
* Plain functions for checking and unpacking one 32-byte FlySky iBUS servo
* frame. They don't touch the UART, so they also build on a PC (see test/).
*
* Frame (115200 baud 8N1, idle high, not inverted), about every 7 ms:
*   [0]       0x20, the frame length (32)
*   [1]       0x40, the servo command
*   [2..29]   14 slots of 2 bytes, little-endian. The low 12 bits of slot N
*             are channel N+1 in microseconds (1000..2000 at normal travel,
*             about 1500 at centre). Receivers with 18 channels (AFHDS 2A,
*             e.g. FS-iA6B, FS-iA10B on newer firmware) put CH15..CH18 in
*             the top 4 bits of the slots, 3 slots per channel.
*   [30..31]  checksum, little-endian: 0xFFFF minus the sum of bytes 0..29
*/

#ifndef GAZ_TECH_INDUSTRIES_IBUS_SRC_IBUS_FRAME_H_
#define GAZ_TECH_INDUSTRIES_IBUS_SRC_IBUS_FRAME_H_

#include <stddef.h>
#include <stdint.h>

namespace gti {

struct IbusData {
  static constexpr int8_t NUM_CH = 18;
  /* Pulse width in microseconds, e.g. 1500 = centre. CH15..CH18 read 0
  * on receivers that only send 14 channels (their top bits are zero). */
  uint16_t ch[NUM_CH];
};

namespace ibus {

constexpr uint8_t FRAME_LEN = 32;
constexpr uint8_t LENGTH_BYTE = 0x20;
constexpr uint8_t COMMAND_SERVO = 0x40;
constexpr uint8_t NUM_SLOTS = 14;

/* The checksum a frame should carry: 0xFFFF minus the sum of bytes 0..29 */
inline uint16_t Checksum(const uint8_t *f) {
  uint16_t sum = 0xFFFF;
  for (uint8_t i = 0; i < FRAME_LEN - 2; i++) sum = uint16_t(sum - f[i]);
  return sum;
}

/* A whole servo frame with the right first two bytes and checksum? */
inline bool IsFrame(const uint8_t *f) {
  return f[0] == LENGTH_BYTE && f[1] == COMMAND_SERVO &&
         Checksum(f) == uint16_t(f[30] | (uint16_t(f[31]) << 8));
}

/* Unpacks a frame that passed IsFrame() */
inline void Decode(const uint8_t *f, IbusData *out) {
  const uint8_t *slot = f + 2;
  for (uint8_t i = 0; i < NUM_SLOTS; i++) {
    out->ch[i] = uint16_t(slot[2 * i] | ((slot[2 * i + 1] & 0x0F) << 8));
  }
  /* CH15..CH18: the top nibbles of 3 slots each, least significant first
  * (slots 1-3, 4-6, 7-9, 10-12; the same unpacking as Betaflight's
  * 18-channel iBUS). Slots 13 and 14 keep their top bits unused. */
  for (uint8_t i = NUM_SLOTS; i < IbusData::NUM_CH; i++) {
    const uint8_t *s = slot + (i - NUM_SLOTS) * 6 + 1;  // high byte of slot
    out->ch[i] = uint16_t((s[0] >> 4) | (s[2] & 0xF0) | ((s[4] & 0xF0) << 4));
  }
}

/*
* Collects one burst: every byte that came in between two quiet gaps on the
* line. Normally that's exactly one frame. If the reader was held up it can
* be a few frames, perhaps with the start of the next one, and if bytes were
* lost it can be a broken frame. End() finds the newest whole frame in it.
*
* Only the newest BUF_LEN bytes are kept, so a long burst can't overflow.
*/
class Burst {
 public:
  enum Result : uint8_t {
    EMPTY,     /* no bytes */
    GOOD,      /* whole frames only; the newest is in the output */
    RESYNCED,  /* a good frame, but the burst also held broken bytes */
    BAD        /* no good frame in it */
  };
  static constexpr size_t BUF_LEN = FRAME_LEN * 4;

  void Clear() {n_ = 0;}
  void Add(const uint8_t b) {
    ring_[n_ % BUF_LEN] = b;
    n_++;
  }
  /* Copies the newest good frame into out (FRAME_LEN bytes) */
  Result End(uint8_t *out) const {
    if (n_ == 0) return EMPTY;
    const size_t kept = n_ < BUF_LEN ? n_ : BUF_LEN;
    /* oldest kept byte first */
    uint8_t lin[BUF_LEN];
    for (size_t i = 0; i < kept; i++) lin[i] = ring_[(n_ - kept + i) % BUF_LEN];
    /* Search from the end: the newest frame ends where the burst does,
    * unless the next frame had already started arriving. The header and
    * 16-bit checksum make a false match at a wrong offset about 1 in 4
    * billion, so a sliding search is safe here, unlike in SBUS. */
    for (size_t start = kept; start-- > 0;) {
      if (start + FRAME_LEN > kept) continue;
      if (!IsFrame(lin + start)) continue;
      for (uint8_t i = 0; i < FRAME_LEN; i++) out[i] = lin[start + i];
      /* Clean: the burst is whole frames back to back, all of them good */
      bool clean = start + FRAME_LEN == kept && n_ % FRAME_LEN == 0;
      for (size_t f = 0; clean && f < start; f += FRAME_LEN) {
        clean = IsFrame(lin + f);
      }
      return clean ? GOOD : RESYNCED;
    }
    return BAD;
  }

 private:
  uint8_t ring_[BUF_LEN];
  size_t n_ = 0;
};

}  // namespace ibus
}  // namespace gti

#endif  // GAZ_TECH_INDUSTRIES_IBUS_SRC_IBUS_FRAME_H_
