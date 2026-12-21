/*
* Host tests for ibus_frame.h (no ESP32 needed):
*   cd test
*   g++ -std=c++11 -Wall -Wextra -I../src test_ibus_frame.cc -o test_ibus_frame
*   ./test_ibus_frame
*/

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "ibus_frame.h"

static int failures = 0;
#define CHECK(cond) do { if (!(cond)) { \
  std::printf("FAIL line %d: %s\n", __LINE__, #cond); failures++; } } while (0)

namespace ibus = gti::ibus;
using gti::IbusData;

/* Packs 18 x 12-bit channels the way an 18-channel FlySky receiver does */
static void Encode(const uint16_t ch[18], uint8_t f[32]) {
  std::memset(f, 0, 32);
  f[0] = 0x20;
  f[1] = 0x40;
  uint16_t slot[14];
  for (int i = 0; i < 14; i++) slot[i] = uint16_t(ch[i] & 0x0FFF);
  for (int c = 0; c < 4; c++) {
    const uint16_t v = uint16_t(ch[14 + c] & 0x0FFF);
    for (int k = 0; k < 3; k++) {
      slot[c * 3 + k] = uint16_t(slot[c * 3 + k] | (((v >> (4 * k)) & 0x0F) << 12));
    }
  }
  for (int i = 0; i < 14; i++) {
    f[2 + 2 * i] = uint8_t(slot[i] & 0xFF);
    f[3 + 2 * i] = uint8_t(slot[i] >> 8);
  }
  uint16_t sum = 0;
  for (int i = 0; i < 30; i++) sum = uint16_t(sum + f[i]);
  const uint16_t chk = uint16_t(0xFFFF - sum);
  f[30] = uint8_t(chk & 0xFF);
  f[31] = uint8_t(chk >> 8);
}

static void RandomChannels(uint16_t ch[18]) {
  for (int i = 0; i < 18; i++) ch[i] = uint16_t(std::rand() & 0x0FFF);
}

static bool SameFrame(const uint8_t *a, const uint8_t *b) {
  return std::memcmp(a, b, 32) == 0;
}

static ibus::Burst::Result RunBurst(const std::vector<uint8_t> &bytes,
                                    uint8_t out[32]) {
  ibus::Burst b;
  b.Clear();
  for (size_t i = 0; i < bytes.size(); i++) b.Add(bytes[i]);
  return b.End(out);
}

int main() {
  uint8_t f[32];

  /* A real frame from a FlySky receiver (from the IBusBM notes) */
  const uint8_t real[32] = {0x20, 0x40, 0xDB, 0x05, 0xDC, 0x05, 0x54, 0x05,
                            0xDC, 0x05, 0xE8, 0x03, 0xD0, 0x07, 0xD2, 0x05,
                            0xE8, 0x03, 0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05,
                            0xDC, 0x05, 0xDC, 0x05, 0xDC, 0x05, 0xDA, 0xF3};
  CHECK(ibus::IsFrame(real));
  IbusData d;
  ibus::Decode(real, &d);
  CHECK(d.ch[0] == 1499);
  CHECK(d.ch[1] == 1500);
  CHECK(d.ch[2] == 1364);
  CHECK(d.ch[4] == 1000);
  CHECK(d.ch[5] == 2000);
  CHECK(d.ch[13] == 1500);
  for (int i = 14; i < 18; i++) CHECK(d.ch[i] == 0);

  /* Round trip on random frames, all 18 channels */
  std::srand(1234);
  for (int run = 0; run < 100000 && failures < 10; run++) {
    uint16_t ch[18];
    RandomChannels(ch);
    Encode(ch, f);
    CHECK(ibus::IsFrame(f));
    ibus::Decode(f, &d);
    for (int i = 0; i < 18; i++) CHECK(d.ch[i] == ch[i]);
  }

  /* Any one changed byte is caught (header or checksum) */
  {
    uint16_t ch[18];
    RandomChannels(ch);
    Encode(ch, f);
    for (int i = 0; i < 32; i++) {
      for (int delta = 1; delta < 256; delta++) {
        uint8_t g[32];
        std::memcpy(g, f, 32);
        g[i] = uint8_t(g[i] + delta);
        CHECK(!ibus::IsFrame(g));
      }
    }
  }

  /* Bursts */
  {
    uint8_t a[32], b[32], c[32], out[32];
    uint16_t ch[18];
    RandomChannels(ch); Encode(ch, a);
    RandomChannels(ch); Encode(ch, b);
    RandomChannels(ch); Encode(ch, c);
    std::vector<uint8_t> v;
    CHECK(RunBurst(v, out) == ibus::Burst::EMPTY);

    v.assign(a, a + 32);
    CHECK(RunBurst(v, out) == ibus::Burst::GOOD && SameFrame(out, a));

    /* three frames at once (the reader was held up): the newest */
    v.assign(a, a + 32); v.insert(v.end(), b, b + 32); v.insert(v.end(), c, c + 32);
    CHECK(RunBurst(v, out) == ibus::Burst::GOOD && SameFrame(out, c));

    /* two frames and the start of the next: the second, flagged */
    v.assign(a, a + 32); v.insert(v.end(), b, b + 32); v.insert(v.end(), c, c + 10);
    CHECK(RunBurst(v, out) == ibus::Burst::RESYNCED && SameFrame(out, b));

    /* the end of a frame, then a whole one (started listening mid-frame) */
    v.assign(a + 20, a + 32); v.insert(v.end(), b, b + 32);
    CHECK(RunBurst(v, out) == ibus::Burst::RESYNCED && SameFrame(out, b));

    /* a lost byte */
    v.assign(a, a + 32); v.erase(v.begin() + 17);
    CHECK(RunBurst(v, out) == ibus::Burst::BAD);

    /* a broken frame before a good one: used, but flagged */
    v.assign(a, a + 32); v[9] ^= 0x10; v.insert(v.end(), b, b + 32);
    CHECK(RunBurst(v, out) == ibus::Burst::RESYNCED && SameFrame(out, b));

    /* a long burst (more than the buffer keeps): still the newest */
    v.clear();
    for (int i = 0; i < 9; i++) v.insert(v.end(), a, a + 32);
    v.insert(v.end(), c, c + 32);
    CHECK(RunBurst(v, out) == ibus::Burst::GOOD && SameFrame(out, c));

    /* noise only */
    v.clear();
    for (int i = 0; i < 50; i++) v.push_back(uint8_t(std::rand()));
    CHECK(RunBurst(v, out) == ibus::Burst::BAD);
  }

  /*
  * Stream test: a receiver sends frames; on the way bytes are dropped,
  * changed or added, and the reader is sometimes held up so bursts run
  * together or are cut mid-frame. Every frame the decoder takes must be one
  * the receiver really sent, and it must pick up again straight after.
  */
  {
    int wrong = 0, taken = 0, sent = 0, recovered_late = 0;
    std::vector<uint8_t> pending;  /* bytes the reader hasn't taken yet */
    std::vector<std::vector<uint8_t> > history;
    int since_damage = 99;
    for (int frame = 0; frame < 300000; frame++) {
      uint16_t ch[18];
      RandomChannels(ch);
      Encode(ch, f);
      history.push_back(std::vector<uint8_t>(f, f + 32));
      if (history.size() > 16) history.erase(history.begin());
      sent++;
      std::vector<uint8_t> bytes(f, f + 32);
      const int r = std::rand() % 100;
      bool damaged = false;
      if (r < 3) {                       /* lose 1..20 bytes */
        const int n = 1 + std::rand() % 20;
        const int at = std::rand() % 32;
        bytes.erase(bytes.begin() + at,
                    bytes.begin() + (at + n > 32 ? 32 : at + n));
        damaged = true;
      } else if (r < 5) {                /* a garbled byte */
        bytes[std::rand() % 32] ^= uint8_t(1 + std::rand() % 255);
        damaged = true;
      } else if (r < 6) {                /* a noise byte added */
        bytes.insert(bytes.begin() + std::rand() % 33, uint8_t(std::rand()));
        damaged = true;
      }
      pending.insert(pending.end(), bytes.begin(), bytes.end());
      /* Usually the reader takes the burst at the gap. Sometimes it is
      * held up for a few frames, and sometimes it wakes mid-frame and
      * takes only part of what has arrived. */
      const int hold = std::rand() % 100;
      if (hold < 4) continue;            /* reader late: keep collecting */
      size_t take = pending.size();
      if (hold < 6 && take > 5) take -= size_t(1 + std::rand() % 5);
      std::vector<uint8_t> burst(pending.begin(), pending.begin() + long(take));
      pending.erase(pending.begin(), pending.begin() + long(take));
      uint8_t out[32];
      const ibus::Burst::Result res = RunBurst(burst, out);
      if (damaged) since_damage = 0; else since_damage++;
      if (res == ibus::Burst::GOOD || res == ibus::Burst::RESYNCED) {
        taken++;
        bool known = false;
        for (size_t h = 0; h < history.size(); h++) {
          if (SameFrame(out, history[h].data())) known = true;
        }
        if (!known) wrong++;
      } else if (since_damage >= 2 && pending.empty() && hold >= 6) {
        /* a clean burst after the damage has passed must be taken */
        recovered_late++;
      }
    }
    std::printf("stream: %d frames sent, %d taken, %d wrong, %d missed after recovery\n",
                sent, taken, wrong, recovered_late);
    CHECK(wrong == 0);
    CHECK(recovered_late == 0);
    CHECK(taken > sent * 8 / 10);
  }

  if (failures == 0) std::printf("All iBUS frame tests passed\n");
  return failures == 0 ? 0 : 1;
}
