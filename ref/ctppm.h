// ctppm.h - Protocole CamTrack -> PPM (logique pure, sans Arduino)
//
// Copie du decodage de camtrack/tracker/bluepill_ppm/include/core.h : meme paquet, meme
// conversion angle -> microsecondes. Toute modification du protocole doit etre faite des
// deux cotes (camtrack/tracker/serial_out.py).
//
// Paquet de 12 octets (little-endian) :
//   'C' 'T'  flags(bit0 = valide)  seq  int16 lacet, tangage, roulis (1/100 deg)  crc16
// crc16-CCITT (0x1021, depart 0xFFFF) sur les 10 premiers octets.
#pragma once
#include <stddef.h>
#include <stdint.h>

static const size_t CT_PACKET_SIZE = 12;

static const uint16_t PPM_CENTER_US = 1500;
static const uint16_t PPM_MIN_US = 988;
static const uint16_t PPM_MAX_US = 2012;

// Un axe de la tete -> une voie. Lacet + = droite, tangage + = haut, roulis + = penche a droite.
// full_deg = angle donnant la deviation maximale (512 us).
struct AxisConfig {
  uint8_t channel;   // 0 = voie 1 (TR1)
  float full_deg;
  bool invert;
  float offset_deg;  // angle de la tete correspondant au centre
};

inline uint16_t ctCrc16(const uint8_t* d, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c = (uint16_t)(c ^ ((uint16_t)(*d++) << 8));
    for (int i = 0; i < 8; ++i)
      c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
  }
  return c;
}

struct HeadAngles {
  bool valid;
  int16_t cdeg[3];  // lacet, tangage, roulis
};

class CtParser {
 public:
  uint32_t good = 0, bad = 0;

  // Vrai quand l'octet termine un paquet correct.
  bool push(uint8_t b, HeadAngles& out) {
    buf_[n_++] = b;
    while (n_ > 0) {
      if (buf_[0] != 'C' || (n_ > 1 && buf_[1] != 'T')) {
        drop();
        continue;
      }
      if (n_ < CT_PACKET_SIZE) return false;
      const uint16_t crc = (uint16_t)(buf_[10] | (buf_[11] << 8));
      if (crc != ctCrc16(buf_, 10)) {
        ++bad;
        drop();  // resynchronise a l'octet suivant, sans perdre un vrai paquet imbrique
        continue;
      }
      out.valid = (buf_[2] & 1) != 0;
      for (int i = 0; i < 3; ++i)
        out.cdeg[i] = (int16_t)(uint16_t)(buf_[4 + 2 * i] | (buf_[5 + 2 * i] << 8));
      n_ = 0;
      ++good;
      return true;
    }
    return false;
  }

 private:
  void drop() {
    --n_;
    for (size_t i = 0; i < n_; ++i) buf_[i] = buf_[i + 1];
  }
  uint8_t buf_[CT_PACKET_SIZE];
  size_t n_ = 0;
};

inline uint16_t axisToUs(const AxisConfig& a, int16_t cdeg) {
  float x = (cdeg / 100.0f - a.offset_deg) / a.full_deg;
  if (a.invert) x = -x;
  if (x > 1.0f) x = 1.0f;
  if (x < -1.0f) x = -1.0f;
  const float us = PPM_CENTER_US + x * 512.0f;
  if (us < PPM_MIN_US) return PPM_MIN_US;
  if (us > PPM_MAX_US) return PPM_MAX_US;
  return (uint16_t)(us + 0.5f);
}

inline void anglesToChannels(const HeadAngles& a, const AxisConfig axes[3], uint16_t* ch,
                             int nch) {
  for (int i = 0; i < nch; ++i) ch[i] = PPM_CENTER_US;
  for (int i = 0; i < 3; ++i)
    if (axes[i].channel < nch) ch[axes[i].channel] = axisToUs(axes[i], a.cdeg[i]);
}
