#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

// ===== CẤU HÌNH MQ-2 & MẠNG =====
#ifndef MQ2_PIN
#define MQ2_PIN 34                  // ADC1_CH6 (chân đọc AO qua cầu chia áp 3.3V)
#endif

#ifndef MQ2_THRESHOLD_WARN
#define MQ2_THRESHOLD_WARN 650      // Ngưỡng cảnh báo sớm (mức 1, ~0.52V tại GPIO 34)
#endif

#ifndef MQ2_THRESHOLD_ALARM
#define MQ2_THRESHOLD_ALARM 800     // Ngưỡng báo cháy (mức 2, ~0.64V tại GPIO 34)
#endif

#ifndef MQ2_HYSTERESIS_WARN
#define MQ2_HYSTERESIS_WARN 50      // Nhả về L0 khi giảm còn từ 600 trở xuống
#endif

#ifndef MQ2_HYSTERESIS_ALARM
#define MQ2_HYSTERESIS_ALARM 80     // Nhả về L1 khi giảm còn từ 720 trở xuống
#endif

#ifndef MQ2_FIRE_PC_IP
#define MQ2_FIRE_PC_IP "10.42.0.1"  // IP Hotspot Ubuntu
#endif

#ifndef MQ2_FIRE_PORT
#define MQ2_FIRE_PORT 9999          // Cổng PC nhận MQ2H (tách riêng cổng 8888 của micro-ROS)
#endif

#ifndef MQ2_ACK_PORT
#define MQ2_ACK_PORT 9998           // Cổng nội bộ trên ESP32 nhận phản hồi MQ2A
#endif

#ifndef MQ2_READ_INTERVAL_MS
#define MQ2_READ_INTERVAL_MS 100    // Đọc & lọc EMA 10 Hz
#endif

#ifndef MQ2_SEND_INTERVAL_MS
#define MQ2_SEND_INTERVAL_MS 500    // Gửi UDP 2 Hz (gửi ngay khi đổi mức)
#endif

#ifndef MQ2_WARMUP_MS
#define MQ2_WARMUP_MS 20000         // 20 giây làm nóng ban đầu
#endif

#ifndef MQ2_ACK_TIMEOUT_MS
#define MQ2_ACK_TIMEOUT_MS 250      // Thời gian chờ ACK/NAK từ Ubuntu trước khi gửi lại
#endif

#ifndef MQ2_MAX_RETRIES
#define MQ2_MAX_RETRIES 3           // Số lần gửi lại tối đa cho mỗi gói
#endif

#define MQ2_MAX_PLAIN_LEN 128
#define MQ2_MAX_PKT_LEN   (10 + MQ2_MAX_PLAIN_LEN * 2)
#define MQ2_ACK_PKT_LEN   16        // "MQ2A" (4B) + 6 byte payload mã hóa Hamming(13,8) (12B)

// Mã trạng thái trong gói MQ2A và bộ giải mã Hamming
enum MQ2HammingStatus : uint8_t {
  MQ2_H_OK        = 0,              // Không lỗi
  MQ2_H_FIXED_1B  = 1,              // Đã tự sửa lỗi 1 bit
  MQ2_H_MULTI_ERR = 2,              // Lỗi từ 2 bit trở lên (không sửa được -> NAK)
  MQ2_H_BAD_FRAME = 3               // Sai header / sai độ dài khung
};

// ===== TRẠNG THÁI NỘI BỘ =====
static WiFiUDP  mq2_udp;
static bool     mq2_udp_started   = false;
static uint32_t mq2_seq           = 0;
static uint32_t mq2_start_ms      = 0;
static uint32_t mq2_last_read_ms  = 0;
static uint32_t mq2_last_send_ms  = 0;
static int      mq2_raw           = 0;
static float    mq2_ema           = 0.0f;
static uint8_t  mq2_level         = 0;   // 0: SAFE, 1: WARN, 2: ALARM
static uint8_t  mq2_prev_level    = 0;

// Trạng thái ARQ (Stop-and-Wait không chặn)
static uint8_t  mq2_last_pkt[MQ2_MAX_PKT_LEN];
static size_t   mq2_last_pkt_len    = 0;
static uint32_t mq2_pending_seq     = 0;
static uint32_t mq2_ack_deadline_ms = 0;
static uint8_t  mq2_retry_count     = 0;
static bool     mq2_awaiting_ack    = false;

// Bộ đếm thống kê kiểm tra đường truyền
static uint32_t mq2_stat_enc_fail   = 0;
static uint32_t mq2_stat_ack_ok     = 0;
static uint32_t mq2_stat_ack_fixed  = 0;
static uint32_t mq2_stat_ack_nak    = 0;
static uint32_t mq2_stat_ack_tmo    = 0;
static uint32_t mq2_stat_ack_bad    = 0;
static uint32_t mq2_stat_retries    = 0;

static int mq2_read_oversampled() {
  long sum = 0;
  for (int i = 0; i < 8; i++) {
    sum += analogRead(MQ2_PIN);
  }
  return (int)(sum / 8);
}

// Mã hóa 1 byte (8 bit) -> từ mã Hamming(13,8) parity chẵn (bit 0..12)
// pos 0: p0 (parity tổng) | pos 1,2,4,8: p1,p2,p4,p8 | pos 3,5,6,7,9,10,11,12: d0..d7
static uint16_t hamming13_8_encode_byte(uint8_t b) {
  uint16_t d0 = (b >> 0) & 1;
  uint16_t d1 = (b >> 1) & 1;
  uint16_t d2 = (b >> 2) & 1;
  uint16_t d3 = (b >> 3) & 1;
  uint16_t d4 = (b >> 4) & 1;
  uint16_t d5 = (b >> 5) & 1;
  uint16_t d6 = (b >> 6) & 1;
  uint16_t d7 = (b >> 7) & 1;

  uint16_t p1 = d0 ^ d1 ^ d3 ^ d4 ^ d6;
  uint16_t p2 = d0 ^ d2 ^ d3 ^ d5 ^ d6;
  uint16_t p4 = d1 ^ d2 ^ d3 ^ d7;
  uint16_t p8 = d4 ^ d5 ^ d6 ^ d7;

  uint16_t code = 0;
  code |= (p1 << 1);
  code |= (p2 << 2);
  code |= (d0 << 3);
  code |= (p4 << 4);
  code |= (d1 << 5);
  code |= (d2 << 6);
  code |= (d3 << 7);
  code |= (p8 << 8);
  code |= (d4 << 9);
  code |= (d5 << 10);
  code |= (d6 << 11);
  code |= (d7 << 12);

  uint16_t p0 = 0;
  for (int pos = 1; pos <= 12; pos++) {
    p0 ^= (code >> pos) & 1;
  }
  code |= p0;
  return code;
}

// Giải mã & kiểm tra từ mã Hamming(13,8) ngay trên ESP32
// Trả về MQ2_H_OK (0), MQ2_H_FIXED_1B (1), hoặc MQ2_H_MULTI_ERR (2)
static uint8_t hamming13_8_decode_byte(uint16_t cw, uint8_t *out_byte) {
  // Kiểm tra 3 bit đệm cao 13..15 phải bằng 0
  if (cw & 0xE000) {
    return MQ2_H_MULTI_ERR;
  }

  uint8_t r[13];
  for (int pos = 0; pos <= 12; pos++) {
    r[pos] = (cw >> pos) & 1;
  }

  uint8_t s1 = r[1] ^ r[3] ^ r[5] ^ r[7] ^ r[9] ^ r[11];
  uint8_t s2 = r[2] ^ r[3] ^ r[6] ^ r[7] ^ r[10] ^ r[11];
  uint8_t s4 = r[4] ^ r[5] ^ r[6] ^ r[7] ^ r[12];
  uint8_t s8 = r[8] ^ r[9] ^ r[10] ^ r[11] ^ r[12];
  uint8_t syn = s1 | (s2 << 1) | (s4 << 2) | (s8 << 3);

  uint8_t p_all = 0;
  for (int pos = 0; pos <= 12; pos++) {
    p_all ^= r[pos];
  }

  uint8_t status = MQ2_H_OK;
  if (syn == 0 && p_all == 0) {
    status = MQ2_H_OK;
  } else if (syn == 0 && p_all == 1) {
    cw ^= 1;                          // Lỗi ở bit parity tổng p0
    status = MQ2_H_FIXED_1B;
  } else if (syn >= 1 && syn <= 12 && p_all == 1) {
    cw ^= (uint16_t)(1U << syn);      // Sửa bit lỗi tại vị trí syn
    status = MQ2_H_FIXED_1B;
  } else {
    return MQ2_H_MULTI_ERR;           // Lỗi >= 2 bit (không tự sửa được)
  }

  uint8_t val = 0;
  val |= ((cw >> 3)  & 1) << 0;
  val |= ((cw >> 5)  & 1) << 1;
  val |= ((cw >> 6)  & 1) << 2;
  val |= ((cw >> 7)  & 1) << 3;
  val |= ((cw >> 9)  & 1) << 4;
  val |= ((cw >> 10) & 1) << 5;
  val |= ((cw >> 11) & 1) << 6;
  val |= ((cw >> 12) & 1) << 7;

  *out_byte = val;
  return status;
}

// Tự kiểm tra bộ mã hóa / giải mã lúc khởi động (0 bit lỗi, 1 bit lỗi, 2 bit lỗi)
static bool mq2_run_selftest() {
  const uint8_t sample = 0x41; // 'A'
  uint16_t cw = hamming13_8_encode_byte(sample);
  uint8_t out = 0;

  bool ok0 = (hamming13_8_decode_byte(cw, &out) == MQ2_H_OK) && (out == sample);
  bool ok1 = (hamming13_8_decode_byte(cw ^ (1U << 5), &out) == MQ2_H_FIXED_1B) && (out == sample);
  bool ok2 = (hamming13_8_decode_byte(cw ^ (1U << 3) ^ (1U << 11), &out) == MQ2_H_MULTI_ERR);

  bool passed = ok0 && ok1 && ok2;
  Serial.printf("[MQ2-SELFTEST] Hamming(13,8): 0-bit=%s, 1-bit=%s, 2-bit=%s -> %s\n",
                ok0 ? "PASS" : "FAIL",
                ok1 ? "PASS" : "FAIL",
                ok2 ? "PASS" : "FAIL",
                passed ? "OK" : "ERROR");
  return passed;
}

static void mq2_update_level(int avg_val) {
  if (mq2_level == 2) {
    if (avg_val <= (MQ2_THRESHOLD_ALARM - MQ2_HYSTERESIS_ALARM)) {
      mq2_level = (avg_val >= MQ2_THRESHOLD_WARN) ? 1 : 0;
    }
  } else if (mq2_level == 1) {
    if (avg_val >= MQ2_THRESHOLD_ALARM) {
      mq2_level = 2;
    } else if (avg_val <= (MQ2_THRESHOLD_WARN - MQ2_HYSTERESIS_WARN)) {
      mq2_level = 0;
    }
  } else {
    if (avg_val >= MQ2_THRESHOLD_ALARM) {
      mq2_level = 2;
    } else if (avg_val >= MQ2_THRESHOLD_WARN) {
      mq2_level = 1;
    }
  }
}

static void mq2_transmit_last_pkt() {
  if (mq2_last_pkt_len == 0 || !mq2_udp_started) return;
  if (mq2_udp.beginPacket(MQ2_FIRE_PC_IP, MQ2_FIRE_PORT)) {
    mq2_udp.write(mq2_last_pkt, mq2_last_pkt_len);
    mq2_udp.endPacket();
  }
}

static void mq2_retransmit(uint32_t now_ms, const char *reason) {
  mq2_retry_count++;
  mq2_stat_retries++;
  mq2_ack_deadline_ms = now_ms + MQ2_ACK_TIMEOUT_MS;
  Serial.printf("[MQ2-ARQ] %s -> Gui lai seq=%lu (lan %u/%u)\n",
                reason, (unsigned long)mq2_pending_seq,
                (unsigned)mq2_retry_count, (unsigned)MQ2_MAX_RETRIES);
  mq2_transmit_last_pkt();
}

static void mq2_send_hamming(uint32_t now_ms) {
  if (!mq2_udp_started) return;

  int avg_val = (int)(mq2_ema + 0.5f);
  float voltage = (avg_val * 3.3f) / 4095.0f;
  int warming_up = ((now_ms - mq2_start_ms) < MQ2_WARMUP_MS) ? 1 : 0;

  char plain[MQ2_MAX_PLAIN_LEN];
  int pt_len = snprintf(
      plain, sizeof(plain),
      "{\"raw\":%d,\"avg\":%d,\"v\":%.2f,\"lvl\":%u,\"ms\":%lu,\"wu\":%d}",
      mq2_raw, avg_val, voltage, (unsigned)mq2_level, (unsigned long)now_ms, warming_up
  );
  if (pt_len <= 0 || pt_len >= (int)sizeof(plain)) return;

  mq2_seq++;

  // Header 10 byte: "MQ2H" (4B) + seq BE (4B) + n_bytes BE (2B) + n_bytes * 2B từ mã
  mq2_last_pkt[0] = 'M';
  mq2_last_pkt[1] = 'Q';
  mq2_last_pkt[2] = '2';
  mq2_last_pkt[3] = 'H';
  mq2_last_pkt[4] = (mq2_seq >> 24) & 0xFF;
  mq2_last_pkt[5] = (mq2_seq >> 16) & 0xFF;
  mq2_last_pkt[6] = (mq2_seq >> 8)  & 0xFF;
  mq2_last_pkt[7] = mq2_seq & 0xFF;
  mq2_last_pkt[8] = (pt_len >> 8) & 0xFF;
  mq2_last_pkt[9] = pt_len & 0xFF;

  // Mã hóa + tự kiểm tra từng từ mã ngay trên ESP32 trước khi gửi
  for (int i = 0; i < pt_len; i++) {
    uint8_t orig = (uint8_t)plain[i];
    uint16_t cw = hamming13_8_encode_byte(orig);

    uint8_t check_val = 0;
    if (hamming13_8_decode_byte(cw, &check_val) != MQ2_H_OK || check_val != orig) {
      mq2_stat_enc_fail++;
      Serial.printf("[MQ2-CHECK] Loi tu kiem tra ma hoa tai byte %d (seq=%lu)\n",
                    i, (unsigned long)mq2_seq);
      return;
    }

    mq2_last_pkt[10 + i * 2]     = (cw >> 8) & 0xFF;
    mq2_last_pkt[10 + i * 2 + 1] = cw & 0xFF;
  }

  mq2_last_pkt_len    = 10 + (size_t)pt_len * 2;
  mq2_pending_seq     = mq2_seq;
  mq2_retry_count     = 0;
  mq2_awaiting_ack    = true;
  mq2_ack_deadline_ms = now_ms + MQ2_ACK_TIMEOUT_MS;

  mq2_transmit_last_pkt();
}

static void mq2_drain_udp() {
  uint8_t dump[32];
  while (mq2_udp.available() > 0) {
    mq2_udp.read(dump, sizeof(dump));
  }
}

// Nhận và giải mã kiểm tra gói phản hồi MQ2A từ Ubuntu
static void mq2_process_ack(uint32_t now_ms) {
  int pkt_size = 0;
  while ((pkt_size = mq2_udp.parsePacket()) > 0) {
    if (pkt_size != MQ2_ACK_PKT_LEN) {
      mq2_drain_udp();
      mq2_stat_ack_bad++;
      continue;
    }

    uint8_t buf[MQ2_ACK_PKT_LEN];
    int got = mq2_udp.read(buf, sizeof(buf));
    if (got != MQ2_ACK_PKT_LEN ||
        buf[0] != 'M' || buf[1] != 'Q' || buf[2] != '2' || buf[3] != 'A') {
      mq2_stat_ack_bad++;
      continue;
    }

    // Giải mã Hamming(13,8) cho 6 byte payload của gói phản hồi
    uint8_t raw[6];
    bool frame_corrupt = false;
    uint8_t ack_fixed_bytes = 0;
    for (int i = 0; i < 6; i++) {
      uint16_t cw = ((uint16_t)buf[4 + i * 2] << 8) | buf[5 + i * 2];
      uint8_t st = hamming13_8_decode_byte(cw, &raw[i]);
      if (st == MQ2_H_MULTI_ERR) {
        frame_corrupt = true;
        break;
      } else if (st == MQ2_H_FIXED_1B) {
        ack_fixed_bytes++;
      }
    }

    if (frame_corrupt) {
      mq2_stat_ack_bad++;
      Serial.println("[MQ2-ACK] Goi phan hoi MQ2A bi loi >=2 bit -> Bo qua, cho retry");
      continue;
    }

    uint32_t ack_seq = ((uint32_t)raw[0] << 24) | ((uint32_t)raw[1] << 16) |
                       ((uint32_t)raw[2] << 8)  | (uint32_t)raw[3];
    uint8_t  ack_status = raw[4];
    uint8_t  ack_nerr   = raw[5];

    if (!mq2_awaiting_ack || ack_seq != mq2_pending_seq) {
      continue; // Bỏ qua ACK trùng hoặc trễ của gói cũ
    }

    if (ack_status == MQ2_H_OK) {
      mq2_awaiting_ack = false;
      mq2_stat_ack_ok++;
      if (ack_fixed_bytes > 0) {
        Serial.printf("[MQ2-ACK] seq=%lu OK (da tu sua %u byte tren duong ve)\n",
                      (unsigned long)ack_seq, (unsigned)ack_fixed_bytes);
      }
    } else if (ack_status == MQ2_H_FIXED_1B) {
      mq2_awaiting_ack = false;
      mq2_stat_ack_fixed++;
      Serial.printf("[MQ2-ACK] seq=%lu FIXED_1BIT (%u byte duoc PC sua)\n",
                    (unsigned long)ack_seq, (unsigned)ack_nerr);
    } else if (ack_status == MQ2_H_MULTI_ERR || ack_status == MQ2_H_BAD_FRAME) {
      mq2_stat_ack_nak++;
      if (mq2_retry_count < MQ2_MAX_RETRIES) {
        mq2_retransmit(now_ms, (ack_status == MQ2_H_MULTI_ERR) ? "NAK(MULTI_ERR)" : "NAK(BAD_FRAME)");
      } else {
        mq2_awaiting_ack = false;
        Serial.printf("[MQ2-ARQ] seq=%lu het luot retry sau NAK\n", (unsigned long)ack_seq);
      }
    } else {
      mq2_stat_ack_bad++;
    }
  }
}

// ===== HÀM GIAO TIẾP VỚI GOTY1.ino (giữ nguyên tên hàm) =====
static void mq2_setup() {
  pinMode(MQ2_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(MQ2_PIN, ADC_11db);

  mq2_raw = mq2_read_oversampled();
  mq2_ema = (float)mq2_raw;
  mq2_start_ms = millis();
  mq2_last_read_ms = mq2_start_ms;
  mq2_last_send_ms = mq2_start_ms;
  mq2_level = 0;
  mq2_prev_level = 0;
  mq2_udp_started = false;
  mq2_awaiting_ack = false;

  mq2_run_selftest();
}

static void mq2_loop() {
  uint32_t now = millis();

  // 1. Luôn đọc cảm biến định kỳ 10 Hz để không bao giờ trễ lệnh khóa bánh khi báo cháy
  if (now - mq2_last_read_ms >= MQ2_READ_INTERVAL_MS) {
    mq2_last_read_ms = now;
    mq2_raw = mq2_read_oversampled();
    mq2_ema = 0.30f * (float)mq2_raw + 0.70f * mq2_ema;
    mq2_update_level((int)(mq2_ema + 0.5f));
  }

  // 2. Quản lý socket UDP cổng 9998 theo trạng thái Wi-Fi
  if (WiFi.status() != WL_CONNECTED) {
    if (mq2_udp_started) {
      mq2_udp.stop();
      mq2_udp_started = false;
    }
    mq2_awaiting_ack = false;
    return;
  }
  if (!mq2_udp_started) {
    mq2_udp_started = (mq2_udp.begin(MQ2_ACK_PORT) == 1);
    if (mq2_udp_started) {
      Serial.printf("[MQ2-UDP] Lang nghe ACK/NAK tai cong %u\n", (unsigned)MQ2_ACK_PORT);
    }
  }

  // 3. Kiểm tra gói phản hồi MQ2A và xử lý timeout gửi lại
  mq2_process_ack(now);

  if (mq2_awaiting_ack && (int32_t)(now - mq2_ack_deadline_ms) >= 0) {
    if (mq2_retry_count < MQ2_MAX_RETRIES) {
      mq2_retransmit(now, "TIMEOUT");
    } else {
      mq2_awaiting_ack = false;
      mq2_stat_ack_tmo++;
      Serial.printf("[MQ2-ARQ] seq=%lu TIMEOUT het luot retry (mat ket noi app PC?)\n",
                    (unsigned long)mq2_pending_seq);
    }
  }

  // 4. Gửi gói mới: ưu tiên ngay nếu đổi mức nguy hiểm, còn định kỳ thì đợi gói cũ xong
  bool level_changed = (mq2_level != mq2_prev_level);
  bool fast_trigger  = level_changed && (now - mq2_last_send_ms >= 150);
  bool periodic      = (!mq2_awaiting_ack) && (now - mq2_last_send_ms >= MQ2_SEND_INTERVAL_MS);

  if (fast_trigger || periodic) {
    mq2_last_send_ms = now;
    mq2_prev_level = mq2_level;
    mq2_send_hamming(now);
  }
}

static inline int      mq2_get_raw()          { return mq2_raw; }
static inline int      mq2_get_avg()          { return (int)(mq2_ema + 0.5f); }
static inline uint8_t  mq2_get_level()        { return mq2_level; }
static inline bool     mq2_is_alarm()         { return mq2_level == 2; }
static inline bool     mq2_is_warming_up()    { return (millis() - mq2_start_ms) < MQ2_WARMUP_MS; }
static inline uint32_t mq2_get_ack_ok()       { return mq2_stat_ack_ok; }
static inline uint32_t mq2_get_ack_fixed()    { return mq2_stat_ack_fixed; }
static inline uint32_t mq2_get_ack_nak()      { return mq2_stat_ack_nak; }
static inline uint32_t mq2_get_ack_timeout()  { return mq2_stat_ack_tmo; }
static inline uint32_t mq2_get_ack_bad()      { return mq2_stat_ack_bad; }
static inline uint32_t mq2_get_enc_fail()     { return mq2_stat_enc_fail; }