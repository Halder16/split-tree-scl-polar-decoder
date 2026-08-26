// ESP32 <-> Zybo Z7 UART decoder bridge
//
// Arduino IDE target: ESP32 dev board
//
// USB Serial:
//   PC monitor / commands, 115200 baud
//
// Serial2:
//   FPGA link, 115200 8N1
//
// Wiring:
//   ESP32 GPIO17 / TX2 -> Zybo JE2 / W16 / fpga_rx
//   ESP32 GPIO16 / RX2 <- Zybo JE1 / V12 / fpga_tx
//   ESP32 GND         -> Zybo GND
//
// FPGA protocol:
//   ESP32 sends:  AA, 32 signed int8 LLR bytes, 55
//   FPGA replies: BB, u_hat[7:0], u_hat[15:8], 55

#include <Arduino.h>

static const int FPGA_RX_PIN = 16;
static const int FPGA_TX_PIN = 17;
static const uint32_t PC_BAUD = 115200;
static const uint32_t FPGA_BAUD = 115200;

static const uint8_t SOF = 0xAA;
static const uint8_t RESP_SOF = 0xBB;
static const uint8_t EOF_BYTE = 0x55;

static uint32_t frames_sent = 0;
static uint32_t frames_ok = 0;
static uint32_t frames_timeout = 0;
static uint32_t frames_bad = 0;
static bool continuous = false;

enum RespStatus {
  RESP_OK,
  RESP_TIMEOUT,
  RESP_BAD
};

static void print_help() {
  Serial.println();
  Serial.println("ESP32 Zybo UART decoder bridge");
  Serial.println("Commands:");
  Serial.println("  b       read and print any raw FPGA bytes for 1 second");
  Serial.println("  z       send one all-zero/noiseless frame");
  Serial.println("  a       send one alternating-sign debug frame");
  Serial.println("  r       run all-zero/noiseless frames continuously");
  Serial.println("  s       stop continuous run");
  Serial.println("  p       print counters");
  Serial.println();
}

static void print_counters() {
  Serial.printf("STATS sent=%lu ok=%lu timeout=%lu bad=%lu\n",
                (unsigned long)frames_sent,
                (unsigned long)frames_ok,
                (unsigned long)frames_timeout,
                (unsigned long)frames_bad);
}

static void flush_fpga_rx() {
  while (Serial2.available() > 0) {
    (void)Serial2.read();
  }
}

static void make_zero_llrs(int8_t llrs[32]) {
  // Positive LLR means received bit is confidently 0.
  // This should decode to u_hat=0x0000 in the current hard-output demo mode.
  for (int i = 0; i < 32; i++) {
    llrs[i] = 64;
  }
}

static void make_alternating_llrs(int8_t llrs[32]) {
  // Debug-only pattern. This is not a valid encoded frame, but it proves payload
  // bytes are reaching the FPGA and producing a deterministic response.
  for (int i = 0; i < 32; i++) {
    llrs[i] = (i & 1) ? -64 : 64;
  }
}

static void send_llr_packet(const int8_t llrs[32]) {
  uint8_t pkt[34];

  pkt[0] = SOF;
  for (int i = 0; i < 32; i++) {
    pkt[1 + i] = (uint8_t)llrs[i];
  }
  pkt[33] = EOF_BYTE;

  Serial2.write(pkt, sizeof(pkt));
  Serial2.flush();
}

static RespStatus read_fpga_response(uint16_t &u_hat, uint8_t raw[4],
                                     uint32_t timeout_ms = 5000) {
  uint32_t start_ms = millis();
  int got = 0;
  bool saw_start = false;

  raw[0] = raw[1] = raw[2] = raw[3] = 0;

  while (got < 4 && (millis() - start_ms) < timeout_ms) {
    if (Serial2.available() > 0) {
      uint8_t b = (uint8_t)Serial2.read();

      if (!saw_start) {
        if (b == RESP_SOF) {
          saw_start = true;
          raw[0] = b;
          got = 1;
        }
      } else {
        raw[got++] = b;
      }
    }
  }

  if (got != 4) {
    return RESP_TIMEOUT;
  }

  if (raw[0] != RESP_SOF || raw[3] != EOF_BYTE) {
    return RESP_BAD;
  }

  u_hat = (uint16_t)raw[1] | ((uint16_t)raw[2] << 8);
  return RESP_OK;
}

static void run_one_frame(bool alternating) {
  int8_t llrs[32];
  uint8_t raw[4];
  uint16_t u_hat = 0;

  if (alternating) {
    make_alternating_llrs(llrs);
  } else {
    make_zero_llrs(llrs);
  }

  flush_fpga_rx();
  frames_sent++;

  send_llr_packet(llrs);
  RespStatus status = read_fpga_response(u_hat, raw);

  if (status == RESP_OK) {
    frames_ok++;
    Serial.printf("OK sent=%lu mode=%s u_hat=0x%04X raw=%02X %02X %02X %02X\n",
                  (unsigned long)frames_sent,
                  alternating ? "alt" : "zero",
                  u_hat,
                  raw[0], raw[1], raw[2], raw[3]);
  } else if (status == RESP_TIMEOUT) {
    frames_timeout++;
    Serial.printf("TIMEOUT sent=%lu\n", (unsigned long)frames_sent);
  } else {
    frames_bad++;
    Serial.printf("BAD sent=%lu raw=%02X %02X %02X %02X\n",
                  (unsigned long)frames_sent,
                  raw[0], raw[1], raw[2], raw[3]);
  }
}

static void read_raw_bytes(uint32_t duration_ms = 1000) {
  uint32_t start_ms = millis();
  int count = 0;

  Serial.print("RAW");
  while ((millis() - start_ms) < duration_ms) {
    if (Serial2.available() > 0) {
      uint8_t b = (uint8_t)Serial2.read();
      Serial.printf(" %02X", b);
      count++;
    }
  }
  Serial.printf(" count=%d\n", count);
}

void setup() {
  Serial.begin(PC_BAUD);
  delay(500);

  Serial2.begin(FPGA_BAUD, SERIAL_8N1, FPGA_RX_PIN, FPGA_TX_PIN);
  Serial2.setTimeout(5000);
  delay(100);

  print_help();
}

void loop() {
  static uint32_t last_run_ms = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == 'z') {
      run_one_frame(false);
    } else if (c == 'a') {
      run_one_frame(true);
    } else if (c == 'b') {
      read_raw_bytes();
    } else if (c == 'r') {
      continuous = true;
      Serial.println("RUN");
    } else if (c == 's') {
      continuous = false;
      Serial.println("STOP");
    } else if (c == 'p') {
      print_counters();
    } else if (c == 'h' || c == '?') {
      print_help();
    }
  }

  if (continuous && (millis() - last_run_ms) >= 250) {
    last_run_ms = millis();
    run_one_frame(false);
  }
}
