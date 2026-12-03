/*
 * DFPlayer Mini bench test - ESP32
 *
 * Talks only to the DFPlayer, nothing else. Every 3 s it asks the player
 * for its status, alternating between two pin orders so a swapped RX/TX
 * shows up without rewiring:
 *   A: ESP32 RX=GPIO16, TX=GPIO17 (the main sketch's wiring)
 *   B: ESP32 RX=GPIO17, TX=GPIO16 (RX and TX swapped)
 * Every byte received is printed in hex, so garbage (wrong baud, bad
 * ground) is visible too, not just "nothing".
 *
 * When the player answers, the working order is printed and the sketch
 * plays /mp3/0001.mp3 at volume 25. Type in Serial Monitor (115200):
 *   1 / 2  play /mp3/0001.mp3 or /mp3/0002.mp3
 *   r      play the first file on the card, whatever its name
 *   s      stop
 *   +/-    volume up / down
 *
 * ESP32 UART check without the DFPlayer: unplug it, put one jumper wire
 * between GPIO16 and GPIO17. Each query then echoes back as "ECHO".
 */
// LEO WAS HERE ;3

constexpr uint8_t PIN_A_RX = 16;
constexpr uint8_t PIN_A_TX = 17;
constexpr uint32_t QUERY_EVERY_MS = 3000;
constexpr uint32_t LISTEN_MS      = 1000;

bool swapped = false;   // false = order A, true = order B
bool detected = false;
uint8_t volume = 25;
uint8_t lastSent[10];

void startUart() {
  Serial2.end();
  uint8_t rx = swapped ? PIN_A_TX : PIN_A_RX;
  uint8_t tx = swapped ? PIN_A_RX : PIN_A_TX;
  Serial2.begin(9600, SERIAL_8N1, rx, tx);
  Serial.printf("\n--- order %c: ESP32 RX=GPIO%u  TX=GPIO%u ---\n",
                swapped ? 'B' : 'A', rx, tx);
}

void send(uint8_t cmd, uint16_t param) {
  // 10-byte frame: 7E FF 06 cmd feedback hi lo checksum(2) EF
  uint8_t f[10] = {0x7E, 0xFF, 0x06, cmd, 0x01,
                   (uint8_t)(param >> 8), (uint8_t)param, 0, 0, 0xEF};
  uint16_t sum = 0;
  for (uint8_t i = 1; i < 7; i++) sum += f[i];
  sum = -sum;
  f[7] = sum >> 8;
  f[8] = sum;
  memcpy(lastSent, f, sizeof f);
  Serial2.write(f, sizeof f);
  Serial.printf("TX  cmd 0x%02X param %u\n", cmd, param);
}

void explain(const uint8_t *f) {
  uint8_t cmd = f[3];
  uint16_t p = (f[5] << 8) | f[6];
  switch (cmd) {
    case 0x3F: Serial.printf("    = player online, SD card %s\n",
                             (p & 0x02) ? "present" : "MISSING"); break;
    case 0x3A: Serial.println(F("    = SD card inserted")); break;
    case 0x3B: Serial.println(F("    = SD card removed")); break;
    case 0x3D: Serial.printf("    = track %u finished\n", p); break;
    case 0x41: Serial.println(F("    = command acknowledged")); break;
    case 0x42: Serial.printf("    = status: %s\n",
                             (p & 0xFF) == 1 ? "playing" : "stopped/paused"); break;
    case 0x48: Serial.printf("    = %u files on SD card\n", p); break;
    case 0x40:
      Serial.printf("    = ERROR %u: %s\n", p,
        p == 1 ? "no SD card / card not readable (FAT32, max 32 GB)" :
        p == 3 || p == 4 ? "garbled serial data" :
        p == 6 ? "file not found" :
        p == 8 ? "SD read failed" : "see DFPlayer datasheet");
      break;
    default: Serial.println(F("    = (other reply)"));
  }
}

// Print every byte that arrives for `ms`; pick out complete frames.
void listen(uint32_t ms) {
  static uint8_t f[10];
  static uint8_t n = 0;
  uint32_t until = millis() + ms;
  while ((int32_t)(millis() - until) < 0) {
    while (Serial2.available()) {
      uint8_t b = Serial2.read();
      Serial.printf("RX  %02X\n", b);
      if (n == 0 && b != 0x7E) continue;
      f[n++] = b;
      if (n < 10) continue;
      n = 0;
      if (f[9] != 0xEF) continue;
      if (memcmp(f, lastSent, 10) == 0) {
        Serial.println(F("    = ECHO of our own command (GPIO16-17 jumpered?)"));
        continue;
      }
      if (!detected) {
        detected = true;
        Serial.printf("\n*** DFPlayer DETECTED with order %c ***\n\n",
                      swapped ? 'B' : 'A');
        send(0x06, volume); listen(100);
        send(0x12, 1);      // /mp3/0001.mp3
      }
      explain(f);
    }
    handleKeys();
  }
}

void handleKeys() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '1') send(0x12, 1);
  else if (c == '2') send(0x12, 2);
  else if (c == 'r') send(0x03, 1);
  else if (c == 's') send(0x16, 0);
  else if (c == '+' && volume < 30) send(0x06, ++volume);
  else if (c == '-' && volume > 0) send(0x06, --volume);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\nDFPlayer bench test"));
  startUart();
  listen(2500);  // the player announces itself ~1-2 s after power-up
}

void loop() {
  send(0x42, 0);   // query status
  listen(LISTEN_MS);
  send(0x48, 0);   // query SD file count
  listen(LISTEN_MS);
  if (!detected) {
    Serial.println(F("no valid reply - trying the other pin order"));
    swapped = !swapped;
    startUart();
  }
  listen(QUERY_EVERY_MS - 2 * LISTEN_MS);
}
