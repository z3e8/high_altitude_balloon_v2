#include <SPI.h>
#include <stdarg.h>
#include <stdio.h>

/*
 * DIO0 should reach the IRQ pin for hardware interrupt receivers. This sketch
 * polls RegIrqFlags directly, so it can still diagnose packets if DIO0 wiring
 * is wrong, but the printed DIO0 state is useful hardware evidence.
 * - Adafruit Feather M0 **with RFM9x on the same PCB** ("Feather M0 RFM95"): CS 8, RST 4, IRQ 3
 * - Feather M0 + **Radio FeatherWing** (stacked): CS 10, RST 11, IRQ 6 per Adafruit wing silkscreen
 */
// set to 1 if using the stacked radio featherwing board instead of the built-in radio
#ifndef FEATHER_LORA_USE_RADIO_FEATHERWING
#define FEATHER_LORA_USE_RADIO_FEATHERWING 0
#endif

// pin assignments differ between the two board layouts
#if FEATHER_LORA_USE_RADIO_FEATHERWING
#define RFM95_CS 10
#define RFM95_RST 11
#define RFM95_INT 6
#else
#define RFM95_CS 8
#define RFM95_RST 4
#define RFM95_INT 3
#endif

// radio frequency and a build label for easy identification in the serial log
#define RF95_FREQ 915.0
#define FEATHER_RECEIVER_BUILD "direct-sx1276-debug-2026-05-03"

/*
 * Debug stages let you bisect the failure without changing any other code.
 * 0 = blink + Serial only, no radio init
 * 1 = init radio, do not poll it
 * 2 = poll IRQ/RSSI registers only, never clear IRQ
 * 3 = clear IRQ flags, never read FIFO
 * 4 = read FIFO and count packets, do not print payload text
 * 5 = full receiver, print sanitized payload text
 */
// increase this number to enable more of the radio pipeline; 5 = fully working
#ifndef FEATHER_DEBUG_STAGE
#define FEATHER_DEBUG_STAGE 5
#endif

// ai assisted 
// sx1276 register addresses (from the datasheet)
#define SX1276_REG_FIFO 0x00
#define SX1276_REG_OP_MODE 0x01
#define SX1276_REG_FRF_MSB 0x06
#define SX1276_REG_FRF_MID 0x07
#define SX1276_REG_FRF_LSB 0x08
#define SX1276_REG_PA_CONFIG 0x09
#define SX1276_REG_LNA 0x0C
#define SX1276_REG_FIFO_ADDR_PTR 0x0D
#define SX1276_REG_FIFO_TX_BASE_ADDR 0x0E
#define SX1276_REG_FIFO_RX_BASE_ADDR 0x0F
#define SX1276_REG_FIFO_RX_CURRENT_ADDR 0x10
#define SX1276_REG_IRQ_FLAGS 0x12
#define SX1276_REG_RX_NB_BYTES 0x13
#define SX1276_REG_PKT_RSSI_VALUE 0x1A
#define SX1276_REG_RSSI_VALUE 0x1B
#define SX1276_REG_MODEM_CONFIG1 0x1D
#define SX1276_REG_MODEM_CONFIG2 0x1E
#define SX1276_REG_PREAMBLE_MSB 0x20
#define SX1276_REG_PREAMBLE_LSB 0x21
#define SX1276_REG_MODEM_CONFIG3 0x26
#define SX1276_REG_DETECT_OPTIMIZE 0x31
#define SX1276_REG_INVERT_IQ 0x33
#define SX1276_REG_DETECTION_THRESHOLD 0x37
#define SX1276_REG_SYNC_WORD 0x39
#define SX1276_REG_DIO_MAPPING1 0x40
#define SX1276_REG_VERSION 0x42

// radio operating mode constants
#define SX1276_LONG_RANGE_MODE 0x80       // enables lora mode
#define SX1276_MODE_SLEEP 0x00
#define SX1276_MODE_STDBY 0x01
#define SX1276_MODE_RX_CONTINUOUS 0x05    // keep listening for packets

// irq flag bits that signal receive events
#define SX1276_IRQ_RX_TIMEOUT 0x80
#define SX1276_IRQ_RX_DONE 0x40
#define SX1276_IRQ_PAYLOAD_CRC_ERROR 0x20

/* Print a line when no payload has arrived for this long (sketch + listener still alive). */
static const unsigned long kIdleStatusIntervalMs = 5000UL;  // how often to print the idle status heartbeat
static const unsigned long kRegPollIntervalMs = 2UL;        // how often to check the radio for new packets (ms)
/*
 * SAMD21 USB CDC quirks we are coding around:
 *   - Native USB CDC IN endpoint is 64 bytes; availableForWrite() therefore
 *     never reports more than ~63, so any "do I have room for the WHOLE line?"
 *     check above 63 is permanently false and silently drops every print.
 *   - Serial.write() blocks once the bank fills if the host stops draining
 *     (Arduino IDE Serial Monitor on macOS occasionally does this on window
 *     blur / scrollback redraw). We must never call it without an escape hatch.
 *
 * serialWriteSafe() writes in <=64-byte chunks, waiting briefly between
 * chunks for the host to drain. If the host never drains within the timeout
 * we drop the tail rather than wedge loop(). Heartbeat keeps ticking either
 * way, so the LED is still a true liveness indicator.
 */
static const size_t kSerialPrintfBuf = 256;  // max characters in one formatted serial print

// global counters and state tracked across loop() calls
static unsigned long g_last_rx_or_status_ms;  // timestamp of the last packet or status print
static uint32_t g_irq_seen = 0;               // total irq events detected
static uint32_t g_rx_good = 0;                // packets received successfully
static uint32_t g_rx_bad = 0;                 // packets with crc errors
static uint32_t g_rx_len_bad = 0;             // packets with invalid length
static uint32_t g_rx_cleared = 0;             // times irq flags were cleared
static uint8_t g_last_irq_flags = 0;          // most recent irq register value
static uint8_t g_last_packet_len = 0;         // length of the last received packet
static uint8_t g_last_checkpoint = 0;         // last code checkpoint reached (for debugging hangs)
static bool g_radio_ready = false;            // true if the radio initialized successfully

// write raw bytes to serial, skipping bytes if the usb buffer is full
static void serialWriteSafe(const uint8_t *data, size_t len) {
  if (!(bool)Serial) {
    return;
  }

  for (size_t i = 0; i < len; i++) {
    /*
     * Do not wait for USB CDC here. If interrupts or the host CDC endpoint are
     * unhappy, waiting for millis()/availableForWrite() can turn a print into a
     * dead stop. Dropping bytes is better than stopping the receiver heartbeat.
     */
    if (Serial.availableForWrite() <= 0) {
      return;
    }
    Serial.write(data[i]);
  }
}

// printf-style serial print that won't block or crash if usb isn't ready
static void serialPrintfSafe(const char *fmt, ...) {
  char buf[kSerialPrintfBuf];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) {
    return;
  }
  if ((size_t)n > sizeof(buf)) {
    n = (int)sizeof(buf);
  }
  serialWriteSafe((const uint8_t *)buf, (size_t)n);
}

// read one byte from a sx1276 register over spi
static uint8_t loraRead(uint8_t reg) {
  g_last_checkpoint = 20;
  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(RFM95_CS, LOW);
  SPI.transfer(reg & 0x7F);   // msb=0 means read
  uint8_t value = SPI.transfer(0x00);
  digitalWrite(RFM95_CS, HIGH);
  SPI.endTransaction();
  g_last_checkpoint = 21;
  return value;
}

// write one byte to a sx1276 register over spi
static void loraWrite(uint8_t reg, uint8_t value) {
  g_last_checkpoint = 30;
  SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
  digitalWrite(RFM95_CS, LOW);
  SPI.transfer(reg | 0x80);   // msb=1 means write
  SPI.transfer(value);
  digitalWrite(RFM95_CS, HIGH);
  SPI.endTransaction();
  g_last_checkpoint = 31;
}

// put the radio into continuous receive mode
static void loraSetRx(void) {
  loraWrite(SX1276_REG_OP_MODE, SX1276_LONG_RANGE_MODE | SX1276_MODE_RX_CONTINUOUS);
}

// hardware reset the radio by toggling the reset pin
static void loraReset(void) {
  digitalWrite(RFM95_RST, LOW);
  delay(10);
  digitalWrite(RFM95_RST, HIGH);
  delay(20);
}

// configure all radio registers and start listening; returns true if the chip is found
static bool loraInitDirect(void) {
  g_last_checkpoint = 10;
  pinMode(RFM95_CS, OUTPUT);
  pinMode(RFM95_RST, OUTPUT);
  pinMode(RFM95_INT, INPUT);
  digitalWrite(RFM95_CS, HIGH);
  digitalWrite(RFM95_RST, HIGH);
  SPI.begin();

  loraReset();
  uint8_t version = loraRead(SX1276_REG_VERSION);
  serialPrintfSafe("SX1276 version=0x%02X (expect 0x12)\r\n", (unsigned)version);
  if (version != 0x12) {
    return false;  // wrong chip or no spi connection
  }

  // enter lora sleep then standby so registers can be written
  loraWrite(SX1276_REG_OP_MODE, SX1276_LONG_RANGE_MODE | SX1276_MODE_SLEEP);
  delay(2);
  loraWrite(SX1276_REG_OP_MODE, SX1276_LONG_RANGE_MODE | SX1276_MODE_STDBY);

  /* 915 MHz: round((915000000 / 32000000) * 2^19) = 0xE4C000. */
  loraWrite(SX1276_REG_FRF_MSB, 0xE4);
  loraWrite(SX1276_REG_FRF_MID, 0xC0);
  loraWrite(SX1276_REG_FRF_LSB, 0x00);

  // set fifo base addresses so rx and tx both start at offset 0
  loraWrite(SX1276_REG_FIFO_TX_BASE_ADDR, 0x00);
  loraWrite(SX1276_REG_FIFO_RX_BASE_ADDR, 0x00);
  loraWrite(SX1276_REG_LNA, 0x23);                  // max lna gain
  loraWrite(SX1276_REG_MODEM_CONFIG1, 0x72); /* BW125, CR4/5, explicit header. */
  loraWrite(SX1276_REG_MODEM_CONFIG2, 0x74); /* SF7, CRC on. */
  loraWrite(SX1276_REG_MODEM_CONFIG3, 0x04);         // auto agc
  loraWrite(SX1276_REG_PREAMBLE_MSB, 0x00);
  loraWrite(SX1276_REG_PREAMBLE_LSB, 0x08);          // 8-symbol preamble
  loraWrite(SX1276_REG_DETECT_OPTIMIZE, 0xC3);       // sf7-12 detection setting
  loraWrite(SX1276_REG_DETECTION_THRESHOLD, 0x0A);   // sf7-12 detection threshold
  loraWrite(SX1276_REG_SYNC_WORD, 0x12);             // must match the transmitter's sync word
  loraWrite(SX1276_REG_INVERT_IQ, 0x27);             // normal iq polarity
  loraWrite(SX1276_REG_DIO_MAPPING1, 0x00); /* DIO0=RxDone. */
  loraWrite(SX1276_REG_PA_CONFIG, 0x8B);     /* Idle receiver, but sane PA config. */
  loraWrite(SX1276_REG_IRQ_FLAGS, 0xFF);     // clear any leftover irq flags before listening
  loraSetRx();

  g_last_checkpoint = 11;
  return true;
}

// print one byte as two uppercase hex characters
static void printHexByte(uint8_t value) {
  const char *hex = "0123456789ABCDEF";
  char out[2] = {hex[value >> 4], hex[value & 0x0F]};
  serialWriteSafe((const uint8_t *)out, sizeof(out));
}

// check irq flags and, if a packet arrived, read and print it
static void pollRadioDirect(void) {
#if FEATHER_DEBUG_STAGE == 0 || FEATHER_DEBUG_STAGE == 1
  return;
#else
  g_last_checkpoint = 40;
  uint8_t irq = loraRead(SX1276_REG_IRQ_FLAGS);
  g_last_irq_flags = irq;
  // nothing interesting happened yet
  if ((irq & (SX1276_IRQ_RX_DONE | SX1276_IRQ_PAYLOAD_CRC_ERROR | SX1276_IRQ_RX_TIMEOUT)) == 0) {
    return;
  }

  g_irq_seen++;

#if FEATHER_DEBUG_STAGE == 2
  return;  // stop here; just count irq events
#else
  // crc error: discard packet and go back to listening
  if ((irq & SX1276_IRQ_PAYLOAD_CRC_ERROR) != 0) {
    g_rx_bad++;
    loraWrite(SX1276_REG_IRQ_FLAGS, 0xFF);
    g_rx_cleared++;
    loraSetRx();
    return;
  }

  // timeout or spurious flag: clear and resume
  if ((irq & SX1276_IRQ_RX_DONE) == 0) {
    loraWrite(SX1276_REG_IRQ_FLAGS, 0xFF);
    g_rx_cleared++;
    loraSetRx();
    return;
  }

#if FEATHER_DEBUG_STAGE == 3
  // clear flags but don't read the fifo yet
  loraWrite(SX1276_REG_IRQ_FLAGS, 0xFF);
  g_rx_cleared++;
  loraSetRx();
  return;
#else
  g_last_checkpoint = 50;
  uint8_t packetLen = loraRead(SX1276_REG_RX_NB_BYTES);          // number of bytes in this packet
  uint8_t currentAddr = loraRead(SX1276_REG_FIFO_RX_CURRENT_ADDR); // fifo position of this packet
  g_last_packet_len = packetLen;

  // reject packets that are empty or suspiciously large
  if (packetLen == 0 || packetLen > 96) {
    g_rx_len_bad++;
    loraWrite(SX1276_REG_IRQ_FLAGS, 0xFF);
    g_rx_cleared++;
    loraSetRx();
    return;
  }

  // read the raw packet bytes out of the radio fifo
  uint8_t raw[96];
  loraWrite(SX1276_REG_FIFO_ADDR_PTR, currentAddr);
  for (uint16_t i = 0; i < packetLen; i++) {
    raw[i] = loraRead(SX1276_REG_FIFO);
  }

  int packetRssiDbm = (int)loraRead(SX1276_REG_PKT_RSSI_VALUE) - 157; // convert raw rssi to dBm
  loraWrite(SX1276_REG_IRQ_FLAGS, 0xFF);  // clear irq so the radio can receive the next packet
  g_rx_cleared++;
  loraSetRx();
  g_rx_good++;

#if FEATHER_DEBUG_STAGE >= 5
  // skip a 4-byte header if present (0xFF marker)
  uint8_t payloadOffset = (packetLen >= 4 && raw[0] == 0xFF) ? 4 : 0;
  serialPrintfSafe("RX len=%u rssi=%d irq=0x%02X text=",
                   (unsigned)packetLen,
                   packetRssiDbm,
                   (unsigned)irq);
  // print printable ascii characters; replace anything else with a dot
  for (uint8_t i = payloadOffset; i < packetLen; i++) {
    uint8_t c = raw[i];
    if (c >= 0x20 && c <= 0x7E) {
      serialWriteSafe(&c, 1);
    } else {
      const uint8_t dot = '.';
      serialWriteSafe(&dot, 1);
    }
  }
  serialPrintfSafe("\r\n");
#else
  (void)packetRssiDbm;
#endif
#endif
#endif
#endif
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);

  Serial.begin(115200);
  /* Bounded so the board still runs (and blinks the heartbeat) when no host is attached. */
  unsigned long serialWaitStart = millis();
  // wait up to 2 seconds for the serial monitor to connect
  while (!Serial && (millis() - serialWaitStart) < 2000UL) {
    delay(1);
  }

  serialPrintfSafe("Feather M0 RFM95 receiver %s\r\n", FEATHER_RECEIVER_BUILD);
  serialPrintfSafe("Debug stage=%u  CS=%u  RST=%u  IRQ(DIO0)=%u  (%s layout)\r\n",
                   (unsigned)FEATHER_DEBUG_STAGE,
                   (unsigned)RFM95_CS,
                   (unsigned)RFM95_RST,
                   (unsigned)RFM95_INT,
#if FEATHER_LORA_USE_RADIO_FEATHERWING
                   "Radio FeatherWing"
#else
                   "onboard RFM9x"
#endif
  );

#if FEATHER_DEBUG_STAGE == 0
  serialPrintfSafe("Radio disabled by debug stage 0\r\n");
#else
  g_radio_ready = loraInitDirect();
  if (g_radio_ready) {
    serialPrintfSafe("Listening at 915.0 MHz, BW125 SF7 CR4/5 CRC on\r\n");
  } else {
    serialPrintfSafe("RFM95 init failed. Heartbeat continues; check board/pins/radio power.\r\n");
  }
#endif

  g_last_rx_or_status_ms = millis();
}

void loop() {
  // blink the built-in led every 250ms as a liveness heartbeat
  static unsigned long lastBeatMs = 0;
  static bool beatState = false;
  unsigned long now0 = millis();
  if ((now0 - lastBeatMs) >= 250UL) {
    lastBeatMs = now0;
    beatState = !beatState;
    digitalWrite(LED_BUILTIN, beatState ? HIGH : LOW);
  }

  // poll the radio for new packets at the configured interval
  static unsigned long lastPollMs = 0;
  unsigned long t = millis();
  if (g_radio_ready && (t - lastPollMs) >= kRegPollIntervalMs) {
    lastPollMs = t;
    pollRadioDirect();
  }

  // ai assisted 
  // print a status line if no packet has arrived for a while
  unsigned long now = millis();
  if ((now - g_last_rx_or_status_ms) >= kIdleStatusIntervalMs) {
    /* Advance the schedule even if the print gets dropped at the host. */
    g_last_rx_or_status_ms = now;
    uint8_t irq = g_radio_ready ? loraRead(SX1276_REG_IRQ_FLAGS) : 0;
    uint8_t op = g_radio_ready ? loraRead(SX1276_REG_OP_MODE) : 0;
    uint8_t rssi = g_radio_ready ? loraRead(SX1276_REG_RSSI_VALUE) : 0;
    uint8_t dio0 = digitalRead(RFM95_INT) ? 1 : 0;    // high means the radio has a pending irq
    int approxRssiDbm = g_radio_ready ? ((int)rssi - 157) : 0;
    serialPrintfSafe(
        "Status: stage=%u ready=%u cp=%u dio0=%u irqSeen=%lu cleared=%lu "
        "rxGood=%lu rxBad=%lu lenBad=%lu lastLen=%u irq=0x%02X op=0x%02X "
        "rssi=0x%02X (~%d dBm)\r\n",
        (unsigned)FEATHER_DEBUG_STAGE,
        g_radio_ready ? 1u : 0u,
        (unsigned)g_last_checkpoint,
        (unsigned)dio0,
        (unsigned long)g_irq_seen,
        (unsigned long)g_rx_cleared,
        (unsigned long)g_rx_good,
        (unsigned long)g_rx_bad,
        (unsigned long)g_rx_len_bad,
        (unsigned)g_last_packet_len,
        (unsigned)irq,
        (unsigned)op,
        (unsigned)rssi,
        approxRssiDbm);
  }
}
