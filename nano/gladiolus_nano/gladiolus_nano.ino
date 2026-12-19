// Gladiolus – Arduino Nano 33 BLE sensor firmware
//
// Streams IMU pose (BNO085, UART-RVC mode) and stereo audio (2x ICS-43434 I2S)
// to the Arduino UNO Q over USB serial, as binary framed packets.
//
// Wire format (little-endian), one packet:
//   0xA5 0x5A | type:u8 | len:u16 | payload[len] | crc16:u16
//   crc16 = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type..payload
//
//   type 0x01 POSE  : t_us:u32, yaw,pitch,roll:f32 (deg), ax,ay,az:f32 (m/s^2)
//   type 0x02 AUDIO : t_us:u32 (first sample), frame_idx:u32, rate_hz:u16,
//                     channels:u8, reserved:u8, then int16 interleaved L,R,...
//
// Hardware:
//   BNO085 : UART-RVC mode (PS0 = HIGH, PS1 = LOW). Its SDA pin is the RVC
//            TX line -> Nano RX (D0). Nano TX (D1) -> BNO SCL is unused in RVC.
//   ICS-43434 x2 sharing one bus: BCLK=D8, DOUT=D6, LRCL=D4.
//            Left mic SEL=GND (left channel), right mic SEL=3V3 (right channel).
//
// Board package: "Arduino Mbed OS Nano Boards". No extra libraries needed.

#include <Arduino.h>

// ---------------------------------------------------------------- config ----
// ICS-43434 needs 64 BCLK cycles per stereo frame. The nRF52840 I2S master
// can only make 48 (24-bit), so there are two clocking options:
//   MIC_CLOCK_I2S_MASTER : nRF I2S drives BCLK/LRCL with 48 clocks/frame.
//                          Simplest; out of the mic's datasheet spec.
//   MIC_CLOCK_PWM_SLAVE  : PWM0 drives a spec-correct 64-clock frame on the
//                          same pins and the I2S runs as a slave on them.
//                          Experimental: depends on PWM and I2S sharing a pin.
#define MIC_CLOCK_I2S_MASTER 0
#define MIC_CLOCK_PWM_SLAVE  1
#define MIC_CLOCK_MODE MIC_CLOCK_I2S_MASTER

static const uint8_t PIN_MIC_BCLK = D8;
static const uint8_t PIN_MIC_DOUT = D6;
static const uint8_t PIN_MIC_LRCL = D4;

static const uint32_t IMU_BAUD     = 115200;  // fixed by BNO08x UART-RVC
static const size_t   DMA_FRAMES   = 512;     // stereo frames per DMA buffer
static const uint8_t  DECIMATE     = 2;       // ~31.7/31.25 kHz -> ~15.9/15.6 kHz
static const uint8_t  CHANNELS     = 2;

#if MIC_CLOCK_MODE == MIC_CLOCK_I2S_MASTER
// MCK = 32 MHz / 21 = 1.5238 MHz, LRCK = MCK / 48 = 31746 Hz
static const uint32_t MIC_RATE_HZ = 31746;
#else
// PWM: 16 MHz / 8 = 2 MHz BCLK, LRCK = BCLK / 64 = 31250 Hz
static const uint32_t MIC_RATE_HZ = 31250;
#endif
static const uint16_t OUT_RATE_HZ = MIC_RATE_HZ / DECIMATE;

enum : uint8_t { PKT_POSE = 0x01, PKT_AUDIO = 0x02 };

// --------------------------------------------------------------- framing ----
static uint16_t crc16(uint16_t crc, const uint8_t* p, size_t n) {
  while (n--) {
    crc ^= (uint16_t)(*p++) << 8;
    for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

static void sendPacket(uint8_t type, const uint8_t* payload, uint16_t len) {
  if (!Serial) return;  // host port not open: drop instead of blocking
  uint8_t hdr[5] = {0xA5, 0x5A, type, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  uint16_t crc = crc16(0xFFFF, hdr + 2, 3);
  crc = crc16(crc, payload, len);
  uint8_t tail[2] = {(uint8_t)(crc & 0xFF), (uint8_t)(crc >> 8)};
  Serial.write(hdr, sizeof hdr);
  Serial.write(payload, len);
  Serial.write(tail, sizeof tail);
}

// ------------------------------------------------------------ IMU (RVC) ----
// RVC frame (19 bytes): AA AA | idx | yaw pitch roll ax ay az (int16 LE) |
//                       3 reserved | checksum (sum of bytes 2..17)
struct __attribute__((packed)) PosePayload {
  uint32_t t_us;
  float yaw, pitch, roll, ax, ay, az;
};

static uint8_t rvcBuf[19];
static uint8_t rvcLen = 0;

static int16_t rd16(const uint8_t* p) { return (int16_t)(p[0] | (p[1] << 8)); }

static void pollImu() {
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    if (rvcLen < 2) {                       // hunt for AA AA header
      rvcLen = (b == 0xAA) ? rvcLen + 1 : 0;
      rvcBuf[0] = rvcBuf[1] = 0xAA;
      continue;
    }
    rvcBuf[rvcLen++] = b;
    if (rvcLen < sizeof rvcBuf) continue;
    rvcLen = 0;

    uint8_t sum = 0;
    for (int i = 2; i < 18; i++) sum += rvcBuf[i];
    if (sum != rvcBuf[18]) continue;

    const float G = 9.80665f / 1000.0f;     // mg -> m/s^2
    PosePayload p;
    p.t_us  = micros();
    p.yaw   = rd16(rvcBuf + 3) * 0.01f;
    p.pitch = rd16(rvcBuf + 5) * 0.01f;
    p.roll  = rd16(rvcBuf + 7) * 0.01f;
    p.ax    = rd16(rvcBuf + 9) * G;
    p.ay    = rd16(rvcBuf + 11) * G;
    p.az    = rd16(rvcBuf + 13) * G;
    sendPacket(PKT_POSE, (const uint8_t*)&p, sizeof p);
  }
}

// ------------------------------------------------------------ Mics (I2S) ----
// Three DMA buffers in rotation: one being filled, one latched next, one done.
static int32_t dmaBuf[3][DMA_FRAMES * CHANNELS];
static uint32_t rxptrEvents = 0;
static uint32_t outFrameIdx = 0;

struct __attribute__((packed)) AudioHeader {
  uint32_t t_us;
  uint32_t frame_idx;
  uint16_t rate_hz;
  uint8_t channels;
  uint8_t reserved;
};
static uint8_t audioPkt[sizeof(AudioHeader) + DMA_FRAMES / DECIMATE * CHANNELS * 2];

static uint32_t nrfPin(uint8_t arduinoPin) { return (uint32_t)digitalPinToPinName(arduinoPin); }

#if MIC_CLOCK_MODE == MIC_CLOCK_PWM_SLAVE
// One LRCK period = 64 PWM periods (= 64 BCLK). Individual decoder: 4 values
// per period: ch0 = BCLK (50%, rising edge mid-period), ch1 = LRCK, ch2/3 unused.
static uint16_t pwmSeq[64 * 4];

static void gpioOutputWithInput(uint32_t pin) {
  NRF_GPIO_Type* port = (pin < 32) ? NRF_P0 : NRF_P1;
  port->PIN_CNF[pin & 31] = (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
                            (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos);
}

static void startPwmClocks(uint32_t sck, uint32_t lrck) {
  const uint16_t TOP = 8;                       // 16 MHz / 8 = 2 MHz
  for (int i = 0; i < 64; i++) {
    pwmSeq[i * 4 + 0] = (TOP / 2) | 0x8000;     // BCLK, rising edge mid-period
    pwmSeq[i * 4 + 1] = (i < 32) ? 0 : TOP;     // LRCK low = left, high = right
    pwmSeq[i * 4 + 2] = 0;
    pwmSeq[i * 4 + 3] = 0;
  }
  gpioOutputWithInput(sck);
  gpioOutputWithInput(lrck);
  NRF_PWM0->PSEL.OUT[0] = sck;
  NRF_PWM0->PSEL.OUT[1] = lrck;
  NRF_PWM0->PSEL.OUT[2] = 0xFFFFFFFF;
  NRF_PWM0->PSEL.OUT[3] = 0xFFFFFFFF;
  NRF_PWM0->ENABLE = 1;
  NRF_PWM0->MODE = PWM_MODE_UPDOWN_Up;
  NRF_PWM0->PRESCALER = PWM_PRESCALER_PRESCALER_DIV_1;
  NRF_PWM0->COUNTERTOP = TOP;
  NRF_PWM0->DECODER = (PWM_DECODER_LOAD_Individual << PWM_DECODER_LOAD_Pos) |
                      (PWM_DECODER_MODE_RefreshCount << PWM_DECODER_MODE_Pos);
  for (int s = 0; s < 2; s++) {                 // seq0 -> seq1 -> loop forever
    NRF_PWM0->SEQ[s].PTR = (uint32_t)pwmSeq;
    NRF_PWM0->SEQ[s].CNT = sizeof pwmSeq / sizeof pwmSeq[0];
    NRF_PWM0->SEQ[s].REFRESH = 0;
    NRF_PWM0->SEQ[s].ENDDELAY = 0;
  }
  NRF_PWM0->LOOP = 1;
  NRF_PWM0->SHORTS = PWM_SHORTS_LOOPSDONE_SEQSTART0_Msk;
  NRF_PWM0->TASKS_SEQSTART[0] = 1;
}
#endif

static void startMics() {
  const uint32_t sck = nrfPin(PIN_MIC_BCLK), lrck = nrfPin(PIN_MIC_LRCL), sdin = nrfPin(PIN_MIC_DOUT);

  NRF_I2S->CONFIG.RXEN = I2S_CONFIG_RXEN_RXEN_Enabled;
  NRF_I2S->CONFIG.TXEN = I2S_CONFIG_TXEN_TXEN_Disabled;
  NRF_I2S->CONFIG.SWIDTH = I2S_CONFIG_SWIDTH_SWIDTH_24Bit;
  NRF_I2S->CONFIG.ALIGN = I2S_CONFIG_ALIGN_ALIGN_Left;
  NRF_I2S->CONFIG.FORMAT = I2S_CONFIG_FORMAT_FORMAT_I2S;
  NRF_I2S->CONFIG.CHANNELS = I2S_CONFIG_CHANNELS_CHANNELS_Stereo;
#if MIC_CLOCK_MODE == MIC_CLOCK_I2S_MASTER
  NRF_I2S->CONFIG.MODE = I2S_CONFIG_MODE_MODE_Master;
  NRF_I2S->CONFIG.MCKEN = I2S_CONFIG_MCKEN_MCKEN_Enabled;
  NRF_I2S->CONFIG.MCKFREQ = I2S_CONFIG_MCKFREQ_MCKFREQ_32MDIV21;
  NRF_I2S->CONFIG.RATIO = I2S_CONFIG_RATIO_RATIO_48X;
#else
  startPwmClocks(sck, lrck);
  NRF_I2S->CONFIG.MODE = I2S_CONFIG_MODE_MODE_Slave;
  NRF_I2S->CONFIG.MCKEN = I2S_CONFIG_MCKEN_MCKEN_Disabled;
#endif
  NRF_I2S->PSEL.MCK = 0xFFFFFFFF;
  NRF_I2S->PSEL.SDOUT = 0xFFFFFFFF;
  NRF_I2S->PSEL.SCK = sck;
  NRF_I2S->PSEL.LRCK = lrck;
  NRF_I2S->PSEL.SDIN = sdin;

  NRF_I2S->RXD.PTR = (uint32_t)dmaBuf[0];
  NRF_I2S->RXTXD.MAXCNT = DMA_FRAMES * CHANNELS;  // in 32-bit words
  NRF_I2S->EVENTS_RXPTRUPD = 0;
  NRF_I2S->ENABLE = 1;
  NRF_I2S->TASKS_START = 1;
}

// Each RXPTRUPD event means the pointer we set last was latched and is now
// filling. After event k: buffer (k-1)%3 is filling, (k-2)%3 is complete.
static void pollMics() {
  if (!NRF_I2S->EVENTS_RXPTRUPD) return;
  NRF_I2S->EVENTS_RXPTRUPD = 0;
  rxptrEvents++;
  NRF_I2S->RXD.PTR = (uint32_t)dmaBuf[rxptrEvents % 3];
  if (rxptrEvents < 2) return;

  const int32_t* src = dmaBuf[(rxptrEvents - 2) % 3];
  const uint32_t outFrames = DMA_FRAMES / DECIMATE;
  AudioHeader h;
  // The completed buffer ended when the current one started (now).
  h.t_us = micros() - (uint32_t)((uint64_t)DMA_FRAMES * 1000000 / MIC_RATE_HZ);
  h.frame_idx = outFrameIdx;
  h.rate_hz = OUT_RATE_HZ;
  h.channels = CHANNELS;
  h.reserved = 0;
  memcpy(audioPkt, &h, sizeof h);

  int16_t* dst = (int16_t*)(audioPkt + sizeof h);
  for (uint32_t f = 0; f < outFrames; f++) {
    for (uint8_t c = 0; c < CHANNELS; c++) {
      int32_t acc = 0;  // average DECIMATE samples: crude low-pass + downsample
      for (uint8_t d = 0; d < DECIMATE; d++) acc += src[(f * DECIMATE + d) * CHANNELS + c] >> 8;
      *dst++ = (int16_t)(acc / DECIMATE);  // 24-bit sample -> top 16 bits
    }
  }
  outFrameIdx += outFrames;
  sendPacket(PKT_AUDIO, audioPkt, sizeof audioPkt);
}

// ------------------------------------------------------------------ main ----
void setup() {
  Serial.begin(2000000);  // USB CDC: baud is ignored, full USB speed
  Serial1.begin(IMU_BAUD);
  startMics();
}

void loop() {
  pollImu();
  pollMics();
}
