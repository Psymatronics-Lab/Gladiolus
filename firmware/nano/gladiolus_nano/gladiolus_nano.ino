// Gladiolus – Arduino Nano ESP32 sensor firmware
//
// Streams IMU pose (BNO085, full SHTP over UART) and stereo audio
// (2x ICS-43434 I2S) to the Arduino UNO Q over USB serial, as binary framed packets.
//
// Wire format (little-endian), one packet:
//   0xA5 0x5A | type:u8 | len:u16 | payload[len] | crc16:u16
//   crc16 = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type..payload
//
//   type 0x01 POSE  : t_us:u32, yaw,pitch,roll:f32 (deg), ax,ay,az:f32 (m/s^2),
//                     qw,qx,qy,qz:f32, gx,gy,gz:f32 (rad/s), accuracy:f32 (rad)
//   type 0x02 AUDIO : t_us:u32 (first sample), frame_idx:u32, rate_hz:u16,
//                     channels:u8, reserved:u8, then int16 interleaved L,R,...
//
// Hardware (Nano ESP32 pin -> ESP32-S3 GPIO):
//   BNO085 : UART (SHTP) mode at 3 Mbaud: PS0 = LOW, PS1 = HIGH.
//            BNO SDA (its TX) -> Nano RX0 (D0 = GPIO44)
//            BNO SCL (its RX) -> Nano TX0 (D1 = GPIO43)
//            Optional: BNO RST -> D2, then set BNO_RESET_PIN below.
//            Keep these wires short: 3 Mbaud does not like long jumpers.
//   ICS-43434 x2 sharing one bus: BCLK=D8 (GPIO17), DOUT=D6 (GPIO9),
//            LRCL=D4 (GPIO7). Left mic SEL=GND, right mic SEL=3V3.
//
// Board package: "Arduino ESP32 Boards" (board "Arduino Nano ESP32") or
// Espressif's "esp32" package 3.x.
// Library: "Adafruit BNO08x" (Library Manager; install its dependencies too).

#include <Arduino.h>
#include <Adafruit_BNO08x.h>
#include <esp_idf_version.h>
#if ESP_IDF_VERSION_MAJOR >= 5
#include <driver/i2s_std.h>
#else
#include <driver/i2s.h>
#endif

// ---------------------------------------------------------------- config ----
// Raw ESP32-S3 GPIO numbers: the I2S driver does not use Arduino pin numbers.
static const int GPIO_MIC_BCLK = 17;  // D8
static const int GPIO_MIC_DOUT = 9;   // D6
static const int GPIO_MIC_LRCL = 7;   // D4

static const uint32_t IMU_BAUD         = 3000000;  // fixed by BNO08x UART (SHTP)
static const int      BNO_RESET_PIN    = -1;       // e.g. D2 if RST is wired, else -1
static const uint32_t POSE_INTERVAL_US = 10000;    // 100 Hz; the BNO085 allows up to 400 Hz
// 0: Game Rotation Vector (gyro + accel; smooth, yaw relative to start-up,
//    like RVC mode). 1: Rotation Vector (adds the magnetometer: absolute
//    heading, but disturbed by nearby magnets and motors such as the ear servos).
#define USE_MAGNETOMETER 0

static const uint32_t MIC_RATE_HZ  = 32000;  // ICS-43434 needs >= ~23 kHz
static const uint8_t  DECIMATE     = 2;      // 32 kHz -> 16 kHz output
static const uint16_t OUT_RATE_HZ  = MIC_RATE_HZ / DECIMATE;
static const uint8_t  CHANNELS     = 2;
static const size_t   BLOCK_FRAMES = 512;    // mic frames per audio packet (16 ms)
// Set to 1 if left and right come out swapped in audio.wav.
#define SWAP_CHANNELS 0
// The right mic is currently broken and disconnected. Its channel is still
// sent (the stream stays stereo) but filled with a stand-in:
//   RIGHT_MIC_REAL    : read the right mic normally
//   RIGHT_MIC_SILENCE : zeros (default; nothing downstream mistakes it for sound)
//   RIGHT_MIC_COPY_L  : a copy of the left channel (mono played on both sides)
#define RIGHT_MIC_REAL    0
#define RIGHT_MIC_SILENCE 1
#define RIGHT_MIC_COPY_L  2
#define RIGHT_MIC_MODE RIGHT_MIC_SILENCE

enum : uint8_t { PKT_POSE = 0x01, PKT_AUDIO = 0x02 };

// --------------------------------------------------------------- framing ----
// The mic task (core 0) and loop() (core 1) both send, so writes are locked.
static SemaphoreHandle_t txLock;

static uint16_t crc16(uint16_t crc, const uint8_t* p, size_t n) {
  while (n--) {
    crc ^= (uint16_t)(*p++) << 8;
    for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}

static void sendPacket(uint8_t type, const uint8_t* payload, uint16_t len) {
  if (!Serial) return;  // host port not open (DTR low): drop instead of blocking
  uint8_t hdr[5] = {0xA5, 0x5A, type, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8)};
  uint16_t crc = crc16(0xFFFF, hdr + 2, 3);
  crc = crc16(crc, payload, len);
  uint8_t tail[2] = {(uint8_t)(crc & 0xFF), (uint8_t)(crc >> 8)};
  xSemaphoreTake(txLock, portMAX_DELAY);
  Serial.write(hdr, sizeof hdr);
  Serial.write(payload, len);
  Serial.write(tail, sizeof tail);
  xSemaphoreGive(txLock);
}

// ----------------------------------------------------------- IMU (SHTP) ----
// The BNO085 sends orientation, accelerometer and gyro as separate reports.
// The latest accel and gyro are kept, and one POSE packet goes out per
// orientation report.
//
// Serial0 is the hardware UART on D0/D1. (Serial is USB; Serial1 defaults to
// GPIO17/18, which would collide with the mic BCLK on D8.)
struct __attribute__((packed)) PosePayload {
  uint32_t t_us;
  float yaw, pitch, roll;  // deg, from the quaternion (Z-Y-X order)
  float ax, ay, az;        // m/s^2, includes gravity
  float qw, qx, qy, qz;    // orientation quaternion
  float gx, gy, gz;        // rad/s, calibrated
  float accuracy;          // rad, heading accuracy estimate (0 without magnetometer)
};

#if USE_MAGNETOMETER
static const sh2_SensorId_t ORIENTATION_REPORT = SH2_ROTATION_VECTOR;
#else
static const sh2_SensorId_t ORIENTATION_REPORT = SH2_GAME_ROTATION_VECTOR;
#endif

static Adafruit_BNO08x bno(BNO_RESET_PIN);
static bool imuOk = false;
static float lastAccel[3] = {0, 0, 0};
static float lastGyro[3] = {0, 0, 0};

static void enableImuReports() {
  bool ok = bno.enableReport(ORIENTATION_REPORT, POSE_INTERVAL_US) &&
            bno.enableReport(SH2_ACCELEROMETER, POSE_INTERVAL_US) &&
            bno.enableReport(SH2_GYROSCOPE_CALIBRATED, POSE_INTERVAL_US);
  if (!ok) log_e("BNO085: could not enable reports");
}

static bool startImu() {
  Serial0.setRxBufferSize(4096);
  Serial0.begin(IMU_BAUD);  // default pins: RX = D0 (GPIO44), TX = D1 (GPIO43)
  for (int attempt = 0; attempt < 5; attempt++) {
    if (bno.begin_UART(&Serial0)) {
      enableImuReports();
      return true;
    }
    delay(200);
  }
  log_e("BNO085 not found: check PS0/PS1 and the D0/D1 wiring");
  return false;
}

static void sendPose(float qw, float qx, float qy, float qz, float accuracy) {
  const float R2D = 57.2957795f;
  PosePayload p;
  p.t_us = micros();
  p.yaw = atan2f(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)) * R2D;
  p.pitch = asinf(constrain(2 * (qw * qy - qz * qx), -1.0f, 1.0f)) * R2D;
  p.roll = atan2f(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy)) * R2D;
  p.ax = lastAccel[0]; p.ay = lastAccel[1]; p.az = lastAccel[2];
  p.qw = qw; p.qx = qx; p.qy = qy; p.qz = qz;
  p.gx = lastGyro[0]; p.gy = lastGyro[1]; p.gz = lastGyro[2];
  p.accuracy = accuracy;
  sendPacket(PKT_POSE, (const uint8_t*)&p, sizeof p);
}

static void pollImu() {
  if (bno.wasReset()) enableImuReports();  // the sensor forgets its reports on reset
  sh2_SensorValue_t v;
  while (bno.getSensorEvent(&v)) {
    switch (v.sensorId) {
      case SH2_ACCELEROMETER:
        lastAccel[0] = v.un.accelerometer.x;
        lastAccel[1] = v.un.accelerometer.y;
        lastAccel[2] = v.un.accelerometer.z;
        break;
      case SH2_GYROSCOPE_CALIBRATED:
        lastGyro[0] = v.un.gyroscope.x;
        lastGyro[1] = v.un.gyroscope.y;
        lastGyro[2] = v.un.gyroscope.z;
        break;
      case SH2_ROTATION_VECTOR:
        sendPose(v.un.rotationVector.real, v.un.rotationVector.i, v.un.rotationVector.j,
                 v.un.rotationVector.k, v.un.rotationVector.accuracy);
        break;
      case SH2_GAME_ROTATION_VECTOR:
        sendPose(v.un.gameRotationVector.real, v.un.gameRotationVector.i,
                 v.un.gameRotationVector.j, v.un.gameRotationVector.k, 0.0f);
        break;
    }
  }
}

// ------------------------------------------------------------ Mics (I2S) ----
// The ESP32-S3 I2S master runs 32-bit slots, i.e. 64 BCLK per stereo frame,
// which is what the ICS-43434 datasheet asks for. Each mic sends a 24-bit
// sample MSB-first in its slot, so the top 16 bits are (sample >> 16).
struct __attribute__((packed)) AudioHeader {
  uint32_t t_us;
  uint32_t frame_idx;
  uint16_t rate_hz;
  uint8_t channels;
  uint8_t reserved;
};

static int32_t micBuf[BLOCK_FRAMES * CHANNELS];
static uint8_t audioPkt[sizeof(AudioHeader) + BLOCK_FRAMES / DECIMATE * CHANNELS * 2];

#if ESP_IDF_VERSION_MAJOR >= 5
static i2s_chan_handle_t micChan;

static void startMics() {
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  cc.dma_frame_num = 256;
  cc.dma_desc_num = 8;
  ESP_ERROR_CHECK(i2s_new_channel(&cc, NULL, &micChan));
  i2s_std_config_t sc = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(MIC_RATE_HZ),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
      .gpio_cfg = {
          .mclk = I2S_GPIO_UNUSED,
          .bclk = (gpio_num_t)GPIO_MIC_BCLK,
          .ws = (gpio_num_t)GPIO_MIC_LRCL,
          .dout = I2S_GPIO_UNUSED,
          .din = (gpio_num_t)GPIO_MIC_DOUT,
          .invert_flags = {},
      },
  };
  ESP_ERROR_CHECK(i2s_channel_init_std_mode(micChan, &sc));
  ESP_ERROR_CHECK(i2s_channel_enable(micChan));
}

static size_t readMics(void* dst, size_t bytes) {
  size_t got = 0;
  i2s_channel_read(micChan, dst, bytes, &got, portMAX_DELAY);
  return got;
}
#else
static void startMics() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX);
  cfg.sample_rate = MIC_RATE_HZ;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 256;
  ESP_ERROR_CHECK(i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL));

  i2s_pin_config_t pins = {};
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = GPIO_MIC_BCLK;
  pins.ws_io_num = GPIO_MIC_LRCL;
  pins.data_out_num = I2S_PIN_NO_CHANGE;
  pins.data_in_num = GPIO_MIC_DOUT;
  ESP_ERROR_CHECK(i2s_set_pin(I2S_NUM_0, &pins));
}

static size_t readMics(void* dst, size_t bytes) {
  size_t got = 0;
  i2s_read(I2S_NUM_0, dst, bytes, &got, portMAX_DELAY);
  return got;
}
#endif

// Runs on core 0: blocks on the I2S DMA and sends one packet per block.
static void micTask(void*) {
  uint32_t outFrameIdx = 0;
  const uint32_t outFrames = BLOCK_FRAMES / DECIMATE;
  const uint8_t L = SWAP_CHANNELS ? 1 : 0, R = SWAP_CHANNELS ? 0 : 1;
  for (;;) {
    if (readMics(micBuf, sizeof micBuf) != sizeof micBuf) continue;
    AudioHeader h;
    // The block just completed: its first sample is one block-length ago.
    h.t_us = micros() - (uint32_t)((uint64_t)BLOCK_FRAMES * 1000000 / MIC_RATE_HZ);
    h.frame_idx = outFrameIdx;
    h.rate_hz = OUT_RATE_HZ;
    h.channels = CHANNELS;
    h.reserved = 0;
    memcpy(audioPkt, &h, sizeof h);

    int16_t* dst = (int16_t*)(audioPkt + sizeof h);
    for (uint32_t f = 0; f < outFrames; f++) {
      const int32_t* s = micBuf + f * DECIMATE * CHANNELS;
      // Average DECIMATE samples: crude low-pass + downsample.
      int32_t accL = 0, accR = 0;
      for (uint8_t d = 0; d < DECIMATE; d++) {
        accL += s[d * CHANNELS + L] >> 16;
        accR += s[d * CHANNELS + R] >> 16;
      }
      const int16_t left = (int16_t)(accL / DECIMATE);
#if RIGHT_MIC_MODE == RIGHT_MIC_SILENCE
      const int16_t right = 0;
      (void)accR;
#elif RIGHT_MIC_MODE == RIGHT_MIC_COPY_L
      const int16_t right = left;
      (void)accR;
#else
      const int16_t right = (int16_t)(accR / DECIMATE);
#endif
      *dst++ = left;
      *dst++ = right;
    }
    outFrameIdx += outFrames;
    sendPacket(PKT_AUDIO, audioPkt, sizeof audioPkt);
  }
}

// ------------------------------------------------------------------ main ----
void setup() {
  txLock = xSemaphoreCreateMutex();
  Serial.begin(115200);  // native USB CDC: baud is ignored
  startMics();
  xTaskCreatePinnedToCore(micTask, "mics", 4096, NULL, 5, NULL, 0);
  imuOk = startImu();
}

void loop() {
  if (imuOk) {
    pollImu();
  } else {
    delay(2000);  // keep audio running; retry the IMU now and then
    imuOk = startImu();
  }
  delay(1);
}
