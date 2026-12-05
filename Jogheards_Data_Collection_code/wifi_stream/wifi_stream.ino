/*
  ============================================================
  WIFI STREAM v6 - 4 microphones + 2 IMUs streamed over Wi-Fi (UDP) to the PC
  Wearable acoustic-intensity sensing - device firmware (acquisition + integrity)
  ============================================================
  Packets go over Wi-Fi:   ESP32 --(PC's own Windows Mobile Hotspot)--> PC running sensor_tool.py record
  Our setup: the PC itself is the hotspot (Settings -> Network & Internet -> Mobile hotspot, 2.4 GHz).
  The PC's address on its own hotspot is normally 192.168.137.1 (check with "ipconfig").

  What is new in v6s (compared with v6): EEG SYNC PULSE (packet format unchanged, sensor_tool.py unchanged)
    * GPIO23 outputs a pseudo-random 0/1 pattern for the OpenBCI Cyton (wire: GPIO23 -> 1 kOhm -> Cyton D17,
      ESP32 GND -> Cyton GND). The level changes only at IMU reads: level = syncBit(imu_index / 25), so it
      holds for 250 ms. The edge time is the IMU sample time t_us that is already saved in imu.csv.
      The same syncBit() is re-computed in Python to line up EEG and ESP32 data (to one EEG sample, 4 ms).
    * Needs ENABLE_IMU 1 (the pulse is driven by the IMU timer).

  What is new in v6 (compared with wifi-v5)
    * BAND-LEVEL FIELD MODE. Besides (or instead of) the raw 16 kHz audio, the ESP32 can send, every
      10 ms, the level of each microphone in two bands: 100-500 Hz and 500-4000 Hz (2nd-order
      Butterworth high-pass + low-pass per band, computed on the 16 kHz capture samples). That is
      about 5 kB/s instead of about 138 kB/s, so a weak Wi-Fi link no longer loses data.
    * The mode is chosen at run time by the PC tool (sensor_tool.py record --mode raw|bands|both), which
      sends "MODE RAW", "MODE BANDS" or "MODE BOTH" to UDP port 5006. DEFAULT_STREAM_MODE below is
      only the start-up mode.
    * New packet type 5 (BANDS) and two new fields in INFO. Packet version is now 5.

  What is new compared with wifi-v3
    * IMUs are ON by default (ENABLE_IMU 1) and every IMU read is VALIDATED. A read whose gyro
      block is all 0xFF (the sensor stopped driving SDA mid-transfer) or whose temperature jumps
      implausibly is retried (IMU_RETRIES times). If it still fails, the sample is sent as
      "missing" (raw = 0, ok bit = 0, quality code 1 or 2) - never as a valid-looking number.
    * I2C runs at 100 kHz (more robust with jumper wires). After IMU_FAILS_BEFORE_RECOVERY
      failed reads in a row the I2C bus is recovered (9 clock pulses + STOP, Wire restart).
    * The sensor's internal rate is 1 kHz (SMPLRT_DIV = 0) so a 100 Hz read is never "stale".
    * New counters in STATUS (imuCorruptL/R, imuRetries, imuBusResets), per-sample quality codes
      in the IMU packet, WHO_AM_I chip IDs and I2C pins in INFO. Packet version is now 4.
    * No vehicle information anywhere: the firmware only measures sound (per-channel level is
      shown on Serial) and motion.

  How the ESP32 finds the PC
    1. PC_IP below (the PC's IPv4 address from "ipconfig"). The ESP32 starts sending there as soon
       as it joins the hotspot.
    2. sensor_tool.py record also sends a "HELLO" message when it starts. If the PC's IP has changed,
       the ESP32 switches to the new address automatically - no re-upload needed.

  Settings to edit before upload: WIFI_SSID, WIFI_PASSWORD, PC_IP   (see "Wi-Fi" block below)
  The PC hotspot must be set to the 2.4 GHz band (the ESP32 cannot use 5 GHz).
  Do not share this file or post it online with your real Wi-Fi password filled in.

  Hardware (exactly as in the project brief):
    I2S0: BCLK=GPIO26 WS=GPIO25 SD=GPIO33  -> Mic1 (left slot, front), Mic2 (right slot, back)
    I2S1: BCLK=GPIO27 WS=GPIO14 SD=GPIO32  -> Mic3 (left slot, left ear), Mic4 (right slot, right ear)
    I2C : SDA=GPIO21 SCL=GPIO22            -> IMU-L 0x68 (AD0=GND), IMU-R 0x69 (AD0=3.3V)

  USB Serial (921600 baud) prints text stats every second, so you can watch the Serial Monitor
  WHILE the logger records over Wi-Fi. Commands: s=stats  p=preview  q=quiet

  BATTERY / NO USB: the blue on-board LED (GPIO2) shows the state instead of the Serial Monitor:
    fast blink (5 per s) = looking for the Wi-Fi hotspot
    slow blink (1 per s) = on Wi-Fi, logger not running
    steady ON            = sensor_tool.py record is running (HELLO received in the last 5 s)
    3 quick flashes, pause, repeat = startup error (plug in USB, open Serial Monitor to read it)
  If the hotspot is off at power-up, the ESP32 keeps retrying every 10 s.

  ------------------------- PACKET FORMAT (little-endian, version 5) -------------------------
  Each UDP datagram carries one or more whole packets (an audio packet is always alone):
    0 u8 sync0=0xA5  1 u8 sync1=0x5A  2 u8 type (1 audio, 2 IMU, 3 status, 4 info, 5 bands)  3 u8 version=5
    4 u32 seq (+1 per packet, all types; gap = packet lost)   8 i64 t_us (esp_timer)
   16 u16 len   18.. payload   then u16 CRC-16/CCITT-FALSE over bytes 0 .. 17+len
  AUDIO : u32 sampleIndex (stream rate, I2S0 = master timebase), u16 frames, u8 channels=4,
          u8 flags, i64 t_i2s1_us, then i16 samples[frames][4] (Mic1, Mic2, Mic3, Mic4).
          t_us = time the I2S0 capture block finished (= its last sample).
  IMU   : u32 imuIndex, u32 audioSampleAtRead, u8 ok (bit0 L, bit1 R), u8 accelFsG, u16 gyroFsDps,
          i16 raw[2][7] (ax ay az temp gx gy gz; L then R), u8 qL, u8 qR, u8 retries, u8 reserved
          quality codes: 0 valid, 1 I2C failure, 2 corrupt read (retries exhausted)
  STATUS: 14 x u32, i32 offsetUs_x10, u32 udpDatagrams, u32 udpSendErr, u32 wifiDrops, i32 rssi,
          u32 imuCorruptL, u32 imuCorruptR, u32 imuRetries, u32 imuBusResets
  INFO  : u32 streamRate, u32 captureRate, u8 channels, u8 imuEnabled, u8 bitShift0, u8 bitShift1,
          u16 firTaps, u16 framesPerPacket, u32 baud (0 = Wi-Fi), char fw[16],
          u8 whoamiL, u8 whoamiR, u8 sda, u8 scl, u8 streamMode (0 raw, 1 bands, 2 both),
          u8 nBands, u16 reserved
  BANDS : u32 sampleIndex (first sample of the 10 ms block, same timebase as AUDIO), u16 frames,
          u8 nBands=2, u8 flags (as AUDIO), i16 level_cdb[2][4]  (band 0 = 100-500 Hz, band 1 =
          500-4000 Hz; mics Mic1..Mic4; centi-dB re 1 LSB^2 of the 16-bit signal: 6000 = 60.00 dB)
  Commands the PC can send to UDP port 5006:  HELLO <port>   STOP   MODE RAW|BANDS|BOTH
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <strings.h>
#include "driver/i2s_std.h"
#include "esp_timer.h"
#include "freertos/ringbuf.h"

// ============================ Wi-Fi (EDIT THESE) ============================
#define WIFI_SSID          "Redmi 12C"    // PC hotspot "Network name" (Settings -> Mobile hotspot)
#define WIFI_PASSWORD      "kamal1234" // PC hotspot "Network password"
#define PC_IP              "10.36.197.135"           // PC's own address on its Mobile Hotspot (ipconfig)
#define PC_UDP_PORT        5005                      // sensor_tool.py record listens here
#define CMD_UDP_PORT       5006                      // ESP32 listens here for HELLO / STOP
#define DGRAM_MAX          1400                      // bytes per UDP datagram

// ============================ other settings ============================
#define FW_VERSION         "wifi-v6s"
#define SERIAL_BAUD        921600         // USB text stats only
#define CAPTURE_RATE_HZ    16000
#define STREAM_RATE_HZ     16000          // full rate over Wi-Fi (8000 also works)
#define ENABLE_IMU         1              // 0 = microphones only
#define DEFAULT_STREAM_MODE 0             // start-up mode: 0 raw audio, 1 band levels only, 2 both (logger --mode overrides)
#define IMU_RATE_HZ        100
#define I2C_SDA            21
#define I2C_SCL            22
#define I2C_FREQ_HZ        100000         // 100 kHz: robust with jumper wires (400 kHz is less forgiving)
#define IMU_RETRIES        2              // extra attempts when a read fails or looks corrupt
#define IMU_TEMP_JUMP_MAX  300            // raw counts (~0.9 C): larger jump between samples = corrupt
#define IMU_FAILS_BEFORE_RECOVERY 5       // consecutive failed samples before the I2C bus is recovered
#define FRAMES_PER_BLOCK   160            // capture frames per 10 ms
#define SETTLE_BLOCKS      30             // first 300 ms after start not sent
#define FIR_TAPS           47             // only used when STREAM_RATE_HZ = 8000
#define FIR_CUTOFF_HZ      3500.0f
// RAM ring buffer: as large as memory allows (tries these sizes in order, after Wi-Fi starts).
// At 16 kHz the stream is ~138 kB/s, so 128 KB rides out ~0.9 s of Wi-Fi stall (8 kHz: ~1.8 s).
const uint32_t RING_TRY_BYTES[] = {128 * 1024, 112 * 1024, 96 * 1024, 80 * 1024, 64 * 1024};
#define HEAP_RESERVE       (40 * 1024)    // always leave this much free for Wi-Fi
#define SYNC_PIN           23             // EEG sync pulse to OpenBCI Cyton D17 (through 1 kOhm). Free pin, not a boot pin
#define SYNC_BLOCK_IMU     25             // the sync level is held for 25 IMU samples = 250 ms
#define STATUS_LED_PIN     2              // blue LED on the DevKit V1 (not used by mics/IMUs)
#define HELLO_TIMEOUT_MS   5000           // LED steady while a HELLO arrived within this time
#define WIFI_RETRY_MS      10000          // re-try joining the hotspot this often while offline

#define DECIM       (CAPTURE_RATE_HZ / STREAM_RATE_HZ)
#define OUT_FRAMES  (FRAMES_PER_BLOCK / DECIM)
#if !(DECIM == 1 || DECIM == 2)
#error "STREAM_RATE_HZ must be 16000 or 8000"
#endif

// ============================ packet format ============================
#define PKT_SYNC0    0xA5
#define PKT_SYNC1    0x5A
#define PKT_VERSION  5
#define PKT_AUDIO    1
#define PKT_IMU      2
#define PKT_STATUS   3
#define PKT_INFO     4
#define PKT_BANDS    5

struct __attribute__((packed)) PktHeader {
  uint8_t  sync0, sync1, type, version;
  uint32_t seq;
  int64_t  t_us;
  uint16_t len;
};
struct __attribute__((packed)) AudioHdr {
  uint32_t sampleIndex;
  uint16_t frames;
  uint8_t  channels;
  uint8_t  flags;
  int64_t  t_i2s1_us;
};
struct __attribute__((packed)) ImuPayload {
  uint32_t imuIndex;
  uint32_t audioSampleAtRead;
  uint8_t  ok;
  uint8_t  accelFsG;
  uint16_t gyroFsDps;
  int16_t  raw[2][7];
  uint8_t  qL, qR, retries, reserved;
};
struct __attribute__((packed)) StatusPayload {
  uint32_t uptime_ms;
  uint32_t audioBlocks;
  uint32_t isrBlocks0, isrBlocks1;
  uint32_t dmaOvf0, dmaOvf1;
  uint32_t i2sReadErr, tsMissing;
  uint32_t imuSamples, imuMissed, i2cErrL, i2cErrR;
  uint32_t ringDrops, ringMaxBytes;
  int32_t  offsetUs_x10;
  uint32_t udpDatagrams, udpSendErr, wifiDrops;
  int32_t  rssi;
  uint32_t imuCorruptL, imuCorruptR, imuRetries, imuBusResets;
};
struct __attribute__((packed)) InfoPayload {
  uint32_t streamRate;
  uint32_t captureRate;
  uint8_t  channels;
  uint8_t  imuEnabled;
  uint8_t  bitShift0, bitShift1;
  uint16_t firTaps;
  uint16_t framesPerPacket;
  uint32_t baud;
  char     fw[16];
  uint8_t  whoamiL, whoamiR, sda, scl;
  uint8_t  mode, nBands;
  uint16_t reserved;
};
struct __attribute__((packed)) BandsPayload {
  uint32_t sampleIndex;
  uint16_t frames;
  uint8_t  nBands;
  uint8_t  flags;
  int16_t  level_cdb[2][4];     // [band][mic], centi-dB re 1 LSB^2
};
// The Python logger unpacks these with fixed sizes; fail the build if a layout ever drifts.
static_assert(sizeof(PktHeader)     == 18, "PktHeader must be 18 bytes");
static_assert(sizeof(AudioHdr)      == 16, "AudioHdr must be 16 bytes");
static_assert(sizeof(ImuPayload)    == 44, "ImuPayload must be 44 bytes");
static_assert(sizeof(StatusPayload) == 92, "StatusPayload must be 92 bytes");
static_assert(sizeof(InfoPayload)   == 44, "InfoPayload must be 44 bytes");
static_assert(sizeof(BandsPayload)  == 24, "BandsPayload must be 24 bytes");

// I2S bus description (before any function: Arduino auto-prototypes use it)
struct I2SBus {
  const char*       name;
  i2s_port_t        port;
  int               bclk, ws, din;
  i2s_chan_handle_t h;
  i2s_std_config_t  cfg;
  bool              bitShift;
  QueueHandle_t     tsQ;
  volatile uint32_t dmaOvf;
  volatile uint32_t isrBlocks;
};
struct Preview { float rms[4]; };
// Band-filter type and band count are defined here, BEFORE the first function: the Arduino IDE inserts its
// automatic function prototypes just above the first function, and they need these names.
struct Biquad { float b0, b1, b2, a1, a2, z1, z2; };
#define N_BANDS 2

#define HDR_BYTES            sizeof(PktHeader)
#define AUDIO_PAYLOAD_BYTES  (sizeof(AudioHdr) + OUT_FRAMES * 4 * sizeof(int16_t))

// ============================ CRC-16/CCITT-FALSE ============================
static uint16_t crcTable[256];
void crcInit() {
  for (int i = 0; i < 256; i++) {
    uint16_t c = (uint16_t)(i << 8);
    for (int k = 0; k < 8; k++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
    crcTable[i] = c;
  }
}
uint16_t crc16(const uint8_t* d, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) c = (uint16_t)((c << 8) ^ crcTable[((c >> 8) ^ *d++) & 0xFF]);
  return c;
}

// ============================ FIR decimation filter (8 kHz mode only) ============================
float firCoef[FIR_TAPS];
float firHist[4][FIR_TAPS - 1 + FRAMES_PER_BLOCK];

void firInit() {
  const double fc = FIR_CUTOFF_HZ / CAPTURE_RATE_HZ;
  const int M = FIR_TAPS - 1;
  double sum = 0;
  for (int n = 0; n < FIR_TAPS; n++) {
    double k = n - M / 2.0;
    double s = (k == 0) ? 2.0 * fc : sin(2.0 * M_PI * fc * k) / (M_PI * k);
    double w = 0.42 - 0.5 * cos(2.0 * M_PI * n / M) + 0.08 * cos(4.0 * M_PI * n / M);
    firCoef[n] = (float)(s * w);
    sum += s * w;
  }
  for (int n = 0; n < FIR_TAPS; n++) firCoef[n] = (float)(firCoef[n] / sum);
  memset(firHist, 0, sizeof(firHist));
}

// ============================ band levels (field mode) ============================
// Two band-pass bands per microphone, computed on the 16 kHz capture samples:
//   band 0: 100-500 Hz   (2nd-order Butterworth high-pass 100 Hz + low-pass 500 Hz)
//   band 1: 500-4000 Hz  (high-pass 500 Hz + low-pass 4000 Hz)
// Output per 10 ms block: mean-square of the 16-bit signal in each band, sent as centi-dB re 1 LSB^2.
// The band edges are -3 dB points of cascaded filters, so levels are approximate band levels.
// BEGIN BANDS  (this block is also compiled by the host-side test; keep it dependency-free)
static inline float biquadStep(Biquad& q, float x) {
  float y = q.b0 * x + q.z1;
  q.z1 = q.b1 * x - q.a1 * y + q.z2;
  q.z2 = q.b2 * x - q.a2 * y;
  return y;
}
static void biquadDesign(Biquad& q, bool highpass, float fc, float fs) {
  const float w0 = 2.0f * 3.14159265f * fc / fs;
  const float cw = cosf(w0), sw = sinf(w0);
  const float alpha = sw / (2.0f * 0.70710678f);          // Q = 1/sqrt(2): Butterworth
  const float a0 = 1.0f + alpha;
  if (highpass) { q.b0 = (1.0f + cw) * 0.5f / a0; q.b1 = -(1.0f + cw) / a0; }
  else          { q.b0 = (1.0f - cw) * 0.5f / a0; q.b1 =  (1.0f - cw) / a0; }
  q.b2 = q.b0;
  q.a1 = -2.0f * cw / a0;
  q.a2 = (1.0f - alpha) / a0;
  q.z1 = q.z2 = 0.0f;
}
static const float BAND_LO_HZ[N_BANDS] = {100.0f, 500.0f};
static const float BAND_HI_HZ[N_BANDS] = {500.0f, 4000.0f};
static Biquad bandF[N_BANDS][4][2];
static void bandsInit(float fs) {
  for (int b = 0; b < N_BANDS; b++)
    for (int c = 0; c < 4; c++) {
      biquadDesign(bandF[b][c][0], true,  BAND_LO_HZ[b], fs);
      biquadDesign(bandF[b][c][1], false, BAND_HI_HZ[b], fs);
    }
}
// r0 / r1: 'frames' interleaved stereo 32-bit words (24-bit data, left-justified) of I2S0 / I2S1.
// ms[band][mic] receives the mean-square of the filtered signal in 16-bit units.
static void bandsProcessBlock(const int32_t* r0, const int32_t* r1, int frames, float ms[N_BANDS][4]) {
  float acc[N_BANDS][4];
  for (int b = 0; b < N_BANDS; b++) for (int c = 0; c < 4; c++) acc[b][c] = 0.0f;
  for (int f = 0; f < frames; f++) {
    const float x[4] = { (float)(r0[2 * f] >> 16), (float)(r0[2 * f + 1] >> 16),
                         (float)(r1[2 * f] >> 16), (float)(r1[2 * f + 1] >> 16) };
    for (int b = 0; b < N_BANDS; b++)
      for (int c = 0; c < 4; c++) {
        float y = biquadStep(bandF[b][c][1], biquadStep(bandF[b][c][0], x[c]));
        acc[b][c] += y * y;
      }
  }
  for (int b = 0; b < N_BANDS; b++) for (int c = 0; c < 4; c++) ms[b][c] = acc[b][c] / frames;
}
static inline int16_t msToCentiDb(float ms) {
  float v = 1000.0f * log10f(ms + 1e-3f);                 // 100 * (10 * log10)
  if (v > 32767.0f) v = 32767.0f;
  if (v < -32768.0f) v = -32768.0f;
  return (int16_t)lrintf(v);
}
// END BANDS

// ============================ shared state ============================
RingbufHandle_t   ring = nullptr;
uint32_t          ringSize = 0;
SemaphoreHandle_t txMutex = nullptr;
QueueHandle_t     previewQ = nullptr;
portMUX_TYPE      mux = portMUX_INITIALIZER_UNLOCKED;

volatile char     outMode = 's';
volatile uint8_t  streamMode = DEFAULT_STREAM_MODE;   // 0 raw, 1 bands, 2 both
uint32_t          nextSeq = 0;

volatile uint32_t ringDrops = 0;
volatile uint32_t seqGaps = 0, crcErrors = 0, packetsOut = 0, bytesOut = 0;
volatile uint32_t i2sReadErr = 0, tsMissing = 0, audioBlocks = 0;
volatile uint32_t imuSamples = 0, imuMissed = 0, i2cErr[2] = {0, 0};
volatile uint32_t imuCorrupt[2] = {0, 0}, imuRetryCount = 0, imuBusResets = 0;
volatile uint32_t udpDatagrams = 0, udpSendErr = 0, wifiDrops = 0;
uint8_t           imuWho[2] = {0, 0};

// protected by mux
uint32_t  ringBytes = 0, ringMaxBytes = 0;
int64_t   lastEndT = 0;
uint32_t  lastEndIndex = 0;
int64_t   offSum = 0, offMin = INT64_MAX, offMax = INT64_MIN;
uint32_t  offCnt = 0;
float     levelRms[4] = {0, 0, 0, 0};
float     bandDb[N_BANDS][4] = {{0, 0, 0, 0}, {0, 0, 0, 0}};
IPAddress targetIP;
uint16_t  targetPort = PC_UDP_PORT;
bool      haveTarget = false;
volatile uint32_t lastHelloMs = 0;        // millis() of the last HELLO from the logger
volatile bool     helloSeen = false;

WiFiUDP udpTx;    // used only by writerTask
WiFiUDP udpCmd;   // used only by loop()

// ============================ I2S buses ============================
I2SBus bus[2] = {
  {"I2S0", I2S_NUM_0, 26, 25, 33},
  {"I2S1", I2S_NUM_1, 27, 14, 32},
};

static bool IRAM_ATTR onRecv(i2s_chan_handle_t h, i2s_event_data_t* e, void* ctx) {
  I2SBus* b = (I2SBus*)ctx;
  int64_t t = esp_timer_get_time();
  b->isrBlocks++;
  BaseType_t woken = pdFALSE;
  xQueueSendFromISR(b->tsQ, &t, &woken);
  return woken == pdTRUE;
}
static bool IRAM_ATTR onOvf(i2s_chan_handle_t h, i2s_event_data_t* e, void* ctx) {
  ((I2SBus*)ctx)->dmaOvf++;
  return false;
}

bool check(esp_err_t err, const char* what) {
  if (err != ESP_OK) { Serial.printf("ERROR in %s: %s\n", what, esp_err_to_name(err)); return false; }
  return true;
}

bool initBus(I2SBus& b) {
  i2s_chan_config_t cc = I2S_CHANNEL_DEFAULT_CONFIG(b.port, I2S_ROLE_MASTER);
  cc.dma_desc_num  = 8;
  cc.dma_frame_num = FRAMES_PER_BLOCK;
  if (!check(i2s_new_channel(&cc, NULL, &b.h), "i2s_new_channel")) return false;

  b.cfg.clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(CAPTURE_RATE_HZ);
  b.cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
  b.cfg.slot_cfg.bit_shift = false;
  b.cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  b.cfg.gpio_cfg.bclk = (gpio_num_t)b.bclk;
  b.cfg.gpio_cfg.ws   = (gpio_num_t)b.ws;
  b.cfg.gpio_cfg.dout = I2S_GPIO_UNUSED;
  b.cfg.gpio_cfg.din  = (gpio_num_t)b.din;
  b.cfg.gpio_cfg.invert_flags.mclk_inv = false;
  b.cfg.gpio_cfg.invert_flags.bclk_inv = false;
  b.cfg.gpio_cfg.invert_flags.ws_inv   = false;
  if (!check(i2s_channel_init_std_mode(b.h, &b.cfg), "i2s_channel_init_std_mode")) return false;
  b.bitShift = false;

  b.tsQ = xQueueCreate(16, sizeof(int64_t));
  i2s_event_callbacks_t cbs = {};
  cbs.on_recv       = onRecv;
  cbs.on_recv_q_ovf = onOvf;
  return check(i2s_channel_register_event_callback(b.h, &cbs, &b), "register_event_callback");
}

bool setBitShift(I2SBus& b, bool on) {
  b.cfg.slot_cfg.bit_shift = on;
  if (!check(i2s_channel_reconfig_std_slot(b.h, &b.cfg.slot_cfg), "reconfig_std_slot")) return false;
  b.bitShift = on;
  return true;
}

float measureMisaligned(I2SBus& b) {
  static int32_t tmp[FRAMES_PER_BLOCK * 2];
  uint32_t bad = 0, total = 0;
  if (!check(i2s_channel_enable(b.h), "i2s_channel_enable")) return 100.0f;
  for (int k = 0; k < 70; k++) {
    size_t got = 0;
    if (i2s_channel_read(b.h, tmp, sizeof(tmp), &got, 1000) != ESP_OK) continue;
    if (k < 30) continue;
    for (size_t i = 0; i < got / 4; i++) { if (tmp[i] & 0xFF) bad++; total++; }
  }
  check(i2s_channel_disable(b.h), "i2s_channel_disable");
  return total ? 100.0f * bad / total : 100.0f;
}

void alignBus(I2SBus& b) {
  float m0 = measureMisaligned(b);
  Serial.printf("%s alignment: bit_shift=%s -> %.1f%% misaligned\n", b.name, b.bitShift ? "true" : "false", m0);
  if (m0 > 1.0f) {
    bool first = b.bitShift;
    setBitShift(b, !first);
    float m1 = measureMisaligned(b);
    Serial.printf("%s alignment: bit_shift=%s -> %.1f%% misaligned\n", b.name, b.bitShift ? "true" : "false", m1);
    if (m1 >= m0) setBitShift(b, first);
    if ((m1 < m0 ? m1 : m0) > 1.0f) Serial.printf("WARNING: %s has no clean setting - check the mic wiring\n", b.name);
  }
}

// ============================ packets ============================
bool sendPacket(uint8_t* pkt, uint8_t type, int64_t t, uint16_t len) {
  PktHeader h;
  h.sync0 = PKT_SYNC0; h.sync1 = PKT_SYNC1; h.type = type; h.version = PKT_VERSION;
  h.t_us = t; h.len = len;
  size_t total = HDR_BYTES + len + 2;

  xSemaphoreTake(txMutex, portMAX_DELAY);
  h.seq = nextSeq;
  memcpy(pkt, &h, HDR_BYTES);
  uint16_t crc = crc16(pkt, HDR_BYTES + len);
  memcpy(pkt + HDR_BYTES + len, &crc, 2);
  bool ok = xRingbufferSend(ring, pkt, total, 0) == pdTRUE;
  if (ok) {
    nextSeq++;
    portENTER_CRITICAL(&mux);
    ringBytes += total;
    if (ringBytes > ringMaxBytes) ringMaxBytes = ringBytes;
    portEXIT_CRITICAL(&mux);
  } else {
    ringDrops++;
  }
  xSemaphoreGive(txMutex);
  return ok;
}

// ============================ audio task (core 1) ============================
void audioTask(void*) {
  static int32_t raw0[FRAMES_PER_BLOCK * 2];
  static int32_t raw1[FRAMES_PER_BLOCK * 2];
  static int16_t samples[OUT_FRAMES * 4];
  static uint8_t pkt[HDR_BYTES + AUDIO_PAYLOAD_BYTES + 2] __attribute__((aligned(4)));
  uint32_t outIndex = 0, block = 0, seenOvf0 = 0, seenOvf1 = 0;

  for (;;) {
    size_t g0 = 0, g1 = 0;
    esp_err_t e0 = i2s_channel_read(bus[0].h, raw0, sizeof(raw0), &g0, 1000);
    esp_err_t e1 = i2s_channel_read(bus[1].h, raw1, sizeof(raw1), &g1, 1000);
    int64_t t0 = 0, t1 = 0;
    if (xQueueReceive(bus[0].tsQ, &t0, 0) != pdTRUE) tsMissing++;
    if (xQueueReceive(bus[1].tsQ, &t1, 0) != pdTRUE) tsMissing++;
    if (e0 != ESP_OK || e1 != ESP_OK || g0 != sizeof(raw0) || g1 != sizeof(raw1)) { i2sReadErr++; continue; }
    audioBlocks++;

#if DECIM == 1
    for (int f = 0; f < FRAMES_PER_BLOCK; f++) {
      samples[4 * f + 0] = (int16_t)((raw0[2 * f]     >> 8) >> 8);   // 24-bit -> top 16 bits
      samples[4 * f + 1] = (int16_t)((raw0[2 * f + 1] >> 8) >> 8);
      samples[4 * f + 2] = (int16_t)((raw1[2 * f]     >> 8) >> 8);
      samples[4 * f + 3] = (int16_t)((raw1[2 * f + 1] >> 8) >> 8);
    }
#else
    const int H = FIR_TAPS - 1;
    for (int f = 0; f < FRAMES_PER_BLOCK; f++) {
      firHist[0][H + f] = (float)(raw0[2 * f]     >> 8);
      firHist[1][H + f] = (float)(raw0[2 * f + 1] >> 8);
      firHist[2][H + f] = (float)(raw1[2 * f]     >> 8);
      firHist[3][H + f] = (float)(raw1[2 * f + 1] >> 8);
    }
    for (int c = 0; c < 4; c++) {
      const float* x = firHist[c];
      for (int m = 0; m < OUT_FRAMES; m++) {
        int p = H + 2 * m + 1;
        float acc = 0;
        for (int j = 0; j < FIR_TAPS; j++) acc += firCoef[j] * x[p - j];
        int32_t v = (int32_t)lrintf(acc / 256.0f);
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        samples[4 * m + c] = (int16_t)v;
      }
      memmove(firHist[c], firHist[c] + FRAMES_PER_BLOCK, H * sizeof(float));
    }
#endif

    float bms[N_BANDS][4];
    bandsProcessBlock(raw0, raw1, FRAMES_PER_BLOCK, bms);   // runs every block so the filters are settled

    if (block++ < SETTLE_BLOCKS) continue;

    uint32_t first = outIndex;
    outIndex += OUT_FRAMES;

    int64_t sum[4] = {0, 0, 0, 0}, sq[4] = {0, 0, 0, 0};
    for (int f = 0; f < OUT_FRAMES; f++)
      for (int c = 0; c < 4; c++) { int16_t s = samples[4 * f + c]; sum[c] += s; sq[c] += (int32_t)s * s; }
    float rms[4];
    for (int c = 0; c < 4; c++) {
      float mean = (float)sum[c] / OUT_FRAMES;
      float var  = (float)sq[c] / OUT_FRAMES - mean * mean;
      rms[c] = var > 0 ? sqrtf(var) : 0;
    }

    int64_t d = t1 - t0;
    portENTER_CRITICAL(&mux);
    lastEndT = t0; lastEndIndex = outIndex;
    offSum += d; offCnt++;
    if (d < offMin) offMin = d;
    if (d > offMax) offMax = d;
    for (int c = 0; c < 4; c++) levelRms[c] = rms[c];
    for (int b = 0; b < N_BANDS; b++) for (int c = 0; c < 4; c++) bandDb[b][c] = 10.0f * log10f(bms[b][c] + 1e-3f);
    portEXIT_CRITICAL(&mux);

    uint8_t flags = 0;
    uint32_t o0 = bus[0].dmaOvf, o1 = bus[1].dmaOvf;
    if (o0 != seenOvf0) { flags |= 1; seenOvf0 = o0; }
    if (o1 != seenOvf1) { flags |= 2; seenOvf1 = o1; }

    AudioHdr ah = { first, OUT_FRAMES, 4, flags, t1 };
    memcpy(pkt + HDR_BYTES, &ah, sizeof(ah));
    memcpy(pkt + HDR_BYTES + sizeof(ah), samples, sizeof(samples));
    uint8_t mode = streamMode;
    if (mode != 1) sendPacket(pkt, PKT_AUDIO, t0, AUDIO_PAYLOAD_BYTES);
    if (mode != 0) {
      static uint8_t bpkt[HDR_BYTES + sizeof(BandsPayload) + 2] __attribute__((aligned(4)));
      BandsPayload bp;
      bp.sampleIndex = first; bp.frames = OUT_FRAMES; bp.nBands = N_BANDS; bp.flags = flags;
      for (int b = 0; b < N_BANDS; b++) for (int c = 0; c < 4; c++) bp.level_cdb[b][c] = msToCentiDb(bms[b][c]);
      memcpy(bpkt + HDR_BYTES, &bp, sizeof(bp));
      sendPacket(bpkt, PKT_BANDS, t0, sizeof(bp));
    }

    if (outMode == 'p') {
      Preview pv;
      for (int c = 0; c < 4; c++) pv.rms[c] = rms[c];
      xQueueSend(previewQ, &pv, 0);
    }
  }
}

// ============================ IMUs ============================
#if ENABLE_IMU
const uint8_t IMU_ADDR[2] = {0x68, 0x69};
const char*   IMU_NAME[2] = {"L", "R"};
TaskHandle_t  imuTaskHandle = nullptr;
esp_timer_handle_t imuTimer = nullptr;

static int16_t lastTemp[2]   = {0, 0};
static bool    haveTemp[2]   = {false, false};
static uint8_t consecFail[2] = {0, 0};

bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// BEGIN IMU_VALIDATE  (this block is also compiled by the host-side test; keep it dependency-free)
// b = the 14 bytes read from register 0x3B: ax ay az temp gx gy gz (big-endian words).
// Returns true when the read looks corrupt even though the I2C transaction "succeeded".
static inline bool imuLooksCorrupt(const uint8_t* b, bool haveT, int16_t prevT) {
  // 1) The whole gyro block (bytes 8..13) is 0xFF: the sensor stopped driving SDA mid-transfer.
  //    Three gyro axes all exactly -1 never happens in real data (a gyro always has some bias/noise).
  bool gyroFF = true;
  for (int i = 8; i < 14; i++) if (b[i] != 0xFF) { gyroFF = false; break; }
  if (gyroFF) return true;
  // 2) The temperature word jumped implausibly since the last good sample.
  if (haveT) {
    int16_t t = (int16_t)(((uint16_t)b[6] << 8) | b[7]);
    int32_t d = (int32_t)t - (int32_t)prevT;
    if (d < 0) d = -d;
    if (d > IMU_TEMP_JUMP_MAX) return true;
  }
  return false;
}
// END IMU_VALIDATE

// Frees a slave that is holding SDA low (9 clock pulses + STOP), then restarts the Wire driver.
void i2cBusRecover() {
  Wire.end();
  pinMode(I2C_SDA, INPUT_PULLUP);
  pinMode(I2C_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SCL, HIGH);
  for (int k = 0; k < 9; k++) {
    digitalWrite(I2C_SCL, LOW);  delayMicroseconds(5);
    digitalWrite(I2C_SCL, HIGH); delayMicroseconds(5);
  }
  pinMode(I2C_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SDA, LOW);  delayMicroseconds(5);
  digitalWrite(I2C_SCL, HIGH); delayMicroseconds(5);
  digitalWrite(I2C_SDA, HIGH); delayMicroseconds(5);
  Wire.begin(I2C_SDA, I2C_SCL, I2C_FREQ_HZ);
  Wire.setTimeOut(5);
  imuBusResets++;
}

bool initImu(int i) {
  uint8_t a = IMU_ADDR[i], who = 0;
  if (!readRegs(a, 0x75, &who, 1)) { Serial.printf("IMU-%s (0x%02X): NO RESPONSE\n", IMU_NAME[i], a); return false; }
  imuWho[i] = who;
  bool ok = writeReg(a, 0x6B, 0x80); delay(100);   // reset
  ok &= writeReg(a, 0x6B, 0x01); delay(10);        // wake, clock = gyro PLL
  ok &= writeReg(a, 0x1A, 0x03);                   // gyro/temp low-pass ~41 Hz
  ok &= writeReg(a, 0x19, 0x00);                   // internal rate 1 kHz (we read at 100 Hz: never stale)
  ok &= writeReg(a, 0x1B, 0x08);                   // gyro +-500 dps  (65.5 counts per dps)
  ok &= writeReg(a, 0x1C, 0x08);                   // accel +-4 g     (8192 counts per g)
  Serial.printf("IMU-%s (0x%02X): WHO_AM_I=0x%02X (0x68 MPU-6050, 0x70 MPU-6500, 0x71 MPU-9250), config %s\n",
                IMU_NAME[i], a, who, ok ? "OK" : "FAILED");
  return ok;
}

// One validated read. Returns quality: 0 valid, 1 I2C failure, 2 corrupt. 'tries' counts retries used.
uint8_t readImuValidated(int i, int16_t r[7], uint8_t& tries) {
  uint8_t buf[14];
  uint8_t q = 1;
  for (uint8_t attempt = 0; attempt <= IMU_RETRIES; attempt++) {
    if (attempt) { tries++; imuRetryCount++; delayMicroseconds(300); }
    if (!readRegs(IMU_ADDR[i], 0x3B, buf, 14)) { q = 1; continue; }
    if (imuLooksCorrupt(buf, haveTemp[i], lastTemp[i])) { q = 2; continue; }
    q = 0;
    break;
  }
  if (q == 0) {
    for (int k = 0; k < 7; k++) r[k] = (int16_t)((buf[2 * k] << 8) | buf[2 * k + 1]);
    lastTemp[i] = r[3]; haveTemp[i] = true; consecFail[i] = 0;
  } else {
    for (int k = 0; k < 7; k++) r[k] = 0;
    if (q == 1) i2cErr[i]++; else imuCorrupt[i]++;
    if (consecFail[i] < 255) consecFail[i]++;
  }
  return q;
}

// EEG sync: pseudo-random bit for block k (lowbias32 hash). sync_check/align scripts use the same formula.
static inline uint8_t syncBit(uint32_t k) {
  uint32_t x = k + 0x9E3779B9u;
  x ^= x >> 16; x *= 0x7FEB352Du;
  x ^= x >> 15; x *= 0x846CA68Bu;
  x ^= x >> 16;
  return (uint8_t)(x & 1u);
}

void onImuTimer(void*) { xTaskNotifyGive(imuTaskHandle); }

void imuTask(void*) {
  static uint8_t pkt[HDR_BYTES + sizeof(ImuPayload) + 2] __attribute__((aligned(4)));
  uint32_t idx = 0;
  for (;;) {
    uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (n > 1) imuMissed += n - 1;
    digitalWrite(SYNC_PIN, syncBit(idx / SYNC_BLOCK_IMU) ? HIGH : LOW);
    int64_t t = esp_timer_get_time();   // timestamp immediately after updating the EEG sync output
    ImuPayload p = {};
    uint8_t tries = 0, q[2];
    for (int i = 0; i < 2; i++) {
      int16_t r[7];
      q[i] = readImuValidated(i, r, tries);
      if (q[i] == 0) p.ok |= (1 << i);
      memcpy(p.raw[i], r, sizeof(r));
    }
    p.qL = q[0]; p.qR = q[1]; p.retries = tries;
    int64_t le; uint32_t li;
    portENTER_CRITICAL(&mux); le = lastEndT; li = lastEndIndex; portEXIT_CRITICAL(&mux);
    p.imuIndex = idx++;
    p.audioSampleAtRead = (le == 0) ? 0 : (uint32_t)((int64_t)li - 1 + ((t - le) * STREAM_RATE_HZ) / 1000000);
    p.accelFsG = 4; p.gyroFsDps = 500;
    memcpy(pkt + HDR_BYTES, &p, sizeof(p));
    sendPacket(pkt, PKT_IMU, t, sizeof(p));
    imuSamples++;
    if (consecFail[0] >= IMU_FAILS_BEFORE_RECOVERY || consecFail[1] >= IMU_FAILS_BEFORE_RECOVERY) {
      i2cBusRecover();
      consecFail[0] = consecFail[1] = 0;
    }
  }
}
#endif

// ============================ writer task (core 0): ring buffer -> UDP ============================
static uint8_t  dgram[DGRAM_MAX];
static size_t   dlen = 0;
static uint16_t dPkts = 0;

// When Wi-Fi is briefly busy (hotspot stall), sending fails because the Wi-Fi transmit
// queue is full. Instead of dropping the data, keep retrying for up to SEND_RETRY_MS:
// meanwhile new packets wait in the RAM ring buffer, which absorbs the stall.
#define SEND_RETRY_MS  300

void flushDatagram() {
  if (!dlen) return;
  bool tgt; IPAddress ip; uint16_t port;
  portENTER_CRITICAL(&mux); tgt = haveTarget; ip = targetIP; port = targetPort; portEXIT_CRITICAL(&mux);
  if (tgt && WiFi.status() == WL_CONNECTED) {
    bool ok = false;
    uint32_t t0 = millis();
    while (true) {
      if (udpTx.beginPacket(ip, port)) {
        udpTx.write(dgram, dlen);
        ok = udpTx.endPacket();
      }
      if (ok) break;
      udpSendErr++;                                    // counts busy retries (diagnostic)
      if (millis() - t0 > SEND_RETRY_MS || WiFi.status() != WL_CONNECTED) break;
      vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (ok) udpDatagrams++;
    else wifiDrops += dPkts;           // gave up after SEND_RETRY_MS
  } else {
    wifiDrops += dPkts;                // no Wi-Fi or no logger address yet
  }
  dlen = 0;
  dPkts = 0;
}

void writerTask(void*) {
  uint32_t expected = 0;
  bool have = false;
  for (;;) {
    size_t sz = 0;
    uint8_t* item = (uint8_t*)xRingbufferReceive(ring, &sz, pdMS_TO_TICKS(100));
    while (item) {
      uint32_t seq; memcpy(&seq, item + 4, 4);
      if (have && seq != expected) seqGaps += (seq - expected);
      expected = seq + 1; have = true;
      uint16_t c; memcpy(&c, item + sz - 2, 2);
      if (crc16(item, sz - 2) != c) crcErrors++;

      if (dlen + sz > DGRAM_MAX) flushDatagram();
      memcpy(dgram + dlen, item, sz);
      dlen += sz;
      dPkts++;
      bytesOut += sz;
      packetsOut++;
      vRingbufferReturnItem(ring, item);
      portENTER_CRITICAL(&mux);
      ringBytes -= (ringBytes >= sz) ? sz : ringBytes;
      portEXIT_CRITICAL(&mux);

      item = (uint8_t*)xRingbufferReceive(ring, &sz, 0);   // more already waiting?
    }
    flushDatagram();
  }
}

// ============================ HELLO / STOP from the logger ============================
void handleCommands() {
  int n = udpCmd.parsePacket();
  if (n <= 0) return;
  char buf[64];
  int len = udpCmd.read(buf, sizeof(buf) - 1);
  if (len <= 0) return;
  buf[len] = 0;
  IPAddress from = udpCmd.remoteIP();
  uint16_t fromPort = udpCmd.remotePort();

  if (strncmp(buf, "HELLO", 5) == 0) {
    int p = atoi(buf + 5);
    if (p <= 0 || p > 65535) p = PC_UDP_PORT;
    bool changed;
    portENTER_CRITICAL(&mux);
    changed = !haveTarget || !(targetIP == from) || targetPort != p;
    targetIP = from; targetPort = (uint16_t)p; haveTarget = true;
    portEXIT_CRITICAL(&mux);
    lastHelloMs = millis(); helloSeen = true;
    if (changed) Serial.printf("Logger found at %s - streaming to port %d\n", from.toString().c_str(), p);
    udpCmd.beginPacket(from, fromPort);
    udpCmd.printf("HI %s", FW_VERSION);
    udpCmd.endPacket();
  } else if (strncmp(buf, "MODE", 4) == 0) {
    const char* w = buf + 4;
    while (*w == ' ') w++;
    int m = -1;
    if (strncasecmp(w, "RAW", 3) == 0) m = 0;
    else if (strncasecmp(w, "BANDS", 5) == 0) m = 1;
    else if (strncasecmp(w, "BOTH", 4) == 0) m = 2;
    if (m >= 0) {
      if (m != streamMode) Serial.printf("Stream mode -> %s\n", m == 0 ? "RAW" : (m == 1 ? "BANDS" : "BOTH"));
      streamMode = (uint8_t)m;
    }
    udpCmd.beginPacket(from, fromPort);
    udpCmd.printf("OK MODE %d", (int)streamMode);
    udpCmd.endPacket();
  } else if (strncmp(buf, "STOP", 4) == 0) {
    portENTER_CRITICAL(&mux); haveTarget = false; portEXIT_CRITICAL(&mux);
    helloSeen = false;
    Serial.println("Logger sent STOP - streaming paused until the next HELLO");
  }
}

// ============================ status LED + Wi-Fi watchdog ============================
// Startup error: blink 3 quick flashes, pause, forever (no Serial Monitor needed to notice).
void haltWithError(const char *msg) {
  Serial.println(msg);
  pinMode(STATUS_LED_PIN, OUTPUT);
  while (true) {
    for (int i = 0; i < 3; i++) { digitalWrite(STATUS_LED_PIN, HIGH); delay(120); digitalWrite(STATUS_LED_PIN, LOW); delay(120); }
    delay(900);
  }
}

void updateStatusLed() {
  uint32_t now = millis();
  bool on;
  if (WiFi.status() != WL_CONNECTED)                        on = (now / 100) % 2;   // fast blink
  else if (helloSeen && now - lastHelloMs < HELLO_TIMEOUT_MS) on = true;          // steady
  else                                                      on = (now / 500) % 2;   // slow blink
  digitalWrite(STATUS_LED_PIN, on ? HIGH : LOW);
}

// Keeps Wi-Fi alive without USB: re-joins if the hotspot was off at power-up or dropped,
// and turns Wi-Fi power-save off every time a connection is (re)made.
void wifiWatchdog() {
  static bool wasUp = false;
  static uint32_t lastTry = 0;
  bool up = WiFi.status() == WL_CONNECTED;
  if (up && !wasUp) {
    WiFi.setSleep(false);
    Serial.printf("Wi-Fi connected. ESP32 IP = %s   signal = %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  }
  if (!up && wasUp) { Serial.println("Wi-Fi lost - retrying"); lastTry = millis(); }
  if (!up && millis() - lastTry > WIFI_RETRY_MS) {
    lastTry = millis();
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
  wasUp = up;
}

// ============================ setup ============================
uint32_t prevMs = 0, pBlocks = 0, pIsr0 = 0, pIsr1 = 0, pImu = 0, pPk = 0, pBy = 0;
uint32_t pDgram = 0, pSendErr = 0, pWifiDrops = 0, pImuBad = 0;
bool     haveStartOffset = false;
double   startOffset = 0;

void setup() {
  pinMode(SYNC_PIN, OUTPUT);
  digitalWrite(SYNC_PIN, LOW);
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);
  Serial.begin(SERIAL_BAUD);
  delay(1000);
  Serial.println();
  Serial.println("=== Wi-Fi streaming firmware (" FW_VERSION ") ===");
  Serial.printf("Capture %d Hz, stream %d Hz x 4 ch. IMU %s.\n",
                CAPTURE_RATE_HZ, STREAM_RATE_HZ, ENABLE_IMU ? "ENABLED" : "disabled");

  crcInit();
  firInit();
  bandsInit((float)CAPTURE_RATE_HZ);
  txMutex  = xSemaphoreCreateMutex();
  previewQ = xQueueCreate(32, sizeof(Preview));

  // ---- Wi-Fi: join the PC's Mobile Hotspot ----
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("Connecting to Wi-Fi \"%s\"", WIFI_SSID);
  uint32_t tw = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - tw < 20000) {
    for (int i = 0; i < 5; i++) { digitalWrite(STATUS_LED_PIN, (i % 2) ? LOW : HIGH); delay(100); }
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WARNING: Wi-Fi not connected yet (still trying in the background).");
    Serial.println("  Check: hotspot ON, 2.4 GHz band, name/password exactly right.");
  }
  udpCmd.begin(CMD_UDP_PORT);

  // ---- RAM ring buffer: largest size that still leaves HEAP_RESERVE free ----
  for (uint32_t sz : RING_TRY_BYTES) {
    if (ESP.getMaxAllocHeap() < sz || ESP.getFreeHeap() < sz + HEAP_RESERVE) continue;
    ring = xRingbufferCreate(sz, RINGBUF_TYPE_NOSPLIT);
    if (ring) { ringSize = sz; break; }
  }
  if (!ring || !txMutex || !previewQ) haltWithError("ERROR: out of memory. Stopping.");
  Serial.printf("Ring buffer %lu KB (~%.1f s of stream). Free heap now %lu KB.\n",
                (unsigned long)(ringSize / 1024), ringSize / (STREAM_RATE_HZ * 8.0 * 1.04),
                (unsigned long)(ESP.getFreeHeap() / 1024));

  IPAddress pc;
  if (strlen(PC_IP) > 0 && pc.fromString(PC_IP)) {
    targetIP = pc; targetPort = PC_UDP_PORT; haveTarget = true;
    Serial.printf("Streaming to PC %s:%d (from PC_IP setting)\n", PC_IP, PC_UDP_PORT);
  } else {
    Serial.println("No PC_IP set - waiting for HELLO from sensor_tool.py record");
  }

#if ENABLE_IMU
  Wire.begin(I2C_SDA, I2C_SCL, I2C_FREQ_HZ);
  Wire.setTimeOut(5);
  initImu(0);
  initImu(1);
#endif

  for (int i = 0; i < 2; i++) {
    if (!initBus(bus[i])) { Serial.printf("%s setup FAILED. ", bus[i].name); haltWithError("Stopping."); }
  }
  alignBus(bus[0]);
  alignBus(bus[1]);

  xQueueReset(bus[0].tsQ); xQueueReset(bus[1].tsQ);
  bus[0].dmaOvf = bus[1].dmaOvf = 0;
  bus[0].isrBlocks = bus[1].isrBlocks = 0;
  i2s_channel_enable(bus[0].h);
  i2s_channel_enable(bus[1].h);
  xTaskCreatePinnedToCore(audioTask, "audio", 6144, nullptr, 10, nullptr, 1);   // core 1
  xTaskCreatePinnedToCore(writerTask, "writer", 6144, nullptr, 3, nullptr, 0);  // core 0

#if ENABLE_IMU
  xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, 5, &imuTaskHandle, 0);
  esp_timer_create_args_t args = {};
  args.callback = &onImuTimer;
  args.name = "imuTimer";
  esp_timer_create(&args, &imuTimer);
  esp_timer_start_periodic(imuTimer, 1000000ULL / IMU_RATE_HZ);
#endif

  Serial.printf("Stream mode: %s (the PC tool can change it: sensor_tool.py record --mode raw|bands|both)\n",
                streamMode == 0 ? "RAW" : (streamMode == 1 ? "BANDS" : "BOTH"));
  Serial.println("Running. Commands: s=stats  p=preview  q=quiet");
  prevMs = millis();
}

// ============================ loop ============================
void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 's' || c == 'p' || c == 'q') outMode = c;
  }
  handleCommands();
  wifiWatchdog();
  updateStatusLed();

  if (outMode == 'p') {
    Preview pv;
    while (xQueueReceive(previewQ, &pv, 0) == pdTRUE)
      Serial.printf("Mic1:%.1f,Mic2:%.1f,Mic3:%.1f,Mic4:%.1f\n", pv.rms[0], pv.rms[1], pv.rms[2], pv.rms[3]);
  } else {
    xQueueReset(previewQ);
  }

  if (millis() - prevMs >= 1000) {
    uint32_t nowMs = millis();
    float secs = (nowMs - prevMs) / 1000.0f;
    prevMs = nowMs;

    int64_t sum, mn, mx; uint32_t cnt, rMax; float lv[4];
    bool tgt; IPAddress tip; uint16_t tport;
    portENTER_CRITICAL(&mux);
    sum = offSum; cnt = offCnt; mn = offMin; mx = offMax;
    offSum = 0; offCnt = 0; offMin = INT64_MAX; offMax = INT64_MIN;
    for (int c = 0; c < 4; c++) lv[c] = levelRms[c];
    rMax = ringMaxBytes;
    tgt = haveTarget; tip = targetIP; tport = targetPort;
    portEXIT_CRITICAL(&mux);
    double off = cnt ? (double)sum / cnt : 0;
    if (cnt && !haveStartOffset) { startOffset = off; haveStartOffset = true; }

    uint32_t blocks = audioBlocks, isr0 = bus[0].isrBlocks, isr1 = bus[1].isrBlocks;
    uint32_t imuN = imuSamples, pk = packetsOut, by = bytesOut;
    uint32_t dg = udpDatagrams, se = udpSendErr, wd = wifiDrops;
    uint32_t imuBad = i2cErr[0] + i2cErr[1] + imuCorrupt[0] + imuCorrupt[1];
    float isr0Hz = (isr0 - pIsr0) * FRAMES_PER_BLOCK / secs;
    float isr1Hz = (isr1 - pIsr1) * FRAMES_PER_BLOCK / secs;
    float imuHz  = (imuN - pImu) / secs;
    float pkS    = (pk - pPk) / secs;
    float kbS    = (by - pBy) / secs / 1000.0f;
    float dgS    = (dg - pDgram) / secs;
    uint32_t dSe = se - pSendErr, dWd = wd - pWifiDrops, dImuBad = imuBad - pImuBad;
    pBlocks = blocks; pIsr0 = isr0; pIsr1 = isr1; pImu = imuN; pPk = pk; pBy = by;
    pDgram = dg; pSendErr = se; pWifiDrops = wd; pImuBad = imuBad;
    bool wifiUp = WiFi.status() == WL_CONNECTED;
    int32_t rssi = wifiUp ? WiFi.RSSI() : 0;

    static uint8_t spkt[HDR_BYTES + sizeof(StatusPayload) + 2] __attribute__((aligned(4)));
    StatusPayload sp;
    sp.uptime_ms = nowMs;
    sp.audioBlocks = blocks; sp.isrBlocks0 = isr0; sp.isrBlocks1 = isr1;
    sp.dmaOvf0 = bus[0].dmaOvf; sp.dmaOvf1 = bus[1].dmaOvf;
    sp.i2sReadErr = i2sReadErr; sp.tsMissing = tsMissing;
    sp.imuSamples = imuN; sp.imuMissed = imuMissed; sp.i2cErrL = i2cErr[0]; sp.i2cErrR = i2cErr[1];
    sp.ringDrops = ringDrops; sp.ringMaxBytes = rMax;
    sp.offsetUs_x10 = (int32_t)lround(off * 10.0);
    sp.udpDatagrams = dg; sp.udpSendErr = se; sp.wifiDrops = wd; sp.rssi = rssi;
    sp.imuCorruptL = imuCorrupt[0]; sp.imuCorruptR = imuCorrupt[1];
    sp.imuRetries = imuRetryCount; sp.imuBusResets = imuBusResets;
    memcpy(spkt + HDR_BYTES, &sp, sizeof(sp));
    sendPacket(spkt, PKT_STATUS, esp_timer_get_time(), sizeof(sp));

    static uint8_t ipkt[HDR_BYTES + sizeof(InfoPayload) + 2] __attribute__((aligned(4)));
    InfoPayload ip = {};
    ip.streamRate = STREAM_RATE_HZ; ip.captureRate = CAPTURE_RATE_HZ; ip.channels = 4;
    ip.imuEnabled = ENABLE_IMU; ip.bitShift0 = bus[0].bitShift; ip.bitShift1 = bus[1].bitShift;
    ip.firTaps = (DECIM == 1) ? 0 : FIR_TAPS; ip.framesPerPacket = OUT_FRAMES; ip.baud = 0;
    strncpy(ip.fw, FW_VERSION, sizeof(ip.fw));
    ip.whoamiL = imuWho[0]; ip.whoamiR = imuWho[1]; ip.sda = I2C_SDA; ip.scl = I2C_SCL;
    ip.mode = streamMode; ip.nBands = N_BANDS;
    memcpy(ipkt + HDR_BYTES, &ip, sizeof(ip));
    sendPacket(ipkt, PKT_INFO, esp_timer_get_time(), sizeof(ip));

    if (outMode == 's') {
      bool okAudio = fabsf(isr0Hz - CAPTURE_RATE_HZ) < 160 && fabsf(isr1Hz - CAPTURE_RATE_HZ) < 160 &&
                     bus[0].dmaOvf == 0 && bus[1].dmaOvf == 0 && i2sReadErr == 0 && tsMissing == 0;
      bool okImu   = !ENABLE_IMU || (fabsf(imuHz - IMU_RATE_HZ) < 2 && dImuBad == 0);
      bool okPipe  = ringDrops == 0 && seqGaps == 0 && crcErrors == 0;
      bool okWifi  = wifiUp && tgt && dWd == 0;

      Serial.printf("--- t=%lu s ---\n", (unsigned long)(nowMs / 1000));
      Serial.printf("audio : I2S0 %.0f Hz  I2S1 %.0f Hz (capture), stream %d Hz | DMAovf %lu/%lu  readErr %lu  tsMissing %lu\n",
                    isr0Hz, isr1Hz, STREAM_RATE_HZ, (unsigned long)bus[0].dmaOvf, (unsigned long)bus[1].dmaOvf,
                    (unsigned long)i2sReadErr, (unsigned long)tsMissing);
      Serial.printf("offset: I2S1-I2S0 = %+.1f us (min %+lld, max %+lld) | drift %+.1f us\n",
                    off, cnt ? mn : 0, cnt ? mx : 0, off - startOffset);
#if ENABLE_IMU
      Serial.printf("imu   : %.0f Hz | i2cErr L/R %lu/%lu  corrupt L/R %lu/%lu  retries %lu  busResets %lu  missed %lu (bad this second: %lu)\n",
                    imuHz, (unsigned long)i2cErr[0], (unsigned long)i2cErr[1],
                    (unsigned long)imuCorrupt[0], (unsigned long)imuCorrupt[1],
                    (unsigned long)imuRetryCount, (unsigned long)imuBusResets, (unsigned long)imuMissed,
                    (unsigned long)dImuBad);
#endif
      if (wifiUp)
        Serial.printf("wifi  : connected, ESP32 %s, signal %d dBm | to %s | %.0f datagrams/s  busyRetries %lu  lost %lu (this second: %lu retries, %lu lost)\n",
                      WiFi.localIP().toString().c_str(), rssi,
                      tgt ? (tip.toString() + ":" + String(tport)).c_str() : "nobody (no PC_IP, no HELLO)",
                      dgS, (unsigned long)se, (unsigned long)wd, (unsigned long)dSe, (unsigned long)dWd);
      else
        Serial.printf("wifi  : NOT CONNECTED to \"%s\" | drops %lu\n", WIFI_SSID, (unsigned long)wd);
      Serial.printf("stream: %.1f pkt/s  %.1f kB/s  ringDrops %lu  ringMax %lu B (%.0f%%)  seqGaps %lu  crcErr %lu\n",
                    pkS, kbS, (unsigned long)ringDrops, (unsigned long)rMax, 100.0f * rMax / ringSize,
                    (unsigned long)seqGaps, (unsigned long)crcErrors);
      Serial.printf("levels: Mic1 %.1f  Mic2 %.1f  Mic3 %.1f  Mic4 %.1f dBFS\n",
                    20 * log10f(fmaxf(lv[0], 0.5f) / 32768.0f), 20 * log10f(fmaxf(lv[1], 0.5f) / 32768.0f),
                    20 * log10f(fmaxf(lv[2], 0.5f) / 32768.0f), 20 * log10f(fmaxf(lv[3], 0.5f) / 32768.0f));
      float bd[N_BANDS][4];
      portENTER_CRITICAL(&mux);
      for (int b = 0; b < N_BANDS; b++) for (int c = 0; c < 4; c++) bd[b][c] = bandDb[b][c];
      portEXIT_CRITICAL(&mux);
      Serial.printf("bands : 100-500 Hz  M1 %.1f M2 %.1f M3 %.1f M4 %.1f | 500-4000 Hz  M1 %.1f M2 %.1f M3 %.1f M4 %.1f (dB re LSB^2) | mode %s\n",
                    bd[0][0], bd[0][1], bd[0][2], bd[0][3], bd[1][0], bd[1][1], bd[1][2], bd[1][3],
                    streamMode == 0 ? "RAW" : (streamMode == 1 ? "BANDS" : "BOTH"));
      Serial.printf("result: %s%s%s%s%s\n",
                    (okAudio && okImu && okPipe && okWifi) ? "OK" : "PROBLEM:",
                    okAudio ? "" : " audio", okImu ? "" : " imu", okPipe ? "" : " pipeline", okWifi ? "" : " wifi");
    }
  }
  delay(1);
}
