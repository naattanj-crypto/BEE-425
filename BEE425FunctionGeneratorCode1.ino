/*
  BEE 425 Function Generator - Bench Test Firmware
  Hardware: ESP32 (30-pin) + HiLetgo 2.42" 128x64 I2C OLED (SSD1309) + AD9833 + EC11 Encoder
  Display Wiring: SDA -> GPIO 21, SCL -> GPIO 22, RES -> GPIO 17 (TX2), VCC -> 3.3V, GND -> GND
  Configured for external 10k pull-up resistors to 3.3V on D32, D33, and D27
  DC Offset Output: GPIO 26 (DAC2) -> 0V..3.3V (1.66V zero-center) -> Summing Amp (-5V..+5V)
  Amplitude Sense:  GPIO 34 (ADC1_CH6) -> Attenuated AD9833 signal before 8x gain stage
  Op-Amp Rails:     +/-9V -> Clamps displayed output Vpp at MAX_OUT_VPP (15.0 Vpp)
*/

#include <SPI.h>
#include <Wire.h>
#include <U8g2lib.h>

// ---------------- Pin Definitions ----------------
const int PIN_SPI_SCK    = 18;
const int PIN_SPI_MOSI   = 23;
const int PIN_SPI_MISO   = 19;   // Dummy pin for SPI.begin()
const int PIN_AD_FSYNC   = 16;   // Marked "RX2" on 30-pin ESP32
const int PIN_I2C_SDA    = 21;   // D21
const int PIN_I2C_SCL    = 22;   // D22
const int PIN_OLED_RST   = 17;   // Marked "TX2" on 30-pin ESP32 -> Connect to OLED RES pin
const int PIN_ENC_A      = 32;   // D32 (external 10k pull-up to 3.3V)
const int PIN_ENC_B      = 33;   // D33 (external 10k pull-up to 3.3V)
const int PIN_ENC_SW     = 27;   // D27 (external 10k pull-up to 3.3V)
const int PIN_OFFSET_DAC = 26;   // D26 (DAC2) -> Connect to Summing Amp Offset Input
const int PIN_VOUT_ADC   = 34;   // D34 (ADC1_CH6) -> Connect to attenuated signal before 8x gain

// ---------------- SSD1309 Display Setup ----------------
// Full-framebuffer hardware I2C constructor for 128x64 SSD1309
U8G2_SSD1309_128X64_NONAME2_F_HW_I2C oled(U8G2_R0, /* reset=*/ PIN_OLED_RST, /* clock=*/ PIN_I2C_SCL, /* data=*/ PIN_I2C_SDA);

// ---------------- Amplifier & Offset Config ----------------
const float OUTPUT_STAGE_GAIN = 8.0f;   // Fixed gain of final op-amp stage
const float MAX_OUT_VPP       = 15.0f;  // +/-9V rail saturation limit (~ +/-7.5V = 15.0 Vpp; adjust to 17.5f if rail-to-rail)

// Set to true if your summing amplifier is an inverting summer
const bool INVERT_OFFSET_POLARITY = false;

// ---------------- AD9833 Registers & Config ----------------
const uint32_t AD_MCLK = 25000000UL;              // 25 MHz module crystal
SPISettings adSpi(1000000, MSBFIRST, SPI_MODE2);  // Mode 2: CPOL=1, CPHA=0

const uint16_t AD_B28      = 0x2000;
const uint16_t AD_RESET    = 0x0100;
const uint16_t AD_OPBITEN  = 0x0020;  // Square wave output
const uint16_t AD_DIV2     = 0x0008;  // Square wave full frequency
const uint16_t AD_MODE_TRI = 0x0002;  // Triangle output
const uint16_t AD_FREQ0    = 0x4000;
const uint16_t AD_PHASE0   = 0xC000;

enum Wave { SINE = 0, TRIANGLE = 1, SQUARE = 2 };
const char* waveName[] = { "SINE", "TRIANGLE", "SQUARE" };
const uint16_t waveBits[] = { 0x0000, AD_MODE_TRI, AD_OPBITEN | AD_DIV2 };

volatile Wave activeWave = SINE;

// ---------------- Application State ----------------
enum EditTarget { EDIT_FREQ = 0, EDIT_OFFSET = 1 };
EditTarget editTarget = EDIT_FREQ;

bool oledOk = false;
const float freqSteps[] = { 10, 20, 50, 100, 200, 500, 1000, 2000, 5000,
                            10000, 20000, 50000, 100000 };
const int NUM_STEPS = sizeof(freqSteps) / sizeof(freqSteps[0]);
int freqIndex = 6;      // Default to 1 kHz
int32_t lastClicks = 0;

void adWrite(uint16_t word) {
  SPI.beginTransaction(adSpi);
  digitalWrite(PIN_AD_FSYNC, LOW);
  SPI.transfer16(word);
  digitalWrite(PIN_AD_FSYNC, HIGH);
  SPI.endTransaction();
}

uint32_t adFreqWord(float hz) {
  return (uint32_t)((double)hz * 268435456.0 / AD_MCLK + 0.5);
}

void adSetFrequency(float hz) {
  uint32_t w = adFreqWord(hz);
  adWrite(AD_B28 | waveBits[activeWave]);               // Reassert control state
  adWrite(AD_FREQ0 | (uint16_t)(w & 0x3FFF));          // Lower 14 bits
  adWrite(AD_FREQ0 | (uint16_t)((w >> 14) & 0x3FFF));  // Upper 14 bits
}

void updateAdcAttenuation(Wave w) {
  if (w == SQUARE) {
    analogSetPinAttenuation(PIN_VOUT_ADC, ADC_11db);
  } else {
    analogSetPinAttenuation(PIN_VOUT_ADC, ADC_0db);
  }
}

void adSetWave(Wave w) {
  activeWave = w;
  updateAdcAttenuation(w);
  adWrite(AD_B28 | waveBits[activeWave]);
}

void adInit(float hz, Wave w) {
  activeWave = w;
  updateAdcAttenuation(w);
  adWrite(AD_B28 | AD_RESET);
  adSetFrequency(hz);
  adWrite(AD_PHASE0);
  adWrite(AD_B28 | waveBits[activeWave]);
}

// ---------------- DC Offset DAC Control ----------------
// Offset steps in tenths of a volt: -50 (-5.0V) to +50 (+5.0V), step = 2 (0.2V)
int offsetTenths = 0;  // 0 = 0.0V output offset (1.66V DAC center)
uint8_t lastDacCode = 128;

void updateOffsetDac() {
  int mappedOffset = INVERT_OFFSET_POLARITY ? -offsetTenths : offsetTenths;
  int code;
  if (mappedOffset >= 0) {
    code = 128 + (int)round((mappedOffset / 50.0) * 127.0);
  } else {
    code = 128 + (int)round((mappedOffset / 50.0) * 128.0);
  }
  lastDacCode = (uint8_t)constrain(code, 0, 255);
  dacWrite(PIN_OFFSET_DAC, lastDacCode);
}

// ---------------- Amplitude Measurement ----------------
uint32_t lastVpp_mV = 0;

uint32_t measureVpp_mV() {
  const int N = 128;
  uint16_t samples[N];

  float hz = freqSteps[freqIndex];
  uint32_t targetWindowUs = (hz < 500.0f) ? (uint32_t)(1500000.0f / hz) : 0;
  uint32_t stepDelayUs = (targetWindowUs > 0) ? (targetWindowUs / N) : 0;

  for (int i = 0; i < N; i++) {
    samples[i] = (uint16_t)analogReadMilliVolts(PIN_VOUT_ADC);
    if (stepDelayUs > 16) {
      delayMicroseconds(stepDelayUs);
    } else {
      delayMicroseconds((esp_random() & 0x0F) + 1); // 1 to 16 us jitter
    }
  }

  // Insertion sort (fast for N = 128)
  for (int i = 1; i < N; i++) {
    uint16_t key = samples[i];
    int j = i - 1;
    while (j >= 0 && samples[j] > key) {
      samples[j + 1] = samples[j];
      j--;
    }
    samples[j + 1] = key;
  }

  // Use 3rd-lowest and 3rd-highest samples to ignore EMI/ADC spikes
  uint32_t vMin = samples[2];
  uint32_t vMax = samples[N - 3];

  return (vMax > vMin) ? (vMax - vMin) : 0;
}

// ---------------- Quadrature Decoder ----------------
const int COUNTS_PER_CLICK = 4;
volatile int32_t encCount = 0;
volatile uint8_t encState = 0;

void IRAM_ATTR encISR() {
  static const int8_t table[16] = { 0, -1, 1, 0,  1, 0, 0, -1,  -1, 0, 0, 1,  0, 1, -1, 0 };
  encState = (uint8_t)((encState << 2) | (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B));
  encCount -= table[encState & 0x0F];  // Flipped from += to -= to reverse rotation direction
}

String freqText(float hz) {
  if (hz >= 1000) return String(hz / 1000.0, (hz >= 10000) ? 0 : 1) + " kHz";
  return String((int)hz) + " Hz";
}

// Draws a 14x8 mini waveform icon in the top-left header
void drawWaveIcon(int x, int y, Wave w) {
  if (w == SINE) {
    oled.drawLine(x,     y + 4, x + 2, y + 1);
    oled.drawLine(x + 2, y + 1, x + 4, y + 1);
    oled.drawLine(x + 4, y + 1, x + 8, y + 7);
    oled.drawLine(x + 8, y + 7, x + 10, y + 7);
    oled.drawLine(x + 10, y + 7, x + 12, y + 4);
  } else if (w == TRIANGLE) {
    oled.drawLine(x,     y + 4, x + 3, y);
    oled.drawLine(x + 3, y,     x + 9, y + 8);
    oled.drawLine(x + 9, y + 8, x + 12, y + 4);
  } else {
    oled.drawLine(x,     y + 7, x,     y + 1);
    oled.drawLine(x,     y + 1, x + 6, y + 1);
    oled.drawLine(x + 6, y + 1, x + 6, y + 7);
    oled.drawLine(x + 6, y + 7, x + 12, y + 7);
    oled.drawLine(x + 12, y + 7, x + 12, y + 1);
  }
}

void showStatus(bool logSerial = true) {
  float dacVolts = (lastDacCode / 255.0) * 3.30;
  float outOffsetVolts = offsetTenths / 10.0;

  // Scale pre-gain ADC Vpp by 8x stage gain and clamp to +/-9V op-amp rail limit
  float outVpp = (lastVpp_mV / 1000.0f) * OUTPUT_STAGE_GAIN;
  bool isClipped = false;
  if (outVpp > MAX_OUT_VPP) {
    outVpp = MAX_OUT_VPP;
    isClipped = true;
  }

  if (logSerial) {
    Serial.printf("Wave: %-8s | Freq: %-8s | OutVpp: %.2f V%s | Offs: %+.1f V (DAC %u = %.2fV)\n",
                  waveName[activeWave], freqText(freqSteps[freqIndex]).c_str(),
                  outVpp, isClipped ? " [CLIP]" : "",
                  outOffsetVolts, lastDacCode, dacVolts);
  }

  if (!oledOk) return;

  oled.clearBuffer();
  oled.setDrawColor(1);

  // ---------------- 1. TOP HEADER BAR (Waveform + Vpp Pill) ----------------
  drawWaveIcon(0, 1, activeWave);
  oled.setFont(u8g2_font_helvB08_tr);
  oled.setCursor(17, 9);
  oled.print(waveName[activeWave]);

  char vppBuf[16];
  if (isClipped) {
    snprintf(vppBuf, sizeof(vppBuf), "%.1fVpp!", outVpp);
  } else if (outVpp >= 10.0f) {
    snprintf(vppBuf, sizeof(vppBuf), "%.1fVpp", outVpp);
  } else {
    snprintf(vppBuf, sizeof(vppBuf), "%.2fVpp", outVpp);
  }

  int vppWidth = oled.getStrWidth(vppBuf);
  int pillX = 128 - vppWidth - 6;
  oled.drawRBox(pillX, 0, vppWidth + 6, 11, 2);
  oled.setDrawColor(0);  // Inverted text inside pill
  oled.setCursor(pillX + 3, 9);
  oled.print(vppBuf);
  oled.setDrawColor(1);

  // Thin horizontal divider under header
  oled.drawHLine(0, 13, 128);

  // ---------------- 2. MAIN FREQUENCY READOUT ----------------
  // Active selection triangle on the left when editing frequency
  if (editTarget == EDIT_FREQ) {
    oled.drawTriangle(0, 21, 0, 33, 6, 27);
  }

  oled.setFont(u8g2_font_helvB18_tr);
  String fStr = freqText(freqSteps[freqIndex]);
  oled.setCursor(11, 36);
  oled.print(fStr);

  // Thin horizontal divider above footer
  oled.drawHLine(0, 42, 128);

  // ---------------- 3. BOTTOM BAR: DC OFFSET + HINT ----------------
  // ---------------- 3. BOTTOM BAR: DC OFFSET + HINT ----------------
  char ofsBuf[16];
  snprintf(ofsBuf, sizeof(ofsBuf), "OFS %+.1fV", outOffsetVolts);

  oled.setFont(u8g2_font_helvB10_tr);
  int ofsWidth = oled.getStrWidth(ofsBuf);
  int boxWidth = ofsWidth + 6;

  if (editTarget == EDIT_OFFSET) {
    // Highlighted inverted box when DC Offset is active
    oled.drawRBox(0, 46, boxWidth, 17, 2);
    oled.setDrawColor(0);
    oled.setCursor(3, 59);
    oled.print(ofsBuf);
    oled.setDrawColor(1);
  } else {
    oled.drawRFrame(0, 46, boxWidth, 17, 2);
    oled.setCursor(3, 59);
    oled.print(ofsBuf);
  }

  // Right-aligned two-line control hint with a 5px right margin so nothing clips
  oled.setFont(u8g2_font_5x7_tr);
  const char* line1 = "Clk:Sel";
  const char* line2 = "Hld:Wave";
  oled.setCursor(123 - oled.getStrWidth(line1), 53);
  oled.print(line1);
  oled.setCursor(123 - oled.getStrWidth(line2), 62);
  oled.print(line2);

  oled.sendBuffer();
}

void scanI2C() {
  Serial.println("Running I2C scan...");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  Found I2C device at 0x%02X\n", addr);
      found++;
    }
  }
  if (!found) Serial.println("  No I2C device found! Verify SDA/SCL pull-ups and power.");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n--- BEE 425 Function Generator Init ---");

  // Initialize DC Offset DAC to 0.0 V offset (1.66 V center on GPIO 26)
  updateOffsetDac();

  // 1. I2C Scan & SSD1309 Initialization
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  scanI2C();

  // Note: U8g2 uses 8-bit I2C addresses (0x3C * 2 = 0x78).
  // If scanI2C() reports 0x3D instead, uncomment the line below:
  // oled.setI2CAddress(0x3D * 2);

  oledOk = oled.begin();
  Serial.println(oledOk ? "SSD1309 OLED initialized successfully." : "OLED initialization failed!");

  // 2. Rotary Encoder Pins (external 10k pull-ups)
  pinMode(PIN_ENC_A, INPUT);
  pinMode(PIN_ENC_B, INPUT);
  pinMode(PIN_ENC_SW, INPUT);
  encState = (uint8_t)((digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B));
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encISR, CHANGE);

  // 3. ADC Setup for Vout Amplitude Sensing
  analogReadResolution(12);
  pinMode(PIN_VOUT_ADC, INPUT);

  // 4. AD9833 SPI Initialization
  pinMode(PIN_AD_FSYNC, OUTPUT);
  digitalWrite(PIN_AD_FSYNC, HIGH);
  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, -1);
  adInit(freqSteps[freqIndex], activeWave);

  lastVpp_mV = measureVpp_mV();
  showStatus(true);
}

void loop() {
  // 1. Check rotary knob (adjusts either Frequency or DC Offset)
  int32_t count = encCount;
  int32_t clicks = count / COUNTS_PER_CLICK;
  if (clicks != lastClicks) {
    int32_t delta = clicks - lastClicks;
    lastClicks = clicks;

    if (editTarget == EDIT_FREQ) {
      freqIndex = constrain(freqIndex + delta, 0, NUM_STEPS - 1);
      adSetFrequency(freqSteps[freqIndex]);
      lastVpp_mV = measureVpp_mV();
    } else {
      // Adjust offset in 0.2 V steps (-5.0 V to +5.0 V)
      offsetTenths = constrain(offsetTenths + (delta * 2), -50, 50);
      updateOffsetDac();
    }
    showStatus(true);
  }

  // 2. Check pushbutton: Short click toggles Freq/Offset cursor; Hold (>400ms) cycles Waveform
  static bool btnDown = false;
  static bool longPressHandled = false;
  static uint32_t btnDownTime = 0;
  bool pressed = (digitalRead(PIN_ENC_SW) == LOW);

  if (pressed && !btnDown) {
    btnDown = true;
    longPressHandled = false;
    btnDownTime = millis();
  } else if (pressed && btnDown && !longPressHandled) {
    if (millis() - btnDownTime >= 400) {
      longPressHandled = true;
      activeWave = (Wave)((activeWave + 1) % 3);
      adSetWave(activeWave);
      delay(2);
      lastVpp_mV = measureVpp_mV();
      showStatus(true);
    }
  } else if (!pressed && btnDown) {
    if (!longPressHandled && (millis() - btnDownTime > 40)) {
      editTarget = (editTarget == EDIT_FREQ) ? EDIT_OFFSET : EDIT_FREQ;
      showStatus(true);
    }
    btnDown = false;
  }

  // 3. Periodic background Vpp refresh (every 500 ms)
  static uint32_t lastAdcPoll = 0;
  if (millis() - lastAdcPoll >= 500) {
    lastAdcPoll = millis();
    lastVpp_mV = measureVpp_mV();
    showStatus(false);
  }
}