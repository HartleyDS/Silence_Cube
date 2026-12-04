#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <math.h>
#include <driver/i2s.h>

// ==================== I2S MICROPHONE (INMP441) ====================
// Currently using 1 mic. Ready for expansion to 3.
#define I2S_WS   4    // A3 = GPIO4
#define I2S_SD   1    // A0 = GPIO1
#define I2S_SCK  2    // A1 = GPIO2

#define I2S_PORT I2S_NUM_0
#define I2S_BUFFER_SAMPLES 256          // smaller = less lag

int32_t i2s_samples[I2S_BUFFER_SAMPLES];

// ==================== RGB LED ========================
#define RED_PIN   3
#define GREEN_PIN 4
#define BLUE_PIN  5
const bool COMMON_CATHODE = true;

// ==================== ROTARY ENCODER =================
#define ENCODER_CLK 7
#define ENCODER_DT  6
#define ENCODER_SW  2

// ==================== TFT SCREEN =====================
#define TFT_CS   10
#define TFT_DC    9
#define TFT_RST   8
#define TFT_MOSI 11
#define TFT_SCLK 12

Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCLK, TFT_RST);

// ==================== SOUND BUFFER ===================
#define BUFFER_SIZE 4                   // smaller = more responsive
float dBBuffer[BUFFER_SIZE];
int bufferIndex = 0;
int readingsStored = 0;

// ==================== SYSTEM STATE ===================
#define MODE_SOUND   0
#define MODE_AMBIENT 1
#define MODE_CLOCK   2
#define MODE_OFF     3

int mode = MODE_SOUND;
float currentDB = 0.0;
float averageDB = 0.0;

unsigned long lastUpdateTime = 0;
const unsigned long UPDATE_INTERVAL = 150;   // a bit faster

// ==================== CLOCK (always running) =========
int clockHours = 12;
int clockMinutes = 0;
int clockSeconds = 0;
unsigned long lastTick = 0;
bool isSettingTime = false;
int setField = 0;

// ==================== ENCODER STATE ==================
int lastCLKState = HIGH;
int lastButtonReading = HIGH;
int stableButtonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long DEBOUNCE_DELAY = 40;
unsigned long lastEncoderChange = 0;
const unsigned long ENCODER_DEBOUNCE = 2;
unsigned long buttonPressStart = 0;
const unsigned long LONG_PRESS_MS = 800;

// ==================== COLORS =========================
const int COLOR_COUNT = 12;
int ambientColor = 0;

const uint8_t ambientColors[COLOR_COUNT][3] = {
  {0,0,255}, {0,100,255}, {0,255,255}, {0,255,100},
  {0,255,0}, {100,255,0}, {255,255,0}, {255,150,0},
  {255,50,0}, {255,0,0}, {180,0,150}, {80,0,180}
};

const char* ambientColorNames[COLOR_COUNT] = {
  "BLUE","BLUE-CYAN","CYAN","CYAN-GREEN","GREEN",
  "YELLOW-GREEN","YELLOW","ORANGE","ORANGE-RED",
  "RED","RED-PURPLE","DEEP PURPLE"
};

int lastDrawnMode = -1;
int lastDrawnColor = -1;
int lastDrawnDBTenths = -9999;
int lastDrawnHours = -1;
int lastDrawnMinutes = -1;
int lastDrawnSeconds = -1;
bool lastDrawnSetting = false;
int lastDrawnSetField = -1;

// ==================== HELPERS ========================
void setColor(int r, int g, int b) {
  r = constrain(r, 0, 255);
  g = constrain(g, 0, 255);
  b = constrain(b, 0, 255);
  if (!COMMON_CATHODE) {
    r = 255 - r; g = 255 - g; b = 255 - b;
  }
  analogWrite(RED_PIN, r);
  analogWrite(GREEN_PIN, g);
  analogWrite(BLUE_PIN, b);
}

float readMicrophoneDB() {
  size_t bytes_read = 0;
  esp_err_t res = i2s_read(I2S_PORT, i2s_samples, sizeof(i2s_samples), &bytes_read, portMAX_DELAY);

  if (res != ESP_OK || bytes_read == 0) return averageDB;

  int sample_count = bytes_read / sizeof(int32_t);
  if (sample_count < 8) return averageDB;

  double sum = 0.0;
  for (int i = 0; i < sample_count; i++) {
    int32_t sample = i2s_samples[i] >> 8;               // 24-bit data
    double norm = (double)sample / 8388608.0;
    sum += norm * norm;
  }

  double rms = sqrt(sum / sample_count);
  if (rms < 1e-8) rms = 1e-8;

  // Offset tuned for your mic – change 75 if needed
  float dB = 20.0 * log10(rms) + 75.0;

  if (dB < 0.0)  dB = 0.0;
  if (dB > 30.0) dB = 30.0;
  return dB;
}

void resetBuffer() {
  for (int i = 0; i < BUFFER_SIZE; i++) dBBuffer[i] = 0.0;
  bufferIndex = 0;
  readingsStored = 0;
  currentDB = 0.0;
  averageDB = 0.0;
}

float updateBuffer(float newReading) {
  // Less aggressive spike rejection so continuous sounds don’t stick
  if (readingsStored > 2 && fabs(newReading - averageDB) > 8.0) {
    newReading = (newReading + averageDB) * 0.5;   // soft blend instead of hard reject
  }

  dBBuffer[bufferIndex] = newReading;
  bufferIndex = (bufferIndex + 1) % BUFFER_SIZE;
  if (readingsStored < BUFFER_SIZE) readingsStored++;

  float weightedTotal = 0.0;
  float totalWeight = 0.0;
  int oldest = (bufferIndex - readingsStored + BUFFER_SIZE) % BUFFER_SIZE;

  for (int i = 0; i < readingsStored; i++) {
    int idx = (oldest + i) % BUFFER_SIZE;
    float w = i + 1;                 // newer samples weigh more
    weightedTotal += dBBuffer[idx] * w;
    totalWeight += w;
  }
  return (totalWeight > 0) ? weightedTotal / totalWeight : newReading;
}

int getSoundColorIndex(float db) {
  if (db < 2)  return 0;
  if (db < 4)  return 1;
  if (db < 6)  return 2;
  if (db < 8)  return 3;
  if (db < 10) return 4;
  if (db < 12) return 5;
  if (db < 14) return 6;
  if (db < 16) return 7;
  if (db < 18) return 8;
  if (db < 20) return 9;
  if (db < 22) return 10;
  return 11;
}

void updateLED(float db) {
  int idx = getSoundColorIndex(db);
  setColor(ambientColors[idx][0], ambientColors[idx][1], ambientColors[idx][2]);
}

void setAmbientColor() {
  setColor(ambientColors[ambientColor][0], ambientColors[ambientColor][1], ambientColors[ambientColor][2]);
}

uint16_t getTFTColor(int r, int g, int b) {
  return tft.color565(r, g, b);
}

void drawScreenBase() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 5);
  tft.println("LIGHT MONITOR");
  tft.drawFastHLine(5, 19, 150, ST77XX_WHITE);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 28);
  tft.print("MODE:");
  lastDrawnMode = -1;
  lastDrawnColor = -1;
  lastDrawnDBTenths = -9999;
  lastDrawnHours = -1;
  lastDrawnMinutes = -1;
  lastDrawnSeconds = -1;
  lastDrawnSetting = false;
  lastDrawnSetField = -1;
}

void drawOffScreen() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(18, 40);
  tft.print("LIGHT");
  tft.setCursor(28, 62);
  tft.print("MONITOR");
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(42, 95);
  tft.print("--- OFF ---");
  tft.setCursor(25, 115);
  tft.print("press to wake");
}

void updateScreen() {
  if (mode == MODE_OFF) return;

  int colorIndex = (mode == MODE_AMBIENT) ? ambientColor : getSoundColorIndex(averageDB);
  int dbTenths = (int)(averageDB * 10);

  // Mode line
  if (mode != lastDrawnMode || isSettingTime != lastDrawnSetting) {
    tft.fillRect(45, 28, 110, 12, ST77XX_BLACK);
    tft.setCursor(45, 28);
    tft.setTextColor(ST77XX_GREEN);
    if (mode == MODE_SOUND)      tft.print("SOUND REACTIVE");
    else if (mode == MODE_AMBIENT) tft.print("AMBIENT LAMP");
    else                           tft.print(isSettingTime ? "CLOCK  [SET]" : "CLOCK");
    lastDrawnMode = mode;
    lastDrawnSetting = isSettingTime;
  }

  if (mode == MODE_CLOCK) {
    bool dirty = (clockHours != lastDrawnHours) || (clockMinutes != lastDrawnMinutes) ||
                 (clockSeconds != lastDrawnSeconds) || (isSettingTime != lastDrawnSetting) ||
                 (setField != lastDrawnSetField);
    if (dirty) {
      tft.fillRect(5, 48, 150, 40, ST77XX_BLACK);
      tft.setTextSize(3);
      tft.setCursor(18, 50);

      tft.setTextColor((isSettingTime && setField == 0) ? ST77XX_YELLOW : ST77XX_WHITE);
      if (clockHours < 10) tft.print('0');
      tft.print(clockHours);

      tft.setTextColor(ST77XX_WHITE);
      tft.print(':');

      tft.setTextColor((isSettingTime && setField == 1) ? ST77XX_YELLOW : ST77XX_WHITE);
      if (clockMinutes < 10) tft.print('0');
      tft.print(clockMinutes);

      tft.setTextSize(2);
      tft.setTextColor(ST77XX_CYAN);
      tft.setCursor(110, 58);
      if (clockSeconds < 10) tft.print('0');
      tft.print(clockSeconds);

      if (isSettingTime) {
        tft.setTextSize(1);
        tft.setTextColor(ST77XX_YELLOW);
        tft.setCursor(5, 90);
        tft.print(setField == 0 ? "SET HOURS  (press=min)" : "SET MINS   (press=hrs)");
      } else {
        tft.fillRect(5, 90, 150, 10, ST77XX_BLACK);
      }
      lastDrawnHours = clockHours;
      lastDrawnMinutes = clockMinutes;
      lastDrawnSeconds = clockSeconds;
      lastDrawnSetField = setField;
    }

    // Mini dB bar in clock mode
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(5, 105);
    tft.print("dB:");
    tft.fillRect(30, 105, 40, 10, ST77XX_BLACK);
    tft.setCursor(30, 105);
    tft.setTextColor(ST77XX_YELLOW);
    tft.print(averageDB, 1);

    tft.fillRect(80, 105, 70, 8, ST77XX_BLACK);
    uint16_t barColor = getTFTColor(ambientColors[colorIndex][0], ambientColors[colorIndex][1], ambientColors[colorIndex][2]);
    int barWidth = (int)(constrain(averageDB, 0.0, 22.0) / 22.0 * 68.0);
    if (barWidth > 0) tft.fillRect(81, 106, barWidth, 6, barColor);

  } else {
    // Sound / Ambient modes
    if (lastDrawnHours != -1) {
      tft.fillRect(5, 48, 150, 70, ST77XX_BLACK);
      lastDrawnHours = -1;
    }

    bool textDirty = (mode == MODE_AMBIENT && colorIndex != lastDrawnColor) ||
                     (mode == MODE_SOUND && dbTenths != lastDrawnDBTenths) ||
                     (mode != lastDrawnMode);

    if (textDirty || lastDrawnDBTenths == -9999) {
      tft.setTextSize(1);
      tft.setTextColor(ST77XX_WHITE);
      tft.setCursor(5, 48);
      tft.print("REL dB:");
      tft.fillRect(50, 48, 105, 12, ST77XX_BLACK);
      tft.setCursor(50, 48);
      tft.setTextColor(ST77XX_YELLOW);
      if (mode == MODE_SOUND) tft.print(averageDB, 1);
      else tft.print("PAUSED");

      tft.setCursor(5, 68);
      tft.setTextColor(ST77XX_WHITE);
      tft.print("COLOR:");
      tft.fillRect(45, 68, 110, 12, ST77XX_BLACK);
      tft.setCursor(45, 68);
      if (mode == MODE_AMBIENT) tft.print(ambientColorNames[ambientColor]);
      else tft.print("AUTO");

      tft.setCursor(5, 88);
      tft.print("LIGHT LEVEL");
      tft.drawRect(5, 102, 150, 13, ST77XX_WHITE);

      lastDrawnColor = colorIndex;
      lastDrawnDBTenths = dbTenths;
    }

    tft.fillRect(7, 104, 146, 9, ST77XX_BLACK);
    uint16_t barColor = getTFTColor(ambientColors[colorIndex][0], ambientColors[colorIndex][1], ambientColors[colorIndex][2]);
    if (mode == MODE_SOUND) {
      int barWidth = (int)(constrain(averageDB, 0.0, 22.0) / 22.0 * 146.0);
      if (barWidth > 0) tft.fillRect(7, 104, barWidth, 9, barColor);
    } else {
      tft.fillRect(7, 104, 146, 9, barColor);
    }
  }
}

void checkEncoderButton() {
  int reading = digitalRead(ENCODER_SW);
  if (reading != lastButtonReading) lastDebounceTime = millis();

  if (millis() - lastDebounceTime > DEBOUNCE_DELAY) {
    if (reading != stableButtonState) {
      stableButtonState = reading;
      if (stableButtonState == LOW) {
        buttonPressStart = millis();
      } else {
        unsigned long pressDuration = millis() - buttonPressStart;
        if (pressDuration >= LONG_PRESS_MS) {
          if (mode == MODE_CLOCK) {
            isSettingTime = !isSettingTime;
            if (isSettingTime) setField = 0;
            updateScreen();
          }
        } else {
          if (mode == MODE_CLOCK && isSettingTime) {
            setField = 1 - setField;
            updateScreen();
          } else {
            mode = (mode + 1) % 4;
            isSettingTime = false;
            if (mode == MODE_AMBIENT) {
              ambientColor = 0;
              setAmbientColor();
              drawScreenBase();
              updateScreen();
            } else if (mode == MODE_SOUND) {
              resetBuffer();
              drawScreenBase();
              updateScreen();
            } else if (mode == MODE_CLOCK) {
              drawScreenBase();
              updateScreen();
            } else {
              setColor(0, 0, 0);
              drawOffScreen();
            }
          }
        }
      }
    }
  }
  lastButtonReading = reading;
}

void checkEncoder() {
  if (mode == MODE_OFF) return;
  int currentCLK = digitalRead(ENCODER_CLK);
  if (lastCLKState == HIGH && currentCLK == LOW) {
    if (millis() - lastEncoderChange >= ENCODER_DEBOUNCE) {
      lastEncoderChange = millis();
      bool clockwise = (digitalRead(ENCODER_DT) != currentCLK);

      if (mode == MODE_AMBIENT) {
        if (clockwise) ambientColor++;
        else ambientColor--;
        if (ambientColor >= COLOR_COUNT) ambientColor = 0;
        if (ambientColor < 0) ambientColor = COLOR_COUNT - 1;
        setAmbientColor();
        updateScreen();
      } else if (mode == MODE_CLOCK && isSettingTime) {
        if (setField == 0) {
          if (clockwise) clockHours++; else clockHours--;
          if (clockHours > 23) clockHours = 0;
          if (clockHours < 0) clockHours = 23;
        } else {
          if (clockwise) clockMinutes++; else clockMinutes--;
          if (clockMinutes > 59) clockMinutes = 0;
          if (clockMinutes < 0) clockMinutes = 59;
        }
        clockSeconds = 0;
        lastTick = millis();
        updateScreen();
      }
    }
  }
  lastCLKState = currentCLK;
}

// Clock always runs – called every loop
void updateClock() {
  if (isSettingTime) return;          // freeze only while setting

  if (millis() - lastTick >= 1000) {
    lastTick += 1000;
    clockSeconds++;
    if (clockSeconds >= 60) {
      clockSeconds = 0;
      clockMinutes++;
      if (clockMinutes >= 60) {
        clockMinutes = 0;
        clockHours++;
        if (clockHours >= 24) clockHours = 0;
      }
    }
  }
}

// ==================== SETUP ==========================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);
  pinMode(ENCODER_CLK, INPUT_PULLUP);
  pinMode(ENCODER_DT, INPUT_PULLUP);
  pinMode(ENCODER_SW, INPUT_PULLUP);

  lastCLKState = digitalRead(ENCODER_CLK);
  lastTick = millis();

  // I2S – lighter settings to reduce lag on continuous sound
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = 16000,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_I2S,
    .intr_alloc_flags = 0,
    .dma_buf_count = 4,          // fewer buffers = less lag
    .dma_buf_len = 64,
    .use_apll = false
  };

  i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_SCK,
    .ws_io_num  = I2S_WS,
    .data_out_num = -1,
    .data_in_num  = I2S_SD
  };

  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);

  resetBuffer();

  tft.initR(INITR_BLACKTAB);
  tft.setRotation(1);
  drawScreenBase();
  setColor(0, 0, 255);
  updateScreen();

  Serial.println(F("LIGHT MONITOR ready – clock always runs, mic improved"));
}

// ==================== LOOP ===========================
void loop() {
  checkEncoderButton();
  checkEncoder();

  // Clock keeps running in EVERY mode
  updateClock();

  // Sound processing
  if (mode == MODE_SOUND || mode == MODE_CLOCK) {
    if (millis() - lastUpdateTime >= UPDATE_INTERVAL) {
      lastUpdateTime = millis();
      currentDB = readMicrophoneDB();
      averageDB = updateBuffer(currentDB);
      updateLED(averageDB);
      if (mode == MODE_SOUND) updateScreen();
    }
  }

  // Screen update for clock mode (so the time display stays fresh)
  if (mode == MODE_CLOCK) {
    updateScreen();
  }

  delay(2);
}