#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <math.h>
#include <driver/i2s.h>

// ==================== I2S0 - Stereo (Mic 1 + Mic 2) ====================
#define I2S0_SCK  2     // A1
#define I2S0_WS   4     // A3
#define I2S0_SD   1     // A0

// ==================== I2S1 - Mono (Mic 3) ====================
#define I2S1_SCK  14    // A7
#define I2S1_WS   13    // A6
#define I2S1_SD   12    // A5

#define I2S_BUFFER_SAMPLES 256
int32_t i2s0_samples[I2S_BUFFER_SAMPLES];
int32_t i2s1_samples[I2S_BUFFER_SAMPLES];

// ==================== RGB LED ========================
#define RED_PIN   3
#define GREEN_PIN 4
#define BLUE_PIN  5
const bool COMMON_CATHODE = true;

// ==================== ROTARY ENCODER =================
#define ENCODER_CLK 7
#define ENCODER_DT  6
#define ENCODER_SW  2

// ==================== TFT ============================
#define TFT_CS   10
#define TFT_DC    9
#define TFT_RST   8
#define TFT_MOSI 11
#define TFT_SCLK 12

Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCLK, TFT_RST);

// ==================== SETTINGS =======================
#define MAX_BUFFER_SIZE 10
int bufferSize = 4;
int maxDB = 25;              // Max Volume (15–40 dB)
int brightness = 100;        // 5–100%

float dBBuffer[MAX_BUFFER_SIZE];
int bufferIndex = 0;
int readingsStored = 0;

// ==================== MODES ==========================
#define MODE_SOUND   0
#define MODE_AMBIENT 1
#define MODE_CLOCK   2
#define MODE_MENU    3
#define MODE_OFF     4

int mode = MODE_SOUND;
float currentDB = 0.0;
float averageDB = 0.0;

unsigned long lastUpdateTime = 0;
const unsigned long UPDATE_INTERVAL = 150;

// ==================== CLOCK ==========================
int clockHours = 12, clockMinutes = 0, clockSeconds = 0;
unsigned long lastTick = 0;
bool isSettingTime = false;
int setField = 0;

// ==================== MENU ===========================
int menuItem = 0;            // 0=Buffer, 1=Max Volume, 2=Brightness, 3=Reset
bool editingSetting = false;

// ==================== ENCODER ========================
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

int lastDrawnMode = -1, lastDrawnColor = -1, lastDrawnDBTenths = -9999;
int lastDrawnHours = -1, lastDrawnMinutes = -1, lastDrawnSeconds = -1;
bool lastDrawnSetting = false;
int lastDrawnSetField = -1;
int lastDrawnMenuItem = -1;
bool lastDrawnEditing = false;
int lastDrawnBufferSize = -1;
int lastDrawnMaxDB = -1;
int lastDrawnBrightness = -1;

// ==================== HELPERS ========================
void setColor(int r, int g, int b) {
  // Apply brightness
  r = (r * brightness) / 100;
  g = (g * brightness) / 100;
  b = (b * brightness) / 100;

  r = constrain(r, 0, 255);
  g = constrain(g, 0, 255);
  b = constrain(b, 0, 255);

  if (!COMMON_CATHODE) {
    r = 255 - r;
    g = 255 - g;
    b = 255 - b;
  }

  analogWrite(RED_PIN, r);
  analogWrite(GREEN_PIN, g);
  analogWrite(BLUE_PIN, b);
}

float calcDB(int32_t* samples, int count, bool leftChannel) {
  double sum = 0.0;
  int used = 0;

  for (int i = 0; i < count; i++) {
    if (count > 64) {
      if (leftChannel && (i % 2 != 0)) continue;
      if (!leftChannel && (i % 2 == 0)) continue;
    }
    int32_t s = samples[i] >> 8;
    double n = (double)s / 8388608.0;
    sum += n * n;
    used++;
  }

  if (used < 4) return 0.0;

  double rms = sqrt(sum / used);
  if (rms < 1e-8) rms = 1e-8;
  float db = 20.0 * log10(rms) + 75.0;
  return constrain(db, 0.0, 40.0);
}

float readMicrophoneDB() {
  size_t bytes0 = 0, bytes1 = 0;

  i2s_read(I2S_NUM_0, i2s0_samples, sizeof(i2s0_samples), &bytes0, portMAX_DELAY);
  int count0 = bytes0 / sizeof(int32_t);

  i2s_read(I2S_NUM_1, i2s1_samples, sizeof(i2s1_samples), &bytes1, portMAX_DELAY);
  int count1 = bytes1 / sizeof(int32_t);

  float mic1 = calcDB(i2s0_samples, count0, true);
  float mic2 = calcDB(i2s0_samples, count0, false);
  float mic3 = calcDB(i2s1_samples, count1, true);

  Serial.print("Mic1: ");
  Serial.print(mic1, 1);
  Serial.print("  Mic2: ");
  Serial.print(mic2, 1);
  Serial.print("  Mic3: ");
  Serial.print(mic3, 1);
  Serial.println(" dB");

  return max(mic1, max(mic2, mic3));
}

void resetBuffer() {
  for (int i = 0; i < MAX_BUFFER_SIZE; i++) dBBuffer[i] = 0.0;
  bufferIndex = 0;
  readingsStored = 0;
  currentDB = averageDB = 0.0;
}

float updateBuffer(float newReading) {
  if (readingsStored > 2 && fabs(newReading - averageDB) > 8.0) {
    newReading = (newReading + averageDB) * 0.5;
  }
  dBBuffer[bufferIndex] = newReading;
  bufferIndex = (bufferIndex + 1) % bufferSize;
  if (readingsStored < bufferSize) readingsStored++;

  float total = 0.0, weight = 0.0;
  int oldest = (bufferIndex - readingsStored + bufferSize) % bufferSize;
  for (int i = 0; i < readingsStored; i++) {
    int idx = (oldest + i) % bufferSize;
    float w = i + 1;
    total += dBBuffer[idx] * w;
    weight += w;
  }
  return weight > 0 ? total / weight : newReading;
}

float getScaledDB(float db) {
  if (maxDB < 1) maxDB = 1;
  float scaled = (db / (float)maxDB) * 22.0;
  return constrain(scaled, 0.0, 22.0);
}

int getSoundColorIndex(float db) {
  float scaled = getScaledDB(db);
  if (scaled < 2)  return 0;
  if (scaled < 4)  return 1;
  if (scaled < 6)  return 2;
  if (scaled < 8)  return 3;
  if (scaled < 10) return 4;
  if (scaled < 12) return 5;
  if (scaled < 14) return 6;
  if (scaled < 16) return 7;
  if (scaled < 18) return 8;
  if (scaled < 20) return 9;
  if (scaled < 22) return 10;
  return 11;
}

void updateLED(float db) {
  int idx = getSoundColorIndex(db);
  setColor(ambientColors[idx][0], ambientColors[idx][1], ambientColors[idx][2]);
}

void setAmbientColor() {
  setColor(ambientColors[ambientColor][0], ambientColors[ambientColor][1], ambientColors[ambientColor][2]);
}

// Force the LED to refresh with current brightness
void applyBrightnessNow() {
  if (mode == MODE_AMBIENT) {
    setAmbientColor();
  } else if (mode == MODE_SOUND || mode == MODE_CLOCK) {
    updateLED(averageDB);
  } else if (mode == MODE_MENU) {
    // Show a visible color while adjusting brightness in menu
    setColor(0, 150, 255);
  }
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
  lastDrawnMode = lastDrawnColor = lastDrawnDBTenths = -1;
  lastDrawnHours = lastDrawnMinutes = lastDrawnSeconds = -1;
  lastDrawnSetting = false;
  lastDrawnSetField = lastDrawnMenuItem = -1;
  lastDrawnEditing = false;
  lastDrawnBufferSize = lastDrawnMaxDB = lastDrawnBrightness = -1;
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

void drawMenuScreen() {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(5, 5);
  tft.println("LIGHT MONITOR");
  tft.drawFastHLine(5, 19, 150, ST77XX_WHITE);

  tft.setTextColor(ST77XX_GREEN);
  tft.setCursor(5, 28);
  tft.print("MODE: MENU / SETTINGS");

  auto drawItem = [&](int index, const char* label, int value, const char* unit = "") {
    bool selected = (menuItem == index);
    bool editing  = (selected && editingSetting);

    if (editing)      tft.setTextColor(ST77XX_YELLOW);
    else if (selected) tft.setTextColor(ST77XX_CYAN);
    else               tft.setTextColor(ST77XX_WHITE);

    tft.setCursor(5, 48 + index * 16);
    if (selected) tft.print("> ");
    else          tft.print("  ");

    tft.print(label);
    if (index < 3) {
      tft.print(value);
      tft.print(unit);
    }
    if (editing) tft.print("  *");
  };

  drawItem(0, "Buffer Size: ", bufferSize);
  drawItem(1, "Max Volume:  ", maxDB, " dB");
  drawItem(2, "Brightness:  ", brightness, "%");
  drawItem(3, "Reset Board", 0);

  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(5, 120);
  if (editingSetting) {
    tft.print("Turn=change   Press=done");
  } else {
    tft.print("Turn=select   Press=edit");
  }
}

void updateScreen() {
  if (mode == MODE_OFF) return;

  if (mode == MODE_MENU) {
    if (menuItem != lastDrawnMenuItem || editingSetting != lastDrawnEditing ||
        bufferSize != lastDrawnBufferSize || maxDB != lastDrawnMaxDB ||
        brightness != lastDrawnBrightness) {
      drawMenuScreen();
      lastDrawnMenuItem = menuItem;
      lastDrawnEditing = editingSetting;
      lastDrawnBufferSize = bufferSize;
      lastDrawnMaxDB = maxDB;
      lastDrawnBrightness = brightness;
    }
    return;
  }

  int colorIndex = (mode == MODE_AMBIENT) ? ambientColor : getSoundColorIndex(averageDB);
  int dbTenths = (int)(averageDB * 10);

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
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(5, 105);
    tft.print("dB:");
    tft.fillRect(30, 105, 40, 10, ST77XX_BLACK);
    tft.setCursor(30, 105);
    tft.setTextColor(ST77XX_YELLOW);
    tft.print(averageDB, 1);
    tft.fillRect(80, 105, 70, 8, ST77XX_BLACK);
    uint16_t c = getTFTColor(ambientColors[colorIndex][0], ambientColors[colorIndex][1], ambientColors[colorIndex][2]);
    float scaled = getScaledDB(averageDB);
    int w = (int)(scaled / 22.0 * 68.0);
    if (w > 0) tft.fillRect(81, 106, w, 6, c);
  } else {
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
    uint16_t c = getTFTColor(ambientColors[colorIndex][0], ambientColors[colorIndex][1], ambientColors[colorIndex][2]);
    if (mode == MODE_SOUND) {
      float scaled = getScaledDB(averageDB);
      int w = (int)(scaled / 22.0 * 146.0);
      if (w > 0) tft.fillRect(7, 104, w, 9, c);
    } else {
      tft.fillRect(7, 104, 146, 9, c);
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
        unsigned long dur = millis() - buttonPressStart;

        if (dur >= LONG_PRESS_MS) {
          if (mode == MODE_CLOCK) {
            isSettingTime = !isSettingTime;
            if (isSettingTime) setField = 0;
            updateScreen();
          }
          else if (mode == MODE_MENU) {
            mode = MODE_OFF;
            editingSetting = false;
            setColor(0, 0, 0);
            drawOffScreen();
            Serial.println(F("MODE: OFF (exited Menu)"));
          }
        } 
        else {
          if (mode == MODE_CLOCK && isSettingTime) {
            setField = 1 - setField;
            updateScreen();
          } 
          else if (mode == MODE_MENU) {
            if (menuItem == 3) {
              Serial.println(F("RESTARTING..."));
              delay(200);
              ESP.restart();
            } else {
              editingSetting = !editingSetting;
              updateScreen();
            }
          } 
          else {
            mode = (mode + 1) % 5;
            isSettingTime = false;
            editingSetting = false;
            menuItem = 0;

            if (mode == MODE_SOUND) {
              resetBuffer();
              drawScreenBase();
              updateScreen();
              Serial.println(F("MODE: SOUND REACTIVE"));
            } 
            else if (mode == MODE_AMBIENT) {
              ambientColor = 0;
              setAmbientColor();
              drawScreenBase();
              updateScreen();
              Serial.println(F("MODE: AMBIENT LAMP"));
            } 
            else if (mode == MODE_CLOCK) {
              drawScreenBase();
              updateScreen();
              Serial.println(F("MODE: CLOCK"));
            } 
            else if (mode == MODE_MENU) {
              drawMenuScreen();
              applyBrightnessNow();   // show light while in menu
              Serial.println(F("MODE: MENU"));
            } 
            else {
              setColor(0, 0, 0);
              drawOffScreen();
              Serial.println(F("MODE: OFF"));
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
        if (clockwise) ambientColor++; else ambientColor--;
        if (ambientColor >= COLOR_COUNT) ambientColor = 0;
        if (ambientColor < 0) ambientColor = COLOR_COUNT - 1;
        setAmbientColor();
        updateScreen();
      } 
      else if (mode == MODE_CLOCK && isSettingTime) {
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
      else if (mode == MODE_MENU) {
        if (editingSetting) {
          if (menuItem == 0) {          // Buffer Size
            if (clockwise) bufferSize++; else bufferSize--;
            if (bufferSize > 10) bufferSize = 10;
            if (bufferSize < 2)  bufferSize = 2;
            resetBuffer();
          } 
          else if (menuItem == 1) {     // Max Volume
            if (clockwise) maxDB += 5; else maxDB -= 5;
            if (maxDB > 40) maxDB = 40;
            if (maxDB < 15) maxDB = 15;
          } 
          else if (menuItem == 2) {     // Brightness
            if (clockwise) brightness += 5; else brightness -= 5;
            if (brightness > 100) brightness = 100;
            if (brightness < 5)   brightness = 5;

            // Immediate update
            applyBrightnessNow();
          }
        } 
        else {
          if (clockwise) menuItem++; else menuItem--;
          if (menuItem > 3) menuItem = 0;
          if (menuItem < 0) menuItem = 3;
        }
        updateScreen();
      }
    }
  }
  lastCLKState = currentCLK;
}

void updateClock() {
  if (isSettingTime) return;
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
  delay(800);

  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);
  pinMode(ENCODER_CLK, INPUT_PULLUP);
  pinMode(ENCODER_DT, INPUT_PULLUP);
  pinMode(ENCODER_SW, INPUT_PULLUP);

  lastCLKState = digitalRead(ENCODER_CLK);
  lastTick = millis();

  // I2S0 Stereo
  i2s_config_t i2s0_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = 16000,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = I2S_COMM_FORMAT_I2S,
    .intr_alloc_flags = 0,
    .dma_buf_count = 4,
    .dma_buf_len = 64,
    .use_apll = false
  };
  i2s_pin_config_t i2s0_pins = {
    .bck_io_num = I2S0_SCK,
    .ws_io_num  = I2S0_WS,
    .data_out_num = -1,
    .data_in_num  = I2S0_SD
  };
  i2s_driver_install(I2S_NUM_0, &i2s0_config, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &i2s0_pins);

  // I2S1 Mono
  i2s_config_t i2s1_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = 16000,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_I2S,
    .intr_alloc_flags = 0,
    .dma_buf_count = 4,
    .dma_buf_len = 64,
    .use_apll = false
  };
  i2s_pin_config_t i2s1_pins = {
    .bck_io_num = I2S1_SCK,
    .ws_io_num  = I2S1_WS,
    .data_out_num = -1,
    .data_in_num  = I2S1_SD
  };
  i2s_driver_install(I2S_NUM_1, &i2s1_config, 0, NULL);
  i2s_set_pin(I2S_NUM_1, &i2s1_pins);

  resetBuffer();

  tft.initR(INITR_BLACKTAB);
  tft.setRotation(1);
  drawScreenBase();
  setColor(0, 0, 255);
  updateScreen();

  Serial.println(F("LIGHT MONITOR ready - Brightness fixed"));
}

// ==================== LOOP ===========================
void loop() {
  checkEncoderButton();
  checkEncoder();
  updateClock();

  if (mode == MODE_SOUND || mode == MODE_CLOCK) {
    if (millis() - lastUpdateTime >= UPDATE_INTERVAL) {
      lastUpdateTime = millis();
      currentDB = readMicrophoneDB();
      averageDB = updateBuffer(currentDB);
      updateLED(averageDB);
      if (mode == MODE_SOUND) updateScreen();
    }
  }

  if (mode == MODE_CLOCK) updateScreen();
  delay(2);
}