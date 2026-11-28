#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <math.h>


// ==================== MICROPHONES ====================
#define MIC_A_PIN A0
#define MIC_B_PIN A1
#define SAMPLE_COUNT 50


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
#define BUFFER_SIZE 5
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
const unsigned long UPDATE_INTERVAL = 200;


// ==================== CLOCK ==========================
int clockHours   = 12;
int clockMinutes = 0;
int clockSeconds = 0;
unsigned long lastTick = 0;

bool isSettingTime = false;
int  setField = 0;          // 0 = hours, 1 = minutes


// ==================== ENCODER / BUTTON ===============
int lastCLKState = HIGH;
int lastButtonReading = HIGH;
int stableButtonState = HIGH;

unsigned long lastDebounceTime = 0;
const unsigned long DEBOUNCE_DELAY = 40;

unsigned long lastEncoderChange = 0;
const unsigned long ENCODER_DEBOUNCE = 2;

unsigned long buttonPressStart = 0;
const unsigned long LONG_PRESS_MS = 800;


// ==================== COLOR PALETTE ==================
const int COLOR_COUNT = 12;
int ambientColor = 0;

const uint8_t ambientColors[COLOR_COUNT][3] = {
  {  0,   0, 255}, {  0, 100, 255}, {  0, 255, 255}, {  0, 255, 100},
  {  0, 255,   0}, {100, 255,   0}, {255, 255,   0}, {255, 150,   0},
  {255,  50,   0}, {255,   0,   0}, {180,   0, 150}, { 80,   0, 180}
};

const char* ambientColorNames[COLOR_COUNT] = {
  "BLUE", "BLUE-CYAN", "CYAN", "CYAN-GREEN", "GREEN", "YELLOW-GREEN",
  "YELLOW", "ORANGE", "ORANGE-RED", "RED", "RED-PURPLE", "DEEP PURPLE"
};


// Drawing state
int lastDrawnMode = -1;
int lastDrawnColor = -1;
int lastDrawnDBTenths = -9999;
int lastDrawnHours = -1;
int lastDrawnMinutes = -1;
int lastDrawnSeconds = -1;
bool lastDrawnSetting = false;
int lastDrawnSetField = -1;


// ==================== RGB LED ========================
void setColor(int red, int green, int blue) {
  red   = constrain(red, 0, 255);
  green = constrain(green, 0, 255);
  blue  = constrain(blue, 0, 255);

  if (!COMMON_CATHODE) {
    red   = 255 - red;
    green = 255 - green;
    blue  = 255 - blue;
  }
  analogWrite(RED_PIN, red);
  analogWrite(GREEN_PIN, green);
  analogWrite(BLUE_PIN, blue);
}


// ==================== MICROPHONES ====================
float readLouderMicrophone() {
  long sumA = 0;
  for (int i = 0; i < SAMPLE_COUNT; i++) {
    sumA += analogRead(MIC_A_PIN);
    delayMicroseconds(200);
  }
  float meanA = (float)sumA / SAMPLE_COUNT;
  float sumSquaresA = 0.0;
  for (int i = 0; i < SAMPLE_COUNT; i++) {
    float diff = analogRead(MIC_A_PIN) - meanA;
    sumSquaresA += diff * diff;
    delayMicroseconds(200);
  }
  float rmsA = sqrt(sumSquaresA / SAMPLE_COUNT);
  if (rmsA < 0.1) rmsA = 0.1;
  float dBA = 20.0 * log10(rmsA);

  long sumB = 0;
  for (int i = 0; i < SAMPLE_COUNT; i++) {
    sumB += analogRead(MIC_B_PIN);
    delayMicroseconds(200);
  }
  float meanB = (float)sumB / SAMPLE_COUNT;
  float sumSquaresB = 0.0;
  for (int i = 0; i < SAMPLE_COUNT; i++) {
    float diff = analogRead(MIC_B_PIN) - meanB;
    sumSquaresB += diff * diff;
    delayMicroseconds(200);
  }
  float rmsB = sqrt(sumSquaresB / SAMPLE_COUNT);
  if (rmsB < 0.1) rmsB = 0.1;
  float dBB = 20.0 * log10(rmsB);

  return (dBA > dBB) ? dBA : dBB;
}


// ==================== BUFFER =========================
void resetBuffer() {
  for (int i = 0; i < BUFFER_SIZE; i++) dBBuffer[i] = 0.0;
  bufferIndex = 0;
  readingsStored = 0;
  currentDB = 0.0;
  averageDB = 0.0;
}

float updateBuffer(float newReading) {
  if (readingsStored > 3 && fabs(newReading - averageDB) > 6.0) {
    newReading = averageDB;
  }
  dBBuffer[bufferIndex] = newReading;
  bufferIndex = (bufferIndex + 1) % BUFFER_SIZE;
  if (readingsStored < BUFFER_SIZE) readingsStored++;

  float weightedTotal = 0.0, totalWeight = 0.0;
  int oldestIndex = (bufferIndex - readingsStored + BUFFER_SIZE) % BUFFER_SIZE;
  for (int i = 0; i < readingsStored; i++) {
    int index = (oldestIndex + i) % BUFFER_SIZE;
    float weight = i + 1;
    weightedTotal += dBBuffer[index] * weight;
    totalWeight += weight;
  }
  return (totalWeight > 0.0) ? weightedTotal / totalWeight : newReading;
}


int getSoundColorIndex(float averageDB) {
  if      (averageDB <  2) return 0;
  else if (averageDB <  4) return 1;
  else if (averageDB <  6) return 2;
  else if (averageDB <  8) return 3;
  else if (averageDB < 10) return 4;
  else if (averageDB < 12) return 5;
  else if (averageDB < 14) return 6;
  else if (averageDB < 16) return 7;
  else if (averageDB < 18) return 8;
  else if (averageDB < 20) return 9;
  else if (averageDB < 22) return 10;
  else                     return 11;
}

void updateLED(float averageDB) {
  int idx = getSoundColorIndex(averageDB);
  setColor(ambientColors[idx][0], ambientColors[idx][1], ambientColors[idx][2]);
}

void setAmbientColor() {
  setColor(ambientColors[ambientColor][0],
           ambientColors[ambientColor][1],
           ambientColors[ambientColor][2]);
}


// ==================== LOGO (Off mode) ================
void drawISLogo() {
  tft.fillScreen(ST77XX_BLACK);

  // Outer frame
  int cx = 80;   // center X
  int cy = 64;   // center Y
  int size = 70;

  tft.drawRect(cx - size/2, cy - size/2, size, size, ST77XX_WHITE);
  tft.drawRect(cx - size/2 + 3, cy - size/2 + 3, size - 6, size - 6, ST77XX_WHITE);

  // "IS" letters (big)
  tft.setTextSize(4);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(cx - 28, cy - 22);
  tft.print("IS");

  // Simple sound wave under the letters
  int waveY = cy + 22;
  for (int i = -4; i <= 4; i++) {
    int h = 4 + abs(i % 3) * 3;
    tft.drawFastVLine(cx + i * 5, waveY - h/2, h, ST77XX_WHITE);
  }
}


// ==================== SCREEN =========================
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


void updateScreen() {
  if (mode == MODE_OFF) {
    // Only draw logo once when entering Off
    if (lastDrawnMode != MODE_OFF) {
      drawISLogo();
      lastDrawnMode = MODE_OFF;
    }
    return;
  }

  int colorIndex = (mode == MODE_AMBIENT) ? ambientColor : getSoundColorIndex(averageDB);
  int dbTenths   = (int)(averageDB * 10.0);

  // MODE line
  if (mode != lastDrawnMode || isSettingTime != lastDrawnSetting) {
    tft.fillRect(45, 28, 110, 12, ST77XX_BLACK);
    tft.setCursor(45, 28);
    tft.setTextColor(ST77XX_GREEN);
    if      (mode == MODE_SOUND)   tft.print("SOUND REACTIVE");
    else if (mode == MODE_AMBIENT) tft.print("AMBIENT LAMP");
    else if (mode == MODE_CLOCK)   tft.print(isSettingTime ? "CLOCK  [SET]" : "CLOCK");
    lastDrawnMode = mode;
    lastDrawnSetting = isSettingTime;
  }

  // ========== CLOCK ==========
  if (mode == MODE_CLOCK) {
    bool timeDirty = (clockHours != lastDrawnHours) ||
                     (clockMinutes != lastDrawnMinutes) ||
                     (clockSeconds != lastDrawnSeconds) ||
                     (isSettingTime != lastDrawnSetting) ||
                     (setField != lastDrawnSetField);

    if (timeDirty) {
      tft.fillRect(5, 48, 150, 50, ST77XX_BLACK);

      tft.setTextSize(3);
      tft.setCursor(18, 52);

      // Hours
      if (isSettingTime && setField == 0) tft.setTextColor(ST77XX_YELLOW);
      else tft.setTextColor(ST77XX_WHITE);
      if (clockHours < 10) tft.print('0');
      tft.print(clockHours);

      tft.setTextColor(ST77XX_WHITE);
      tft.print(':');

      // Minutes
      if (isSettingTime && setField == 1) tft.setTextColor(ST77XX_YELLOW);
      else tft.setTextColor(ST77XX_WHITE);
      if (clockMinutes < 10) tft.print('0');
      tft.print(clockMinutes);

      // Seconds
      tft.setTextSize(2);
      tft.setTextColor(ST77XX_CYAN);
      tft.setCursor(110, 60);
      if (clockSeconds < 10) tft.print('0');
      tft.print(clockSeconds);

      // Hint
      tft.setTextSize(1);
      if (isSettingTime) {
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

    // Mini dB bar
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(5, 105);
    tft.print("dB:");
    tft.fillRect(30, 105, 40, 10, ST77XX_BLACK);
    tft.setCursor(30, 105);
    tft.setTextColor(ST77XX_YELLOW);
    tft.print(averageDB, 1);

    tft.fillRect(80, 105, 70, 8, ST77XX_BLACK);
    uint16_t barColor = getTFTColor(ambientColors[colorIndex][0],
                                    ambientColors[colorIndex][1],
                                    ambientColors[colorIndex][2]);
    float boundedDB = constrain(averageDB, 0.0, 22.0);
    int barWidth = (int)(boundedDB / 22.0 * 68.0);
    if (barWidth > 0) tft.fillRect(81, 106, barWidth, 6, barColor);

  // ========== SOUND / AMBIENT ==========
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

    // Level bar
    tft.fillRect(7, 104, 146, 9, ST77XX_BLACK);
    uint16_t barColor = getTFTColor(ambientColors[colorIndex][0],
                                    ambientColors[colorIndex][1],
                                    ambientColors[colorIndex][2]);
    if (mode == MODE_SOUND) {
      float boundedDB = constrain(averageDB, 0.0, 22.0);
      int barWidth = (int)(boundedDB / 22.0 * 146.0);
      if (barWidth > 0) tft.fillRect(7, 104, barWidth, 9, barColor);
    } else {
      tft.fillRect(7, 104, 146, 9, barColor);
    }
  }
}


// ==================== BUTTON =========================
void checkEncoderButton() {
  int reading = digitalRead(ENCODER_SW);

  if (reading != lastButtonReading) {
    lastDebounceTime = millis();
  }

  if (millis() - lastDebounceTime > DEBOUNCE_DELAY) {
    if (reading != stableButtonState) {
      stableButtonState = reading;

      if (stableButtonState == LOW) {
        buttonPressStart = millis();
      } else {
        unsigned long pressDuration = millis() - buttonPressStart;

        if (pressDuration >= LONG_PRESS_MS) {
          // Long press
          if (mode == MODE_CLOCK) {
            isSettingTime = !isSettingTime;
            if (isSettingTime) {
              setField = 0; // start with hours
              Serial.println(F("CLOCK: Entered SET mode"));
            } else {
              Serial.println(F("CLOCK: Left SET mode"));
            }
            updateScreen();
          }
        } else {
          // Short press
          if (mode == MODE_CLOCK && isSettingTime) {
            // Toggle Hours <-> Minutes
            setField = 1 - setField;
            updateScreen();
            Serial.println(setField == 0 ? "SET: HOURS" : "SET: MINUTES");
          } else {
            // Cycle modes (including Off)
            mode = (mode + 1) % 4;
            isSettingTime = false;

            if (mode == MODE_AMBIENT) {
              ambientColor = 0;
              setAmbientColor();
              Serial.println(F("\nMODE: AMBIENT LAMP"));
            } else if (mode == MODE_SOUND) {
              resetBuffer();
              Serial.println(F("\nMODE: SOUND REACTIVE"));
            } else if (mode == MODE_CLOCK) {
              Serial.println(F("\nMODE: CLOCK"));
            } else {
              // Off mode
              setColor(0, 0, 0); // LEDs off
              Serial.println(F("\nMODE: OFF"));
            }
            drawScreenBase();
            updateScreen();
          }
        }
      }
    }
  }
  lastButtonReading = reading;
}


// ==================== ENCODER ========================
void checkEncoder() {
  int currentCLK = digitalRead(ENCODER_CLK);

  if (lastCLKState == HIGH && currentCLK == LOW) {
    if (millis() - lastEncoderChange >= ENCODER_DEBOUNCE) {
      lastEncoderChange = millis();
      bool clockwise = (digitalRead(ENCODER_DT) != currentCLK);

      if (mode == MODE_AMBIENT) {
        if (clockwise) ambientColor++;
        else           ambientColor--;
        if (ambientColor >= COLOR_COUNT) ambientColor = 0;
        if (ambientColor < 0)            ambientColor = COLOR_COUNT - 1;
        setAmbientColor();
        updateScreen();
      }
      else if (mode == MODE_CLOCK && isSettingTime) {
        if (setField == 0) { // Hours
          if (clockwise) clockHours++;
          else           clockHours--;
          if (clockHours > 23) clockHours = 0;
          if (clockHours < 0)  clockHours = 23;
        } else { // Minutes
          if (clockwise) clockMinutes++;
          else           clockMinutes--;
          if (clockMinutes > 59) clockMinutes = 0;
          if (clockMinutes < 0)  clockMinutes = 59;
        }
        clockSeconds = 0;
        lastTick = millis();
        updateScreen();
      }
    }
  }
  lastCLKState = currentCLK;
}


// ==================== CLOCK ==========================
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

  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);

  pinMode(ENCODER_CLK, INPUT_PULLUP);
  pinMode(ENCODER_DT,  INPUT_PULLUP);
  pinMode(ENCODER_SW,  INPUT_PULLUP);

  lastCLKState = digitalRead(ENCODER_CLK);
  lastTick = millis();

  resetBuffer();

  tft.initR(INITR_BLACKTAB);
  tft.setRotation(1);
  drawScreenBase();

  setColor(0, 0, 255);
  updateScreen();

  Serial.println(F("LIGHT MONITOR READY"));
  Serial.println(F("Modes: SOUND → AMBIENT → CLOCK → OFF"));
  Serial.println(F("Clock: Long-press = enter/exit SET"));
  Serial.println(F("       Short-press in SET = toggle H/M"));
}


// ==================== MAIN LOOP ======================
void loop() {
  checkEncoderButton();
  checkEncoder();
  updateClock();

  if (mode == MODE_SOUND || mode == MODE_CLOCK) {
    if (millis() - lastUpdateTime >= UPDATE_INTERVAL) {
      lastUpdateTime = millis();
      currentDB = readLouderMicrophone();
      averageDB = updateBuffer(currentDB);
      updateLED(averageDB);

      if (mode == MODE_SOUND) updateScreen();
    }
  }

  if (mode == MODE_CLOCK) {
    updateScreen();
  }

  // In Off mode the logo is drawn only once (in updateScreen)
  if (mode == MODE_OFF) {
    // nothing else needed
  }

  delay(2);
}