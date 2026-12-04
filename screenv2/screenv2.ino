#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <math.h>

// ==================== PINS ====================
#define MIC_A_PIN     A0
#define MIC_B_PIN     A1
#define SAMPLE_COUNT  50

#define RED_PIN       3
#define GREEN_PIN     4
#define BLUE_PIN      5
const bool COMMON_CATHODE = true;

#define ENCODER_CLK   7
#define ENCODER_DT    6
#define ENCODER_SW    2

#define TFT_CS        10
#define TFT_DC        9
#define TFT_RST       8
#define TFT_MOSI      11
#define TFT_SCLK      12

Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_MOSI, TFT_SCLK, TFT_RST);

// ==================== MODES ====================
#define MODE_SOUND    0
#define MODE_AMBIENT  1
#define MODE_CLOCK    2
#define MODE_OFF      3
#define MODE_GAME     4

int mode = MODE_SOUND;

// ==================== SOUND ====================
#define BUFFER_SIZE 5
float dBBuffer[BUFFER_SIZE];
int bufferIndex = 0;
int readingsStored = 0;
float currentDB = 0.0;
float averageDB = 0.0;
unsigned long lastUpdateTime = 0;
const unsigned long UPDATE_INTERVAL = 200;

// ==================== CLOCK ====================
int clockHours = 12;
int clockMinutes = 0;
int clockSeconds = 0;
unsigned long lastTick = 0;
bool isSettingTime = false;
int setField = 0;               // 0 = hours, 1 = minutes

// ==================== ENCODER ====================
int lastCLKState = HIGH;
int lastButtonReading = HIGH;
int stableButtonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long DEBOUNCE_DELAY = 40;
unsigned long lastEncoderChange = 0;
const unsigned long ENCODER_DEBOUNCE = 2;
unsigned long buttonPressStart = 0;
const unsigned long LONG_PRESS_MS = 800;

// ==================== COLORS ====================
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

// ==================== PASSWORD ====================
const char PASSWORD[] = "0224";
#define PASS_LEN 4
char entered[PASS_LEN + 1];
int passIndex = 0;
int currentDigit = 0;
bool enteringPassword = false;

// ==================== BREAKOUT ====================
#define SCREEN_W      160
#define SCREEN_H      128
#define PADDLE_W      36
#define PADDLE_H      6
#define BALL_SIZE     4
#define BRICK_ROWS    5
#define BRICK_COLS    10
#define BRICK_W       14
#define BRICK_H       8

float paddleX = 62;
float ballX = 80;
float ballY = 100;
float ballVX = 1.5;
float ballVY = -1.6;
int lives = 3;
int score = 0;
int level = 1;
bool bricks[BRICK_ROWS][BRICK_COLS];
bool ballLaunched = false;
unsigned long lastGameUpdate = 0;

// ==================== DRAWING STATE ====================
int lastDrawnMode = -1;
int lastDrawnColor = -1;
int lastDrawnDBTenths = -9999;
int lastDrawnHours = -1;
int lastDrawnMinutes = -1;
int lastDrawnSeconds = -1;
bool lastDrawnSetting = false;
int lastDrawnSetField = -1;

// ==================== LED ====================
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

void updateLED(float db) {
  int idx;
  if      (db <  2) idx = 0;
  else if (db <  4) idx = 1;
  else if (db <  6) idx = 2;
  else if (db <  8) idx = 3;
  else if (db < 10) idx = 4;
  else if (db < 12) idx = 5;
  else if (db < 14) idx = 6;
  else if (db < 16) idx = 7;
  else if (db < 18) idx = 8;
  else if (db < 20) idx = 9;
  else if (db < 22) idx = 10;
  else              idx = 11;
  setColor(ambientColors[idx][0], ambientColors[idx][1], ambientColors[idx][2]);
}

void setAmbientColor() {
  setColor(ambientColors[ambientColor][0],
           ambientColors[ambientColor][1],
           ambientColors[ambientColor][2]);
}

// ==================== MICROPHONES ====================
float readLouderMicrophone() {
  long sumA = 0;
  for (int i = 0; i < SAMPLE_COUNT; i++) {
    sumA += analogRead(MIC_A_PIN);
    delayMicroseconds(200);
  }
  float meanA = sumA / (float)SAMPLE_COUNT;
  float sqA = 0;
  for (int i = 0; i < SAMPLE_COUNT; i++) {
    float d = analogRead(MIC_A_PIN) - meanA;
    sqA += d * d;
    delayMicroseconds(200);
  }
  float rmsA = sqrt(sqA / SAMPLE_COUNT);
  if (rmsA < 0.1) rmsA = 0.1;
  float dBA = 20.0 * log10(rmsA);

  long sumB = 0;
  for (int i = 0; i < SAMPLE_COUNT; i++) {
    sumB += analogRead(MIC_B_PIN);
    delayMicroseconds(200);
  }
  float meanB = sumB / (float)SAMPLE_COUNT;
  float sqB = 0;
  for (int i = 0; i < SAMPLE_COUNT; i++) {
    float d = analogRead(MIC_B_PIN) - meanB;
    sqB += d * d;
    delayMicroseconds(200);
  }
  float rmsB = sqrt(sqB / SAMPLE_COUNT);
  if (rmsB < 0.1) rmsB = 0.1;
  float dBB = 20.0 * log10(rmsB);

  return (dBA > dBB) ? dBA : dBB;
}

void resetBuffer() {
  for (int i = 0; i < BUFFER_SIZE; i++) dBBuffer[i] = 0;
  bufferIndex = 0;
  readingsStored = 0;
  currentDB = averageDB = 0;
}

float updateBuffer(float v) {
  if (readingsStored > 3 && fabs(v - averageDB) > 6.0) v = averageDB;
  dBBuffer[bufferIndex] = v;
  bufferIndex = (bufferIndex + 1) % BUFFER_SIZE;
  if (readingsStored < BUFFER_SIZE) readingsStored++;

  float total = 0, weight = 0;
  int start = (bufferIndex - readingsStored + BUFFER_SIZE) % BUFFER_SIZE;
  for (int i = 0; i < readingsStored; i++) {
    int idx = (start + i) % BUFFER_SIZE;
    total += dBBuffer[idx] * (i + 1);
    weight += (i + 1);
  }
  return weight > 0 ? total / weight : v;
}

// ==================== LOGO + PASSWORD ====================
void drawISLogo() {
  tft.fillScreen(ST77XX_BLACK);
  int cx = 80, cy = 48, size = 62;
  tft.drawRect(cx - size/2, cy - size/2, size, size, ST77XX_WHITE);
  tft.drawRect(cx - size/2 + 3, cy - size/2 + 3, size - 6, size - 6, ST77XX_WHITE);
  tft.setTextSize(3);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(cx - 22, cy - 16);
  tft.print("IS");
  for (int i = -3; i <= 3; i++) {
    int h = 3 + abs(i % 3) * 2;
    tft.drawFastVLine(cx + i * 4, cy + 18 - h/2, h, ST77XX_WHITE);
  }
}

void drawPasswordUI() {
  tft.fillRect(0, 95, 160, 33, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(18, 98);
  tft.print("ENTER CODE:");

  tft.setTextSize(2);
  for (int i = 0; i < PASS_LEN; i++) {
    int x = 28 + i * 28;
    if (i < passIndex) {
      tft.setTextColor(ST77XX_GREEN);
      tft.setCursor(x, 112);
      tft.print(entered[i]);
    } else if (i == passIndex) {
      tft.setTextColor(ST77XX_YELLOW);
      tft.setCursor(x, 112);
      tft.print(currentDigit);
    } else {
      tft.setTextColor(ST77XX_WHITE);
      tft.setCursor(x, 112);
      tft.print("_");
    }
  }
}

// ==================== BREAKOUT ====================
void resetBricks() {
  for (int r = 0; r < BRICK_ROWS; r++)
    for (int c = 0; c < BRICK_COLS; c++)
      bricks[r][c] = true;
}

void startLevel() {
  resetBricks();
  ballX = paddleX + PADDLE_W / 2.0 - BALL_SIZE / 2.0;
  ballY = SCREEN_H - 28;
  ballVX = (level % 2 == 0) ? 1.6 : -1.6;
  ballVY = -1.4 - level * 0.12;
  ballLaunched = false;
}

void startGame() {
  lives = 3;
  score = 0;
  level = 1;
  paddleX = (SCREEN_W - PADDLE_W) / 2.0;
  startLevel();
  mode = MODE_GAME;
  tft.fillScreen(ST77XX_BLACK);
}

void drawGame() {
  // Status bar
  tft.fillRect(0, 0, SCREEN_W, 15, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(3, 3);
  tft.print("Lives:");
  tft.print(lives);
  tft.setCursor(55, 3);
  tft.print("Score:");
  tft.print(score);
  tft.setCursor(115, 3);
  tft.print("Lv:");
  tft.print(level);

  // Clear playfield
  tft.fillRect(0, 15, SCREEN_W, SCREEN_H - 15, ST77XX_BLACK);

  // Bricks
  for (int r = 0; r < BRICK_ROWS; r++) {
    for (int c = 0; c < BRICK_COLS; c++) {
      if (bricks[r][c]) {
        uint16_t col = tft.color565(40 + r * 40, 80 + r * 20, 220 - r * 30);
        tft.fillRect(5 + c * BRICK_W, 18 + r * (BRICK_H + 2), BRICK_W - 1, BRICK_H - 1, col);
      }
    }
  }

  // Paddle
  tft.fillRect((int)paddleX, SCREEN_H - 12, PADDLE_W, PADDLE_H, ST77XX_WHITE);

  // Ball
  tft.fillRect((int)ballX, (int)ballY, BALL_SIZE, BALL_SIZE, ST77XX_YELLOW);
}

void updateGame() {
  if (!ballLaunched) {
    ballX = paddleX + PADDLE_W / 2.0 - BALL_SIZE / 2.0;
    return;
  }

  ballX += ballVX;
  ballY += ballVY;

  // Walls
  if (ballX <= 0) { ballX = 0; ballVX = -ballVX; }
  if (ballX >= SCREEN_W - BALL_SIZE) { ballX = SCREEN_W - BALL_SIZE; ballVX = -ballVX; }
  if (ballY <= 16) { ballY = 16; ballVY = -ballVY; }

  // Paddle
  if (ballY + BALL_SIZE >= SCREEN_H - 12 &&
      ballX + BALL_SIZE > paddleX && ballX < paddleX + PADDLE_W) {
    ballY = SCREEN_H - 12 - BALL_SIZE;
    ballVY = -fabs(ballVY);
    float hit = (ballX + BALL_SIZE/2.0) - (paddleX + PADDLE_W/2.0);
    ballVX = constrain(hit * 0.09, -2.8, 2.8);
  }

  // Missed ball
  if (ballY > SCREEN_H) {
    lives--;
    if (lives <= 0) {
      mode = MODE_SOUND;
      setColor(0, 0, 255);
      drawScreenBase();
      return;
    }
    startLevel();
  }

  // Bricks
  for (int r = 0; r < BRICK_ROWS; r++) {
    for (int c = 0; c < BRICK_COLS; c++) {
      if (!bricks[r][c]) continue;
      int bx = 5 + c * BRICK_W;
      int by = 18 + r * (BRICK_H + 2);

      if (ballX + BALL_SIZE > bx && ballX < bx + BRICK_W &&
          ballY + BALL_SIZE > by && ballY < by + BRICK_H) {
        bricks[r][c] = false;
        ballVY = -ballVY;
        score += 10 * level;

        // Check level complete
        bool left = false;
        for (int rr = 0; rr < BRICK_ROWS && !left; rr++)
          for (int cc = 0; cc < BRICK_COLS; cc++)
            if (bricks[rr][cc]) { left = true; break; }

        if (!left) {
          level++;
          startLevel();
        }
        return;
      }
    }
  }
}

// ==================== SCREEN ====================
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
    if (lastDrawnMode != MODE_OFF) {
      drawISLogo();
      lastDrawnMode = MODE_OFF;
    }
    if (enteringPassword) drawPasswordUI();
    return;
  }

  if (mode == MODE_GAME) return; // drawn in game loop

  int colorIndex = (mode == MODE_AMBIENT) ? ambientColor : getSoundColorIndex(averageDB);
  int dbTenths = (int)(averageDB * 10);

  // Mode line
  if (mode != lastDrawnMode || isSettingTime != lastDrawnSetting) {
    tft.fillRect(45, 28, 110, 12, ST77XX_BLACK);
    tft.setCursor(45, 28);
    tft.setTextColor(ST77XX_GREEN);
    if      (mode == MODE_SOUND)   tft.print("SOUND REACTIVE");
    else if (mode == MODE_AMBIENT) tft.print("AMBIENT LAMP");
    else if (mode == MODE_CLOCK)   tft.print(isSettingTime ? "CLOCK [SET]" : "CLOCK");
    lastDrawnMode = mode;
    lastDrawnSetting = isSettingTime;
  }

  if (mode == MODE_CLOCK) {
    bool dirty = (clockHours != lastDrawnHours || clockMinutes != lastDrawnMinutes ||
                  clockSeconds != lastDrawnSeconds || isSettingTime != lastDrawnSetting ||
                  setField != lastDrawnSetField);

    if (dirty) {
      tft.fillRect(5, 48, 150, 50, ST77XX_BLACK);
      tft.setTextSize(3);
      tft.setCursor(18, 52);

      if (isSettingTime && setField == 0) tft.setTextColor(ST77XX_YELLOW);
      else tft.setTextColor(ST77XX_WHITE);
      if (clockHours < 10) tft.print('0');
      tft.print(clockHours);

      tft.setTextColor(ST77XX_WHITE);
      tft.print(':');

      if (isSettingTime && setField == 1) tft.setTextColor(ST77XX_YELLOW);
      else tft.setTextColor(ST77XX_WHITE);
      if (clockMinutes < 10) tft.print('0');
      tft.print(clockMinutes);

      tft.setTextSize(2);
      tft.setTextColor(ST77XX_CYAN);
      tft.setCursor(110, 60);
      if (clockSeconds < 10) tft.print('0');
      tft.print(clockSeconds);

      tft.setTextSize(1);
      if (isSettingTime) {
        tft.setTextColor(ST77XX_YELLOW);
        tft.setCursor(5, 90);
        tft.print(setField == 0 ? "SET HOURS (press=min)" : "SET MINS (press=hrs)");
      } else {
        tft.fillRect(5, 90, 150, 10, ST77XX_BLACK);
      }

      lastDrawnHours = clockHours;
      lastDrawnMinutes = clockMinutes;
      lastDrawnSeconds = clockSeconds;
      lastDrawnSetField = setField;
    }

    // Mini bar
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(5, 105);
    tft.print("dB:");
    tft.fillRect(30, 105, 40, 10, ST77XX_BLACK);
    tft.setCursor(30, 105);
    tft.setTextColor(ST77XX_YELLOW);
    tft.print(averageDB, 1);

  } else {
    // Sound / Ambient
    if (lastDrawnHours != -1) {
      tft.fillRect(5, 48, 150, 70, ST77XX_BLACK);
      lastDrawnHours = -1;
    }

    bool dirty = (mode == MODE_AMBIENT && colorIndex != lastDrawnColor) ||
                 (mode == MODE_SOUND && dbTenths != lastDrawnDBTenths) ||
                 (mode != lastDrawnMode);

    if (dirty || lastDrawnDBTenths == -9999) {
      tft.setTextSize(1);
      tft.setTextColor(ST77XX_WHITE);
      tft.setCursor(5, 48);
      tft.print("REL dB:");
      tft.fillRect(50, 48, 100, 12, ST77XX_BLACK);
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
    uint16_t barCol = tft.color565(ambientColors[colorIndex][0],
                                   ambientColors[colorIndex][1],
                                   ambientColors[colorIndex][2]);
    if (mode == MODE_SOUND) {
      int w = constrain((int)(averageDB / 22.0 * 146), 0, 146);
      if (w > 0) tft.fillRect(7, 104, w, 9, barCol);
    } else {
      tft.fillRect(7, 104, 146, 9, barCol);
    }
  }
}

int getSoundColorIndex(float db) {
  if (db < 2) return 0;
  if (db < 4) return 1;
  if (db < 6) return 2;
  if (db < 8) return 3;
  if (db < 10) return 4;
  if (db < 12) return 5;
  if (db < 14) return 6;
  if (db < 16) return 7;
  if (db < 18) return 8;
  if (db < 20) return 9;
  if (db < 22) return 10;
  return 11;
}

// ==================== BUTTON ====================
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

        // ----- GAME MODE -----
        if (mode == MODE_GAME) {
          if (dur >= LONG_PRESS_MS) {
            // Long press → Exit game to Sound Reactive
            mode = MODE_SOUND;
            ballLaunched = false;
            setColor(0, 0, 255);
            drawScreenBase();
            updateScreen();
            Serial.println(F("Exited game → Sound Reactive"));
          } else {
            // Short press → Launch ball if not launched
            if (!ballLaunched) ballLaunched = true;
          }
          return;
        }

        // ----- OFF MODE / PASSWORD -----
        if (mode == MODE_OFF) {
          if (!enteringPassword) {
            enteringPassword = true;
            passIndex = 0;
            currentDigit = 0;
            memset(entered, 0, sizeof(entered));
            drawPasswordUI();
          } else {
            // Confirm current digit
            entered[passIndex] = '0' + currentDigit;
            passIndex++;
            if (passIndex >= PASS_LEN) {
              entered[PASS_LEN] = 0;
              if (strcmp(entered, PASSWORD) == 0) {
                enteringPassword = false;
                startGame();                 // Correct password
              } else {
                enteringPassword = false;
                mode = MODE_SOUND;           // Wrong → Sound Reactive
                setColor(0, 0, 255);
                drawScreenBase();
              }
            } else {
              currentDigit = 0;
              drawPasswordUI();
            }
          }
          return;
        }

        // ----- NORMAL MODES (Sound / Ambient / Clock) -----
        if (dur >= LONG_PRESS_MS) {
          if (mode == MODE_CLOCK) {
            isSettingTime = !isSettingTime;
            if (isSettingTime) setField = 0;
            updateScreen();
          }
        } else {
          // Short press
          if (mode == MODE_CLOCK && isSettingTime) {
            setField = 1 - setField;
            updateScreen();
          } else {
            mode = (mode + 1) % 4;   // Sound → Ambient → Clock → Off
            isSettingTime = false;
            enteringPassword = false;

            if (mode == MODE_AMBIENT) {
              ambientColor = 0;
              setAmbientColor();
            } else if (mode == MODE_SOUND) {
              resetBuffer();
              setColor(0, 0, 255);
            } else if (mode == MODE_OFF) {
              setColor(0, 0, 0);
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

// ==================== ENCODER ====================
void checkEncoder() {
  int clk = digitalRead(ENCODER_CLK);
  if (lastCLKState == HIGH && clk == LOW) {
    if (millis() - lastEncoderChange >= ENCODER_DEBOUNCE) {
      lastEncoderChange = millis();
      bool cw = (digitalRead(ENCODER_DT) != clk);

      if (mode == MODE_OFF && enteringPassword) {
        currentDigit = cw ? (currentDigit + 1) % 10 : (currentDigit + 9) % 10;
        drawPasswordUI();
      }
      else if (mode == MODE_AMBIENT) {
        ambientColor = cw ? (ambientColor + 1) % COLOR_COUNT
                          : (ambientColor + COLOR_COUNT - 1) % COLOR_COUNT;
        setAmbientColor();
        updateScreen();
      }
      else if (mode == MODE_CLOCK && isSettingTime) {
        if (setField == 0) {
          clockHours = cw ? (clockHours + 1) % 24 : (clockHours + 23) % 24;
        } else {
          clockMinutes = cw ? (clockMinutes + 1) % 60 : (clockMinutes + 59) % 60;
        }
        clockSeconds = 0;
        lastTick = millis();
        updateScreen();
      }
      else if (mode == MODE_GAME) {
        paddleX += cw ? 5 : -5;
        if (paddleX < 0) paddleX = 0;
        if (paddleX > SCREEN_W - PADDLE_W) paddleX = SCREEN_W - PADDLE_W;
      }
    }
  }
  lastCLKState = clk;
}

// ==================== CLOCK TICK ====================
void updateClock() {
  if (isSettingTime || mode == MODE_GAME) return;
  if (millis() - lastTick >= 1000) {
    lastTick += 1000;
    clockSeconds++;
    if (clockSeconds >= 60) {
      clockSeconds = 0;
      clockMinutes++;
      if (clockMinutes >= 60) {
        clockMinutes = 0;
        clockHours = (clockHours + 1) % 24;
      }
    }
  }
}

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);

  pinMode(RED_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  pinMode(BLUE_PIN, OUTPUT);
  pinMode(ENCODER_CLK, INPUT_PULLUP);
  pinMode(ENCODER_DT, INPUT_PULLUP);
  pinMode(ENCODER_SW, INPUT_PULLUP);

  lastCLKState = digitalRead(ENCODER_CLK);
  lastTick = millis();
  resetBuffer();

  tft.initR(INITR_BLACKTAB);
  tft.setRotation(1);
  drawScreenBase();
  setColor(0, 0, 255);
  updateScreen();

  Serial.println(F("LIGHT MONITOR + BREAKOUT"));
  Serial.println(F("Password: 0224"));
  Serial.println(F("Modes: Sound → Ambient → Clock → Off"));
}

// ==================== MAIN LOOP ====================
void loop() {
  checkEncoderButton();
  checkEncoder();
  updateClock();

  // Sound processing
  if (mode == MODE_SOUND || mode == MODE_CLOCK) {
    if (millis() - lastUpdateTime >= UPDATE_INTERVAL) {
      lastUpdateTime = millis();
      currentDB = readLouderMicrophone();
      averageDB = updateBuffer(currentDB);
      updateLED(averageDB);
      if (mode == MODE_SOUND) updateScreen();
    }
  }

  // Clock screen refresh
  if (mode == MODE_CLOCK) updateScreen();

  // Game loop
  if (mode == MODE_GAME) {
    if (millis() - lastGameUpdate >= 16) {
      lastGameUpdate = millis();
      updateGame();
      drawGame();
    }
  }

  delay(2);
}