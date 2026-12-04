#include <driver/i2s.h>
#include <math.h>

// Arduino Nano ESP32 pins (real GPIO numbers)
#define I2S_SCK  10   // D7  → BCLK
#define I2S_WS   17   // D8  → LRCLK / WS
#define I2S_SD   21   // D10 → DOUT from mic

#define I2S_PORT I2S_NUM_0
#define BUFFER_SIZE 1024

int32_t samples[BUFFER_SIZE];

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("INMP441 on Arduino Nano ESP32 starting...");

  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = 16000,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,   // L/R must be tied to GND
    .communication_format = I2S_COMM_FORMAT_I2S,
    .intr_alloc_flags = 0,
    .dma_buf_count = 8,
    .dma_buf_len = 64,
    .use_apll = false
  };

  i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_SCK,
    .ws_io_num = I2S_WS,
    .data_out_num = -1,
    .data_in_num = I2S_SD
  };

  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
  i2s_zero_dma_buffer(I2S_PORT);

  Serial.println("I2S ready. Speak or clap near the mic...");
}

void loop() {
  size_t bytes_read = 0;
  i2s_read(I2S_PORT, samples, sizeof(samples), &bytes_read, portMAX_DELAY);

  int sample_count = bytes_read / sizeof(int32_t);
  if (sample_count == 0) {
    Serial.println("No data from mic!");
    delay(200);
    return;
  }

  double sum = 0;
  double sumSq = 0;

  for (int i = 0; i < sample_count; i++) {
    int32_t sample = samples[i] >> 8;          // 24-bit data is left-aligned
    sum += sample;
    sumSq += (double)sample * sample;
  }

  double mean = sum / sample_count;
  double rms = sqrt(sumSq / sample_count - mean * mean);
  if (rms < 1.0) rms = 1.0;

  double dB = 20.0 * log10(rms / 8388608.0);   // relative dB

  Serial.print("Sound Level (relative dB): ");
  Serial.println(dB, 1);

  delay(150);
}