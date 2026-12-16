#include <Arduino.h>
#include "driver/i2s.h"
#include <dogbot_inferencing.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

// ================= I2S CONFIGURATION =================
#define I2S_PORT      I2S_NUM_0
#define I2S_WS        25
#define I2S_SCK       26
#define I2S_SD        33
#define SAMPLE_RATE   8000

// ================= SLIDING WINDOW & DUAL-CORE MEMORY =
#define SLICE_SIZE    (EI_CLASSIFIER_RAW_SAMPLE_COUNT / 4)

// Buffer for Core 0 (Microphone) to write to
static int16_t sample_buffer[EI_CLASSIFIER_RAW_SAMPLE_COUNT];
static int32_t i2s_slice_buffer[SLICE_SIZE];

// Buffer for Core 1 (AI) to read from
static int16_t inference_buffer[EI_CLASSIFIER_RAW_SAMPLE_COUNT];

// Mutex lock to safely share memory between Core 0 and Core 1
SemaphoreHandle_t audio_mutex;

#define CONFIDENCE_THRESHOLD  0.80f
#define COMMAND_COOLDOWN_MS   900
static unsigned long last_command_time = 0;

// ================= I2S SETUP FUNCTION ================
void setup_i2s() {
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
    .communication_format = I2S_COMM_FORMAT_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 256,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };

  i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_SCK,
    .ws_io_num = I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = I2S_SD
  };

  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_PORT, &pin_config);
}

// ================= EDGE IMPULSE DATA WRAPPER =========
int raw_feature_get_data(size_t offset, size_t length, float *out_ptr) {
  for (size_t i = 0; i < length; i++) {
    // Read from the safely copied inference buffer
    out_ptr[i] = (float)inference_buffer[offset + i];
  }
  return 0;
}

// ================= COMMAND HANDLER ===================
void executeCommand(const char* label, float confidence) {
  Serial.println("\n========================================");
  Serial.printf(">>> DETECTED: [ %s ] (%d%% confidence)\n", label, (int)(confidence * 100));
  Serial.println("========================================");

  if (strcasecmp(label, "hello") == 0)      Serial.println("Action: Bark / Wag Tail / Greet");
  else if (strcasecmp(label, "sit") == 0)   Serial.println("Action: Servo Sit Pose");
  else if (strcasecmp(label, "jump") == 0)  Serial.println("Action: Servo Jump Routine");
  else if (strcasecmp(label, "move") == 0)  Serial.println("Action: Walk Forward");
  else if (strcasecmp(label, "stop") == 0)  Serial.println("Action: Stand Still / Freeze");
  else if (strcasecmp(label, "turn") == 0)  Serial.println("Action: Rotate 90 Degrees");
  else if (strcasecmp(label, "down") == 0)  Serial.println("Action: Lie Flat Pose");
}


// ================= CORE 0: MICROPHONE TASK ===========
// This task lives on Core 0 and NEVER stops listening.
void MicTask(void *pvParameters) {
  while (true) {
    size_t bytes_read = 0;
    i2s_read(I2S_PORT, i2s_slice_buffer, sizeof(i2s_slice_buffer), &bytes_read, portMAX_DELAY);

    // Lock the mutex before touching the shared audio buffer
    if (xSemaphoreTake(audio_mutex, portMAX_DELAY) == pdTRUE) {
      // Shift old data left
      memmove(&sample_buffer[0], &sample_buffer[SLICE_SIZE], (EI_CLASSIFIER_RAW_SAMPLE_COUNT - SLICE_SIZE) * sizeof(int16_t));
      // Add new data to the right
      for (int i = 0; i < SLICE_SIZE; i++) {
        sample_buffer[(EI_CLASSIFIER_RAW_SAMPLE_COUNT - SLICE_SIZE) + i] = (int16_t)(i2s_slice_buffer[i] >> 14);
      }
      xSemaphoreGive(audio_mutex); // Unlock the mutex
    }
  }
}


// ================= CORE 1: AI INFERENCE TASK =========
// This task lives on Core 1 and crunches the AI math.
void AITask(void *pvParameters) {
  while (true) {
    // 1. Lock the mutex, take a quick snapshot of the audio, and unlock
    if (xSemaphoreTake(audio_mutex, portMAX_DELAY) == pdTRUE) {
      memcpy(inference_buffer, sample_buffer, sizeof(sample_buffer));
      xSemaphoreGive(audio_mutex);
    }

    // 2. Wrap the snapshot for Edge Impulse
    signal_t signal;
    signal.total_length = EI_CLASSIFIER_RAW_SAMPLE_COUNT;
    signal.get_data = &raw_feature_get_data;

    // 3. Run the AI
    ei_impulse_result_t result = { 0 };
    EI_IMPULSE_ERROR r = run_classifier(&signal, &result, false);
    if (r != EI_IMPULSE_OK) continue;

    // 4. Find the highest probability
    float max_val = 0.0f;
    int max_idx = -1;
    for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
      if (result.classification[ix].value > max_val) {
        max_val = result.classification[ix].value;
        max_idx = ix;
      }
    }

    // 5. Fire command if valid
    if (max_idx >= 0 && max_val >= CONFIDENCE_THRESHOLD) {
      const char* label = result.classification[max_idx].label;
      if (strcasecmp(label, "noise") != 0) {
        if (millis() - last_command_time > COMMAND_COOLDOWN_MS) {
          executeCommand(label, max_val);
          last_command_time = millis();
        }
      }
    }
    
    // Tiny delay to let the ESP32 watchdog breathe
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}


// ================= SETUP =============================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n--- DogBot Dual-Core AI Engine Starting ---");
  
  setup_i2s();
  
  // Create the digital lock (mutex) for memory sharing
  audio_mutex = xSemaphoreCreateMutex();

  // Boot up Core 0 (The Ear)
  xTaskCreatePinnedToCore(MicTask, "MicTask", 10000, NULL, 1, NULL, 0);
  
  // Boot up Core 1 (The Brain)
  xTaskCreatePinnedToCore(AITask, "AITask", 10000, NULL, 1, NULL, 1);

  Serial.println("--- Dual-Core Parallel Processing Online! ---");
}


// ================= MAIN LOOP =========================
void loop() {
  // We don't need the main loop anymore! 
  // Core 0 and Core 1 are running their own infinite loops in the background.
  vTaskDelay(pdMS_TO_TICKS(1000)); 
}
