#include <Arduino.h>
#include <ESP32Servo.h>
#include "driver/i2s.h"
#include <dogbot_inferencing.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

// ================= HARDWARE PIN MAP =================
#define SERVO_HL 14 // High Left (Front Left)
#define SERVO_HR 19 // High Right (Front Right)
#define SERVO_LL 18 // Low Left (Back Left)
#define SERVO_LR 27 // Low Right (Back Right)

#define ULC_TRIG 32
#define ULC_ECHO 13

#define I2S_WS 25
#define I2S_SCK 26
#define I2S_SD 33

// ================= NEW CALIBRATED HOME ANGLES ============
#define HOME_HL 90   // Front Left
#define HOME_HR 90   // Front Right
#define HOME_LL 97   // Back Left
#define HOME_LR 87   // Back Right

// ================= ABSOLUTE HARDWARE SAFETY LIMITS =======
// Expanded for full movement, but strictly prevents hitting 0 or 180
#define SAFE_MIN 15  
#define SAFE_MAX 165 

// ================= OBJECTS & BUFFERS ================
Servo high_left;
Servo high_right;
Servo low_left;
Servo low_right;

// Tracker variables for smooth motion integration
float curr_HL = HOME_HL;
float curr_HR = HOME_HR;
float curr_LL = HOME_LL;
float curr_LR = HOME_LR;

#define SAMPLE_RATE 8000
#define SLICE_SIZE (EI_CLASSIFIER_RAW_SAMPLE_COUNT / 4)
static int16_t sample_buffer[EI_CLASSIFIER_RAW_SAMPLE_COUNT];
static int32_t i2s_slice_buffer[SLICE_SIZE];
static int16_t inference_buffer[EI_CLASSIFIER_RAW_SAMPLE_COUNT];

SemaphoreHandle_t audio_mutex;
#define CONFIDENCE_THRESHOLD 0.75f
#define COMMAND_COOLDOWN_MS  1500
static unsigned long last_command_time = 0;

enum RobotState {
  STATE_HOME,
  STATE_MOVE,
  STATE_STOP,
  STATE_TURN,
  STATE_SIT,
  STATE_JUMP,
  STATE_HELLO,
  STATE_DOWN
};

volatile RobotState current_state = STATE_HOME;
volatile bool mic_error = false;
volatile int mic_silence_counter = 0;

// ================= VELOCITY-CONTROLLED MOVEMENT =================
void moveLegsSmooth(int target_hl, int target_hr, int target_ll, int target_lr, int duration_ms) {
  float start_hl = curr_HL; float start_hr = curr_HR;
  float start_ll = curr_LL; float start_lr = curr_LR;
  
  int update_interval = 15; 
  int steps = duration_ms / update_interval;
  if (steps <= 0) steps = 1;

  for (int i = 1; i <= steps; i++) {
    float t = (float)i / (float)steps;
    
    // Apply strict global safety constraints to every micro-step
    curr_HL = constrain(start_hl + ((target_hl - start_hl) * t), SAFE_MIN, SAFE_MAX);
    curr_HR = constrain(start_hr + ((target_hr - start_hr) * t), SAFE_MIN, SAFE_MAX);
    curr_LL = constrain(start_ll + ((target_ll - start_ll) * t), SAFE_MIN, SAFE_MAX);
    curr_LR = constrain(start_lr + ((target_lr - start_lr) * t), SAFE_MIN, SAFE_MAX);
    
    high_left.write(round(curr_HL));
    high_right.write(round(curr_HR));
    low_left.write(round(curr_LL));
    low_right.write(round(curr_LR));
    
    delay(update_interval);
  }
}

void setHomeSmooth() {
  moveLegsSmooth(HOME_HL, HOME_HR, HOME_LL, HOME_LR, 250); // Sped up return home
}

// ================= SENSOR READ =======================
int getDistance() {
  digitalWrite(ULC_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(ULC_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULC_TRIG, LOW);
  
  long duration = pulseIn(ULC_ECHO, HIGH, 25000);
  if (duration == 0) return 999;
  return duration * 0.034 / 2;
}

// ================= AI DATA WRAPPER ===================
int raw_feature_get_data(size_t offset, size_t length, float *out_ptr) {
  for (size_t i = 0; i < length; i++) {
    out_ptr[i] = (float)inference_buffer[offset + i];
  }
  return 0;
}

// ================= COMMAND LOGIC =====================
void executeCommand(const char* label) {
  Serial.printf("\n>>> VOICE COMMAND: [ %s ] \n", label);
  
  if (strcasecmp(label, "hello") == 0)      current_state = STATE_HELLO;
  else if (strcasecmp(label, "jump") == 0)  current_state = STATE_JUMP;
  else if (strcasecmp(label, "down") == 0)  current_state = STATE_DOWN;
  else if (strcasecmp(label, "move") == 0)  current_state = STATE_MOVE;
  else if (strcasecmp(label, "stop") == 0)  current_state = STATE_STOP;
  else if (strcasecmp(label, "sit") == 0)   current_state = STATE_SIT;
  else if (strcasecmp(label, "turn") == 0)  current_state = STATE_TURN;
}

// ================= CORE 0: MIC TASK ==================
void MicTask(void *pvParameters) {
  while (true) {
    size_t bytes_read = 0;
    i2s_read(I2S_NUM_0, i2s_slice_buffer, sizeof(i2s_slice_buffer), &bytes_read, portMAX_DELAY);

    if (bytes_read == 0 || i2s_slice_buffer[0] == 0) {
      mic_silence_counter++;
      if (mic_silence_counter > 50) mic_error = true;
    } else {
      mic_silence_counter = 0;
      mic_error = false;
    }

    if (xSemaphoreTake(audio_mutex, portMAX_DELAY) == pdTRUE) {
      memmove(&sample_buffer[0], &sample_buffer[SLICE_SIZE], (EI_CLASSIFIER_RAW_SAMPLE_COUNT - SLICE_SIZE) * sizeof(int16_t));
      for (int i = 0; i < SLICE_SIZE; i++) {
        sample_buffer[(EI_CLASSIFIER_RAW_SAMPLE_COUNT - SLICE_SIZE) + i] = (int16_t)(i2s_slice_buffer[i] >> 14);
      }
      xSemaphoreGive(audio_mutex);
    }
  }
}

// ================= CORE 1: AI TASK ===================
void AITask(void *pvParameters) {
  while (true) {
    if (mic_error) { vTaskDelay(pdMS_TO_TICKS(500)); continue; }

    if (xSemaphoreTake(audio_mutex, portMAX_DELAY) == pdTRUE) {
      memcpy(inference_buffer, sample_buffer, sizeof(sample_buffer));
      xSemaphoreGive(audio_mutex);
    }

    signal_t signal;
    signal.total_length = EI_CLASSIFIER_RAW_SAMPLE_COUNT;
    signal.get_data = &raw_feature_get_data;

    ei_impulse_result_t result = { 0 };
    EI_IMPULSE_ERROR r = run_classifier(&signal, &result, false);
    if (r != EI_IMPULSE_OK) continue;

    float max_val = 0.0f;
    int max_idx = -1;
    for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
      if (result.classification[ix].value > max_val) {
        max_val = result.classification[ix].value;
        max_idx = ix;
      }
    }

    if (max_idx >= 0 && max_val >= CONFIDENCE_THRESHOLD) {
      const char* label = result.classification[max_idx].label;
      if (strcasecmp(label, "noise") != 0) {
        if (millis() - last_command_time > COMMAND_COOLDOWN_MS) {
          executeCommand(label);
          last_command_time = millis();
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ================= SETUP =============================
void setup() {
  Serial.begin(115200);
  
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  
  high_left.attach(SERVO_HL, 500, 2400);
  high_right.attach(SERVO_HR, 500, 2400);
  low_left.attach(SERVO_LL, 500, 2400);
  low_right.attach(SERVO_LR, 500, 2400);
  
  // Snap exactly at home on boot
  high_left.write(HOME_HL); high_right.write(HOME_HR);
  low_left.write(HOME_LL); low_right.write(HOME_LR);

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
  i2s_driver_install(I2S_NUM_0, &i2s_config, 0, NULL);
  i2s_set_pin(I2S_NUM_0, &pin_config);

  audio_mutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(MicTask, "MicTask", 10000, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(AITask, "AITask", 10000, NULL, 1, NULL, 1);
}

// ================= MAIN BEHAVIOR LOOP ================
void loop() {
  
  // 1. MIC FAILURE SAFEGUARD
  if (mic_error) {
    Serial.println("ERR: Mic Offline! Waving SOS...");
    moveLegsSmooth(45, HOME_HR, HOME_LL, HOME_LR, 200); 
    moveLegsSmooth(135, HOME_HR, HOME_LL, HOME_LR, 200); 
    return;
  }

  // 2. STATE MACHINE
  switch (current_state) {
    
    case STATE_HOME: {
      setHomeSmooth();
      
      // 3-Reading Evasion Dodge
      int d1 = getDistance();
      if (d1 <= 3 && d1 > 0) {
        delay(50);
        int d2 = getDistance();
        if (d2 <= 3 && d2 > 0) {
          delay(50);
          int d3 = getDistance();
          if (d3 <= 3 && d3 > 0) {
            Serial.println("Object too close! Backing up...");
            for(int step = 0; step < 2; step++) {
              moveLegsSmooth(HOME_HL + 30, HOME_HR - 30, HOME_LL + 30, HOME_LR - 30, 200);
              moveLegsSmooth(HOME_HL - 30, HOME_HR + 30, HOME_LL - 30, HOME_LR + 30, 200);
            }
            setHomeSmooth();
          }
        }
      }
      break;
    }

    case STATE_STOP:
      setHomeSmooth();
      current_state = STATE_HOME;
      break;

    case STATE_MOVE:
      // Real Dog Stretch: Front out -> Home -> Back out -> Home
      Serial.println("Stretching naturally...");
      
      // Part 1: Front paws extend forward (fast but smooth)
      moveLegsSmooth(HOME_HL - 60, HOME_HR + 60, HOME_LL, HOME_LR, 350); 
      delay(300); 
      setHomeSmooth(); // Return to standing
      delay(200);

      // Part 2: Back paws extend backward
      moveLegsSmooth(HOME_HL, HOME_HR, HOME_LL + 60, HOME_LR - 60, 350); 
      delay(400); // Hold the back stretch slightly longer
      setHomeSmooth(); // Return to standing
      
      current_state = STATE_HOME;
      break;

    case STATE_TURN:
      // The Stable Dance (Sped up for natural energy)
      Serial.println("Dancing!");
      for (int i = 0; i < 4; i++) {
        if (current_state != STATE_TURN) break;
        moveLegsSmooth(HOME_HL - 30, HOME_HR + 30, HOME_LL - 30, HOME_LR + 30, 200);
        moveLegsSmooth(HOME_HL + 30, HOME_HR - 30, HOME_LL + 30, HOME_LR - 30, 200);
      }
      setHomeSmooth();
      current_state = STATE_HOME;
      break;

    case STATE_SIT:
      // Front legs straight, back legs tuck under to squat (faster drop)
      moveLegsSmooth(HOME_HL, HOME_HR, HOME_LL - 55, HOME_LR + 55, 300);
      delay(100);
      break;

    case STATE_JUMP: {
      Serial.println("JUMP: Fast & Safe Sequence...");
      
      setHomeSmooth();
      delay(100);

      // Wind-up: Faster crouch
      moveLegsSmooth(HOME_HL + 45, HOME_HR - 45, HOME_LL - 45, HOME_LR + 45, 300);
      delay(250); 

      // Launch: Fast snap (100ms) but completely protected by 15-165 bounds
      moveLegsSmooth(HOME_HL - 35, HOME_HR + 35, HOME_LL + 35, HOME_LR - 35, 100);
      delay(500); // Land

      setHomeSmooth();
      current_state = STATE_HOME;
      break;
    }

    case STATE_HELLO:
      // Lower back legs slightly for balance
      moveLegsSmooth(HOME_HL, HOME_HR, HOME_LL - 25, HOME_LR + 25, 250);
      
      // Wave Front Right arm HIGH (Pushes toward 160 degrees)
      for (int i = 0; i < 3; i++) {
        if (current_state != STATE_HELLO) break;
        // Sweeps UP and FORWARD high into the air
        moveLegsSmooth(HOME_HL, HOME_HR + 60, HOME_LL - 25, HOME_LR + 25, 200); 
        // Sweeps slightly back down
        moveLegsSmooth(HOME_HL, HOME_HR + 10, HOME_LL - 25, HOME_LR + 25, 200);  
      }
      setHomeSmooth();
      current_state = STATE_HOME;
      break;

    case STATE_DOWN: {
      // Force Absolute Limits to lay completely flat on the belly
      // Front goes forward (15/165), Back tucks under perfectly (15/165)
      moveLegsSmooth(15, 165, 15, 165, 450);
      
      int trigger_count = 0;
      while (current_state == STATE_DOWN) {
        int dist = getDistance();
        if (dist < 10 && dist > 0) { 
          trigger_count++;
          if (trigger_count >= 3) {
            Serial.println("Proximity Alert! Standing Up!");
            current_state = STATE_HOME;
          }
        } else {
          trigger_count = 0;
        }
        delay(200);
      }
      break;
    }
  }
}
