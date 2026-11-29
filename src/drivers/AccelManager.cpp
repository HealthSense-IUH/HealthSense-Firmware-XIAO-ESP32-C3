#include "AccelManager.h"
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Arduino.h>
#include "config/config.h"

// ====================
// Trạng thái MPU6050 và thông số đếm bước
// ====================
static Adafruit_MPU6050 mpu;
static bool mpuReady = false;
static volatile bool isMoving = false;
static uint8_t motionStatus = 0;
static unsigned long lastRecentMotionMs = 0;

// Giám sát cử động tay bằng phần mềm trong Pha 1 sàng lọc AFib (20 Hz).
// Lưu ý: Không dùng ngắt Motion phần cứng của MPU6050 vì phải tắt High-Pass Filter để giữ 1g cho phát hiện té ngã;
// khi tắt HPF, ngắt Motion phần cứng luôn so sánh cả trọng lực 1000mg > ngưỡng 16mg và kích hoạt giả liên tục!
#define SCREENING_MOTION_SAMPLE_MS     50UL    // 20 Hz
#define SCREENING_MOTION_SETTLE_MS     1500UL  // Chờ 1.5s đặt tay yên sau khi bấm đo
#define SCREENING_DYNAMIC_MS2_THRESH   2.2f    // ~0.22g gia tốc động
#define SCREENING_SPIKE_MS2_THRESH     3.5f    // ~0.36g giật/vung mạnh tức thời
#define SCREENING_DELTA_MS2_THRESH     2.5f    // ~0.25g xoay/nghiêng cổ tay
#define SCREENING_MOTION_STREAK_THRESH 2       // ~100ms liên tục
static bool screeningMotionArmed = false;
static unsigned long screeningMotionArmedAt = 0;
static unsigned long screeningMotionLastSampleMs = 0;
static bool screeningMotionHasPrev = false;
static float screeningPrevAx = 0.0f;
static float screeningPrevAy = 0.0f;
static float screeningPrevAz = 0.0f;
static uint8_t screeningMotionStreak = 0;

// Đếm bước (peak-trough detection trên độ lớn gia tốc, không bị kẹt khi nghỉ > 1.2s)
#define PEDOMETER_SAMPLE_MS   40      // 25Hz
#define STEP_PEAK_MS2         12.0f   // ~2,2 m/s² trên trọng lực 9,8 m/s²
#define STEP_TROUGH_MS2       10.2f   // Ngưỡng hạ xuống sau đỉnh để chuẩn bị bước tiếp theo
#define STEP_MIN_INTERVAL_MS  270
#define STEP_TROUGH_TIMEOUT_MS 1200
static uint32_t stepCount = 0;
static unsigned long lastStepTime = 0;
static float smoothedAccelMag = 9.81f;
static bool waitingForStepTrough = false;
static bool stepCountingPaused = false;

// ====================
// Trạng thái phát hiện té ngã 3 giai đoạn (Chuẩn logic từ XIAO-nRF52840)
// Giai đoạn 1: Free-fall (Rơi tự do: gia tốc tổng < 0.35g trong >= 20ms)
// Giai đoạn 2: Impact (Va chạm: gia tốc tổng >= 1.8g trong vòng 600ms sau rơi)
// Giai đoạn 3: Immobility (Bất động tối thiểu 1.5s sau va chạm; loại bỏ báo động giả khi vung tay/chạy bộ)
// ====================
#if HS_FALL_TEST_ENABLED
enum FallCheckState : uint8_t {
  FALL_STATE_IDLE = 0,
  FALL_STATE_WAIT_IMPACT,
  FALL_STATE_WAIT_IMMOBILITY
};

static FallCheckState fallState = FALL_STATE_IDLE;
static unsigned long fallStateStartMs = 0;
static unsigned long impactDetectedAt = 0;
static unsigned long fallLastSampleMs = 0;
static float fallPrevAx = 0.0f;
static float fallPrevAy = 0.0f;
static float fallPrevAz = 0.0f;
static uint8_t freeFallSampleCount = 0;
static volatile bool fallEventFlag = false;
static bool fallDetectionEnabled = true;
static uint8_t fallMotionStreak = 0;
#endif

// ====================
// Khởi tạo cảm biến gia tốc
// ====================
bool AccelManager_begin(uint8_t intPin) {
  if (!mpu.begin()) {
    mpuReady = false;
    return false;
  }
  mpuReady = true;

  // Tắt lọc thông cao để giữ nguyên thành phần trọng lực 1g (cần thiết cho phát hiện rơi tự do 0g)
  mpu.setHighPassFilter(MPU6050_HIGHPASS_DISABLE);
  // ±4g: đủ nhạy cho đi bộ / chạy / vung tay mà không bị chạm trần như ±2g
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  // Lọc thông thấp phần cứng 21Hz
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  // Không dùng con quay và cảm biến nhiệt: cho ngủ để tiết kiệm pin tối đa
  mpu.setGyroStandby(true, true, true);
  mpu.setTemperatureStandby(true);

  // Tắt ngắt Motion phần cứng (khi HPF tắt, trọng lực 1g sẽ kích ngắt giả liên tục gây hủy đo AFib ngay lập tức).
  // Cử động tay khi đo sàng lọc được giám sát bằng phần mềm chính xác 20Hz trong AccelManager_process().
  mpu.setMotionInterrupt(false);
  (void)intPin;

  Serial.println("MPU6050 OK (giám sát cử động phần mềm 20Hz + té ngã 3 giai đoạn)!");
#if HS_FALL_TEST_ENABLED
  Serial.printf("[FALL] 3-STAGE FALL DETECTION ARMED: FreeFall < %.2fg -> Impact >= %.2fg (600ms) -> Stillness %lums\n",
                FALL_FREE_FALL_G, FALL_IMPACT_G, FALL_IMMOBILITY_WINDOW_MS);
#endif
  return true;
}

// ====================
// Truy xuất chuyển động và số bước
// ====================
bool AccelManager_isMoving() {
  return lastRecentMotionMs > 0 && (millis() - lastRecentMotionMs) < 1500UL;
}

bool AccelManager_popMotionEvent() {
  bool motionEvent = false;
  if (isMoving) {
    motionEvent = true;
    isMoving = false;
  }
  return motionEvent;
}

void AccelManager_startScreeningMotion() {
  screeningMotionArmed = true;
  screeningMotionArmedAt = millis();
  screeningMotionLastSampleMs = 0;
  screeningMotionHasPrev = false;
  screeningMotionStreak = 0;
  isMoving = false;
}

void AccelManager_stopScreeningMotion() {
  screeningMotionArmed = false;
  screeningMotionHasPrev = false;
  screeningMotionStreak = 0;
  isMoving = false;
}

uint32_t AccelManager_getStepCount() {
  return stepCount;
}

void AccelManager_resetStepCount() {
  stepCount = 0;
  lastStepTime = 0;
  smoothedAccelMag = 9.81f;
  waitingForStepTrough = false;
  stepCountingPaused = false;
}

void AccelManager_setStepCountingPaused(bool paused) {
  stepCountingPaused = paused;
  waitingForStepTrough = false;
}

// ====================
// Truy xuất sự kiện và điều khiển phát hiện té ngã
// ====================
bool AccelManager_popFallEvent() {
#if HS_FALL_TEST_ENABLED
  bool fallEvent = false;
  noInterrupts();
  if (fallEventFlag) {
    fallEvent = true;
    fallEventFlag = false;
  }
  interrupts();
  return fallEvent;
#else
  return false;
#endif
}

void AccelManager_startFallDetection() {
#if HS_FALL_TEST_ENABLED
  fallDetectionEnabled = true;
  fallState = FALL_STATE_IDLE;
  freeFallSampleCount = 0;
  Serial.println("[ACCEL] Fall detection armed");
#endif
}

void AccelManager_stopFallDetection() {
#if HS_FALL_TEST_ENABLED
  fallDetectionEnabled = false;
  fallState = FALL_STATE_IDLE;
  freeFallSampleCount = 0;
#endif
}

bool AccelManager_isFallDetectionEnabled() {
#if HS_FALL_TEST_ENABLED
  return fallDetectionEnabled;
#else
  return false;
#endif
}

/** Lấy mẫu gia tốc 25Hz và đếm bước. */
// ====================
// Tính độ lớn gia tốc và đếm bước chân
// ====================
static void updatePedometer(float mag, unsigned long now) {
  if (stepCountingPaused) return;
  smoothedAccelMag = smoothedAccelMag * 0.65f + mag * 0.35f;

  // Chu trình Đỉnh -> Đáy (Peak-Trough): không bị đứng bộ đếm khi người dùng dừng nghỉ > 1.2s
  if (!waitingForStepTrough) {
    if (smoothedAccelMag > STEP_PEAK_MS2) {
      unsigned long sinceLastStep = now - lastStepTime;
      if (lastStepTime == 0 || sinceLastStep >= STEP_MIN_INTERVAL_MS) {
        stepCount++;
        lastStepTime = now;
        waitingForStepTrough = true;
      }
    }
  } else if (smoothedAccelMag < STEP_TROUGH_MS2 || (now - lastStepTime) > STEP_TROUGH_TIMEOUT_MS) {
    waitingForStepTrough = false;
  }
}

// ====================
// Thuật toán phát hiện té ngã 3 giai đoạn (Free-fall -> Impact -> Immobility)
// Đồng bộ logic chuẩn từ XIAO-nRF52840
// ====================
#if HS_FALL_TEST_ENABLED
static void updateFallDetection(const sensors_event_t &a, float gMag, unsigned long now) {
  if (!fallDetectionEnabled) {
    fallState = FALL_STATE_IDLE;
    freeFallSampleCount = 0;
    return;
  }

  // --- GIAI ĐOẠN 1: Phát hiện rơi tự do (Free-fall) ---
  // Khi rơi tự do, trọng lượng biểu kiến giảm mạnh (gMag < 0.35g liên tục >= 2 mẫu / 20ms)
  if (gMag <= FALL_FREE_FALL_G) {
    freeFallSampleCount++;
    if (freeFallSampleCount >= FALL_FREE_FALL_MIN_SAMPLES) {
      if (fallState == FALL_STATE_IDLE || fallState == FALL_STATE_WAIT_IMPACT) {
        fallState = FALL_STATE_WAIT_IMPACT;
        fallStateStartMs = now;
        Serial.println("[ACCEL] Giai doan 1: Free-fall detected -> Cho va cham (WAIT_IMPACT)");
      }
    }
  } else {
    freeFallSampleCount = 0;
  }

  if (fallState == FALL_STATE_IDLE) {
    return;
  }

  // --- GIAI ĐOẠN 2: Chờ va chạm mặt sàn (Impact Detection trong 600ms) ---
  if (fallState == FALL_STATE_WAIT_IMPACT) {
    // Quá thời gian 600ms mà không có va chạm -> Cú rơi giả / an toàn
    if (now - fallStateStartMs > FALL_IMPACT_TIMEOUT_MS) {
      fallState = FALL_STATE_IDLE;
      fallMotionStreak = 0;
      Serial.println("[ACCEL] Giai doan 2: Khong co va cham sau 600ms -> Bo qua");
    } else if (gMag >= FALL_IMPACT_G) {
      // Va chạm: gia tốc tổng >= 1.8g
      fallState = FALL_STATE_WAIT_IMMOBILITY;
      impactDetectedAt = now;
      fallLastSampleMs = now;
      fallPrevAx = a.acceleration.x;
      fallPrevAy = a.acceleration.y;
      fallPrevAz = a.acceleration.z;
      fallMotionStreak = 0;
      Serial.printf("[ACCEL] Giai doan 2: Phat hien va cham (gMag=%.2f) -> Cho bat dong (WAIT_IMMOBILITY)\n", gMag);
    }
    return;
  }

  // --- GIAI ĐOẠN 3: Chờ bất động (Immobility Window) ---
  if (fallState == FALL_STATE_WAIT_IMMOBILITY) {
    unsigned long timeSinceImpact = now - impactDetectedAt;

    // Trong FALL_SETTLE_MS (500ms) đầu tiên sau va chạm: giai đoạn nảy đập cơ học / hấp thụ xung lực,
    // liên tục cập nhật mẫu gia tốc baseline mà không bắt lỗi cử động
    if (timeSinceImpact < FALL_SETTLE_MS) {
      fallPrevAx = a.acceleration.x;
      fallPrevAy = a.acceleration.y;
      fallPrevAz = a.acceleration.z;
      fallLastSampleMs = now;
      fallMotionStreak = 0;
    } else {
      // Sau thời gian rung chấn: kiểm tra cử động định kỳ mỗi 50ms
      if (now - fallLastSampleMs >= FALL_SAMPLE_INTERVAL_MS) {
        fallLastSampleMs = now;
        float delta = fabsf(a.acceleration.x - fallPrevAx) +
                      fabsf(a.acceleration.y - fallPrevAy) +
                      fabsf(a.acceleration.z - fallPrevAz);
        fallPrevAx = a.acceleration.x;
        fallPrevAy = a.acceleration.y;
        fallPrevAz = a.acceleration.z;

        if (delta > FALL_MOTION_DELTA_THRESH) {
          fallMotionStreak++;
          Serial.printf("[ACCEL] Giai doan 3: Cu dong nhe (delta=%.2f m/s2, streak=%u/%u)\n",
                        delta, fallMotionStreak, FALL_MOTION_STREAK_THRESH);

          // Chỉ khi cử động liên tục >= 4 mẫu (~200ms) chứng tỏ người dùng đang hoạt động bình thường / đứng dậy
          if (fallMotionStreak >= FALL_MOTION_STREAK_THRESH) {
            fallState = FALL_STATE_IDLE;
            fallMotionStreak = 0;
            Serial.printf("[ACCEL] Giai doan 3: Phat hien hoat dong lien tuc (streak>=%u) -> Huy bao dong (Nguoi dung van hoat dong)\n", FALL_MOTION_STREAK_THRESH);
            return;
          }
        } else {
          // Lắng xuống: giảm streak dần
          if (fallMotionStreak > 0) fallMotionStreak--;
        }
      }

      // Nếu đã qua đủ thời gian kiểm tra bất động (FALL_SETTLE_MS + FALL_IMMOBILITY_WINDOW_MS)
      // mà không bị hủy bởi chuỗi cử động liên tục -> Xác nhận té ngã thật sự!
      if (timeSinceImpact >= (FALL_SETTLE_MS + FALL_IMMOBILITY_WINDOW_MS)) {
        fallEventFlag = true;
        fallState = FALL_STATE_IDLE;
        fallMotionStreak = 0;
        Serial.println("[ACCEL] Giai doan 3: Xac nhan bat dong -> TE NGA XAC NHAN! (fallEventFlag=1)");
      }
    }
  }
}
#endif

// ====================
// Lấy mẫu chung cho đếm bước và thử té ngã
// ====================
void AccelManager_process() {
  if (!mpuReady) return;
  static unsigned long lastSensorSampleTime = 0;
  static unsigned long lastPedometerSampleTime = 0;
  unsigned long now = millis();
#if HS_FALL_TEST_ENABLED
  if (now - lastSensorSampleTime < FALL_SAMPLE_MS) return;
#else
  if (now - lastSensorSampleTime < PEDOMETER_SAMPLE_MS) return;
#endif
  lastSensorSampleTime = now;
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  float mag = sqrtf(a.acceleration.x * a.acceleration.x +
                    a.acceleration.y * a.acceleration.y +
                    a.acceleration.z * a.acceleration.z);
  if (now - lastPedometerSampleTime >= PEDOMETER_SAMPLE_MS) {
    lastPedometerSampleTime = now;
    updatePedometer(mag, now);
  }

  // Cập nhật trạng thái đang chuyển động gần đây (cho kiểm tra bất động khi SOS)
  float dynamicAccel = fabsf(mag - 9.80665f);
  if (dynamicAccel > 1.5f) {
    lastRecentMotionMs = now;
  }

  // Giám sát cử động tay 20Hz khi đang đo Pha 1 sàng lọc AFib (sau 1.5s ổn định)
  if (screeningMotionArmed && (now - screeningMotionLastSampleMs >= SCREENING_MOTION_SAMPLE_MS)) {
    screeningMotionLastSampleMs = now;
    if ((now - screeningMotionArmedAt) < SCREENING_MOTION_SETTLE_MS || !screeningMotionHasPrev) {
      screeningPrevAx = a.acceleration.x;
      screeningPrevAy = a.acceleration.y;
      screeningPrevAz = a.acceleration.z;
      screeningMotionHasPrev = true;
      screeningMotionStreak = 0;
    } else {
      float deltaAccel = fabsf(a.acceleration.x - screeningPrevAx) +
                         fabsf(a.acceleration.y - screeningPrevAy) +
                         fabsf(a.acceleration.z - screeningPrevAz);
      screeningPrevAx = a.acceleration.x;
      screeningPrevAy = a.acceleration.y;
      screeningPrevAz = a.acceleration.z;

      if (dynamicAccel >= SCREENING_SPIKE_MS2_THRESH) {
        isMoving = true;
        screeningMotionStreak = 0;
        Serial.printf("[ACCEL] Screening motion spike: dyn=%.2f delta=%.2f m/s2\n", dynamicAccel, deltaAccel);
      } else if (dynamicAccel >= SCREENING_DYNAMIC_MS2_THRESH || deltaAccel >= SCREENING_DELTA_MS2_THRESH) {
        screeningMotionStreak++;
        if (screeningMotionStreak >= SCREENING_MOTION_STREAK_THRESH) {
          isMoving = true;
          screeningMotionStreak = 0;
          Serial.printf("[ACCEL] Screening motion sustained: dyn=%.2f delta=%.2f m/s2\n", dynamicAccel, deltaAccel);
        }
      } else {
        screeningMotionStreak = 0;
      }
    }
  }
#if HS_FALL_TEST_ENABLED
  float gMag = mag / 9.80665f;
  updateFallDetection(a, gMag, now);
  static unsigned long lastFallDebugTime = 0;
  if (now - lastFallDebugTime >= FALL_DEBUG_INTERVAL_MS) {
    lastFallDebugTime = now;
    if (fallState != FALL_STATE_IDLE) {
      const char* stateNames[] = {"IDLE", "WAIT_IMPACT", "WAIT_IMMOBILITY"};
      Serial.printf("[FALL-DATA] A=%.2fg state=%s\n", gMag, stateNames[fallState]);
    }
  }
#endif
}

// ====================
// Log chẩn đoán và ngưỡng chuyển động
// ====================
void AccelManager_printDebug() {
#if HS_LOG_ACCEL_DEBUG
  static unsigned long lastDebugPrint = 0;
  if (!mpuReady || millis() - lastDebugPrint < 1000) return;
  lastDebugPrint = millis();

  Serial.print("[");
  Serial.print(millis());
  Serial.print("] [ACCEL-DBG] isMoving=");
  Serial.print(isMoving ? "1" : "0");
  Serial.print(" | steps=");
  Serial.print(stepCount);
  Serial.print(" | motionStatus=");
  Serial.println(motionStatus);
#endif
}

void AccelManager_setMotionThreshold(uint8_t threshold) {
  if (!mpuReady) return;
  mpu.setMotionDetectionThreshold(threshold);
  Serial.print("[ACCEL] Đã đổi ngưỡng vung tay thành: ");
  Serial.println(threshold);
}
