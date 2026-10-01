/*
 * RedStick 圆屏电子水平仪（带蜂鸣）
 * 硬件：ESP32-C3 Super Mini + GC9A01 1.28" 圆屏 + MPU6050 + 3.3V 有源蜂鸣器
 * 传感器：MPU6050（也自动识别 ADXL345 / LIS3DH，换传感器不用改代码）
 *
 * Arduino IDE 2.x：
 *   开发板 = ESP32C3 Dev Module（esp32 by Espressif，3.x 版）
 *   USB CDC On Boot = Enabled（不开的话串口监视器看不到输出）
 *   库：GFX Library for Arduino（作者 moononournation）
 * 所有可调参数都在 config.h
 */

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <Arduino_GFX_Library.h>
#include "config.h"

static Arduino_DataBus *bus = new Arduino_ESP32SPI(
    TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED);
static Arduino_GFX *gfx = new Arduino_GC9A01(bus, TFT_RST, TFT_ROTATION, true);
static Arduino_Canvas *canvas = new Arduino_Canvas(SCREEN_W, SCREEN_H, gfx, 0, 0);

static Preferences prefs;

enum ImuType { IMU_NONE, IMU_ADXL345, IMU_LIS3DH, IMU_MPU6050 };
static ImuType imu_type = IMU_NONE;
static uint8_t imu_addr = 0;

static float roll_f = 0;
static float pitch_f = 0;
static float off_roll = 0;
static float off_pitch = 0;
static bool in_level = false;
static bool btn_was_down = false;

static const uint16_t COL_BG        = 0x0000;
static const uint16_t COL_RING      = 0x4A69;
static const uint16_t COL_MARK      = 0x07E0;
static const uint16_t COL_FACE_OK   = 0x07E0;
static const uint16_t COL_FACE_TILT = 0xEF7D;
static const uint16_t COL_NUM       = 0x0000;
static const uint16_t COL_TRACK     = 0x2945;
static const uint16_t COL_TRACK_ED  = 0x6B6D;
static const uint16_t COL_BUBBLE    = 0xFFFF;
static const uint16_t COL_OK        = 0x07E0;
static const uint16_t COL_TEXT      = 0xEF7D;
static const uint16_t COL_DIM       = 0x8410;
static const uint16_t COL_WARN      = 0xFDA0;

// ===== 蜂鸣：美沃奇式渐进接近提示 =====
// 越接近水平，"滴"声越密；到位时放专属到位音。
// 有源蜂鸣器只有单一音调，靠「时长 + 快慢」做出层次（做不出音调高低变化）。
#define BEEP_CLICK_MS   22     // 接近提示的单次短滴时长
#define BEEP_NEAR1_DEG  10.0f  // 进入提示区的角度（慢速滴）
#define BEEP_NEAR2_DEG  5.0f   // 进入密集区的角度（快速滴）
#define BEEP_GAP_SLOW   520    // 慢速间隔 ms
#define BEEP_GAP_FAST   190    // 快速间隔 ms

static void beep(uint16_t ms) {
  digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_HIGH ? HIGH : LOW);
  delay(ms);
  digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_HIGH ? LOW : HIGH);
}

static void buzzer_set(bool on) {
  bool level = BUZZER_ACTIVE_HIGH ? on : !on;
  digitalWrite(BUZZER_PIN, level ? HIGH : LOW);
}

static uint32_t buzz_off_ms = 0;   // 到点关掉当前这一声
static uint32_t buzz_next_ms = 0;  // 到点发下一个接近提示
static uint32_t buzz_hold_ms = 0;  // 到位音期间抑制接近提示

// 每帧调用：该关就关，非阻塞
static void buzzer_tick() {
  uint32_t now = millis();
  if (buzz_off_ms && (int32_t)(now - buzz_off_ms) >= 0) {
    buzzer_set(false);
    buzz_off_ms = 0;
  }
}

// 非阻塞发一个短"滴"，按 gap_ms 节流
static void buzz_click(uint16_t on_ms, uint16_t gap_ms) {
  uint32_t now = millis();
  if (now < buzz_hold_ms) return;
  if (buzz_off_ms) return;
  if (buzz_next_ms && (int32_t)(now - buzz_next_ms) < 0) return;
  buzzer_set(true);
  buzz_off_ms = now + on_ms;
  buzz_next_ms = now + gap_ms;
}

// 到位音：短-长「哒—叮」，明显区别于接近的短滴（进入水平时响一次）
static void buzz_target() {
  beep(80);
  delay(55);
  beep(190);
  uint32_t now = millis();
  buzz_next_ms = now + 300;
  buzz_hold_ms = now + 300;
  buzz_off_ms = 0;
}

static bool i2c_write(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool i2c_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static bool i2c_probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static const char *imu_name() {
  switch (imu_type) {
    case IMU_ADXL345: return "ADXL345";
    case IMU_LIS3DH:  return "LIS3DH";
    case IMU_MPU6050: return "MPU6050";
    default:          return "NONE";
  }
}

static bool imu_begin() {
  uint8_t id = 0;

  if (i2c_probe(0x53) && i2c_read(0x53, 0x00, &id, 1) && id == 0xE5) {
    imu_type = IMU_ADXL345;
    imu_addr = 0x53;
    i2c_write(imu_addr, 0x2C, 0x0A);  // 100 Hz
    i2c_write(imu_addr, 0x31, 0x00);  // ±2g
    i2c_write(imu_addr, 0x2D, 0x08);  // 测量模式
    Serial.println("传感器：ADXL345 三轴加速度");
    return true;
  }

  const uint8_t lis_addr[] = {0x18, 0x19};
  for (uint8_t a : lis_addr) {
    if (i2c_probe(a) && i2c_read(a, 0x0F, &id, 1) && id == 0x33) {
      imu_type = IMU_LIS3DH;
      imu_addr = a;
      i2c_write(imu_addr, 0x20, 0x57);  // 100 Hz，三轴开
      i2c_write(imu_addr, 0x23, 0x88);  // 高分辨率 ±2g
      Serial.printf("传感器：LIS3DH 三轴加速度  addr=0x%02X\n", a);
      return true;
    }
  }

  const uint8_t mpu_addr[] = {0x68, 0x69};
  for (uint8_t a : mpu_addr) {
    if (!i2c_probe(a)) continue;
    if (!i2c_read(a, 0x75, &id, 1)) continue;
    // MPU6050=0x68, MPU6500/9250=0x70, MPU9255=0x71
    if (id != 0x68 && id != 0x70 && id != 0x71 && id != 0x72) continue;
    imu_addr = a;
    i2c_write(a, 0x6B, 0x80);
    delay(100);
    i2c_write(a, 0x6B, 0x00);
    i2c_write(a, 0x1C, 0x00);
    i2c_write(a, 0x1A, 0x03);
    delay(50);
    imu_type = IMU_MPU6050;
    Serial.printf("传感器：MPU6050  addr=0x%02X  WHO_AM_I=0x%02X\n", a, id);
    return true;
  }

  Serial.println("未找到加速度计。请买 ADXL345 / LIS3DH / MPU6050，不要买纯陀螺仪");
  return false;
}

static bool imu_read_accel(float &ax, float &ay, float &az) {
  uint8_t b[6];
  int16_t x, y, z;

  if (imu_type == IMU_ADXL345) {
    if (!i2c_read(imu_addr, 0x32, b, 6)) return false;
    x = (int16_t)(b[0] | (b[1] << 8));
    y = (int16_t)(b[2] | (b[3] << 8));
    z = (int16_t)(b[4] | (b[5] << 8));
    ax = x / 256.0f;
    ay = y / 256.0f;
    az = z / 256.0f;
    return true;
  }

  if (imu_type == IMU_LIS3DH) {
    if (!i2c_read(imu_addr, 0x28 | 0x80, b, 6)) return false;
    x = (int16_t)(b[0] | (b[1] << 8));
    y = (int16_t)(b[2] | (b[3] << 8));
    z = (int16_t)(b[4] | (b[5] << 8));
    ax = x / 16384.0f;
    ay = y / 16384.0f;
    az = z / 16384.0f;
    return true;
  }

  if (imu_type == IMU_MPU6050) {
    if (!i2c_read(imu_addr, 0x3B, b, 6)) return false;
    x = (int16_t)((b[0] << 8) | b[1]);
    y = (int16_t)((b[2] << 8) | b[3]);
    z = (int16_t)((b[4] << 8) | b[5]);
    ax = x / 16384.0f;
    ay = y / 16384.0f;
    az = z / 16384.0f;
    return true;
  }

  return false;
}

static void apply_axes(float &roll, float &pitch) {
#if SWAP_AXES
  float tmp = roll;
  roll = pitch;
  pitch = tmp;
#endif
#if INVERT_ROLL
  roll = -roll;
#endif
#if INVERT_PITCH
  pitch = -pitch;
#endif
}

static bool imu_read_tilt(float &roll, float &pitch) {
  float ax, ay, az;
  if (!imu_read_accel(ax, ay, az)) return false;
  roll = atan2f(ay, az) * RAD_TO_DEG;
  pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  apply_axes(roll, pitch);
  return true;
}

static void load_offsets() {
  prefs.begin("level", true);
  off_roll = prefs.getFloat("or", 0);
  off_pitch = prefs.getFloat("op", 0);
  prefs.end();
}

static void save_offsets() {
  prefs.begin("level", false);
  prefs.putFloat("or", off_roll);
  prefs.putFloat("op", off_pitch);
  prefs.end();
}

static bool calibrate_now() {
  float r, p;
  float sr = 0, sp = 0;
  uint8_t ok = 0;
  for (int i = 0; i < 40; i++) {
    if (imu_read_tilt(r, p)) {
      sr += r;
      sp += p;
      ok++;
    }
    delay(15);
  }
  if (ok < 10) {
    Serial.println("校准失败：加速度计读数不够");
    return false;
  }
  off_roll = sr / ok;
  off_pitch = sp / ok;
  save_offsets();
  beep(40);
  delay(80);
  beep(40);
  Serial.printf("校准完成  off_roll=%.3f  off_pitch=%.3f\n", off_roll, off_pitch);
  return true;
}

// 外圈刻度环：一圈短刻度 + 四个绿色水平标记
static void draw_static_rings() {
  canvas->fillScreen(COL_BG);
  for (int deg = 0; deg < 360; deg += 6) {
    float rad = deg * DEG_TO_RAD;
    float c = cosf(rad), s = sinf(rad);
    int r0 = 108, r1 = 118;
    if (deg % 30 == 0) r0 = 100;
    if (deg % 90 == 0) { r0 = 96; r1 = 120; }
    int x0 = CX + (int)(c * r0), y0 = CY + (int)(s * r0);
    int x1 = CX + (int)(c * r1), y1 = CY + (int)(s * r1);
    canvas->drawLine(x0, y0, x1, y1, deg % 90 == 0 ? COL_MARK : COL_RING);
    if (deg % 90 == 0) {
      canvas->drawLine(x0 + 1, y0, x1 + 1, y1, COL_MARK);
      canvas->drawLine(x0 - 1, y0, x1 - 1, y1, COL_MARK);
    }
  }
  canvas->drawCircle(CX, CY, 100, COL_RING);
  // 四角绿色水平块（左右 + 上下）
  for (int a = 0; a < 4; a++) {
    float rad = a * 90 * DEG_TO_RAD;
    int bx = CX + (int)(cosf(rad) * 88);
    int by = CY + (int)(sinf(rad) * 88);
    canvas->fillCircle(bx, by, 6, COL_MARK);
    canvas->drawCircle(bx, by, 6, COL_BG);
  }
}

static void draw_frame(float roll, float pitch, float mag, bool leveled) {
  draw_static_rings();

  // 中央表盘：水平变绿，倾斜为浅色
  uint16_t face = leveled ? COL_FACE_OK : COL_FACE_TILT;
  canvas->fillCircle(CX, CY, 80, face);
  canvas->drawCircle(CX, CY, 80, COL_RING);
  canvas->drawCircle(CX, CY, 78, COL_RING);

  // 中间大号角度数字（整数度），按实际宽度居中
  int deg_i = (int)lroundf(mag);
  char num[12];
  snprintf(num, sizeof(num), "%d", deg_i);
  int16_t x1, y1;
  uint16_t w, h;
  canvas->setTextSize(6);
  canvas->getTextBounds(num, 0, 0, &x1, &y1, &w, &h);
  int num_x = CX - (int)w / 2 - x1;
  int num_y = 74;
  canvas->setCursor(num_x, num_y);
  canvas->setTextColor(COL_NUM);
  canvas->print(num);
  // 度数符号小圆圈，贴在数字右上角
  int deg_cx = num_x + (int)w + 16;
  int deg_cy = num_y + 8;
  canvas->drawCircle(deg_cx, deg_cy, 6, COL_NUM);
  canvas->drawCircle(deg_cx, deg_cy, 5, COL_NUM);

  // 横向气泡管
  int track_w = 112, track_h = 30;
  int tx = CX - track_w / 2, ty = 138;
  canvas->fillRoundRect(tx, ty, track_w, track_h, track_h / 2, COL_TRACK);
  canvas->drawRoundRect(tx, ty, track_w, track_h, track_h / 2, COL_TRACK_ED);
  // 中央刻线
  canvas->drawFastVLine(CX, ty + 4, track_h - 8, COL_MARK);

  // 气泡随 roll 移动
  float range = track_w / 2.0f - 14.0f;
  float bx = roll * 6.0f;
  if (bx > range) bx = range;
  if (bx < -range) bx = -range;
  int px = CX + (int)lroundf(bx);
  canvas->fillCircle(px, ty + track_h / 2, 11, leveled ? COL_MARK : COL_BUBBLE);
  canvas->drawCircle(px, ty + track_h / 2, 11, COL_TRACK_ED);

  canvas->flush();
}

void setup() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, BUZZER_ACTIVE_HIGH ? LOW : HIGH);
  pinMode(BTN_CAL, INPUT_PULLUP);
  if (TFT_BL >= 0) {
    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, HIGH);
  }

  Serial.begin(115200);
  delay(200);
  Serial.println("圆形屏幕水平仪启动");

  if (!gfx->begin(40000000)) {
    Serial.println("屏幕初始化失败，检查 SPI 接线");
  }
  canvas->begin();
  gfx->fillScreen(COL_BG);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  if (!imu_begin()) {
    gfx->setCursor(28, 110);
    gfx->setTextColor(COL_WARN);
    gfx->print("IMU FAIL");
    Serial.println("加速度计初始化失败，检查 I2C。请用 ADXL345 / LIS3DH / MPU6050");
    while (true) {
      beep(120);
      delay(800);
    }
  }

  load_offsets();

#if AUTO_CAL_ON_FLASH
  // __DATE__ __TIME__ changes on every compile, so a stored mismatch means a fresh flash
  static const char BUILD_ID[] = __DATE__ " " __TIME__;
  prefs.begin("level", true);
  String last_build = prefs.getString("build", "");
  prefs.end();
  if (last_build != BUILD_ID) {
    gfx->fillScreen(COL_BG);
    gfx->setTextSize(3);
    gfx->setTextColor(COL_TEXT);
    gfx->setCursor(39, 108);
    gfx->print("KEEP FLAT");
    Serial.printf("新固件首次开机，%d ms 后把当前姿态设为 0 度，请保持放平\n", AUTO_CAL_SETTLE_MS);
    delay(AUTO_CAL_SETTLE_MS);
    if (calibrate_now()) {
      prefs.begin("level", false);
      prefs.putString("build", BUILD_ID);
      prefs.end();
    }
  }
#endif

  beep(50);
  Serial.printf("已载入偏移  sensor=%s  roll=%.3f pitch=%.3f\n",
                imu_name(), off_roll, off_pitch);
  Serial.println("校准：GPIO7 对地，或串口发送 c");
}

void loop() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == 'c' || ch == 'C') calibrate_now();
  }

  bool btn_down = digitalRead(BTN_CAL) == LOW;
  if (btn_down && !btn_was_down) {
    delay(30);
    if (digitalRead(BTN_CAL) == LOW) calibrate_now();
  }
  btn_was_down = btn_down;

  float roll, pitch;
  if (!imu_read_tilt(roll, pitch)) {
    delay(10);
    return;
  }

  roll -= off_roll;
  pitch -= off_pitch;

  static bool primed = false;
  if (!primed) {
    roll_f = roll;
    pitch_f = pitch;
    primed = true;
  } else {
    roll_f = FILTER_ALPHA * roll_f + (1.0f - FILTER_ALPHA) * roll;
    pitch_f = FILTER_ALPHA * pitch_f + (1.0f - FILTER_ALPHA) * pitch;
  }

  float mag = sqrtf(roll_f * roll_f + pitch_f * pitch_f);
  bool now_level = in_level ? (mag < LEVEL_LEAVE_DEG) : (mag < LEVEL_ENTER_DEG);

  buzzer_tick();
  if (now_level && !in_level) {
    buzz_target();  // 刚进入水平：到位音
  } else if (!now_level) {
    // 未到位：按接近程度渐进提示（越近越快）
    if (mag < BEEP_NEAR2_DEG) {
      buzz_click(BEEP_CLICK_MS, BEEP_GAP_FAST);
    } else if (mag < BEEP_NEAR1_DEG) {
      buzz_click(BEEP_CLICK_MS, BEEP_GAP_SLOW);
    }
  }
  in_level = now_level;

  draw_frame(roll_f, pitch_f, mag, in_level);
  delay(16);
}
