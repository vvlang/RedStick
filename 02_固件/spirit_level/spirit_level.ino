/*
 * RedStick 圆屏电子水平仪（优化版：3D 向量校准 + 自适应卡尔曼滤波 + 0°/45°/90° + 0.1° 精度）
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
#include <math.h>
#include "config.h"
#include "boot_logo.h"

// ===== 显示对象 =====
static Arduino_DataBus *bus = new Arduino_ESP32SPI(
    TFT_DC, TFT_CS, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED);
static Arduino_GFX *gfx = new Arduino_GC9A01(bus, TFT_RST, TFT_ROTATION, true);
static Arduino_Canvas *canvas = new Arduino_Canvas(SCREEN_W, SCREEN_H, gfx, 0, 0);

static Preferences prefs;

// ===== IMU 状态 =====
enum ImuType { IMU_NONE, IMU_ADXL345, IMU_LIS3DH, IMU_MPU6050 };
static ImuType imu_type = IMU_NONE;
static uint8_t imu_addr = 0;
static uint8_t imu_fail_cnt = 0;
static bool imu_lost = false;
static uint32_t imu_last_retry_ms = 0;

// ===== 硬件三轴零偏（消除 MPU6050 芯片本身的 Zero-G Offset，单位 g） =====
static float bias_x = 0.0f, bias_y = 0.0f, bias_z = 0.0f;
static float cal_p1[3] = {0, 0, 0}, cal_p2[3] = {0, 0, 0}, cal_p3[3] = {0, 0, 0};
static uint8_t cal_pose_mask = 0;

// ===== 3D 最短弧旋转校准（无万向节死锁：平放、侧立靠墙、任意滚转角校准均精确） =====
// 使用 Rodrigues 最短弧旋转：a_cal = a + (v × a) + (1 / (1 + c)) * (v × (v × a))
static float cal_vx = 0.0f, cal_vy = 0.0f, cal_vz = 0.0f;
static float cal_c = 1.0f;
static float cal_deg = 0.0f;  // 仅用于串口打印校准补偿角（度）

// ===== 自适应 1D 卡尔曼滤波器（三轴重力向量） =====
struct AxisKalman {
  float x;       // 估计值
  float p;       // 估计协方差
  bool primed;
};
static AxisKalman kf_ax = {0, 1.0f, false};
static AxisKalman kf_ay = {0, 1.0f, false};
static AxisKalman kf_az = {1.0f, 1.0f, false};

// ===== 测量与 UI 状态 =====
static int active_target = 0;       // 当前锁定目标角：0 / 45 / 90
static bool in_level = false;
static bool btn_was_down = false;
static bool serial_stream = false;
static uint32_t last_stream_ms = 0;
static float shown_val_10 = 0.0f;   // 显示用 0.1° 滞回缓存（单位 0.1°）

// ===== 预计算静态刻度表（避免每帧重复算 60 次三角函数） =====
struct TickLine {
  int16_t x0, y0, x1, y1;
  uint8_t kind;  // 0=普通 6°, 1=30°, 2=90°主刻度, 3=45°副刻度
};
static TickLine tick_cache[60];
static int16_t mark_x[4], mark_y[4];
static int16_t mark45_x[4], mark45_y[4];

// ===== 配色（RGB565） =====
static const uint16_t COL_BG        = 0x0000;
static const uint16_t COL_RING      = 0x4A69;
static const uint16_t COL_MARK      = 0x07E0;  // 亮绿
static const uint16_t COL_MARK45    = 0xFD20;  // 琥珀橙（45° 标记）
static const uint16_t COL_FACE_OK   = 0x07E0;  // 到位绿底
static const uint16_t COL_FACE_TILT = 0xEF7D;  // 倾斜浅灰白底
static const uint16_t COL_NUM       = 0x0000;
static const uint16_t COL_SUB_OK    = 0x0320;  // 绿底上的深绿副标题
static const uint16_t COL_SUB_TILT  = 0x528A;  // 浅底上的深灰副标题
static const uint16_t COL_TRACK     = 0x2945;
static const uint16_t COL_TRACK_ED  = 0x6B6D;
static const uint16_t COL_BUBBLE    = 0xFFFF;
static const uint16_t COL_TEXT      = 0xEF7D;
static const uint16_t COL_WARN      = 0xFDA0;
static const uint16_t COL_ERR       = 0xF800;

// ===== 蜂鸣器（非阻塞接近提示 + 到位音） =====
static uint32_t buzz_off_ms = 0;
static uint32_t buzz_next_ms = 0;
static uint32_t buzz_hold_ms = 0;
static bool buzz_active = false;

static void buzzer_set(bool on) {
  bool level = BUZZER_ACTIVE_HIGH ? on : !on;
  digitalWrite(BUZZER_PIN, level ? HIGH : LOW);
}

static void beep(uint16_t ms) {
  buzzer_set(true);
  delay(ms);
  buzzer_set(false);
  buzz_active = false;
}

static void buzzer_tick() {
  uint32_t now = millis();
  if (buzz_active && (int32_t)(now - buzz_off_ms) >= 0) {
    buzzer_set(false);
    buzz_active = false;
  }
}

static void buzz_click(uint16_t on_ms, uint16_t gap_ms) {
  uint32_t now = millis();
  if (buzz_hold_ms && (int32_t)(now - buzz_hold_ms) < 0) return;
  if (buzz_active) return;
  if (buzz_next_ms && (int32_t)(now - buzz_next_ms) < 0) return;
  buzzer_set(true);
  buzz_active = true;
  buzz_off_ms = now + on_ms;
  buzz_next_ms = now + gap_ms;
}

// 到位音：短-长「哒—叮」，明显区别于接近的短滴
static void buzz_target() {
  beep(80);
  delay(55);
  beep(190);
  uint32_t now = millis();
  buzz_next_ms = now + 300;
  buzz_hold_ms = now + 300;
  buzz_active = false;
}

// ===== 屏幕居中文字辅助 =====
static void draw_centered_text(Arduino_GFX *target, const char *str, int y,
                               uint8_t size, uint16_t color) {
  int16_t x1, y1;
  uint16_t w, h;
  target->setTextSize(size);
  target->getTextBounds(str, 0, 0, &x1, &y1, &w, &h);
  target->setCursor(CX - (int)w / 2 - x1, y);
  target->setTextColor(color);
  target->print(str);
}

static void show_status_screen(const char *line1, uint16_t col1,
                               const char *line2 = nullptr, uint16_t col2 = COL_TEXT) {
  canvas->fillScreen(COL_BG);
  canvas->drawCircle(CX, CY, 114, COL_RING);
  if (line2) {
    draw_centered_text(canvas, line1, CY - 24, 3, col1);
    draw_centered_text(canvas, line2, CY + 14, 2, col2);
  } else {
    draw_centered_text(canvas, line1, CY - 12, 3, col1);
  }
  canvas->flush();
}

static inline uint16_t blend_rgb565_a4(uint16_t bg, uint16_t fg, uint8_t a4) {
  if (a4 == 0) return bg;
  if (a4 >= 15) return fg;
  uint32_t inv = 15 - a4;
  uint32_t r = (((bg >> 11) & 0x1F) * inv + ((fg >> 11) & 0x1F) * a4 + 7) / 15;
  uint32_t g = (((bg >> 5)  & 0x3F) * inv + ((fg >> 5)  & 0x3F) * a4 + 7) / 15;
  uint32_t b = ((bg & 0x1F) * inv + (fg & 0x1F) * a4 + 7) / 15;
  return (uint16_t)((r << 11) | (g << 5) | b);
}

static void show_boot_logo() {
  // 预构建 16 级抗锯齿调色板，渲染速度极快
  uint16_t lut[16];
  for (uint8_t a = 0; a < 16; a++) {
    lut[a] = blend_rgb565_a4(BOOT_LOGO_BG, BOOT_LOGO_FG, a);
  }
  canvas->fillScreen(BOOT_LOGO_BG);
  const int ox = (SCREEN_W - BOOT_LOGO_W) / 2;
  const int oy = (SCREEN_H - BOOT_LOGO_H) / 2;
  const int row_bytes = BOOT_LOGO_W / 2;
  for (int y = 0; y < BOOT_LOGO_H; y++) {
    const uint8_t *row = BOOT_LOGO_A4 + y * row_bytes;
    int sy = oy + y;
    for (int xb = 0; xb < row_bytes; xb++) {
      uint8_t packed = pgm_read_byte(row + xb);
      uint8_t a0 = packed >> 4;
      uint8_t a1 = packed & 0x0F;
      int sx = ox + (xb << 1);
      if (a0) canvas->drawPixel(sx, sy, lut[a0]);
      if (a1) canvas->drawPixel(sx + 1, sy, lut[a1]);
    }
  }
  canvas->flush();
}

// ===== I2C 底层通信 =====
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
  imu_type = IMU_NONE;
  imu_addr = 0;

  // 1. ADXL345（0x53 或 0x1D）
  const uint8_t adxl_addr[] = {0x53, 0x1D};
  for (uint8_t a : adxl_addr) {
    if (i2c_probe(a) && i2c_read(a, 0x00, &id, 1) && id == 0xE5) {
      imu_type = IMU_ADXL345;
      imu_addr = a;
      i2c_write(imu_addr, 0x2C, 0x0A);  // 100 Hz
      i2c_write(imu_addr, 0x31, 0x08);  // Full-Res ±2g (256 LSB/g)
      i2c_write(imu_addr, 0x2D, 0x08);  // 测量模式
      Serial.printf("传感器：ADXL345 三轴加速度  addr=0x%02X\n", a);
      return true;
    }
  }

  // 2. LIS3DH（0x18 或 0x19）
  const uint8_t lis_addr[] = {0x18, 0x19};
  for (uint8_t a : lis_addr) {
    if (i2c_probe(a) && i2c_read(a, 0x0F, &id, 1) && id == 0x33) {
      imu_type = IMU_LIS3DH;
      imu_addr = a;
      i2c_write(imu_addr, 0x20, 0x57);  // 100 Hz，三轴开
      i2c_write(imu_addr, 0x23, 0x88);  // BDU + 高分辨率 ±2g
      Serial.printf("传感器：LIS3DH 三轴加速度  addr=0x%02X\n", a);
      return true;
    }
  }

  // 3. MPU6050 / MPU6500 / MPU9250 / MPU9255（0x68 或 0x69）
  const uint8_t mpu_addr[] = {0x68, 0x69};
  for (uint8_t a : mpu_addr) {
    if (!i2c_probe(a)) continue;
    if (!i2c_read(a, 0x75, &id, 1)) continue;
    if (id != 0x68 && id != 0x70 && id != 0x71 && id != 0x72) continue;
    imu_addr = a;
    i2c_write(a, 0x6B, 0x80);  // 软复位
    delay(100);
    i2c_write(a, 0x6B, 0x01);  // 唤醒，时钟源选 PLL X 陀螺更稳定
    i2c_write(a, 0x1C, 0x00);  // 加速度量程 ±2g (16384 LSB/g)
    i2c_write(a, 0x1A, 0x04);  // 硬件低通滤波 DLPF ~21Hz，抑制工地高频振动
    delay(50);
    imu_type = IMU_MPU6050;
    Serial.printf("传感器：MPU6050  addr=0x%02X  WHO_AM_I=0x%02X\n", a, id);
    return true;
  }

  Serial.println("未找到加速度计。请检查接线或确认型号为 MPU6050 / ADXL345 / LIS3DH");
  return false;
}

static bool imu_read_raw_accel(float &ax, float &ay, float &az) {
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
  } else if (imu_type == IMU_LIS3DH) {
    if (!i2c_read(imu_addr, 0x28 | 0x80, b, 6)) return false;
    x = (int16_t)(b[0] | (b[1] << 8));
    y = (int16_t)(b[2] | (b[3] << 8));
    z = (int16_t)(b[4] | (b[5] << 8));
    ax = x / 16384.0f;
    ay = y / 16384.0f;
    az = z / 16384.0f;
  } else if (imu_type == IMU_MPU6050) {
    if (!i2c_read(imu_addr, 0x3B, b, 6)) return false;
    x = (int16_t)((b[0] << 8) | b[1]);
    y = (int16_t)((b[2] << 8) | b[3]);
    z = (int16_t)((b[4] << 8) | b[5]);
    ax = x / 16384.0f;
    ay = y / 16384.0f;
    az = z / 16384.0f;
  } else {
    return false;
  }

  // 在加速度向量层面处理安装方向映射，保证 3D 倾角与 90° 竖直全部一致
#if SWAP_AXES
  float tmp = ax;
  ax = ay;
  ay = tmp;
#endif
#if INVERT_ROLL
  ay = -ay;
#endif
#if INVERT_PITCH
  ax = -ax;
#endif

  // 防止全零异常读数（I2C 锁死或传感器意外休眠）
  float norm2 = ax * ax + ay * ay + az * az;
  if (norm2 < 0.04f) return false;
  return true;
}

// ===== 3D 最短弧旋转校准更新与应用 =====
static void set_cal_identity() {
  cal_vx = 0.0f;
  cal_vy = 0.0f;
  cal_vz = 0.0f;
  cal_c = 1.0f;
  cal_deg = 0.0f;
}

static void apply_cal_rotation(float &ax, float &ay, float &az) {
  float vax = cal_vy * az - cal_vz * ay;
  float vay = cal_vz * ax - cal_vx * az;
  float vaz = cal_vx * ay - cal_vy * ax;
  float vvax = cal_vy * vaz - cal_vz * vay;
  float vvay = cal_vz * vax - cal_vx * vaz;
  float vvaz = cal_vx * vay - cal_vy * vax;
  float k = 1.0f / (1.0f + cal_c);
  ax += vax + k * vvax;
  ay += vay + k * vvay;
  az += vaz + k * vvaz;
}

static void reset_filters() {
  kf_ax.primed = false;
  kf_ay.primed = false;
  kf_az.primed = false;
  in_level = false;
  shown_val_10 = 0.0f;
}

static void load_offsets() {
  prefs.begin("level", true);
  bias_x = prefs.getFloat("bx", 0.0f);
  bias_y = prefs.getFloat("by", 0.0f);
  bias_z = prefs.getFloat("bz", 0.0f);
  if (prefs.isKey("vc")) {
    cal_vx = prefs.getFloat("vx", 0.0f);
    cal_vy = prefs.getFloat("vy", 0.0f);
    cal_vz = prefs.getFloat("vz", 0.0f);
    cal_c  = prefs.getFloat("vc", 1.0f);
    if (cal_c < 0.2f || cal_c > 1.001f) {
      set_cal_identity();
    } else {
      float cc = cal_c > 1.0f ? 1.0f : cal_c;
      cal_deg = acosf(cc) * RAD_TO_DEG;
    }
  } else {
    set_cal_identity();
  }
  prefs.end();
}

static void save_offsets() {
  prefs.begin("level", false);
  prefs.putFloat("bx", bias_x);
  prefs.putFloat("by", bias_y);
  prefs.putFloat("bz", bias_z);
  prefs.putFloat("vx", cal_vx);
  prefs.putFloat("vy", cal_vy);
  prefs.putFloat("vz", cal_vz);
  prefs.putFloat("vc", cal_c);
  prefs.end();
}

// 采集多次未扣零偏的原始加速度均值
static bool sample_raw_avg(float &ox, float &oy, float &oz, int samples = 50) {
  float sx = 0, sy = 0, sz = 0;
  uint8_t ok = 0;
  for (int i = 0; i < samples; i++) {
    float ax, ay, az;
    if (imu_read_raw_accel(ax, ay, az)) {
      sx += ax;
      sy += ay;
      sz += az;
      ok++;
    }
    delay(12);
  }
  if (ok < samples / 3) return false;
  ox = sx / ok;
  oy = sy / ok;
  oz = sz / ok;
  return true;
}

// 根据扣除硬件零偏后的水平重力向量，更新无死锁 3D 最短弧旋转参数
static bool compute_level_rotation(float ux, float uy, float uz) {
  float norm = sqrtf(ux * ux + uy * uy + uz * uz);
  if (norm < 0.5f) {
    Serial.println("校准失败：重力向量异常");
    return false;
  }
  ux /= norm;
  uy /= norm;
  uz /= norm;

  float tx = 0.0f, ty = 0.0f, tz = 1.0f;
#if LEVEL_MODE_AXIS
  // 沿尺身主轴模式：将测量重力向量投影到 X-Z 平面（垂直于尺身 Y 轴），
  // 无论水平仪是平放、倒扣、侧立靠墙还是任意滚转角，仅消除 Y 轴零偏，绝不引入侧向扭转！
  float xz = sqrtf(ux * ux + uz * uz);
  if (xz < 0.5f) {
    Serial.println("校准失败：请将水平仪横放平稳后再校准（当前接近竖直）");
    show_status_screen("NOT FLAT", COL_WARN, "LAY FLAT", COL_TEXT);
    delay(900);
    return false;
  }
  tx = ux / xz;
  ty = 0.0f;
  tz = uz / xz;
#else
  if (fabsf(uz) < 0.5f) {
    Serial.println("校准失败：二维平放模式请将机身平放桌面后再校准");
    show_status_screen("NOT FLAT", COL_WARN, "LAY FLAT", COL_TEXT);
    delay(900);
    return false;
  }
  tx = 0.0f;
  ty = 0.0f;
  tz = (uz >= 0.0f) ? 1.0f : -1.0f;
#endif

  cal_vx = uy * tz - uz * ty;
  cal_vy = uz * tx - ux * tz;
  cal_vz = ux * ty - uy * tx;
  cal_c  = ux * tx + uy * ty + uz * tz;
  float cc = cal_c > 1.0f ? 1.0f : (cal_c < -1.0f ? -1.0f : cal_c);
  cal_deg = acosf(cc) * RAD_TO_DEG;
  return true;
}

static bool calibrate_now() {
  show_status_screen("CALIBRATING", COL_TEXT, "KEEP STILL", COL_MARK);
  float rx, ry, rz;
  if (!sample_raw_avg(rx, ry, rz, 50)) {
    Serial.println("校准失败：加速度计读数不够");
    show_status_screen("CAL FAIL", COL_ERR);
    delay(800);
    return false;
  }
  if (!compute_level_rotation(rx - bias_x, ry - bias_y, rz - bias_z)) {
    return false;
  }
  save_offsets();
  reset_filters();

  beep(40);
  delay(80);
  beep(40);
  Serial.printf("3D 无死锁校准完成  补偿角=%.3f deg  raw=(%.3f,%.3f,%.3f)\n",
                cal_deg, rx, ry, rz);
  show_status_screen("ZERO SET", COL_MARK);
  delay(350);
  return true;
}

// 三姿硬件零偏校准：
//   串口发 1 = 正面平放桌面（屏幕朝上、按钮在右）
//   串口发 2 = 左右翻身倒扣（屏幕朝下、按钮在左，绕 X 轴翻 180°）
//   串口发 3 = 前后翻身倒扣（屏幕朝下、按钮在右，绕 Y 轴翻 180°）-> 自动解算 bx/by/bz 并存 Flash
static void capture_bias_pose(uint8_t pose) {
  char lbl[16];
  snprintf(lbl, sizeof(lbl), "POSE %u", pose);
  show_status_screen(lbl, COL_TEXT, "HOLD STILL", COL_MARK);

  float rx, ry, rz;
  if (!sample_raw_avg(rx, ry, rz, 60)) {
    Serial.printf("姿态 %u 采集失败\n", pose);
    show_status_screen("CAL FAIL", COL_ERR);
    delay(600);
    return;
  }

  if (pose == 1) {
    cal_p1[0] = rx; cal_p1[1] = ry; cal_p1[2] = rz;
    cal_pose_mask |= 0x01;
  } else if (pose == 2) {
    cal_p2[0] = rx; cal_p2[1] = ry; cal_p2[2] = rz;
    cal_pose_mask |= 0x02;
  } else if (pose == 3) {
    cal_p3[0] = rx; cal_p3[1] = ry; cal_p3[2] = rz;
    cal_pose_mask |= 0x04;
  }
  beep(45);
  Serial.printf("姿态 %u 已采集  raw=(%+.4f, %+.4f, %+.4f)  |a|=%.4f\n",
                pose, rx, ry, rz, sqrtf(rx * rx + ry * ry + rz * rz));

  if ((cal_pose_mask & 0x07) == 0x07) {
    bias_x = 0.5f * (cal_p1[0] + cal_p3[0]);
    bias_y = 0.5f * (cal_p1[1] + cal_p2[1]);
    bias_z = 0.25f * ((cal_p1[2] + cal_p2[2]) + (cal_p1[2] + cal_p3[2]));
    compute_level_rotation(cal_p1[0] - bias_x, cal_p1[1] - bias_y, cal_p1[2] - bias_z);
    save_offsets();
    reset_filters();
    cal_pose_mask = 0;

    beep(50);
    delay(70);
    beep(120);
    Serial.printf("三姿硬件零偏校准完成！bias=(%+.4f, %+.4f, %+.4f) g  姿态补偿=%.3f deg\n",
                  bias_x, bias_y, bias_z, cal_deg);
    show_status_screen("BIAS SAVED", COL_MARK);
    delay(600);
  }
}

static void clear_calibration() {
  bias_x = bias_y = bias_z = 0.0f;
  cal_pose_mask = 0;
  set_cal_identity();
  save_offsets();
  reset_filters();
  beep(60);
  Serial.println("已清除硬件零偏与姿态校准数据，恢复默认 0 偏移");
}

// ===== 自适应 1D 卡尔曼更新 =====
static float kalman_update(AxisKalman &kf, float meas, float motion_scale, float vib_r_scale) {
  if (!kf.primed) {
    kf.x = meas;
    kf.p = 0.05f;
    kf.primed = true;
    return kf.x;
  }
  float q = KF_Q_STILL + (KF_Q_MOVE - KF_Q_STILL) * motion_scale;
  float r = KF_R_BASE * vib_r_scale;

  kf.p += q;
  float k = kf.p / (kf.p + r);
  kf.x += k * (meas - kf.x);
  kf.p *= (1.0f - k);
  return kf.x;
}

// ===== 预计算表盘外圈静态刻度（仅在 setup 运行一次） =====
static void init_dial_geometry() {
  int idx = 0;
  for (int deg = 0; deg < 360; deg += 6) {
    float rad = deg * DEG_TO_RAD;
    float c = cosf(rad), s = sinf(rad);
    int r0 = 108, r1 = 116;
    uint8_t kind = 0;
    if (deg % 30 == 0) {
      r0 = 102;
      kind = 1;
    }
    if (deg % 90 == 0) {
      r0 = 96;
      r1 = 118;
      kind = 2;
    }
    tick_cache[idx].x0 = (int16_t)(CX + lroundf(c * r0));
    tick_cache[idx].y0 = (int16_t)(CY + lroundf(s * r0));
    tick_cache[idx].x1 = (int16_t)(CX + lroundf(c * r1));
    tick_cache[idx].y1 = (int16_t)(CY + lroundf(s * r1));
    tick_cache[idx].kind = kind;
    idx++;
  }

  for (int a = 0; a < 4; a++) {
    float rad90 = a * 90.0f * DEG_TO_RAD;
    mark_x[a] = (int16_t)(CX + lroundf(cosf(rad90) * 89.0f));
    mark_y[a] = (int16_t)(CY + lroundf(sinf(rad90) * 89.0f));

    float rad45 = (a * 90.0f + 45.0f) * DEG_TO_RAD;
    mark45_x[a] = (int16_t)(CX + lroundf(cosf(rad45) * 90.0f));
    mark45_y[a] = (int16_t)(CY + lroundf(sinf(rad45) * 90.0f));
  }
}

static void draw_static_rings() {
  canvas->fillScreen(COL_BG);
  for (int i = 0; i < 60; i++) {
    const TickLine &t = tick_cache[i];
    uint16_t col = (t.kind == 2) ? COL_MARK : COL_RING;
    canvas->drawLine(t.x0, t.y0, t.x1, t.y1, col);
    if (t.kind == 2) {
      // 90° 主刻度加粗（水平线纵扩、竖直线横扩，防止偏心）
      if (abs(t.x1 - t.x0) > abs(t.y1 - t.y0)) {
        canvas->drawLine(t.x0, t.y0 - 1, t.x1, t.y1 - 1, col);
        canvas->drawLine(t.x0, t.y0 + 1, t.x1, t.y1 + 1, col);
      } else {
        canvas->drawLine(t.x0 - 1, t.y0, t.x1 - 1, t.y1, col);
        canvas->drawLine(t.x0 + 1, t.y0, t.x1 + 1, t.y1, col);
      }
    }
  }
  canvas->drawCircle(CX, CY, 100, COL_RING);

  // 0° / 90° 四角绿色标记
  for (int a = 0; a < 4; a++) {
    canvas->fillCircle(mark_x[a], mark_y[a], 5, COL_MARK);
    canvas->drawCircle(mark_x[a], mark_y[a], 5, COL_BG);
  }

#if LEVEL_MODE_AXIS && ENABLE_45_MODE
  // 45° 四角琥珀小点标记
  for (int a = 0; a < 4; a++) {
    canvas->fillCircle(mark45_x[a], mark45_y[a], 3, COL_MARK45);
  }
#endif
}

// 目标角滞回选择（仅在主轴模式下启用）
static int select_target_angle(float abs_deg) {
#if !LEVEL_MODE_AXIS
  return 0;
#else
  int candidates[3];
  int n = 0;
  candidates[n++] = 0;
#if ENABLE_45_MODE
  candidates[n++] = 45;
#endif
#if ENABLE_90_MODE
  candidates[n++] = 90;
#endif

  int best = candidates[0];
  float best_dist = fabsf(abs_deg - (float)best);
  for (int i = 1; i < n; i++) {
    float d = fabsf(abs_deg - (float)candidates[i]);
    if (d < best_dist) {
      best_dist = d;
      best = candidates[i];
    }
  }

  // 如果当前已锁定某个目标角，给 2.5° 滞回防止中点处反复切换
  float cur_dist = fabsf(abs_deg - (float)active_target);
  if (cur_dist <= best_dist + 2.5f) {
    return active_target;
  }
  return best;
#endif
}

// 0.1° 滞回取整：防止数值在 x.2 与 x.3 边界高频跳动
static float quantize_tenth_hysteresis(float deg) {
  float v10 = deg * 10.0f;
  if (fabsf(v10 - shown_val_10) >= 0.65f) {
    shown_val_10 = roundf(v10);
  }
  if (shown_val_10 < 0.0f) shown_val_10 = 0.0f;
  return shown_val_10 * 0.1f;
}

static void draw_frame(float display_deg, float bubble_err, int target_deg, bool leveled) {
  draw_static_rings();

  // 中央表盘：到位变绿，未到位为浅色
  uint16_t face = leveled ? COL_FACE_OK : COL_FACE_TILT;
  canvas->fillCircle(CX, CY, RING_R, face);
  canvas->drawCircle(CX, CY, RING_R, COL_RING);
  canvas->drawCircle(CX, CY, RING_R - 2, COL_RING);

  // 顶部模式标签（如 LEVEL / 45 DEG / PLUMB）
  const char *mode_lbl = "LEVEL";
#if LEVEL_MODE_AXIS
  if (target_deg == 90)      mode_lbl = "PLUMB 90";
  else if (target_deg == 45) mode_lbl = "MITER 45";
  else                       mode_lbl = "LEVEL 0";
#else
  mode_lbl = "2D LEVEL";
#endif
  draw_centered_text(canvas, mode_lbl, CY - 58, 1, leveled ? COL_SUB_OK : COL_SUB_TILT);

  // 决定是否显示小数位（0.1° 精度）
  float abs_err = fabsf(bubble_err);
  bool show_decimal = false;
#if DECIMAL_MODE == 2
  show_decimal = true;
#elif DECIMAL_MODE == 1
  show_decimal = (abs_err < BEEP_NEAR1_DEG);
#endif

  char num[12];
  uint8_t text_size = 6;
  int num_y = CY - 34;

  if (show_decimal) {
    float q = quantize_tenth_hysteresis(display_deg);
    snprintf(num, sizeof(num), "%.1f", q);
    if (q >= 10.0f) {
      text_size = 4;  // 如 "89.9" / "45.0"
      num_y = CY - 26;
    } else {
      text_size = 5;  // 如 "0.3" / "9.8"
      num_y = CY - 30;
    }
  } else {
    int deg_i = (int)lroundf(display_deg);
    snprintf(num, sizeof(num), "%d", deg_i);
    text_size = (deg_i >= 10) ? 5 : 6;
    num_y = (text_size == 6) ? (CY - 34) : (CY - 30);
    shown_val_10 = roundf(display_deg * 10.0f);
  }

  int16_t x1, y1;
  uint16_t w, h;
  canvas->setTextSize(text_size);
  canvas->getTextBounds(num, 0, 0, &x1, &y1, &w, &h);
  // 留出右上角度数圆圈的平衡视觉偏移
  int deg_r = (text_size >= 5) ? 5 : 4;
  int num_x = CX - ((int)w + deg_r * 2 + 4) / 2 - x1;
  canvas->setCursor(num_x, num_y);
  canvas->setTextColor(COL_NUM);
  canvas->print(num);

  // 度数符号小圆圈
  int deg_cx = num_x + (int)w + deg_r + 5;
  int deg_cy = num_y + deg_r + 2;
  canvas->drawCircle(deg_cx, deg_cy, deg_r, COL_NUM);
  canvas->drawCircle(deg_cx, deg_cy, deg_r - 1, COL_NUM);

  // 横向气泡管（位于表盘下半区）
  const int track_w = 114;
  const int track_h = 28;
  const int tx = CX - track_w / 2;
  const int ty = CY + 22;
  const int mid_y = ty + track_h / 2;
  canvas->fillRoundRect(tx, ty, track_w, track_h, track_h / 2, COL_TRACK);
  canvas->drawRoundRect(tx, ty, track_w, track_h, track_h / 2, COL_TRACK_ED);

  // 中央两条精准对准线 + 中心绿线
  canvas->drawFastVLine(CX, ty + 3, track_h - 6, COL_MARK);
  canvas->drawFastVLine(CX - BUBBLE_R - 2, ty + 5, track_h - 10, COL_TRACK_ED);
  canvas->drawFastVLine(CX + BUBBLE_R + 2, ty + 5, track_h - 10, COL_TRACK_ED);

  // 气泡按 config.h 中的 DEG_TO_PX 与 BUBBLE_R 移动
  float max_offset = (track_w / 2.0f) - (float)BUBBLE_R - 4.0f;
  float bx = bubble_err * DEG_TO_PX;
  if (bx > max_offset) bx = max_offset;
  if (bx < -max_offset) bx = -max_offset;
  int px = CX + (int)lroundf(bx);
  canvas->fillCircle(px, mid_y, BUBBLE_R, leveled ? COL_MARK : COL_BUBBLE);
  canvas->drawCircle(px, mid_y, BUBBLE_R, COL_TRACK_ED);

  // 气泡高光小点，更有水准泡质感
  canvas->fillCircle(px - 3, mid_y - 3, 2, leveled ? 0xB7F6 : 0xDEFB);

  canvas->flush();
}

static void print_help() {
  Serial.println("\n=== RedStick 电子水平仪（串口指令） ===");
  Serial.printf("传感器：%s (0x%02X)\n", imu_name(), imu_addr);
  Serial.printf("硬件零偏：bias=(%+.4f, %+.4f, %+.4f) g\n", bias_x, bias_y, bias_z);
  Serial.printf("姿态补偿：%.3f deg  v=(%.4f,%.4f,%.4f)  c=%.5f\n",
                cal_deg, cal_vx, cal_vy, cal_vz, cal_c);
  Serial.printf("模式：%s  目标角：0%s%s  到位阈值：±%.1f°\n",
                LEVEL_MODE_AXIS ? "尺身主轴" : "二维平放",
                (LEVEL_MODE_AXIS && ENABLE_45_MODE) ? "/45" : "",
                (LEVEL_MODE_AXIS && ENABLE_90_MODE) ? "/90" : "",
                LEVEL_ENTER_DEG);
  Serial.println("指令：c = 快速水平归零 | 1/2/3 = 三姿硬件零偏校准 | r = 清除全部校准 | d = 开关实时数据 | h = 帮助\n");
}

static bool try_reconnect_imu() {
  Wire.end();
  delay(20);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  if (imu_begin()) {
    imu_fail_cnt = 0;
    imu_lost = false;
    reset_filters();
    beep(40);
    Serial.println("传感器已自动重连恢复！");
    return true;
  }
  return false;
}

void setup() {
  pinMode(BUZZER_PIN, OUTPUT);
  buzzer_set(false);
  pinMode(BTN_CAL, INPUT_PULLUP);
  if (TFT_BL >= 0) {
    pinMode(TFT_BL, OUTPUT);
    digitalWrite(TFT_BL, HIGH);
  }

  Serial.begin(115200);
  delay(200);
  Serial.println("RedStick 圆形屏幕水平仪启动");

  if (!gfx->begin(40000000)) {
    Serial.println("屏幕初始化失败，检查 SPI 接线");
  }
  canvas->begin();
  init_dial_geometry();

  uint32_t boot_t0 = millis();
#if BOOT_LOGO_ENABLE
  show_boot_logo();
#else
  show_status_screen("REDSTICK", COL_TEXT, "STARTING...", COL_MARK);
#endif

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  while (!imu_begin()) {
    show_status_screen("IMU FAIL", COL_WARN, "CHECK I2C", COL_TEXT);
    Serial.println("加速度计初始化失败，检查 I2C（SDA=8, SCL=10），自动重试中...");
    beep(120);
    delay(900);
    Wire.end();
    delay(20);
    Wire.begin(I2C_SDA, I2C_SCL);
    Wire.setClock(400000);
  }

  load_offsets();

#if BOOT_LOGO_ENABLE
  // 保证开机 Logo 至少完整展示 BOOT_LOGO_MS
  uint32_t elapsed = millis() - boot_t0;
  if (elapsed < BOOT_LOGO_MS) {
    delay(BOOT_LOGO_MS - elapsed);
  }
#endif

#if AUTO_CAL_ON_FLASH
  // __DATE__ __TIME__ 每次编译都会变化，用于识别新刷固件后的首次开机；
  // 若已做过三姿硬件零偏校准，则保留现有校准不覆盖。
  static const char BUILD_ID[] = __DATE__ " " __TIME__;
  prefs.begin("level", true);
  String last_build = prefs.getString("build", "");
  bool has_hw_bias = (fabsf(bias_x) > 0.0005f || fabsf(bias_y) > 0.0005f || fabsf(bias_z) > 0.0005f);
  prefs.end();
  if (last_build != BUILD_ID) {
    if (has_hw_bias) {
      prefs.begin("level", false);
      prefs.putString("build", BUILD_ID);
      prefs.end();
      Serial.println("检测到已保存三姿硬件零偏，保留现有校准参数");
    } else {
      show_status_screen("KEEP FLAT", COL_TEXT, "AUTO ZERO...", COL_MARK);
      Serial.printf("新固件首次开机，%d ms 后把当前姿态设为 0 度，请保持放平\n", AUTO_CAL_SETTLE_MS);
      delay(AUTO_CAL_SETTLE_MS);
      if (calibrate_now()) {
        prefs.begin("level", false);
        prefs.putString("build", BUILD_ID);
        prefs.end();
      }
    }
  }
#endif

  beep(50);
  print_help();
}

void loop() {
  // 1. 串口指令处理
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == 'c' || ch == 'C') {
      calibrate_now();
    } else if (ch == '1') {
      capture_bias_pose(1);
    } else if (ch == '2') {
      capture_bias_pose(2);
    } else if (ch == '3') {
      capture_bias_pose(3);
    } else if (ch == 'r' || ch == 'R') {
      clear_calibration();
    } else if (ch == 'd' || ch == 'D') {
      serial_stream = !serial_stream;
      Serial.printf("实时数据输出：%s\n", serial_stream ? "开启" : "关闭");
    } else if (ch == 'h' || ch == 'H' || ch == '?') {
      print_help();
    }
  }

  // 2. 可选物理校准口（GPIO7 对地触发）
  bool btn_down = digitalRead(BTN_CAL) == LOW;
  if (btn_down && !btn_was_down) {
    delay(30);
    if (digitalRead(BTN_CAL) == LOW) calibrate_now();
  }
  btn_was_down = btn_down;

  // 3. 读取加速度与掉线自动重连
  float ax, ay, az;
  if (!imu_read_raw_accel(ax, ay, az)) {
    buzzer_tick();
    if (imu_fail_cnt < 255) imu_fail_cnt++;
    if (imu_fail_cnt >= 15) {
      if (!imu_lost) {
        imu_lost = true;
        Serial.println("警告：IMU 通信中断，尝试自动重连...");
      }
      uint32_t now = millis();
      if ((int32_t)(now - imu_last_retry_ms) >= 600) {
        imu_last_retry_ms = now;
        show_status_screen("IMU LOST", COL_WARN, "RETRYING...", COL_TEXT);
        buzz_click(50, 1200);
        try_reconnect_imu();
      }
    }
    delay(10);
    return;
  }
  imu_fail_cnt = 0;

  // 4. 扣除硬件三轴零偏，再施加 3D 最短弧校准旋转
  float raw_ax = ax, raw_ay = ay, raw_az = az;
  ax -= bias_x;
  ay -= bias_y;
  az -= bias_z;
  apply_cal_rotation(ax, ay, az);

  // 5. 自适应卡尔曼滤波（静止收紧不抖，快转放宽跟手，剧烈冲击降权）
  float norm = sqrtf(ax * ax + ay * ay + az * az);
  float vib_dev = fabsf(norm - 1.0f);
  float vib_r_scale = 1.0f + vib_dev * 12.0f;  // 受到敲击/甩动时增大观测噪声 R

  float ux = ax / norm;
  float uy = ay / norm;
  float uz = az / norm;

  float delta = 0.0f;
  if (kf_ax.primed) {
    float dx = ux - kf_ax.x;
    float dy = uy - kf_ay.x;
    float dz = uz - kf_az.x;
    delta = sqrtf(dx * dx + dy * dy + dz * dz);
  }
  float motion_scale = delta / KF_MOVE_THRESH;
  if (motion_scale > 1.0f) motion_scale = 1.0f;

  float fx = kalman_update(kf_ax, ux, motion_scale, vib_r_scale);
  float fy = kalman_update(kf_ay, uy, motion_scale, vib_r_scale);
  float fz = kalman_update(kf_az, uz, motion_scale, vib_r_scale);

  // 6. 精确重力向量倾角计算
  float display_deg = 0.0f;
  float bubble_err = 0.0f;
  int target_deg = 0;

#if LEVEL_MODE_AXIS
  // 沿尺身长轴（Y 轴）相对于水平面的精确倾角（-90° ~ +90°），平放/侧贴墙/倒扣全支持
  float axis_deg = atan2f(fy, sqrtf(fx * fx + fz * fz)) * RAD_TO_DEG;
  float abs_deg = fabsf(axis_deg);
  target_deg = select_target_angle(abs_deg);
  active_target = target_deg;
  display_deg = abs_deg;

  if (target_deg == 0) {
    bubble_err = axis_deg;
  } else if (target_deg == 45) {
    bubble_err = (axis_deg >= 0.0f) ? (axis_deg - 45.0f) : (axis_deg + 45.0f);
  } else {
    // 90° 铅垂模式：偏差幅值为精确 3D 铅垂误差，符号随靠墙/正立主倾倒方向平滑过零
    float err_mag = 90.0f - abs_deg;
    float ortho = (fabsf(fx) >= fabsf(fz)) ? fx : fz;
    float sign = (ortho * (fy >= 0.0f ? 1.0f : -1.0f) >= 0.0f) ? 1.0f : -1.0f;
    bubble_err = err_mag * sign;
  }
#else
  // 二维平放模式：真实平面法向量倾角（0° ~ 90°），无大角度畸变
  display_deg = atan2f(sqrtf(fx * fx + fy * fy), fabsf(fz)) * RAD_TO_DEG;
  float roll_deg = atan2f(fy, sqrtf(fx * fx + fz * fz)) * RAD_TO_DEG;
  bubble_err = roll_deg;
  target_deg = 0;
  active_target = 0;
#endif

  float abs_err = LEVEL_MODE_AXIS ? fabsf(bubble_err) : display_deg;
  bool now_level = in_level ? (abs_err < LEVEL_LEAVE_DEG) : (abs_err < LEVEL_ENTER_DEG);

  // 7. 蜂鸣状态机
  buzzer_tick();
  if (now_level && !in_level) {
    buzz_target();
  } else if (!now_level) {
    if (abs_err < BEEP_NEAR2_DEG) {
      buzz_click(BEEP_CLICK_MS, BEEP_GAP_FAST);
    } else if (abs_err < BEEP_NEAR1_DEG) {
      buzz_click(BEEP_CLICK_MS, BEEP_GAP_SLOW);
    }
  }
  in_level = now_level;

  // 8. 刷新圆屏画面
  draw_frame(display_deg, bubble_err, target_deg, in_level);

  // 9. 可选串口实时输出（输入 d 开启）
  if (serial_stream) {
    uint32_t now = millis();
    if ((int32_t)(now - last_stream_ms) >= 150) {
      last_stream_ms = now;
      Serial.printf("deg=%.2f  target=%d  err=%+.2f  level=%d  raw=(%+.3f,%+.3f,%+.3f)  g=(%+.3f,%+.3f,%+.3f)\n",
                    display_deg, target_deg, bubble_err, in_level ? 1 : 0,
                    raw_ax, raw_ay, raw_az, fx, fy, fz);
    }
  }

  delay(16);
}
