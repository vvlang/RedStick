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

// ===== 硬件三轴零偏与比例因子（六面/三姿标定，消除 Zero-G 零偏与轴间灵敏度误差） =====
static float bias_x = 0.0f, bias_y = 0.0f, bias_z = 0.0f;
static float scale_x = 1.0f, scale_y = 1.0f, scale_z = 1.0f;
static float cal_p1[3] = {0, 0, 0}, cal_p2[3] = {0, 0, 0}, cal_p3[3] = {0, 0, 0};
static uint8_t cal_pose_mask = 0;

// ===== 六面标定状态机（自动识别 +X/-X/+Y/-Y/+Z/-Z，静止 1.2 秒自动采集或发 s 手动采集） =====
// face index: 0=+X, 1=-X, 2=+Y, 3=-Y, 4=+Z, 5=-Z
static bool six_cal_active = false;
static uint8_t six_mask = 0;
static float six_face_val[6][3];
static int8_t six_hold_face = -1;
static uint32_t six_hold_start_ms = 0;
static float six_hold_ref[3] = {0, 0, 0};
static const uint32_t SIX_HOLD_MS = 1200;
static const char *SIX_FACE_NAMES[6] = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"};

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
static float bubble_px_f = 0.0f;    // 气泡液体阻尼平滑位置（像素）
static bool bubble_primed = false;
static bool invert_bubble = (INVERT_BUBBLE != 0);  // 可通过串口 i 一键反转并永久存入 Flash

// ===== 电池电量检测状态（GPIO3 / ADC1_CH3） =====
static float bat_v = 0.0f;
static int bat_pct = -1;            // -1 = 未检测到分压电压
static bool bat_usb = false;
static uint32_t bat_last_ms = 0;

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
static const uint16_t COL_BAT_OK    = 0x0520;  // 浅底清晰深绿（电量充足）
static const uint16_t COL_BAT_MID   = 0xEA20;  // 橙黄（中低电量）
static const uint16_t COL_BAT_USB   = 0x04DF;  // 蓝（USB 供电）

// ===== 电池电压采样与锂电曲线换算 =====
static int lipo_voltage_to_pct(float v) {
  // 403040 单节锂电池在约 80mA 负载下的分段放电曲线
  static const float vt[] = {3.35f, 3.55f, 3.68f, 3.77f, 3.85f, 3.97f, 4.08f, 4.18f};
  static const int   pt[] = {0,     10,    20,    35,    55,    75,    90,    100};
  const int n = sizeof(pt) / sizeof(pt[0]);
  if (v <= vt[0]) return 0;
  if (v >= vt[n - 1]) return 100;
  for (int i = 0; i < n - 1; i++) {
    if (v <= vt[i + 1]) {
      float t = (v - vt[i]) / (vt[i + 1] - vt[i]);
      return pt[i] + (int)lroundf(t * (pt[i + 1] - pt[i]));
    }
  }
  return 100;
}

static void battery_sample_now() {
#if BAT_ADC_PIN >= 0
  // 连续采 8 次，去掉最大最小取均值，抗电源纹波
  uint32_t sum = 0;
  uint32_t vmin = 0xFFFFFFFFUL, vmax = 0;
  for (int i = 0; i < 8; i++) {
    uint32_t mv = analogReadMilliVolts(BAT_ADC_PIN);
    sum += mv;
    if (mv < vmin) vmin = mv;
    if (mv > vmax) vmax = mv;
    delayMicroseconds(200);
  }
  float mv_avg = (float)(sum - vmin - vmax) / 6.0f;
  float v_now = (mv_avg * 0.001f) * BAT_DIV_RATIO;

  if (v_now < 2.2f) {
    // 电压过低视为未焊分压电阻，自动隐藏电量图标
    bat_v = v_now;
    bat_pct = -1;
    bat_usb = false;
    return;
  }

  if (bat_pct < 0 || fabsf(v_now - bat_v) > 0.35f) {
    bat_v = v_now;  // 首次或插拔 USB 突变时立即跟随
  } else {
    bat_v = 0.85f * bat_v + 0.15f * v_now;
  }
  bat_usb = (bat_v >= BAT_USB_THRESH_V);
  bat_pct = bat_usb ? 100 : lipo_voltage_to_pct(bat_v);
#endif
}

static void battery_tick() {
#if BAT_ADC_PIN >= 0
  uint32_t now = millis();
  if ((int32_t)(now - bat_last_ms) >= 1000) {
    bat_last_ms = now;
    battery_sample_now();
  }
#endif
}

// 在表盘底部居中绘制简洁电池图标 + 百分比（或 USB）
static void draw_battery_widget(int y) {
#if BAT_ADC_PIN >= 0
  if (bat_pct < 0) return;

  char txt[8];
  uint16_t col = COL_BAT_OK;
  bool blink_hide = false;
  if (bat_usb) {
    snprintf(txt, sizeof(txt), "USB");
    col = COL_BAT_USB;
  } else {
    snprintf(txt, sizeof(txt), "%d%%", bat_pct);
    if (bat_pct <= BAT_LOW_PCT) {
      col = COL_ERR;
      blink_hide = ((millis() / 600) % 2) == 1;
    } else if (bat_pct <= 30) {
      col = COL_BAT_MID;
    }
  }

  const int bw = 20, bh = 10;
  int txt_w = (int)strlen(txt) * 6;
  int total_w = bw + 2 + 4 + txt_w;
  int x0 = CX - total_w / 2;

  // 电池外框 + 正极凸头
  canvas->drawRoundRect(x0, y, bw, bh, 2, col);
  canvas->fillRect(x0 + bw, y + 3, 2, 4, col);

  // 电量格填充
  if (!blink_hide) {
    int inner_max = bw - 4;
    int fill_w = (inner_max * bat_pct + 50) / 100;
    if (fill_w < 1 && bat_pct > 0) fill_w = 1;
    if (fill_w > inner_max) fill_w = inner_max;
    if (fill_w > 0) {
      canvas->fillRect(x0 + 2, y + 2, fill_w, bh - 4, col);
    }
  }

  // 右侧百分比文字
  canvas->setTextSize(1);
  canvas->setTextColor(col);
  canvas->setCursor(x0 + bw + 6, y + 1);
  canvas->print(txt);
#endif
}

// ===== 蜂鸣器（非阻塞三档渐进接近提示 + 美沃奇到位长鸣） =====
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

// 美沃奇式水平到位提示音（非阻塞长鸣，触发瞬间屏幕同步变绿并显示 OK）
static void buzz_target() {
  uint32_t now = millis();
  uint32_t dur = LEVEL_BEEP_HOLD ? 4000 : LEVEL_BEEP_MS;
  buzzer_set(true);
  buzz_active = true;
  buzz_off_ms = now + dur;
  buzz_next_ms = now + dur + 180;
  buzz_hold_ms = now + dur + 180;
}

static void buzz_stop() {
  if (buzz_active) {
    buzzer_set(false);
    buzz_active = false;
  }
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
  bubble_px_f = 0.0f;
  bubble_primed = false;
}

static void load_offsets() {
  prefs.begin("level", true);
  bias_x  = prefs.getFloat("bx", 0.0f);
  bias_y  = prefs.getFloat("by", 0.0f);
  bias_z  = prefs.getFloat("bz", 0.0f);
  scale_x = prefs.getFloat("sx", 1.0f);
  scale_y = prefs.getFloat("sy", 1.0f);
  scale_z = prefs.getFloat("sz", 1.0f);
  invert_bubble = prefs.getBool("invb", INVERT_BUBBLE != 0);
  if (scale_x < 0.7f || scale_x > 1.35f) scale_x = 1.0f;
  if (scale_y < 0.7f || scale_y > 1.35f) scale_y = 1.0f;
  if (scale_z < 0.7f || scale_z > 1.35f) scale_z = 1.0f;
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
  prefs.putFloat("sx", scale_x);
  prefs.putFloat("sy", scale_y);
  prefs.putFloat("sz", scale_z);
  prefs.putFloat("vx", cal_vx);
  prefs.putFloat("vy", cal_vy);
  prefs.putFloat("vz", cal_vz);
  prefs.putFloat("vc", cal_c);
  prefs.putBool("invb", invert_bubble);
  prefs.end();
}

static void toggle_bubble_direction() {
  invert_bubble = !invert_bubble;
  bubble_primed = false;
  save_offsets();
  beep(45);
  Serial.printf("气泡方向已切换为：%s（已保存，断电不丢）\n",
                invert_bubble ? "反向 (invert=1)" : "正向 (invert=0)");
  show_status_screen("BUBBLE DIR", COL_TEXT, invert_bubble ? "INVERT: ON" : "INVERT: OFF", COL_MARK);
  delay(450);
}

static inline void apply_bias_scale(float &ax, float &ay, float &az) {
  ax = (ax - bias_x) / scale_x;
  ay = (ay - bias_y) / scale_y;
  az = (az - bias_z) / scale_z;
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
  float cx = rx, cy = ry, cz = rz;
  apply_bias_scale(cx, cy, cz);
  if (!compute_level_rotation(cx, cy, cz)) {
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

// ===== 六面标定实现 =====
// 检测当前主导面：0=+X, 1=-X, 2=+Y, 3=-Y, 4=+Z, 5=-Z，无效返回 -1
static int8_t detect_dominant_face(float ax, float ay, float az) {
  float absx = fabsf(ax), absy = fabsf(ay), absz = fabsf(az);
  if (absx >= absy && absx >= absz) {
    float other = sqrtf(ay * ay + az * az);
    if (absx > 0.55f && other < 0.40f) return (ax >= 0.0f) ? 0 : 1;
  } else if (absy >= absx && absy >= absz) {
    float other = sqrtf(ax * ax + az * az);
    if (absy > 0.55f && other < 0.40f) return (ay >= 0.0f) ? 2 : 3;
  } else {
    float other = sqrtf(ax * ax + ay * ay);
    if (absz > 0.55f && other < 0.40f) return (az >= 0.0f) ? 4 : 5;
  }
  return -1;
}

static uint8_t count_six_done() {
  uint8_t n = 0;
  for (int i = 0; i < 6; i++) {
    if (six_mask & (1 << i)) n++;
  }
  return n;
}

static void start_six_face_cal() {
  buzz_stop();
  six_cal_active = true;
  six_mask = 0;
  six_hold_face = -1;
  six_hold_start_ms = 0;
  beep(50);
  Serial.println("\n=== 进入六面标定模式（任意顺序摆放 6 个面）===");
  Serial.println("依次摆稳：正面朝上(+Z)、正面朝下(-Z)、前窄边(+X)、后窄边(-X)、左端立起(+Y)、右端立起(-Y)");
  Serial.println("每面放稳约 1.2 秒自动采集并提示「滴」；也可发 s 手动立即采集，发 q 退出。");
}

static void abort_six_face_cal() {
  six_cal_active = false;
  six_hold_face = -1;
  Serial.println("已退出六面标定模式");
  show_status_screen("CAL EXIT", COL_WARN);
  delay(400);
}

static bool capture_six_face(int8_t face) {
  if (face < 0 || face >= 6) return false;
  char line2[20];
  snprintf(line2, sizeof(line2), "SAMPLING %s", SIX_FACE_NAMES[face]);
  show_status_screen("6-FACE CAL", COL_TEXT, line2, COL_WARN);

  float rx, ry, rz;
  if (!sample_raw_avg(rx, ry, rz, 60)) {
    Serial.printf("面 %s 采集失败\n", SIX_FACE_NAMES[face]);
    return false;
  }
  six_face_val[face][0] = rx;
  six_face_val[face][1] = ry;
  six_face_val[face][2] = rz;
  six_mask |= (1 << face);
  uint8_t done = count_six_done();

  beep(65);
  Serial.printf("已采集 %u/6 面 [%s]  raw=(%+.4f, %+.4f, %+.4f)  |a|=%.4f\n",
                done, SIX_FACE_NAMES[face], rx, ry, rz,
                sqrtf(rx * rx + ry * ry + rz * rz));

  if (done == 6) {
    float nbx = 0.5f * (six_face_val[0][0] + six_face_val[1][0]);
    float nsx = 0.5f * (six_face_val[0][0] - six_face_val[1][0]);
    float nby = 0.5f * (six_face_val[2][1] + six_face_val[3][1]);
    float nsy = 0.5f * (six_face_val[2][1] - six_face_val[3][1]);
    float nbz = 0.5f * (six_face_val[4][2] + six_face_val[5][2]);
    float nsz = 0.5f * (six_face_val[4][2] - six_face_val[5][2]);

    if (nsx < 0.75f || nsx > 1.30f || nsy < 0.75f || nsy > 1.30f || nsz < 0.75f || nsz > 1.30f) {
      Serial.printf("六面标定校验异常：scale=(%.3f, %.3f, %.3f)，请重新标定\n", nsx, nsy, nsz);
      show_status_screen("CAL ERROR", COL_ERR, "RETRY 6-FACE", COL_TEXT);
      delay(1200);
      six_cal_active = false;
      return false;
    }

    bias_x = nbx;  bias_y = nby;  bias_z = nbz;
    scale_x = nsx; scale_y = nsy; scale_z = nsz;

    // 用正面朝上 (+Z) 扣除零偏与比例后，自动完成无死锁 3D 水平归零
    float zx = six_face_val[4][0], zy = six_face_val[4][1], zz = six_face_val[4][2];
    apply_bias_scale(zx, zy, zz);
    compute_level_rotation(zx, zy, zz);

    save_offsets();
    reset_filters();
    six_cal_active = false;

    beep(50); delay(60); beep(50); delay(60); beep(160);
    Serial.println("=== 六面标定全部完成并已写入 Flash！===");
    Serial.printf("  bias  = (%+.4f, %+.4f, %+.4f) g\n", bias_x, bias_y, bias_z);
    Serial.printf("  scale = (%.4f, %.4f, %.4f)\n", scale_x, scale_y, scale_z);
    Serial.printf("  姿态补偿 = %.3f deg\n", cal_deg);
    show_status_screen("6-FACE OK", COL_MARK, "SAVED!", COL_TEXT);
    delay(900);
  }
  return true;
}

static void draw_six_face_ui(int8_t cur_face, float hold_progress) {
  canvas->fillScreen(COL_BG);
  uint8_t done = count_six_done();
  canvas->drawCircle(CX, CY, 114, COL_RING);
  canvas->drawCircle(CX, CY, 112, (done == 6) ? COL_MARK : COL_RING);

  draw_centered_text(canvas, "6-FACE CAL", 36, 2, COL_TEXT);

  char prog[16];
  snprintf(prog, sizeof(prog), "%u / 6", done);
  draw_centered_text(canvas, prog, 64, 4, COL_MARK);

  // 当前状态提示
  char hint[24];
  if (cur_face < 0) {
    snprintf(hint, sizeof(hint), "PLACE ON A FACE");
    draw_centered_text(canvas, hint, 108, 1, COL_WARN);
  } else if (six_mask & (1 << cur_face)) {
    snprintf(hint, sizeof(hint), "%s DONE - TURN", SIX_FACE_NAMES[cur_face]);
    draw_centered_text(canvas, hint, 108, 1, COL_MARK);
  } else {
    snprintf(hint, sizeof(hint), "HOLD %s STILL...", SIX_FACE_NAMES[cur_face]);
    draw_centered_text(canvas, hint, 108, 1, COL_WARN);
  }

  // 静止采集进度条
  const int bw = 136, bh = 12;
  const int bx = CX - bw / 2, by = 124;
  canvas->drawRoundRect(bx, by, bw, bh, 6, COL_RING);
  int fw = (int)lroundf((bw - 4) * hold_progress);
  if (fw > 0) {
    canvas->fillRoundRect(bx + 2, by + 2, fw, bh - 4, 4, COL_MARK);
  }

  // 6 面状态芯片标签：两行三列 (+X -X +Y / -Y +Z -Z)
  for (int i = 0; i < 6; i++) {
    int col_idx = i % 3;
    int row_idx = i / 3;
    int rx = 50 + col_idx * 48;
    int ry = 148 + row_idx * 24;
    bool is_done = (six_mask & (1 << i)) != 0;
    bool is_cur = (i == cur_face) && !is_done;
    uint16_t fill = is_done ? COL_MARK : (is_cur ? COL_WARN : COL_TRACK);
    uint16_t txt  = (is_done || is_cur) ? COL_NUM : COL_TEXT;
    canvas->fillRoundRect(rx, ry, 42, 18, 5, fill);
    canvas->setTextSize(1);
    canvas->setTextColor(txt);
    canvas->setCursor(rx + 15, ry + 5);
    canvas->print(SIX_FACE_NAMES[i]);
  }

  canvas->flush();
}

static void step_six_face_cal(float ax, float ay, float az, bool force_sample) {
  int8_t face = detect_dominant_face(ax, ay, az);
  if (force_sample) {
    if (face >= 0) {
      capture_six_face(face);
      six_hold_face = -1;
    } else {
      Serial.println("当前姿态未贴平任一面，请放平到 6 个面之一再按 s");
    }
    return;
  }

  float progress = 0.0f;
  uint32_t now = millis();
  if (face >= 0 && !(six_mask & (1 << face))) {
    if (face != six_hold_face) {
      six_hold_face = face;
      six_hold_start_ms = now;
      six_hold_ref[0] = ax;
      six_hold_ref[1] = ay;
      six_hold_ref[2] = az;
    } else {
      float dx = fabsf(ax - six_hold_ref[0]);
      float dy = fabsf(ay - six_hold_ref[1]);
      float dz = fabsf(az - six_hold_ref[2]);
      if (dx > 0.03f || dy > 0.03f || dz > 0.03f) {
        // 仍在晃动，重置稳定计时
        six_hold_start_ms = now;
        six_hold_ref[0] = ax;
        six_hold_ref[1] = ay;
        six_hold_ref[2] = az;
      } else {
        uint32_t held = now - six_hold_start_ms;
        progress = (float)held / (float)SIX_HOLD_MS;
        if (progress >= 1.0f) {
          capture_six_face(face);
          six_hold_face = -1;
          return;
        }
      }
    }
  } else {
    six_hold_face = -1;
  }

  draw_six_face_ui(face, progress);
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
  scale_x = scale_y = scale_z = 1.0f;
  cal_pose_mask = 0;
  six_cal_active = false;
  six_mask = 0;
  set_cal_identity();
  save_offsets();
  reset_filters();
  beep(60);
  Serial.println("已清除六面/零偏与姿态校准数据，恢复默认 0 偏移");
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

static void draw_static_rings(bool leveled) {
  canvas->fillScreen(COL_BG);
  for (int i = 0; i < 60; i++) {
    const TickLine &t = tick_cache[i];
    uint16_t col = (leveled || t.kind == 2) ? COL_MARK : COL_RING;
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
  canvas->drawCircle(CX, CY, 100, leveled ? COL_MARK : COL_RING);
  if (leveled) {
    canvas->drawCircle(CX, CY, 99, COL_MARK);
  }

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

// ===== 全屏美沃奇风格「OK」锁定界面（水平 0° / 斜角 45° / 铅垂 90° 到位时全屏亮绿显示） =====
static void draw_fullscreen_ok(float display_deg, const char *mode_lbl) {
  // 1. 整屏亮绿底 + 双层黑色精密外环
  canvas->fillScreen(COL_FACE_OK);
  canvas->drawCircle(CX, CY, 113, COL_NUM);
  canvas->drawCircle(CX, CY, 112, COL_NUM);
  canvas->drawCircle(CX, CY, 111, COL_NUM);
  canvas->drawCircle(CX, CY, 106, COL_SUB_OK);

  // 2. 顶部黑色胶囊：显示当前锁定模式（LEVEL 0 / MITER 45 / PLUMB 90）
  const int top_w = 116, top_h = 26;
  canvas->fillRoundRect(CX - top_w / 2, 36, top_w, top_h, top_h / 2, COL_NUM);
  draw_centered_text(canvas, mode_lbl, 41, 2, COL_FACE_OK);

  // 3. 中央超大工业矢量「OK」（143x77 px，超粗高对比度、无像素锯齿）
  // 字母 O
  canvas->fillRoundRect(49, 80, 65, 77, 24, COL_NUM);
  canvas->fillRoundRect(63, 94, 37, 49, 12, COL_FACE_OK);
  // 字母 K（竖干 + 上斜杠 + 下斜杠）
  canvas->fillRoundRect(127, 80, 15, 77, 4, COL_NUM);
  canvas->fillTriangle(137, 116, 173, 80, 191, 80, COL_NUM);
  canvas->fillTriangle(137, 116, 191, 80, 150, 121, COL_NUM);
  canvas->fillTriangle(142, 117, 154, 108, 192, 157, COL_NUM);
  canvas->fillTriangle(142, 117, 192, 157, 173, 157, COL_NUM);

  // 4. 底部黑色胶囊：实时显示精确小数角度（如 0.0° / 45.0° / 90.0°）
  float q = quantize_tenth_hysteresis(display_deg);
  char num[12];
  snprintf(num, sizeof(num), "%.1f", q);
  const int bot_w = 96, bot_h = 28;
  const int bot_y = 174;
  canvas->fillRoundRect(CX - bot_w / 2, bot_y, bot_w, bot_h, bot_h / 2, COL_NUM);

  int16_t x1, y1;
  uint16_t w, h;
  canvas->setTextSize(2);
  canvas->getTextBounds(num, 0, 0, &x1, &y1, &w, &h);
  int num_x = CX - ((int)w + 10) / 2 - x1;
  int num_y = bot_y + 6;
  canvas->setCursor(num_x, num_y);
  canvas->setTextColor(COL_FACE_OK);
  canvas->print(num);
  // 小度数圆圈
  int deg_cx = num_x + (int)w + 6;
  int deg_cy = num_y + 3;
  canvas->drawCircle(deg_cx, deg_cy, 3, COL_FACE_OK);

  // 低电时在底部外沿给出醒目红色提醒
  if (bat_pct >= 0 && !bat_usb && bat_pct <= BAT_LOW_PCT && ((millis() / 600) % 2 == 0)) {
    draw_centered_text(canvas, "LOW BAT", 207, 1, COL_ERR);
  }

  canvas->flush();
}

static void draw_frame(float display_deg, float vial_deg, float target_err, int target_deg, bool leveled) {
  // 模式标签文案
  const char *mode_lbl = "LEVEL";
#if LEVEL_MODE_AXIS
  if (target_deg == 90)      mode_lbl = "PLUMB 90";
  else if (target_deg == 45) mode_lbl = "MITER 45";
  else                       mode_lbl = "LEVEL 0";
#else
  mode_lbl = "2D LEVEL";
#endif

  // 达到水平/垂直/斜角锁定状态：切换为对标美沃奇的全屏亮绿「OK」画面！
  if (leveled) {
    draw_fullscreen_ok(display_deg, mode_lbl);
    return;
  }

  draw_static_rings(false);

  // 中央表盘（未到位状态为浅灰白底）
  canvas->fillCircle(CX, CY, RING_R, COL_FACE_TILT);
  canvas->drawCircle(CX, CY, RING_R, COL_RING);
  canvas->drawCircle(CX, CY, RING_R - 2, COL_RING);

  // 顶部显示当前接近的目标角标签
  draw_centered_text(canvas, mode_lbl, 58, 1, COL_SUB_TILT);

  // 决定是否显示小数位（0.1° 精度）
  float abs_err = fabsf(target_err);
  bool show_decimal = false;
#if DECIMAL_MODE == 2
  show_decimal = true;
#elif DECIMAL_MODE == 1
  show_decimal = (abs_err < BEEP_NEAR1_DEG);
#endif

  char num[12];
  uint8_t text_size = 6;
  int num_y = 80;

  if (show_decimal) {
    float q = quantize_tenth_hysteresis(display_deg);
    snprintf(num, sizeof(num), "%.1f", q);
    if (q >= 10.0f) {
      text_size = 4;  // 如 "89.9" / "45.0"
      num_y = 88;
    } else {
      text_size = 5;  // 如 "0.0" / "9.8"
      num_y = 84;
    }
  } else {
    int deg_i = (int)lroundf(display_deg);
    snprintf(num, sizeof(num), "%d", deg_i);
    text_size = (deg_i >= 10) ? 5 : 6;
    num_y = (text_size == 6) ? 80 : 84;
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

  // 真实物理横向水准气泡管（始终按实际重力连续滑动，绝不在 25°/38° 瞬移或反向）
  const int track_w = 112;
  const int track_h = 26;
  const int tx = CX - track_w / 2;
  const int ty = 138;
  const int mid_y = ty + track_h / 2;
  canvas->fillRoundRect(tx, ty, track_w, track_h, track_h / 2, COL_TRACK);

  // 非线性平滑弧形水准管映射（tanh 曲线）：
  //   0° ~ ±1.0°：气泡完整落在两条对准刻线内（与 OK 判定精确一致）
  //   ±1° ~ ±15°：柔顺滑向较高一端，不会在 7° 突然撞墙卡死
  //   ±15° ~ ±90°：自然贴靠在较高一端，永不跳变、永不反向
  const float max_offset = (track_w / 2.0f) - (float)BUBBLE_R - 3.0f;
  const float scale_deg = max_offset / DEG_TO_PX;
  float signed_vial = invert_bubble ? -vial_deg : vial_deg;
  float target_bx = max_offset * tanhf(signed_vial / scale_deg);
  if (!bubble_primed) {
    bubble_px_f = target_bx;
    bubble_primed = true;
  } else {
    // 液体粘滞阻尼插值，60fps 下丝滑跟手不生硬
    bubble_px_f += (target_bx - bubble_px_f) * 0.30f;
  }
  int px = CX + (int)lroundf(bubble_px_f);

  // 先画气泡（在玻璃管内部）
  bool bubble_centered = (fabsf(vial_deg) < LEVEL_ENTER_DEG);
  uint16_t bub_col = (leveled && target_deg == 0) ? COL_MARK : (bubble_centered ? COL_MARK : COL_BUBBLE);
  canvas->fillCircle(px, mid_y, BUBBLE_R, bub_col);
  canvas->drawCircle(px, mid_y, BUBBLE_R, COL_TRACK_ED);
  // 气泡顶部液面高光
  canvas->fillCircle(px - 3, mid_y - 3, 2, (bub_col == COL_MARK) ? 0xB7F6 : 0xDEFB);

  // 再画玻璃管外壁与对准刻线（盖在气泡上层，像真实水准泡管一样清晰对齐！）
  int ok_half_px = (int)lroundf(max_offset * tanhf(LEVEL_ENTER_DEG / scale_deg));
  int mark_off = BUBBLE_R + ok_half_px;
  if (mark_off > track_w / 2 - 4) mark_off = track_w / 2 - 4;
  canvas->drawFastVLine(CX - mark_off, ty + 2, track_h - 4, COL_NUM);
  canvas->drawFastVLine(CX - mark_off - 1, ty + 2, track_h - 4, COL_TRACK_ED);
  canvas->drawFastVLine(CX + mark_off, ty + 2, track_h - 4, COL_NUM);
  canvas->drawFastVLine(CX + mark_off + 1, ty + 2, track_h - 4, COL_TRACK_ED);
  // 中央细基准线（上下各留 5px 刻痕，既精准又不糊住气泡）
  canvas->drawFastVLine(CX, ty + 2, 5, COL_MARK);
  canvas->drawFastVLine(CX, ty + track_h - 7, 5, COL_MARK);
  canvas->drawRoundRect(tx, ty, track_w, track_h, track_h / 2, COL_TRACK_ED);

  // 气泡管下方显示实时电池电量图标与百分比
  draw_battery_widget(173);

  canvas->flush();
}

static void print_help() {
  Serial.println("\n=== RedStick 电子水平仪（串口指令） ===");
  Serial.printf("传感器：%s (0x%02X)\n", imu_name(), imu_addr);
  Serial.printf("硬件零偏：bias=(%+.4f, %+.4f, %+.4f) g\n", bias_x, bias_y, bias_z);
  Serial.printf("轴比例  ：scale=(%.4f, %.4f, %.4f)\n", scale_x, scale_y, scale_z);
  Serial.printf("姿态补偿：%.3f deg  v=(%.4f,%.4f,%.4f)  c=%.5f\n",
                cal_deg, cal_vx, cal_vy, cal_vz, cal_c);
  Serial.printf("模式：%s  目标角：0%s%s  到位阈值：±%.1f°  气泡反转：%d\n",
                LEVEL_MODE_AXIS ? "尺身主轴" : "二维平放",
                (LEVEL_MODE_AXIS && ENABLE_45_MODE) ? "/45" : "",
                (LEVEL_MODE_AXIS && ENABLE_90_MODE) ? "/90" : "",
                LEVEL_ENTER_DEG, invert_bubble ? 1 : 0);
#if BAT_ADC_PIN >= 0
  if (bat_pct >= 0) {
    Serial.printf("电池检测：%.2f V (%s%d%%)\n", bat_v, bat_usb ? "USB/" : "", bat_pct);
  } else {
    Serial.printf("电池检测：未检测到分压电压 (GPIO%d 读数=%.2f V)\n", BAT_ADC_PIN, bat_v);
  }
#endif
  Serial.println("指令：6 = 六面全标定（静止自动采面，s 手动采面，q 退出）");
  Serial.println("      c = 快速水平归零 | i = 反转气泡方向 | 1/2/3 = 三姿零偏 | r = 清除校准 | d = 实时数据 | h = 帮助\n");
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
#if BAT_ADC_PIN >= 0
  analogReadResolution(12);
  analogSetPinAttenuation(BAT_ADC_PIN, ADC_11db);
  battery_sample_now();
  bat_last_ms = millis();
#endif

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
  bool six_force_sample = false;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '6') {
      start_six_face_cal();
    } else if ((ch == 's' || ch == 'S') && six_cal_active) {
      six_force_sample = true;
    } else if ((ch == 'q' || ch == 'Q') && six_cal_active) {
      abort_six_face_cal();
    } else if (ch == 'c' || ch == 'C') {
      six_cal_active = false;
      calibrate_now();
    } else if (ch == 'i' || ch == 'I') {
      toggle_bubble_direction();
    } else if (ch == '1') {
      six_cal_active = false;
      capture_bias_pose(1);
    } else if (ch == '2') {
      six_cal_active = false;
      capture_bias_pose(2);
    } else if (ch == '3') {
      six_cal_active = false;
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

  // 2. 物理校准按键（GPIO7 接自复位轻触开关到 GND，内部已上拉）：
  //    - 正常模式：短按 = 快速水平归零；长按 2 秒（带屏幕进度条）= 进入六面标定
  //    - 六面标定模式：短按 = 手动立即采集当前面；长按 2 秒 = 退出六面标定
  bool btn_down = digitalRead(BTN_CAL) == LOW;
  if (btn_down && !btn_was_down) {
    delay(30);
    if (digitalRead(BTN_CAL) == LOW) {
      uint32_t t0 = millis();
      bool long_triggered = false;
      while (digitalRead(BTN_CAL) == LOW) {
        uint32_t held = millis() - t0;
        if (held >= 2000) {
          long_triggered = true;
          break;
        }
        if (held >= 250) {
          // 按住超过 250ms 后实时渲染 2 秒长按进度条，手感清晰不盲等
          canvas->fillScreen(COL_BG);
          canvas->drawCircle(CX, CY, 114, COL_RING);
          draw_centered_text(canvas, six_cal_active ? "EXIT CAL" : "6-FACE CAL", 76, 2, COL_TEXT);
          draw_centered_text(canvas, "HOLD 2S...", 104, 1, COL_WARN);
          const int bw = 136, bh = 14;
          const int bx = CX - bw / 2, by = 128;
          canvas->drawRoundRect(bx, by, bw, bh, 7, COL_RING);
          int fw = (int)lroundf((bw - 4) * ((float)held / 2000.0f));
          if (fw > 0) canvas->fillRoundRect(bx + 2, by + 2, fw, bh - 4, 5, COL_MARK);
          canvas->flush();
        }
        delay(20);
      }
      if (long_triggered) {
        if (six_cal_active) {
          abort_six_face_cal();
        } else {
          start_six_face_cal();
        }
        // 等待松手，防止松手瞬间误触发
        while (digitalRead(BTN_CAL) == LOW) delay(20);
        delay(40);
      } else if (six_cal_active) {
        six_force_sample = true;
      } else {
        calibrate_now();
      }
    }
  }
  btn_was_down = (digitalRead(BTN_CAL) == LOW);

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

  // 若处于六面标定模式，执行自动/手动采面逻辑
  if (six_cal_active) {
    buzzer_tick();
    step_six_face_cal(ax, ay, az, six_force_sample);
    delay(16);
    return;
  }

  // 4. 扣除硬件三轴零偏与轴比例误差，再施加 3D 最短弧校准旋转
  float raw_ax = ax, raw_ay = ay, raw_az = az;
  apply_bias_scale(ax, ay, az);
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
  float vial_deg = 0.0f;      // 真实物理水平管倾角（连续单调 -90° ~ +90°，绝不随目标角跳变）
  float target_err = 0.0f;    // 相对当前目标角（0° / 45° / 90°）的偏差（用于 OK 与蜂鸣）
  int target_deg = 0;

#if LEVEL_MODE_AXIS
  // 沿尺身长轴（Y 轴）相对于水平面的精确倾角（-90° ~ +90°），平放/侧贴墙/倒扣全支持
  float axis_deg = atan2f(fy, sqrtf(fx * fx + fz * fz)) * RAD_TO_DEG;
  float abs_deg = fabsf(axis_deg);
  target_deg = select_target_angle(abs_deg);
  active_target = target_deg;
  display_deg = abs_deg;
  vial_deg = axis_deg;

  if (target_deg == 0) {
    target_err = axis_deg;
  } else if (target_deg == 45) {
    target_err = (axis_deg >= 0.0f) ? (axis_deg - 45.0f) : (axis_deg + 45.0f);
  } else {
    target_err = 90.0f - abs_deg;
  }
#else
  // 二维平放模式：真实平面法向量倾角（0° ~ 90°），无大角度畸变
  display_deg = atan2f(sqrtf(fx * fx + fy * fy), fabsf(fz)) * RAD_TO_DEG;
  vial_deg = atan2f(fy, sqrtf(fx * fx + fz * fz)) * RAD_TO_DEG;
  target_err = display_deg;
  target_deg = 0;
  active_target = 0;
#endif

  float abs_err = fabsf(target_err);
  bool now_level = in_level ? (abs_err < LEVEL_LEAVE_DEG) : (abs_err < LEVEL_ENTER_DEG);

  // 7. 美沃奇式蜂鸣状态机（三档渐进加速 + 非阻塞到位长鸣，与 OK 绿屏瞬时同步）
  buzzer_tick();
  if (now_level && !in_level) {
    buzz_target();
  } else if (!now_level && in_level) {
    if (LEVEL_BEEP_HOLD) buzz_stop();  // 离开水平立刻停掉持续长鸣
  } else if (!now_level) {
    if (abs_err < BEEP_NEAR3_DEG) {
      buzz_click(BEEP_CLICK_MS, BEEP_GAP_FAST);
    } else if (abs_err < BEEP_NEAR2_DEG) {
      buzz_click(BEEP_CLICK_MS, BEEP_GAP_MID);
    } else if (abs_err < BEEP_NEAR1_DEG) {
      buzz_click(BEEP_CLICK_MS, BEEP_GAP_SLOW);
    }
  }
  in_level = now_level;

  // 8. 更新电量并刷新圆屏画面
  battery_tick();
  draw_frame(display_deg, vial_deg, target_err, target_deg, in_level);

  // 9. 可选串口实时输出（输入 d 开启）
  if (serial_stream) {
    uint32_t now = millis();
    if ((int32_t)(now - last_stream_ms) >= 150) {
      last_stream_ms = now;
      Serial.printf("deg=%.2f  target=%d  err=%+.2f  level=%d  bat=%.2fV(%d%%)  raw=(%+.3f,%+.3f,%+.3f)  g=(%+.3f,%+.3f,%+.3f)\n",
                    display_deg, target_deg, target_err, in_level ? 1 : 0,
                    bat_v, bat_pct, raw_ax, raw_ay, raw_az, fx, fy, fz);
    }
  }

  delay(16);
}
