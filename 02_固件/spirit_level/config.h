#pragma once

// ===== 硬件引脚：ESP32-C3 Super Mini =====
// 圆屏 GC9A01（SPI）
#define TFT_SCK   2
#define TFT_MOSI  4
#define TFT_CS    5
#define TFT_DC    1
#define TFT_RST   0
#define TFT_BL    -1         // 7 针圆屏无 BLK（背光常亮），释放 GPIO3 给电量检测；若 8 针屏接了 BLK 到 3，请改回 3 并把 BAT_ADC_PIN 改为 -1

// 电池电量检测（复用 GPIO3 = ADC1_CH3）：ESP32 5V（开关后）──[5kΩ]── GPIO3 ──[5kΩ]── GND
// 若未焊接分压电阻，改为 -1 关闭电量显示
#define BAT_ADC_PIN       3
#define BAT_DIV_RATIO     2.00f  // 1:1 等值分压系数（如两颗 5kΩ / 100kΩ；若与万用表有微小差异可微调）
#define BAT_USB_THRESH_V  4.35f  // 超过该电压判定为 USB 供电
#define BAT_LOW_PCT       15     // 低于该电量百分比标红闪烁提醒充电

// MPU6050（I2C）。固件也能自动识别 ADXL345 / LIS3DH
#define I2C_SDA   8
#define I2C_SCL   10

// 有源蜂鸣器（正极接 GPIO，负极接 GND）
#define BUZZER_PIN 6
#define BUZZER_ACTIVE_HIGH 1

// 校准：GPIO7 短接到 GND 一下，或串口监视器发送 c（壳上没有这个键，可以不接）
#define BTN_CAL   7

// ===== 测量模式与目标角 =====
// 1 = 沿尺身主轴模式（推荐）：数字、变绿、蜂鸣与横向气泡完全一致，平放或靠墙竖立都能用
// 0 = 二维平放模式：以桌面双轴合成倾角为准（平放测整个台面）
#define LEVEL_MODE_AXIS   1

// 多目标角到位提示（仅在 LEVEL_MODE_AXIS = 1 时生效；0° 水平始终启用）
#define ENABLE_90_MODE    1  // 竖直 90°（靠墙测铅垂）到位全屏 OK + 蜂鸣
#define ENABLE_45_MODE    0  // 斜角 45° 到位提示（默认关闭，仅水平 0° 与垂直 90° 触发全屏 OK；需要时改 1）

// ===== 显示与气泡 =====
// 屏幕安装方向：0=原始，1=转 90°，2=转 180°，3=转 270°
// 画面上下颠倒就在 1 和 3 之间换
#define TFT_ROTATION 1
#define SCREEN_W  240
#define SCREEN_H  240
#define CX        120
#define CY        120        // 表盘圆心（居中对齐，外圈刻度不被边缘裁切）
#define RING_R    80         // 内表盘半径
#define BUBBLE_R  11         // 气泡半径（像素）
#define DEG_TO_PX 6.0f       // 气泡灵敏度：1° 对应多少像素（6.0 约 ±7° 满偏；越大越灵敏）

// 0.1° 精度显示策略：
// 1 = 接近目标角（±10° 内）自动显示 1 位小数（如 0.3° / 44.8° / 89.7°），大角度显示整数
// 2 = 始终显示 1 位小数
// 0 = 始终显示整数度
#define DECIMAL_MODE      1

// ===== 水平 / 到位判定 =====
#define LEVEL_ENTER_DEG   1.0f   // 与目标角偏差在 ±1.0° 以内算“到位”（变绿 + 到位音）
#define LEVEL_LEAVE_DEG   1.5f   // 超过 1.5° 才退出“到位”，避免在边缘来回跳、连响

// ===== 滤波与自适应卡尔曼参数 =====
// 卡尔曼滤波：静止时自动收紧抑制 0.1° 抖动，快速转动时自动放宽保持跟手
#define KF_Q_STILL        0.0008f  // 静止时的过程噪声（越小越稳，越不易抖动）
#define KF_Q_MOVE         0.08f    // 快速转动时的过程噪声（越大响应越快）
#define KF_R_BASE         0.015f   // 基础观测噪声
#define KF_MOVE_THRESH    0.045f   // 判定进入“快速移动”的加速度变化阈值（单位 g）

// 刷入新固件后第一次开机，自动把当前姿态记为 0°（刷机前先把整机放平）
// 设为 0 则保留上次的校准值
#define AUTO_CAL_ON_FLASH  1
#define AUTO_CAL_SETTLE_MS 2000    // 开机后等手离开、机身稳定再取样

// 传感器安装方向：气泡跑反了或轴向转了 90° 就改这里
#define INVERT_ROLL   0
#define INVERT_PITCH  0
#define SWAP_AXES     0
#define INVERT_BUBBLE 1            // 1 = 气泡浮向较高一端（若发现气泡往低处跑，在 0 和 1 之间切换）

// ===== 开机画面（Milwaukee Logo） =====
#define BOOT_LOGO_ENABLE  1
#define BOOT_LOGO_MS      1200   // 开机 Logo 显示时长（ms）
#define BOOT_LOGO_BG      0xC945 // 经典美沃奇红 #C92A28（想改黑底红字可设 BG=0x0000, FG=0xC945）
#define BOOT_LOGO_FG      0xFFFF // 纯白 Logo

// ===== 蜂鸣：对标美沃奇渐进接近提示 + 到位长鸣 =====
// 越接近目标角（0° / 45° / 90°），“滴”声越密（三档加速）；进入水平 OK 时立即发出到位长鸣。
// 有源蜂鸣器只有单一音调，靠「频率递增 + 到位长鸣」还原美沃奇体验。
#define BEEP_CLICK_MS      22     // 接近提示的单次短滴时长（ms）
#define BEEP_NEAR1_DEG     10.0f  // 一档慢速提示区偏差角度
#define BEEP_NEAR2_DEG     5.0f   // 二档中速提示区偏差角度
#define BEEP_NEAR3_DEG     2.5f   // 三档急促提示区偏差角度（临近到位）
#define BEEP_GAP_SLOW      500    // 一档慢速间隔（ms）
#define BEEP_GAP_MID       210    // 二档中速间隔（ms）
#define BEEP_GAP_FAST      100    // 三档急促间隔（ms）
#define LEVEL_BEEP_MS      550    // 进入水平 OK 时的到位长鸣时长（ms，非阻塞，与 OK 画面同步）
#define LEVEL_BEEP_HOLD    0      // 0 = 到位长鸣一次后静音（推荐）；1 = 保持水平期间持续长鸣（最长 4 秒防吵）
