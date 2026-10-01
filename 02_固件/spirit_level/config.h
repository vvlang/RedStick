#pragma once

// ===== 硬件引脚：ESP32-C3 Super Mini =====
// 圆屏 GC9A01（SPI）
#define TFT_SCK   2
#define TFT_MOSI  4
#define TFT_CS    5
#define TFT_DC    1
#define TFT_RST   0
#define TFT_BL    3          // 背光；若模块 BLK 已接 3V3，可改成 -1

// MPU6050（I2C）。固件也能自动识别 ADXL345 / LIS3DH
#define I2C_SDA   8
#define I2C_SCL   10

// 有源蜂鸣器（正极接 GPIO，负极接 GND）
#define BUZZER_PIN 6
#define BUZZER_ACTIVE_HIGH 1

// 校准：GPIO7 短接到 GND 一下，或串口监视器发送 c（壳上没有这个键，可以不接）
#define BTN_CAL   7

// ===== 显示与气泡 =====
// 屏幕安装方向：0=原始，1=转 90°，2=转 180°，3=转 270°
// 画面上下颠倒就在 1 和 3 之间换
#define TFT_ROTATION 1
#define SCREEN_W  240
#define SCREEN_H  240
#define CX        120
#define CY        112
#define RING_R    92
#define BUBBLE_R  16
#define DEG_TO_PX 18.0f      // 1° 对应多少像素；越大越灵敏
#define MAX_OFFSET (RING_R - BUBBLE_R - 4)

// ===== 水平判定 =====
#define LEVEL_ENTER_DEG  3.0f    // 倾角在 ±3° 以内算“水平”
#define LEVEL_LEAVE_DEG  3.5f    // 超过 3.5° 才退出“水平”，避免在 3° 边缘来回跳、连响
#define FILTER_ALPHA     0.88f   // 低通滤波，越接近 1 越稳、越慢

// 刷入新固件后第一次开机，自动把当前姿态记为 0°（刷机前先把整机放平）
// 设为 0 则保留上次的校准值
#define AUTO_CAL_ON_FLASH 1
#define AUTO_CAL_SETTLE_MS 2000  // 开机后等手离开、机身稳定再取样

// 传感器安装方向：气泡跑反了就改这里
#define INVERT_ROLL   0
#define INVERT_PITCH  0
#define SWAP_AXES     0
