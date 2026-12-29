#pragma once
#include <Arduino.h>

// Выберите ваш вариант железа:
// 1 = Готовые модули (LX-LISC-V1 IP2326 + Mini L298N/MX1508 + GA16 6V)
// 0 = Своя SMD-плата (BQ25886 + DRV8871 + мотор 12V)
#define BUILD_READY_MODULES 1

// --- Параметры ШИМ и плавного пуска ---
constexpr uint8_t  PWM_RES_BITS          = 8;
#if BUILD_READY_MODULES
constexpr uint32_t PWM_FREQ_HZ           = 10000; // 10 кГц оптимально для MX1508
constexpr uint8_t  PWM_WORK_DUTY         = 195;   // ~6.2В для 6V GA16 на 2S АКБ
constexpr uint8_t  PWM_CALIB_DUTY        = 160;   // Скорость калибровки в режиме Холла
constexpr uint16_t DEFAULT_SHUNT_MA      = 900;   // Порог шунта по умолчанию (проверьте ток упора!)
constexpr uint8_t  USB_DET_ACTIVE_STATE  = HIGH;  // LX-LISC VIN через делитель 10к/18к -> HIGH при зарядке
#else
constexpr uint32_t PWM_FREQ_HZ           = 20000; // 20 кГц неслышимый ШИМ для DRV8871
constexpr uint8_t  PWM_WORK_DUTY         = 240;
constexpr uint8_t  PWM_CALIB_DUTY        = 185;
constexpr uint16_t DEFAULT_SHUNT_MA      = 1200;
constexpr uint8_t  USB_DET_ACTIVE_STATE  = LOW;   // BQ25886 /PG -> активный LOW при зарядке
#endif

constexpr uint8_t  PWM_RAMP_STEP         = 15;
constexpr uint16_t BRAKE_DURATION_MS     = 150;   // Динамический тормоз IN1=1, IN2=1 перед переходом в сон

// --- Защита от заклинивания, обратной фазы и бесконечного хода ---
constexpr uint32_t STALL_STARTUP_MASK_MS    = 350;   // Игнор пускового тока при старте
constexpr uint32_t STALL_OVER_TIME_MS       = 120;   // Время перегрузки для срабатывания шунта
constexpr uint32_t ENCODER_TIMEOUT_MS       = 500;   // Таймаут импульсов в режиме Холла
constexpr int32_t  HALL_REVERSE_FAULT_TICKS = 25;    // Стоп, если тики Холла пошли в обратную сторону
constexpr uint32_t MAX_RUN_TIME_MS          = 60000; // Предельное время непрерывного хода (60 с под окно)

// --- Режим по времени ---
constexpr uint32_t DEFAULT_TRAVEL_MS     = 15000; // Время хода по умолчанию до калибровки

// --- Контроль и защита батареи 2S (6.2В .. 8.3В) ---
constexpr float    VBAT_DIVIDER_RATIO     = 4.03f; // (1МОм + 330кОм) / 330кОм
constexpr float    VBAT_MIN_V             = 6.20f;
constexpr float    VBAT_MAX_V             = 8.30f;
constexpr uint8_t  BAT_SLEEP_THRESH_V100  = 62;    // < 6.2 В -> глубокий сон (защита 18650)
constexpr uint8_t  BAT_MOVE_MIN_V100      = 64;    // < 6.4 В -> запрет запуска мотора
constexpr uint32_t BAT_REPORT_INTERVAL_MS = 3600000; // 1 час (для тестов 300000)

// --- Сеть и тайминги кнопки ---
constexpr uint32_t NO_NET_LED_TIMEOUT_MS = 180000; // Через 3 мин без сети гасим быстрое мигание LED
constexpr uint32_t BTN_DEBOUNCE_MS       = 40;
constexpr uint32_t BTN_DBLCLICK_WIN_MS   = 280;
constexpr uint32_t BTN_CALIB_HOLD_MS     = 3000;
constexpr uint32_t BTN_RESET_HOLD_MS     = 6000;