#pragma once
#include <Arduino.h>

// Соответствие пинов схеме (ESP32-C6 SuperMini)
constexpr uint8_t PIN_ADC_VBAT  = 0;   // GPIO0  (ADC0) <- Делитель 1МОм / 330кОм от VBAT
constexpr uint8_t PIN_ADC_CURR  = 1;   // GPIO1  (ADC1) <- Выход INA180A1 (шунт R050 x20)
constexpr uint8_t PIN_USB_DET   = 2;   // GPIO2         <- Детект зарядки USB
constexpr uint8_t PIN_LED_STAT  = 3;   // GPIO3         -> Светодиод LED1 через 330 Ом
constexpr uint8_t PIN_MTR_IN1   = 4;   // GPIO4  (PWM)  -> MX1508 / DRV8871 IN1
constexpr uint8_t PIN_MTR_IN2   = 5;   // GPIO5  (PWM)  -> MX1508 / DRV8871 IN2
constexpr uint8_t PIN_HALL_A    = 6;   // GPIO6  (IRQ)  <- Датчик Холла C1
constexpr uint8_t PIN_HALL_B    = 7;   // GPIO7  (IRQ)  <- Датчик Холла C2
constexpr uint8_t PIN_BTN_PAIR  = 9;   // GPIO9  (BOOT) <- Кнопка SW1 (активный LOW)

// Аппаратные перемычки выбора режима (опрашиваются 1 раз при старте, 0 мкА в сне)
constexpr uint8_t PIN_JMP_TIME  = 18;  // GPIO18 на GND = Режим "По времени" (иначе Холл)
constexpr uint8_t PIN_JMP_SHUNT = 19;  // GPIO19 на GND = Включить защиту по шунту INA180