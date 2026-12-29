#include "button_led.h"
#include "pins.h"
#include "config.h"

void ButtonLed::begin() {
    pinMode(PIN_BTN_PAIR, INPUT_PULLUP);
    pinMode(PIN_LED_STAT, OUTPUT);
    digitalWrite(PIN_LED_STAT, LOW);

    // Если кнопка зажата при подаче питания / после сброса — ждём отпускания
    _waitReleaseAtBoot = (digitalRead(PIN_BTN_PAIR) == LOW);
    _releaseStableMs   = 0;
}

void ButtonLed::setLedPattern(LedPattern pattern) {
    _pattern = pattern;
}

void ButtonLed::blinkConfirm(uint8_t count) {
    for (uint8_t i = 0; i < count; i++) {
        digitalWrite(PIN_LED_STAT, HIGH);
        delay(80);
        digitalWrite(PIN_LED_STAT, LOW);
        delay(80);
    }
}

BtnEvent ButtonLed::update(bool motorMoving) {
    bool rawPressed = (digitalRead(PIN_BTN_PAIR) == LOW);
    uint32_t now    = millis();

    // 1. Защита от зажатой при старте кнопки
    if (_waitReleaseAtBoot) {
        updateLed(false);
        if (!rawPressed) {
            if (_releaseStableMs == 0) _releaseStableMs = now;
            if (now - _releaseStableMs >= BTN_DEBOUNCE_MS) {
                _waitReleaseAtBoot = false;
            }
        } else {
            _releaseStableMs = 0;
        }
        return BTN_NONE;
    }

    bool holdCalibCue = false;

    // 2. Обработка нажатия и удержания
    if (rawPressed) {
        if (_btnDownMs == 0) {
            _btnDownMs          = now;
            _long6Sent          = false;
            _ignoreUntilRelease = false;
        }

        if (!_ignoreUntilRelease) {
            uint32_t held = now - _btnDownMs;

            // Если мотор едет — мгновенный стоп по нажатию (через 40 мс антидребезга)
            if (motorMoving && held >= BTN_DEBOUNCE_MS) {
                _ignoreUntilRelease = true;
                _clicks = 0;
                updateLed(false);
                return BTN_SINGLE_CLICK;
            }

            // 6 секунд удержания -> немедленный сброс Zigbee
            if (held >= BTN_RESET_HOLD_MS && !_long6Sent) {
                _long6Sent          = true;
                _ignoreUntilRelease = true;
                _clicks             = 0;
                updateLed(false);
                return BTN_HOLD_6S_RESET;
            }

            // 3..6 секунд -> визуальная подсказка светодиодом (мотор ещё не запускаем)
            if (held >= BTN_CALIB_HOLD_MS) {
                holdCalibCue = true;
            }
        }
    } else if (_btnDownMs > 0) {
        // Кнопка отпущена
        uint32_t held = now - _btnDownMs;
        _btnDownMs = 0;

        if (!_ignoreUntilRelease && !_long6Sent) {
            if (held >= BTN_CALIB_HOLD_MS) {
                _clicks = 0;
                updateLed(false);
                return BTN_HOLD_3S_CALIB;
            }
            if (held >= BTN_DEBOUNCE_MS) {
                _clicks++;
                _lastClickMs = now;
                if (_clicks >= 2) {
                    _clicks = 0;
                    updateLed(false);
                    return BTN_DOUBLE_CLICK;
                }
            }
        }
        _ignoreUntilRelease = false;
    }

    updateLed(holdCalibCue);

    // 3. Одиночный клик после окна ожидания второго нажатия
    if (_clicks > 0 && (now - _lastClickMs > BTN_DBLCLICK_WIN_MS)) {
        _clicks = 0;
        return BTN_SINGLE_CLICK;
    }

    return BTN_NONE;
}

void ButtonLed::updateLed(bool holdCalibCue) {
    uint32_t now = millis();

    // Подсказка на 3..6 секунде удержания: частая вспышка 150 мс
    if (holdCalibCue) {
        if (now - _lastLedMs >= 150) {
            _lastLedMs = now;
            _ledState = !_ledState;
            digitalWrite(PIN_LED_STAT, _ledState);
        }
        return;
    }

    switch (_pattern) {
        case LED_OFF:
            digitalWrite(PIN_LED_STAT, LOW);
            break;
        case LED_SOLID:
            digitalWrite(PIN_LED_STAT, HIGH);
            break;
        case LED_SLOW_BLINK:
            if (now - _lastLedMs >= 400) {
                _lastLedMs = now;
                _ledState = !_ledState;
                digitalWrite(PIN_LED_STAT, _ledState);
            }
            break;
        case LED_FAST_BLINK:
            if (now - _lastLedMs >= 120) {
                _lastLedMs = now;
                _ledState = !_ledState;
                digitalWrite(PIN_LED_STAT, _ledState);
            }
            break;
        case LED_CHARGING:
            if (now - _lastLedMs >= (_ledState ? 100 : 1900)) {
                _lastLedMs = now;
                _ledState = !_ledState;
                digitalWrite(PIN_LED_STAT, _ledState);
            }
            break;
    }
}