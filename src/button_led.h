#pragma once
#include <Arduino.h>

enum LedPattern : uint8_t {
    LED_OFF = 0,
    LED_SOLID,
    LED_SLOW_BLINK,
    LED_FAST_BLINK,
    LED_CHARGING
};

enum BtnEvent : uint8_t {
    BTN_NONE = 0,
    BTN_SINGLE_CLICK,
    BTN_DOUBLE_CLICK,
    BTN_HOLD_3S_CALIB,
    BTN_HOLD_6S_RESET
};

class ButtonLed {
public:
    void begin();
    BtnEvent update(bool motorMoving = false);
    void setLedPattern(LedPattern pattern);
    void blinkConfirm(uint8_t count = 2);

private:
    void updateLed(bool holdCalibCue);

    LedPattern _pattern            = LED_OFF;
    bool       _waitReleaseAtBoot  = false;
    uint32_t   _releaseStableMs    = 0;
    uint32_t   _btnDownMs          = 0;
    bool       _long6Sent          = false;
    bool       _ignoreUntilRelease = false;
    uint8_t    _clicks             = 0;
    uint32_t   _lastClickMs        = 0;
    uint32_t   _lastLedMs          = 0;
    bool       _ledState           = false;
};