#pragma once
#include <Arduino.h>

enum MotorDir : int8_t {
    DIR_STOP  = 0,
    DIR_OPEN  = -1,
    DIR_CLOSE = 1
};

enum StopReason : uint8_t {
    STOP_NONE = 0,
    STOP_TARGET_REACHED,
    STOP_USER,
    STOP_STALL_CURRENT,
    STOP_ENCODER_TIMEOUT,
    STOP_REVERSE_FAULT,
    STOP_MAX_RUNTIME,
    STOP_LOW_BATTERY
};

enum DriveMode : uint8_t {
    MODE_HALL = 0,
    MODE_TIME_ONLY,
    MODE_TIME_SHUNT
};

class MotorCtrl {
public:
    void begin(bool useTimeMode, bool useShunt);
    void update();

    void moveToPercent(uint8_t percent);
    void moveContinuous(MotorDir dir, uint8_t duty);
    void stop(StopReason reason = STOP_USER);

    void toggleDirection();
    void setTopLimitZero();
    bool setBottomLimitHere();

    void setTravelTimesMs(uint32_t upMs, uint32_t downMs);
    void setShuntThresholdMa(uint16_t ma);

    bool       isMoving() const { return _dir != DIR_STOP; }
    bool       isTimeMode() const { return _mode != MODE_HALL; }
    bool       isShuntEnabled() const { return _shuntEnabled; }
    bool       needsHoming() const { return _needsHoming; }
    bool       isBatteryLowForMove() const;
    DriveMode  getDriveMode() const { return _mode; }
    bool       isCalibrated() const { return _calibrated; }
    MotorDir   getDirection() const { return _dir; }
    MotorDir   getLastDirection() const { return _lastDir; }
    int32_t    getCurrentTicks() const { return _posTicks; }
    int32_t    getMaxTicks() const { return _maxTicks; }
    uint32_t   getUpMs() const { return _maxUpMs; }
    uint32_t   getDownMs() const { return _maxDownMs; }
    uint16_t   getShuntMa() const { return _stallMa; }
    uint8_t    getCurrentPercent() const;
    uint16_t   readCurrentMa() const;
    uint8_t    readBatteryPercent() const;
    uint8_t    readBatteryVoltage100mV() const;
    StopReason getLastStopReason() const { return _lastStop; }

private:
    void applyPwm(MotorDir dir, uint8_t duty);
    void integrate();
    void saveState();

    static void onHallISR();
    static MotorCtrl* _instance;

    DriveMode  _mode           = MODE_HALL;
    bool       _shuntEnabled   = false;
    bool       _prefsOk        = false;
    bool       _nvsMoving      = false;
    bool       _needsHoming    = false;
    uint16_t   _stallMa        = 900;
    uint16_t   _filteredCurrMa = 0;

    // Режим Холла
    volatile int32_t  _posTicks   = 0;
    volatile uint32_t _lastHallMs = 0;
    volatile bool     _revDir     = false;
    int32_t    _startTicks        = 0;
    int32_t    _maxTicks          = 12000;
    int32_t    _targetTicks       = 0;
    int32_t    _lastSavedTicks    = -999999;

    // Режим по времени (0..10000 = 0.00%..100.00%)
    float      _posPermyriad      = 0.0f;
    float      _targetPermyriad   = 0.0f;
    uint32_t   _maxUpMs           = 15000;
    uint32_t   _maxDownMs         = 15000;
    uint32_t   _lastTimeUpdateMs  = 0;
    int32_t    _lastSavedPm       = -999999;
    bool       _homingMode        = false;

    bool       _calibrated        = false;
    bool       _targetMode        = false;
    MotorDir   _dir               = DIR_STOP;
    MotorDir   _lastDir           = DIR_CLOSE;
    StopReason _lastStop          = STOP_NONE;

    uint8_t    _targetDuty        = 0;
    uint8_t    _currentDuty       = 0;
    uint32_t   _lastRampMs        = 0;
    uint32_t   _moveStartMs       = 0;
    uint32_t   _overCurrStartMs   = 0;
};