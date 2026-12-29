#include "motor_ctrl.h"
#include "pins.h"
#include "config.h"
#include <Preferences.h>

static Preferences prefs;
MotorCtrl* MotorCtrl::_instance = nullptr;

void IRAM_ATTR MotorCtrl::onHallISR() {
    if (!_instance || _instance->_mode != MODE_HALL) return;
    bool a = digitalRead(PIN_HALL_A);
    bool b = digitalRead(PIN_HALL_B);
    int8_t step = (a == b) ? 1 : -1;
    if (_instance->_revDir) step = -step;

    _instance->_posTicks += step;
    _instance->_lastHallMs = millis();
}

void MotorCtrl::begin(bool useTimeMode, bool useShunt) {
    _instance     = this;
    _shuntEnabled = useShunt;
    _mode         = !useTimeMode ? MODE_HALL : (useShunt ? MODE_TIME_SHUNT : MODE_TIME_ONLY);

    if (!ledcAttach(PIN_MTR_IN1, PWM_FREQ_HZ, PWM_RES_BITS) ||
        !ledcAttach(PIN_MTR_IN2, PWM_FREQ_HZ, PWM_RES_BITS)) {
        Serial.println("[ERR] ledcAttach failed!");
    }
    ledcWrite(PIN_MTR_IN1, 0);
    ledcWrite(PIN_MTR_IN2, 0);

    _prefsOk = prefs.begin("blind_cfg", false);
    if (!_prefsOk) {
        Serial.println("[ERR] NVS prefs.begin failed!");
    } else {
        _revDir  = prefs.getBool("rev", false);
        _stallMa = prefs.getUShort("sma", DEFAULT_SHUNT_MA);

        if (prefs.getBool("moving", false)) {
            _needsHoming = true;
            prefs.putBool("moving", false);
            Serial.println("[WARN] Unclean reset during move -> homing recommended");
        }

        _posTicks       = prefs.getInt("pos", 0);
        _lastSavedTicks = _posTicks;
        _maxTicks       = prefs.getInt("max", 12000);

        int32_t pm    = prefs.getInt("pm", 0);
        _posPermyriad = (float)constrain(pm, 0, 10000);
        _lastSavedPm  = (int32_t)_posPermyriad;
        _maxUpMs      = max((uint32_t)500, prefs.getUInt("upMs", DEFAULT_TRAVEL_MS));
        _maxDownMs    = max((uint32_t)500, prefs.getUInt("dnMs", DEFAULT_TRAVEL_MS));

        _calibrated = (_mode == MODE_HALL)
                        ? prefs.getBool("cal_h", false)
                        : prefs.getBool("cal_t", false);
    }

    if (_mode == MODE_HALL) {
        pinMode(PIN_HALL_A, INPUT_PULLUP);
        pinMode(PIN_HALL_B, INPUT_PULLUP);
        attachInterrupt(digitalPinToInterrupt(PIN_HALL_A), onHallISR, CHANGE);
    }
}

void MotorCtrl::applyPwm(MotorDir dir, uint8_t duty) {
    if (dir == DIR_STOP) {
        ledcWrite(PIN_MTR_IN1, 255);
        ledcWrite(PIN_MTR_IN2, 255);
        delay(BRAKE_DURATION_MS);
        ledcWrite(PIN_MTR_IN1, 0);
        ledcWrite(PIN_MTR_IN2, 0);
        return;
    }

    bool goOpen = (dir == DIR_OPEN);
    if (_revDir) goOpen = !goOpen;

    if (goOpen) {
        ledcWrite(PIN_MTR_IN2, 0);
        ledcWrite(PIN_MTR_IN1, duty);
    } else {
        ledcWrite(PIN_MTR_IN1, 0);
        ledcWrite(PIN_MTR_IN2, duty);
    }
}

void MotorCtrl::integrate() {
    if (_mode == MODE_HALL || _dir == DIR_STOP) return;
    uint32_t now  = millis();
    uint32_t dt   = now - _lastTimeUpdateMs;
    _lastTimeUpdateMs = now;
    uint32_t span = (_dir == DIR_OPEN) ? _maxUpMs : _maxDownMs;
    if (span == 0) span = DEFAULT_TRAVEL_MS;
    float d = ((float)dt * 10000.0f) / (float)span;
    _posPermyriad += (_dir == DIR_OPEN) ? -d : d;
}

bool MotorCtrl::isBatteryLowForMove() const {
    uint8_t v = readBatteryVoltage100mV();
    return (v > 30 && v < BAT_MOVE_MIN_V100);
}

void MotorCtrl::moveContinuous(MotorDir dir, uint8_t duty) {
    if (dir == DIR_STOP) {
        stop(STOP_USER);
        return;
    }
    if (isBatteryLowForMove()) {
        Serial.println("[MOTOR] Battery < 6.4V! Move blocked.");
        stop(STOP_LOW_BATTERY);
        return;
    }

    // Безопасный реверс с торможением, если уже едем в другую сторону
    if (_dir != DIR_STOP && _dir != dir) {
        stop(STOP_USER);
    } else {
        integrate();
    }

    _targetMode       = false;
    _homingMode       = false;
    _dir              = dir;
    _lastDir          = dir;
    _targetDuty       = duty;
    _currentDuty      = 80;
    _startTicks       = _posTicks;
    _moveStartMs      = millis();
    _lastHallMs       = _moveStartMs;
    _lastTimeUpdateMs = _moveStartMs;
    _lastRampMs       = _moveStartMs;
    _overCurrStartMs  = 0;
    _filteredCurrMa   = 0;
    _lastStop         = STOP_NONE;

    if (_prefsOk && !_nvsMoving) {
        prefs.putBool("moving", true);
        _nvsMoving = true;
    }

    applyPwm(_dir, _currentDuty);
}

void MotorCtrl::moveToPercent(uint8_t percent) {
    percent = constrain(percent, 0, 100);

    if (_mode == MODE_HALL) {
        int32_t target = ((int64_t)percent * _maxTicks) / 100;
        if (_calibrated) target = constrain(target, 0, _maxTicks);
        _targetTicks = target;

        if (_targetTicks < _posTicks - 15) {
            moveContinuous(DIR_OPEN, PWM_WORK_DUTY);
            if (_dir != DIR_STOP) _targetMode = true;
        } else if (_targetTicks > _posTicks + 15) {
            moveContinuous(DIR_CLOSE, PWM_WORK_DUTY);
            if (_dir != DIR_STOP) _targetMode = true;
        } else {
            stop(STOP_TARGET_REACHED);
        }
        return;
    }

    float targetPm = percent * 100.0f;
    if (_mode == MODE_TIME_SHUNT && (percent == 0 || percent == 100)) {
        // Запас +10% хода на краях для доводки до физического упора по шунту
        _targetPermyriad = (percent == 0) ? -1000.0f : 11000.0f;
        if ((percent == 0 && _posPermyriad > 10.0f) || (percent == 100 && _posPermyriad < 9990.0f)) {
            moveContinuous((percent == 0) ? DIR_OPEN : DIR_CLOSE, PWM_WORK_DUTY);
            if (_dir != DIR_STOP) {
                _targetMode = true;
                _homingMode = true;
            }
        } else {
            stop(STOP_TARGET_REACHED);
        }
        return;
    }

    _targetPermyriad = targetPm;
    if (_targetPermyriad < _posPermyriad - 50.0f) {
        moveContinuous(DIR_OPEN, PWM_WORK_DUTY);
        if (_dir != DIR_STOP) _targetMode = true;
    } else if (_targetPermyriad > _posPermyriad + 50.0f) {
        moveContinuous(DIR_CLOSE, PWM_WORK_DUTY);
        if (_dir != DIR_STOP) _targetMode = true;
    } else {
        stop(STOP_TARGET_REACHED);
    }
}

void MotorCtrl::stop(StopReason reason) {
    integrate();
    if (_dir != DIR_STOP) {
        applyPwm(DIR_STOP, 0);
    }
    _posPermyriad = constrain(_posPermyriad, 0.0f, 10000.0f);
    _dir          = DIR_STOP;
    _targetDuty   = 0;
    _currentDuty  = 0;
    _targetMode   = false;
    _homingMode   = false;
    _lastStop     = reason;

    if (reason == STOP_TARGET_REACHED || reason == STOP_STALL_CURRENT) {
        _needsHoming = false;
    }
    if (_prefsOk && _nvsMoving) {
        prefs.putBool("moving", false);
        _nvsMoving = false;
    }
    saveState();
}

void MotorCtrl::update() {
    if (_dir == DIR_STOP) return;
    uint32_t now = millis();

    // 1. Плавный разгон ШИМ
    if (_currentDuty < _targetDuty && (now - _lastRampMs >= 15)) {
        _lastRampMs = now;
        _currentDuty = min((int)_targetDuty, _currentDuty + PWM_RAMP_STEP);
        applyPwm(_dir, _currentDuty);
    }

    // 2. Интегрирование позиции и жёсткий предел времени хода
    integrate();
    uint32_t limit = (_mode != MODE_HALL && _targetMode)
        ? (max(_maxUpMs, _maxDownMs) * 13UL) / 10UL
        : MAX_RUN_TIME_MS;
    if (now - _moveStartMs > limit) {
        stop(STOP_MAX_RUNTIME);
        return;
    }

    // 3. Проверка цели и обратной фазы энкодера
    if (_mode == MODE_HALL) {
        int32_t curTicks = _posTicks;
        if ((curTicks - _startTicks) * (int32_t)_dir < -HALL_REVERSE_FAULT_TICKS) {
            stop(STOP_REVERSE_FAULT);
            return;
        }
        if (_targetMode) {
            if ((_dir == DIR_OPEN  && curTicks <= _targetTicks) ||
                (_dir == DIR_CLOSE && curTicks >= _targetTicks)) {
                stop(STOP_TARGET_REACHED);
                return;
            }
        }
    } else if (_targetMode) {
        if ((_dir == DIR_OPEN  && _posPermyriad <= _targetPermyriad) ||
            (_dir == DIR_CLOSE && _posPermyriad >= _targetPermyriad)) {
            stop(STOP_TARGET_REACHED);
            return;
        }
    }

    // 4. Защита по шунту и таймауту Холла (после пускового окна)
    if (now - _moveStartMs > STALL_STARTUP_MASK_MS) {
        if (_shuntEnabled) {
            uint16_t ma = readCurrentMa();
            _filteredCurrMa = (_filteredCurrMa == 0) ? ma : (uint16_t)((_filteredCurrMa * 3UL + ma) / 4UL);
            if (_filteredCurrMa > _stallMa) {
                if (_overCurrStartMs == 0) _overCurrStartMs = now;
                if (now - _overCurrStartMs >= STALL_OVER_TIME_MS) {
                    if (_mode == MODE_TIME_SHUNT && _homingMode) {
                        if (_dir == DIR_OPEN  && _posPermyriad <= 1000.0f) _posPermyriad = 0.0f;
                        if (_dir == DIR_CLOSE && _posPermyriad >= 9000.0f) _posPermyriad = 10000.0f;
                    }
                    stop(STOP_STALL_CURRENT);
                    return;
                }
            } else {
                _overCurrStartMs = 0;
            }
        }

        if (_mode == MODE_HALL) {
            uint32_t lastHall = _lastHallMs;
            if (now - lastHall > ENCODER_TIMEOUT_MS) {
                stop(STOP_ENCODER_TIMEOUT);
                return;
            }
        }
    }
}

void MotorCtrl::toggleDirection() {
    _revDir       = !_revDir;
    _calibrated   = false;
    _posTicks     = 0;
    _posPermyriad = 0.0f;
    _lastSavedTicks = 0;
    _lastSavedPm    = 0;
    if (_prefsOk) {
        prefs.putBool("rev", _revDir);
        prefs.putBool("cal_h", false);
        prefs.putBool("cal_t", false);
        prefs.putInt("pos", 0);
        prefs.putInt("pm", 0);
    }
}

void MotorCtrl::setTopLimitZero() {
    _posTicks       = 0;
    _lastSavedTicks = 0;
    _posPermyriad   = 0.0f;
    _lastSavedPm    = 0;
    if (_prefsOk) {
        prefs.putInt("pos", 0);
        prefs.putInt("pm", 0);
    }
}

bool MotorCtrl::setBottomLimitHere() {
    if (_mode == MODE_HALL) {
        int32_t curPos = _posTicks;
        if (curPos < 200) {
            return false; // Ошибка: слишком мало импульсов или перепутана фаза C1/C2
        }
        _maxTicks   = curPos;
        _calibrated = true;
        if (_prefsOk) {
            prefs.putInt("max", _maxTicks);
            prefs.putBool("cal_h", true);
        }
        saveState();
        return true;
    }

    // Вызывается ДО stop(), чтобы не включать 150мс торможения в время хода
    uint32_t elapsed = millis() - _moveStartMs;
    if (elapsed < 500) {
        return false;
    }
    _maxDownMs    = elapsed;
    _maxUpMs      = elapsed;
    _posPermyriad = 10000.0f;
    _calibrated   = true;
    if (_prefsOk) {
        prefs.putUInt("upMs", _maxUpMs);
        prefs.putUInt("dnMs", _maxDownMs);
        prefs.putBool("cal_t", true);
    }
    saveState();
    return true;
}

void MotorCtrl::setTravelTimesMs(uint32_t upMs, uint32_t downMs) {
    _maxUpMs   = max((uint32_t)500, upMs);
    _maxDownMs = max((uint32_t)500, downMs);
    if (_prefsOk) {
        prefs.putUInt("upMs", _maxUpMs);
        prefs.putUInt("dnMs", _maxDownMs);
    }
}

void MotorCtrl::setShuntThresholdMa(uint16_t ma) {
    _stallMa = constrain(ma, (uint16_t)200, (uint16_t)3500);
    if (_prefsOk) {
        prefs.putUShort("sma", _stallMa);
    }
}

void MotorCtrl::saveState() {
    if (!_prefsOk) return;
    if (_mode == MODE_HALL) {
        int32_t cur = _posTicks;
        if (cur != _lastSavedTicks) {
            prefs.putInt("pos", cur);
            _lastSavedTicks = cur;
        }
    } else {
        int32_t curPm = (int32_t)lroundf(_posPermyriad);
        if (curPm != _lastSavedPm) {
            prefs.putInt("pm", curPm);
            _lastSavedPm = curPm;
        }
    }
}

uint8_t MotorCtrl::getCurrentPercent() const {
    if (_mode == MODE_HALL) {
        if (_maxTicks <= 0) return 0;
        long pct = (_posTicks * 100L) / _maxTicks;
        return (uint8_t)constrain(pct, 0, 100);
    }
    long pct = lroundf(_posPermyriad / 100.0f);
    return (uint8_t)constrain(pct, 0, 100);
}

uint16_t MotorCtrl::readCurrentMa() const {
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) sum += analogReadMilliVolts(PIN_ADC_CURR);
    return (uint16_t)(sum / 8);
}

uint8_t MotorCtrl::readBatteryVoltage100mV() const {
    uint32_t sum = 0;
    for (int i = 0; i < 4; i++) sum += analogReadMilliVolts(PIN_ADC_VBAT);
    float vbat = ((sum / 4.0f) / 1000.0f) * VBAT_DIVIDER_RATIO;
    return (uint8_t)constrain((int)lroundf(vbat * 10.0f), 0, 250);
}

uint8_t MotorCtrl::readBatteryPercent() const {
    float vbat = readBatteryVoltage100mV() / 10.0f;
    float pct = (vbat - VBAT_MIN_V) / (VBAT_MAX_V - VBAT_MIN_V) * 100.0f;
    return (uint8_t)constrain((int)pct, 0, 100);
}