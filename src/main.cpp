#include <Arduino.h>
#include <ctype.h>
#include "Zigbee.h"
#include "esp_pm.h"
#include "esp_sleep.h"
#include "pins.h"
#include "config.h"
#include "motor_ctrl.h"
#include "button_led.h"

#include <stdarg.h>

extern "C" int __wrap_log_printf(const char *format, ...) {
    va_list args;
    va_start(args, format);
    int ret = vprintf(format, args);
    va_end(args);
    return ret;
}

#define FW_VERSION             1
#define ZB_COVER_ENDPOINT      1
#define INTERVIEW_GRACE_MS     20000

enum ZbCmdType : uint8_t {
    CMD_STOP = 0,
    CMD_GOTO
};

struct ZbCmd {
    ZbCmdType type;
    uint8_t   pct;
};

ZigbeeWindowCovering zbCover(ZB_COVER_ENDPOINT);
MotorCtrl motor;
ButtonLed ui;

QueueHandle_t        cmdQ        = nullptr;
esp_pm_lock_handle_t noSleepLock = nullptr;
bool     pmSupported   = false;
bool     sleepBlocked  = false;
volatile bool g_zbMaySleep = false;  // читается задачей Zigbee
uint32_t connectedAtMs = 0;
uint32_t lostNetAtMs   = 0;

bool     inCalibration = false;
uint8_t  calibStage    = 0;
bool     wasMoving     = false;
bool     wasConnected  = false;

static char    cmdBuf[64];
static uint8_t cmdLen = 0;

void setSleepBlocked(bool block) {
    g_zbMaySleep = pmSupported && !block;
    if (!pmSupported || !noSleepLock || block == sleepBlocked) return;
    if (block) {
        esp_pm_lock_acquire(noSleepLock);
        Serial.println("[PM] Sleep blocked (Active mode)");
    } else {
        esp_pm_lock_release(noSleepLock);
        Serial.println("[PM] Light Sleep allowed (Power saving)");
    }
    sleepBlocked = block;
}

bool readJumperToGndZeroLeak(uint8_t pin) {
    pinMode(pin, INPUT_PULLUP);
    delayMicroseconds(50);
    bool grounded = (digitalRead(pin) == LOW);
    pinMode(pin, INPUT);
    return grounded;
}

// ============================================================
// Отправка текущей позиции и батареи в Zigbee
// ============================================================
void publishPosition() {
    uint8_t pct = motor.getCurrentPercent();
    zbCover.setLiftPercentage(pct);
    if (!Zigbee.connected()) return;

    esp_zb_zcl_report_attr_cmd_t r = {};
    r.address_mode                  = ESP_ZB_APS_ADDR_MODE_DST_ADDR_ENDP_NOT_PRESENT;
    r.zcl_basic_cmd.src_endpoint    = ZB_COVER_ENDPOINT;
    r.clusterID                     = ESP_ZB_ZCL_CLUSTER_ID_WINDOW_COVERING;
    r.attributeID                   = ESP_ZB_ZCL_ATTR_WINDOW_COVERING_CURRENT_POSITION_LIFT_PERCENTAGE_ID;
    r.direction                     = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI;
    r.manuf_code                    = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC;

    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_zcl_report_attr_cmd_req(&r);
    esp_zb_lock_release();
}

void reportBatteryNow() {
    uint8_t pct  = motor.readBatteryPercent();
    uint8_t v100 = motor.readBatteryVoltage100mV();
    zbCover.setBatteryVoltage(v100);
    zbCover.setBatteryPercentage(pct);
    zbCover.reportBatteryPercentage();
}

// ============================================================
// Коллбэки Zigbee (только кладут команду в очередь, без гонок!)
// ============================================================
void postZbCmd(ZbCmdType type, uint8_t pct = 0) {
    if (!cmdQ) return;
    ZbCmd c{type, pct};
    xQueueSend(cmdQ, &c, 0);
}

void onZbOpen()                     { postZbCmd(CMD_GOTO, 0); }
void onZbClose()                    { postZbCmd(CMD_GOTO, 100); }
void onZbStop()                     { postZbCmd(CMD_STOP); }
void onZbGoToPercent(uint8_t pct)   { postZbCmd(CMD_GOTO, pct); }

void processZbCommands() {
    if (!cmdQ) return;
    ZbCmd c;
    while (xQueueReceive(cmdQ, &c, 0) == pdTRUE) {
        inCalibration = false;
        if (c.type == CMD_STOP) {
            Serial.println("[ZB] CMD: STOP");
            motor.stop(STOP_USER);
            publishPosition();
        } else {
            Serial.printf("[ZB] CMD: GoToPercent = %u%%\n", c.pct);
            setSleepBlocked(true);
            motor.moveToPercent(c.pct);
        }
    }
}

// ============================================================
// Защита АКБ от глубокого разряда (< 6.2 В)
// ============================================================
void guardBattery() {
    if (motor.isMoving()) return;
    uint8_t v = motor.readBatteryVoltage100mV();
    static uint8_t lowCount = 0;

    if (v > 30 && v < BAT_SLEEP_THRESH_V100) {
        lowCount++;
        if (lowCount >= 20) {
            Serial.printf("[BAT] Critical low %.1fV -> Deep Sleep 1h!\n", v / 10.0f);
            Serial.flush();
            ui.setLedPattern(LED_OFF);
            esp_sleep_enable_timer_wakeup(3600ULL * 1000000ULL);
            esp_deep_sleep_start();
        }
        delay(50);
    } else {
        lowCount = 0;
    }
}

// ============================================================
// Обработка кнопки SW1 (GPIO9)
// ============================================================
void processButtonEvent(BtnEvent ev) {
    if (ev == BTN_NONE) return;
    setSleepBlocked(true);
    lostNetAtMs = millis();

    if (ev == BTN_HOLD_6S_RESET) {
        Serial.println("[BTN] 6s hold -> Zigbee Factory Reset!");
        motor.stop(STOP_USER);
        inCalibration = false;
        ui.setLedPattern(LED_FAST_BLINK);
        ui.blinkConfirm(5);
        esp_zb_lock_acquire(portMAX_DELAY);
        Zigbee.factoryReset();
        esp_zb_lock_release();
        return;
    }

    if (ev == BTN_HOLD_3S_CALIB) {
        Serial.println("[BTN] 3s hold -> Calibration start (going UP)");
        inCalibration = true;
        calibStage = 0;
        ui.setLedPattern(LED_SLOW_BLINK);
        uint8_t calDuty = motor.isTimeMode() ? PWM_WORK_DUTY : PWM_CALIB_DUTY;
        motor.moveContinuous(DIR_OPEN, calDuty);
        return;
    }

    if (ev == BTN_DOUBLE_CLICK) {
        Serial.println("[BTN] Double click -> Direction reversed (calibration cleared)");
        motor.stop(STOP_USER);
        motor.toggleDirection();
        ui.blinkConfirm(3);
        publishPosition();
        return;
    }

    if (ev == BTN_SINGLE_CLICK) {
        if (inCalibration) {
            uint8_t calDuty = motor.isTimeMode() ? PWM_WORK_DUTY : PWM_CALIB_DUTY;
            if (calibStage == 0) {
                motor.stop(STOP_USER);
                motor.setTopLimitZero();
                calibStage = 1;
                Serial.println("[CAL] Top limit (0%) saved -> going DOWN");
                ui.blinkConfirm(2);
                motor.moveContinuous(DIR_CLOSE, calDuty);
            } else if (motor.isTimeMode() && !motor.isMoving()) {
                inCalibration = false;
                ui.setLedPattern(LED_OFF);
                Serial.println("[CAL] Aborted: motor already stopped before click!");
                ui.blinkConfirm(5);
            } else {
                // Вызываем setBottomLimitHere ДО stop(), чтобы не считать 150мс торможения
                bool ok = motor.setBottomLimitHere();
                motor.stop(STOP_USER);
                inCalibration = false;
                ui.setLedPattern(LED_OFF);
                if (ok) {
                    if (motor.isTimeMode()) {
                        Serial.printf("[CAL] Saved TIME: up=%lums, down=%lums\n",
                                      (unsigned long)motor.getUpMs(), (unsigned long)motor.getDownMs());
                    } else {
                        Serial.printf("[CAL] Saved HALL: maxTicks=%ld\n", (long)motor.getMaxTicks());
                    }
                    ui.blinkConfirm(3);
                } else {
                    Serial.println("[CAL] FAILED! Check Hall phase C1/C2 or travel time.");
                    ui.blinkConfirm(5);
                }
                publishPosition();
            }
        } else {
            if (motor.isMoving()) {
                Serial.println("[BTN] Click -> STOP");
                motor.stop(STOP_USER);
                publishPosition();
            } else {
                uint8_t p = motor.getCurrentPercent();
                uint8_t nextPct = (p <= 2) ? 100 : (p >= 98) ? 0
                                : (motor.getLastDirection() == DIR_CLOSE ? 0 : 100);
                Serial.printf("[BTN] Click (cur=%u%%) -> Move to %u%%\n", p, nextPct);
                motor.moveToPercent(nextPct);
            }
        }
    }
}

// ============================================================
// Неблокирующий парсер Serial-команд
// ============================================================
bool parseStrictUInt(const char* s, uint32_t& out) {
    if (!s || *s == '\0') return false;
    uint32_t val = 0;
    while (*s) {
        if (!isdigit((unsigned char)*s)) return false;
        val = val * 10UL + (uint32_t)(*s - '0');
        s++;
    }
    out = val;
    return true;
}

void execSerialLine(const char* line) {
    if (strcmp(line, "status") == 0) {
        Serial.printf("[STATUS] mode=%u (0=Hall,1=Time,2=Time+Shunt), shunt=%d (%umA), cal=%d, pos=%u%%, up=%lums, dn=%lums, ticks=%ld/%ld, vbat=%.1fV, pm=%d\n",
                      (uint8_t)motor.getDriveMode(),
                      motor.isShuntEnabled(),
                      motor.getShuntMa(),
                      motor.isCalibrated(),
                      motor.getCurrentPercent(),
                      (unsigned long)motor.getUpMs(),
                      (unsigned long)motor.getDownMs(),
                      (long)motor.getCurrentTicks(),
                      (long)motor.getMaxTicks(),
                      motor.readBatteryVoltage100mV() / 10.0f,
                      pmSupported);
    } else if (strncmp(line, "upms ", 5) == 0) {
        uint32_t v = 0;
        if (parseStrictUInt(line + 5, v) && v >= 500 && v <= 180000) {
            motor.setTravelTimesMs(v, motor.getDownMs());
            Serial.printf("[CFG] upMs=%lums\n", (unsigned long)motor.getUpMs());
        } else {
            Serial.println("[ERR] Usage: upms <500..180000>");
        }
    } else if (strncmp(line, "dnms ", 5) == 0) {
        uint32_t v = 0;
        if (parseStrictUInt(line + 5, v) && v >= 500 && v <= 180000) {
            motor.setTravelTimesMs(motor.getUpMs(), v);
            Serial.printf("[CFG] dnMs=%lums\n", (unsigned long)motor.getDownMs());
        } else {
            Serial.println("[ERR] Usage: dnms <500..180000>");
        }
    } else if (strncmp(line, "shunt ", 6) == 0) {
        uint32_t ma = 0;
        if (parseStrictUInt(line + 6, ma) && ma >= 200 && ma <= 3500) {
            motor.setShuntThresholdMa((uint16_t)ma);
            Serial.printf("[CFG] shuntMa=%u\n", motor.getShuntMa());
        } else {
            Serial.println("[ERR] Usage: shunt <200..3500>");
        }
    } else {
        Serial.println("[CMD] Available: status | upms <ms> | dnms <ms> | shunt <mA>");
    }
}

void handleSerialCommands() {
    while (Serial.available() > 0) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            cmdBuf[cmdLen] = '\0';
            if (cmdLen > 0) execSerialLine(cmdBuf);
            cmdLen = 0;
        } else if (cmdLen < sizeof(cmdBuf) - 1) {
            cmdBuf[cmdLen++] = c;
        }
    }
}

// ============================================================
// SETUP & LOOP
// ============================================================
void setup() {
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    delay(200);

    bool useTime  = readJumperToGndZeroLeak(PIN_JMP_TIME);
    bool useShunt = readJumperToGndZeroLeak(PIN_JMP_SHUNT);

    Serial.println("\n[BOOT] Blind Motor Zigbee starting...");
    Serial.printf("[MODE] %s | Shunt: %s\n",
                  useTime ? (useShunt ? "TIME + SHUNT" : "TIME ONLY") : "HALL ENCODER",
                  useShunt ? "ON" : "OFF");

    pinMode(PIN_USB_DET, INPUT);

    motor.begin(useTime, useShunt);
    if (motor.needsHoming()) {
        Serial.println("[WARN] Unclean reset during move -> home to 0% or recalibrate!");
    }
    ui.begin();
    guardBattery();

    ui.blinkConfirm(useTime ? (useShunt ? 3 : 2) : 1);

    cmdQ = xQueueCreate(8, sizeof(ZbCmd));

    zbCover.setManufacturerAndModel("DIY-SmartHome", "TubularMotor-25-ZB");
    zbCover.setPowerSource(
        ZB_POWER_SOURCE_BATTERY,
        motor.readBatteryPercent(),
        motor.readBatteryVoltage100mV()
    );
    zbCover.addOTAClient(FW_VERSION, FW_VERSION, 1);

    zbCover.setCoveringType(ROLLERSHADE);
    zbCover.setConfigStatus(true, true, false, true, false, !useTime, false);
    zbCover.setLimits(0, 100, 0, 0);

    zbCover.onOpen(onZbOpen);
    zbCover.onClose(onZbClose);
    zbCover.onStop(onZbStop);
    zbCover.onGoToLiftPercentage(onZbGoToPercent);

    Zigbee.addEndpoint(&zbCover);
    Zigbee.setRxOnWhenIdle(false);

    esp_pm_config_t pm_config = {
        .max_freq_mhz = 160,
        .min_freq_mhz = 40,
        .light_sleep_enable = true
    };
    esp_err_t pmErr = esp_pm_configure(&pm_config);
    if (pmErr == ESP_OK && esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "motor_busy", &noSleepLock) == ESP_OK) {
        pmSupported = true;
        setSleepBlocked(true);
        gpio_wakeup_enable((gpio_num_t)PIN_BTN_PAIR, GPIO_INTR_LOW_LEVEL);
        esp_sleep_enable_gpio_wakeup();
        Serial.println("[PM] Light Sleep configured OK");
    } else {
        pmSupported = false;
        Serial.printf("[PM] Light Sleep unavailable (%s) -> radio sleep only\n", esp_err_to_name(pmErr));
    }

    Zigbee.begin(ZIGBEE_END_DEVICE);
    lostNetAtMs = millis();

    ui.setLedPattern(Zigbee.connected() ? LED_OFF : LED_FAST_BLINK);
}

void loop() {
    handleSerialCommands();
    processZbCommands();
    motor.update();
    processButtonEvent(ui.update(motor.isMoving()));
    guardBattery();

    bool connectedNow = Zigbee.connected();
    if (connectedNow && !wasConnected) {
        Serial.println("[ZB] Connected! Grace window 20s for interview...");
        connectedAtMs = millis();
        publishPosition();
        reportBatteryNow();
        zbCover.requestOTAUpdate();
    }
    if (!connectedNow) {
        if (wasConnected || lostNetAtMs == 0) lostNetAtMs = millis();
        connectedAtMs = 0;
    } else {
        lostNetAtMs = 0;
    }
    wasConnected = connectedNow;

    bool movingNow = motor.isMoving();

    static uint32_t lastPosRepMs = 0;
    if (movingNow && connectedNow && (millis() - lastPosRepMs >= 1000)) {
        lastPosRepMs = millis();
        publishPosition();
    }

    if (wasMoving && !movingNow) {
        Serial.printf("[MOTOR] Stopped! reason=%u, pos=%u%%\n",
                      (uint8_t)motor.getLastStopReason(),
                      motor.getCurrentPercent());
        publishPosition();
    }
    wasMoving = movingNow;

    static uint32_t calStartMs = 0;
    if (!inCalibration) {
        calStartMs = millis();
    } else if (millis() - calStartMs > 180000) {
        Serial.println("[CAL] Timeout 180s -> aborted");
        motor.stop(STOP_USER);
        inCalibration = false;
        ui.setLedPattern(LED_OFF);
    }

    static uint32_t lastBtnMs = 0;
    if (digitalRead(PIN_BTN_PAIR) == LOW) lastBtnMs = millis();

    bool needActive = !connectedNow ||
                      movingNow ||
                      inCalibration ||
                      (millis() - lastBtnMs < 1000) ||
                      (millis() - connectedAtMs < INTERVIEW_GRACE_MS);
    setSleepBlocked(needActive);

    if (!inCalibration) {
        if (!connectedNow) {
            bool ledTimeout = (lostNetAtMs > 0) && (millis() - lostNetAtMs > NO_NET_LED_TIMEOUT_MS);
            ui.setLedPattern(ledTimeout ? LED_OFF : LED_FAST_BLINK);
        } else if (digitalRead(PIN_USB_DET) == USB_DET_ACTIVE_STATE) {
            ui.setLedPattern(LED_CHARGING);
        } else {
            ui.setLedPattern(LED_OFF);
        }
    }

    static uint32_t lastBatMs = 0;
    if (connectedNow && !movingNow && (millis() - lastBatMs >= BAT_REPORT_INTERVAL_MS)) {
        lastBatMs = millis();
        reportBatteryNow();
    }

    delay(movingNow ? 5 : 25);
}