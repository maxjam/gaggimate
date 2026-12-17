#include "Amoled_DisplayPanel.h"
#include "Arduino_GFX_Library.h"
#include "pin_config.h"
#include <algorithm>
#include <display/drivers/common/ScreenRotation.h>
#include <esp_adc_cal.h>
#include <esp_heap_caps.h>

Amoled_DisplayPanel::Amoled_DisplayPanel(const AmoledHwConfig &hw_config)
    : hwConfig(hw_config), displayBus(nullptr), display(nullptr), _touchDrv(nullptr), _wakeupMethod(WAKEUP_FROM_NONE),
      _sleepTimeUs(0), currentBrightness(0) {
    _rotation = 0;
}

Amoled_DisplayPanel::~Amoled_DisplayPanel() {
    uninstallSD();

    if (_rotStrip) {
        heap_caps_free(_rotStrip);
        _rotStrip = nullptr;
    }

    if (_touchDrv) {
        delete _touchDrv;
        _touchDrv = nullptr;
    }
    if (display) {
        display->setBrightness(0);
        if (hwConfig.lcd_en != -1) {
            digitalWrite(hwConfig.lcd_en, LOW);
        }
        delete display;
        display = nullptr;
    }
    if (displayBus) {
        delete displayBus;
        displayBus = nullptr;
    }
}

bool Amoled_DisplayPanel::begin(Amoled_Display_Panel_Color_Order order) {
    bool success = true;

    success &= initTouch();
    success &= initDisplay(order);

    return success;
}

bool Amoled_DisplayPanel::installSD() {
    pinMode(hwConfig.sd_cs, OUTPUT);
    digitalWrite(hwConfig.sd_cs, HIGH);

    SD_MMC.setPins(hwConfig.sd_sclk, hwConfig.sd_mosi, hwConfig.sd_miso);

    // maxOpenFiles 5 -> 10: shot history lives on SD, and the web server serves
    // many .slog files concurrently alongside live shot logging + index access;
    // the default of 5 exhausts and throws "too many open files". [GM-90]
    return SD_MMC.begin("/sdcard", true, false, BOARD_MAX_SDMMC_FREQ, 10);
}

void Amoled_DisplayPanel::uninstallSD() {
    SD_MMC.end();
    digitalWrite(hwConfig.sd_cs, LOW);
    pinMode(hwConfig.sd_cs, INPUT);
}

void Amoled_DisplayPanel::setBrightness(uint8_t level) {
    const int target = std::min(level * 16, 255);
    const int step = target > currentBrightness ? 1 : -1;
    for (int i = currentBrightness; i != target + step; i += step) {
        display->setBrightness(i);
        delay(1);
    }
    currentBrightness = target;
}

uint8_t Amoled_DisplayPanel::getBrightness() { return (this->currentBrightness + 1) / 16; }

Amoled_Display_Panel_Type Amoled_DisplayPanel::getModel() { return panelType; }

const char *Amoled_DisplayPanel::getTouchModelName() { return _touchDrv->getModelName(); }

void Amoled_DisplayPanel::enableTouchWakeup() {
    if (hwConfig.tp_int == -1) {
        ESP_LOGW("Amoled_DisplayPanel", "Touch wakeup is not supported: tp_int is not wired");
        return;
    }
    _wakeupMethod = WAKEUP_FROM_TOUCH;
}

void Amoled_DisplayPanel::enableButtonWakeup() { _wakeupMethod = WAKEUP_FROM_BUTTON; }

void Amoled_DisplayPanel::enableTimerWakeup(uint64_t time_in_us) {
    _wakeupMethod = WAKEUP_FROM_TIMER;
    _sleepTimeUs = time_in_us;
}

void Amoled_DisplayPanel::sleep() {
    if (WAKEUP_FROM_NONE == _wakeupMethod) {
        return;
    }

    setBrightness(0);

    if (WAKEUP_FROM_TOUCH != _wakeupMethod) {
        if (_touchDrv) {
            pinMode(hwConfig.tp_int, OUTPUT);
            digitalWrite(hwConfig.tp_int, LOW); // Before touch to set sleep, it is necessary to set INT to LOW

            _touchDrv->sleep();
        }
    }

    switch (_wakeupMethod) {
    case WAKEUP_FROM_TOUCH: {
        int16_t x_array[1];
        int16_t y_array[1];
        uint8_t get_point = 1;
        pinMode(hwConfig.tp_int, INPUT);

        // Wait for the finger to be lifted from the screen
        while (!digitalRead(hwConfig.tp_int)) {
            delay(100);
            // Clear touch buffer
            getPoint(x_array, y_array, get_point);
        }

        delay(2000); // Wait for the interrupt level to stabilize
        esp_sleep_enable_ext1_wakeup(_BV(hwConfig.tp_int), ESP_EXT1_WAKEUP_ANY_LOW);
    } break;
    case WAKEUP_FROM_BUTTON:
        esp_sleep_enable_ext1_wakeup(_BV(0), ESP_EXT1_WAKEUP_ANY_LOW);
        break;
    case WAKEUP_FROM_TIMER:
        esp_sleep_enable_timer_wakeup(_sleepTimeUs);
        break;
    default:
        // Default GPIO0 Wakeup
        esp_sleep_enable_ext1_wakeup(_BV(0), ESP_EXT1_WAKEUP_ANY_LOW);
        break;
    }

    Wire.end();

    pinMode(hwConfig.i2c_scl, OPEN_DRAIN);
    pinMode(hwConfig.i2c_sda, OPEN_DRAIN);

    Serial.end();

    esp_deep_sleep_start();
}
void Amoled_DisplayPanel::wakeup() {}

uint8_t Amoled_DisplayPanel::getPoint(int16_t *x_array, int16_t *y_array, uint8_t get_point) {
    if (touchType == TOUCH_CST92XX) {
        const uint8_t touched = _touchDrv->getPoint(x_array, y_array, _touchDrv->getSupportTouchPoint());
        // fork (maxa4turbo.20): board mounted turned. LVGL reads one point, so the first one is turned back.
        if (touched > 0 && _userTurns != 0) {
            screen_rotation::touchToLogical(_userTurns, static_cast<int16_t>(width()), x_array[0], y_array[0]);
        }
        return touched;
    }

    if (!_touchDrv || !_touchDrv->isPressed()) {
        return 0;
    }

    uint8_t points = _touchDrv->getPoint(x_array, y_array, get_point);

    for (uint8_t i = 0; i < points; i++) {
        int16_t rawX = x_array[i] + hwConfig.lcd_gram_offset_x;
        int16_t rawY = y_array[i] + hwConfig.lcd_gram_offset_y;

        switch (_rotation) {
        case 1: // 90°
            x_array[i] = rawY;
            y_array[i] = width() - rawX;
            break;
        case 2: // 180°
            x_array[i] = width() - rawX;
            y_array[i] = height() - rawY;
            break;
        case 3: // 270°
            x_array[i] = height() - rawY;
            y_array[i] = rawX;
            break;
        default: // 0°
            x_array[i] = rawX;
            y_array[i] = rawY;
            break;
        }
    }

    // fork (maxa4turbo.20): board mounted turned, see setUserRotation()
    if (points > 0 && _userTurns != 0) {
        screen_rotation::touchToLogical(_userTurns, static_cast<int16_t>(width()), x_array[0], y_array[0]);
    }

    return points;
}

bool Amoled_DisplayPanel::isPressed() {
    if (_touchDrv) {
        return _touchDrv->isPressed();
    }
    return 0;
}

uint16_t Amoled_DisplayPanel::getBattVoltage(void) {
    if (hwConfig.battery_voltage_adc_data == -1) {
        return 0;
    }
    esp_adc_cal_characteristics_t adc_chars;
    esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_12, ADC_WIDTH_BIT_12, 1100, &adc_chars);

    const int number_of_samples = 20;
    uint32_t sum = 0;
    for (int i = 0; i < number_of_samples; i++) {
        sum += analogRead(hwConfig.battery_voltage_adc_data);
        delay(2);
    }
    sum = sum / number_of_samples;

    return esp_adc_cal_raw_to_voltage(sum, &adc_chars) * 2;
}

void Amoled_DisplayPanel::pushColors(uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint16_t *data) {
    if (!(displayBus && display)) {
        return;
    }

    // fork (maxa4turbo.20): board mounted turned. LVGL runs this panel in direct mode, so `data` is the whole upright
    // frame. The panel gets the same full-frame window and the same number of pixels as without rotation; the pixels
    // are put in panel order a strip at a time in internal RAM and sent strip after strip. The window is set once,
    // each strip continues the memory write where the last one stopped (the library's own text and bitmap drawing
    // sends its pixels to this panel in separate writes like that).
    if (_userTurns != 0 && x == 0 && y == 0 && width == hwConfig.lcd_width && height == hwConfig.lcd_height && _rotStrip) {
        const int16_t n = static_cast<int16_t>(width);
        display->startWrite();
        display->writeAddrWindow(0, 0, width, height);
        for (int16_t y0 = 0; y0 < n; y0 += _rotStripRows) {
            const int16_t rows = static_cast<int16_t>(std::min<int>(_rotStripRows, n - y0));
            screen_rotation::fillRows(_userTurns, n, data, y0, rows, _rotStrip);
            display->writePixels(_rotStrip, static_cast<uint32_t>(rows) * n);
        }
        display->endWrite();
        return;
    }

    display->draw16bitRGBBitmap(x, y, data, width, height);
}

// fork (maxa4turbo.20): RAM for one strip of the turned frame. Internal RAM on purpose (the frame it is built from
// is in PSRAM and goes through the cache).
// maxa4turbo.23: 2 rows (1.9 KB) instead of 16 (14.9 KB). The bus sends at most 1024 pixels at once anyway, so a strip of
// 2 rows (932 pixels) costs the same number of transfers per frame, and 13 KB of internal RAM go back to Wi-Fi and the
// web server, which had about 28 KB left with the 16-row strip.
bool Amoled_DisplayPanel::ensureRotationStrip() {
    if (_rotStrip) {
        return true;
    }
    if (_rotStripFailed) {
        return false;
    }
    for (const int16_t rows : {2, 1}) {
        const size_t bytes = static_cast<size_t>(rows) * hwConfig.lcd_width * sizeof(uint16_t);
        auto *strip = static_cast<uint16_t *>(heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        if (strip) {
            _rotStrip = strip;
            _rotStripRows = rows;
            ESP_LOGI("Amoled_DisplayPanel", "Screen rotation: strip of %d rows (%u bytes)", rows, static_cast<unsigned>(bytes));
            return true;
        }
    }
    _rotStripFailed = true;
    ESP_LOGE("Amoled_DisplayPanel", "Screen rotation: no RAM for a strip, picture stays as built");
    return false;
}

void Amoled_DisplayPanel::setUserRotation(int quarterTurns) {
    uint8_t turns = screen_rotation::normalize(quarterTurns);
    if (turns != 0 && hwConfig.lcd_width != hwConfig.lcd_height) {
        ESP_LOGW("Amoled_DisplayPanel", "Screen rotation needs a square panel");
        turns = 0;
    }
    if (turns != 0 && !ensureRotationStrip()) {
        turns = 0;
    }
    _userTurns = turns;
}

void Amoled_DisplayPanel::setRotation(uint8_t rotation) {
    _rotation = rotation;

    if (displayBus && display) {
        display->setRotation(rotation);
    }
}

bool Amoled_DisplayPanel::initTouch() {
    TouchDrvCST92xx *tmp = new TouchDrvCST92xx();
    tmp->setPins(hwConfig.tp_rst, hwConfig.tp_int);

    if (tmp->begin(Wire, CST92XX_DEVICE_ADDRESS, hwConfig.i2c_sda, hwConfig.i2c_scl)) {
        _touchDrv = tmp;
        ESP_LOGI("Amoled_DisplayPanel", "Successfully initialized %s!\n", _touchDrv->getModelName());
        tmp->setMaxCoordinates(466, 466);
        if (hwConfig.mirror_touch) {
            tmp->setMirrorXY(true, true);
        }

        touchType = TOUCH_CST92XX;
        panelType = DISPLAY_1_75_INCHES;
        return true;
    }
    delete tmp;

    TouchDrvFT6X36 *tmp2 = new TouchDrvFT6X36();
    tmp2->setPins(hwConfig.tp_rst, hwConfig.tp_int);

    if (tmp2->begin(Wire, FT3168_DEVICE_ADDRESS, hwConfig.i2c_sda, hwConfig.i2c_scl)) {
        tmp2->interruptTrigger();

        _touchDrv = tmp2;
        ESP_LOGI("Amoled_DisplayPanel", "Successfully initialized %s!\n", _touchDrv->getModelName());

        touchType = TOUCH_FT3168;
        panelType = DISPLAY_1_43_INCHES;
        return true;
    }
    delete tmp2;

    ESP_LOGE("Amoled_DisplayPanel", "Unable to find touch device.");
    return false;
}

bool Amoled_DisplayPanel::initDisplay(Amoled_Display_Panel_Color_Order colorOrder) {
    if (displayBus == nullptr) {
        displayBus =
            new Arduino_ESP32QSPI(hwConfig.lcd_cs /* CS */, hwConfig.lcd_sclk /* SCK */, hwConfig.lcd_sdio0 /* SDIO0 */,
                                  hwConfig.lcd_sdio1 /* SDIO1 */, hwConfig.lcd_sdio2 /* SDIO2 */, hwConfig.lcd_sdio3 /* SDIO3 */);

        display = new CO5300(displayBus, hwConfig.lcd_rst /* RST */, _rotation /* rotation */, false /* IPS */,
                             hwConfig.lcd_width, hwConfig.lcd_height, hwConfig.lcd_gram_offset_x /* col offset 1 */,
                             0 /* row offset 1 */, hwConfig.lcd_gram_offset_y /* col_offset2 */, 0 /* row_offset2 */, colorOrder);
    }

    if (hwConfig.lcd_en != -1) {
        pinMode(hwConfig.lcd_en, OUTPUT);
        digitalWrite(hwConfig.lcd_en, HIGH);
    }

    bool success = display->begin(80000000);
    if (!success) {
        ESP_LOGE("Amoled_DisplayPanel", "Failed to initialize display");
        return false;
    }

    switch (panelType) {
    case DISPLAY_1_75_INCHES:
        setRotation(hwConfig.rotation_175);
        break;
    case DISPLAY_1_43_INCHES:
    case DISPLAY_UNKNOWN:
    default:
        setRotation(0);
        break;
    }

    // required for correct GRAM initialization
    displayBus->writeCommand(CO5300_C_PTLON);
    display->fillScreen(BLACK);

    return success;
}
