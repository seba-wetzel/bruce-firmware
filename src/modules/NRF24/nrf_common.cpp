#include "nrf_common.h"
#include "../../core/bus_HAL.h"
#include "../../core/mykeyboard.h"

RF24 NRFradio(bruceConfigPins.NRF24_bus.io0, bruceConfigPins.NRF24_bus.cs);
HardwareSerial NRFSerial = HardwareSerial(2); // Uses UART2 for External NRF's
SPIClass *NRFSPI;

// Cardputer ADV EXT-header wiring. All three radios share SCK/MISO/MOSI,
// while CE and CSN remain independent:
//   A: CE=4,  CSN=6 (NRFradio / configured Bruce pins)
//   B: CE=13, CSN=3
//   C: CE=15, CSN=5
// The extra instances are only probed when the configured primary bus matches
// the ADV wiring, so Cardputer Classic and every other Bruce target remain on
// the single-radio path.
#if defined(ARDUINO_M5STACK_CARDPUTER)
extern bool UseTCA8418; // Set by the board's ADV keyboard probe during setup.
static constexpr gpio_num_t NRF24_B_CE = GPIO_NUM_13;
static constexpr gpio_num_t NRF24_B_CSN = GPIO_NUM_3;
static constexpr gpio_num_t NRF24_C_CE = GPIO_NUM_15;
static constexpr gpio_num_t NRF24_C_CSN = GPIO_NUM_5;
static RF24 NRFradioB(NRF24_B_CE, NRF24_B_CSN);
static RF24 NRFradioC(NRF24_C_CE, NRF24_C_CSN);
#endif

static RF24 *activeRadios[3] = {nullptr, nullptr, nullptr};
static size_t activeRadioCount = 0;
static bool detectedRadios[3] = {false, false, false};

static bool isCardputerAdvNrfWiring() {
#if defined(ARDUINO_M5STACK_CARDPUTER)
    return UseTCA8418 && bruceConfigPins.NRF24_bus.sck == GPIO_NUM_40 &&
           bruceConfigPins.NRF24_bus.miso == GPIO_NUM_39 && bruceConfigPins.NRF24_bus.mosi == GPIO_NUM_14 &&
           bruceConfigPins.NRF24_bus.cs == GPIO_NUM_6 && bruceConfigPins.NRF24_bus.io0 == GPIO_NUM_4;
#else
    return false;
#endif
}

void nrf_info() {
    tft.fillScreen(bruceConfig.bgColor);
    tft.setTextSize(FM);
    tft.setTextColor(TFT_RED, bruceConfig.bgColor);
    tft.drawCentreString("_Disclaimer_", tftWidth / 2, 10, 1);
    tft.setTextColor(TFT_WHITE, bruceConfig.bgColor);
    tft.setTextSize(FP);
    tft.setCursor(15, 33);
    padprintln("These functions were made to be used in a controlled environment for STUDY only.");
    padprintln("");
    padprintln("DO NOT use these functions to harm people or companies, you can go to jail!");
    tft.setTextColor(bruceConfig.priColor, bruceConfig.bgColor);
    padprintln("");
    padprintln(
        "This device is VERY sensible to noise, so long wires or passing near VCC line can make "
        "things go wrong."
    );
    delay(1000);
    while (!check(AnyKeyPress)) { vTaskDelay(pdMS_TO_TICKS(1)); }
}

bool nrf_start(NRF24_MODE mode) {
    bool result = false;
    if (mode == NRF_MODE_DISABLED) return false;

    if (CHECK_NRF_UART(mode)) {
        if (USBserial.getSerialOutput() == &Serial1) {
            displayError("(E) UART already in use", true);
            result = false;
        }
        NRFSerial.begin(115200, SERIAL_8N1, bruceConfigPins.uart_bus.rx, bruceConfigPins.uart_bus.tx);
        Serial.println("NRF24 on Serial Started");
        result = true;
    };

    if (!CHECK_NRF_SPI(mode)) return result;

    // Always re-assert CE LOW and CS HIGH before begin() — these pins
    // may have been left in an indeterminate state by the previous session,
    // especially after stopConstCarrier() which can leave CE HIGH internally.
    pinMode(bruceConfigPins.NRF24_bus.cs, OUTPUT);
    digitalWrite(bruceConfigPins.NRF24_bus.cs, HIGH);
    pinMode(bruceConfigPins.NRF24_bus.io0, OUTPUT);
    digitalWrite(bruceConfigPins.NRF24_bus.io0, LOW);
    delay(5); // Let pins settle before SPI traffic

    NRFSPI = acquireSPIBus(
        bruceConfigPins.NRF24_bus.sck, bruceConfigPins.NRF24_bus.miso, bruceConfigPins.NRF24_bus.mosi
    );
    if (!NRFSPI) {
        Serial.println("No hardware SPI bus available for NRF24, falling back to default SPI");
        NRFSPI = &SPI;
    }
    delay(10);

    if (NRFradio.begin(
            NRFSPI,
            rf24_gpio_pin_t(bruceConfigPins.NRF24_bus.io0),
            rf24_gpio_pin_t(bruceConfigPins.NRF24_bus.cs)
        )) {
        result = true;
    } else {
        return false;
    }
    return result;
}

bool nrf_startMulti(NRF24_MODE mode) {
    activeRadioCount = 0;
    for (RF24 *&radio : activeRadios) radio = nullptr;
    for (bool &detected : detectedRadios) detected = false;

#if defined(ARDUINO_M5STACK_CARDPUTER)
    const bool useAdvRadios = CHECK_NRF_SPI(mode) && isCardputerAdvNrfWiring();
    if (useAdvRadios) {
        // Deselect the optional radios before the primary radio sends its first
        // SPI command. This avoids a floating CSN making two devices answer at
        // once when the three-radio adapter has no external CSN pull-ups.
        const gpio_num_t cePins[] = {NRF24_B_CE, NRF24_C_CE};
        const gpio_num_t csnPins[] = {NRF24_B_CSN, NRF24_C_CSN};
        for (gpio_num_t pin : csnPins) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, HIGH);
        }
        for (gpio_num_t pin : cePins) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }
        delay(5);
    }
#endif

    const bool primaryStarted = nrf_start(mode);
    if (!CHECK_NRF_SPI(mode)) return primaryStarted;
    if (primaryStarted) {
        activeRadios[activeRadioCount++] = &NRFradio;
        detectedRadios[0] = true;
    }

#if defined(ARDUINO_M5STACK_CARDPUTER)
    if (!useAdvRadios) return primaryStarted;

    if (NRFradioB.begin(NRFSPI, NRF24_B_CE, NRF24_B_CSN)) {
        activeRadios[activeRadioCount++] = &NRFradioB;
        detectedRadios[1] = true;
        Serial.println("NRF24 radio B detected (CE=13, CSN=3)");
    } else {
        digitalWrite(NRF24_B_CE, LOW);
        digitalWrite(NRF24_B_CSN, HIGH);
        Serial.println("NRF24 radio B not detected");
    }

    if (NRFradioC.begin(NRFSPI, NRF24_C_CE, NRF24_C_CSN)) {
        activeRadios[activeRadioCount++] = &NRFradioC;
        detectedRadios[2] = true;
        Serial.println("NRF24 radio C detected (CE=15, CSN=5)");
    } else {
        digitalWrite(NRF24_C_CE, LOW);
        digitalWrite(NRF24_C_CSN, HIGH);
        Serial.println("NRF24 radio C not detected");
    }
#endif

    return activeRadioCount > 0;
}

size_t nrf_radioCount() { return activeRadioCount; }

RF24 *nrf_getRadio(size_t index) {
    if (index >= activeRadioCount) return nullptr;
    return activeRadios[index];
}

String nrf_radioStatus() {
    String status;
    status.reserve(3);
    status += detectedRadios[0] ? 'A' : '-';
    status += detectedRadios[1] ? 'B' : '-';
    status += detectedRadios[2] ? 'C' : '-';
    return status;
}

void nrf_stopMulti() {
    for (size_t i = 0; i < activeRadioCount; ++i) {
        RF24 *radio = activeRadios[i];
        if (!radio) continue;
        radio->stopConstCarrier();
        radio->stopListening();
        radio->powerDown();
    }

    digitalWrite(bruceConfigPins.NRF24_bus.io0, LOW);
#if defined(ARDUINO_M5STACK_CARDPUTER)
    if (isCardputerAdvNrfWiring()) {
        digitalWrite(NRF24_B_CE, LOW);
        digitalWrite(NRF24_C_CE, LOW);
        digitalWrite(NRF24_B_CSN, HIGH);
        digitalWrite(NRF24_C_CSN, HIGH);
    }
#endif
    activeRadioCount = 0;
}

NRF24_MODE nrf_setMode() {
    NRF24_MODE mode = NRF_MODE_DISABLED;
    bool nrfSPI = true;
    bool nrfUART = true;
    if (bruceConfigPins.NRF24_bus.checkConflict(GPIO_NUM_NC)) {
        displayError("NRF24 pins not configured", true);
        nrfSPI = false;
    }
    // Serial UART oly display errors on Serial Monitor
    if (bruceConfigPins.NRF24_bus.checkConflict(bruceConfigPins.uart_bus.rx) ||
        bruceConfigPins.NRF24_bus.checkConflict(bruceConfigPins.uart_bus.tx)) {
        Serial.println("NRF24 pins conflict with UART pins");
        nrfUART = false;
    }
    if (bruceConfigPins.uart_bus.checkConflict(GPIO_NUM_NC)) {
        Serial.println("UART pins not configured");
        nrfUART = false;
    }
    if (nrfSPI && nrfUART) {
        // FIX: having both valid SPI pins AND valid UART pins is not an error.
        // A UART-NRF can't be reliably auto-detected from pin config, so when the
        // SPI pins are configured, default to SPI (the common case — e.g. the
        // M5Stick RF Pack S3 with an SPI nRF24). Previously this branch wrongly
        // raised "NRF24 pins undefined", blocking every SPI-only NRF24 device.
        mode = NRF_MODE_SPI;
    } else if (nrfSPI) {
        mode = NRF_MODE_SPI;
    } else if (nrfUART) {
        mode = NRF_MODE_UART;
    }
    return mode;
}
