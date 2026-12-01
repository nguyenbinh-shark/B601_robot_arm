#include <Arduino.h>
#include <SPI.h>
#include <esp_timer.h>
#include <cstdio>
#include <cstring>

#include "TriggerMapping.h"

namespace {
// Pins for a classic ESP32 Dev Module. Adapt to the ESP32 board in use.
constexpr int kSck = 18;
constexpr int kMiso = 19;
constexpr int kMosi = 23;
constexpr int kCs = 27;
constexpr uint16_t kDiagnostic = 0x3ffd;
constexpr uint16_t kAngle = 0x3fff;
constexpr uint16_t kClearError = 0x0001;
constexpr uint32_t kSampleIntervalMs = 10;

struct EncoderSample {
    uint16_t raw = 0;
    uint16_t diagnostics = 0;
    bool valid = false;
};

struct Calibration {
    uint16_t released = 0;
    uint16_t pressed = 0;
    bool hasReleased = false;
    bool hasPressed = false;
    bool hasMotorLimits = false;
    float openRad = 0;
    float closedRad = 0;
};

Calibration calibration;
char input[80];
size_t inputLength = 0;
bool discardLine = false;
uint32_t lastSampleMs = 0;

uint16_t exchange(uint16_t word) {
    digitalWrite(kCs, LOW);
    delayMicroseconds(1);
    const uint16_t reply = SPI.transfer16(word);
    delayMicroseconds(1);
    digitalWrite(kCs, HIGH);
    delayMicroseconds(2);
    return reply;
}

uint16_t readRegister(uint16_t reg) {
    exchange(b601::readCommand(reg));
    return exchange(0x0000);
}

EncoderSample sampleEncoder() {
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
    const uint16_t diag = readRegister(kDiagnostic);
    const uint16_t angle = readRegister(kAngle);
    const bool spiOk = b601::validResponse(diag) && b601::validResponse(angle);
    if (!spiOk) readRegister(kClearError);
    SPI.endTransaction();

    EncoderSample sample;
    sample.raw = angle & b601::kAngleMask;
    sample.diagnostics = diag & b601::kAngleMask;
    sample.valid = spiOk && b601::healthyField(sample.diagnostics);
    return sample;
}

void calibrate(const char* command, const EncoderSample& sample) {
    if (!std::strcmp(command, "r") || !std::strcmp(command, "p")) {
        if (!sample.valid) {
            Serial.println("# encoder invalid");
            return;
        }
        if (*command == 'r') {
            calibration.released = sample.raw;
            calibration.hasReleased = true;
        } else {
            calibration.pressed = sample.raw;
            calibration.hasPressed = true;
        }
        Serial.printf("# endpoint %c = %u\n", *command, static_cast<unsigned>(sample.raw));
        return;
    }

    float openRad, closedRad, unusedTarget;
    char extra;
    if (std::sscanf(command, "m %f %f %c", &openRad, &closedRad, &extra) == 2 &&
        b601::motorTarget(0.f, openRad, closedRad, unusedTarget)) {
        calibration.openRad = openRad;
        calibration.closedRad = closedRad;
        calibration.hasMotorLimits = true;
        Serial.println("# motor endpoints recorded");
        return;
    }
    Serial.println("# r: release, p: full press, m <open_rad> <closed_rad>");
}

void handleSerial(const EncoderSample& sample) {
    // Service a bounded number of bytes between encoder samples.
    for (int i = 0; i < 80 && Serial.available(); ++i) {
        const int c = Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            if (!discardLine && inputLength) {
                input[inputLength] = '\0';
                calibrate(input, sample);
            }
            inputLength = 0;
            discardLine = false;
        } else if (!discardLine && inputLength < sizeof(input) - 1) {
            input[inputLength++] = static_cast<char>(c);
        } else {
            discardLine = true;
        }
    }
}
}  // namespace

void setup() {
    Serial.begin(115200);
    pinMode(kCs, OUTPUT);
    digitalWrite(kCs, HIGH);
    SPI.begin(kSck, kMiso, kMosi, kCs);
    Serial.println("# B601 AS5048A, serial bench output");
    Serial.println("# r: release, p: full press, m <open_rad> <closed_rad>");
    Serial.println("t_us,raw,diag,valid,trigger_fraction,motor_target_rad");
}

void loop() {
    const uint32_t now = millis();
    if (now - lastSampleMs < kSampleIntervalMs) return;
    lastSampleMs = now;
    const uint64_t timestamp = esp_timer_get_time();
    const EncoderSample sample = sampleEncoder();
    handleSerial(sample);

    float fraction;
    const bool haveFraction = sample.valid && calibration.hasReleased && calibration.hasPressed &&
        b601::triggerFraction(sample.raw, calibration.released, calibration.pressed, fraction);
    float target;
    const bool haveTarget = haveFraction && calibration.hasMotorLimits &&
        b601::motorTarget(fraction, calibration.openRad, calibration.closedRad, target);

    Serial.printf("%llu,%u,%04X,%u,", static_cast<unsigned long long>(timestamp),
                  static_cast<unsigned>(sample.raw), static_cast<unsigned>(sample.diagnostics),
                  static_cast<unsigned>(sample.valid));
    if (haveFraction) Serial.print(fraction, 5);
    Serial.print(',');
    if (haveTarget) Serial.print(target, 6);
    Serial.println();
}
