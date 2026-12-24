// A sketch for the Arduino Leonardo that uses its PWM, analog inputs, USB
// serial port and USART.
//
// A byte below 12 from the USB host asks for that analog input's value, which
// the sketch prints on a line. Other bytes go out on Serial1, and what comes
// back on it goes to the host.

#include <Arduino.h>

static const uint8_t pwm[] = {3, 5, 6, 9, 10, 11, 13};

void setup() {
    Serial.begin(115200);
    Serial1.begin(115200);
    for (uint8_t i = 0; i < sizeof pwm; i++) {
        analogWrite(pwm[i], 32 * (i + 1));
    }
}

void loop() {
    if (Serial.available()) {
        uint8_t byte = Serial.read();
        if (byte < 12) {
            Serial.println(analogRead(byte));
        } else {
            Serial1.write(byte);
        }
    }
    if (Serial1.available()) {
        Serial.write(Serial1.read());
    }
}
