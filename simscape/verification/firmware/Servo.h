#pragma once
#include "Arduino.h"

class Servo {
public:
    byte attach(int outputPin);
    byte attach(int outputPin, int, int) { return attach(outputPin); }
    void writeMicroseconds(int pulse);

private:
    int pin = -1;
    int pending = 0;
};
