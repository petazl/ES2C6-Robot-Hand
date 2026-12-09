#pragma once
#include <cstdint>
#include <cmath>

using byte = uint8_t;
constexpr byte A0 = 14, A1 = 15, A2 = 16, A3 = 17, A4 = 18, A5 = 19;
constexpr byte LOW = 0, HIGH = 1, INPUT = 0, OUTPUT = 1, INPUT_PULLUP = 2;

void pinMode(byte pin, byte mode);
void digitalWrite(byte pin, byte value);
int digitalRead(byte pin);
int analogRead(byte pin);
void analogWrite(byte pin, int value);
void delayMicroseconds(unsigned int us);
unsigned long pulseIn(byte pin, byte value, unsigned long timeout);
unsigned long millis();

void delay(unsigned long ms);
