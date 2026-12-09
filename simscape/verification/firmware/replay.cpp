// Compile on a desktop against the Arduino I/O stubs, then run with a CSV path.
// The included file is the local repository sketch itself. No board is connected.
#include <array>
#include <fstream>
#include <iostream>
#include "../../source_input/repo/main.ino"

namespace {
unsigned long tick = 0, echo = 0;
std::array<int, 20> levels{}, analogs{}, pwm{}, pulses{};
}
void pinMode(byte pin, byte mode) { if (mode == INPUT_PULLUP) levels.at(pin) = HIGH; }
void digitalWrite(byte pin, byte value) { levels.at(pin) = value; }
int digitalRead(byte pin) { return levels.at(pin); }
int analogRead(byte pin) { return analogs.at(pin); }
void analogWrite(byte pin, int value) { pwm.at(pin) = value; }
void delay(unsigned long ms) { tick += ms; }
void delayMicroseconds(unsigned int) {}
unsigned long pulseIn(byte, byte, unsigned long timeout) { return echo <= timeout ? echo : 0; }
unsigned long millis() { return tick; }
byte Servo::attach(int outputPin) { pin = outputPin; pulses.at(pin) = pending; return 1; }
void Servo::writeMicroseconds(int value) { pending = value; if (pin >= 0) pulses.at(pin) = value; }

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    std::ofstream csv(argv[1]);
    if (!csv) return 3;
    csv << "timeMs,forceAdc,shoulderPotAdc,elbowPotAdc,wristPotAdc,joystickXAdc,echoUs,buttonRawDown,basePulseUs,shoulderPulseUs,elbowPulseUs,wristTiltPulseUs,gripperState,gripperPwm,gripperDirection,statusLed\n";
    analogs[A1] = 1023; analogs[A3] = 1023;
    setup();
    constexpr int stick[] = {512,480,544,479,545,0,1023,511};
    for (unsigned long ms = 0; ms <= 20400; ++ms) {
        tick = ms + POWER_SETTLE_MS;
        if (ms > 20000 && ms < 20109) continue;  // delayed loop exercises dt cap
        const bool down = (ms >= 11 && ms < 17) || (ms >= 20 && ms < 115)
                       || (ms >= 18501 && ms < 18612);
        echo = (ms >= 10500 && ms < 10750) ? 583 : // first close to timeout
               (ms >= 13000 && ms < 17900) ? 500 : // next close to force
               (ms >= 17900 && ms < 19100) ? 584 :
               (ms >= 19100 && ms < 19500) ? 31000 : 0;
        analogs[A0] = ms >= 13013 && ms < 18600 ? 30 : 29;
        analogs[A1] = ms < 2000 ? 1023 : (ms / 71 * 67) % 1024;
        analogs[A2] = ms < 2000 ? 0 : (ms / 79 * 47) % 1024;
        analogs[A3] = ms < 2000 ? 1023 : (ms / 91 * 29) % 1024;
        analogs[A4] = stick[(ms / 41) % 8];
        levels[11] = down ? LOW : HIGH;
        loop();
        csv << tick;
        for (int p = A0; p <= A4; ++p) csv << ',' << analogs[p];
        csv << ',' << echo << ',' << down;
        for (int p = 4; p <= 7; ++p) csv << ',' << pulses[p];
        csv << ',' << static_cast<int>(gripperState) << ',' << pwm[3]
            << ',' << levels[2] << ',' << levels[10] << '\n';
    }
    return csv.good() ? 0 : 4;
}
