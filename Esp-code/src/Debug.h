#ifndef DEBUG_H
#define DEBUG_H

#include <Arduino.h>

class Debug {
public:
    static void begin(unsigned long baudRate = 115200);
    static void enable();
    static void disable();
    static bool isEnabled();

    static void print(const char *message);
    static void println(const char *message);
    static void print(const String &message);
    static void println(const String &message);
    static void printf(const char *format, ...);

    static void print(bool value);
    static void println(bool value);
    static void print(int value);
    static void println(int value);
    static void print(float value);
    static void println(float value);
    static void print(double value);
    static void println(double value);
    static void print(uint8_t value);
    static void println(uint8_t value);
    static void print(uint16_t value);
    static void println(uint16_t value);

private:
    static bool debugEnabled;  // Static variable to track debug status
};

#endif  // DEBUG_H
