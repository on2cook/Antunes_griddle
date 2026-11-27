#include "Debug.h"
#include <stdarg.h>  // For va_list, va_start, and va_end

bool Debug::debugEnabled = false;  // Only one definition

void Debug::begin(unsigned long baudRate) {
    Serial.begin(baudRate);
}

void Debug::enable() {
    debugEnabled = true;
}

void Debug::disable() {
    debugEnabled = false;
}

bool Debug::isEnabled() {
    return debugEnabled;
}
// Print methods for const char* (C-strings)
void Debug::print(const char *message) {
    if (debugEnabled) {
        Serial.print(message);
    }
}

void Debug::println(const char *message) {
    if (debugEnabled) {
        Serial.println(message);
    }
}

// Print methods for String
void Debug::print(const String &message) {
    if (debugEnabled) {
        Serial.print(message);
    }
}

void Debug::println(const String &message) {
    if (debugEnabled) {
        Serial.println(message);
    }
}

// Printf method for formatted output
void Debug::printf(const char *format, ...) {
    if (debugEnabled) {
        char buffer[256];  // Buffer to hold formatted message
        va_list args;
        va_start(args, format);
        vsnprintf(buffer, sizeof(buffer), format, args);
        va_end(args);
        Serial.print(buffer);
    }
}

// Print methods for boolean values
void Debug::print(bool value) {
    if (debugEnabled) {
        Serial.print(value ? "true" : "false");
    }
}

void Debug::println(bool value) {
    if (debugEnabled) {
        Serial.println(value ? "true" : "false");
    }
}

// Print methods for int
void Debug::print(int value) {
    if (debugEnabled) {
        Serial.print(value);
    }
}

void Debug::println(int value) {
    if (debugEnabled) {
        Serial.println(value);
    }
}

// Print methods for float
void Debug::print(float value) {
    if (debugEnabled) {
        Serial.print(value);
    }
}

void Debug::println(float value) {
    if (debugEnabled) {
        Serial.println(value);
    }
}

// Print methods for double
void Debug::print(double value) {
    if (debugEnabled) {
        Serial.print(value);
    }
}

void Debug::println(double value) {
    if (debugEnabled) {
        Serial.println(value);
    }
}

// Print methods for uint8_t, ensuring no conversion to bool
void Debug::print(uint8_t value) {
    if (debugEnabled) {
        Serial.print(static_cast<unsigned int>(value));
    }
}

void Debug::println(uint8_t value) {
    if (debugEnabled) {
        Serial.println(static_cast<unsigned int>(value));
    }
}

void Debug::print(uint16_t value) {
    if (debugEnabled) {
        Serial.print(static_cast<unsigned int>(value));
    }
}

void Debug::println(uint16_t value) {
    if (debugEnabled) {
        Serial.println(static_cast<unsigned int>(value));
    }
}
