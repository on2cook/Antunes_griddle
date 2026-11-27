#include "Encoder_Controller.h"

// Constants
#define RX_BUFFER_SIZE 64
#define BAUDRATE 115200
#define MIN_PACKET_SIZE 7

// State variables
volatile bool indDataAvailable = false;
volatile bool magDataAvailable = false;
volatile int encoderValueInd = 0;
volatile int encoderValueMag = 0;
struct CircularBuffer {
    uint8_t buffer[RX_BUFFER_SIZE];
    uint16_t head = 0;
    uint16_t tail = 0;
    uint16_t count = 0;
    
    bool push(uint8_t data) {
        if (count >= RX_BUFFER_SIZE) return false;
        
        buffer[head] = data;
        head = (head + 1) % RX_BUFFER_SIZE;
        count++;
        return true;
    }
    
    bool pop(uint8_t *data) {
        if (count == 0) return false;
        
        *data = buffer[tail];
        tail = (tail + 1) % RX_BUFFER_SIZE;
        count--;
        return true;
    }
    
    void clear() {
        head = tail = count = 0;
    }
};

// Circular buffers
CircularBuffer indBuffer;
CircularBuffer magBuffer;

// Serial objects
SoftwareSerial softSerialind(IND_RX, IND_TX);
SoftwareSerial softSerialmag(MAG_RX, MAG_TX);

// Interrupt handlers
void IRAM_ATTR receiveHandlerIND() {
    indDataAvailable = true;
}

void IRAM_ATTR receiveHandlerMAG() {
    magDataAvailable = true;
}

// Initialize encoders
void Init_Encoders() {
    softSerialind.begin(BAUDRATE, EspSoftwareSerial::SWSERIAL_8N1, IND_RX, IND_TX);
    softSerialmag.begin(BAUDRATE, EspSoftwareSerial::SWSERIAL_8N1, MAG_RX, MAG_TX);
    softSerialind.onReceive(receiveHandlerIND);
    softSerialmag.onReceive(receiveHandlerMAG);
}

// Process packets (handles both encoder and button packets)
bool processPacket(CircularBuffer *buffer, volatile int *encoderValue, int *buttonState) {
    if (buffer->count < MIN_PACKET_SIZE) return false;

    uint8_t tempBuf[MIN_PACKET_SIZE];
    bool packetFound = false;

    while (buffer->count >= MIN_PACKET_SIZE) {
        uint16_t peekIdx = buffer->tail;
        for (int i = 0; i < MIN_PACKET_SIZE; i++) {
            tempBuf[i] = buffer->buffer[peekIdx];
            peekIdx = (peekIdx + 1) % RX_BUFFER_SIZE;
        }

        if (tempBuf[0] == 0x66 && tempBuf[1] == 0x66) {
            if (tempBuf[2] == 0x29 && tempBuf[3] == 0x02) {
                uint8_t direction = tempBuf[4];
                uint8_t steps = tempBuf[5];
                if (direction == 0xFF) {
                    *encoderValue += steps;
                } else if (direction == 0x01) {
                    *encoderValue -= steps;
                }
                packetFound = true;
            }
            else if (tempBuf[2] == 0x2B && tempBuf[3] == 0x01) {
                *buttonState = tempBuf[4];
                packetFound = true;
            }

            if (packetFound) {
                for (int i = 0; i < MIN_PACKET_SIZE; i++) {
                    uint8_t dummy;
                    buffer->pop(&dummy);
                }
                return true;
            }
        }

        uint8_t dummy;
        buffer->pop(&dummy);
    }

    return false;
}

// Update inductive encoder and button
void updateEncoderInd() {
    static uint8_t tempBuffer[32];
    uint8_t bytesRead = 0;

    while (softSerialind.available() && bytesRead < sizeof(tempBuffer)) {
        tempBuffer[bytesRead++] = softSerialind.read();
    }

    for (uint8_t i = 0; i < bytesRead; i++) {
        if (!indBuffer.push(tempBuffer[i])) {
            uint8_t dummy;
            indBuffer.pop(&dummy);
            indBuffer.push(tempBuffer[i]);
        }
    }

    // Fixed: Use &currentIndButtonState instead of ¤tIndButtonState
    while (processPacket(&indBuffer, &encoderValueInd, &currentIndButtonState));
    indDataAvailable = false;
}

// Update magnetic encoder and button
void updateEncoderMag() {
    static uint8_t tempBuffer[32];
    uint8_t bytesRead = 0;

    while (softSerialmag.available() && bytesRead < sizeof(tempBuffer)) {
        tempBuffer[bytesRead++] = softSerialmag.read();
    }

    for (uint8_t i = 0; i < bytesRead; i++) {
        if (!magBuffer.push(tempBuffer[i])) {
            uint8_t dummy;
            magBuffer.pop(&dummy);
            magBuffer.push(tempBuffer[i]);
        }
    }

    // Fixed: Use &currentMagButtonState instead of ¤tMagButtonState
    while (processPacket(&magBuffer, &encoderValueMag, &currentMagButtonState));
    magDataAvailable = false;
}