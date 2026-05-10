/* mock_serial.h - Mock implementation for Serial functions and classes
 *
 * Copyright (C) 2025 Brave Technology Coop. All rights reserved.
 */

#pragma once

#include <cstdint>
#include <deque>
#include <vector>

#define SERIAL_8N1 0  // fake definition

// Fake class for USARTSerial
class MockUSARTSerial {
public:
    unsigned long lastBeginBaud = 0;
    uint32_t lastBeginConfig = 0;
    std::deque<uint8_t> rxBuffer;
    std::vector<std::vector<uint8_t>> writes;

    void begin(unsigned long baud, uint32_t config) {
        lastBeginBaud = baud;
        lastBeginConfig = config;
    }

    int read(void) {
        if (rxBuffer.empty()) return -1;
        uint8_t value = rxBuffer.front();
        rxBuffer.pop_front();
        return value;
    }

    size_t write(uint8_t c) {
        writes.push_back({c});
        return 1;
    }

    size_t write(uint8_t* c, int size) {
        writes.emplace_back(c, c + size);
        return size;
    }

    int available(void) {
        return static_cast<int>(rxBuffer.size());
    }

    void feed(const std::vector<uint8_t>& data) {
        rxBuffer.insert(rxBuffer.end(), data.begin(), data.end());
    }

    void clear() {
        rxBuffer.clear();
        writes.clear();
        lastBeginBaud = 0;
        lastBeginConfig = 0;
    }
};

inline MockUSARTSerial Serial1;
inline MockUSARTSerial SerialUSB;
#define Serial SerialUSB