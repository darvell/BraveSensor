/* mock_ticks.h - Mock implementation for time/tick functions
 *
 * Copyright (C) 2025 Brave Technology Coop. All rights reserved.
 */

#pragma once

#include "helper.h"

static uint32_t mockMillis = 0;

void setMockMillis(uint32_t value) {
    mockMillis = value;
}

void advanceMockMillis(uint32_t value) {
    mockMillis += value;
}

uint32_t millis() {
    return mockMillis;
}

void delay(unsigned long ms) {
    mockMillis += ms;
}