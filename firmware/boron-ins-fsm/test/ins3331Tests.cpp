/* ins3331Tests.cpp - Unit tests for INS3331 sensor interface
 *
 * Copyright (C) 2025 Brave Technology Coop. All rights reserved.
 */

#define CATCH_CONFIG_MAIN
#define UNIT_TEST
#define USE_REAL_INS
#include "base.h"
#include "../src/ins3331.cpp"
#include "../src/ins3331.h"
#include "../src/flashAddresses.h"

namespace {
    std::vector<uint8_t> makeFrame(int16_t inPhase, int16_t quadrature, uint8_t proximity = 0, uint8_t direction = INS_DIRECTION_APPROACHING, uint8_t velocity = 1) {
        std::vector<uint8_t> frame(INS_RESPONSE_FRAME_SIZE, 0);
        frame[0] = INS_START_DELIMITER;
        frame[1] = INS_RESPONSE_LENGTH;
        frame[2] = INS_DEVICE_ADDRESS;
        frame[3] = INS_FUNC_TARGET_LIST;
        frame[4] = proximity;
        frame[5] = direction;
        frame[6] = velocity;
        frame[7] = static_cast<uint8_t>((inPhase >> 8) & 0xFF);
        frame[8] = static_cast<uint8_t>(inPhase & 0xFF);
        frame[9] = static_cast<uint8_t>((quadrature >> 8) & 0xFF);
        frame[10] = static_cast<uint8_t>(quadrature & 0xFF);
        frame[11] = 0;
        frame[12] = calculateINSResponseChecksum(frame.data());
        frame[13] = INS_END_DELIMITER;
        return frame;
    }

    void feedFrameAndPump(int16_t inPhase, int16_t quadrature, uint8_t proximity = 0, uint8_t direction = INS_DIRECTION_APPROACHING, uint8_t velocity = 1) {
        auto frame = makeFrame(inPhase, quadrature, proximity, direction, velocity);
        Serial1.feed(frame);
        for (size_t b = 0; b < frame.size(); ++b) {
            insTestPumpINSReader();
        }
    }

    void resetTestState() {
        Serial1.clear();
        os_queue_create(&insQueue, sizeof(rawINSData), INS_QUEUE_DEPTH, 0);
        setMockMillis(0);
        insTestResetINSState();
    }
}

SCENARIO("INS protocol checksums match command and response frame rules") {
    unsigned char zeros[INS_COMMAND_FRAME_SIZE] = {0};
    REQUIRE(calculateChecksum(zeros, INS_COMMAND_FRAME_SIZE) == 0);

    uint8_t payload[INS_PAYLOAD_SIZE] = {0x04, 0, 0, 0, 0, 0, 0, 0};
    REQUIRE(calculateINSCommandChecksum(INS_FUNC_WRITE_PROXIMITY_ACTIVATION_DELAY, payload) == 0x91);

    unsigned char startFrame[INS_COMMAND_FRAME_SIZE] = {
        INS_WAKEUP_BYTE, INS_START_DELIMITER, INS_HOST_ADDRESS, INS_COMMAND_LENGTH,
        INS_FUNC_APPLICATION_START, 0, 0, 0, 0, 0, 0, 0, 0, 0, INS_END_DELIMITER
    };
    REQUIRE(calculateChecksum(startFrame, INS_COMMAND_FRAME_SIZE) == 0x6C);

    auto response = makeFrame(356, -85, 1, INS_DIRECTION_APPROACHING, 5);
    REQUIRE(calculateChecksum(response.data(), INS_RESPONSE_FRAME_SIZE) == 0x38);
}

SCENARIO("Moving average: window fill, eviction, and signed value handling") {
    resetTestState();

    WHEN("Negative values are fed") {
        feedFrameAndPump(-1234, -5678);
        filteredINSData data = checkINS3331();

        THEN("Magnitudes are stored") {
            REQUIRE(insTestBufferAt(0) == 1234);
            REQUIRE(data.iAverage == Approx(1234.0f));
            REQUIRE(data.qAverage == Approx(5678.0f));
        }
    }

    WHEN("Buffer fills and wraps") {
        for (int i = 0; i < MOVING_AVERAGE_SAMPLE_SIZE + 5; ++i) {
            feedFrameAndPump((i + 1) * 10, (i + 1) * 10 + 5);
            checkINS3331();
            advanceMockMillis(10);
        }

        THEN("Buffer stays at max size, oldest evicted, average correct") {
            REQUIRE(insTestBufferSize() == MOVING_AVERAGE_SAMPLE_SIZE);
            REQUIRE(insTestBufferAt(0) == 60);  // first 5 evicted, 6th value = 60
            // Window: values 60,70,80,...,290 (25 values starting at 60)
            float expectedI = 4500.0f / MOVING_AVERAGE_SAMPLE_SIZE;
            filteredINSData data = checkINS3331();
            REQUIRE(data.iAverage == Approx(expectedI));
        }
    }
}

SCENARIO("Protocol parser validates A1 target-list metadata and checksum") {
    resetTestState();

    auto frame = makeFrame(356, -85, 1, INS_DIRECTION_APPROACHING, 5);
    INSTargetListPayload payload;

    REQUIRE(parseINSTargetListFrame(frame.data(), &payload));
    REQUIRE(payload.proximitySwitch == 1);
    REQUIRE(payload.direction == INS_DIRECTION_APPROACHING);
    REQUIRE(payload.velocityKmh == 5);
    REQUIRE(payload.inPhase == 356);
    REQUIRE(payload.quadrature == -85);
    REQUIRE(payload.reserved == 0);

    frame[12]++;
    REQUIRE_FALSE(parseINSTargetListFrame(frame.data(), &payload));
}

SCENARIO("checkINS3331 carries protocol metadata with filtered data and features") {
    resetTestState();

    feedFrameAndPump(100, 200, 1, INS_DIRECTION_RECEDING, 7);
    filteredINSData data = checkINS3331();
    INSFeatures features = getINSFeatures();

    REQUIRE(data.proximitySwitch == 1);
    REQUIRE(data.direction == INS_DIRECTION_RECEDING);
    REQUIRE(data.velocityKmh == 7);
    REQUIRE(features.proximitySwitch == 1);
    REQUIRE(features.direction == INS_DIRECTION_RECEDING);
    REQUIRE(features.velocityKmh == 7);
}

SCENARIO("checkINS3331 returns stale data when queue empty") {
    resetTestState();

    feedFrameAndPump(100, 200);
    filteredINSData first = checkINS3331();

    setMockMillis(9999);
    filteredINSData second = checkINS3331();

    REQUIRE(second.iAverage == Approx(first.iAverage));
    REQUIRE(second.timestamp == first.timestamp);
}

SCENARIO("Serial commands: startINSSerial and writeToINS3331") {
    Serial1.clear();

    writeToINS3331(APPLICATION_START);
    REQUIRE(Serial1.writes.size() == 1);
    auto& buf = Serial1.writes.back();
    REQUIRE(buf[0] == WAKEUP_BYTE);
    REQUIRE(buf[4] == APPLICATION_START);
    REQUIRE(buf[13] == calculateChecksum(buf.data(), INS_COMMAND_FRAME_SIZE));

    Serial1.clear();
    startINSSerial();
    REQUIRE(Serial1.lastBeginBaud == 38400);
    REQUIRE(Serial1.writes.size() == 2);
    REQUIRE(Serial1.writes[0][4] == APPLICATION_STOP);
    REQUIRE(Serial1.writes[1][4] == APPLICATION_START);
}

SCENARIO("Serial command writer supports payload writes") {
    Serial1.clear();

    uint8_t payload[INS_PAYLOAD_SIZE] = {0x04, 0, 0, 0, 0, 0, 0, 0};
    writeToINS3331(INS_FUNC_WRITE_PROXIMITY_ACTIVATION_DELAY, payload);

    REQUIRE(Serial1.writes.size() == 1);
    auto& buf = Serial1.writes.back();
    REQUIRE(buf.size() == INS_COMMAND_FRAME_SIZE);
    REQUIRE(buf[0] == INS_WAKEUP_BYTE);
    REQUIRE(buf[1] == INS_START_DELIMITER);
    REQUIRE(buf[2] == INS_HOST_ADDRESS);
    REQUIRE(buf[3] == INS_COMMAND_LENGTH);
    REQUIRE(buf[4] == INS_FUNC_WRITE_PROXIMITY_ACTIVATION_DELAY);
    REQUIRE(buf[5] == 0x04);
    REQUIRE(buf[13] == 0x91);
    REQUIRE(buf[14] == INS_END_DELIMITER);
}

SCENARIO("Malformed frame missing END_DELIMITER queues nothing") {
    resetTestState();

    std::vector<uint8_t> bad = {START_DELIMITER, 0,0,0,0,0,0, 0x00,0x10, 0x00,0x20, 0,0,0};
    Serial1.feed(bad);
    for (size_t i = 0; i < bad.size(); ++i) insTestPumpINSReader();

    filteredINSData data = checkINS3331();
    REQUIRE(data.iAverage == Approx(0.0f));
}

SCENARIO("Malformed frame with invalid checksum queues nothing and increments parse errors") {
    resetTestState();

    auto bad = makeFrame(100, 200);
    bad[12] ^= 0xFF;
    Serial1.feed(bad);
    for (size_t i = 0; i < bad.size(); ++i) insTestPumpINSReader();

    filteredINSData data = checkINS3331();
    REQUIRE(data.iAverage == Approx(0.0f));
    REQUIRE(getParseErrorCount() == 1);
}

SCENARIO("Parser recovers after garbage bytes") {
    resetTestState();

    // Feed garbage that doesn't form a valid frame
    std::vector<uint8_t> garbage = {0x00, 0x01, 0x02, 0x03};
    Serial1.feed(garbage);
    for (size_t i = 0; i < garbage.size(); ++i) insTestPumpINSReader();

    // Now feed a valid frame - parser should sync on START_DELIMITER
    feedFrameAndPump(500, 600);
    filteredINSData data = checkINS3331();

    REQUIRE(data.iAverage == Approx(500.0f));
}

SCENARIO("Parser accepts END_DELIMITER byte values inside payload") {
    resetTestState();

    feedFrameAndPump(0x1610, -0x1610, INS_END_DELIMITER, INS_DIRECTION_RECEDING, INS_END_DELIMITER);
    filteredINSData data = checkINS3331();

    REQUIRE(data.iAverage == Approx(0x1610));
    REQUIRE(data.qAverage == Approx(0x1610));
    REQUIRE(data.proximitySwitch == INS_END_DELIMITER);
    REQUIRE(data.velocityKmh == INS_END_DELIMITER);
    REQUIRE(getParseErrorCount() == 0);
}

SCENARIO("INS queue overflow drops new samples without corrupting the last valid sample") {
    resetTestState();
    setMockMillis(1000);

    for (int i = 0; i < INS_QUEUE_DEPTH + 1; ++i) {
        feedFrameAndPump(100 + i, 200 + i);
    }

    for (int i = 0; i < INS_QUEUE_DEPTH; ++i) {
        checkINS3331();
    }
    filteredINSData fullWindow = checkINS3331();

    REQUIRE(fullWindow.iAverage == Approx(119.0f));
    REQUIRE(fullWindow.timestamp == 1000);
}

SCENARIO("Edge values: zero and INT16_MIN/MAX") {
    resetTestState();

    feedFrameAndPump(0, 0);
    filteredINSData zero = checkINS3331();
    REQUIRE(zero.iAverage == Approx(0.0f));

    insTestResetINSState();
    feedFrameAndPump(INT16_MAX, INT16_MIN);
    filteredINSData extreme = checkINS3331();
    REQUIRE(extreme.iAverage == Approx(static_cast<float>(INT16_MAX)));
    REQUIRE(extreme.qAverage == Approx(static_cast<float>(-(INT16_MIN))));
}

SCENARIO("Magnitude calculation combines I and Q channels") {
    resetTestState();

    WHEN("Signal is only in I channel") {
        feedFrameAndPump(100, 0);
        checkINS3331();
        INSFeatures features = getINSFeatures();

        THEN("Magnitude should equal I") {
            REQUIRE(features.magnitude == Approx(100.0f));
        }
    }

    WHEN("Signal is only in Q channel") {
        insTestResetINSState();
        feedFrameAndPump(0, 100);
        checkINS3331();
        INSFeatures features = getINSFeatures();

        THEN("Magnitude should equal Q") {
            REQUIRE(features.magnitude == Approx(100.0f));
        }
    }

    WHEN("Signal is in both channels (3-4-5 triangle)") {
        insTestResetINSState();
        feedFrameAndPump(300, 400);  // sqrt(300^2 + 400^2) = 500
        checkINS3331();
        INSFeatures features = getINSFeatures();

        THEN("Magnitude should be sqrt(I^2 + Q^2)") {
            REQUIRE(features.magnitude == Approx(500.0f));
        }
    }

    WHEN("Negative values are used") {
        insTestResetINSState();
        feedFrameAndPump(-300, -400);  // sqrt((-300)^2 + (-400)^2) = 500
        checkINS3331();
        INSFeatures features = getINSFeatures();

        THEN("Magnitude should still be positive") {
            REQUIRE(features.magnitude == Approx(500.0f));
        }
    }
}

SCENARIO("Magnitude average tracks window") {
    resetTestState();

    WHEN("Multiple samples are collected") {
        // Feed 5 samples with magnitude 100 (using 60,80 triangle)
        for (int i = 0; i < 5; ++i) {
            feedFrameAndPump(60, 80);  // sqrt(60^2 + 80^2) = 100
            checkINS3331();
            advanceMockMillis(10);
        }
        INSFeatures features = getINSFeatures();

        THEN("Magnitude average should be 100") {
            REQUIRE(features.magnitudeAvg == Approx(100.0f));
        }
    }
}

SCENARIO("Motion energy indicates signal variance") {
    resetTestState();

    WHEN("Signal is constant (no motion)") {
        // Feed identical samples
        for (int i = 0; i < 10; ++i) {
            feedFrameAndPump(300, 400);  // magnitude = 500
            checkINS3331();
            advanceMockMillis(10);
        }
        INSFeatures features = getINSFeatures();

        THEN("Motion energy (variance) should be near zero") {
            REQUIRE(features.motionEnergy == Approx(0.0f).margin(0.1f));
        }
    }

    WHEN("Signal varies (motion present)") {
        insTestResetINSState();
        // Feed alternating high/low samples
        for (int i = 0; i < 10; ++i) {
            int mag_i = (i % 2 == 0) ? 300 : 0;
            int mag_q = (i % 2 == 0) ? 400 : 0;
            feedFrameAndPump(mag_i, mag_q);
            checkINS3331();
            advanceMockMillis(10);
        }
        INSFeatures features = getINSFeatures();

        THEN("Motion energy (variance) should be positive") {
            REQUIRE(features.motionEnergy > 1000.0f);  // Significant variance
        }
    }
}

SCENARIO("INSFeatures keeps filtered-data compatibility fields") {
    resetTestState();

    feedFrameAndPump(-300, -400);
    filteredINSData data = checkINS3331();
    INSFeatures features = getINSFeatures();

    THEN("iAverage and qAverage should match between old and new structs") {
        REQUIRE(features.iAverage == Approx(data.iAverage));
        REQUIRE(features.qAverage == Approx(data.qAverage));
        REQUIRE(features.timestamp == data.timestamp);
    }
}

SCENARIO("Micro-motion energy responds to periodic signals") {
    resetTestState();

    WHEN("Signal oscillates (simulating respiration-like pattern)") {
        for (int i = 0; i < 50; ++i) {
            int amplitude = 100 + (i % 10) * 20;
            feedFrameAndPump(amplitude, amplitude);
            checkINS3331();
            advanceMockMillis(200);  // ~5 Hz sample rate
        }
        INSFeatures features = getINSFeatures();

        THEN("Micro-motion energy should be positive") {
            REQUIRE(features.microMotionEnergy > 0.0f);
        }
    }
}

SCENARIO("Micro-motion energy is stable for constant signal") {
    resetTestState();

    WHEN("Signal is constant (no micro-motion)") {
        for (int i = 0; i < 100; ++i) {
            feedFrameAndPump(300, 400);
            checkINS3331();
            advanceMockMillis(200);
        }
        float energy1 = getINSFeatures().microMotionEnergy;

        for (int i = 0; i < 50; ++i) {
            feedFrameAndPump(300, 400);
            checkINS3331();
            advanceMockMillis(200);
        }
        float energy2 = getINSFeatures().microMotionEnergy;

        THEN("Micro-motion energy should be non-negative and stabilize") {
            REQUIRE(energy1 >= 0.0f);
            REQUIRE(energy2 >= 0.0f);
            REQUIRE(std::abs(energy2 - energy1) < energy1 * 0.5f + 10.0f);
        }
    }
}

SCENARIO("Micro-motion energy increases with signal variation") {
    resetTestState();

    for (int i = 0; i < 30; ++i) {
        feedFrameAndPump(300, 400);
        checkINS3331();
        advanceMockMillis(200);
    }
    const float constantEnergy = getINSFeatures().microMotionEnergy;

    for (int i = 0; i < 30; ++i) {
        int mag = (i % 5 < 3) ? 300 : 200;
        int mag_q = (i % 5 < 3) ? 400 : 300;
        feedFrameAndPump(mag, mag_q);
        checkINS3331();
        advanceMockMillis(200);
    }
    INSFeatures variableFeatures = getINSFeatures();

    THEN("Variable signal should increase micro-motion energy") {
        REQUIRE(variableFeatures.microMotionEnergy > constantEnergy);
    }
}

SCENARIO("INSFeatures exposes initialized microMotionEnergy") {
    resetTestState();

    feedFrameAndPump(100, 200);
    checkINS3331();
    INSFeatures features = getINSFeatures();

    THEN("microMotionEnergy field should be accessible and initialized") {
        REQUIRE(features.microMotionEnergy >= 0.0f);
        REQUIRE(std::isfinite(features.microMotionEnergy));
    }
}

SCENARIO("getLastINSFrameTime tracks when last valid frame was received") {
    resetTestState();

    GIVEN("No frames have been received yet") {
        THEN("Last frame time should be 0") {
            REQUIRE(getLastINSFrameTime() == 0);
        }
    }

    GIVEN("A valid frame is received") {
        setMockMillis(5000);
        feedFrameAndPump(100, 200);
        checkINS3331();

        THEN("Last frame time should be updated") {
            REQUIRE(getLastINSFrameTime() > 0);
        }
    }

    GIVEN("Multiple frames are received") {
        setMockMillis(1000);
        feedFrameAndPump(100, 200);
        checkINS3331();

        unsigned long firstTime = getLastINSFrameTime();

        advanceMockMillis(1000);
        feedFrameAndPump(150, 250);
        checkINS3331();

        THEN("Last frame time should update with each frame") {
            REQUIRE(getLastINSFrameTime() >= firstTime);
        }
    }
}

SCENARIO("getParseErrorCount tracks parsing errors") {
    resetTestState();

    GIVEN("No errors have occurred") {
        THEN("Error count should be 0") {
            REQUIRE(getParseErrorCount() == 0);
        }
    }
}
