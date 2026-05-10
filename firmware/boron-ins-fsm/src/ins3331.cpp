/*
 * ins3331.cpp - INS3331 sensor interface for Boron
 *
 * Copyright (C) 2025 Brave Technology Coop. All rights reserved.
 * 
 * File created by: Heidi Fedorak, Apr 2021
 */

#include "Particle.h"
#include "ins3331.h"
#include <CircularBuffer.h>
#include <math.h>

os_queue_t insQueue;

static uint8_t receiveBuffer[INS_RESPONSE_FRAME_SIZE];
static uint8_t receiveBufferIndex;
static CircularBuffer<int, MOVING_AVERAGE_BUFFER_SIZE> iBuffer, qBuffer;
static CircularBuffer<float, MOVING_AVERAGE_BUFFER_SIZE> magBuffer;
static filteredINSData returnINSData = {0, 0, 0, 0, 0, 0};
static INSFeatures returnFeatures = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
static float iSum = 0;
static float qSum = 0;
static float magSum = 0;
static float magSqSum = 0;

static unsigned long lastINSFrameTime = 0;
static unsigned long parseErrorCount = 0;

static float microMotionEnergy = 0.0f;
static float hpfState = 0.0f;
static float lpfState = 0.0f;

static const float BPF_DECAY = 0.95f;
static const float HPF_ALPHA = 0.1f;
static const float LPF_ALPHA = 0.3f;

static int16_t readBigEndianInt16(uint8_t highByte, uint8_t lowByte) {
    return static_cast<int16_t>((static_cast<uint16_t>(highByte) << 8) | lowByte);
}

uint8_t calculateINSCommandChecksum(uint8_t functionCode, const uint8_t payload[INS_PAYLOAD_SIZE]) {
    uint8_t checksum = INS_HOST_ADDRESS + INS_COMMAND_LENGTH + functionCode;
    for (uint8_t i = 0; i < INS_PAYLOAD_SIZE; ++i) {
        checksum += payload[i];
    }
    return checksum;
}

uint8_t calculateINSResponseChecksum(const uint8_t frame[INS_RESPONSE_FRAME_SIZE]) {
    uint8_t checksum = 0;
    for (uint8_t i = 1; i <= 11; ++i) {
        checksum += frame[i];
    }
    return checksum;
}

bool parseINSTargetListFrame(const uint8_t frame[INS_RESPONSE_FRAME_SIZE], INSTargetListPayload *payload) {
    if (payload == NULL) {
        return false;
    }
    if (frame[0] != INS_START_DELIMITER || frame[13] != INS_END_DELIMITER) {
        return false;
    }
    if (frame[1] != INS_RESPONSE_LENGTH || frame[2] != INS_DEVICE_ADDRESS || frame[3] != INS_FUNC_TARGET_LIST) {
        return false;
    }
    if (calculateINSResponseChecksum(frame) != frame[12]) {
        return false;
    }

    payload->proximitySwitch = frame[4];
    payload->direction = frame[5];
    payload->velocityKmh = frame[6];
    payload->inPhase = readBigEndianInt16(frame[7], frame[8]);
    payload->quadrature = readBigEndianInt16(frame[9], frame[10]);
    payload->reserved = frame[11];
    return true;
}

unsigned long getLastINSFrameTime() {
    return lastINSFrameTime;
}

unsigned long getParseErrorCount() {
    return parseErrorCount;
}

static void queueINSTargetPayload(const INSTargetListPayload &targetPayload) {
    rawINSData rawData = {
        targetPayload.inPhase,
        targetPayload.quadrature,
        targetPayload.proximitySwitch,
        targetPayload.direction,
        targetPayload.velocityKmh,
    };

    if (os_queue_put(insQueue, (void *)&rawData, 0, 0) == 0) {
        lastINSFrameTime = millis();
    }
}

static void processINSByte(uint8_t c) {
    if (receiveBufferIndex == 0) {
        if (c != INS_START_DELIMITER) {
            return;
        }
        receiveBuffer[receiveBufferIndex++] = c;
        return;
    }

    receiveBuffer[receiveBufferIndex++] = c;

    if (receiveBufferIndex < INS_RESPONSE_FRAME_SIZE) {
        return;
    }

    INSTargetListPayload targetPayload;
    if (parseINSTargetListFrame(receiveBuffer, &targetPayload)) {
        queueINSTargetPayload(targetPayload);
    } else {
        parseErrorCount++;
    }
    receiveBufferIndex = 0;
}

static void processAvailableINSBytes() {
    while (SerialRadar.available()) {
        const int readValue = SerialRadar.read();
        if (readValue < 0) {
            break;
        }
        processINSByte(static_cast<uint8_t>(readValue));
    }
    os_thread_yield();
}

void setupINS3331() {
    os_queue_create(&insQueue, sizeof(rawINSData), INS_QUEUE_DEPTH, 0);
    new Thread("readINSThread", threadINSReader);
}

// Check and filter INS3331 sensor data
filteredINSData checkINS3331() {
    rawINSData dataToParse;

    if (os_queue_take(insQueue, &dataToParse, 0, 0) == 0) {
        const int newI = abs(dataToParse.inPhase);
        const int newQ = abs(dataToParse.quadrature);
        const float iFloat = static_cast<float>(dataToParse.inPhase);
        const float qFloat = static_cast<float>(dataToParse.quadrature);

        const float newMag = sqrtf((iFloat * iFloat) + (qFloat * qFloat));

        if (iBuffer.isFull()) {
            iSum -= iBuffer.shift();
            qSum -= qBuffer.shift();
            float oldMag = magBuffer.shift();
            magSum -= oldMag;
            magSqSum -= oldMag * oldMag;
        }

        iBuffer.push(newI);
        qBuffer.push(newQ);
        magBuffer.push(newMag);
        iSum += newI;
        qSum += newQ;
        magSum += newMag;
        magSqSum += newMag * newMag;

        const int windowSize = iBuffer.size();
        returnINSData.iAverage = iSum / windowSize;
        returnINSData.qAverage = qSum / windowSize;
        returnINSData.proximitySwitch = dataToParse.proximitySwitch;
        returnINSData.direction = dataToParse.direction;
        returnINSData.velocityKmh = dataToParse.velocityKmh;
        returnINSData.timestamp = millis();

        returnFeatures.iAverage = returnINSData.iAverage;
        returnFeatures.qAverage = returnINSData.qAverage;
        returnFeatures.proximitySwitch = dataToParse.proximitySwitch;
        returnFeatures.direction = dataToParse.direction;
        returnFeatures.velocityKmh = dataToParse.velocityKmh;
        returnFeatures.magnitude = newMag;
        returnFeatures.magnitudeAvg = magSum / windowSize;
        const float meanMag = magSum / windowSize;
        returnFeatures.motionEnergy = (magSqSum / windowSize) - (meanMag * meanMag);
        returnFeatures.timestamp = returnINSData.timestamp;

        const float magDelta = newMag - meanMag;
        const float hpfOutput = HPF_ALPHA * hpfState + (1.0f - HPF_ALPHA) * magDelta;
        hpfState = hpfOutput;
        lpfState = LPF_ALPHA * hpfOutput + (1.0f - LPF_ALPHA) * lpfState;

        microMotionEnergy = BPF_DECAY * microMotionEnergy + (1.0f - BPF_DECAY) * (lpfState * lpfState);
        returnFeatures.microMotionEnergy = microMotionEnergy;
    }

    return returnINSData;
}

INSFeatures getINSFeatures() {
    return returnFeatures;
}

// Thread to read data from INS3331 sensor
void threadINSReader(void *param) {
    while (true) {
        processAvailableINSBytes();
    }
}
#ifdef UNIT_TEST
void insTestPumpINSReader() {
    processAvailableINSBytes();
}

void insTestResetINSState() {
    iBuffer.clear();
    qBuffer.clear();
    magBuffer.clear();
    iSum = 0;
    qSum = 0;
    magSum = 0;
    magSqSum = 0;
    returnINSData = {0, 0, 0, 0, 0, 0};
    returnFeatures = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    receiveBufferIndex = 0;
    lastINSFrameTime = 0;
    parseErrorCount = 0;
    microMotionEnergy = 0.0f;
    hpfState = 0.0f;
    lpfState = 0.0f;
}

int insTestBufferSize() {
    return iBuffer.size();
}

float insTestISum() {
    return iSum;
}

int insTestBufferAt(int idx) {
    return iBuffer[idx];
}
#endif

// Start INS3331 serial communication
void startINSSerial() {
    SerialRadar.begin(38400, SERIAL_8N1);
    writeToINS3331(APPLICATION_STOP);
    delay(100);
    writeToINS3331(APPLICATION_START);
}

void writeToINS3331(unsigned char functionCode) {
    const uint8_t emptyPayload[INS_PAYLOAD_SIZE] = {0};
    writeToINS3331(functionCode, emptyPayload);
}

void writeToINS3331(unsigned char functionCode, const uint8_t payload[INS_PAYLOAD_SIZE]) {
    uint8_t frame[INS_COMMAND_FRAME_SIZE] = {
        INS_WAKEUP_BYTE,
        INS_START_DELIMITER,
        INS_HOST_ADDRESS,
        INS_COMMAND_LENGTH,
        functionCode,
        0, 0, 0, 0, 0, 0, 0, 0,
        0,
        INS_END_DELIMITER,
    };

    for (uint8_t i = 0; i < INS_PAYLOAD_SIZE; ++i) {
        frame[5 + i] = payload[i];
    }
    frame[13] = calculateINSCommandChecksum(functionCode, payload);

    SerialRadar.write(frame, INS_COMMAND_FRAME_SIZE);
}

// Calculate checksum for given protocol frame array
unsigned char calculateChecksum(unsigned char myArray[], int arrayLength) {
    uint8_t checksum = 0;
    if (arrayLength == INS_RESPONSE_FRAME_SIZE) {
        for (uint8_t i = 1; i <= 11; ++i) {
            checksum += myArray[i];
        }
        return checksum;
    }
    if (arrayLength == INS_COMMAND_FRAME_SIZE) {
        for (uint8_t i = 2; i <= 12; ++i) {
            checksum += myArray[i];
        }
        return checksum;
    }
    return 0;
}
