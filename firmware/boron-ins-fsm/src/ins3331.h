/* ins3331.h - INS3331 sensor interface for Boron
 *
 * Copyright (C) 2025 Brave Technology Coop. All rights reserved.
 * 
 * File created by: Heidi Fedorak, Apr 2021
 */

#ifndef INS3331_H
#define INS3331_H

#include "Particle.h"

// ***************************** Macro definitions *****************************

#define SerialRadar Serial1  // Communication with the radar, Serial connection using TX,RX pins
#define SerialUSB   Serial   // Printing debug information, Serial connection with (micro) USB

// INS protocol constants
#define INS_WAKEUP_BYTE        0x11
#define INS_START_DELIMITER    0xA2
#define INS_END_DELIMITER      0x16
#define INS_HOST_ADDRESS       0x80
#define INS_DEVICE_ADDRESS     0x80
#define INS_MASTER_ADDRESS     0x01
#define INS_COMMAND_LENGTH     0x01
#define INS_RESPONSE_LENGTH    0x01
#define INS_COMMAND_FRAME_SIZE 15
#define INS_RESPONSE_FRAME_SIZE 14
#define INS_PAYLOAD_SIZE       8
#define INS_QUEUE_DEPTH        32

// Backwards-compatible names used by older code/tests
#define START_DELIMITER INS_START_DELIMITER
#define END_DELIMITER   INS_END_DELIMITER
#define WAKEUP_BYTE     INS_WAKEUP_BYTE

// INS function codes from InnoSenT INS Interface Protocol Rev. 1.3
#define INS_FUNC_READ_SERIAL_NUMBER             0x01
#define INS_FUNC_READ_SENSOR_VARIANT            0x02
#define INS_FUNC_READ_DIRECTION_CONFIG          0x03
#define INS_FUNC_WRITE_DIRECTION_CONFIG         0x04
#define INS_FUNC_READ_MOTION_ACTIVATION_DELAY   0x07
#define INS_FUNC_WRITE_MOTION_ACTIVATION_DELAY  0x08
#define INS_FUNC_READ_MOTION_DWELL_TIME         0x09
#define INS_FUNC_WRITE_MOTION_DWELL_TIME        0x0A
#define INS_FUNC_READ_PROXIMITY_ACTIVATION_DELAY 0x0B
#define INS_FUNC_WRITE_PROXIMITY_ACTIVATION_DELAY 0x0C
#define INS_FUNC_READ_PROXIMITY_REARM_DELAY     0x0D
#define INS_FUNC_WRITE_PROXIMITY_REARM_DELAY    0x0E
#define INS_FUNC_TARGET_LIST                    0xA1
#define INS_FUNC_RESET_CONFIGURATION            0xD0
#define INS_FUNC_FAILURE                        0xFD
#define INS_FUNC_APPLICATION_STOP               0xE4
#define INS_FUNC_APPLICATION_START              0xEB

// Backwards-compatible function-code names
#define APPLICATION_STOP  INS_FUNC_APPLICATION_STOP
#define APPLICATION_START INS_FUNC_APPLICATION_START

// Number of samples for the moving average
#define MOVING_AVERAGE_SAMPLE_SIZE 25
#define MOVING_AVERAGE_BUFFER_SIZE MOVING_AVERAGE_SAMPLE_SIZE

// Below this threshold, INS sensor is considered non-functional
#define INS_SENSOR_DOWN_THRESHOLD 0.0001f

// ***************************** Global typedefs *****************************

enum INSMovementDirection : uint8_t {
    INS_DIRECTION_NO_MOVEMENT = 0,
    INS_DIRECTION_APPROACHING = 1,
    INS_DIRECTION_RECEDING = 2,
    INS_DIRECTION_MOTION_ONLY_UNDER_2M = 3,
};

enum INSDetectingDirectionConfig : uint8_t {
    INS_DETECT_DIRECTION_NONE = 0,
    INS_DETECT_DIRECTION_APPROACHING = 1,
    INS_DETECT_DIRECTION_RECEDING = 2,
    INS_DETECT_DIRECTION_BOTH = 3,
};

typedef struct INSCommandFrame {
    uint8_t wakeup;
    uint8_t start;
    uint8_t destination;
    uint8_t source;
    uint8_t function;
    uint8_t payload[INS_PAYLOAD_SIZE];
    uint8_t checksum;
    uint8_t end;
} INSCommandFrame;

typedef struct INSTargetListPayload {
    uint8_t proximitySwitch;
    uint8_t direction;
    uint8_t velocityKmh;
    int16_t inPhase;
    int16_t quadrature;
    uint8_t reserved;
} INSTargetListPayload;

typedef struct rawINSData {
    int inPhase;
    int quadrature;
    uint8_t proximitySwitch;
    uint8_t direction;
    uint8_t velocityKmh;
} rawINSData;

typedef struct filteredINSData {
    float iAverage;
    float qAverage;
    uint8_t proximitySwitch;
    uint8_t direction;
    uint8_t velocityKmh;
    unsigned long timestamp;
} filteredINSData;

typedef struct INSFeatures {
    float magnitude;
    float magnitudeAvg;
    float motionEnergy;
    float microMotionEnergy;
    float iAverage;
    float qAverage;
    uint8_t proximitySwitch;
    uint8_t direction;
    uint8_t velocityKmh;
    unsigned long timestamp;
} INSFeatures;

// ***************************** Function declarations *****************************

// setup() functions
void setupINS3331(void);

// loop() functions
filteredINSData checkINS3331(void);

INSFeatures getINSFeatures(void);

// loop() functions that only execute once
void startINSSerial(void);
void readINS3331Data(void);
void writeToINS3331(unsigned char);
void writeToINS3331(unsigned char functionCode, const uint8_t payload[INS_PAYLOAD_SIZE]);
unsigned char calculateChecksum(unsigned char myArray[], int arrayLength);
uint8_t calculateINSCommandChecksum(uint8_t functionCode, const uint8_t payload[INS_PAYLOAD_SIZE]);
uint8_t calculateINSResponseChecksum(const uint8_t frame[INS_RESPONSE_FRAME_SIZE]);
bool parseINSTargetListFrame(const uint8_t frame[INS_RESPONSE_FRAME_SIZE], INSTargetListPayload *payload);

// threads
void threadINSReader(void *param);

// Health monitoring functions
unsigned long getLastINSFrameTime(void);
unsigned long getParseErrorCount(void);

#ifdef UNIT_TEST
void insTestPumpINSReader();
void insTestResetINSState();
int insTestBufferSize();
float insTestISum();
int insTestBufferAt(int idx);
#endif

#endif
