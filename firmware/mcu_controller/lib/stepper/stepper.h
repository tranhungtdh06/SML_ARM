#ifndef STEPPER_H
#define STEPPER_H

#include <stdint.h>
#include <stdbool.h>

#define STEPPER_MAX_COUNT 6U
#define STEPPER_MAX_MOTORS STEPPER_MAX_COUNT

typedef enum
{
    STEPPER_OK = 0,
    STEPPER_ERR_ID,
    STEPPER_ERR_NOT_INITIALIZED,
    STEPPER_ERR_ALREADY_INITIALIZED,
    STEPPER_ERR_NOT_ATTACHED,
    STEPPER_ERR_INVALID_PARAM,
    STEPPER_ERR_BUSY,
    STEPPER_ERR_POSITION_UNKNOWN,
    STEPPER_ERR_OUT_OF_RANGE,
    STEPPER_ERR_HARDWARE
} StepperResult;

typedef struct
{
    uint8_t stepPin;
    uint8_t dirPin;
    bool dirPinHighCountsUp;
    uint16_t dirDelayUs;
} StepperPins;

typedef struct
{
    bool enabled;
    int32_t minSteps;
    int32_t maxSteps;
} StepperLimits;

typedef struct
{
    uint32_t speedHz;
    uint32_t accelerationSteps;
    uint32_t linearAccelerationSteps;
} StepperMotionConfig;

typedef struct
{
    uint32_t isrRateHz;
    uint32_t isrCount;
    uint32_t maxIsrCycles;
    uint32_t motionTicks;
    uint32_t motionOverruns;
    uint32_t maxMotionUs;
    uint32_t activeStreamSeq;
} StepperDiagStats;

typedef struct
{
    int32_t targetSteps[STEPPER_MAX_COUNT];
    float ffVelStepsPerSec[STEPPER_MAX_COUNT];
    float kp[STEPPER_MAX_COUNT];
    uint8_t enableMask;
    int64_t rxTimeUs;
    uint32_t seq;
} StepperStreamCommand;

typedef struct
{
    int32_t positionSteps[STEPPER_MAX_COUNT];
    float velocityStepsPerSec[STEPPER_MAX_COUNT];
    bool positionValid[STEPPER_MAX_COUNT];
    bool running[STEPPER_MAX_COUNT];
    bool limitHit[STEPPER_MAX_COUNT];
} StepperStateSnapshot;

// Initialization and hardware attachment (1-based motor IDs 1..STEPPER_MAX_COUNT).
StepperResult Stepper_Init(void);
StepperResult Stepper_Attach(uint8_t id, const StepperPins *pins);
bool Stepper_IsAttached(uint8_t id);

// Start Core-1 100 kHz IRAM DDS ISR and 1 kHz MotionTask.
bool Stepper_StartRealTimeEngine(void);

// Configuration (1-based motor IDs).
StepperResult Stepper_SetDirectionInverted(uint8_t id, bool inverted);
StepperResult Stepper_SetLimits(uint8_t id, const StepperLimits *limits);
StepperResult Stepper_SetMotionConfig(uint8_t id, const StepperMotionConfig *config);
StepperResult Stepper_GetMotionConfig(uint8_t id, StepperMotionConfig *config);

// Position and homing (1-based motor IDs).
StepperResult Stepper_SetZero(uint8_t id);
StepperResult Stepper_InvalidatePosition(uint8_t id);
bool Stepper_IsPositionValid(uint8_t id);
StepperResult Stepper_GetPositionSteps(uint8_t id, int32_t *steps);
StepperResult Stepper_GetVelocityStepsPerSec(uint8_t id, float *velStepsPerSec);

// Motion control (CLI / point-to-point, 1-based motor IDs).
StepperResult Stepper_CheckMoveToSteps(uint8_t id, int32_t targetSteps);
StepperResult Stepper_MoveToSteps(uint8_t id, int32_t targetSteps);
StepperResult Stepper_Stop(uint8_t id, bool hardStop);
bool Stepper_IsRunning(uint8_t id);

// Real-time ROS 2 streaming and E-stop.
StepperResult Stepper_ConfigureStreaming(uint8_t id, bool enable, float accelMultiplier);
StepperResult Stepper_StreamTrack(uint8_t id, int32_t targetSteps, float ffVelStepsPerSec,
                                  float kp, bool *limitHit);
StepperResult Stepper_SubmitStreamCommand(const StepperStreamCommand *cmd);
void Stepper_GetStateSnapshot(StepperStateSnapshot *out);
void Stepper_SetEstop(bool active);
bool Stepper_IsEstop(void);
void Stepper_GetDiagnostics(StepperDiagStats *out);

#endif
