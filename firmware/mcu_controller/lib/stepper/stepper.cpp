
/**
 * @file    stepper.cpp
 * @brief   STEP/DIR motor driver using FastAccelStepper.
 * @project SML Arm Firmware
 * @version 0.2.0
 */

#include "stepper.h"
#include <FastAccelStepper.h>
#include <limits.h>
#include <math.h>
#include <stdlib.h>

// Internal motor state.
static FastAccelStepperEngine s_engine;
static FastAccelStepper *s_motors[STEPPER_MAX_MOTORS] = {nullptr};
static StepperMotionConfig s_motion[STEPPER_MAX_MOTORS] = {};
static bool s_motionValid[STEPPER_MAX_MOTORS] = {};
static bool s_positionValid[STEPPER_MAX_MOTORS] = {};
static bool s_streamMode[STEPPER_MAX_MOTORS] = {};
static uint32_t s_streamAccel[STEPPER_MAX_MOTORS] = {};
static int32_t s_lastStreamTarget[STEPPER_MAX_MOTORS] = {};
static bool s_hasStreamTarget[STEPPER_MAX_MOTORS] = {};
static uint32_t s_lastStreamSpeedHz[STEPPER_MAX_MOTORS] = {};
static uint32_t s_lastCruiseSpeedHz[STEPPER_MAX_MOTORS] = {};
static uint8_t s_stepPins[STEPPER_MAX_MOTORS] = {};
static uint8_t s_dirPins[STEPPER_MAX_MOTORS] = {};
static bool s_initialized = false;

static bool Stepper_ValidId(uint8_t jointId)
{
    return (jointId >= 1U && jointId <= STEPPER_MAX_MOTORS);
}

static StepperResult Stepper_CheckMotor(uint8_t jointId)
{
    if (!Stepper_ValidId(jointId))
        return STEPPER_ERR_ID;
    if (!s_initialized || s_motors[jointId - 1U] == nullptr)
        return STEPPER_ERR_NOT_INITIALIZED;
    return STEPPER_OK;
}

StepperResult Stepper_Init(void)
{
    if (s_initialized)
        return STEPPER_ERR_ALREADY_INITIALIZED;

    s_engine.init();
    s_initialized = true;
    return STEPPER_OK;
}

StepperResult Stepper_Attach(uint8_t jointId, const StepperPins *pins)
{
    if (!Stepper_ValidId(jointId))
        return STEPPER_ERR_ID;
    if (!s_initialized)
        return STEPPER_ERR_NOT_INITIALIZED;
    if (pins == nullptr || pins->stepPin == pins->dirPin ||
        pins->stepPin == UINT8_MAX || pins->dirPin == UINT8_MAX)
        return STEPPER_ERR_INVALID_PARAM;

    uint8_t index = jointId - 1U;
    if (s_motors[index] != nullptr)
        return STEPPER_ERR_ALREADY_INITIALIZED;

    // Reject pins already assigned to another motor.
    for (uint8_t i = 0U; i < STEPPER_MAX_MOTORS; i++)
    {
        if (s_motors[i] != nullptr &&
            (pins->stepPin == s_stepPins[i] || pins->stepPin == s_dirPins[i] ||
             pins->dirPin == s_stepPins[i] || pins->dirPin == s_dirPins[i]))
            return STEPPER_ERR_INVALID_PARAM;
    }

    FastAccelStepper *motor = s_engine.stepperConnectToPin(pins->stepPin);
    if (motor == nullptr)
        return STEPPER_ERR_DRIVER;

    motor->setDirectionPin(pins->dirPin, pins->dirHighCountsUp, pins->dirDelayUs);
    motor->setCurrentPosition(0);

    s_motors[index] = motor;
    s_stepPins[index] = pins->stepPin;
    s_dirPins[index] = pins->dirPin;
    s_motionValid[index] = false;
    s_positionValid[index] = false;
    s_hasStreamTarget[index] = false;
    s_lastStreamSpeedHz[index] = 0U;
    s_lastCruiseSpeedHz[index] = 0U;
    return STEPPER_OK;
}

StepperResult Stepper_SetMotionConfig(uint8_t jointId, const StepperMotionConfig *config)
{
    StepperResult result = Stepper_CheckMotor(jointId);
    if (result != STEPPER_OK)
        return result;
    if (config == nullptr || config->speedHz == 0U ||
        config->accelerationSteps == 0U || config->accelerationSteps > INT32_MAX)
        return STEPPER_ERR_INVALID_PARAM;

    uint8_t index = jointId - 1U;
    FastAccelStepper *motor = s_motors[index];

    if (motor->isRunning())
        return STEPPER_ERR_BUSY;

    const bool hadMotion = s_motionValid[index];
    const StepperMotionConfig old = s_motion[index];
    StepperResult error = STEPPER_OK;
    if (motor->setSpeedInHz(config->speedHz) != 0)
        error = STEPPER_ERR_OUT_OF_RANGE;
    else if (motor->setAcceleration((int32_t)config->accelerationSteps) != 0)
        error = STEPPER_ERR_DRIVER;

    if (error != STEPPER_OK)
    {
        s_motionValid[index] = false;
        if (hadMotion && motor->setSpeedInHz(old.speedHz) == 0 &&
            motor->setAcceleration((int32_t)old.accelerationSteps) == 0)
        {
            motor->setLinearAcceleration(old.linearAccelerationSteps);
            motor->applySpeedAcceleration();
            s_motionValid[index] = true;
        }
        return error;
    }

    motor->setLinearAcceleration(config->linearAccelerationSteps);
    motor->applySpeedAcceleration();

    s_motion[index] = *config;
    s_motionValid[index] = true;
    return STEPPER_OK;
}

StepperResult Stepper_GetMotionConfig(uint8_t jointId, StepperMotionConfig *config)
{
    StepperResult result = Stepper_CheckMotor(jointId);
    if (result != STEPPER_OK)
        return result;
    if (config == nullptr)
        return STEPPER_ERR_INVALID_PARAM;

    uint8_t index = jointId - 1U;
    if (!s_motionValid[index])
        return STEPPER_ERR_NOT_CONFIGURED;

    *config = s_motion[index];
    return STEPPER_OK;
}

StepperResult Stepper_SetSpeedHz(uint8_t jointId, uint32_t speedHz)
{
    StepperMotionConfig config = {};
    StepperResult result = Stepper_GetMotionConfig(jointId, &config);
    if (result != STEPPER_OK)
        return result;

    config.speedHz = speedHz;
    return Stepper_SetMotionConfig(jointId, &config);
}

StepperResult Stepper_SetAcceleration(uint8_t jointId, uint32_t stepsPerSecond2)
{
    StepperMotionConfig config = {};
    StepperResult result = Stepper_GetMotionConfig(jointId, &config);
    if (result != STEPPER_OK)
        return result;

    config.accelerationSteps = stepsPerSecond2;
    return Stepper_SetMotionConfig(jointId, &config);
}

StepperResult Stepper_SetLinearAcceleration(uint8_t jointId, uint32_t steps)
{
    StepperMotionConfig config = {};
    StepperResult result = Stepper_GetMotionConfig(jointId, &config);
    if (result != STEPPER_OK)
        return result;

    config.linearAccelerationSteps = steps;
    return Stepper_SetMotionConfig(jointId, &config);
}

StepperResult Stepper_SetZero(uint8_t jointId)
{
    StepperResult result = Stepper_CheckMotor(jointId);
    if (result != STEPPER_OK)
        return result;

    FastAccelStepper *motor = s_motors[jointId - 1U];
    if (motor->isRunning())
        return STEPPER_ERR_BUSY;

    // Establish a software zero at the current motor position.
    motor->setCurrentPosition(0);
    s_positionValid[jointId - 1U] = true;
    s_hasStreamTarget[jointId - 1U] = false;
    s_lastStreamSpeedHz[jointId - 1U] = 0U;
    s_lastCruiseSpeedHz[jointId - 1U] = 0U;
    return STEPPER_OK;
}

StepperResult Stepper_InvalidatePosition(uint8_t jointId)
{
    StepperResult result = Stepper_CheckMotor(jointId);
    if (result != STEPPER_OK)
        return result;
    if (s_motors[jointId - 1U]->isRunning())
        return STEPPER_ERR_BUSY;

    // Invalidate the coordinate reference without moving the motor.
    s_positionValid[jointId - 1U] = false;
    s_hasStreamTarget[jointId - 1U] = false;
    s_lastStreamSpeedHz[jointId - 1U] = 0U;
    s_lastCruiseSpeedHz[jointId - 1U] = 0U;
    return STEPPER_OK;
}

StepperResult Stepper_CheckMoveToSteps(uint8_t jointId, int32_t targetSteps)
{
    StepperResult result = Stepper_CheckMotor(jointId);
    if (result != STEPPER_OK)
        return result;

    uint8_t index = jointId - 1U;
    FastAccelStepper *motor = s_motors[index];

    if (motor->isRunning())
        return STEPPER_ERR_BUSY;
    if (!s_positionValid[index])
        return STEPPER_ERR_POSITION_UNKNOWN;
    if (!s_motionValid[index])
        return STEPPER_ERR_NOT_CONFIGURED;

    int32_t current = motor->getCurrentPosition();
    int64_t distance = (int64_t)targetSteps - (int64_t)current;

    if (distance > INT32_MAX || distance < INT32_MIN)
        return STEPPER_ERR_OUT_OF_RANGE;
    return STEPPER_OK;
}

StepperResult Stepper_MoveToSteps(uint8_t jointId, int32_t targetSteps)
{
    StepperResult result = Stepper_CheckMoveToSteps(jointId, targetSteps);
    if (result != STEPPER_OK)
        return result;

    FastAccelStepper *motor = s_motors[jointId - 1U];
    if (targetSteps == motor->getCurrentPosition())
        return STEPPER_OK;

    return (motor->moveTo(targetSteps) == MOVE_OK) ? STEPPER_OK : STEPPER_ERR_DRIVER;
}

StepperResult Stepper_MoveRelativeSteps(uint8_t jointId, int32_t deltaSteps)
{
    StepperResult result = Stepper_CheckMotor(jointId);
    if (result != STEPPER_OK)
        return result;

    int64_t target = (int64_t)s_motors[jointId - 1U]->getCurrentPosition() + deltaSteps;
    if (target > INT32_MAX || target < INT32_MIN)
        return STEPPER_ERR_OUT_OF_RANGE;

    return Stepper_MoveToSteps(jointId, (int32_t)target);
}

StepperResult Stepper_Stop(uint8_t jointId, bool hardStop)
{
    StepperResult result = Stepper_CheckMotor(jointId);
    if (result != STEPPER_OK)
        return result;

    FastAccelStepper *motor = s_motors[jointId - 1U];

    if (hardStop)
    {
        motor->forceStopAndNewPosition(motor->getCurrentPosition());
        s_positionValid[jointId - 1U] = false;
    }
    else
    {
        motor->stopMove();
    }

    s_hasStreamTarget[jointId - 1U] = false;
    s_lastStreamSpeedHz[jointId - 1U] = 0U;
    s_lastCruiseSpeedHz[jointId - 1U] = 0U;
    return STEPPER_OK;
}

StepperResult Stepper_GetPositionSteps(uint8_t jointId, int32_t *position)
{
    StepperResult result = Stepper_CheckMotor(jointId);
    if (result != STEPPER_OK)
        return result;
    if (position == nullptr)
        return STEPPER_ERR_INVALID_PARAM;
    if (!s_positionValid[jointId - 1U])
        return STEPPER_ERR_POSITION_UNKNOWN;

    *position = s_motors[jointId - 1U]->getCurrentPosition();
    return STEPPER_OK;
}

bool Stepper_IsAttached(uint8_t jointId)
{
    return Stepper_ValidId(jointId) && s_motors[jointId - 1U] != nullptr;
}

bool Stepper_IsRunning(uint8_t jointId)
{
    return Stepper_IsAttached(jointId) && s_motors[jointId - 1U]->isRunning();
}

bool Stepper_IsPositionValid(uint8_t jointId)
{
    return Stepper_IsAttached(jointId) && s_positionValid[jointId - 1U];
}

StepperResult Stepper_GetVelocityStepsPerSec(uint8_t jointId, float *velStepsPerSec)
{
    StepperResult result = Stepper_CheckMotor(jointId);
    if (result != STEPPER_OK)
        return result;
    if (velStepsPerSec == nullptr)
        return STEPPER_ERR_INVALID_PARAM;

    *velStepsPerSec = (float)s_motors[jointId - 1U]->getCurrentSpeedInMilliHz(true) / 1000.0f;
    return STEPPER_OK;
}

StepperResult Stepper_ConfigureStreaming(uint8_t jointId, bool enable, float accelMultiplier)
{
    StepperResult result = Stepper_CheckMotor(jointId);
    if (result != STEPPER_OK)
        return result;

    uint8_t index = jointId - 1U;
    if (!s_motionValid[index])
        return STEPPER_ERR_NOT_CONFIGURED;

    FastAccelStepper *motor = s_motors[index];
    const StepperMotionConfig *cfg = &s_motion[index];

    if (enable)
    {
        float mult = (accelMultiplier >= 1.0f && isfinite(accelMultiplier)) ? accelMultiplier : 1.0f;
        double scaledAccel = (double)cfg->accelerationSteps * (double)mult;
        if (scaledAccel > (double)INT32_MAX)
            scaledAccel = (double)INT32_MAX;
        uint32_t accelSteps = (uint32_t)llround(scaledAccel);
        if (accelSteps < 1U)
            accelSteps = 1U;

        // ROS 2 / MoveIt trajectories already shape jerk; disable firmware linear accel
        // during streaming to avoid double-filtering lag, while keeping it for CLI moves.
        motor->setLinearAcceleration(0U);
        if (motor->setAcceleration((int32_t)accelSteps) != 0)
            return STEPPER_ERR_DRIVER;
        if (motor->setSpeedInHz(cfg->speedHz) != 0)
            return STEPPER_ERR_OUT_OF_RANGE;
        motor->applySpeedAcceleration();
        s_streamAccel[index] = accelSteps;
        s_lastStreamSpeedHz[index] = cfg->speedHz;
        s_lastCruiseSpeedHz[index] = 0U;
        s_hasStreamTarget[index] = false;
        s_streamMode[index] = true;
    }
    else
    {
        motor->setLinearAcceleration(cfg->linearAccelerationSteps);
        if (motor->setAcceleration((int32_t)cfg->accelerationSteps) != 0)
            return STEPPER_ERR_DRIVER;
        if (motor->setSpeedInHz(cfg->speedHz) != 0)
            return STEPPER_ERR_OUT_OF_RANGE;
        motor->applySpeedAcceleration();
        s_streamAccel[index] = 0U;
        s_hasStreamTarget[index] = false;
        s_lastStreamSpeedHz[index] = 0U;
        s_lastCruiseSpeedHz[index] = 0U;
        s_streamMode[index] = false;
    }
    return STEPPER_OK;
}

StepperResult Stepper_StreamTrack(uint8_t jointId, int32_t targetSteps, float ffVelStepsPerSec,
                                  int32_t minSteps, int32_t maxSteps, uint32_t maxSpeedHz,
                                  float kp, bool *limitHit)
{
    (void)kp;

    if (limitHit != nullptr)
        *limitHit = false;

    StepperResult result = Stepper_CheckMotor(jointId);
    if (result != STEPPER_OK)
        return result;

    uint8_t index = jointId - 1U;
    if (!s_positionValid[index])
        return STEPPER_ERR_POSITION_UNKNOWN;
    if (!s_motionValid[index])
        return STEPPER_ERR_NOT_CONFIGURED;
    if (minSteps > maxSteps || maxSpeedHz == 0U || !isfinite(ffVelStepsPerSec) || !isfinite(kp))
        return STEPPER_ERR_INVALID_PARAM;

    if (!s_streamMode[index])
    {
        result = Stepper_ConfigureStreaming(jointId, true, 1.0f);
        if (result != STEPPER_OK)
            return result;
    }

    int32_t clampedTarget = targetSteps;
    if (clampedTarget < minSteps)
    {
        clampedTarget = minSteps;
        if (limitHit != nullptr)
            *limitHit = true;
    }
    else if (clampedTarget > maxSteps)
    {
        clampedTarget = maxSteps;
        if (limitHit != nullptr)
            *limitHit = true;
    }

    FastAccelStepper *motor = s_motors[index];
    const int32_t curSteps = motor->getCurrentPosition();
    const float absFfVel = fabsf(ffVelStepsPerSec);
    const float minCruiseHz = 15.0f;

    uint32_t cmdHz = maxSpeedHz;
    int32_t moveTarget = clampedTarget;

    if (absFfVel >= minCruiseHz)
    {
        // Cruise at the coordinated ROS 2 trajectory velocity with a bounded phase-lock
        // trim (+/-25%) to prevent accumulated multi-joint lag without oscillating at rest.
        const int32_t err = clampedTarget - curSteps;
        const float dirErr = (ffVelStepsPerSec > 0.0f) ? (float)err : -(float)err;
        const float maxTrim = 0.25f * absFfVel;
        float trim = 3.0f * dirErr;
        if (trim > maxTrim)
            trim = maxTrim;
        else if (trim < -maxTrim)
            trim = -maxTrim;

        float desiredHz = absFfVel + trim;
        if (desiredHz < 1.0f)
            desiredHz = 1.0f;
        else if (desiredHz > (float)maxSpeedHz)
            desiredHz = (float)maxSpeedHz;

        long rounded = lroundf(desiredHz);
        if (rounded < 1L)
            rounded = 1L;
        cmdHz = ((uint32_t)rounded > maxSpeedHz) ? maxSpeedHz : (uint32_t)rounded;
        s_lastCruiseSpeedHz[index] = cmdHz;

        // Add braking-distance lookahead so FastAccelStepper does not decelerate on every 10 ms setpoint.
        const uint32_t accelEff = (s_streamAccel[index] > 0U)
                                      ? s_streamAccel[index]
                                      : s_motion[index].accelerationSteps;
        const float stopDist = ((float)cmdHz * (float)cmdHz) /
                               (2.0f * (float)(accelEff > 0U ? accelEff : 1U));
        const int32_t lookahead = (int32_t)ceilf(stopDist) + 16;

        if (ffVelStepsPerSec > 0.0f && clampedTarget >= curSteps)
        {
            int64_t ahead = (int64_t)clampedTarget + (int64_t)lookahead;
            moveTarget = (ahead > (int64_t)maxSteps) ? maxSteps : (int32_t)ahead;
        }
        else if (ffVelStepsPerSec < 0.0f && clampedTarget <= curSteps)
        {
            int64_t ahead = (int64_t)clampedTarget - (int64_t)lookahead;
            moveTarget = (ahead < (int64_t)minSteps) ? minSteps : (int32_t)ahead;
        }
    }
    else
    {
        if (curSteps == clampedTarget && !motor->isRunning())
        {
            s_lastCruiseSpeedHz[index] = 0U;
            s_lastStreamTarget[index] = clampedTarget;
            s_hasStreamTarget[index] = true;
            return STEPPER_OK;
        }
        if (s_hasStreamTarget[index] && s_lastStreamTarget[index] == clampedTarget && motor->isRunning())
            return STEPPER_OK;

        const uint32_t settleFloor = (maxSpeedHz < 15U) ? maxSpeedHz : 15U;
        cmdHz = (s_lastCruiseSpeedHz[index] > 0U) ? s_lastCruiseSpeedHz[index] : maxSpeedHz;
        if (cmdHz < settleFloor)
            cmdHz = settleFloor;
        if (cmdHz > maxSpeedHz)
            cmdHz = maxSpeedHz;
    }

    const bool speedChanged = (cmdHz != s_lastStreamSpeedHz[index]);
    if (speedChanged)
    {
        if (motor->setSpeedInHz(cmdHz) != 0)
            return STEPPER_ERR_OUT_OF_RANGE;
        s_lastStreamSpeedHz[index] = cmdHz;
    }

    if (!speedChanged && s_hasStreamTarget[index] &&
        s_lastStreamTarget[index] == moveTarget && motor->isRunning())
    {
        return STEPPER_OK;
    }

    const auto rc = motor->moveTo(moveTarget);
    if (rc == MOVE_OK)
    {
        s_lastStreamTarget[index] = moveTarget;
        s_hasStreamTarget[index] = true;
        return STEPPER_OK;
    }
    return STEPPER_ERR_DRIVER;
}
