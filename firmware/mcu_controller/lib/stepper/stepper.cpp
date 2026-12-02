#include "stepper.h"
#include "robot_config.h"

#include <math.h>
#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/timer.h"
#include "soc/gpio_struct.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_timer.h"

namespace
{

constexpr float kTwoPow32 = 4294967296.0f;
constexpr float kPhaseScale = kTwoPow32 / static_cast<float>(STEP_ISR_RATE_HZ);
constexpr float kMinPosModeSpeedHz = 20.0f;

enum AxisMode : uint8_t
{
    AXIS_IDLE = 0,
    AXIS_POSITION = 1,
    AXIS_STREAM = 2
};

// Hot state accessed by the 100 kHz IRAM ISR (kept in internal DRAM).
struct IsrAxisState
{
    bool attached;
    bool dirHighCountsUp;
    bool dirInverted;
    bool bank1Step;
    bool bank1Dir;
    uint32_t stepMask;
    uint32_t dirMask;

    uint32_t phaseAcc;
    uint32_t cmdPhaseInc;
    int8_t cmdDir;       // +1, -1, or 0
    int8_t hwDir;        // Last electrical direction written (+1 or -1)
    uint8_t dirSetupTargetTicks;
    uint8_t dirSetupTicks;
    int32_t posSteps;
    bool stopAtTarget;
    int32_t stopTargetSteps;
};

// Control state owned by Core-1 MotionTask (1 kHz), protected by s_motionMutex.
struct MotionAxisState
{
    bool attached;
    bool positionValid;
    bool running;
    bool limitHit;
    AxisMode mode;

    StepperLimits limits;
    StepperMotionConfig motion;
    float streamAccelMult;

    int32_t targetSteps;
    float currentVelHz;

    int32_t streamTargetSteps;
    float streamFfVelHz;
    float streamAccHz;
    float streamKp;
    int64_t streamRxTimeUs;
    bool streamEnabled;
    bool hasStreamRx;
};

DRAM_ATTR IsrAxisState s_isrAxes[STEPPER_MAX_COUNT];
DRAM_ATTR uint32_t s_stepActiveMask0 = 0U;
DRAM_ATTR uint32_t s_stepActiveMask1 = 0U;
DRAM_ATTR volatile bool s_estopActive = false;
DRAM_ATTR volatile uint32_t s_isrCount = 0U;
DRAM_ATTR volatile uint32_t s_maxIsrCycles = 0U;

MotionAxisState s_motionAxes[STEPPER_MAX_COUNT];
StepperStreamCommand s_pendingStreamCmd;
bool s_hasPendingStreamCmd = false;
StepperStateSnapshot s_stateSnapshot;
StepperDiagStats s_diagStats;

bool s_initialized = false;
bool s_engineStarted = false;
TaskHandle_t s_motionTaskHandle = nullptr;
SemaphoreHandle_t s_motionMutex = nullptr;

portMUX_TYPE s_isrMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE s_cmdMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE s_stateMux = portMUX_INITIALIZER_UNLOCKED;

// 1-based motor ID (1..STEPPER_MAX_COUNT) -> 0-based index.
inline bool idToIndex(uint8_t id, uint8_t *outIdx)
{
    if (id < 1U || id > STEPPER_MAX_COUNT)
    {
        return false;
    }
    *outIdx = id - 1U;
    return true;
}

inline float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

inline void lockMotion(void)
{
    if (s_motionMutex != nullptr)
    {
        xSemaphoreTake(s_motionMutex, portMAX_DELAY);
    }
}

inline void unlockMotion(void)
{
    if (s_motionMutex != nullptr)
    {
        xSemaphoreGive(s_motionMutex);
    }
}

// 100 kHz IRAM DDS hardware timer ISR (Core 1).
bool IRAM_ATTR Stepper_TimerIsr(void *arg)
{
    (void)arg;
    const uint32_t startCycles = esp_cpu_get_ccount();

    // 1. Clear STEP pulses emitted on the previous 10 us tick (guarantees 10 us pulse width).
    if (s_stepActiveMask0 != 0U)
    {
        GPIO.out_w1tc = s_stepActiveMask0;
        s_stepActiveMask0 = 0U;
    }
    if (s_stepActiveMask1 != 0U)
    {
        GPIO.out1_w1tc.val = s_stepActiveMask1;
        s_stepActiveMask1 = 0U;
    }

    if (s_estopActive)
    {
        s_isrCount++;
        const uint32_t elapsed = esp_cpu_get_ccount() - startCycles;
        if (elapsed > s_maxIsrCycles) s_maxIsrCycles = elapsed;
        return false;
    }

    uint32_t nextPulse0 = 0U;
    uint32_t nextPulse1 = 0U;

    portENTER_CRITICAL_ISR(&s_isrMux);
    for (uint8_t i = 0; i < STEPPER_MAX_COUNT; ++i)
    {
        IsrAxisState &ax = s_isrAxes[i];
        if (!ax.attached) continue;

        const int8_t dir = ax.cmdDir;
        const uint32_t inc = ax.cmdPhaseInc;
        if (dir == 0 || inc == 0U)
        {
            continue;
        }

        // Apply DIR pin before stepping and enforce dirSetupTargetTicks.
        if (dir != ax.hwDir)
        {
            const bool upLevel = ax.dirHighCountsUp ? !ax.dirInverted : ax.dirInverted;
            const bool level = (dir > 0) ? upLevel : !upLevel;
            if (ax.bank1Dir)
            {
                if (level) GPIO.out1_w1ts.val = ax.dirMask;
                else       GPIO.out1_w1tc.val = ax.dirMask;
            }
            else
            {
                if (level) GPIO.out_w1ts = ax.dirMask;
                else       GPIO.out_w1tc = ax.dirMask;
            }
            ax.hwDir = dir;
            ax.dirSetupTicks = ax.dirSetupTargetTicks;
        }

        if (ax.dirSetupTicks > 0U)
        {
            ax.dirSetupTicks--;
            continue;
        }

        if (ax.stopAtTarget && ((dir > 0 && ax.posSteps >= ax.stopTargetSteps) ||
                                (dir < 0 && ax.posSteps <= ax.stopTargetSteps)))
        {
            continue;
        }

        const uint32_t prev = ax.phaseAcc;
        const uint32_t next = prev + inc;
        ax.phaseAcc = next;

        if (next < prev)
        {
            if (ax.bank1Step) nextPulse1 |= ax.stepMask;
            else              nextPulse0 |= ax.stepMask;

            ax.posSteps += static_cast<int32_t>(dir);
        }
    }
    portEXIT_CRITICAL_ISR(&s_isrMux);

    if (nextPulse0 != 0U)
    {
        GPIO.out_w1ts = nextPulse0;
        s_stepActiveMask0 = nextPulse0;
    }
    if (nextPulse1 != 0U)
    {
        GPIO.out1_w1ts.val = nextPulse1;
        s_stepActiveMask1 = nextPulse1;
    }

    s_isrCount++;
    const uint32_t elapsed = esp_cpu_get_ccount() - startCycles;
    if (elapsed > s_maxIsrCycles)
    {
        s_maxIsrCycles = elapsed;
    }
    return false;
}

float computeTaperedExtrapAgeS(float ageMs)
{
    if (ageMs <= 0.0f) return 0.0f;
    const float maxMs = static_cast<float>(ROS_EXTRAPOLATION_MAX_MS);
    const float taperMs = static_cast<float>(ROS_EXTRAPOLATION_TAPER_MS);
    if (ageMs >= maxMs)
    {
        return (taperMs + 0.5f * (maxMs - taperMs)) * 0.001f;
    }
    if (ageMs <= taperMs)
    {
        return ageMs * 0.001f;
    }
    const float span = maxMs - taperMs;
    const float t2 = ageMs - taperMs;
    const float area2 = t2 * (1.0f - 0.5f * (t2 / span));
    return (taperMs + area2) * 0.001f;
}

float computeExtrapVelScale(float ageMs)
{
    const float maxMs = static_cast<float>(ROS_EXTRAPOLATION_MAX_MS);
    const float taperMs = static_cast<float>(ROS_EXTRAPOLATION_TAPER_MS);
    if (ageMs <= taperMs) return 1.0f;
    if (ageMs >= maxMs) return 0.0f;
    return (maxMs - ageMs) / (maxMs - taperMs);
}

void Stepper_MotionTask(void *arg)
{
    (void)arg;
    TickType_t lastWake = xTaskGetTickCount();
    int64_t prevUs = esp_timer_get_time();

    while (true)
    {
        vTaskDelayUntil(&lastWake, 1);
        const int64_t tickStartUs = esp_timer_get_time();
        const int64_t periodUs = tickStartUs - prevUs;
        prevUs = tickStartUs;

        const float dt = clampf(static_cast<float>(periodUs) * 1e-6f, 0.0005f, 0.005f);
        if (periodUs > 1500LL)
        {
            s_diagStats.motionOverruns++;
        }

        // Latch latest ROS 2 streaming command if present (spinlock only).
        StepperStreamCommand streamCmd;
        bool hasNewStream = false;
        portENTER_CRITICAL(&s_cmdMux);
        if (s_hasPendingStreamCmd)
        {
            streamCmd = s_pendingStreamCmd;
            s_hasPendingStreamCmd = false;
            hasNewStream = true;
        }
        portEXIT_CRITICAL(&s_cmdMux);

        // Snapshot current ISR step positions.
        int32_t isrPos[STEPPER_MAX_COUNT];
        portENTER_CRITICAL(&s_isrMux);
        for (uint8_t i = 0; i < STEPPER_MAX_COUNT; ++i)
        {
            isrPos[i] = s_isrAxes[i].posSteps;
        }
        portEXIT_CRITICAL(&s_isrMux);

        const bool estop = s_estopActive;

        lockMotion();

        if (hasNewStream)
        {
            s_diagStats.activeStreamSeq = streamCmd.seq;
            for (uint8_t i = 0; i < STEPPER_MAX_COUNT; ++i)
            {
                MotionAxisState &ax = s_motionAxes[i];
                if ((streamCmd.enableMask & (1U << i)) != 0U && ax.attached && ax.positionValid)
                {
                    const float dtPkt = static_cast<float>(streamCmd.rxTimeUs - ax.streamRxTimeUs) * 1e-6f;
                    const float newVel = streamCmd.ffVelStepsPerSec[i];
                    if (!ax.hasStreamRx || dtPkt > 0.08f || fabsf(newVel) < 1.0f)
                    {
                        ax.streamAccHz = 0.0f;
                    }
                    else
                    {
                        const float maxAcc = (ax.motion.accelerationSteps > 1U)
                                                 ? static_cast<float>(ax.motion.accelerationSteps)
                                                 : 2000.0f;
                        const float aEff = maxAcc * ((ax.streamAccelMult >= 1.0f) ? ax.streamAccelMult : 1.0f);
                        const float dtClamped = fmaxf(0.005f, dtPkt);
                        const float rawAcc = clampf((newVel - ax.streamFfVelHz) / dtClamped, -3.0f * aEff, 3.0f * aEff);
                        ax.streamAccHz = 0.65f * rawAcc + 0.35f * ax.streamAccHz;
                    }
                    ax.hasStreamRx = true;
                    ax.mode = AXIS_STREAM;
                    ax.streamEnabled = true;
                    ax.streamTargetSteps = streamCmd.targetSteps[i];
                    ax.streamFfVelHz = newVel;
                    ax.streamKp = streamCmd.kp[i];
                    ax.streamRxTimeUs = streamCmd.rxTimeUs;
                }
            }
        }

        for (uint8_t i = 0; i < STEPPER_MAX_COUNT; ++i)
        {
            MotionAxisState &ax = s_motionAxes[i];
            if (!ax.attached)
            {
                ax.running = false;
                ax.currentVelHz = 0.0f;
                continue;
            }

            if (estop)
            {
                ax.currentVelHz = 0.0f;
                ax.running = false;
                if (ax.mode == AXIS_POSITION) ax.mode = AXIS_IDLE;
                continue;
            }

            const int32_t pos = isrPos[i];
            const float maxSpd = (ax.motion.speedHz > 1U) ? static_cast<float>(ax.motion.speedHz) : 1000.0f;
            const float maxAcc = (ax.motion.accelerationSteps > 1U) ? static_cast<float>(ax.motion.accelerationSteps) : 2000.0f;

            bool stopAtTarget = false;
            int32_t stopTargetSteps = 0;

            if (ax.mode == AXIS_STREAM)
            {
                const float aEff = maxAcc * ((ax.streamAccelMult >= 1.0f) ? ax.streamAccelMult : 1.0f);
                const int64_t ageUs = tickStartUs - ax.streamRxTimeUs;

                if (ageUs > static_cast<int64_t>(ROS_WATCHDOG_TIMEOUT_MS) * 1000LL)
                {
                    // Watchdog timeout: smooth deceleration to zero.
                    const float dv = clampf(-ax.currentVelHz, -aEff * dt, aEff * dt);
                    ax.currentVelHz += dv;
                    if (fabsf(ax.currentVelHz) < 5.0f) ax.currentVelHz = 0.0f;
                    ax.limitHit = false;
                }
                else
                {
                    const float ageMs = static_cast<float>(ageUs) * 0.001f;
                    const float effAgeS = computeTaperedExtrapAgeS(ageMs);
                    const float velScale = computeExtrapVelScale(ageMs);

                    float xRef = 0.0f;
                    float vFfEff = 0.0f;
                    if (ax.streamFfVelHz * ax.streamAccHz < 0.0f)
                    {
                        const float tStop = fminf(effAgeS, fabsf(ax.streamFfVelHz / ax.streamAccHz));
                        xRef = static_cast<float>(ax.streamTargetSteps) +
                               ax.streamFfVelHz * tStop + 0.5f * ax.streamAccHz * tStop * tStop;
                        vFfEff = (ax.streamFfVelHz + ax.streamAccHz * tStop) * velScale;
                    }
                    else
                    {
                        xRef = static_cast<float>(ax.streamTargetSteps) + ax.streamFfVelHz * effAgeS;
                        vFfEff = ax.streamFfVelHz * velScale;
                    }

                    ax.limitHit = false;
                    if (ax.limits.enabled)
                    {
                        const float lo = static_cast<float>(ax.limits.minSteps);
                        const float hi = static_cast<float>(ax.limits.maxSteps);
                        if (xRef < lo) { xRef = lo; ax.limitHit = true; }
                        else if (xRef > hi) { xRef = hi; ax.limitHit = true; }
                    }

                    const float err = xRef - static_cast<float>(pos);
                    const float absErr = fabsf(err);
                    const float kp = (ax.streamKp > 0.0f) ? ax.streamKp : static_cast<float>(ROS_TRACKING_KP);
                    const float aBrake = 0.80f * aEff;
                    const float vLin = vFfEff + kp * err;
                    float vDesired = vFfEff;

                    if (err > 0.0f)
                    {
                        const float vBase = fmaxf(0.0f, vFfEff);
                        float vEnv = sqrtf(vBase * vBase + 2.0f * aBrake * err);
                        if (ax.streamFfVelHz > 0.0f && ax.streamAccHz < -50.0f)
                        {
                            const float dRef = (vBase * vBase) / (2.0f * fabsf(ax.streamAccHz));
                            vEnv = fminf(vEnv, sqrtf(2.0f * aBrake * fmaxf(0.0f, err + dRef)));
                        }
                        vDesired = fminf(vLin, vEnv);
                    }
                    else if (err < 0.0f)
                    {
                        const float vBase = fminf(0.0f, vFfEff);
                        float vEnv = -sqrtf(vBase * vBase + 2.0f * aBrake * (-err));
                        if (ax.streamFfVelHz < 0.0f && ax.streamAccHz > 50.0f)
                        {
                            const float dRef = (vBase * vBase) / (2.0f * fabsf(ax.streamAccHz));
                            vEnv = fmaxf(vEnv, -sqrtf(2.0f * aBrake * fmaxf(0.0f, (-err) + dRef)));
                        }
                        vDesired = fmaxf(vLin, vEnv);
                    }

                    const bool stationary = (fabsf(ax.streamFfVelHz) < 5.0f);
                    if (stationary)
                    {
                        const float vStop = sqrtf(2.0f * aBrake * absErr);
                        if (err > 0.0f) vDesired = fminf(vDesired, vStop);
                        else if (err < 0.0f) vDesired = fmaxf(vDesired, -vStop);
                        else vDesired = 0.0f;
                    }

                    vDesired = clampf(vDesired, -maxSpd, maxSpd);
                    const float dv = clampf(vDesired - ax.currentVelHz, -aEff * dt, aEff * dt);
                    ax.currentVelHz += dv;

                    // Soft deadbeat landing when target is stationary and speed is low (never hard-clamp at high speed).
                    if (stationary && fabsf(ax.currentVelHz) <= 250.0f)
                    {
                        stopAtTarget = true;
                        stopTargetSteps = ax.streamTargetSteps;
                        if (absErr < 0.5f && fabsf(ax.currentVelHz) <= aEff * dt * 2.0f)
                        {
                            ax.currentVelHz = 0.0f;
                        }
                    }
                    else if (ax.limits.enabled)
                    {
                        stopAtTarget = true;
                        stopTargetSteps = (ax.currentVelHz > 0.0f) ? ax.limits.maxSteps : ax.limits.minSteps;
                    }
                }

                ax.running = (fabsf(ax.currentVelHz) > 0.5f);
            }
            else if (ax.mode == AXIS_POSITION)
            {
                const int32_t errSteps = ax.targetSteps - pos;
                if (errSteps == 0)
                {
                    ax.currentVelHz = 0.0f;
                    ax.running = false;
                    ax.mode = AXIS_IDLE;
                    stopAtTarget = true;
                    stopTargetSteps = ax.targetSteps;
                }
                else
                {
                    const float absErr = static_cast<float>(abs(errSteps));
                    const float vBrake = sqrtf(2.0f * 0.85f * maxAcc * absErr);
                    const float vMag = clampf(vBrake, kMinPosModeSpeedHz, maxSpd);
                    const float vDesired = (errSteps > 0) ? vMag : -vMag;
                    const float dv = clampf(vDesired - ax.currentVelHz, -maxAcc * dt, maxAcc * dt);
                    ax.currentVelHz += dv;
                    if (fabsf(ax.currentVelHz) < kMinPosModeSpeedHz)
                    {
                        ax.currentVelHz = (errSteps > 0) ? kMinPosModeSpeedHz : -kMinPosModeSpeedHz;
                    }
                    stopAtTarget = true;
                    stopTargetSteps = ax.targetSteps;
                    ax.running = true;
                }
            }
            else
            {
                // AXIS_IDLE: smoothly decelerate if any residual velocity remains.
                if (fabsf(ax.currentVelHz) > 0.5f)
                {
                    const float dv = clampf(-ax.currentVelHz, -maxAcc * dt, maxAcc * dt);
                    ax.currentVelHz += dv;
                    if (fabsf(ax.currentVelHz) < 5.0f) ax.currentVelHz = 0.0f;
                }
                else
                {
                    ax.currentVelHz = 0.0f;
                }
                ax.running = (fabsf(ax.currentVelHz) > 0.5f);
            }

            // Push new frequency & direction to 100 kHz DDS ISR.
            const float absVel = fabsf(ax.currentVelHz);
            int8_t dir = 0;
            uint32_t inc = 0U;
            if (absVel >= 0.5f)
            {
                dir = (ax.currentVelHz > 0.0f) ? 1 : -1;
                const double rawInc = static_cast<double>(absVel) * static_cast<double>(kPhaseScale);
                inc = (rawInc >= 2147483648.0) ? 2147483648U : static_cast<uint32_t>(llround(rawInc));
            }

            portENTER_CRITICAL(&s_isrMux);
            s_isrAxes[i].cmdDir = dir;
            s_isrAxes[i].cmdPhaseInc = inc;
            s_isrAxes[i].stopAtTarget = stopAtTarget;
            s_isrAxes[i].stopTargetSteps = stopTargetSteps;
            portEXIT_CRITICAL(&s_isrMux);
        }

        // Update atomic state snapshot for Core 0 CommsTask & CLI.
        portENTER_CRITICAL(&s_stateMux);
        for (uint8_t i = 0; i < STEPPER_MAX_COUNT; ++i)
        {
            s_stateSnapshot.positionSteps[i] = isrPos[i];
            s_stateSnapshot.velocityStepsPerSec[i] = s_motionAxes[i].currentVelHz;
            s_stateSnapshot.positionValid[i] = s_motionAxes[i].positionValid;
            s_stateSnapshot.running[i] = s_motionAxes[i].running;
            s_stateSnapshot.limitHit[i] = s_motionAxes[i].limitHit;
        }
        portEXIT_CRITICAL(&s_stateMux);

        unlockMotion();

        const uint32_t execUs = static_cast<uint32_t>(esp_timer_get_time() - tickStartUs);
        s_diagStats.motionTicks++;
        if (execUs > s_diagStats.maxMotionUs)
        {
            s_diagStats.maxMotionUs = execUs;
        }
    }
}

} // namespace

StepperResult Stepper_Init(void)
{
    if (s_initialized)
    {
        return STEPPER_ERR_ALREADY_INITIALIZED;
    }

    if (s_motionMutex == nullptr)
    {
        s_motionMutex = xSemaphoreCreateMutex();
        if (s_motionMutex == nullptr)
        {
            return STEPPER_ERR_HARDWARE;
        }
    }

    memset(s_isrAxes, 0, sizeof(s_isrAxes));
    memset(s_motionAxes, 0, sizeof(s_motionAxes));
    memset(&s_pendingStreamCmd, 0, sizeof(s_pendingStreamCmd));
    memset(&s_stateSnapshot, 0, sizeof(s_stateSnapshot));
    memset(&s_diagStats, 0, sizeof(s_diagStats));

    s_diagStats.isrRateHz = STEP_ISR_RATE_HZ;
    for (uint8_t i = 0; i < STEPPER_MAX_COUNT; ++i)
    {
        s_isrAxes[i].stopAtTarget = false;
        s_isrAxes[i].stopTargetSteps = 0;
        s_isrAxes[i].dirHighCountsUp = true;
        s_isrAxes[i].dirSetupTargetTicks = STEP_DIR_SETUP_TICKS;
        s_motionAxes[i].motion.speedHz = 4000U;
        s_motionAxes[i].motion.accelerationSteps = 8000U;
        s_motionAxes[i].streamAccelMult = ROS_STREAM_ACCEL_MULT;
    }

    s_initialized = true;
    return STEPPER_OK;
}

StepperResult Stepper_Attach(uint8_t id, const StepperPins *pins)
{
    if (!s_initialized) return STEPPER_ERR_NOT_INITIALIZED;
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx)) return STEPPER_ERR_ID;
    if (pins == nullptr || pins->stepPin == pins->dirPin)
    {
        return STEPPER_ERR_INVALID_PARAM;
    }

    gpio_config_t ioConf = {};
    ioConf.pin_bit_mask = (1ULL << pins->stepPin) | (1ULL << pins->dirPin);
    ioConf.mode = GPIO_MODE_OUTPUT;
    ioConf.pull_up_en = GPIO_PULLUP_DISABLE;
    ioConf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    ioConf.intr_type = GPIO_INTR_DISABLE;
    if (gpio_config(&ioConf) != ESP_OK)
    {
        return STEPPER_ERR_HARDWARE;
    }

    gpio_set_level(static_cast<gpio_num_t>(pins->stepPin), 0);
    gpio_set_level(static_cast<gpio_num_t>(pins->dirPin), 0);

    uint8_t setupTicks = static_cast<uint8_t>((pins->dirDelayUs + 9U) / 10U);
    if (setupTicks < STEP_DIR_SETUP_TICKS) setupTicks = STEP_DIR_SETUP_TICKS;

    portENTER_CRITICAL(&s_isrMux);
    IsrAxisState &ax = s_isrAxes[idx];
    ax.attached = true;
    ax.dirHighCountsUp = pins->dirPinHighCountsUp;
    ax.bank1Step = (pins->stepPin >= 32);
    ax.bank1Dir = (pins->dirPin >= 32);
    ax.stepMask = 1UL << (ax.bank1Step ? (pins->stepPin - 32U) : pins->stepPin);
    ax.dirMask = 1UL << (ax.bank1Dir ? (pins->dirPin - 32U) : pins->dirPin);
    ax.dirSetupTargetTicks = setupTicks;
    ax.hwDir = 0;
    ax.cmdDir = 0;
    ax.cmdPhaseInc = 0U;
    ax.posSteps = 0;
    ax.stopAtTarget = false;
    ax.stopTargetSteps = 0;
    portEXIT_CRITICAL(&s_isrMux);

    lockMotion();
    s_motionAxes[idx].attached = true;
    s_motionAxes[idx].positionValid = false;
    s_motionAxes[idx].mode = AXIS_IDLE;
    unlockMotion();
    return STEPPER_OK;
}

bool Stepper_IsAttached(uint8_t id)
{
    uint8_t idx = 0U;
    if (!s_initialized || !idToIndex(id, &idx)) return false;
    return s_motionAxes[idx].attached;
}

bool Stepper_StartRealTimeEngine(void)
{
    if (!s_initialized) return false;
    if (s_engineStarted) return true;

    BaseType_t ok = xTaskCreatePinnedToCore(
        Stepper_MotionTask,
        "MotionTask",
        4096,
        nullptr,
        configMAX_PRIORITIES - 2,
        &s_motionTaskHandle,
        1);
    if (ok != pdPASS)
    {
        return false;
    }

    // 80 MHz APB / 8 divider = 10 MHz (0.1 us/tick); alarm at 100 ticks = 10 us (100 kHz).
    timer_config_t cfg = {};
    cfg.divider = 8;
    cfg.counter_dir = TIMER_COUNT_UP;
    cfg.counter_en = TIMER_PAUSE;
    cfg.alarm_en = TIMER_ALARM_EN;
    cfg.auto_reload = TIMER_AUTORELOAD_EN;
    if (timer_init(TIMER_GROUP_0, TIMER_0, &cfg) != ESP_OK) return false;
    if (timer_set_counter_value(TIMER_GROUP_0, TIMER_0, 0ULL) != ESP_OK) return false;
    if (timer_set_alarm_value(TIMER_GROUP_0, TIMER_0, 10000000ULL / STEP_ISR_RATE_HZ) != ESP_OK) return false;
    if (timer_enable_intr(TIMER_GROUP_0, TIMER_0) != ESP_OK) return false;
    if (timer_isr_callback_add(TIMER_GROUP_0, TIMER_0, Stepper_TimerIsr, nullptr, ESP_INTR_FLAG_IRAM) != ESP_OK)
    {
        return false;
    }
    if (timer_start(TIMER_GROUP_0, TIMER_0) != ESP_OK) return false;

    s_engineStarted = true;
    return true;
}

StepperResult Stepper_SetDirectionInverted(uint8_t id, bool inverted)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;
    portENTER_CRITICAL(&s_isrMux);
    s_isrAxes[idx].dirInverted = inverted;
    s_isrAxes[idx].hwDir = 0;
    portEXIT_CRITICAL(&s_isrMux);
    return STEPPER_OK;
}

StepperResult Stepper_SetLimits(uint8_t id, const StepperLimits *limits)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;
    if (limits == nullptr) return STEPPER_ERR_INVALID_PARAM;
    if (limits->enabled && limits->minSteps > limits->maxSteps) return STEPPER_ERR_INVALID_PARAM;

    lockMotion();
    s_motionAxes[idx].limits = *limits;
    unlockMotion();
    return STEPPER_OK;
}

StepperResult Stepper_SetMotionConfig(uint8_t id, const StepperMotionConfig *config)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;
    if (config == nullptr || config->speedHz == 0U || config->accelerationSteps == 0U)
    {
        return STEPPER_ERR_INVALID_PARAM;
    }

    lockMotion();
    s_motionAxes[idx].motion = *config;
    unlockMotion();
    return STEPPER_OK;
}

StepperResult Stepper_GetMotionConfig(uint8_t id, StepperMotionConfig *config)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;
    if (config == nullptr) return STEPPER_ERR_INVALID_PARAM;

    lockMotion();
    *config = s_motionAxes[idx].motion;
    unlockMotion();
    return STEPPER_OK;
}

StepperResult Stepper_SetZero(uint8_t id)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;
    if (Stepper_IsRunning(id)) return STEPPER_ERR_BUSY;

    lockMotion();

    portENTER_CRITICAL(&s_isrMux);
    s_isrAxes[idx].posSteps = 0;
    s_isrAxes[idx].phaseAcc = 0U;
    s_isrAxes[idx].cmdDir = 0;
    s_isrAxes[idx].cmdPhaseInc = 0U;
    s_isrAxes[idx].stopAtTarget = false;
    s_isrAxes[idx].stopTargetSteps = 0;
    portEXIT_CRITICAL(&s_isrMux);

    s_motionAxes[idx].targetSteps = 0;
    s_motionAxes[idx].streamTargetSteps = 0;
    s_motionAxes[idx].streamFfVelHz = 0.0f;
    s_motionAxes[idx].streamAccHz = 0.0f;
    s_motionAxes[idx].hasStreamRx = false;
    s_motionAxes[idx].currentVelHz = 0.0f;
    s_motionAxes[idx].positionValid = true;
    s_motionAxes[idx].mode = AXIS_IDLE;

    portENTER_CRITICAL(&s_stateMux);
    s_stateSnapshot.positionSteps[idx] = 0;
    s_stateSnapshot.velocityStepsPerSec[idx] = 0.0f;
    s_stateSnapshot.positionValid[idx] = true;
    s_stateSnapshot.running[idx] = false;
    portEXIT_CRITICAL(&s_stateMux);

    unlockMotion();
    return STEPPER_OK;
}

StepperResult Stepper_InvalidatePosition(uint8_t id)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;

    lockMotion();
    s_motionAxes[idx].positionValid = false;
    portENTER_CRITICAL(&s_stateMux);
    s_stateSnapshot.positionValid[idx] = false;
    portEXIT_CRITICAL(&s_stateMux);
    unlockMotion();
    return STEPPER_OK;
}

bool Stepper_IsPositionValid(uint8_t id)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return false;
    bool valid = false;
    portENTER_CRITICAL(&s_stateMux);
    valid = s_stateSnapshot.positionValid[idx];
    portEXIT_CRITICAL(&s_stateMux);
    return valid;
}

StepperResult Stepper_GetPositionSteps(uint8_t id, int32_t *steps)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;
    if (steps == nullptr) return STEPPER_ERR_INVALID_PARAM;
    portENTER_CRITICAL(&s_stateMux);
    *steps = s_stateSnapshot.positionSteps[idx];
    portEXIT_CRITICAL(&s_stateMux);
    return STEPPER_OK;
}

StepperResult Stepper_GetVelocityStepsPerSec(uint8_t id, float *velStepsPerSec)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;
    if (velStepsPerSec == nullptr) return STEPPER_ERR_INVALID_PARAM;
    portENTER_CRITICAL(&s_stateMux);
    *velStepsPerSec = s_stateSnapshot.velocityStepsPerSec[idx];
    portEXIT_CRITICAL(&s_stateMux);
    return STEPPER_OK;
}

StepperResult Stepper_CheckMoveToSteps(uint8_t id, int32_t targetSteps)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;
    if (!Stepper_IsPositionValid(id)) return STEPPER_ERR_POSITION_UNKNOWN;
    if (Stepper_IsRunning(id)) return STEPPER_ERR_BUSY;
    const StepperLimits &lim = s_motionAxes[idx].limits;
    if (lim.enabled && (targetSteps < lim.minSteps || targetSteps > lim.maxSteps))
    {
        return STEPPER_ERR_OUT_OF_RANGE;
    }
    return STEPPER_OK;
}

StepperResult Stepper_MoveToSteps(uint8_t id, int32_t targetSteps)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx)) return STEPPER_ERR_ID;
    StepperResult chk = Stepper_CheckMoveToSteps(id, targetSteps);
    if (chk != STEPPER_OK) return chk;
    if (s_estopActive) return STEPPER_ERR_BUSY;

    int32_t curPos = 0;
    portENTER_CRITICAL(&s_stateMux);
    curPos = s_stateSnapshot.positionSteps[idx];
    portEXIT_CRITICAL(&s_stateMux);

    lockMotion();
    s_motionAxes[idx].targetSteps = targetSteps;
    s_motionAxes[idx].mode = AXIS_POSITION;
    s_motionAxes[idx].running = (targetSteps != curPos);
    unlockMotion();

    portENTER_CRITICAL(&s_stateMux);
    s_stateSnapshot.running[idx] = (targetSteps != curPos);
    portEXIT_CRITICAL(&s_stateMux);
    return STEPPER_OK;
}

StepperResult Stepper_Stop(uint8_t id, bool hardStop)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;

    lockMotion();
    s_motionAxes[idx].mode = AXIS_IDLE;
    s_motionAxes[idx].streamAccHz = 0.0f;
    s_motionAxes[idx].hasStreamRx = false;
    if (hardStop)
    {
        s_motionAxes[idx].currentVelHz = 0.0f;
        s_motionAxes[idx].running = false;
        portENTER_CRITICAL(&s_isrMux);
        s_isrAxes[idx].cmdDir = 0;
        s_isrAxes[idx].cmdPhaseInc = 0U;
        s_isrAxes[idx].stopAtTarget = false;
        s_isrAxes[idx].stopTargetSteps = 0;
        portEXIT_CRITICAL(&s_isrMux);

        portENTER_CRITICAL(&s_stateMux);
        s_stateSnapshot.velocityStepsPerSec[idx] = 0.0f;
        s_stateSnapshot.running[idx] = false;
        portEXIT_CRITICAL(&s_stateMux);
    }
    unlockMotion();
    return STEPPER_OK;
}

bool Stepper_IsRunning(uint8_t id)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return false;
    bool run = false;
    portENTER_CRITICAL(&s_stateMux);
    run = s_stateSnapshot.running[idx];
    portEXIT_CRITICAL(&s_stateMux);
    return run;
}

StepperResult Stepper_ConfigureStreaming(uint8_t id, bool enable, float accelMultiplier)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;

    int32_t pos = 0;
    Stepper_GetPositionSteps(id, &pos);

    lockMotion();
    s_motionAxes[idx].streamAccelMult = (accelMultiplier >= 1.0f) ? accelMultiplier : 1.0f;
    s_motionAxes[idx].streamEnabled = enable;
    s_motionAxes[idx].streamAccHz = 0.0f;
    s_motionAxes[idx].hasStreamRx = false;
    if (enable)
    {
        s_motionAxes[idx].streamTargetSteps = pos;
        s_motionAxes[idx].streamFfVelHz = 0.0f;
        s_motionAxes[idx].streamKp = static_cast<float>(ROS_TRACKING_KP);
        s_motionAxes[idx].streamRxTimeUs = esp_timer_get_time();
        s_motionAxes[idx].mode = AXIS_STREAM;
    }
    else
    {
        s_motionAxes[idx].mode = AXIS_IDLE;
    }
    unlockMotion();
    return STEPPER_OK;
}

StepperResult Stepper_StreamTrack(uint8_t id, int32_t targetSteps, float ffVelStepsPerSec,
                                  float kp, bool *limitHit)
{
    uint8_t idx = 0U;
    if (!idToIndex(id, &idx) || !Stepper_IsAttached(id)) return STEPPER_ERR_NOT_ATTACHED;
    if (!Stepper_IsPositionValid(id)) return STEPPER_ERR_POSITION_UNKNOWN;
    if (s_estopActive) return STEPPER_ERR_BUSY;

    lockMotion();
    const StepperLimits &lim = s_motionAxes[idx].limits;
    int32_t clamped = targetSteps;
    bool hit = false;
    if (lim.enabled)
    {
        if (clamped < lim.minSteps) { clamped = lim.minSteps; hit = true; }
        else if (clamped > lim.maxSteps) { clamped = lim.maxSteps; hit = true; }
    }
    if (limitHit != nullptr) *limitHit = hit;

    s_motionAxes[idx].streamTargetSteps = clamped;
    s_motionAxes[idx].streamFfVelHz = ffVelStepsPerSec;
    s_motionAxes[idx].streamKp = (kp > 0.0f) ? kp : static_cast<float>(ROS_TRACKING_KP);
    s_motionAxes[idx].streamRxTimeUs = esp_timer_get_time();
    s_motionAxes[idx].mode = AXIS_STREAM;
    unlockMotion();
    return STEPPER_OK;
}

StepperResult Stepper_SubmitStreamCommand(const StepperStreamCommand *cmd)
{
    if (!s_initialized || cmd == nullptr) return STEPPER_ERR_INVALID_PARAM;
    portENTER_CRITICAL(&s_cmdMux);
    s_pendingStreamCmd = *cmd;
    s_hasPendingStreamCmd = true;
    portEXIT_CRITICAL(&s_cmdMux);
    return STEPPER_OK;
}

void Stepper_GetStateSnapshot(StepperStateSnapshot *out)
{
    if (out == nullptr) return;
    portENTER_CRITICAL(&s_stateMux);
    *out = s_stateSnapshot;
    portEXIT_CRITICAL(&s_stateMux);
}

void Stepper_SetEstop(bool active)
{
    s_estopActive = active;
    if (active)
    {
        portENTER_CRITICAL(&s_isrMux);
        for (uint8_t i = 0; i < STEPPER_MAX_COUNT; ++i)
        {
            s_isrAxes[i].cmdDir = 0;
            s_isrAxes[i].cmdPhaseInc = 0U;
            s_isrAxes[i].stopAtTarget = false;
            s_isrAxes[i].stopTargetSteps = 0;
        }
        portEXIT_CRITICAL(&s_isrMux);
    }
}

bool Stepper_IsEstop(void)
{
    return s_estopActive;
}

void Stepper_GetDiagnostics(StepperDiagStats *out)
{
    if (out == nullptr) return;
    *out = s_diagStats;
    out->isrCount = s_isrCount;
    out->maxIsrCycles = s_maxIsrCycles;
}
