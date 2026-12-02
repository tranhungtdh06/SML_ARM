#include "robot.h"
#include "robot_config.h"
#include "ros_bridge.h"
#include "tool.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void setup(void)
{
    Tool_Init(ROS_SERIAL_BAUD_RATE);
    if (!RosBridge_Init())
    {
        return;
    }

    RobotResult result = Robot_Init();
    if (result != ROBOT_OK)
    {
        RosBridge_Printf("[ERROR] ROBOT_INIT %d J%u\n",
                         static_cast<int>(result),
                         Robot_GetInitFailedJoint());
    }
    else if (!Robot_StartRealTimeEngine())
    {
        RosBridge_Println("[ERROR] RT_ENGINE_START");
    }
    else
    {
        RosBridge_Println("[OK] SML_ARM_READY");
    }
}

void loop(void)
{
    // Core-0 CommsTask (UART0) and Core-1 MotionTask (1 kHz) + 100 kHz DDS ISR
    // run independently; Arduino loop task is no longer needed.
    vTaskDelete(nullptr);
}
