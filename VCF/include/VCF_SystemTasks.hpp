#ifndef VCF_SYSTEMTASKS
#define VCF_SYSTEMTASKS

#include "VCF_Constants.hpp"

/* External Includes */
#include <ht_task.hpp>

/* Local Interface Includes */
#include "ACUInterface.hpp"
#include "ADCInterface.hpp"
#include "DashboardInterface.hpp"
#include "NeopixelInterface.hpp"
#include "OrbisInterface.hpp"
#include "VCFCANInterfaceImpl.hpp"
#include "VCRInterface.hpp"

/* Local System Includes */
#include "BuzzerController.hpp"
#include "MCP23017Interface.hpp"
#include "NeopixelController.hpp"
#include "PedalsSystem.hpp"
#include "SteeringSystem.hpp"

/* Shared Interface Includes */
#include "TeensyEEPROMInterface.hpp"

extern etl::delegate<void(uint16_t, uint32_t)> setPixelColor;
extern etl::delegate<void(uint8_t)> setBrightness;
extern etl::delegate<void()> show;
extern etl::delegate<bool()> arePedalsCalibrating;

/**
 * @brief Creates every system singleton.
 */
void initializeAllSystems();

/**
 * @brief Evaluates the pedals. Reads the accel (APPS 1/2), brake load cell and brake high values from ADCInterface,
 *        stores them for calibration, and runs evaluatePedals().
 */
::HT_TASK::TaskResponse samplePedalsTask(const unsigned long& sys_micros, const HT_TASK::TaskInfo& task_info);

/**
 * @brief Tracks and applies pedal calibration. Always updates the observed min/max of each pedal sensor.
 */
::HT_TASK::TaskResponse updatePedalsCalibrationTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Evaluates the steering system. Runs evaluateSteering() with the analog steering sensor and the
 *        last Orbis (digital) reading.
 */
::HT_TASK::TaskResponse evaluateSteeringTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& task_info);

/**
 * @brief Tracks and applies steering calibration. Always updates the observed min/max of both steering sensors.
 */
::HT_TASK::TaskResponse updateSteeringCalibrationTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Updates the dashboard neopixels from the pedals data and the car state.
 */
::HT_TASK::TaskResponse updateNeopixelsTask(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Init function of the buzzer task. Sets the buzzer control pin as an output.
 */
::HT_TASK::TaskResponse init_buzzer_control_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

/**
 * @brief Drives the buzzer. The buzzer is on for a fixed period after VCR requests it (DASHBOARD_BUZZER_CONTROL's
 *        buzzer flag); this task writes the buzzer pin from BuzzerController::isBuzzerActive().
 */
::HT_TASK::TaskResponse run_buzzer_control_task(const unsigned long& sysMicros, const HT_TASK::TaskInfo& taskInfo);

#endif
