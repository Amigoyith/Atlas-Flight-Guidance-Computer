/**
 * @file atlas_rtos.h
 * @brief Static FreeRTOS start-up and task supervision for Atlas. Application code
 *        includes atlas_sensor_api.h (snapshot, streams, commands) instead.
 *
 * Major functions:
 * - AtlasRtos_Start(): creates all static RTOS objects and transfers control to the scheduler.
 * - AtlasRtos_IsRunning(): reports whether the scheduler started.
 * - AtlasRtos_InhibitOutputs(): permanently inhibits outputs for this boot (fault paths).
 * - AtlasRtos_AssertFailed(): configASSERT target; waits for the watchdog reset.
 * Snapshot, sample streams, commands and health are declared in atlas_sensor_api.h.
 */

#ifndef ATLAS_RTOS_H
#define ATLAS_RTOS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "main.h"
#include "atlas_sensor_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Board description owned by the I/O task (full definition in atlas_board.h). */
typedef struct AtlasBoard AtlasBoard;

/**
 * @brief Create all static RTOS resources and start preemptive scheduling.
 * @param board Fully initialized Atlas board; becomes exclusively owned by the I/O task.
 * @param watchdog Initialized independent watchdog refreshed only by the supervisor.
 * @param startup_status Aggregate result returned by AtlasBoard_Init().
 * @return ATLAS_ERROR_* only if validation/object creation fails or the scheduler returns.
 * @note This function does not return during healthy operation.
 */
AtlasStatus AtlasRtos_Start(AtlasBoard *board,
                            IWDG_HandleTypeDef *watchdog,
                            AtlasStatus startup_status);

/**
 * @brief Report whether the Atlas scheduler is currently running.
 * @return true only after successful object creation and scheduler startup.
 */
bool AtlasRtos_IsRunning(void);

/** @brief Permanently inhibit outputs for this boot, from task or fault context. */
void AtlasRtos_InhibitOutputs(void);

/**
 * @brief Record an RTOS assertion and wait for the independent watchdog reset.
 * @param file Static source-file string supplied by configASSERT.
 * @param line Source line supplied by configASSERT.
 * @note This terminal function disables interrupts and does not return.
 */
void AtlasRtos_AssertFailed(const char *file, uint32_t line);

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_RTOS_H */
