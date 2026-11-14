/**
 * @file atlas_application.h
 * @brief Read-only access to the estimator that AtlasRtos_ApplicationStep() feeds.
 *
 * Major functions:
 * - AtlasApplication_GetEstimator(): const pointer, valid only from the control-hook task.
 *
 * NOT FLIGHT-QUALIFIED. Commands no outputs.
 */
#ifndef ATLAS_APPLICATION_H
#define ATLAS_APPLICATION_H
#include "atlas_estimator.h"

/**
 * @brief Report the estimator for read-only use from the same task as the hook.
 * @return Pointer to the single estimator instance, or NULL before the first hook call.
 * @note Not thread-safe: call only from AtlasRtos_ApplicationStep() context. A cross-task
 *       publication path is separate, not yet written work.
 */
const AtlasEstimator *AtlasApplication_GetEstimator(void);
#endif
