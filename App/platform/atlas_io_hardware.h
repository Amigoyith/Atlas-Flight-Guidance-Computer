/**
 * @file atlas_io_hardware.h
 * @brief Peripheral handles transferred to the electrical-output owner (atlas_io).
 *
 * Separate from atlas_io.h so the board description can hold these handles without
 * depending on the output owner's API.
 *
 * Major functions: none (types only).
 */
#ifndef ATLAS_IO_HARDWARE_H
#define ATLAS_IO_HARDWARE_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Exclusively transferred peripheral handles; TIM2 remains shared by GNSS/BNO. */
typedef struct
{
    ADC_HandleTypeDef *adc_external, *adc_internal;
    /* Handle names follow schematic nets; API channel numbers follow PCB labels. */
    TIM_HandleTypeDef *pwm_1_to_4, *pwm_5_to_8, *pyro_timer;
    DMA_HandleTypeDef *pyro_dma;
} AtlasIoHardware;

#ifdef __cplusplus
}
#endif

#endif /* ATLAS_IO_HARDWARE_H */
