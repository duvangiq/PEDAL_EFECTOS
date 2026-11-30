/*
 * oled_ssd1306.h
 *
 * Driver ligero I2C para pantalla OLED SSD1306 128x64 (I2C1: PB6=SCL, PB7=SDA)
 * Muestra el efecto activo, estado de True Bypass, potenciómetros y ángulo MPU-6050.
 */

#ifndef INC_OLED_SSD1306_H_
#define INC_OLED_SSD1306_H_

#include "main.h"
#include "dsp_effects.h"
#include "tuner.h"
#include <stdint.h>

#define SSD1306_I2C_ADDR  (0x3CU << 1)

uint8_t OLED_Init(I2C_HandleTypeDef *hi2c);
void OLED_UpdatePedalUI(I2C_HandleTypeDef *hi2c, const DSP_Engine_t *dsp, float pitch_deg, uint8_t mpu_online);
void OLED_UpdateTunerUI(I2C_HandleTypeDef *hi2c, const Tuner_State_t *tuner);

#endif /* INC_OLED_SSD1306_H_ */
