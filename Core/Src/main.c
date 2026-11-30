/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "string.h"
#include "stdlib.h"
#include "math.h"
#include "uart.h"
#include "MPU6050.h"
#include "dsp_effects.h"
#include "oled_ssd1306.h"
#include "tuner.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define STREAM_PACKET_SIZE 529U
#define STREAM_ADC_OFFSET 5U
#define STREAM_SENSOR_OFFSET 517U
#define STREAM_CRC_OFFSET 527U
#define AUDIO_BUF_SIZE 512U

// Pines de la PCB del Pedal Multiefectos
#define FS_NEXT_PORT       GPIOC
#define FS_NEXT_PIN        GPIO_PIN_4
#define FS_PREV_PORT       GPIOC
#define FS_PREV_PIN        GPIO_PIN_5
#define FS_BYPASS_PORT     GPIOB
#define FS_BYPASS_PIN      GPIO_PIN_0
#define RELAY_CTRL_PORT    GPIOB
#define RELAY_CTRL_PIN     GPIO_PIN_1
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_NodeTypeDef Node_GPDMA1_Channel0;
DMA_QListTypeDef List_GPDMA1_Channel0;
DMA_HandleTypeDef handle_GPDMA1_Channel0;

DAC_HandleTypeDef hdac1;

DMA_NodeTypeDef Node_GPDMA1_Channel1;
DMA_QListTypeDef List_GPDMA1_Channel1;
DMA_HandleTypeDef handle_GPDMA1_Channel1;
DMA_QListTypeDef pQueueLinkList;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
// Estado de periféricos de control (Potenciómetros en ADC2 y Pantalla OLED en I2C1)
uint8_t adc2_pots_ok = 0;
uint8_t oled_ok = 0;
volatile uint8_t ui_dirty = 1;
volatile uint8_t test_tone_mode = 0;
volatile uint32_t test_tone_phase = 0;
volatile uint32_t test_tone_env = 0;
volatile uint16_t audio_sample_idx = 0;
volatile uint8_t audio_half_ready = 0;
volatile uint8_t audio_full_ready = 0;
volatile uint16_t audio_env_peak = 0;
volatile uint16_t audio_out_peak = 0;

// Buffer circular de audio para ADC1 (entrada) y DAC1 (salida física) a 44.1 kHz
uint16_t adc_buf[AUDIO_BUF_SIZE];
uint16_t dac_buf[AUDIO_BUF_SIZE];

static uint8_t stream_packet[2][STREAM_PACKET_SIZE];
static uint16_t stream_sequence = 0;
volatile uint32_t audio_half_events = 0;
volatile uint32_t audio_full_events = 0;
volatile uint32_t uart_tx_errors = 0;

float inclinacion_roll = 0.0f;
float inclinacion_pitch = 0.0f;
uint8_t mpu_ok = 0;
uint8_t mpu_addr = 0;
uint8_t rx_cmd_byte = 0;
static uint16_t last_i2c_status = 0;
uint8_t last_scanned_i2c_addr = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_GPDMA1_Init(void);
static void MX_ICACHE_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM6_Init(void);
static void MX_DAC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void MPU6050_ResetBus(void);
static uint8_t MPU6050_Buscar(void);
static void Pedal_TryInitMPU(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Pedal_AudioSampleISR(void)
{
  // 1. Leer muestra terminada del ADC1 (PA0 = GUITAR_IN) y disparar la siguiente conversión a 44.1 kHz
  uint16_t in_sample = 2048U;
  if ((ADC1->ISR & ADC_ISR_EOC) != 0U) {
    in_sample = (uint16_t)(ADC1->DR & 0x0FFFU);
  }
  SET_BIT(ADC1->CR, ADC_CR_ADSTART);

  // 2. Procesar muestra en tiempo real por el motor DSP (Clean, Overdrive, Distortion, Tremolo, Delay)
  uint16_t out_sample = 2048U;
  DSP_ProcessBlock(&in_sample, &out_sample, 1U);

  // 3. Escribir directamente al DAC1 Canal 1 (PA4 = AUDIO_OUT)
  DAC1->DHR12R1 = (uint32_t)(out_sample & 0x0FFFU);

  // 4. Detector de envolvente de entrada (guitarra) y salida (con colas de Delay/Tremolo)
  uint16_t amp_in = (in_sample > 2048U) ? (in_sample - 2048U) : (2048U - in_sample);
  if (amp_in > audio_env_peak) {
    audio_env_peak = amp_in;
  }
  uint16_t amp_out = (out_sample > 2048U) ? (out_sample - 2048U) : (2048U - out_sample);
  if (amp_out > audio_out_peak) {
    audio_out_peak = amp_out;
  }

  // 5. Guardar en buffers para telemetría Serial/Bluetooth
  uint16_t idx = audio_sample_idx;
  adc_buf[idx] = in_sample;
  dac_buf[idx] = out_sample;
  idx++;
  if (idx == 256U) {
    audio_half_events++;
    audio_half_ready = 1U;
  } else if (idx >= AUDIO_BUF_SIZE) {
    idx = 0U;
    audio_full_events++;
    audio_full_ready = 1U;
  }
  audio_sample_idx = idx;
}

static inline void Pedal_WS2812_SendByte(uint8_t byte)
{
  for (int8_t bit = 7; bit >= 0; bit--) {
    uint32_t t0 = DWT->CYCCNT;
    GPIOA->BSRR = GPIO_PIN_8;
    if (byte & (1U << bit)) {
      while ((DWT->CYCCNT - t0) < 195U) {}
      GPIOA->BSRR = ((uint32_t)GPIO_PIN_8 << 16U);
      while ((DWT->CYCCNT - t0) < 312U) {}
    } else {
      while ((DWT->CYCCNT - t0) < 95U) {}
      GPIOA->BSRR = ((uint32_t)GPIO_PIN_8 << 16U);
      while ((DWT->CYCCNT - t0) < 312U) {}
    }
  }
}

#define WS2812_NUM_LEDS 60U

static void Pedal_WS2812_Update(uint8_t force_send)
{
  (void)force_send;
  static float smooth_in = 0.0f;
  static float smooth_out = 0.0f;
  static float delay_pipe[12] = {0};
  static float fire_heat[12] = {0};
  static float vu_peak_pos = 0.0f;
  static uint32_t anim_tick = 0;
  static uint8_t grb_buf[WS2812_NUM_LEDS][3];

  // Variables para la animación de REBOTE de luz en el Delay y CAOS en la Distorsión
  static float delay_bounce_pos = 0.0f;
  static float delay_bounce_vel = 1.0f;
  static float delay_bounce_energy = 0.0f;
  static uint32_t chaos_seed = 0x5A17C3D5;

  uint16_t raw_in = audio_env_peak;
  uint16_t raw_out = audio_out_peak;
  audio_env_peak = (raw_in * 3U) / 4U; // Retención suave para capturar transitorios de púa
  audio_out_peak = (raw_out * 3U) / 4U;

  // Umbral de detección ultra reactivo y de gran rango dinámico
  float target_in = (raw_in > 15U) ? ((float)(raw_in - 15U) * (1.0f / 260.0f)) : 0.0f;
  if (target_in > 1.0f) target_in = 1.0f;
  if (target_in > smooth_in) {
    smooth_in = 0.15f * smooth_in + 0.85f * target_in; // Explosión inmediata al ataque
  } else {
    smooth_in = 0.88f * smooth_in + 0.12f * target_in; // Caída musical prolongada
  }

  float target_out = (raw_out > 15U) ? ((float)(raw_out - 15U) * (1.0f / 260.0f)) : 0.0f;
  if (target_out > 1.0f) target_out = 1.0f;
  if (target_out > smooth_out) {
    smooth_out = 0.15f * smooth_out + 0.85f * target_out;
  } else {
    smooth_out = 0.88f * smooth_out + 0.12f * target_out;
  }

  anim_tick++;

  // 1. Dinámica de REBOTE físico de luz para el efecto Delay
  if (smooth_in > 0.15f && smooth_in > delay_bounce_energy) {
    delay_bounce_energy = smooth_in;
  }
  delay_bounce_pos += delay_bounce_vel * 0.95f; // Avance del cometa
  if (delay_bounce_pos >= 11.0f) {
    delay_bounce_pos = 11.0f;
    delay_bounce_vel = -1.0f; // ¡Rebota hacia el origen!
  } else if (delay_bounce_pos <= 0.0f) {
    delay_bounce_pos = 0.0f;
    delay_bounce_vel = 1.0f;  // ¡Rebota hacia el final!
  }
  delay_bounce_energy *= 0.965f; // Decaimiento suave del rebote al compás de los ecos

  // Avanzar registros de animación
  for (int k = 11; k >= 1; k--) {
    delay_pipe[k] = delay_pipe[k - 1] * 0.88f;
    float upward = (k >= 2) ? (0.55f * fire_heat[k - 1] + 0.35f * fire_heat[k - 2]) : fire_heat[k - 1];
    fire_heat[k] = upward * 0.82f;
  }
  delay_pipe[0] = smooth_out;
  fire_heat[0] = smooth_in;
  fire_heat[1] = 0.80f * smooth_in;

  float cur_vu_led = smooth_in * 11.0f;
  if (cur_vu_led >= vu_peak_pos) {
    vu_peak_pos = cur_vu_led;
  } else if (vu_peak_pos > 0.25f) {
    vu_peak_pos -= 0.35f;
  } else {
    vu_peak_pos = 0.0f;
  }

  uint8_t act = (uint8_t)dsp_engine.active_effect;
  if (act >= (uint8_t)EFFECT_COUNT) act = 0U;

  for (uint8_t i = 0; i < WS2812_NUM_LEDS; i++) {
    float r_f = 0.0f, g_f = 0.0f, b_f = 0.0f;
    uint8_t pos12 = i % 12U;

    if (tuner_state.active) {
      // Modo Afinador Cromático: Indicador visual estroboscópico de afinación en 12 LEDs
      if (!tuner_state.has_signal) {
        // En reposo: suave latido azul cósmico en el centro
        float d_center = fabsf((float)pos12 - 5.5f);
        if (d_center < 2.5f) {
          r_f = 0.0f; g_f = 6.0f; b_f = 18.0f;
        } else {
          r_f = 0.0f; g_f = 0.0f; b_f = 2.0f;
        }
      } else if (tuner_state.in_tune) {
        // ¡EN TONO! LEDs 5 y 6 brillan en VERDE ESMERALDA deslumbrante (±3 cents)
        if (pos12 == 5 || pos12 == 6) {
          r_f = 0.0f; g_f = 185.0f; b_f = 25.0f;
        } else if (pos12 == 4 || pos12 == 7) {
          r_f = 0.0f; g_f = 35.0f; b_f = 5.0f;
        } else {
          r_f = 0.0f; g_f = 0.0f; b_f = 0.0f;
        }
      } else {
        // Aguja visual según cents (-50 a +50 cents mapeado a LEDs 0..11)
        float target_pos = 5.5f + (tuner_state.cents * (5.5f / 50.0f));
        float d = fabsf((float)pos12 - target_pos);
        if (d < 1.8f) {
          float bright = (1.8f - d) * (1.0f / 1.8f);
          float closeness = 1.0f - (fabsf(tuner_state.cents) * (1.0f / 50.0f));
          if (closeness < 0.0f) closeness = 0.0f;
          r_f = 185.0f * bright;
          g_f = 145.0f * bright * closeness; // Naranja cerca del centro, rojo vivo lejos
          b_f = 0.0f;
        } else {
          r_f = 0.0f; g_f = 0.0f; b_f = 0.0f;
        }
        // Centro tenue como punto de referencia
        if (pos12 == 5 || pos12 == 6) {
          if (g_f < 18.0f) g_f = 18.0f;
        }
      }
    } else if (dsp_engine.bypass) {
      // Bypass: resplandor ámbar cálido tenue
      r_f = 16.0f; g_f = 9.0f; b_f = 2.0f;
    } else {
      switch (act) {
        case EFFECT_CLEAN: {
          // Clean: base azul profundo; al tocar se ilumina un potente vúmetro cian/blanco eléctrico
          float dist_peak = fabsf((float)pos12 - vu_peak_pos);
          if ((float)pos12 <= cur_vu_led && cur_vu_led > 0.15f) {
            float ratio = (float)pos12 * (1.0f / 11.0f);
            r_f = 20.0f + (140.0f * ratio * smooth_in);
            g_f = 40.0f + (150.0f * ratio * smooth_in);
            b_f = 80.0f + (105.0f * smooth_in);
          } else {
            r_f = 0.0f; g_f = 3.0f; b_f = 14.0f;
          }
          if (dist_peak < 0.75f && vu_peak_pos > 0.5f) {
            r_f = 180.0f; g_f = 180.0f; b_f = 185.0f; // Pico blanco deslumbrante
          }
          break;
        }

        case EFFECT_OVERDRIVE: {
          // Overdrive: base verde Tube Screamer; al tocar estalla en dorado incandescente y verde lima
          float pulse = delay_pipe[pos12];
          float hit = smooth_in;
          r_f = 4.0f  + (145.0f * hit) + (40.0f * pulse);
          g_f = 12.0f + (170.0f * hit) + (10.0f * pulse);
          b_f = 0.0f  + (25.0f * hit * hit);
          break;
        }

        case EFFECT_DISTORTION: {
          // Distortion: ¡SE VUELVE COMPLETAMENTE LOCO AL TOCAR!
          if (smooth_in < 0.08f) {
            // En reposo: brasas volcánicas tranquilas en rojo oscuro
            float ember = 0.5f * (1.0f + sinf((float)anim_tick * 0.05f + (float)pos12 * 0.4f));
            r_f = 12.0f + (6.0f * ember);
            g_f = 1.0f;
            b_f = 0.0f;
          } else {
            // ¡LOCURA TOTAL AL TOCAR! Plasma caótico + chispas estocásticas + relámpagos blancos
            float plasma1 = 0.5f * (1.0f + sinf((float)anim_tick * 1.3f + (float)i * 1.1f));
            float plasma2 = 0.5f * (1.0f + cosf((float)anim_tick * 0.9f - (float)i * 1.7f));
            float chaos = (0.6f * plasma1) + (0.4f * plasma2);

            r_f = 135.0f + (110.0f * smooth_in);
            g_f = 15.0f  + (175.0f * chaos * smooth_in);
            b_f = 0.0f;

            // Generador pseudoaleatorio XorShift para chispas incandescentes
            chaos_seed ^= chaos_seed << 13;
            chaos_seed ^= chaos_seed >> 17;
            chaos_seed ^= chaos_seed << 5;
            uint32_t rnd = chaos_seed;

            // Chispas de soldadura amarillo/blanco bailando frenéticamente
            if ((rnd & 0x07) == 0) {
              r_f = 245.0f;
              g_f = 235.0f;
              b_f = 185.0f;
            }
            // Relámpago estroboscópico blanco puro al rasguear fuerte
            if (smooth_in > 0.45f && ((rnd >> 3) & 0x0F) == 1) {
              r_f = 255.0f;
              g_f = 255.0f;
              b_f = 255.0f;
            }
          }
          break;
        }

        case EFFECT_FUZZ: {
          // Fuzz: ¡MAGMA VOLCÁNICO Y FUEGO RUGIENTE!
          if (smooth_in < 0.08f) {
            // En reposo: lava hirviente a fuego lento en rojo carmesí
            float boil = 0.5f * (1.0f + sinf((float)anim_tick * 0.07f + (float)pos12 * 0.6f));
            r_f = 15.0f + (8.0f * boil);
            g_f = 1.0f + (2.0f * boil);
            b_f = 0.0f;
          } else {
            // Al tocar: erupción volcánica, rojo rubí, naranja incandescente y destellos de oro
            float fire1 = 0.5f * (1.0f + sinf((float)anim_tick * 1.1f + (float)pos12 * 0.9f));
            float fire2 = 0.5f * (1.0f + cosf((float)anim_tick * 0.7f - (float)pos12 * 1.3f));
            float flame = (0.55f * fire1) + (0.45f * fire2);

            r_f = 160.0f + (85.0f * smooth_in);
            g_f = 25.0f  + (145.0f * flame * smooth_in);
            b_f = 0.0f   + (20.0f * flame * smooth_in);

            // Chispas incandescentes de fuego
            chaos_seed ^= chaos_seed << 11;
            chaos_seed ^= chaos_seed >> 19;
            chaos_seed ^= chaos_seed << 7;
            if ((chaos_seed & 0x07) == 0) {
              r_f = 255.0f;
              g_f = 220.0f;
              b_f = 90.0f; // Oro fundido
            }
          }
          break;
        }

        case EFFECT_TREMOLO: {
          // Tremolo: Respiración calmada en reposo / Atmósfera celestial y ETÉREA al tocar
          if (smooth_in < 0.08f) {
            // Reposo calmado: respiración lenta, profunda y serena a 0.3 Hz
            float calm = 0.5f * (1.0f + sinf((float)anim_tick * 0.04f));
            r_f = 4.0f + (5.0f * calm);
            g_f = 0.0f;
            b_f = 10.0f + (9.0f * calm);
          } else {
            // ¡ETÉREA Y CELESTIAL AL TOCAR! Ondas líquidas de orquídea, amatista y destellos perla
            float eth1 = 0.5f * (1.0f + sinf(dsp_engine.tremolo_phase + ((float)pos12 * 0.523f)));
            float eth2 = 0.5f * (1.0f + cosf((float)anim_tick * 0.08f + ((float)pos12 * 0.35f)));
            float ether = (0.6f * eth1) + (0.4f * eth2);

            r_f = 10.0f + (155.0f * ether * smooth_in) + (35.0f * smooth_in);
            g_f = 2.0f  + (65.0f  * ether * smooth_in) + (65.0f * ether * ether * smooth_in);
            b_f = 22.0f + (170.0f * ether * smooth_in) + (45.0f * smooth_in);

            // Halo celestial de luz blanca/perla en los picos de vibrato
            if (ether > 0.68f) {
              float aura = (ether - 0.68f) * 3.1f;
              r_f += 55.0f * aura * smooth_in;
              g_f += 75.0f * aura * smooth_in;
              b_f += 65.0f * aura * smooth_in;
            }
          }
          break;
        }

        case EFFECT_CHORUS: {
          // Chorus: Océano turquesa / olas de cian y violeta etéreas
          if (smooth_in < 0.08f) {
            // Reposo: marea suave en cian y turquesa
            float wave = 0.5f * (1.0f + sinf((float)anim_tick * 0.05f + (float)pos12 * 0.52f));
            r_f = 0.0f;
            g_f = 4.0f + (8.0f * wave);
            b_f = 8.0f + (12.0f * wave);
          } else {
            // Al tocar: oleaje brillante con crestas de espuma marina y violeta profundo
            float tide = 0.5f * (1.0f + sinf(dsp_engine.chorus_phase + ((float)pos12 * 0.65f)));
            r_f = 15.0f + (95.0f  * tide * smooth_in);
            g_f = 35.0f + (160.0f * tide * smooth_in);
            b_f = 70.0f + (175.0f * smooth_in);
            if (tide > 0.70f) {
              // Cresta de ola luminosa blanca/cian
              float crest = (tide - 0.70f) * 3.3f;
              r_f += 60.0f * crest * smooth_in;
              g_f += 60.0f * crest * smooth_in;
              b_f += 40.0f * crest * smooth_in;
            }
          }
          break;
        }

        case EFFECT_PHASER: {
          // Phaser: Cometa láser ultravioleta y magenta barriendo de lado a lado
          float sweep_pos = 5.5f + (5.5f * sinf(dsp_engine.phaser_phase));
          float dist = fabsf((float)pos12 - sweep_pos);
          float beam = (dist < 2.0f) ? ((2.0f - dist) * 0.5f) : 0.0f;

          if (smooth_in < 0.08f) {
            // Reposo: fondo violeta cósmico suave
            r_f = 6.0f + (15.0f * beam);
            g_f = 0.0f;
            b_f = 12.0f + (25.0f * beam);
          } else {
            // Al tocar: haz magenta/fucsia brillante con núcleo blanco láser
            r_f = 30.0f + (185.0f * beam * smooth_in) + (45.0f * smooth_in);
            g_f = 5.0f  + (75.0f  * beam * smooth_in);
            b_f = 50.0f + (165.0f * beam * smooth_in) + (60.0f * smooth_in);
            if (beam > 0.65f) {
              r_f += 65.0f * smooth_in;
              g_f += 95.0f * smooth_in;
              b_f += 65.0f * smooth_in;
            }
          }
          break;
        }

        case EFFECT_DELAY: {
          // Delay: ¡LA LUZ REBOTA AL TOCAR! Onda que rebota de pared a pared con los ecos
          float dist = fabsf((float)pos12 - delay_bounce_pos);
          float comet = (dist < 2.5f) ? ((2.5f - dist) * (1.0f / 2.5f)) : 0.0f;
          float echo = delay_pipe[pos12];

          // Base espacial tenue en reposo
          r_f = 0.0f;
          g_f = 4.0f;
          b_f = 14.0f;

          // Pulso de rebote de alta luminosidad turquesa/blanco
          if (delay_bounce_energy > 0.05f) {
            float b_pwr = comet * delay_bounce_energy;
            r_f += 35.0f  * b_pwr;
            g_f += 185.0f * b_pwr;
            b_f += 210.0f * b_pwr;
            if (b_pwr > 0.40f) {
              // Núcleo blanco brillante en la bola de luz que rebota
              r_f += 75.0f * b_pwr;
              g_f += 50.0f * b_pwr;
              b_f += 35.0f * b_pwr;
            }
          }

          // Estelas de eco secundarias
          r_f += 15.0f * echo * echo;
          g_f += 55.0f * echo;
          b_f += 70.0f * echo;
          break;
        }

        case EFFECT_REVERB: {
          // Reverb: Nebulosa cósmica que florece desde el centro y se desvanece suavemente
          float center_dist = fabsf((float)pos12 - 5.5f);
          float bloom = 1.0f - (center_dist * (1.0f / 6.0f));
          if (bloom < 0.0f) bloom = 0.0f;

          if (smooth_in < 0.08f) {
            // Reposo: cielo estrellado índigo profundo
            float star = 0.5f * (1.0f + sinf((float)anim_tick * 0.03f + (float)pos12 * 0.4f));
            r_f = 2.0f + (3.0f * star);
            g_f = 1.0f + (2.0f * star);
            b_f = 12.0f + (6.0f * star);
          } else {
            // Al tocar: florecimiento celestial púrpura y zafiro con estela prolongada
            float neb = (0.7f * bloom) + (0.3f * delay_pipe[pos12]);
            r_f = 15.0f + (140.0f * neb * smooth_in);
            g_f = 8.0f  + (95.0f  * neb * smooth_in);
            b_f = 50.0f + (185.0f * neb * smooth_in);
            if (neb > 0.65f) {
              r_f += 70.0f * smooth_in;
              g_f += 85.0f * smooth_in;
              b_f += 55.0f * smooth_in;
            }
          }
          break;
        }

        case EFFECT_WAH: {
          // Wah-Wah: Púrpura eléctrico y Oro Funk; los LEDs se abren dinámicamente con el barrido del Wah
          float sweep = dsp_engine.wah_pos;
          if (sweep < 0.05f) sweep = smooth_in * 2.2f;
          if (sweep > 1.0f) sweep = 1.0f;
          float open_len = sweep * 6.0f;
          float dist = fabsf((float)pos12 - 5.5f);
          if (dist <= open_len) {
            r_f = 210.0f * sweep + 30.0f;
            g_f = 150.0f * (1.0f - sweep * 0.4f);
            b_f = 40.0f + (200.0f * (1.0f - sweep));
          } else {
            r_f = 12.0f;
            g_f = 0.0f;
            b_f = 22.0f;
          }
          break;
        }

        // ========================================================
        // PRESETS MULTI-FX (CADENAS DE EFECTOS DE ESTUDIO 9..16)
        // ========================================================
        case PRESET_LEAD_SOLO: {
          // Lead Solo: Núcleo de distorsión carmesí fuego + rebote delay turquesa + halo reverb violeta
          float dist = fabsf((float)pos12 - delay_bounce_pos);
          float comet = (dist < 2.5f) ? ((2.5f - dist) * 0.4f) : 0.0f;
          float echo = delay_pipe[pos12];

          if (smooth_in < 0.08f) {
            float pulse = 0.5f * (1.0f + sinf((float)anim_tick * 0.06f + (float)pos12 * 0.5f));
            r_f = 16.0f + (10.0f * pulse);
            g_f = 1.0f;
            b_f = 4.0f + (6.0f * pulse);
          } else {
            // Al tocar: fuego solista en el frente con ecos y reverberación espacial
            r_f = 110.0f + (75.0f * smooth_in);
            g_f = 15.0f  + (120.0f * comet * delay_bounce_energy) + (25.0f * echo);
            b_f = 40.0f  + (145.0f * comet * delay_bounce_energy) + (60.0f * echo);
          }
          break;
        }

        case PRESET_DREAM_CHORUS: {
          // Dream Chorus: Marea oceánica turquesa con oleaje de coro y polvo estelar violeta
          float wave = 0.5f * (1.0f + sinf(dsp_engine.chorus_phase + ((float)pos12 * 0.6f)));
          if (smooth_in < 0.08f) {
            r_f = 2.0f;
            g_f = 6.0f + (10.0f * wave);
            b_f = 14.0f + (12.0f * wave);
          } else {
            r_f = 35.0f + (90.0f * wave * smooth_in);
            g_f = 60.0f + (125.0f * wave * smooth_in);
            b_f = 85.0f + (100.0f * smooth_in);
          }
          break;
        }

        case PRESET_BLUES_CRUNCH: {
          // Blues Crunch: Válvula incandescente vintage en ámbar/oro + cálida sala blues
          if (smooth_in < 0.08f) {
            float glow = 0.5f * (1.0f + sinf((float)anim_tick * 0.04f + (float)pos12 * 0.35f));
            r_f = 14.0f + (8.0f * glow);
            g_f = 6.0f  + (4.0f * glow);
            b_f = 0.0f;
          } else {
            r_f = 125.0f + (60.0f * smooth_in);
            g_f = 60.0f  + (85.0f * smooth_in);
            b_f = 4.0f   + (20.0f * smooth_in);
          }
          break;
        }

        case PRESET_PSYCH_FUZZ: {
          // Psych Fuzz: Relámpago fucsia/magenta de fuzz + barrido de phaser + eco
          float sweep_pos = 5.5f + (5.5f * sinf(dsp_engine.phaser_phase));
          float dist = fabsf((float)pos12 - sweep_pos);
          float beam = (dist < 2.0f) ? ((2.0f - dist) * 0.5f) : 0.0f;

          if (smooth_in < 0.08f) {
            r_f = 10.0f + (12.0f * beam);
            g_f = 0.0f;
            b_f = 12.0f + (15.0f * beam);
          } else {
            r_f = 120.0f + (65.0f * smooth_in);
            g_f = 10.0f  + (140.0f * beam * smooth_in);
            b_f = 95.0f  + (90.0f * smooth_in);
          }
          break;
        }

        case PRESET_SURF_TREM: {
          // Surf Trem: Espuma marina verde esmeralda y aguamarina modulada por el trémolo
          float trem = 0.5f * (1.0f + sinf(dsp_engine.tremolo_phase + ((float)pos12 * 0.45f)));
          if (smooth_in < 0.08f) {
            r_f = 0.0f;
            g_f = 8.0f + (10.0f * trem);
            b_f = 6.0f + (8.0f * trem);
          } else {
            r_f = 10.0f + (45.0f * trem * smooth_in);
            g_f = 50.0f + (135.0f * trem * smooth_in);
            b_f = 40.0f + (125.0f * trem * smooth_in);
          }
          break;
        }

        case PRESET_SPACE_ECHO: {
          // Space Echo: Abismo galáctico índigo/cian con cometas rebotando
          float dist = fabsf((float)pos12 - delay_bounce_pos);
          float comet = (dist < 2.5f) ? ((2.5f - dist) * 0.4f) : 0.0f;

          if (smooth_in < 0.08f) {
            r_f = 1.0f;
            g_f = 4.0f;
            b_f = 16.0f;
          } else {
            float b_pwr = comet * delay_bounce_energy;
            r_f = 15.0f  + (45.0f * b_pwr);
            g_f = 45.0f  + (140.0f * b_pwr) + (40.0f * smooth_in);
            b_f = 110.0f + (75.0f * smooth_in);
          }
          break;
        }

        case PRESET_HEAVY_METAL: {
          // Heavy Metal: Fuego volcánico rojo sangre con relámpagos estroboscópicos
          if (smooth_in < 0.08f) {
            float ember = 0.5f * (1.0f + sinf((float)anim_tick * 0.05f + (float)pos12 * 0.4f));
            r_f = 16.0f + (8.0f * ember);
            g_f = 1.0f;
            b_f = 0.0f;
          } else {
            r_f = 160.0f + (25.0f * smooth_in);
            g_f = 20.0f  + (55.0f * smooth_in);
            b_f = 2.0f;
            if (smooth_in > 0.45f && (pos12 == 5 || pos12 == 6)) {
              r_f = 250.0f; g_f = 250.0f; b_f = 250.0f; // Chispas de alta ganancia en palm mutes
            }
          }
          break;
        }

        case PRESET_SHOEGAZE: {
          // Shoegaze: Nube densa y etérea de fucsia, amatista y niebla marina
          float haze = 0.5f * (1.0f + sinf((float)anim_tick * 0.05f + (float)pos12 * 0.7f));
          if (smooth_in < 0.08f) {
            r_f = 10.0f + (8.0f * haze);
            g_f = 2.0f  + (4.0f * haze);
            b_f = 14.0f + (8.0f * haze);
          } else {
            r_f = 95.0f  + (90.0f * haze * smooth_in);
            g_f = 35.0f  + (85.0f * haze * smooth_in);
            b_f = 115.0f + (70.0f * smooth_in);
          }
          break;
        }

        default: {
          r_f = 8.0f; g_f = 8.0f; b_f = 8.0f;
          break;
        }
      }
    }

    if (r_f > 185.0f) r_f = 185.0f;
    if (g_f > 185.0f) g_f = 185.0f;
    if (b_f > 185.0f) b_f = 185.0f;

    grb_buf[i][0] = (uint8_t)g_f;
    grb_buf[i][1] = (uint8_t)r_f;
    grb_buf[i][2] = (uint8_t)b_f;
  }

  // Transmisión solo si hubo cambios reales en los colores (silencio absoluto en PA8 cuando no hay cambios)
  static uint8_t last_sent_grb[WS2812_NUM_LEDS][3];
  static uint8_t ws_first = 1;
  if (ws_first || memcmp(grb_buf, last_sent_grb, sizeof(grb_buf)) != 0) {
    ws_first = 0;
    memcpy(last_sent_grb, grb_buf, sizeof(grb_buf));
    for (uint8_t i = 0; i < WS2812_NUM_LEDS; i++) {
      Pedal_WS2812_SendByte(grb_buf[i][0]);
      Pedal_WS2812_SendByte(grb_buf[i][1]);
      Pedal_WS2812_SendByte(grb_buf[i][2]);
    }
    GPIOA->BSRR = ((uint32_t)GPIO_PIN_8 << 16U);

    // Retardo de reset (> 60 us = 15000 ciclos a 250 MHz)
    uint32_t t_reset = DWT->CYCCNT;
    while ((DWT->CYCCNT - t_reset) < 20000U) {}
  }
}

static void Pedal_StartAudioEngine_44k1(void)
{
  // Habilitar contador de ciclos DWT a 250 MHz y configurar PA8 (WS2812B) a muy alta velocidad
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  GPIO_InitTypeDef GPIO_InitWs = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitWs.Pin = GPIO_PIN_8;
  GPIO_InitWs.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitWs.Pull = GPIO_NOPULL;
  GPIO_InitWs.Speed = GPIO_SPEED_FREQ_MEDIUM; // Velocidad media: evita transitorios bruscos de RF y acoplamiento a PA0/PA4
  HAL_GPIO_Init(GPIOA, &GPIO_InitWs);
  GPIOA->BSRR = ((uint32_t)GPIO_PIN_8 << 16U);
  // Configurar LED integrado PB2 (WeAct Studio STM32H562) para feedback visual de botón/audio
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);

  // 1. Reconfigurar DAC1 Canal 1 (PA4) en modo directo (DAC_TRIGGER_NONE) con Buffer Activo
  HAL_DAC_Stop_DMA(&hdac1, DAC_CHANNEL_1);
  HAL_DAC_Stop(&hdac1, DAC_CHANNEL_1);
  DAC_ChannelConfTypeDef sConfigDac = {0};
  sConfigDac.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfigDac.DAC_DMADoubleDataMode = DISABLE;
  sConfigDac.DAC_SignedFormat = DISABLE;
  sConfigDac.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfigDac.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfigDac.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfigDac.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
  sConfigDac.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  HAL_DAC_ConfigChannel(&hdac1, &sConfigDac, DAC_CHANNEL_1);
  HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);
  HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 2048U);

  // 2. Reconfigurar ADC1 Canal 0 (PA0) con reloj seguro (DIV8 = 31.25 MHz) y muestreo estable (47.5 ciclos)
  HAL_ADC_Stop_DMA(&hadc1);
  HAL_ADC_Stop(&hadc1);
  HAL_ADC_DeInit(&hadc1);
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV8;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc1.Init.OversamplingMode = DISABLE;
  HAL_ADC_Init(&hadc1);

  ADC_ChannelConfTypeDef sConfigAdc = {0};
  sConfigAdc.Channel = ADC_CHANNEL_0;
  sConfigAdc.Rank = ADC_REGULAR_RANK_1;
  sConfigAdc.SamplingTime = ADC_SAMPLETIME_92CYCLES_5; // Muestreo analógico ultra estable (2.96 us)
  sConfigAdc.SingleDiff = ADC_SINGLE_ENDED;
  sConfigAdc.OffsetNumber = ADC_OFFSET_NONE;
  sConfigAdc.Offset = 0;
  HAL_ADC_ConfigChannel(&hadc1, &sConfigAdc);
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADC_Start(&hadc1);

  // 3. Encender LEDs WS2812B iniciales y activar interrupción de TIM6 a 44.1 kHz (Prioridad 0)
  Pedal_WS2812_Update(1U);
  HAL_NVIC_SetPriority(TIM6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(TIM6_IRQn);
  HAL_TIM_Base_Start_IT(&htim6);
}

static void Pedal_SyncRelay(void)
{
  // PB1 = HIGH (Relé activo en NO -> Audio procesado por DAC1)
  // PB1 = LOW  (Relé en reposo NC -> True Bypass directo de guitarra)
  if (dsp_engine.bypass) {
    HAL_GPIO_WritePin(RELAY_CTRL_PORT, RELAY_CTRL_PIN, GPIO_PIN_RESET);
  } else {
    HAL_GPIO_WritePin(RELAY_CTRL_PORT, RELAY_CTRL_PIN, GPIO_PIN_SET);
  }
}

static void Pedal_ProcessCommand(uint8_t c)
{
  if (c == 'C' || c == 'c' || c == '0')      { DSP_SetEffect(EFFECT_CLEAN);      dsp_engine.bypass = 0; }
  else if (c == 'O' || c == 'o' || c == '1') { DSP_SetEffect(EFFECT_OVERDRIVE);  dsp_engine.bypass = 0; }
  else if (c == 'D' || c == 'd' || c == '2') { DSP_SetEffect(EFFECT_DISTORTION); dsp_engine.bypass = 0; }
  else if (c == 'F' || c == 'f' || c == '3') { DSP_SetEffect(EFFECT_FUZZ);       dsp_engine.bypass = 0; }
  else if (c == 'T' || c == 't' || c == '4') { DSP_SetEffect(EFFECT_TREMOLO);    dsp_engine.bypass = 0; }
  else if (c == 'H' || c == 'h' || c == '5') { DSP_SetEffect(EFFECT_CHORUS);     dsp_engine.bypass = 0; }
  else if (c == 'S' || c == 's' || c == '6') { DSP_SetEffect(EFFECT_PHASER);     dsp_engine.bypass = 0; }
  else if (c == 'E' || c == 'e' || c == '7') { DSP_SetEffect(EFFECT_DELAY);      dsp_engine.bypass = 0; }
  else if (c == 'R' || c == 'r' || c == '8') { DSP_SetEffect(EFFECT_REVERB);     dsp_engine.bypass = 0; }
  else if (c == 'W' || c == 'w' || c == '9') { DSP_SetEffect(EFFECT_WAH);        dsp_engine.bypass = 0; }
  else if (c == 'N' || c == 'n')             { DSP_NextEffect();                 dsp_engine.bypass = 0; }
  else if (c == 'P' || c == 'p')             { DSP_PrevEffect();                 dsp_engine.bypass = 0; }
  else if (c == 'B' || c == 'b')             { DSP_ToggleBypass(); }
  else if (c == 'U' || c == 'u')             { Tuner_Toggle(); }
  else return;

  Pedal_SyncRelay();
  ui_dirty = 1;
}

// Variables de potenciómetros (sincronizadas entre perillas físicas y App Bluetooth)
static float filt_p1 = 0.5f, filt_p2 = 0.5f, filt_p3 = 0.5f;
static float last_sent_p1 = -1.0f, last_sent_p2 = -1.0f, last_sent_p3 = -1.0f;

// Receptor de comandos extendidos por Bluetooth / Serial (App PC y Celular)
static char cmd_line_buf[32];
static uint8_t cmd_line_idx = 0;
volatile uint32_t uart_rx_count = 0;
volatile uint8_t last_raw_byte = 0;
char last_cmd_debug[32] = "LISTO";

static void Pedal_SendStatusUart(void)
{
  char reply[96];
  int len = snprintf(reply, sizeof(reply),
                     "PRISMA:EFF=%d,BYP=%d,TUN=%d,G=%d,T=%d,L=%d,IN_TUNE=%d\r\n",
                     (int)dsp_engine.active_effect, (int)dsp_engine.bypass, (int)tuner_state.active,
                     (int)(dsp_engine.pot_gain * 100.0f), (int)(dsp_engine.pot_tone * 100.0f),
                     (int)(dsp_engine.pot_volume * 100.0f), (int)tuner_state.in_tune);
  HAL_UART_Transmit(&huart2, (uint8_t*)reply, (uint16_t)len, 50);
}

static void Pedal_ExecuteLineCommand(const char *cmd)
{
  while (*cmd == ' ' || *cmd == '\t' || *cmd == '\r' || *cmd == '\n') cmd++;
  if (*cmd == '\0') return;

  // 1. Selección de Efecto / Preset: busca 'E' o 'e' en cualquier parte (ej: "E:2", "E12", "e:5")
  const char *e_ptr = strchr(cmd, 'E');
  if (!e_ptr) e_ptr = strchr(cmd, 'e');
  if (e_ptr) {
    const char *p = e_ptr + 1;
    if (*p == ':') p++;
    while (*p == ' ') p++;
    int eff = atoi(p);
    if (eff >= 0 && eff < EFFECT_COUNT) {
      DSP_SetEffect((GuitarEffect_t)eff);
      dsp_engine.bypass = 0;
      Pedal_SyncRelay();
      ui_dirty = 1;
      snprintf(last_cmd_debug, sizeof(last_cmd_debug), "%s", DSP_GetEffectName((GuitarEffect_t)eff));
      return;
    }
  }

  // 2. Selección numérica directa (ej: "2" o "12")
  if (cmd[0] >= '0' && cmd[0] <= '9') {
    int eff = atoi(cmd);
    if (eff >= 0 && eff < EFFECT_COUNT) {
      DSP_SetEffect((GuitarEffect_t)eff);
      dsp_engine.bypass = 0;
      Pedal_SyncRelay();
      ui_dirty = 1;
      snprintf(last_cmd_debug, sizeof(last_cmd_debug), "%s", DSP_GetEffectName((GuitarEffect_t)eff));
      return;
    }
  }

  // 3. Ajuste de GAIN desde la App (ej: "G:85", "G:0.85")
  const char *g_ptr = strchr(cmd, 'G');
  if (!g_ptr) g_ptr = strchr(cmd, 'g');
  if (g_ptr) {
    const char *p = g_ptr + 1;
    if (*p == ':') p++;
    while (*p == ' ') p++;
    float val = (float)atof(p);
    if (val > 1.0f) val = val / 100.0f;
    if (val < 0.0f) val = 0.0f;
    if (val > 1.0f) val = 1.0f;
    last_sent_p1 = filt_p1 = val;
    DSP_UpdateFromPots(val, dsp_engine.pot_tone, dsp_engine.pot_volume);
    ui_dirty = 1;
    snprintf(last_cmd_debug, sizeof(last_cmd_debug), "GAIN %d%%", (int)(val * 100.0f));
    return;
  }

  // 4. Ajuste de TONE desde la App (ej: "T:65")
  const char *t_ptr = strchr(cmd, 'T');
  if (!t_ptr) t_ptr = strchr(cmd, 't');
  if (t_ptr && strncasecmp(t_ptr, "TUNER", 5) != 0) {
    const char *p = t_ptr + 1;
    if (*p == ':') p++;
    while (*p == ' ') p++;
    float val = (float)atof(p);
    if (val > 1.0f) val = val / 100.0f;
    if (val < 0.0f) val = 0.0f;
    if (val > 1.0f) val = 1.0f;
    last_sent_p2 = filt_p2 = val;
    DSP_UpdateFromPots(dsp_engine.pot_gain, val, dsp_engine.pot_volume);
    ui_dirty = 1;
    snprintf(last_cmd_debug, sizeof(last_cmd_debug), "TONO %d%%", (int)(val * 100.0f));
    return;
  }

  // 5. Ajuste de LEVEL / VOLUMEN desde la App (ej: "L:90")
  const char *l_ptr = strchr(cmd, 'L');
  if (!l_ptr) l_ptr = strchr(cmd, 'l');
  if (l_ptr) {
    const char *p = l_ptr + 1;
    if (*p == ':') p++;
    while (*p == ' ') p++;
    float val = (float)atof(p);
    if (val > 1.0f) val = val / 100.0f;
    if (val < 0.0f) val = 0.0f;
    if (val > 1.0f) val = 1.0f;
    last_sent_p3 = filt_p3 = val;
    DSP_UpdateFromPots(dsp_engine.pot_gain, dsp_engine.pot_tone, val);
    ui_dirty = 1;
    snprintf(last_cmd_debug, sizeof(last_cmd_debug), "VOL %d%%", (int)(val * 100.0f));
    return;
  }

  // 6. Comandos con nombre (BYPASS, TUNER, GATE, EXP)
  if (strncasecmp(cmd, "BYPASS", 6) == 0) {
    DSP_ToggleBypass();
    Pedal_SyncRelay();
    ui_dirty = 1;
    snprintf(last_cmd_debug, sizeof(last_cmd_debug), dsp_engine.bypass ? "BYPASS" : "ACTIVO");
  } else if (strncasecmp(cmd, "TUNER", 5) == 0) {
    Tuner_Toggle();
    ui_dirty = 1;
    snprintf(last_cmd_debug, sizeof(last_cmd_debug), tuner_state.active ? "AFINADOR" : "PLAY");
  } else if (strncasecmp(cmd, "GATE", 4) == 0) {
    dsp_engine.noise_gate_enabled = dsp_engine.noise_gate_enabled ? 0U : 1U;
    ui_dirty = 1;
    snprintf(last_cmd_debug, sizeof(last_cmd_debug), dsp_engine.noise_gate_enabled ? "GATE ON" : "GATE OFF");
  } else if (strncasecmp(cmd, "EXP", 3) == 0) {
    dsp_engine.exp_pedal_enabled = dsp_engine.exp_pedal_enabled ? 0U : 1U;
    ui_dirty = 1;
    snprintf(last_cmd_debug, sizeof(last_cmd_debug), dsp_engine.exp_pedal_enabled ? "EXP ON" : "EXP OFF");
  }
}

static void Pedal_ProcessChar(uint8_t c)
{
  uart_rx_count++;
  last_raw_byte = c;

  // Comandos instantáneos de 1 solo byte (sin requerir salto de línea)
  if (c == 'N' || c == 'n') {
    DSP_NextEffect();
    dsp_engine.bypass = 0;
    Pedal_SyncRelay();
    ui_dirty = 1;
    snprintf(last_cmd_debug, sizeof(last_cmd_debug), "%s", DSP_GetEffectName(dsp_engine.active_effect));
    return;
  }
  if (c == 'P' || c == 'p') {
    DSP_PrevEffect();
    dsp_engine.bypass = 0;
    Pedal_SyncRelay();
    ui_dirty = 1;
    snprintf(last_cmd_debug, sizeof(last_cmd_debug), "%s", DSP_GetEffectName(dsp_engine.active_effect));
    return;
  }
  if (c == 'B' || c == 'b') {
    DSP_ToggleBypass();
    Pedal_SyncRelay();
    ui_dirty = 1;
    snprintf(last_cmd_debug, sizeof(last_cmd_debug), dsp_engine.bypass ? "BYPASS" : "ACTIVO");
    return;
  }
  if (c == 'U' || c == 'u') {
    Tuner_Toggle();
    ui_dirty = 1;
    snprintf(last_cmd_debug, sizeof(last_cmd_debug), tuner_state.active ? "AFINADOR" : "PLAY");
    return;
  }

  // Comandos estructurados con terminador (\r, \n, punto y coma)
  if (c == '\r' || c == '\n' || c == ';') {
    if (cmd_line_idx > 0) {
      cmd_line_buf[cmd_line_idx] = '\0';
      Pedal_ExecuteLineCommand(cmd_line_buf);
      cmd_line_idx = 0;
    }
  } else {
    // Almacenar caracteres ASCII imprimibles
    if (c >= 32 && c <= 126) {
      if (cmd_line_idx < (sizeof(cmd_line_buf) - 1)) {
        cmd_line_buf[cmd_line_idx++] = (char)c;
        cmd_line_buf[cmd_line_idx] = '\0';
      } else {
        cmd_line_idx = 0;
      }

      // DISPARO ANTICIPADO INMEDIATO:
      // Si el buffer contiene "E:" o "E" seguido de dígitos válidos (ej: "E:2", "E:12")
      // cambia el efecto AL INSTANTE sin esperar a que el Bluetooth mande \r o \n
      const char *e_ptr = strchr(cmd_line_buf, 'E');
      if (!e_ptr) e_ptr = strchr(cmd_line_buf, 'e');
      if (e_ptr) {
        const char *p = e_ptr + 1;
        if (*p == ':') p++;
        if (*p >= '0' && *p <= '9') {
          int eff = atoi(p);
          // Si el efecto ya tiene 2 dígitos (ej: 10..16) o si es 2..9 (no ambiguo con prefijos)
          if ((strlen(p) >= 2) || (eff >= 2 && eff < EFFECT_COUNT)) {
            DSP_SetEffect((GuitarEffect_t)eff);
            dsp_engine.bypass = 0;
            Pedal_SyncRelay();
            ui_dirty = 1;
            snprintf(last_cmd_debug, sizeof(last_cmd_debug), "%s", DSP_GetEffectName((GuitarEffect_t)eff));
          }
        }
      }
    }
  }
}

static void Pedal_ADC2_Pots_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_ADC_CLK_ENABLE();

  // PC1 (ADC2_INP11 = RV1 Gain), PC2 (ADC2_INP12 = RV2 Tone), PC3 (ADC2_INP13 = RV3 Level)
  GPIO_InitStruct.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV8;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
  hadc2.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc2.Init.OversamplingMode = DISABLE;

  if (HAL_ADC_Init(&hadc2) == HAL_OK) {
    HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
    adc2_pots_ok = 1; // Potenciómetros activos en PC1 (Gain), PC2 (Tone), PC3 (Level)
  }
}

static uint16_t Pedal_ReadPotChannel(uint32_t channel)
{
  if (!adc2_pots_ok) return 0U;

  ADC_ChannelConfTypeDef sConfig = {0};
  sConfig.Channel = channel;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_640CYCLES_5; // Máximo tiempo de muestreo (20.5 us) para alta impedancia
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;

  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK) return 0U;

  // Conversión de descarte (dummy read) para purgar carga residual de canales adyacentes
  if (HAL_ADC_Start(&hadc2) == HAL_OK) {
    if (HAL_ADC_PollForConversion(&hadc2, 2) == HAL_OK) {
      (void)HAL_ADC_GetValue(&hadc2);
    }
  }

  uint32_t sum = 0;
  uint8_t count = 0;
  for (uint8_t s = 0; s < 8U; s++) {
    if (HAL_ADC_Start(&hadc2) == HAL_OK) {
      if (HAL_ADC_PollForConversion(&hadc2, 2) == HAL_OK) {
        sum += (uint16_t)HAL_ADC_GetValue(&hadc2);
        count++;
      }
    }
  }
  if (count == 0) return 0U;
  return (uint16_t)(sum / count);
}

static void Pedal_TryInitMPU(void)
{
  if (mpu_ok) return;
  mpu_addr = MPU6050_Buscar();
  if (mpu_addr == 0) {
    if (HAL_I2C_GetError(&hi2c1) != HAL_I2C_ERROR_NONE) {
      MPU6050_ResetBus();
      mpu_addr = MPU6050_Buscar();
    }
  }
  if (mpu_addr != 0) {
    extern uint16_t mpu_address;
    mpu_address = (uint16_t)(mpu_addr << 1);
    if (MPU6050_init() == 1) {
      MPU6050_Calibra();
      Kalman_Init(&kalman_roll_);
      Kalman_Init(&kalman_pitch_);
      mpu_ok = 1;
      ui_dirty = 1;
    }
  }
}

static void Pedal_PollControls(void)
{
  uint32_t now = HAL_GetTick();

  // 1. Footswitches con debounce robusto por integración (10 ms por muestra, 3 muestras = 30 ms estables)
  // Mapeo físico en el chasis:
  // - PC4: Pulsador PREV (Efecto anterior al soltar / Afinador al mantener >=600ms)
  // - PC5: Pulsador NEXT (Efecto siguiente al soltar / Afinador al mantener >=600ms)
  // - PB0: Pulsador BYPASS (True Bypass al soltar / Expresión MPU al mantener >=600ms)
  static uint32_t last_fs_tick = 0;
  static uint8_t filt_prev = 1, cnt_prev = 0;
  static uint8_t filt_next = 1, cnt_next = 0;
  static uint8_t filt_byp  = 1, cnt_byp  = 0;

  static uint32_t prev_press_start = 0;
  static uint8_t  prev_is_down = 0;
  static uint8_t  prev_long_fired = 0;

  static uint32_t next_press_start = 0;
  static uint8_t  next_is_down = 0;
  static uint8_t  next_long_fired = 0;

  static uint32_t byp_press_start = 0;
  static uint8_t  byp_is_down = 0;
  static uint8_t  byp_long_fired = 0;

  if ((now - last_fs_tick) >= 10U) {
    last_fs_tick = now;

    uint8_t raw_prev = (uint8_t)HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_4);
    uint8_t raw_next = (uint8_t)HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_5);
    uint8_t raw_byp  = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0);

    // --- Debounce y eventos de PREV (PC4) ---
    if (raw_prev != filt_prev) {
      if (++cnt_prev >= 3U) {
        filt_prev = raw_prev;
        cnt_prev = 0;
        if (filt_prev == 0) {
          // Presionado: registrar tiempo de inicio de pulsación
          prev_is_down = 1;
          prev_press_start = now;
          prev_long_fired = 0;
        } else {
          // Soltado: si no fue pulsación larga, ejecutar tap
          if (prev_is_down) {
            if (!prev_long_fired) {
              if (tuner_state.active) {
                Tuner_SetState(0);
                ui_dirty = 1;
              } else {
                DSP_PrevEffect();
                HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_2);
                dsp_engine.bypass = 0;
                Pedal_SyncRelay();
                ui_dirty = 1;
              }
            }
            prev_is_down = 0;
          }
        }
      }
    } else {
      cnt_prev = 0;
    }

    // --- Debounce y eventos de NEXT (PC5) ---
    if (raw_next != filt_next) {
      if (++cnt_next >= 3U) {
        filt_next = raw_next;
        cnt_next = 0;
        if (filt_next == 0) {
          // Presionado: registrar tiempo de inicio de pulsación
          next_is_down = 1;
          next_press_start = now;
          next_long_fired = 0;
        } else {
          // Soltado: si no fue pulsación larga, ejecutar tap
          if (next_is_down) {
            if (!next_long_fired) {
              if (tuner_state.active) {
                Tuner_SetState(0);
                ui_dirty = 1;
              } else {
                DSP_NextEffect();
                HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_2);
                dsp_engine.bypass = 0;
                Pedal_SyncRelay();
                ui_dirty = 1;
              }
            }
            next_is_down = 0;
          }
        }
      }
    } else {
      cnt_next = 0;
    }

    // --- Debounce y eventos de BYPASS (PB0) ---
    if (raw_byp != filt_byp) {
      if (++cnt_byp >= 3U) {
        filt_byp = raw_byp;
        cnt_byp = 0;
        if (filt_byp == 0) {
          // Presionado
          byp_is_down = 1;
          byp_press_start = now;
          byp_long_fired = 0;
        } else {
          // Soltado
          if (byp_is_down) {
            if (!byp_long_fired) {
              if (tuner_state.active) {
                Tuner_SetState(0);
                ui_dirty = 1;
              } else {
                DSP_ToggleBypass();
                Pedal_SyncRelay();
                HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_2);
                ui_dirty = 1;
              }
            }
            byp_is_down = 0;
          }
        }
      }
    } else {
      cnt_byp = 0;
    }

    // --- Detección de Pulsación Larga Sostenida (Hold >= 600 ms) ---
    // Mantener presionado PREV (PC4) o NEXT (PC5) activa/conmuta el Afinador Cromático
    if (prev_is_down && !prev_long_fired && ((now - prev_press_start) >= 600U)) {
      prev_long_fired = 1;
      Tuner_Toggle();
      HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_2);
      ui_dirty = 1;
    }
    if (next_is_down && !next_long_fired && ((now - next_press_start) >= 600U)) {
      next_long_fired = 1;
      Tuner_Toggle();
      HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_2);
      ui_dirty = 1;
    }

    // Mantener presionado BYPASS (PB0) conmuta el modo Pedal de Expresión MPU-6050
    if (byp_is_down && !byp_long_fired && ((now - byp_press_start) >= 600U)) {
      byp_long_fired = 1;
      DSP_ToggleExpPedal();
      if (dsp_engine.exp_pedal_enabled && !mpu_ok) {
        Pedal_TryInitMPU();
      }
      HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_2);
      ui_dirty = 1;
    }
  }

  // 2. Lectura analógica ultra suave de los 3 potenciómetros (PC1=Gain, PC2=Tone, PC3=Level) cada 30 ms
  static uint32_t last_pot_tick = 0;
  static uint8_t pots_initialized = 0;

  if (adc2_pots_ok && (now - last_pot_tick) >= 30U) {
    last_pot_tick = now;
    uint16_t raw1 = Pedal_ReadPotChannel(ADC_CHANNEL_11);
    uint16_t raw2 = Pedal_ReadPotChannel(ADC_CHANNEL_12);
    uint16_t raw3 = Pedal_ReadPotChannel(ADC_CHANNEL_13);

    float p1 = (float)raw1 * (1.0f / 4095.0f);
    float p2 = (float)raw2 * (1.0f / 4095.0f);
    float p3 = (float)raw3 * (1.0f / 4095.0f);

    // Calibracion adaptativa del potenciometro fisico de Gain (PC1):
    // El hardware fisico de RV1 entrega entre ~0.48f (minimo) y ~0.98f (maximo).
    // Con este mapeo se obtiene el recorrido completo de 0% a 100% identico a Tone y Level.
    static float min_gain_cal = 0.48f;
    static float max_gain_cal = 0.98f;
    if (p1 < min_gain_cal) min_gain_cal = p1;
    if (p1 > max_gain_cal) max_gain_cal = p1;
    float span = max_gain_cal - min_gain_cal;
    if (span > 0.20f) {
      p1 = (p1 - min_gain_cal) / span;
    }
    if (p1 < 0.0f) p1 = 0.0f;
    if (p1 > 1.0f) p1 = 1.0f;

    if (!pots_initialized) {
      filt_p1 = last_sent_p1 = p1;
      filt_p2 = last_sent_p2 = p2;
      filt_p3 = last_sent_p3 = p3;
      DSP_UpdateFromPots(filt_p1, filt_p2, filt_p3);
      pots_initialized = 1;
      ui_dirty = 1;
    } else {
      // Filtro adaptativo de dos velocidades:
      // Cuando la perilla está en reposo: filtro profundo (0.12) para fijar el valor sin saltos
      // Cuando se gira intencionalmente: respuesta ágil (0.45) para cero retardo
      float d1 = fabsf(p1 - filt_p1);
      filt_p1 += ((d1 > 0.025f) ? 0.45f : 0.12f) * (p1 - filt_p1);

      float d2 = fabsf(p2 - filt_p2);
      filt_p2 += ((d2 > 0.025f) ? 0.45f : 0.12f) * (p2 - filt_p2);

      float d3 = fabsf(p3 - filt_p3);
      filt_p3 += ((d3 > 0.025f) ? 0.45f : 0.12f) * (p3 - filt_p3);

      // Enclavamiento firme en los extremos (0% y 100%)
      float target_p1 = filt_p1;
      float target_p2 = filt_p2;
      float target_p3 = filt_p3;
      if (target_p1 < 0.020f) target_p1 = 0.0f; else if (target_p1 > 0.980f) target_p1 = 1.0f;
      if (target_p2 < 0.020f) target_p2 = 0.0f; else if (target_p2 > 0.980f) target_p2 = 1.0f;
      if (target_p3 < 0.020f) target_p3 = 0.0f; else if (target_p3 > 0.980f) target_p3 = 1.0f;

      // Deadband de 1.5% (~60 cuentas): bloquea 100% oscilaciones fantasma y ruidos parásitos
      uint8_t changed = 0;
      if (fabsf(target_p1 - last_sent_p1) >= 0.015f) { last_sent_p1 = target_p1; changed = 1; }
      if (fabsf(target_p2 - last_sent_p2) >= 0.015f) { last_sent_p2 = target_p2; changed = 1; }
      if (fabsf(target_p3 - last_sent_p3) >= 0.015f) { last_sent_p3 = target_p3; changed = 1; }

      if (changed) {
        DSP_UpdateFromPots(last_sent_p1, last_sent_p2, last_sent_p3);
        ui_dirty = 1;
      }
    }
  }
}

static void MPU6050_ResetBus(void)
{
  __HAL_RCC_I2C1_FORCE_RESET();
  for (volatile int d = 0; d < 1000; d++);
  __HAL_RCC_I2C1_RELEASE_RESET();

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  for (int i = 0; i < 16; i++) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    for (volatile int d = 0; d < 500; d++);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    for (volatile int d = 0; d < 500; d++);
  }

  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  HAL_I2C_Init(&hi2c1);
}

static uint8_t MPU6050_Buscar(void)
{
  HAL_StatusTypeDef st = HAL_I2C_IsDeviceReady(&hi2c1, 0x68 << 1, 2, 10);
  last_i2c_status = (uint16_t)st;
  if (st == HAL_OK) {
    last_scanned_i2c_addr = 0x68;
    return 0x68;
  }

  st = HAL_I2C_IsDeviceReady(&hi2c1, 0x69 << 1, 2, 10);
  last_i2c_status = (uint16_t)st;
  if (st == HAL_OK) {
    last_scanned_i2c_addr = 0x69;
    return 0x69;
  }

  // Escaneo de diagnóstico en I2C1
  for (uint16_t addr = 1; addr < 128; addr++) {
    if (addr == 0x3C) continue; // Ignorar pantalla OLED
    if (HAL_I2C_IsDeviceReady(&hi2c1, (addr << 1), 1, 3) == HAL_OK) {
      last_scanned_i2c_addr = (uint8_t)addr;
      return (uint8_t)addr;
    }
  }

  last_scanned_i2c_addr = 0;
  return 0;
}

static void Stream_PutInt16(uint8_t *dest, float value, float scale)
{
  int32_t scaled = 0;
  if (isfinite(value)) {
    float scaled_value = value * scale;
    if (scaled_value > 32767.0f) scaled_value = 32767.0f;
    if (scaled_value < -32768.0f) scaled_value = -32768.0f;
    scaled = (int32_t)lroundf(scaled_value);
  }
  dest[0] = (uint8_t)(scaled & 0xFF);
  dest[1] = (uint8_t)((uint32_t)scaled >> 8);
}

static uint16_t Stream_Crc16(const uint8_t *data, uint16_t length)
{
  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 0; i < length; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t bit = 0; bit < 8; bit++) {
      crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                            : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static void Stream_PreparePacket(uint8_t *packet, const uint16_t *samples)
{
  packet[0] = 0xA5U;
  packet[1] = 0x5AU;
  packet[2] = (uint8_t)(stream_sequence & 0xFFU);
  packet[3] = (uint8_t)(stream_sequence >> 8);
  stream_sequence++;

  // Byte 4: banderas y efecto activo
  packet[4] = (mpu_ok ? 1U : 0U)
            | (dsp_engine.bypass ? 2U : 0U)
            | (tuner_state.active ? 4U : 0U)
            | (tuner_state.in_tune ? 8U : 0U)
            | (((uint8_t)dsp_engine.active_effect & 0x0FU) << 4);

  memcpy(&packet[STREAM_ADC_OFFSET], samples, 512U);

  // Bytes 517..526: Telemetría de estado y perillas en tiempo real (10 bytes)
  packet[STREAM_SENSOR_OFFSET + 0] = (uint8_t)dsp_engine.active_effect; // 0..16
  packet[STREAM_SENSOR_OFFSET + 1] = (uint8_t)(dsp_engine.pot_gain   * 255.0f);
  packet[STREAM_SENSOR_OFFSET + 2] = (uint8_t)(dsp_engine.pot_tone   * 255.0f);
  packet[STREAM_SENSOR_OFFSET + 3] = (uint8_t)(dsp_engine.pot_volume * 255.0f);
  packet[STREAM_SENSOR_OFFSET + 4] = (int8_t)tuner_state.cents;
  packet[STREAM_SENSOR_OFFSET + 5] = (tuner_state.active && tuner_state.has_signal) ? tuner_state.note_idx : 0xFFU;

  if (mpu_ok) {
    Stream_PutInt16(&packet[STREAM_SENSOR_OFFSET + 6], inclinacion_roll, 100.0f);
    Stream_PutInt16(&packet[STREAM_SENSOR_OFFSET + 8], inclinacion_pitch, 100.0f);
  } else {
    packet[STREAM_SENSOR_OFFSET + 6] = (uint8_t)dsp_engine.exp_pedal_enabled;
    packet[STREAM_SENSOR_OFFSET + 7] = (uint8_t)dsp_engine.noise_gate_enabled;
    packet[STREAM_SENSOR_OFFSET + 8] = 0;
    packet[STREAM_SENSOR_OFFSET + 9] = 0;
  }

  uint16_t crc = Stream_Crc16(&packet[2], STREAM_CRC_OFFSET - 2U);
  packet[STREAM_CRC_OFFSET] = (uint8_t)(crc & 0xFFU);
  packet[STREAM_CRC_OFFSET + 1U] = (uint8_t)(crc >> 8);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_GPDMA1_Init();
  MX_ICACHE_Init();
  MX_ADC1_Init();
  MX_TIM6_Init();
  MX_DAC1_Init();
  MX_ADC2_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(100);

  // Inicializar motor DSP a 44.1 kHz y activar el Relé de Efecto (PB1 = HIGH)
  DSP_Init();
  for (uint32_t i = 0; i < AUDIO_BUF_SIZE; i++) {
    adc_buf[i] = 2048U;
    dac_buf[i] = 2048U;
  }
  Pedal_SyncRelay();

  // Inicializar ADC2 para los 3 potenciómetros (PC1=RV1, PC2=RV2, PC3=RV3)
  Pedal_ADC2_Pots_Init();

  // Inicializar sensor MPU6050 en I2C1 (PB6/PB7)
  mpu_addr = MPU6050_Buscar();
  if (mpu_addr == 0) {
    MPU6050_ResetBus();
    mpu_addr = MPU6050_Buscar();
  }
  if (mpu_addr != 0 && MPU6050_init() == 1) {
    MPU6050_Calibra();
    Kalman_Init(&kalman_roll_);
    Kalman_Init(&kalman_pitch_);
    mpu_ok = 1;
  }

  // Inicializar motor de Afinador Cromático YIN
  Tuner_Init();

  // Inicializar pantalla OLED SSD1306 en I2C1 (0x3C) si está conectada
  oled_ok = OLED_Init(&hi2c1);
  if (oled_ok) {
    OLED_UpdatePedalUI(&hi2c1, &dsp_engine, inclinacion_pitch, mpu_ok);
  }

  // Armar recepción no bloqueante en USART2 para comandos Bluetooth (HC-05) / Serial
  HAL_UART_Receive_IT(&huart2, &rx_cmd_byte, 1);

  // Iniciar DAC1 en modo GPDMA circular (salida analógica física en PA4)
  // Arrancar motor de audio directo a 44.1 kHz por interrupción de TIM6 (PA0 -> DSP -> PA4)
  Pedal_StartAudioEngine_44k1();
  if (0) {
  HAL_DAC_Start_DMA(&hdac1, DAC_CHANNEL_1, (const uint32_t *)dac_buf, AUDIO_BUF_SIZE, DAC_ALIGN_12B_R);

  // Iniciar ADC1 en modo GPDMA circular (entrada de guitarra en PA0)
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, AUDIO_BUF_SIZE);

  // Iniciar TIM6: reloj maestro a 44.1 kHz que sincroniza el muestreo y reproducción
  HAL_TIM_Base_Start(&htim6);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // 1. Leer pulsadores de pie (FS_NEXT=PC4, FS_PREV=PC5, FS_BYPASS=PB0) y potenciómetros (PC1..PC3)
    Pedal_PollControls();

    // 2. Leer inclinación del pedal de expresión MPU-6050 cuando está activado o en efecto WAH
    static uint32_t last_mpu_tick = 0;
    uint32_t now_mpu = HAL_GetTick();
    if (mpu_ok && (dsp_engine.exp_pedal_enabled || dsp_engine.active_effect == EFFECT_WAH)) {
      if ((now_mpu - last_mpu_tick) >= 35U) { // Muestreo fluido a 28 Hz
        last_mpu_tick = now_mpu;
        TIMER_PROCEDIMIENTOS();
        if (!isfinite(kalman_roll) || !isfinite(kalman_pitch)) {
          Kalman_Init(&kalman_roll_);
          Kalman_Init(&kalman_pitch_);
        }
        inclinacion_roll  = isfinite(kalman_roll)  ? kalman_roll  : acel_roll;
        inclinacion_pitch = isfinite(kalman_pitch) ? kalman_pitch : acel_pitch;
        if (!isfinite(inclinacion_roll))  inclinacion_roll  = 0.0f;
        if (!isfinite(inclinacion_pitch)) inclinacion_pitch = 0.0f;

        // Modula los parámetros del efecto activo según el pedal balancín (Pitch / Roll)
        DSP_UpdateFromMPU(inclinacion_roll, inclinacion_pitch);

        // Si el ángulo cambió, marcar ui_dirty para refresco inmediato en pantalla OLED
        static float last_disp_deg = 0.0f;
        float cur_deg = fabsf(inclinacion_pitch) > fabsf(inclinacion_roll) ? fabsf(inclinacion_pitch) : fabsf(inclinacion_roll);
        if (fabsf(cur_deg - last_disp_deg) >= 1.0f) {
          last_disp_deg = cur_deg;
          ui_dirty = 1;
        }
      }
    } else {
      inclinacion_roll  = 0.0f;
      inclinacion_pitch = 0.0f;
    }

    if (!mpu_ok || !oled_ok) {
      // Reintento automático para detectar la MPU o la OLED si se conectaron después
      static uint32_t ultimo_mpu_retry = 0;
      uint32_t now_retry = HAL_GetTick();
      if ((now_retry - ultimo_mpu_retry) >= 1500U) {
        ultimo_mpu_retry = now_retry;
        if (!mpu_ok) {
          Pedal_TryInitMPU();
        }
        if (!oled_ok && HAL_I2C_IsDeviceReady(&hi2c1, 0x3C << 1, 1, 5) == HAL_OK) {
          oled_ok = OLED_Init(&hi2c1);
          ui_dirty = 1;
        }
      }
    }

    // 3. Limpieza de errores de hardware USART2
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE | UART_FLAG_FE | UART_FLAG_NE)) {
      __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
    }

    // 4. Actualizar LEDs WS2812B reactivos al toque / afinador (~25 FPS) de manera fluida y desacoplada
    static uint32_t last_led_tick = 0;
    if ((HAL_GetTick() - last_led_tick) >= 40U) {
      last_led_tick = HAL_GetTick();
      Pedal_WS2812_Update(0U);
    }

    // 5. Procesar Afinador Cromático YIN si está activo (cada 50 ms)
    static uint32_t last_tuner_proc_tick = 0;
    uint32_t now_proc = HAL_GetTick();
    if (tuner_state.active && (now_proc - last_tuner_proc_tick) >= 50U) {
      last_tuner_proc_tick = now_proc;
      Tuner_Update();
      ui_dirty = 1;
    }

    // 6. Actualizar pantalla OLED con límite de tasa de refresco (máx 10-12 FPS) para silenciar zumbido I2C
    static uint32_t last_oled_tick = 0;
    uint32_t now_oled = HAL_GetTick();
    if (oled_ok) {
      if (tuner_state.active) {
        // Refresco fluido y seguro para aguja de afinación (cada 80 ms = ~12.5 FPS)
        if ((now_oled - last_oled_tick) >= 80U) {
          last_oled_tick = now_oled;
          OLED_UpdateTunerUI(&hi2c1, &tuner_state);
        }
      } else {
        if ((ui_dirty && ((now_oled - last_oled_tick) >= 100U)) || ((now_oled - last_oled_tick) >= 1000U)) {
          ui_dirty = 0;
          last_oled_tick = now_oled;
          float active_deg = fabsf(inclinacion_pitch) > fabsf(inclinacion_roll) ? fabsf(inclinacion_pitch) : fabsf(inclinacion_roll);
          OLED_UpdatePedalUI(&hi2c1, &dsp_engine, active_deg, mpu_ok);
        }
      }
    }

    HAL_Delay(10); // 100 Hz de refresco de controles y pedal balancín
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_CSI;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.CSIState = RCC_CSI_ON;
  RCC_OscInitStruct.CSICalibrationValue = RCC_CSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLL1_SOURCE_CSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 125;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1_VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the programming delay
  */
  __HAL_FLASH_SET_PROGRAM_DELAY(FLASH_PROGRAMMING_DELAY_2);
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T6_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV8;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_DISABLE;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  DMA_NodeConfTypeDef DacNodeConfig = {0};
  List_GPDMA1_Channel1.Head = NULL;
  List_GPDMA1_Channel1.FirstCircularNode = NULL;
  List_GPDMA1_Channel1.NodeNumber = 0;

  DacNodeConfig.NodeType = DMA_GPDMA_LINEAR_NODE;
  DacNodeConfig.Init.Request = GPDMA1_REQUEST_DAC1_CH1;
  DacNodeConfig.Init.BlkHWRequest = DMA_BREQ_SINGLE_BURST;
  DacNodeConfig.Init.Direction = DMA_MEMORY_TO_PERIPH;
  DacNodeConfig.Init.SrcInc = DMA_SINC_INCREMENTED;
  DacNodeConfig.Init.DestInc = DMA_DINC_FIXED;
  DacNodeConfig.Init.SrcDataWidth = DMA_SRC_DATAWIDTH_HALFWORD;
  DacNodeConfig.Init.DestDataWidth = DMA_DEST_DATAWIDTH_HALFWORD;
  DacNodeConfig.Init.SrcBurstLength = 1;
  DacNodeConfig.Init.DestBurstLength = 1;
  DacNodeConfig.Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0|DMA_DEST_ALLOCATED_PORT0;
  DacNodeConfig.Init.TransferEventMode = DMA_TCEM_BLOCK_TRANSFER;
  DacNodeConfig.Init.Mode = DMA_NORMAL;
  DacNodeConfig.TriggerConfig.TriggerPolarity = DMA_TRIG_POLARITY_MASKED;
  DacNodeConfig.DataHandlingConfig.DataExchange = DMA_EXCHANGE_NONE;
  DacNodeConfig.DataHandlingConfig.DataAlignment = DMA_DATA_RIGHTALIGN_ZEROPADDED;
  if (HAL_DMAEx_List_BuildNode(&DacNodeConfig, &Node_GPDMA1_Channel1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DMAEx_List_InsertNode(&List_GPDMA1_Channel1, NULL, &Node_GPDMA1_Channel1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DMAEx_List_SetCircularMode(&List_GPDMA1_Channel1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DMAEx_List_Init(&handle_GPDMA1_Channel1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DMAEx_List_LinkQ(&handle_GPDMA1_Channel1, &List_GPDMA1_Channel1) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_LINKDMA(&hdac1, DMA_Handle1, handle_GPDMA1_Channel1);
  HAL_NVIC_SetPriority(GPDMA1_Channel1_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(GPDMA1_Channel1_IRQn);

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief GPDMA1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPDMA1_Init(void)
{

  /* USER CODE BEGIN GPDMA1_Init 0 */

  /* USER CODE END GPDMA1_Init 0 */

  DMA_NodeConfTypeDef NodeConfig = {0};

  /* Peripheral clock enable */
  __HAL_RCC_GPDMA1_CLK_ENABLE();

  /* GPDMA1 interrupt Init */
    HAL_NVIC_SetPriority(GPDMA1_Channel0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel0_IRQn);

  /* USER CODE BEGIN GPDMA1_Init 1 */

  /* USER CODE END GPDMA1_Init 1 */
  NodeConfig.NodeType = DMA_GPDMA_LINEAR_NODE;
  NodeConfig.Init.Request = DMA_REQUEST_SW;
  NodeConfig.Init.BlkHWRequest = DMA_BREQ_SINGLE_BURST;
  NodeConfig.Init.Direction = DMA_MEMORY_TO_MEMORY;
  NodeConfig.Init.SrcInc = DMA_SINC_INCREMENTED;
  NodeConfig.Init.DestInc = DMA_DINC_FIXED;
  NodeConfig.Init.SrcDataWidth = DMA_SRC_DATAWIDTH_HALFWORD;
  NodeConfig.Init.DestDataWidth = DMA_DEST_DATAWIDTH_HALFWORD;
  NodeConfig.Init.SrcBurstLength = 1;
  NodeConfig.Init.DestBurstLength = 1;
  NodeConfig.Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0|DMA_DEST_ALLOCATED_PORT0;
  NodeConfig.Init.TransferEventMode = DMA_TCEM_BLOCK_TRANSFER;
  NodeConfig.Init.Mode = DMA_NORMAL;
  NodeConfig.TriggerConfig.TriggerPolarity = DMA_TRIG_POLARITY_MASKED;
  NodeConfig.DataHandlingConfig.DataExchange = DMA_EXCHANGE_NONE;
  NodeConfig.DataHandlingConfig.DataAlignment = DMA_DATA_RIGHTALIGN_ZEROPADDED;
  NodeConfig.SrcAddress = 0;
  NodeConfig.DstAddress = 0;
  NodeConfig.DataSize = 0;
  if (HAL_DMAEx_List_BuildNode(&NodeConfig, &Node_GPDMA1_Channel1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DMAEx_List_InsertNode(&List_GPDMA1_Channel1, NULL, &Node_GPDMA1_Channel1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DMAEx_List_SetCircularMode(&List_GPDMA1_Channel1) != HAL_OK)
  {
    Error_Handler();
  }
  handle_GPDMA1_Channel1.Instance = GPDMA1_Channel1;
  handle_GPDMA1_Channel1.InitLinkedList.Priority = DMA_LOW_PRIORITY_LOW_WEIGHT;
  handle_GPDMA1_Channel1.InitLinkedList.LinkStepMode = DMA_LSM_FULL_EXECUTION;
  handle_GPDMA1_Channel1.InitLinkedList.LinkAllocatedPort = DMA_LINK_ALLOCATED_PORT0;
  handle_GPDMA1_Channel1.InitLinkedList.TransferEventMode = DMA_TCEM_BLOCK_TRANSFER;
  handle_GPDMA1_Channel1.InitLinkedList.LinkedListMode = DMA_LINKEDLIST_CIRCULAR;
  if (HAL_DMAEx_List_Init(&handle_GPDMA1_Channel1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DMAEx_List_LinkQ(&handle_GPDMA1_Channel1, &List_GPDMA1_Channel1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DMA_ConfigChannelAttributes(&handle_GPDMA1_Channel1, DMA_CHANNEL_NPRIV) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN GPDMA1_Init 2 */

  /* USER CODE END GPDMA1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10C043E5;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief ICACHE Initialization Function
  * @param None
  * @retval None
  */
static void MX_ICACHE_Init(void)
{

  /* USER CODE BEGIN ICACHE_Init 0 */

  /* USER CODE END ICACHE_Init 0 */

  /* USER CODE BEGIN ICACHE_Init 1 */

  /* USER CODE END ICACHE_Init 1 */

  /** Enable instruction cache in 1-way (direct mapped cache)
  */
  if (HAL_ICACHE_ConfigAssociativityMode(ICACHE_1WAY) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_ICACHE_Enable() != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ICACHE_Init 2 */

  /* USER CODE END ICACHE_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 0;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 5668;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */
  HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RELAY_CTRL_GPIO_Port, RELAY_CTRL_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LEDS_WS2812_GPIO_Port, LEDS_WS2812_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : FS_NEXT_Pin FS_PREV_Pin */
  GPIO_InitStruct.Pin = FS_NEXT_Pin|FS_PREV_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : FS_BYPASS_Pin */
  GPIO_InitStruct.Pin = FS_BYPASS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(FS_BYPASS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RELAY_CTRL_Pin */
  GPIO_InitStruct.Pin = RELAY_CTRL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RELAY_CTRL_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LEDS_WS2812_Pin */
  GPIO_InitStruct.Pin = LEDS_WS2812_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LEDS_WS2812_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PA13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF0_TRACE;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF0_TRACE;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
// Callbacks de streaming de audio en tiempo real a 44.1 kHz
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    audio_half_events++;
    // 1. Procesa las primeras 256 muestras en tiempo real hacia la salida física del DAC1
    DSP_ProcessBlock(&adc_buf[0], &dac_buf[0], 256);

    // 2. Reporte periódico de estado del pedal a la App Bluetooth (~2 Hz a 9600 baud)
    static uint16_t status_timer = 0;
    if (++status_timer >= 86)
    {
      status_timer = 0;
      Pedal_SendStatusUart();
    }
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    audio_full_events++;
    // Procesa las siguientes 256 muestras en tiempo real hacia la salida física del DAC1
    DSP_ProcessBlock(&adc_buf[256], &dac_buf[256], 256);
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    Pedal_ProcessChar(rx_cmd_byte);
    HAL_UART_Receive_IT(&huart2, &rx_cmd_byte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF);
    HAL_UART_Receive_IT(&huart2, &rx_cmd_byte, 1);
  }
}
/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};
  MPU_Attributes_InitTypeDef MPU_AttributesInit = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region 0 and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x08FFF000;
  MPU_InitStruct.LimitAddress = 0x08FFFFFF;
  MPU_InitStruct.AttributesIndex = MPU_ATTRIBUTES_NUMBER0;
  MPU_InitStruct.AccessPermission = MPU_REGION_ALL_RO;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /** Initializes and configures the Attribute 0 and the memory to be protected
  */
  MPU_AttributesInit.Number = MPU_ATTRIBUTES_NUMBER0;
  MPU_AttributesInit.Attributes = INNER_OUTER(MPU_NOT_CACHEABLE);

  HAL_MPU_ConfigMemoryAttributes(&MPU_AttributesInit);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @param None
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
