/*
 * dsp_effects.h
 *
 * Motor de Efectos Digitales para Guitarra (DSP) a 44.1 kHz
 * Diseñado para WeAct Studio STM32H562RGT6 (Cortex-M33 @ 250 MHz, 640 KB SRAM)
 */

#ifndef INC_DSP_EFFECTS_H_
#define INC_DSP_EFFECTS_H_

#include "main.h"
#include <stdint.h>
#include <math.h>

// Modos de efectos disponibles (9 Stompbox individuales + 8 Cadenas Multi-FX Presets)
typedef enum {
    // --- Efectos Individuales (Stompbox) ---
    EFFECT_CLEAN = 0,
    EFFECT_OVERDRIVE = 1,
    EFFECT_DISTORTION = 2,
    EFFECT_FUZZ = 3,
    EFFECT_TREMOLO = 4,
    EFFECT_CHORUS = 5,
    EFFECT_PHASER = 6,
    EFFECT_DELAY = 7,
    EFFECT_REVERB = 8,
    EFFECT_WAH = 9,            // Wah-Wah (Auto-Wah / MPU CryBaby)

    // --- Cadenas de Efectos Multi-FX (Presets) ---
    PRESET_LEAD_SOLO = 10,     // Distortion + Delay + Reverb
    PRESET_DREAM_CHORUS = 11,  // Clean + Chorus + Reverb
    PRESET_BLUES_CRUNCH = 12,  // Overdrive + Reverb
    PRESET_PSYCH_FUZZ = 13,    // Fuzz + Phaser + Delay
    PRESET_SURF_TREM = 14,     // Clean + Tremolo + Reverb
    PRESET_SPACE_ECHO = 15,    // Overdrive + Chorus + Delay
    PRESET_HEAVY_METAL = 16,   // Distortion + Reverb
    PRESET_SHOEGAZE = 17,      // Fuzz + Chorus + Reverb

    EFFECT_COUNT = 18
} GuitarEffect_t;

// Estructura de parámetros del motor DSP
typedef struct {
    GuitarEffect_t active_effect; // Efecto actualmente seleccionado
    uint8_t bypass;               // 0 = Efecto Activo, 1 = True Bypass
    uint8_t exp_pedal_enabled;    // 1 = Pedal de expresión MPU-6050 activo, 0 = Inactivo
    uint8_t noise_gate_enabled;   // 1 = Reductor de ruido / Noise Gate activo
    float pot_gain;               // Posición física perilla GAIN (0.0 a 1.0)
    float pot_tone;               // Posición física perilla TONE (0.0 a 1.0)
    float pot_volume;             // Posición física perilla LEVEL (0.0 a 1.0)
    uint16_t raw_gain;            // Valor crudo ADC (0 a 4095)
    uint16_t raw_tone;            // Valor crudo ADC (0 a 4095)
    uint16_t raw_volume;          // Valor crudo ADC (0 a 4095)
    float gain;                   // Ganancia / Drive / Feedback efectiva (1.0 a 10.0)
    float tone;                   // Control de Tono / Tiempo de Delay (0.0 a 1.0)
    float volume;                 // Nivel maestro / Mezcla (0.0 a 1.0)
    float tremolo_rate_hz;        // Velocidad del trémolo (1.0 Hz a 15.0 Hz)
    float tremolo_depth;          // Profundidad del trémolo (0.0 a 1.0)
    float tremolo_phase;          // Fase acumulada del LFO
    float chorus_rate_hz;         // Velocidad del Chorus (0.5 Hz a 6.5 Hz)
    float chorus_depth;           // Profundidad del Chorus
    float chorus_mix;             // Mezcla Wet/Dry del Chorus
    float chorus_phase;           // Fase acumulada del LFO de Chorus
    float phaser_rate_hz;         // Velocidad del Phaser (0.2 Hz a 7.0 Hz)
    float phaser_fb;              // Resonancia / Feedback del Phaser
    float phaser_phase;           // Fase acumulada del LFO de Phaser
    float reverb_decay;           // Duración de la cola de Reverb (0.55 a 0.92)
    float reverb_damp;            // Amortiguación de agudos en Reverb
    float reverb_mix;             // Mezcla Wet/Dry de Reverb (0.15 a 0.60)
    uint32_t delay_samples;       // Retardo actual en muestras (hasta 16384 = ~371 ms)
    float delay_feedback;         // Realimentación del eco (0.15 a 0.75)
    float delay_mix;              // Mezcla Wet/Dry del delay (0.15 a 0.65)
    float wah_pos;                 // Posición física/auto del filtro Wah (0.0 a 1.0)
} DSP_Engine_t;

extern DSP_Engine_t dsp_engine;

// Prototipos de funciones
void DSP_Init(void);
void DSP_SetEffect(GuitarEffect_t effect);
void DSP_NextEffect(void);
void DSP_PrevEffect(void);
void DSP_ToggleBypass(void);
void DSP_ToggleExpPedal(void);
const char* DSP_GetEffectName(GuitarEffect_t effect);
const char* DSP_GetEffectChainDesc(GuitarEffect_t effect);
void DSP_UpdateFromPots(float pot_gain_norm, float pot_tone_norm, float pot_level_norm);
void DSP_UpdateFromMPU(float roll_deg, float pitch_deg);
void DSP_ProcessBlock(const uint16_t *input_samples, uint16_t *output_samples, uint16_t length);

#endif /* INC_DSP_EFFECTS_H_ */

