/*
 * tuner.c
 *
 * Motor de afinación cromática YIN para guitarra a 44.1 kHz (diezmado a 11.025 kHz).
 * Algoritmo optimizado para Cortex-M33:
 * - Buffer circular de 512 muestras @ 11025 Hz
 * - Diferencia normalizada cuadrática acumulativa (CMNDF)
 * - Refinamiento parabólico para centésimas de semitono
 */

#include "tuner.h"
#include <string.h>

#define TUNER_FS_SUB       11025.0f
#define TUNER_BUF_LEN      512U
#define TUNER_BUF_MASK     (TUNER_BUF_LEN - 1U)
#define TUNER_WINDOW_LEN   256U
#define TUNER_MIN_LAG       24U  // ~459 Hz (más agudo que E4 @ 329.6 Hz)
#define TUNER_MAX_LAG      170U  // ~64.8 Hz (más grave que E2 @ 82.4 Hz y Drop D @ 73.4 Hz)
#define TUNER_THRESHOLD    0.22f // Umbral estricto YIN para eliminar falsos armónicos

Tuner_State_t tuner_state;

static float tuner_buf[TUNER_BUF_LEN];
static uint16_t tuner_w_idx = 0;
static float decim_accum = 0.0f;
static uint8_t decim_cnt = 0;

// Arreglos de trabajo estáticos en RAM (.bss) para 0 consumo de stack
static float s_buf[TUNER_BUF_LEN];
static float diff_buf[TUNER_MAX_LAG];
static float cmndf_buf[TUNER_MAX_LAG];

static const char *note_names[12] = {
    "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
};

void Tuner_Init(void)
{
    memset(&tuner_state, 0, sizeof(tuner_state));
    memset(tuner_buf, 0, sizeof(tuner_buf));
    tuner_w_idx = 0;
    decim_accum = 0.0f;
    decim_cnt = 0;
    strcpy(tuner_state.note_name, "---");
}

void Tuner_Toggle(void)
{
    tuner_state.active = tuner_state.active ? 0U : 1U;
    if (!tuner_state.active) {
        strcpy(tuner_state.note_name, "---");
        tuner_state.has_signal = 0;
        tuner_state.in_tune = 0;
    }
}

void Tuner_SetState(uint8_t active)
{
    tuner_state.active = active ? 1U : 0U;
    if (!tuner_state.active) {
        strcpy(tuner_state.note_name, "---");
        tuner_state.has_signal = 0;
        tuner_state.in_tune = 0;
    }
}

// Alimenta una muestra de entrada pura (-1.0 a +1.0) desde el bloque DSP a 44.1 kHz
void Tuner_FeedSample(float sample)
{
    if (!tuner_state.active) return;

    decim_accum += sample;
    if (++decim_cnt >= 4U) {
        tuner_buf[tuner_w_idx] = decim_accum * 0.25f;
        tuner_w_idx = (tuner_w_idx + 1U) & TUNER_BUF_MASK;
        decim_accum = 0.0f;
        decim_cnt = 0;
    }
}

// Procesa el pitch detector YIN periódicamente (ej. cada 40..50 ms desde el bucle principal)
void Tuner_Update(void)
{
    if (!tuner_state.active) return;

    // Desenrollar el buffer circular en arreglo estático (cero bytes de stack)
    uint16_t read_idx = tuner_w_idx;
    float sum_sq = 0.0f;

    for (uint16_t i = 0; i < TUNER_BUF_LEN; i++) {
        float val = tuner_buf[read_idx];
        s_buf[i] = val;
        sum_sq += val * val;
        read_idx = (read_idx + 1U) & TUNER_BUF_MASK;
    }

    float rms = sqrtf(sum_sq * (1.0f / (float)TUNER_BUF_LEN));
    tuner_state.signal_level = rms;

    // Umbral de compuerta: si no hay suficiente señal de guitarra pulsada, esperar en reposo
    if (rms < 0.007f) {
        tuner_state.has_signal = 0;
        tuner_state.in_tune = 0;
        return;
    }

    tuner_state.has_signal = 1;

    // 1. Cálculo de la función de diferencia cuadrática: d(tau) = sum( (s[j] - s[j+tau])^2 )
    for (uint16_t tau = 0; tau < TUNER_MAX_LAG; tau++) {
        if (tau < TUNER_MIN_LAG) {
            diff_buf[tau] = 0.0f;
            continue;
        }
        float d = 0.0f;
        for (uint16_t j = 0; j < TUNER_WINDOW_LEN; j++) {
            float delta = s_buf[j] - s_buf[j + tau];
            d += delta * delta;
        }
        diff_buf[tau] = d;
    }

    // 2. Función de Diferencia Normalizada Acumulativa (CMNDF):
    // d'(tau) = d(tau) / ( (1/tau) * sum(d[k]) )
    float running_sum = 0.0f;
    for (uint16_t tau = 0; tau < TUNER_MAX_LAG; tau++) {
        running_sum += diff_buf[tau];
        if (tau >= TUNER_MIN_LAG && running_sum > 0.0001f) {
            cmndf_buf[tau] = (diff_buf[tau] * (float)tau) / running_sum;
        } else {
            cmndf_buf[tau] = 1.0f;
        }
    }

    // 3. Detección del primer valle profundo por debajo del umbral YIN
    float best_tau = -1.0f;
    for (uint16_t tau = TUNER_MIN_LAG + 1U; tau < (TUNER_MAX_LAG - 1U); tau++) {
        if (cmndf_buf[tau] < TUNER_THRESHOLD && cmndf_buf[tau] < cmndf_buf[tau - 1U] && cmndf_buf[tau] <= cmndf_buf[tau + 1U]) {
            // 4. Refinamiento parabólico para centésimas de semitono
            float a = cmndf_buf[tau - 1U];
            float b = cmndf_buf[tau];
            float c = cmndf_buf[tau + 1U];
            float denom = a - (2.0f * b) + c;
            float delta = 0.0f;
            if (fabsf(denom) > 0.00001f) {
                delta = 0.5f * (a - c) / denom;
            }
            best_tau = (float)tau + delta;
            break;
        }
    }

    // Si no encontró nada bajo el umbral estricto, buscar el mínimo absoluto global
    if (best_tau < 0.0f) {
        float min_val = 999.0f;
        uint16_t min_tau = 0;
        for (uint16_t tau = TUNER_MIN_LAG + 1U; tau < (TUNER_MAX_LAG - 1U); tau++) {
            if (cmndf_buf[tau] < min_val) {
                min_val = cmndf_buf[tau];
                min_tau = tau;
            }
        }
        if (min_val < 0.45f && min_tau > TUNER_MIN_LAG) {
            float a = cmndf_buf[min_tau - 1U];
            float b = cmndf_buf[min_tau];
            float c = cmndf_buf[min_tau + 1U];
            float denom = a - (2.0f * b) + c;
            float delta = 0.0f;
            if (fabsf(denom) > 0.00001f) {
                delta = 0.5f * (a - c) / denom;
            }
            best_tau = (float)min_tau + delta;
        }
    }

    if (best_tau > 0.0f) {
        float freq = TUNER_FS_SUB / best_tau;
        if (isfinite(freq) && freq >= 60.0f && freq <= 600.0f) {
            tuner_state.freq_hz = freq;

            float ratio = freq * (1.0f / 440.0f);
            if (ratio > 0.001f) {
                float midi = 69.0f + (12.0f * (logf(ratio) * 1.4426950408889634f)); // 1/ln(2)
                if (isfinite(midi)) {
                    int midi_round = (int)roundf(midi);
                    float cents = (midi - (float)midi_round) * 100.0f;
                    if (isfinite(cents)) {
                        tuner_state.cents = cents;
                        tuner_state.octave = (uint8_t)((midi_round / 12) - 1);
                        int note_idx = midi_round % 12;
                        while (note_idx < 0) note_idx += 12;
                        note_idx %= 12;
                        tuner_state.note_idx = (uint8_t)note_idx;
                        strncpy(tuner_state.note_name, note_names[note_idx], sizeof(tuner_state.note_name) - 1);
                        tuner_state.target_hz = 440.0f * powf(2.0f, ((float)midi_round - 69.0f) * (1.0f / 12.0f));

                        // Criterio afinado: dentro de ±3.0 cents
                        tuner_state.in_tune = (fabsf(cents) <= 3.0f) ? 1U : 0U;
                    }
                }
            }
        }
    }
}
