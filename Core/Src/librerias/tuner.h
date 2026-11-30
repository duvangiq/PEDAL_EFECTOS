/*
 * tuner.h
 *
 * Afinador Cromático Digital de Alta Precisión para Guitarra (YIN Algorithm)
 * Rango de detección: 65 Hz (Drop D / Low B) hasta 450 Hz (E4 y agudos)
 * Precisión: ±0.5 cents con interpolación parabólica y rechazo de ruido
 */

#ifndef INC_TUNER_H_
#define INC_TUNER_H_

#include <stdint.h>
#include <math.h>

typedef struct {
    uint8_t  active;        // 1 = Modo Afinador activo (Mute de audio), 0 = Normal
    uint8_t  has_signal;    // 1 = Señal detectada, 0 = Silencio / Reposo
    uint8_t  in_tune;       // 1 = Afinado dentro de ±3 cents
    uint8_t  note_idx;      // 0 = C, 1 = C#, 2 = D ... 11 = B
    char     note_name[4];  // "E", "A", "D", "G", "B", "C#", etc.
    uint8_t  octave;        // Octava (ej: 2 para E2)
    float    cents;         // Desviación en cents (-50.0 a +50.0)
    float    freq_hz;       // Frecuencia fundamental detectada
    float    target_hz;     // Frecuencia objetivo de la nota afinada
    float    signal_level;  // Nivel de amplitud de entrada (0.0 a 1.0)
} Tuner_State_t;

extern Tuner_State_t tuner_state;

void Tuner_Init(void);
void Tuner_Toggle(void);
void Tuner_SetState(uint8_t active);
void Tuner_FeedSample(float sample);
void Tuner_Update(void);

#endif /* INC_TUNER_H_ */
