/*
 * dsp_effects.c
 *
 * Algoritmos DSP de audio en tiempo real a 44.1 kHz para STM32H562RGT6:
 * - DC-Blocker IIR automático en entrada (elimina cualquier offset DC de polarización)
 * - Clean: Preamp limpio + filtro de Tono progresivo
 * - Overdrive: Saturación asimétrica estilo Tube Screamer + filtro de Tono RC
 * - Distorsión: Saturación de alta ganancia + Simulador de Cabina Biquad 4x12 (Cab Sim)
 * - Trémolo: Modulación LFO senoidal óptica controlada por potenciómetros / MPU-6050
 * - Delay Digital: Línea de retardo circular de 16384 muestras (~371 ms en SRAM) con damping analógico
 */

#include "dsp_effects.h"
#include "tuner.h"
#include <string.h>

#define SAMPLE_RATE_HZ       44100.0f
#define TWO_PI               6.28318530718f
#define DELAY_BUFFER_LEN     16384U           // Potencia de 2 (32 KB de los 640 KB de SRAM) -> 371.5 ms @ 44.1 kHz
#define DELAY_BUFFER_MASK    (DELAY_BUFFER_LEN - 1U)
#define PEDAL_MAX_ANGLE_DEG  22.0f

DSP_Engine_t dsp_engine;

// Línea de retardo circular en SRAM para el efecto Delay Digital (32 KB)
static int16_t delay_line[DELAY_BUFFER_LEN];
static uint32_t delay_write_idx = 0;

// Búfer para Chorus analógico (1024 muestras = ~23.2 ms @ 44.1 kHz, 2 KB)
#define CHORUS_BUFFER_LEN     1024U
#define CHORUS_BUFFER_MASK    (CHORUS_BUFFER_LEN - 1U)
static int16_t chorus_line[CHORUS_BUFFER_LEN];
static uint32_t chorus_write_idx = 0;

// Búferes para Reverb estilo Schroeder-Moorer (4 peines + 2 pasa-todos, ~11.4 KB)
#define COMB1_LEN   1116U
#define COMB2_LEN   1188U
#define COMB3_LEN   1277U
#define COMB4_LEN   1356U
#define AP1_LEN      225U
#define AP2_LEN      556U

static float comb1_buf[COMB1_LEN];
static float comb2_buf[COMB2_LEN];
static float comb3_buf[COMB3_LEN];
static float comb4_buf[COMB4_LEN];
static uint16_t comb1_idx = 0, comb2_idx = 0, comb3_idx = 0, comb4_idx = 0;
static float comb1_damp = 0.0f, comb2_damp = 0.0f, comb3_damp = 0.0f, comb4_damp = 0.0f;

static float ap1_buf[AP1_LEN];
static float ap2_buf[AP2_LEN];
static uint16_t ap1_idx = 0, ap2_idx = 0;

// Estados para Fuzz (Filtros de tono y cab sim de Fuzz)
static float fuzz_lpf = 0.0f;
static float fuzz_hpf_prev_x = 0.0f;
static float fuzz_hpf_prev_y = 0.0f;
#define FUZZ_CAB_B0  0.065257f
#define FUZZ_CAB_B1  0.130514f
#define FUZZ_CAB_B2  0.065257f
#define FUZZ_CAB_A1 -1.241191f
#define FUZZ_CAB_A2  0.502218f
static float fuzz_cab_x1 = 0.0f, fuzz_cab_x2 = 0.0f;
static float fuzz_cab_y1 = 0.0f, fuzz_cab_y2 = 0.0f;

// Estados para Phaser (4 etapas pasa-todo)
static float phaser_x1 = 0.0f, phaser_y1 = 0.0f;
static float phaser_x2 = 0.0f, phaser_y2 = 0.0f;
static float phaser_x3 = 0.0f, phaser_y3 = 0.0f;
static float phaser_x4 = 0.0f, phaser_y4 = 0.0f;

// Estados internos de filtros IIR en tiempo real
static float dc_prev_x = 2048.0f;
static float dc_prev_y = 0.0f;
static float anti_hash_lpf = 0.0f;
static float tone_lpf_state = 0.0f;
static float od_hpf_prev_x = 0.0f;
static float od_hpf_prev_y = 0.0f;
static float dist_hpf_prev_x = 0.0f;
static float dist_hpf_prev_y = 0.0f;
static float delay_damp_state = 0.0f;

// Estado del filtro Biquad Simulador de Cabina de Guitarra (Low-Pass 2do orden @ 3.6 kHz, Q = 0.85)
static float cab_x1 = 0.0f, cab_x2 = 0.0f;
static float cab_y1 = 0.0f, cab_y2 = 0.0f;

void DSP_Init(void)
{
    memset(delay_line, 0, sizeof(delay_line));
    delay_write_idx = 0;

    memset(chorus_line, 0, sizeof(chorus_line));
    chorus_write_idx = 0;

    memset(comb1_buf, 0, sizeof(comb1_buf));
    memset(comb2_buf, 0, sizeof(comb2_buf));
    memset(comb3_buf, 0, sizeof(comb3_buf));
    memset(comb4_buf, 0, sizeof(comb4_buf));
    memset(ap1_buf, 0, sizeof(ap1_buf));
    memset(ap2_buf, 0, sizeof(ap2_buf));
    comb1_idx = comb2_idx = comb3_idx = comb4_idx = 0;
    ap1_idx = ap2_idx = 0;
    comb1_damp = comb2_damp = comb3_damp = comb4_damp = 0.0f;

    dsp_engine.active_effect      = EFFECT_OVERDRIVE; // Efecto inicial por defecto
    dsp_engine.bypass             = 0;                // 0 = Efecto Activo (Relé en NO)
    dsp_engine.exp_pedal_enabled  = 0;                // 0 = Pedal de expresión apagado por defecto (silencia I2C MPU)
    dsp_engine.noise_gate_enabled = 0;                // 0 = Compuerta desactivada: 100% armónicos y sustain natural
    dsp_engine.pot_gain           = 0.50f;            // 50% inicial
    dsp_engine.pot_tone           = 0.65f;
    dsp_engine.pot_volume         = 0.85f;
    dsp_engine.raw_gain           = 0U;
    dsp_engine.raw_tone           = 0U;
    dsp_engine.raw_volume         = 0U;
    dsp_engine.gain               = 1.0f + (0.50f * 9.0f);
    dsp_engine.tone               = 0.65f;
    dsp_engine.volume             = 0.85f * 0.85f * 1.20f;
    dsp_engine.tremolo_rate_hz    = 5.0f;
    dsp_engine.tremolo_depth      = 0.75f;
    dsp_engine.tremolo_phase      = 0.0f;
    dsp_engine.chorus_rate_hz     = 1.8f;
    dsp_engine.chorus_depth       = 0.60f;
    dsp_engine.chorus_mix         = 0.50f;
    dsp_engine.chorus_phase       = 0.0f;
    dsp_engine.phaser_rate_hz     = 1.0f;
    dsp_engine.phaser_fb          = 0.45f;
    dsp_engine.phaser_phase       = 0.0f;
    dsp_engine.reverb_decay       = 0.78f;
    dsp_engine.reverb_damp        = 0.35f;
    dsp_engine.reverb_mix         = 0.35f;
    dsp_engine.delay_samples      = 11025U;           // 250 ms por defecto @ 44.1 kHz
    dsp_engine.delay_feedback     = 0.45f;
    dsp_engine.delay_mix          = 0.40f;
    dsp_engine.wah_pos            = 0.50f;
}

void DSP_SetEffect(GuitarEffect_t effect)
{
    if (effect < EFFECT_COUNT) {
        dsp_engine.active_effect = effect;
    }
}

void DSP_NextEffect(void)
{
    dsp_engine.active_effect = (GuitarEffect_t)(((uint32_t)dsp_engine.active_effect + 1U) % (uint32_t)EFFECT_COUNT);
}

void DSP_PrevEffect(void)
{
    if (dsp_engine.active_effect == 0) {
        dsp_engine.active_effect = (GuitarEffect_t)(EFFECT_COUNT - 1);
    } else {
        dsp_engine.active_effect = (GuitarEffect_t)((uint32_t)dsp_engine.active_effect - 1U);
    }
}

void DSP_ToggleBypass(void)
{
    dsp_engine.bypass = dsp_engine.bypass ? 0U : 1U;
}

void DSP_ToggleExpPedal(void)
{
    dsp_engine.exp_pedal_enabled = dsp_engine.exp_pedal_enabled ? 0U : 1U;
    if (!dsp_engine.exp_pedal_enabled) {
        // Al desactivar el pedal de expresión, restaurar el volumen nominal fijado por la perilla LEVEL
        dsp_engine.volume = dsp_engine.pot_volume * dsp_engine.pot_volume * 1.20f;
    }
}

const char* DSP_GetEffectName(GuitarEffect_t effect)
{
    switch (effect) {
        case EFFECT_CLEAN:        return "CLEAN";
        case EFFECT_OVERDRIVE:    return "OVERDRIVE";
        case EFFECT_DISTORTION:   return "DISTORTION";
        case EFFECT_FUZZ:         return "FUZZ";
        case EFFECT_TREMOLO:      return "TREMOLO";
        case EFFECT_CHORUS:       return "CHORUS";
        case EFFECT_PHASER:       return "PHASER";
        case EFFECT_DELAY:        return "DELAY";
        case EFFECT_REVERB:       return "REVERB";
        case EFFECT_WAH:          return "WAH-WAH";
        case PRESET_LEAD_SOLO:    return "LEAD SOLO";
        case PRESET_DREAM_CHORUS: return "DREAM CHOR";
        case PRESET_BLUES_CRUNCH: return "BLUES CRUNCH";
        case PRESET_PSYCH_FUZZ:   return "PSYCH FUZZ";
        case PRESET_SURF_TREM:    return "SURF TREM";
        case PRESET_SPACE_ECHO:   return "SPACE ECHO";
        case PRESET_HEAVY_METAL:  return "HEAVY METAL";
        case PRESET_SHOEGAZE:     return "SHOEGAZE";
        default:                  return "CLEAN";
    }
}

const char* DSP_GetEffectChainDesc(GuitarEffect_t effect)
{
    switch (effect) {
        case EFFECT_WAH:          return "[ CRYBABY/AUTO ]";
        case PRESET_LEAD_SOLO:    return "[DST + DLY + REV]";
        case PRESET_DREAM_CHORUS: return "[CLN + CHR + REV]";
        case PRESET_BLUES_CRUNCH: return "[ OD  +  REVERB ]";
        case PRESET_PSYCH_FUZZ:   return "[FUZ + PHS + DLY]";
        case PRESET_SURF_TREM:    return "[CLN + TRM + REV]";
        case PRESET_SPACE_ECHO:   return "[OD  + CHR + DLY]";
        case PRESET_HEAVY_METAL:  return "[DST  +  REVERB ]";
        case PRESET_SHOEGAZE:     return "[FUZ + CHR + REV]";
        default:                  return "[ STOMPBOX ]";
    }
}

// Actualiza parámetros desde los 3 potenciómetros físicos (RV1=Gain, RV2=Tone/Time, RV3=Level)
// Valores normalizados de 0.0f a 1.0f
void DSP_UpdateFromPots(float pot_gain_norm, float pot_tone_norm, float pot_level_norm)
{
    if (pot_gain_norm < 0.0f)  pot_gain_norm = 0.0f;
    if (pot_gain_norm > 1.0f)  pot_gain_norm = 1.0f;
    if (pot_tone_norm < 0.0f)  pot_tone_norm = 0.0f;
    if (pot_tone_norm > 1.0f)  pot_tone_norm = 1.0f;
    if (pot_level_norm < 0.0f) pot_level_norm = 0.0f;
    if (pot_level_norm > 1.0f) pot_level_norm = 1.0f;

    // Guardar las posiciones físicas directas de las perillas
    dsp_engine.pot_gain   = pot_gain_norm;
    dsp_engine.pot_tone   = pot_tone_norm;
    dsp_engine.pot_volume = pot_level_norm;

    dsp_engine.gain   = 1.0f + (pot_gain_norm * 9.0f);   // 1.0x a 10.0x
    dsp_engine.tone   = pot_tone_norm;                   // 0.0 a 1.0
    // Curva de volumen de audio musical (audio taper logarítmico cuadrático):
    dsp_engine.volume = pot_level_norm * pot_level_norm * 1.20f;

    // Mapeos específicos según cada efecto
    dsp_engine.tremolo_depth   = 0.25f + (pot_gain_norm * 0.70f);
    dsp_engine.tremolo_rate_hz = 1.5f + (pot_tone_norm * 11.5f);

    dsp_engine.chorus_rate_hz  = 0.6f + (pot_gain_norm * 5.4f);  // 0.6 Hz a 6.0 Hz
    dsp_engine.chorus_depth    = 0.25f + (pot_tone_norm * 0.70f); // Profundidad
    dsp_engine.chorus_mix      = 0.25f + (pot_level_norm * 0.45f); // Mezcla

    dsp_engine.phaser_fb       = 0.15f + (pot_gain_norm * 0.65f); // 15% a 80% resonancia
    dsp_engine.phaser_rate_hz  = 0.25f + (pot_tone_norm * 6.5f);  // 0.25 Hz a 6.75 Hz

    dsp_engine.reverb_decay    = 0.60f + (pot_gain_norm * 0.32f); // Decaimiento (0.60 a 0.92)
    dsp_engine.reverb_damp     = 0.15f + (pot_tone_norm * 0.65f); // Amortiguación
    dsp_engine.reverb_mix      = 0.15f + (pot_level_norm * 0.50f); // Mezcla Reverb

    dsp_engine.delay_feedback  = 0.15f + (pot_gain_norm * 0.60f); // 15% a 75% repeticiones
    dsp_engine.delay_samples   = 2646U + (uint32_t)(pot_tone_norm * 13450.0f);
    dsp_engine.delay_mix       = 0.20f + (pot_level_norm * 0.45f);
}

// Mapeo del sensor MPU-6050 al motor DSP (Pedal de Expresión Físico / Balancín)
void DSP_UpdateFromMPU(float roll_deg, float pitch_deg)
{
    // Detectar inclinación efectiva en ambos ejes (Pitch y Roll) para que funcione
    // independientemente de cómo esté orientado o rotado el sensor MPU-6050
    float ap = fabsf(pitch_deg);
    float ar = fabsf(roll_deg);
    float abs_angle = (ar > ap) ? ar : ap;

    if (abs_angle > PEDAL_MAX_ANGLE_DEG) abs_angle = PEDAL_MAX_ANGLE_DEG;

    // Normalizado de 0.0 (reposo / talón abajo) a 1.0 (a fondo / punta pisada)
    float pedal_pos = abs_angle / PEDAL_MAX_ANGLE_DEG;

    // Asignar posición física para el filtro Wah-Wah
    dsp_engine.wah_pos = pedal_pos;

    // Si el pedal de expresión está desactivado, el volumen lo fija la perilla física LEVEL
    if (!dsp_engine.exp_pedal_enabled) {
        dsp_engine.volume = dsp_engine.pot_volume * dsp_engine.pot_volume * 1.20f;
        return;
    }

    // Si el efecto actual es WAH, el sensor MPU actúa directamente como pedal CryBaby físico,
    // barriendo la frecuencia resonante mientras el volumen permanece en su nivel fijado
    if (dsp_engine.active_effect == EFFECT_WAH) {
        dsp_engine.volume = dsp_engine.pot_volume * dsp_engine.pot_volume * 1.20f;
        return;
    }

    // Volumen máximo límite fijado por la perilla física LEVEL
    float base_vol = dsp_engine.pot_volume * dsp_engine.pot_volume * 1.20f;

    // El sensor actúa como Pedal de Volumen universal para los demás efectos
    dsp_engine.volume = base_vol * (pedal_pos * pedal_pos);
}

// Coeficientes Biquad Simulador Celestion 4x12 a fc = 5200 Hz, Q = 0.707 (armónicos y brillo natural)
#define CAB_B0   0.0887f
#define CAB_B1   0.1774f
#define CAB_B2   0.0887f
#define CAB_A1  -0.9992f
#define CAB_A2   0.3539f

// Variables de suavizado progresivo (Slewing / Anti-Zipper) entre muestras
static float cur_gain = 3.0f;
static float cur_volume = 0.90f;
static float cur_tone_alpha = 0.35f;

// Variables del reductor de ruido dinámico (Studio Noise Gate)
static float gate_env = 0.0f;
static float gate_gain = 1.0f;

// --- Sub-módulos DSP individuales y combinables en Cadenas de Efectos (Presets Multi-FX) ---

static inline float Process_Clean(float in)
{
    tone_lpf_state += cur_tone_alpha * (in - tone_lpf_state);
    return (0.35f * in) + (0.65f * tone_lpf_state);
}

static inline float Process_Overdrive(float in)
{
    // 1) Pre-énfasis pasa-altos estilo Tube Screamer (650 Hz): corta 50/60 Hz y zumbidos graves
    float hp = in - od_hpf_prev_x + (0.915f * od_hpf_prev_y);
    od_hpf_prev_x = in;
    od_hpf_prev_y = hp;

    // 2) Squelch analógico suave continuo en micro-señales
    float abs_hp = fabsf(hp);
    float hp_clean = hp;
    if (abs_hp < 0.008f) {
        hp_clean = hp * (abs_hp * 125.0f);
    }

    // 3) Saturación suave asimétrica estilo válvula (armónicos pares cálidos)
    float driven = hp_clean * cur_gain;
    float clip;
    if (driven >= 0.0f) {
        clip = driven / (1.0f + fabsf(driven));
    } else {
        float neg = driven * 1.18f;
        clip = neg / (1.0f + fabsf(neg));
    }

    // 4) Control de Tono post-saturación
    tone_lpf_state += cur_tone_alpha * (clip - tone_lpf_state);
    return tone_lpf_state * 1.05f;
}

static inline float Process_Distortion(float in)
{
    // 1) Pre-énfasis pasa-altos estilo DS-1 / Rat (500 Hz)
    float dhp = in - dist_hpf_prev_x + (0.932f * dist_hpf_prev_y);
    dist_hpf_prev_x = in;
    dist_hpf_prev_y = dhp;

    // 2) Squelch analógico continuo para reposo
    float abs_dhp = fabsf(dhp);
    float dhp_clean = dhp;
    if (abs_dhp < 0.008f) {
        dhp_clean = dhp * (abs_dhp * 125.0f);
    }

    // 3) Recorte de alta ganancia con compresión armónica
    float boosted = dhp_clean * cur_gain * 2.3f;
    float clipped;
    const float th = 0.55f;
    if (boosted > th) {
        clipped = th + ((boosted - th) / (1.0f + ((boosted - th) * 4.0f)));
    } else if (boosted < -th) {
        clipped = -th + ((boosted + th) / (1.0f - ((boosted + th) * 4.0f)));
    } else {
        clipped = boosted;
    }
    if (clipped > 0.85f)  clipped = 0.85f;
    if (clipped < -0.85f) clipped = -0.85f;

    // 4) Simulador de Cabina Celestion 4x12 @ 5.2 kHz
    float cab_out = (CAB_B0 * clipped) + (CAB_B1 * cab_x1) + (CAB_B2 * cab_x2)
                  - (CAB_A1 * cab_y1) - (CAB_A2 * cab_y2);
    cab_x2 = cab_x1;
    cab_x1 = clipped;
    cab_y2 = cab_y1;
    cab_y1 = cab_out;

    // 5) Ajuste de presencia según control de Tono
    tone_lpf_state += cur_tone_alpha * (cab_out - tone_lpf_state);
    return ((0.55f * cab_out) + (0.45f * tone_lpf_state)) * 1.05f;
}

static inline float Process_Fuzz(float in)
{
    // 1) Pre-énfasis pasa-altos a 120 Hz: aprieta graves y evita barro
    float f_hp = in - fuzz_hpf_prev_x + (0.983f * fuzz_hpf_prev_y);
    fuzz_hpf_prev_x = in;
    fuzz_hpf_prev_y = f_hp;

    // 2) Saturación híbrida Germanio/Silicio con compresión orgánica y sag
    float drive = 3.0f + (cur_gain * 3.5f);
    float q = f_hp * drive;
    float fz;
    if (q > 0.0f) {
        fz = q / sqrtf(1.0f + (q * q * 0.85f));
    } else {
        float nq = q * 1.25f;
        fz = nq / sqrtf(1.0f + (nq * nq * 1.35f));
    }

    // 3) Control de tono suave y musical
    float alpha_tone = 0.06f + (dsp_engine.tone * 0.35f);
    fuzz_lpf += alpha_tone * (fz - fuzz_lpf);
    float fuzz_mix = (0.35f * fz) + (0.65f * fuzz_lpf);

    // 4) Simulador de Cabina Biquad 2do orden @ 4.2 kHz
    float cab_fuzz = (FUZZ_CAB_B0 * fuzz_mix) + (FUZZ_CAB_B1 * fuzz_cab_x1) + (FUZZ_CAB_B2 * fuzz_cab_x2)
                   - (FUZZ_CAB_A1 * fuzz_cab_y1) - (FUZZ_CAB_A2 * fuzz_cab_y2);
    fuzz_cab_x2 = fuzz_cab_x1;
    fuzz_cab_x1 = fuzz_mix;
    fuzz_cab_y2 = fuzz_cab_y1;
    fuzz_cab_y1 = cab_fuzz;

    return cab_fuzz * 1.05f;
}

static inline float Process_Tremolo(float in, float phase_step)
{
    float lfo = 0.5f * (1.0f + sinf(dsp_engine.tremolo_phase));
    float mod = (1.0f - dsp_engine.tremolo_depth) + (dsp_engine.tremolo_depth * lfo);
    dsp_engine.tremolo_phase += phase_step;
    if (dsp_engine.tremolo_phase >= TWO_PI) {
        dsp_engine.tremolo_phase -= TWO_PI;
    }
    return in * mod;
}

static inline float Process_Chorus(float in, float custom_mix)
{
    float lfo = sinf(dsp_engine.chorus_phase);
    dsp_engine.chorus_phase += (TWO_PI * dsp_engine.chorus_rate_hz) / SAMPLE_RATE_HZ;
    if (dsp_engine.chorus_phase >= TWO_PI) dsp_engine.chorus_phase -= TWO_PI;

    // Retardo base de 4.0 ms (176 muestras) ± modulación de hasta 2.5 ms (110 muestras)
    float mod_offset = 176.0f + (dsp_engine.chorus_depth * 110.0f * lfo);
    float r_idx_f = (float)chorus_write_idx - mod_offset;
    while (r_idx_f < 0.0f) r_idx_f += (float)CHORUS_BUFFER_LEN;

    uint32_t i0 = ((uint32_t)r_idx_f) & CHORUS_BUFFER_MASK;
    uint32_t i1 = (i0 + 1U) & CHORUS_BUFFER_MASK;
    float frac = r_idx_f - (float)((uint32_t)r_idx_f);

    float s0 = (float)chorus_line[i0] * (1.0f / 16384.0f);
    float s1 = (float)chorus_line[i1] * (1.0f / 16384.0f);
    float chorus_delayed = s0 + frac * (s1 - s0);

    chorus_line[chorus_write_idx] = (int16_t)(in * 16384.0f);
    chorus_write_idx = (chorus_write_idx + 1U) & CHORUS_BUFFER_MASK;

    float mix = (custom_mix >= 0.0f) ? custom_mix : dsp_engine.chorus_mix;
    return (1.0f - mix) * in + (mix * chorus_delayed);
}

static inline float Process_Phaser(float in)
{
    float lfo = 0.5f * (1.0f + sinf(dsp_engine.phaser_phase));
    dsp_engine.phaser_phase += (TWO_PI * dsp_engine.phaser_rate_hz) / SAMPLE_RATE_HZ;
    if (dsp_engine.phaser_phase >= TWO_PI) dsp_engine.phaser_phase -= TWO_PI;

    float a = -0.80f + (lfo * 0.60f);

    float in1 = in + (dsp_engine.phaser_fb * phaser_y4);
    float ap1 = (a * in1) + phaser_x1 - (a * phaser_y1);
    phaser_x1 = in1; phaser_y1 = ap1;

    float ap2 = (a * ap1) + phaser_x2 - (a * phaser_y2);
    phaser_x2 = ap1; phaser_y2 = ap2;

    float ap3 = (a * ap2) + phaser_x3 - (a * phaser_y3);
    phaser_x3 = ap2; phaser_y3 = ap3;

    float ap4 = (a * ap3) + phaser_x4 - (a * phaser_y4);
    phaser_x4 = ap3; phaser_y4 = ap4;

    return ((0.50f * in) + (0.50f * ap4)) * 1.05f;
}

static inline float Process_Delay(float in, float custom_mix, float custom_feedback)
{
    uint32_t d_samples = dsp_engine.delay_samples;
    if (d_samples >= DELAY_BUFFER_LEN) d_samples = DELAY_BUFFER_LEN - 1U;
    if (d_samples < 512U) d_samples = 512U;

    uint32_t read_idx = (delay_write_idx - d_samples) & DELAY_BUFFER_MASK;
    float delayed = (float)delay_line[read_idx] * (1.0f / 16384.0f);

    // Filtro pasa-bajos en el lazo de repetición (emula caída cálida de Delay Analógico/Cinta)
    delay_damp_state += 0.35f * (delayed - delay_damp_state);

    float fb = (custom_feedback >= 0.0f) ? custom_feedback : dsp_engine.delay_feedback;
    float fb_sample = in + (delay_damp_state * fb);
    if (fb_sample > 0.98f)  fb_sample = 0.98f;
    if (fb_sample < -0.98f) fb_sample = -0.98f;

    delay_line[delay_write_idx] = (int16_t)(fb_sample * 16384.0f);
    delay_write_idx = (delay_write_idx + 1U) & DELAY_BUFFER_MASK;

    float mix = (custom_mix >= 0.0f) ? custom_mix : dsp_engine.delay_mix;
    return (1.0f - mix) * in + (mix * delayed);
}

static inline float Process_Reverb(float in, float custom_mix, float custom_decay, float custom_damp)
{
    float decay = (custom_decay >= 0.0f) ? custom_decay : dsp_engine.reverb_decay;
    float damp  = (custom_damp >= 0.0f)  ? custom_damp  : dsp_engine.reverb_damp;
    float mix   = (custom_mix >= 0.0f)   ? custom_mix   : dsp_engine.reverb_mix;

    float c1_out = comb1_buf[comb1_idx];
    comb1_damp += damp * (c1_out - comb1_damp);
    comb1_buf[comb1_idx] = in + (comb1_damp * decay);
    if (++comb1_idx >= COMB1_LEN) comb1_idx = 0;

    float c2_out = comb2_buf[comb2_idx];
    comb2_damp += damp * (c2_out - comb2_damp);
    comb2_buf[comb2_idx] = in + (comb2_damp * decay);
    if (++comb2_idx >= COMB2_LEN) comb2_idx = 0;

    float c3_out = comb3_buf[comb3_idx];
    comb3_damp += damp * (c3_out - comb3_damp);
    comb3_buf[comb3_idx] = in + (comb3_damp * decay);
    if (++comb3_idx >= COMB3_LEN) comb3_idx = 0;

    float c4_out = comb4_buf[comb4_idx];
    comb4_damp += damp * (c4_out - comb4_damp);
    comb4_buf[comb4_idx] = in + (comb4_damp * decay);
    if (++comb4_idx >= COMB4_LEN) comb4_idx = 0;

    float comb_sum = (c1_out + c2_out + c3_out + c4_out) * 0.25f;

    const float ap_gain = 0.50f;

    float ap1_in = comb_sum;
    float ap1_delayed = ap1_buf[ap1_idx];
    float ap1_out = -ap_gain * ap1_in + ap1_delayed;
    ap1_buf[ap1_idx] = ap1_in + (ap_gain * ap1_out);
    if (++ap1_idx >= AP1_LEN) ap1_idx = 0;

    float ap2_in = ap1_out;
    float ap2_delayed = ap2_buf[ap2_idx];
    float ap2_out = -ap_gain * ap2_in + ap2_delayed;
    ap2_buf[ap2_idx] = ap2_in + (ap_gain * ap2_out);
    if (++ap2_idx >= AP2_LEN) ap2_idx = 0;

    return (1.0f - mix) * in + (mix * ap2_out * 1.4f);
}

// Variables de estado del filtro Wah (State Variable Filter - Chamberlin SVF)
static float wah_lp = 0.0f;
static float wah_bp = 0.0f;
static float wah_env = 0.0f;

static inline float Process_Wah(float in)
{
    // 1. Seguidor de envolvente (Envelope Follower para Touch / Auto-Wah)
    float abs_in = fabsf(in);
    if (abs_in > wah_env) {
        wah_env += 0.015f * (abs_in - wah_env); // Ataque dinámico (~2 ms)
    } else {
        wah_env += 0.00020f * (abs_in - wah_env); // Decaimiento suave (~110 ms)
    }

    // 2. Cálculo de la posición del Wah (0.0 = 450 Hz grave "oooh", 1.0 = 2250 Hz agudo "aaah")
    float pos;
    if (dsp_engine.exp_pedal_enabled && dsp_engine.wah_pos > 0.03f) {
        // Modo CryBaby: Control directo por inclinación física del sensor MPU-6050
        pos = dsp_engine.wah_pos;
    } else {
        // Modo Auto-Wah / Funk Envelope: Dinámica con la fuerza de la púa + perilla TONE
        float auto_sweep = wah_env * (1.6f + (dsp_engine.gain * 2.2f));
        pos = (dsp_engine.tone * 0.35f) + (auto_sweep * 0.65f);
    }
    if (pos > 1.0f) pos = 1.0f;
    if (pos < 0.0f) pos = 0.0f;

    // 3. Frecuencia de corte y coeficiente de sintonía f
    float fc = 450.0f + (pos * 1800.0f);
    float f = 2.0f * sinf(3.14159265f * fc / SAMPLE_RATE_HZ);

    // Factor de amortiguación q (1/Q): resonancia vocal estilo CryBaby V847 (Q ~ 4.5 a 5.8)
    float q = 0.22f - (dsp_engine.tone * 0.06f);

    // 4. Filtro de Variable de Estado Chamberlin (2 polos altamente resonante)
    wah_lp = wah_lp + (f * wah_bp);
    float hp = in - wah_lp - (q * wah_bp);
    wah_bp = wah_bp + (f * hp);

    // Salida clásica CryBaby: mezcla de señal directa con el pico pasabanda resonante vocal
    float wah_out = (0.25f * in) + (1.90f * wah_bp);

    // Limitador suave analógico para evitar saturación en resonancia extrema
    if (wah_out > 1.0f) wah_out = 1.0f;
    else if (wah_out < -1.0f) wah_out = -1.0f;

    return wah_out;
}

// Procesa un bloque de muestras de audio (o muestra individual @ 44.1 kHz)
void DSP_ProcessBlock(const uint16_t *input_samples, uint16_t *output_samples, uint16_t length)
{
    float phase_step = (TWO_PI * dsp_engine.tremolo_rate_hz) / SAMPLE_RATE_HZ;
    float target_tone_alpha = 0.08f + (dsp_engine.tone * 0.57f);

    for (uint16_t i = 0; i < length; i++)
    {
        // 1. Suavizado continuo de parámetros por muestra (elimina 100% el "zipper noise" de los potenciómetros)
        cur_gain += 0.004f * (dsp_engine.gain - cur_gain);
        cur_volume += 0.004f * (dsp_engine.volume - cur_volume);
        cur_tone_alpha += 0.004f * (target_tone_alpha - cur_tone_alpha);

        // 2. Filtro DC-Blocker IIR musical a 35 Hz (elimina DC y vibraciones mecánicas preservando el cuerpo)
        float raw_in = (float)input_samples[i];
        float ac_sample = raw_in - dc_prev_x + (0.9950f * dc_prev_y);
        dc_prev_x = raw_in;
        dc_prev_y = ac_sample;

        // Filtro de banda ancha anti-RF a 9.5 kHz (pasa 100% de armónicos, presencia y brillo natural)
        anti_hash_lpf += 0.75f * (ac_sample - anti_hash_lpf);

        // Señal de guitarra pura normalizada a [-1.0, +1.0]
        float x = anti_hash_lpf * (1.0f / 2048.0f);
        float y = x;

        // Si el afinador está activo, capturar muestras y silenciar el audio (Silent Tuning en vivo)
        if (tuner_state.active) {
            Tuner_FeedSample(x);
            output_samples[i] = 2048U; // Centro neutro del DAC (silencio absoluto)
            continue;
        }

        // 3. Compuerta de ruido ultra transparente (desactivada por defecto para dinámica 100% libre)
        if (dsp_engine.noise_gate_enabled && !dsp_engine.bypass) {
            float abs_in = fabsf(x);
            if (abs_in > gate_env) {
                gate_env += 0.05f * (abs_in - gate_env);
            } else {
                gate_env += 0.00008f * (abs_in - gate_env); // Decaimiento muy prolongado (>400 ms)
            }

            float target_gate = 1.0f;
            const float GATE_LOW  = 0.0050f;
            const float GATE_HIGH = 0.0150f;
            if (gate_env <= GATE_LOW) {
                target_gate = 0.75f; // Nunca silencia: máxima atenuación suave de solo -2.5 dB
            } else if (gate_env < GATE_HIGH) {
                float r = (gate_env - GATE_LOW) / (GATE_HIGH - GATE_LOW);
                target_gate = 0.75f + (0.25f * r);
            } else {
                target_gate = 1.0f;
            }
            gate_gain += 0.002f * (target_gate - gate_gain);
        } else {
            gate_gain = 1.0f; // Ganancia 100% pura y transparente
        }

        if (dsp_engine.bypass)
        {
            // En modo Bypass pasamos la señal limpia unitaria (además del relé físico en PB1)
            y = x;
        }
        else
        {
            switch (dsp_engine.active_effect)
            {
                // ==========================================
                // PEDALES INDIVIDUALES (STOMPBOXES 0..8)
                // ==========================================
                case EFFECT_CLEAN:
                    y = Process_Clean(x) * cur_volume;
                    break;

                case EFFECT_OVERDRIVE:
                    y = Process_Overdrive(x) * cur_volume;
                    break;

                case EFFECT_DISTORTION:
                    y = Process_Distortion(x) * cur_volume;
                    break;

                case EFFECT_FUZZ:
                    y = Process_Fuzz(x) * cur_volume;
                    break;

                case EFFECT_TREMOLO:
                    y = Process_Tremolo(x, phase_step) * cur_volume;
                    break;

                case EFFECT_CHORUS:
                    y = Process_Chorus(x, -1.0f) * cur_volume;
                    break;

                case EFFECT_PHASER:
                    y = Process_Phaser(x) * cur_volume;
                    break;

                case EFFECT_DELAY:
                    y = Process_Delay(x, -1.0f, -1.0f) * cur_volume;
                    break;

                case EFFECT_REVERB:
                    y = Process_Reverb(x, -1.0f, -1.0f, -1.0f) * cur_volume;
                    break;

                case EFFECT_WAH:
                    y = Process_Wah(x) * cur_volume;
                    break;

                // ==========================================
                // CADENAS DE EFECTOS / PRESETS MULTI-FX (9..16)
                // ==========================================
                case PRESET_LEAD_SOLO:
                {
                    // DISTORTION -> DELAY (35% mix, 38% fb) -> REVERB (28% mix, 0.72 decay, 0.35 damp)
                    float s1 = Process_Distortion(x);
                    float s2 = Process_Delay(s1, 0.35f, 0.38f);
                    y = Process_Reverb(s2, 0.28f, 0.72f, 0.35f) * cur_volume;
                    break;
                }

                case PRESET_DREAM_CHORUS:
                {
                    // CLEAN -> CHORUS (40% mix) -> REVERB (35% mix, 0.82 decay, 0.25 damp)
                    float s1 = Process_Clean(x);
                    float s2 = Process_Chorus(s1, 0.40f);
                    y = Process_Reverb(s2, 0.35f, 0.82f, 0.25f) * cur_volume;
                    break;
                }

                case PRESET_BLUES_CRUNCH:
                {
                    // OVERDRIVE -> REVERB (22% mix, 0.68 decay, 0.40 damp)
                    float s1 = Process_Overdrive(x);
                    y = Process_Reverb(s1, 0.22f, 0.68f, 0.40f) * cur_volume;
                    break;
                }

                case PRESET_PSYCH_FUZZ:
                {
                    // FUZZ -> PHASER -> DELAY (32% mix, 40% fb)
                    float s1 = Process_Fuzz(x);
                    float s2 = Process_Phaser(s1);
                    y = Process_Delay(s2, 0.32f, 0.40f) * cur_volume;
                    break;
                }

                case PRESET_SURF_TREM:
                {
                    // CLEAN -> TREMOLO -> REVERB (42% mix, 0.78 decay, 0.30 damp)
                    float s1 = Process_Clean(x);
                    float s2 = Process_Tremolo(s1, phase_step);
                    y = Process_Reverb(s2, 0.42f, 0.78f, 0.30f) * cur_volume;
                    break;
                }

                case PRESET_SPACE_ECHO:
                {
                    // OVERDRIVE -> CHORUS (35% mix) -> DELAY (42% mix, 48% fb)
                    float s1 = Process_Overdrive(x);
                    float s2 = Process_Chorus(s1, 0.35f);
                    y = Process_Delay(s2, 0.42f, 0.48f) * cur_volume;
                    break;
                }

                case PRESET_HEAVY_METAL:
                {
                    // DISTORTION -> REVERB (18% mix, tight room)
                    float s1 = Process_Distortion(x);
                    y = Process_Reverb(s1, 0.18f, 0.60f, 0.45f) * cur_volume;
                    break;
                }

                case PRESET_SHOEGAZE:
                {
                    // FUZZ -> CHORUS (45% mix) -> REVERB (46% mix, 0.88 decay - muro de sonido masivo)
                    float s1 = Process_Fuzz(x);
                    float s2 = Process_Chorus(s1, 0.45f);
                    y = Process_Reverb(s2, 0.46f, 0.88f, 0.20f) * cur_volume;
                    break;
                }

                default:
                    y = x;
                    break;
            }

            // Aplicar el Noise Gate a la salida para eliminar el zumbido de fondo en reposo
            y *= gate_gain;
        }

        // 4. Limitador analógico suave tipo cinta (Soft-Knee Saturation)
        // Previene al 100% el recorte digital áspero contra los rieles del DAC
        if (y > 0.85f) {
            y = 0.85f + ((y - 0.85f) / (1.0f + ((y - 0.85f) * 2.5f)));
        } else if (y < -0.85f) {
            y = -0.85f + ((y + 0.85f) / (1.0f - ((y + 0.85f) * 2.5f)));
        }
        if (y > 0.96f)  y = 0.96f;
        if (y < -0.96f) y = -0.96f;

        // 5. Polarización al centro de 12 bits del DAC1 con margen de seguridad anti-saturación
        float out_val = (y * 1980.0f) + 2048.0f;
        if (out_val < 40.0f)    out_val = 40.0f;
        if (out_val > 4055.0f)  out_val = 4055.0f;

        output_samples[i] = (uint16_t)out_val;
    }
}

