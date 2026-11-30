/*
 * oled_ssd1306.c
 *
 * Driver gráfico 128x64 para pantalla OLED SSD1306 por I2C1 (PB6/PB7).
 */

#include "oled_ssd1306.h"
#include <string.h>
#include <stdio.h>

static uint8_t oled_buf[1024]; // 128 x 64 bits (8 páginas de 128 bytes)
static uint8_t tx_line_buf[129];
static uint8_t oled_ready = 0;

// Fuente compacta 5x7 para caracteres ASCII (32..90)
static const uint8_t font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // ' ' (32)
    {0x00,0x00,0x5F,0x00,0x00}, // '!' (33)
    {0x00,0x07,0x00,0x07,0x00}, // '"' (34)
    {0x14,0x7F,0x14,0x7F,0x14}, // '#' (35)
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$' (36)
    {0x23,0x13,0x08,0x64,0x62}, // '%' (37)
    {0x36,0x49,0x55,0x22,0x50}, // '&' (38)
    {0x00,0x05,0x03,0x00,0x00}, // ''' (39)
    {0x00,0x1C,0x22,0x41,0x00}, // '(' (40)
    {0x00,0x41,0x22,0x1C,0x00}, // ')' (41)
    {0x14,0x08,0x3E,0x08,0x14}, // '*' (42)
    {0x08,0x08,0x3E,0x08,0x08}, // '+' (43)
    {0x00,0x50,0x30,0x00,0x00}, // ',' (44)
    {0x08,0x08,0x08,0x08,0x08}, // '-' (45)
    {0x00,0x60,0x60,0x00,0x00}, // '.' (46)
    {0x20,0x10,0x08,0x04,0x02}, // '/' (47)
    {0x3E,0x41,0x41,0x41,0x3E}, // '0' (48)
    {0x00,0x42,0x7F,0x40,0x00}, // '1' (49)
    {0x42,0x61,0x51,0x49,0x46}, // '2' (50)
    {0x21,0x41,0x45,0x4B,0x31}, // '3' (51)
    {0x18,0x14,0x12,0x7F,0x10}, // '4' (52)
    {0x27,0x45,0x45,0x45,0x39}, // '5' (53)
    {0x3C,0x4A,0x49,0x49,0x30}, // '6' (54)
    {0x01,0x71,0x09,0x05,0x03}, // '7' (55)
    {0x36,0x49,0x49,0x49,0x36}, // '8' (56)
    {0x06,0x49,0x49,0x29,0x1E}, // '9' (57)
    {0x00,0x36,0x36,0x00,0x00}, // ':' (58)
    {0x00,0x56,0x36,0x00,0x00}, // ';' (59)
    {0x08,0x14,0x22,0x41,0x00}, // '<' (60)
    {0x14,0x14,0x14,0x14,0x14}, // '=' (61)
    {0x00,0x41,0x22,0x14,0x08}, // '>' (62)
    {0x02,0x01,0x51,0x09,0x06}, // '?' (63)
    {0x32,0x49,0x79,0x41,0x3E}, // '@' (64)
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A' (65)
    {0x7F,0x49,0x49,0x49,0x36}, // 'B' (66)
    {0x3E,0x41,0x41,0x41,0x22}, // 'C' (67)
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D' (68)
    {0x7F,0x49,0x49,0x49,0x41}, // 'E' (69)
    {0x7F,0x09,0x09,0x09,0x01}, // 'F' (70)
    {0x3E,0x41,0x49,0x49,0x7A}, // 'G' (71)
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H' (72)
    {0x00,0x41,0x7F,0x41,0x00}, // 'I' (73)
    {0x20,0x40,0x41,0x3F,0x01}, // 'J' (74)
    {0x7F,0x08,0x14,0x22,0x41}, // 'K' (75)
    {0x7F,0x40,0x40,0x40,0x40}, // 'L' (76)
    {0x7F,0x04,0x08,0x04,0x7F}, // 'M' (77)
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N' (78)
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O' (79)
    {0x7F,0x09,0x09,0x09,0x06}, // 'P' (80)
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q' (81)
    {0x7F,0x09,0x19,0x29,0x46}, // 'R' (82)
    {0x46,0x49,0x49,0x49,0x31}, // 'S' (83)
    {0x01,0x01,0x7F,0x01,0x01}, // 'T' (84)
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U' (85)
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V' (86)
    {0x7F,0x20,0x18,0x20,0x7F}, // 'W' (87)
    {0x63,0x14,0x08,0x14,0x63}, // 'X' (88)
    {0x07,0x08,0x70,0x08,0x07}, // 'Y' (89)
    {0x61,0x51,0x49,0x45,0x43}, // 'Z' (90)
    {0x00,0x7F,0x41,0x41,0x00}, // '[' (91)
    {0x02,0x04,0x08,0x10,0x20}, // '\' (92)
    {0x00,0x41,0x41,0x7F,0x00}  // ']' (93)
};

static HAL_StatusTypeDef SSD1306_WriteCmd(I2C_HandleTypeDef *hi2c, uint8_t cmd)
{
    uint8_t data[2] = {0x00, cmd};
    return HAL_I2C_Master_Transmit(hi2c, SSD1306_I2C_ADDR, data, 2, 10);
}

static void OLED_DrawChar(uint8_t page, uint8_t col, char c)
{
    if (page >= 8 || col > 122) return;
    if (c >= 'a' && c <= 'z') c -= 32;
    if (c < 32 || c > 93) c = ' ';

    uint16_t base = ((uint16_t)page * 128U) + col;
    for (uint8_t i = 0; i < 5; i++) {
        oled_buf[base + i] = font5x7[c - 32][i];
    }
    oled_buf[base + 5] = 0x00;
}

static void OLED_DrawString(uint8_t page, uint8_t col, const char *str)
{
    while (*str && col <= 122) {
        OLED_DrawChar(page, col, *str++);
        col += 6;
    }
}

static void OLED_DrawStringCentered(uint8_t page, const char *str)
{
    uint8_t len = (uint8_t)strlen(str);
    uint8_t total_w = len * 6;
    uint8_t col = (total_w < 128) ? ((128 - total_w) / 2) : 0;
    OLED_DrawString(page, col, str);
}

// Tipografia artesanal Bold de 6x7 para los nombres de los controles (GAIN, TONE, LEVL).
// Trazo solido y nitido de 2 pixeles sin recortes ni deformaciones a traves del acrilico.
static void OLED_DrawBoldChar(uint8_t page, uint8_t col, char c)
{
    if (page >= 8 || col > 121) return;
    static const uint8_t bold_G[6] = {0x3E, 0x7F, 0x41, 0x49, 0x79, 0x39};
    static const uint8_t bold_A[6] = {0x7C, 0x7E, 0x13, 0x13, 0x7E, 0x7C};
    static const uint8_t bold_I[6] = {0x41, 0x41, 0x7F, 0x7F, 0x41, 0x41};
    static const uint8_t bold_N[6] = {0x7F, 0x7F, 0x0C, 0x18, 0x7F, 0x7F};
    static const uint8_t bold_T[6] = {0x03, 0x03, 0x7F, 0x7F, 0x03, 0x03};
    static const uint8_t bold_O[6] = {0x3E, 0x7F, 0x41, 0x41, 0x7F, 0x3E};
    static const uint8_t bold_E[6] = {0x7F, 0x7F, 0x49, 0x49, 0x49, 0x41};
    static const uint8_t bold_L[6] = {0x7F, 0x7F, 0x40, 0x40, 0x60, 0x60};
    static const uint8_t bold_V[6] = {0x1F, 0x3F, 0x60, 0x60, 0x3F, 0x1F};

    const uint8_t *glyph = NULL;
    switch (c) {
        case 'G': glyph = bold_G; break;
        case 'A': glyph = bold_A; break;
        case 'I': glyph = bold_I; break;
        case 'N': glyph = bold_N; break;
        case 'T': glyph = bold_T; break;
        case 'O': glyph = bold_O; break;
        case 'E': glyph = bold_E; break;
        case 'L': glyph = bold_L; break;
        case 'V': glyph = bold_V; break;
        default: return;
    }

    uint16_t base = ((uint16_t)page * 128U) + col;
    for (uint8_t i = 0; i < 6; i++) {
        oled_buf[base + i] = glyph[i];
    }
}

static void OLED_DrawBoldWord(uint8_t page, uint8_t col, const char *word)
{
    while (*word && col <= 120) {
        OLED_DrawBoldChar(page, col, *word++);
        col += 7; // 6 pixeles de glifo + 1 pixel de separacion
    }
}

// Tipografia artesanal Bold de 10 píxeles de alto con trazos sólidos y continuos de 2 píxeles
// para los nombres de los efectos (CLEAN, OVERDRIVE, DISTORTION, TREMOLO, DELAY, BYPASS).
// Cada letra tiene trazos de grosor uniforme sin líneas de 1 píxel para máxima legibilidad
// a través del acrílico tintado/difusor y márgenes amplios en pantalla.
static const uint8_t eff_top_A[8] = {0xF0, 0xF8, 0xCC, 0xCC, 0xCC, 0xCC, 0xF8, 0xF0};
static const uint8_t eff_bot_A[8] = {0x0F, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x0F, 0x0F};
static const uint8_t eff_top_B[8] = {0xFC, 0xFC, 0xCC, 0xCC, 0xCC, 0xCC, 0xB8, 0x30};
static const uint8_t eff_bot_B[8] = {0x0F, 0x0F, 0x0C, 0x0C, 0x0C, 0x0C, 0x07, 0x03};
static const uint8_t eff_top_C[8] = {0xF0, 0xF8, 0x0C, 0x0C, 0x0C, 0x0C, 0x1C, 0x18};
static const uint8_t eff_bot_C[8] = {0x03, 0x07, 0x0C, 0x0C, 0x0C, 0x0C, 0x0E, 0x06};
static const uint8_t eff_top_D[8] = {0xFC, 0xFC, 0x0C, 0x0C, 0x0C, 0x0C, 0xF8, 0xF0};
static const uint8_t eff_bot_D[8] = {0x0F, 0x0F, 0x0C, 0x0C, 0x0C, 0x0C, 0x07, 0x03};
static const uint8_t eff_top_E[8] = {0xFC, 0xFC, 0xCC, 0xCC, 0xCC, 0xCC, 0x0C, 0x0C};
static const uint8_t eff_bot_E[8] = {0x0F, 0x0F, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C};
static const uint8_t eff_top_F[8] = {0xFC, 0xFC, 0xCC, 0xCC, 0xCC, 0xCC, 0x0C, 0x0C};
static const uint8_t eff_bot_F[8] = {0x0F, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t eff_top_G[8] = {0xF0, 0xF8, 0x0C, 0x0C, 0xCC, 0xCC, 0xDC, 0xD8};
static const uint8_t eff_bot_G[8] = {0x03, 0x07, 0x0C, 0x0C, 0x0C, 0x0C, 0x0F, 0x07};
static const uint8_t eff_top_H[8] = {0xFC, 0xFC, 0xC0, 0xC0, 0xC0, 0xC0, 0xFC, 0xFC};
static const uint8_t eff_bot_H[8] = {0x0F, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x0F, 0x0F};
static const uint8_t eff_top_sharp[8] = {0x30, 0x30, 0xFC, 0xFC, 0x30, 0x30, 0xFC, 0xFC};
static const uint8_t eff_bot_sharp[8] = {0x03, 0x03, 0x0F, 0x0F, 0x03, 0x03, 0x0F, 0x0F};
static const uint8_t eff_top_dash[8] = {0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0};
static const uint8_t eff_bot_dash[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t eff_top_I[6] = {0x0C, 0x0C, 0xFC, 0xFC, 0x0C, 0x0C};
static const uint8_t eff_bot_I[6] = {0x0C, 0x0C, 0x0F, 0x0F, 0x0C, 0x0C};
static const uint8_t eff_top_L[8] = {0xFC, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t eff_bot_L[8] = {0x0F, 0x0F, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C};
static const uint8_t eff_top_M[8] = {0xFC, 0xFC, 0x08, 0x30, 0x30, 0x08, 0xFC, 0xFC};
static const uint8_t eff_bot_M[8] = {0x0F, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x0F, 0x0F};
static const uint8_t eff_top_N[8] = {0xFC, 0xFC, 0x18, 0x30, 0x60, 0xC0, 0xFC, 0xFC};
static const uint8_t eff_bot_N[8] = {0x0F, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x0F, 0x0F};
static const uint8_t eff_top_O[8] = {0xF0, 0xF8, 0x0C, 0x0C, 0x0C, 0x0C, 0xF8, 0xF0};
static const uint8_t eff_bot_O[8] = {0x03, 0x07, 0x0C, 0x0C, 0x0C, 0x0C, 0x07, 0x03};
static const uint8_t eff_top_P[8] = {0xFC, 0xFC, 0xCC, 0xCC, 0xCC, 0xCC, 0x78, 0x30};
static const uint8_t eff_bot_P[8] = {0x0F, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t eff_top_R[8] = {0xFC, 0xFC, 0xCC, 0xCC, 0xCC, 0xCC, 0x78, 0x30};
static const uint8_t eff_bot_R[8] = {0x0F, 0x0F, 0x00, 0x00, 0x01, 0x03, 0x0E, 0x0C};
static const uint8_t eff_top_S[8] = {0x38, 0x7C, 0xEC, 0xCC, 0xCC, 0xCC, 0xDC, 0x98};
static const uint8_t eff_bot_S[8] = {0x06, 0x0E, 0x0C, 0x0C, 0x0C, 0x0D, 0x0F, 0x07};
static const uint8_t eff_top_T[8] = {0x0C, 0x0C, 0x0C, 0xFC, 0xFC, 0x0C, 0x0C, 0x0C};
static const uint8_t eff_bot_T[8] = {0x00, 0x00, 0x00, 0x0F, 0x0F, 0x00, 0x00, 0x00};
static const uint8_t eff_top_U[8] = {0xFC, 0xFC, 0x00, 0x00, 0x00, 0x00, 0xFC, 0xFC};
static const uint8_t eff_bot_U[8] = {0x03, 0x07, 0x0C, 0x0C, 0x0C, 0x0C, 0x07, 0x03};
static const uint8_t eff_top_V[8] = {0x7C, 0xFC, 0x80, 0x00, 0x00, 0x80, 0xFC, 0x7C};
static const uint8_t eff_bot_V[8] = {0x00, 0x01, 0x07, 0x0E, 0x0E, 0x07, 0x01, 0x00};
static const uint8_t eff_top_Y[8] = {0x1C, 0x3C, 0x60, 0xC0, 0xC0, 0x60, 0x3C, 0x1C};
static const uint8_t eff_bot_Y[8] = {0x00, 0x00, 0x00, 0x0F, 0x0F, 0x00, 0x00, 0x00};
static const uint8_t eff_top_Z[8] = {0x0C, 0x0C, 0x8C, 0xCC, 0x6C, 0x3C, 0x1C, 0x0C};
static const uint8_t eff_bot_Z[8] = {0x0E, 0x0F, 0x0D, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C};

static uint8_t OLED_GetEffectCharWidth(char c)
{
    if (c == ' ') return 4;
    if (c == 'I') return 6;
    return 8;
}

static void OLED_DrawEffectChar(uint8_t col, char c)
{
    if (col > 120 || c == ' ') return;
    const uint8_t *top = NULL;
    const uint8_t *bot = NULL;
    uint8_t w = 8;

    switch (c) {
        case 'A': top = eff_top_A; bot = eff_bot_A; break;
        case 'B': top = eff_top_B; bot = eff_bot_B; break;
        case 'C': top = eff_top_C; bot = eff_bot_C; break;
        case 'D': top = eff_top_D; bot = eff_bot_D; break;
        case 'E': top = eff_top_E; bot = eff_bot_E; break;
        case 'F': top = eff_top_F; bot = eff_bot_F; break;
        case 'G': top = eff_top_G; bot = eff_bot_G; break;
        case 'H': top = eff_top_H; bot = eff_bot_H; break;
        case '#': top = eff_top_sharp; bot = eff_bot_sharp; break;
        case '-': top = eff_top_dash; bot = eff_bot_dash; break;
        case 'I': top = eff_top_I; bot = eff_bot_I; w = 6; break;
        case 'L': top = eff_top_L; bot = eff_bot_L; break;
        case 'M': top = eff_top_M; bot = eff_bot_M; break;
        case 'N': top = eff_top_N; bot = eff_bot_N; break;
        case 'O': top = eff_top_O; bot = eff_bot_O; break;
        case 'P': top = eff_top_P; bot = eff_bot_P; break;
        case 'R': top = eff_top_R; bot = eff_bot_R; break;
        case 'S': top = eff_top_S; bot = eff_bot_S; break;
        case 'T': top = eff_top_T; bot = eff_bot_T; break;
        case 'U': top = eff_top_U; bot = eff_bot_U; break;
        case 'V': top = eff_top_V; bot = eff_bot_V; break;
        case 'Y': top = eff_top_Y; bot = eff_bot_Y; break;
        case 'Z': top = eff_top_Z; bot = eff_bot_Z; break;
        default: return;
    }

    // Encabezado en Páginas 1 y 2 (filas 10 a 19, centrado verticalmente con margen superior limpio)
    uint16_t base_top = (1U * 128U) + col;
    uint16_t base_bot = (2U * 128U) + col;
    for (uint8_t i = 0; i < w; i++) {
        oled_buf[base_top + i] = top[i];
        oled_buf[base_bot + i] = bot[i];
    }
}

static void OLED_DrawEffectNameCentered(const char *name)
{
    uint8_t total_w = 0;
    const char *p = name;
    while (*p) {
        total_w += OLED_GetEffectCharWidth(*p);
        if (*(p + 1)) total_w += 2; // 2 píxeles de espacio entre letras
        p++;
    }

    uint8_t col = (total_w < 128) ? ((128 - total_w) / 2) : 0;
    p = name;
    while (*p && col <= 120) {
        OLED_DrawEffectChar(col, *p);
        col += OLED_GetEffectCharWidth(*p) + 2;
        p++;
    }
}

static void OLED_DrawBar(uint8_t page, uint8_t col_start, uint8_t width, float norm_val)
{
    if (norm_val < 0.0f) norm_val = 0.0f;
    if (norm_val > 1.0f) norm_val = 1.0f;
    uint8_t inner_width = (width > 2) ? (width - 2) : 1;
    uint8_t filled = (uint8_t)(norm_val * (float)inner_width);
    uint16_t base = ((uint16_t)page * 128U) + col_start;
    uint8_t mid_tick = width / 2U; // Marca de referencia al 50% (12 o'clock)

    for (uint8_t i = 0; i < width && (col_start + i) < 128; i++) {
        if (i == 0 || i == (width - 1)) {
            oled_buf[base + i] = 0x7E;
        } else if (i <= (filled + 1)) {
            oled_buf[base + i] = 0x7E;
        } else {
            // Marco hueco con muesca central de calibración a las 12 en punto (50%)
            if (i == mid_tick) {
                oled_buf[base + i] = 0x5A;
            } else {
                oled_buf[base + i] = 0x42;
            }
        }
    }
}

uint8_t OLED_Init(I2C_HandleTypeDef *hi2c)
{
    if (HAL_I2C_IsDeviceReady(hi2c, SSD1306_I2C_ADDR, 1, 5) != HAL_OK) {
        oled_ready = 0;
        return 0;
    }

    const uint8_t init_cmds[] = {
        0xAE, 0x20, 0x00, 0xB0, 0xC0, 0x00, 0x10, 0x40, // 0xC0: Giro vertical 180°
        0x81, 0x75, 0xA0, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3, // 0x81,0x75: Azul vibrante de alto contraste y bajo ruido | 0xA0: Giro 180°
        0x00, 0xD5, 0x80, 0xD9, 0x22, 0xDA, 0x12, 0xDB, // 0xD9,0x22: Pre-charge balanceado anti-picos
        0x20, 0x8D, 0x14, 0xAF                          // 0xDB,0x20: VCOMH silencioso | 0x8D,0x14: Charge pump | 0xAF: ON
    };

    for (uint8_t i = 0; i < sizeof(init_cmds); i++) {
        if (SSD1306_WriteCmd(hi2c, init_cmds[i]) != HAL_OK) {
            oled_ready = 0;
            return 0;
        }
    }

    oled_ready = 1;
    memset(oled_buf, 0, sizeof(oled_buf));
    return 1;
}

void OLED_UpdatePedalUI(I2C_HandleTypeDef *hi2c, const DSP_Engine_t *dsp, float pitch_deg, uint8_t mpu_online)
{
    if (!oled_ready) return;

    memset(oled_buf, 0, sizeof(oled_buf));

    // Página 0: Margen superior libre y despejado (sin encabezado de pedalera)
    // Páginas 1 y 2: Nombre del Efecto en tipografia Bold continua (10px, trazo solido 2x2)
    if (dsp->bypass) {
        OLED_DrawEffectNameCentered("BYPASS");
    } else {
        const char *name = DSP_GetEffectName(dsp->active_effect);
        OLED_DrawEffectNameCentered(name);
    }

    // Página 3: Linea divisoria elegante con diamante central iluminado
    for (uint8_t i = 16; i < 112; i++) {
        oled_buf[(3 * 128) + i] = 0x08;
    }
    oled_buf[(3 * 128) + 62] = 0x1C;
    oled_buf[(3 * 128) + 63] = 0x3E;
    oled_buf[(3 * 128) + 64] = 0x7F;
    oled_buf[(3 * 128) + 65] = 0x3E;
    oled_buf[(3 * 128) + 66] = 0x1C;

    // Páginas 4, 5, 6: Barras horizontales de potenciometros con tipografia artesanal Bold (sin recortes)
    OLED_DrawBoldWord(4, 5, "GAIN");
    OLED_DrawBar(4, 35, 88, dsp->pot_gain);

    OLED_DrawBoldWord(5, 5, "TONE");
    OLED_DrawBar(5, 35, 88, dsp->pot_tone);

    OLED_DrawBoldWord(6, 5, "LEVL");
    OLED_DrawBar(6, 35, 88, dsp->pot_volume);

    // Página 7: Indicador de cadena activa o estado del sensor de expresión MPU-6050
    char line_mpu[32];
    if (dsp->exp_pedal_enabled) {
        if (mpu_online) {
            int deg = (int)pitch_deg;
            if (deg < 0) deg = -deg;
            snprintf(line_mpu, sizeof(line_mpu), "< EXP: %2d DEG >", deg);
        } else {
            snprintf(line_mpu, sizeof(line_mpu), "[ NO EXP SENSOR ]");
        }
    } else {
        extern volatile uint32_t uart_rx_count;
        extern char last_cmd_debug[32];
        if (last_cmd_debug[0] != '\0') {
            snprintf(line_mpu, sizeof(line_mpu), "BT: %s", last_cmd_debug);
        } else {
            const char *name = DSP_GetEffectName(dsp->active_effect);
            snprintf(line_mpu, sizeof(line_mpu), "BT OK: %s", name);
        }
    }
    OLED_DrawStringCentered(7, line_mpu);

    // Enviar buffer por páginas
    for (uint8_t page = 0; page < 8; page++) {
        SSD1306_WriteCmd(hi2c, 0xB0 + page);
        SSD1306_WriteCmd(hi2c, 0x00);
        SSD1306_WriteCmd(hi2c, 0x10);

        tx_line_buf[0] = 0x40;
        memcpy(&tx_line_buf[1], &oled_buf[page * 128U], 128U);
        if (HAL_I2C_Master_Transmit(hi2c, SSD1306_I2C_ADDR, tx_line_buf, 129, 15) != HAL_OK) {
            oled_ready = 0;
            return;
        }
    }
}

// Pantalla dedicada de afinador cromático de alta definición
void OLED_UpdateTunerUI(I2C_HandleTypeDef *hi2c, const Tuner_State_t *tuner)
{
    if (!oled_ready) return;

    memset(oled_buf, 0, sizeof(oled_buf));

    // Página 0: Margen superior libre
    // Páginas 1 y 2: Letra gigante de la nota musical detectada (o "---" si no hay señal)
    if (tuner->has_signal) {
        OLED_DrawEffectNameCentered(tuner->note_name);
    } else {
        OLED_DrawEffectNameCentered("---");
    }

    // Página 3: Divisoria con diamante central
    for (uint8_t i = 16; i < 112; i++) {
        oled_buf[(3 * 128) + i] = 0x08;
    }
    oled_buf[(3 * 128) + 62] = 0x1C;
    oled_buf[(3 * 128) + 63] = 0x3E;
    oled_buf[(3 * 128) + 64] = 0x7F;
    oled_buf[(3 * 128) + 65] = 0x3E;
    oled_buf[(3 * 128) + 66] = 0x1C;

    // Páginas 4 y 5: Escala y aguja analógica de afinación (-50 ct a +50 ct)
    // Fondo de la escala gráfica (100 px ancho, de col 14 a 114)
    for (uint8_t x = 14; x <= 114; x++) {
        oled_buf[(5 * 128) + x] |= 0x01;
        if (x == 14 || x == 39 || x == 64 || x == 89 || x == 114) {
            oled_buf[(5 * 128) + x] |= 0x07;
        }
    }
    // Muesca central destacada (zona afinada ±3 ct)
    oled_buf[(5 * 128) + 61] |= 0x0F;
    oled_buf[(5 * 128) + 64] |= 0x1F;
    oled_buf[(5 * 128) + 67] |= 0x0F;

    if (tuner->has_signal) {
        float clamped_cents = tuner->cents;
        if (!isfinite(clamped_cents)) clamped_cents = 0.0f;
        if (clamped_cents < -50.0f) clamped_cents = -50.0f;
        if (clamped_cents > 50.0f)  clamped_cents = 50.0f;
        int needle_x = 64 + (int)roundf(clamped_cents);
        if (needle_x < 16) needle_x = 16;
        if (needle_x > 112) needle_x = 112;

        // Aguja indicadora vertical
        oled_buf[(4 * 128) + needle_x]     |= 0xFE;
        oled_buf[(4 * 128) + needle_x - 1] |= 0x7C;
        oled_buf[(4 * 128) + needle_x + 1] |= 0x7C;

        if (tuner->in_tune) {
            OLED_DrawStringCentered(5, "[ EN TONO ]");
        } else if (clamped_cents < -3.0f) {
            OLED_DrawString(5, 18, "<< BEMOL");
        } else {
            OLED_DrawString(5, 76, "SOSTENIDO >>");
        }
    } else {
        OLED_DrawStringCentered(5, "PULSA UNA CUERDA");
    }

    // Página 6: Frecuencia detectada y desviación exacta en cents
    char freq_str[32];
    if (tuner->has_signal && isfinite(tuner->freq_hz) && isfinite(tuner->cents)) {
        snprintf(freq_str, sizeof(freq_str), "%5.1f Hz   %+3d ct", tuner->freq_hz, (int)roundf(tuner->cents));
    } else {
        snprintf(freq_str, sizeof(freq_str), "SILENT TUNER");
    }
    OLED_DrawStringCentered(6, freq_str);

    // Página 7: Instrucción para salir
    OLED_DrawStringCentered(7, "< TOQUE PEDAL: SALIR >");

    // Enviar buffer a la pantalla OLED
    for (uint8_t page = 0; page < 8; page++) {
        SSD1306_WriteCmd(hi2c, 0xB0 + page);
        SSD1306_WriteCmd(hi2c, 0x00);
        SSD1306_WriteCmd(hi2c, 0x10);

        tx_line_buf[0] = 0x40;
        memcpy(&tx_line_buf[1], &oled_buf[page * 128U], 128U);
        if (HAL_I2C_Master_Transmit(hi2c, SSD1306_I2C_ADDR, tx_line_buf, 129, 15) != HAL_OK) {
            oled_ready = 0;
            return;
        }
    }
}
