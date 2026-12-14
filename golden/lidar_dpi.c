/* DPI-C layer: the UVM scoreboard calls the C reference model through
 * these functions. Scalars only, so no simulator header is needed. */
#include <string.h>
#include "lidar_model.h"

#define MAX_WORDS 80000
#define MAX_BEATS 40000

static lm_cfg_t  g_cfg;
static uint8_t   g_buf[MAX_WORDS * 4];
static int       g_nwords;
static lm_beat_t g_beats[MAX_BEATS];
static lm_state_t g_state;

/* DUT reset: the monitor state and the counters restart. */
void dpi_lm_reset(void) { memset(&g_state, 0, sizeof(g_state)); }

void dpi_lm_fault(int beam, int on) { g_cfg.fault[beam & 255] = (uint8_t)(on != 0); }

/* Expected DUT counters. 0 lost_cols, 1 gaps, 2 reorder, 3 frames,
 * 4 bad_frames, 5 lost_frames, 6 tbl_fault, 7 points. */
unsigned int dpi_lm_stat(int i) {
    switch (i) {
        case 0: return g_state.lost_cols;
        case 1: return g_state.gaps;
        case 2: return g_state.reorder;
        case 3: return g_state.frames;
        case 4: return g_state.bad_frames;
        case 5: return g_state.lost_frames;
        case 6: return g_state.tbl_fault;
        default: return g_state.points;
    }
}

void dpi_lm_cfg(int profile, int ppc, int cpp, int crc_en, int col_shift,
                int n_q4, int bx_q4, int bz_q4) {
    g_cfg.profile = profile;  g_cfg.ppc = ppc;  g_cfg.cpp = cpp;
    g_cfg.crc_en = crc_en;    g_cfg.col_shift = col_shift;
    g_cfg.n_q4 = n_q4;        g_cfg.bx_q4 = bx_q4;  g_cfg.bz_q4 = bz_q4;
}

void dpi_lm_beam(int i, int a, int b, int s) {
    g_cfg.A[i & 255] = a;  g_cfg.B[i & 255] = b;  g_cfg.S[i & 255] = s;
}

void dpi_lm_enc(int k, int ce, int se) {
    g_cfg.ce[k & 2047] = ce;  g_cfg.se[k & 2047] = se;
}

int dpi_lm_expected_words(void) { return lm_expected_words(&g_cfg); }

void dpi_lm_clear(void) { g_nwords = 0; }

void dpi_lm_push(unsigned int w) {
    if (g_nwords >= MAX_WORDS) return;
    uint8_t *p = &g_buf[4 * g_nwords++];
    p[0] = (uint8_t)w;  p[1] = (uint8_t)(w >> 8);
    p[2] = (uint8_t)(w >> 16);  p[3] = (uint8_t)(w >> 24);
}

/* CRC-64 of the first nwords pushed words. */
unsigned long long dpi_lm_crc(int nwords) {
    return lm_crc64(g_buf, (size_t)nwords * 4);
}

/* Run the model on the pushed words. Returns the number of beats. */
int dpi_lm_run(void) {
    return lm_packet(&g_cfg, &g_state, g_buf, (size_t)g_nwords * 4, g_beats);
}

/* flags: bit 0 = last, bit 1 = err */
void dpi_lm_beat(int i, unsigned int *w0, unsigned int *w1, unsigned int *w2,
                 unsigned int *w3, unsigned int *w4, unsigned int *w5, int *flags) {
    const lm_beat_t *b = &g_beats[i];
    *w0 = b->w[0];  *w1 = b->w[1];  *w2 = b->w[2];
    *w3 = b->w[3];  *w4 = b->w[4];  *w5 = b->w[5];
    *flags = b->last | (b->err << 1);
}
