#include "lidar_model.h"
#include <string.h>

#define CF 24   /* coefficient fraction bits */

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint64_t lm_crc64(const uint8_t *buf, size_t len) {
    uint64_t crc = ~0ULL;
    for (size_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xC96C5795D7870F42ULL : (crc >> 1);
    }
    return ~crc;
}

static int words_per_pixel(const lm_cfg_t *cfg) {
    return cfg->profile == LM_PROF_DUAL ? 4 : cfg->profile == LM_PROF_SINGLE ? 3 : 1;
}

int lm_expected_words(const lm_cfg_t *cfg) {
    return 8 + cfg->cpp * (3 + cfg->ppc * words_per_pixel(cfg)) + 8;
}

/* Round to nearest, ties up: add half, then floor. Same as the RTL
 * (add, then arithmetic shift right). */
static int64_t rshift_round(int64_t v) {
    v += (int64_t)1 << (CF - 1);
    return (v >= 0) ? (v >> CF) : -((-v + (((int64_t)1 << CF) - 1)) >> CF);
}

void lm_xyz(const lm_cfg_t *cfg, uint32_t range_mm, int beam, int col,
            int32_t *x, int32_t *y, int32_t *z) {
    if (range_mm == 0) { *x = *y = *z = 0; return; }
    int idx = (col << cfg->col_shift) & 2047;
    int64_t ce = cfg->ce[idx], se = cfg->se[idx];
    int64_t a = cfg->A[beam & 255], b = cfg->B[beam & 255], s = cfg->S[beam & 255];
    int64_t rp = ((int64_t)range_mm << 4) - cfg->n_q4;
    int64_t dx = rshift_round(ce * a - se * b);
    int64_t dy = rshift_round(se * a + ce * b);
    *x = (int32_t)rshift_round(rp * dx + (int64_t)cfg->bx_q4 * ce);
    *y = (int32_t)rshift_round(rp * dy + (int64_t)cfg->bx_q4 * se);
    *z = (int32_t)rshift_round(rp * s + (int64_t)cfg->bz_q4 * ((int64_t)1 << CF));
}

void lm_seq_col(const lm_cfg_t *cfg, lm_state_t *st, uint32_t frame_id, uint32_t meas_id) {
    uint32_t last_col = (2048u >> cfg->col_shift) - 1;
    uint32_t next = (st->prev_meas + 1) & 0xFFFF;
    if (!st->have) {
        st->frame_bad = (meas_id != 0);
    } else if (frame_id == st->prev_frame) {
        if (meas_id == next) {
            /* in order */
        } else if (meas_id > next) {
            st->lost_cols += (meas_id - next) & 0xFFFF;
            st->gaps++;
            st->frame_bad = 1;
        } else {
            st->reorder++;
        }
    } else {
        uint32_t dframe = (frame_id - st->prev_frame) & 0xFFFF;
        uint32_t tail = (st->prev_meas < last_col) ? last_col - st->prev_meas : 0;
        st->frames++;
        if (st->frame_bad || tail != 0) st->bad_frames++;
        st->lost_cols += tail + meas_id;
        if (dframe & 0x8000)      st->reorder++;
        else if (dframe != 1)     st->lost_frames += dframe - 1;
        if (tail + meas_id != 0 || (!(dframe & 0x8000) && dframe != 1)) st->gaps++;
        st->frame_bad = (meas_id != 0);
    }
    st->have = 1;
    st->prev_meas = meas_id;
    st->prev_frame = frame_id;
}

static void make_beat(const lm_cfg_t *cfg, lm_state_t *st, lm_beat_t *o, uint32_t range, uint32_t flags,
                      uint32_t refl, uint32_t signal, uint32_t nir, uint32_t col,
                      int beam, int ret, int col_valid, uint32_t frame_id) {
    int32_t x, y, z;
    /* A point that reads a damaged table entry is not sent as a point. */
    int fault = (range != 0) && cfg->fault[beam & 255];
    int valid = (range != 0) && !fault;
    lm_xyz(cfg, fault ? 0 : range, beam, (int)(col & 0x7FF), &x, &y, &z);
    if (fault) st->tbl_fault++;
    if (valid) st->points++;
    o->w[0] = (uint32_t)x;
    o->w[1] = (uint32_t)y;
    o->w[2] = (uint32_t)z;
    o->w[3] = (range & 0x7FFFF) | ((flags & 0x1F) << 19) | ((refl & 0xFF) << 24);
    o->w[4] = (signal & 0xFFFF) | ((nir & 0xFFFF) << 16);
    o->w[5] = (col & 0x7FF) | ((uint32_t)ret << 11) | ((uint32_t)(beam & 0xFF) << 12) |
              ((uint32_t)valid << 20) | ((uint32_t)col_valid << 21) |
              ((frame_id & 0xFF) << 24);
    o->last = 0;
    o->err = 0;
}

int lm_packet(const lm_cfg_t *cfg, lm_state_t *st, const uint8_t *buf, size_t len, lm_beat_t *out) {
    int nw = (int)(len / 4);
    int expw = lm_expected_words(cfg);
    int wpp = words_per_pixel(cfg);
    int n = 0;

    if (nw == 0) return 0;
    if ((rd32(buf) & 0xFFFF) != 1) return 0;            /* not a lidar packet: dropped */

    /* A short packet: the word that carries the early TLAST is not used. */
    int usable = (nw < expw) ? nw - 1 : expw;
    uint32_t frame_id = rd32(buf) >> 16;
    int pixels_end = 8 + cfg->cpp * (3 + cfg->ppc * wpp);
    int all_pixels = 0;

    for (int c = 0; c < cfg->cpp; c++) {
        int cw = 8 + c * (3 + cfg->ppc * wpp);
        if (cw + 3 > usable) break;
        uint32_t ch = rd32(buf + 4 * (cw + 2));
        uint32_t col = ch & 0xFFFF;
        int col_valid = (ch >> 16) & 1;
        lm_seq_col(cfg, st, frame_id, col);
        for (int p = 0; p < cfg->ppc; p++) {
            int pw = cw + 3 + p * wpp;
            if (pw + wpp > usable) goto done;
            uint32_t w0 = rd32(buf + 4 * pw);
            uint32_t w1 = wpp > 1 ? rd32(buf + 4 * (pw + 1)) : 0;
            uint32_t w2 = wpp > 2 ? rd32(buf + 4 * (pw + 2)) : 0;
            uint32_t w3 = wpp > 3 ? rd32(buf + 4 * (pw + 3)) : 0;
            if (cfg->profile == LM_PROF_DUAL) {
                make_beat(cfg, st, &out[n++], w0 & 0x7FFFF, (w0 >> 19) & 0x1F, w0 >> 24,
                          w2 & 0xFFFF, w3 & 0xFFFF, col, p, 0, col_valid, frame_id);
                make_beat(cfg, st, &out[n++], w1 & 0x7FFFF, (w1 >> 19) & 0x1F, w1 >> 24,
                          w2 >> 16, w3 & 0xFFFF, col, p, 1, col_valid, frame_id);
            } else if (cfg->profile == LM_PROF_SINGLE) {
                make_beat(cfg, st, &out[n++], w0 & 0x7FFFF, (w0 >> 19) & 0x1F, w1 & 0xFF,
                          w1 >> 16, w2 & 0xFFFF, col, p, 0, col_valid, frame_id);
            } else {
                make_beat(cfg, st, &out[n++], (w0 & 0x7FFF) << 3, (w0 >> 15) & 1,
                          (w0 >> 16) & 0xFF, 0, ((w0 >> 24) & 0xFF) << 4, col, p, 0,
                          col_valid, frame_id);
            }
        }
        if (c == cfg->cpp - 1) all_pixels = 1;
    }
done:
    if (all_pixels && usable >= pixels_end) {
        int err;
        if (nw < expw) {
            err = 1;                                    /* cut inside the footer */
        } else {
            uint64_t got = (uint64_t)rd32(buf + 4 * (expw - 2)) |
                           ((uint64_t)rd32(buf + 4 * (expw - 1)) << 32);
            int crc_bad = cfg->crc_en && got != lm_crc64(buf, (size_t)expw * 4 - 8);
            err = crc_bad || nw > expw;
        }
        out[n - 1].last = 1;
        out[n - 1].err = (uint8_t)err;
        if (err) out[n - 1].w[5] |= 1u << 23;
    } else {
        memset(&out[n], 0, sizeof(out[n]));             /* truncated: error marker */
        out[n].w[5] = (1u << 22) | (1u << 23);
        out[n].last = 1;
        out[n].err = 1;
        n++;
    }
    return n;
}
