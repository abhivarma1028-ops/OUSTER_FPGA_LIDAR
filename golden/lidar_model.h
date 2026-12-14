/* lidar_model - bit-exact C reference model of rtl/lidar_core.sv.
 * The same code checks the RTL (cocotb through ctypes, UVM through DPI-C)
 * and will run on the ARM as the software fallback path. */
#ifndef LIDAR_MODEL_H
#define LIDAR_MODEL_H
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { LM_PROF_DUAL = 0, LM_PROF_SINGLE = 1, LM_PROF_LB = 2 };

typedef struct {
    int32_t profile;        /* LM_PROF_* */
    int32_t ppc;            /* pixels per column */
    int32_t cpp;            /* columns per packet */
    int32_t crc_en;
    int32_t col_shift;      /* 0: 2048 columns, 1: 1024, 2: 512 */
    int32_t n_q4;           /* beam origin distance, Q.4 mm */
    int32_t bx_q4;          /* beam_to_lidar[0,3], Q.4 mm */
    int32_t bz_q4;          /* z offset, Q.4 mm */
    int32_t A[256];         /* per beam, Q2.24 */
    int32_t B[256];
    int32_t S[256];
    int32_t ce[2048];       /* per encoder step, Q2.24 */
    int32_t se[2048];
    uint8_t fault[256];     /* 1: the beam table entry has a parity fault */
} lm_cfg_t;

/* State that lives across packets: lost-packet monitor and counters.
 * Clear it with memset at reset. */
typedef struct {
    int32_t  have;
    int32_t  frame_bad;
    uint32_t prev_meas;
    uint32_t prev_frame;
    uint32_t lost_cols;
    uint32_t gaps;
    uint32_t reorder;
    uint32_t frames;
    uint32_t bad_frames;
    uint32_t lost_frames;
    uint32_t tbl_fault;
    uint32_t points;
} lm_state_t;

typedef struct {
    uint32_t w[6];          /* point record words 0..5 */
    uint8_t  last;          /* TLAST */
    uint8_t  err;           /* TUSER */
} lm_beat_t;

/* CRC-64 as used by the sensor (ECMA-182 reflected, init/xorout all ones). */
uint64_t lm_crc64(const uint8_t *buf, size_t len);

/* Number of 32-bit words in a correct packet for this configuration. */
int lm_expected_words(const lm_cfg_t *cfg);

/* One XYZ conversion. Outputs are Q.4 mm. */
void lm_xyz(const lm_cfg_t *cfg, uint32_t range_mm, int beam, int col,
            int32_t *x, int32_t *y, int32_t *z);

/* Process one UDP payload. Writes the beats the RTL sends for it.
 * Returns the number of beats. out must hold 2 * ppc * cpp + 1 beats. */
int lm_packet(const lm_cfg_t *cfg, lm_state_t *st, const uint8_t *buf, size_t len, lm_beat_t *out);

/* Lost-packet monitor: one call per column header (rtl/lidar_seq_mon.sv). */
void lm_seq_col(const lm_cfg_t *cfg, lm_state_t *st, uint32_t frame_id, uint32_t meas_id);

#ifdef __cplusplus
}
#endif
#endif
