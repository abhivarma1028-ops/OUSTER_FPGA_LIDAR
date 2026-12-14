// C reference model (golden/lidar_model.c) through DPI-C (golden/lidar_dpi.c).
import "DPI-C" function void dpi_lm_cfg(input int profile, input int ppc, input int cpp,
    input int crc_en, input int col_shift, input int n_q4, input int bx_q4, input int bz_q4);
import "DPI-C" function void dpi_lm_beam(input int i, input int a, input int b, input int s);
import "DPI-C" function void dpi_lm_enc(input int k, input int ce, input int se);
import "DPI-C" function int  dpi_lm_expected_words();
import "DPI-C" function void dpi_lm_clear();
import "DPI-C" function void dpi_lm_push(input int unsigned w);
import "DPI-C" function longint unsigned dpi_lm_crc(input int nwords);
import "DPI-C" function int  dpi_lm_run();
import "DPI-C" function void dpi_lm_reset();
import "DPI-C" function void dpi_lm_fault(input int beam, input int on);
import "DPI-C" function int unsigned dpi_lm_stat(input int i);
import "DPI-C" function void dpi_lm_beat(input int i, output int unsigned w0,
    output int unsigned w1, output int unsigned w2, output int unsigned w3,
    output int unsigned w4, output int unsigned w5, output int flags);
