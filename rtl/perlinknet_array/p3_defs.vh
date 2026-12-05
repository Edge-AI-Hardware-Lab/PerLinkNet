// p3_defs.vh -- Build parameters of the array.
// PerLinkNet: Real-Time Classification of Concurrent Drone Links With a Replicated Classifier Array.

`ifndef P3_DEFS_VH
`define P3_DEFS_VH

`define P3_FCLK_HZ      245760000
`define P3_FS_HZ         61440000
`define P3_CLK_PER_SAMP         4

`define M_CH            128
`define M_CH_LOG          7

`define CH_ROT           64
`define PFB_TAPS          8
`define PFB_CW           18
`define IQ_W             16

`define FRAME_CLKS      512

`define SPEC_DECIM        8
`define SPEC_FRAME_CLKS 4096
`define SPEC_HIST        64
`define SPEC_HIST_LOG     6

`define TILE_T           32
`define TILE_F           32
`define IQ_WIN          256
`define WIN_CLKS    131072

`define NTRK             32
`define NTRK_LOG          5
`define B_MAX            43

`define MERGE_GAP         1
`define MISS_MAX          4
`define NF_ALPHA          6

`ifndef NF_ESC_OCC
`define NF_ESC_OCC       96
`endif
`ifndef NF_ESC_ALPHA
`define NF_ESC_ALPHA      4
`endif

`ifndef SPLIT_W
`define SPLIT_W          40
`endif
`ifndef SPLIT_WD
`define SPLIT_WD          8
`endif
`define THR_HI           24
`define THR_LO           12

`ifndef HOP_DC
`define HOP_DC            2
`endif

`define GAP_RUN_MIN       4

`ifndef GAP_MAX
`define GAP_MAX          32
`endif

`define PFB_XLAT         25

`define N_INST           16
`define N_INST_LOG        5
`define SWEEP_ID  `N_INST
`define D_BUF             4
`define D_BUF_LOG         2

`define DISP_LAT          3

`define DESC_W           64
`define D_NEW            63
`define D_CLOSE          62
`define D_HOP            61
`define D_TRK_H          60
`define D_TRK_L          56
`define D_LO_H           55
`define D_LO_L           49
`define D_HI_H           48
`define D_HI_L           42
`define D_PWR_H          41
`define D_PWR_L          34
`define D_TS_H           31
`define D_TS_L            0

`define LANES             8

`define LANES_LOG         3
`define ACC_W            32
`define ACT_W             8
`define WGT_W             8

`define C_MODEL          16
`define C_AIR            32
`define C_TOTAL          48

`define ACT_BYTES      9216
`define ACT_AW           14
`define AB_TILE0       14'h0000
`define AB_IQ0         14'h0400
`define AB_TILE1       14'h0600
`define AB_IQ1         14'h0A00
`define AB_A           14'h0C00
`define AB_B           14'h1C00
`define AB_V           14'h2400
`define AB_F           14'h2440
`define AB_M1          14'h2480
`define AB_F1          14'h24A0

`define W_WORDS        3694
`define W_AW             12
`define RQ_CHANS        400

`define RQ_AW             9

`define NLAYER           13
`define LAY_AW            4

`define OP_CONV           0
`define OP_GAP            1
`define OP_FC             2
`define OP_FCL            3

`define SCR_W            24
`define LOGIT_W          16

`define CONV_HI         200
`define CONV_LO         120
`define K_STABLE          4

`endif
