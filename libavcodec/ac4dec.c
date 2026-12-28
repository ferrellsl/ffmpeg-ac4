/*
 * AC-4 Audio Decoder
 *
 * Copyright (c) 2019 Paul B Mahol
 *
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#include "libavutil/avassert.h"
#include "libavutil/tx.h"
#include "libavutil/channel_layout.h"
#include "libavutil/crc.h"
#include "libavutil/float_dsp.h"
#include "libavutil/intmath.h"
#include "libavutil/intreadwrite.h"
#include "libavutil/mathematics.h"
#include "libavutil/thread.h"
#include "libavutil/qsort.h"
#include "libavutil/mem.h"
#include "libavutil/mem_internal.h"
#include "libavutil/opt.h"

#include "ac4dec_data.h"
#include "avcodec.h"
#include "codec_internal.h"
#include "decode.h"
#include "get_bits.h"
#include "internal.h"
#include "kbdwin.h"
#include "unary.h"
#include "vlc.h"

/* After a longer gap in the sequence the decoder starts again at the next I-frame. */
#define MAX_CONCEALED_FRAMES 4

typedef struct EMDFInfo {
    int     version;
    int     key_id;
    int     substream_index;
} EMDFInfo;

typedef struct SubstreamChannelParameters {
    uint8_t long_frame;
    uint8_t transf_length_idx[2];
    int     transf_length[2];

    uint8_t different_framing;
    uint8_t max_sfb_side[2];
    uint8_t max_sfb[2];
    uint8_t scale_factor_grouping[16];

    uint8_t num_windows;
    uint8_t num_window_groups;
    uint8_t window_to_group[16];
    uint8_t num_win_in_group[16];

    uint8_t dual_maxsfb;
    uint8_t side_limited;
    uint8_t side_channel;
} SubstreamChannelParameters;

/* The control data of the tools that work in the QMF domain, as parsed. It is kept apart from the
 * state of the decoder because it has to wait for the signal it belongs to: see delay_control(). */
typedef struct ChannelControl {
    int     master_reset;
    int     master_config;      ///< what sbg_master was built from, 0: nothing
    int     num_sbg_master;
    int     num_sb_aspx;
    int     num_sbg_noise;
    int     num_sbg_sig_highres;
    int     num_sbg_sig_lowres;
    int     sba;
    int     sbx;
    int     sbz;

    int     aspx_int_class;
    int     aspx_num_noise;
    int     aspx_num_noise_prev;
    int     aspx_num_rel_left;
    int     aspx_num_rel_right;
    int     aspx_num_env;
    int     aspx_num_env_prev;
    int     aspx_freq_res[5];
    int     aspx_var_bord_left;
    int     aspx_var_bord_right;
    int     aspx_rel_bord_left[4];
    int     aspx_rel_bord_right[4];
    int     aspx_tsg_ptr;
    int     aspx_tsg_ptr_prev;

    int     aspx_qmode_env;
    int     aspx_sig_delta_dir[8];
    int     aspx_noise_delta_dir[2];
    int     aspx_tna_mode[16];
    int     aspx_tna_mode_prev[16];
    int     aspx_add_harmonic[24];
    int     aspx_fic_used_in_sfb[24];
    int     aspx_tic_used_in_slot[16];
    int     aspx_xover_subband_offset;
    int     aspx_present;                ///< A-SPX data was decoded for this frame
    int     aspx_balance;

    uint8_t atsg_freqres[5];
    int     atsg_sig[6];
    int     atsg_noise[3];
    int     previous_stop_pos;

    int     sbg_noise[6];
    int     sbg_sig_lowres[24];
    int     sbg_sig_highres[24];
    int     sbg_lim[32];
    int     sbg_patches[6];
    int     sbg_patch_num_sb[6];
    int     sbg_patch_start_sb[6];
    int     sbg_master[24];

    int     num_sbg_sig[5];
    int     sbg_sig[5][24];
    int     num_sbg_patches;
    int     num_sbg_lim;

    int     aspx_data[2][5][64];

    int     acpl_interpolation_type;
    int     acpl_num_param_sets_cod;
    int     acpl_param_timeslot[2];
    int     acpl_data[11][2][16];       ///< Huffman-decoded values (cb_off removed), per data type and parameter set
    int     acpl_diff_type[11][2];      ///< 0: coded across frequency, 1: across time
} ChannelControl;

typedef struct SubstreamControl {
    int     channel_mode;
    int     codec_mode;

    int     aspx_quant_mode_env;
    int     aspx_start_freq;
    int     aspx_stop_freq;
    int     aspx_master_freq_scale;
    int     aspx_interpolation;
    int     aspx_preflat;
    int     aspx_limiter;
    int     aspx_noise_sbg;
    int     aspx_num_env_bits_fixfix;
    int     aspx_freq_res_mode;

    int     acpl_param_band;
    int     acpl_num_param_bands_id;
    int     acpl_quant_mode[2];

    uint8_t compand_on[5];
    int     compand_avg;
    int     compand_sync;

    int     immersive_codec_mode;
    uint8_t ajcc_no_dt;
    uint8_t ajcc_num_param_bands_id;
    int     ajcc_core_mode;
    uint8_t ajcc_qm_ab;
    uint8_t ajcc_qm_dw;
    uint8_t ajcc_interpolation_type[2]; ///< left, right
    uint8_t ajcc_nps[2];
    uint8_t ajcc_param_timeslot[2][2];
    int     ajcc_data[14][2][15];       ///< Huffman-decoded values by AJCC_* set and parameter set
    uint8_t ajcc_diff_type[14][2];
} SubstreamControl;

typedef struct DelayedControl {
    SubstreamControl ss;
    ChannelControl   ch[12];
} DelayedControl;

typedef struct SubstreamChannel {
    SubstreamChannelParameters scp;
    ChannelControl ctl;

    int     sap_mode;

    int     N_prev;

    uint8_t ms_used[16][128];
    uint8_t sap_coeff_used[16][128];
    int     dpcm_alpha_q[16][128];

    int     delta_code_time;

    int     num_sec_lsf[16];
    int     num_sec[16];
    uint8_t sfb_cb[16][128];
    uint8_t sect_cb[16][128];
    int     sect_start[16][128];
    int     sect_end[16][128];
    int     sect_sfb_offset[16][128];

    int16_t quant_spec[2048];
    float   scaled_spec[2048];
    float   spec_reord[2048];
    int16_t offset2sfb[2048];
    uint8_t offset2g[2048];
    int     win_offset[16];
    DECLARE_ALIGNED(32, float, overlap)[4096];

    int     max_quant_idx[16][128];
    int     dpcm_sf[16][128];
    int     dpcm_snf[16][128];
    int     snf_data_exists;

    float   sf_gain[16][128];

    int     aspx_qmode_env_prev;
    uint8_t freqres_last_prev;               ///< frequency resolution of the previous interval's last envelope
    int     qscf_noise_prev[2][64];
    int     qscf_sig_sbg[5][64];
    int     qscf_sig_sbg_prev[5][64];
    int     qscf_noise_sbg[2][64];
    float   scf_noise_sbg[2][64];
    float   scf_sig_sbg[5][64];
    float   scf_sig_sb[5][64];
    float   scf_noise_sb[5][64];

    float   gain_vec[64];
    float   chirp_arr[6];
    float   chirp_arr_prev[6];
    float   est_sig_sb[5][64];
    float   sine_idx_sb[5][64];
    uint64_t sine_prev;                 ///< QMF subbands with a tone in the last envelope of the previous interval
    float   sine_area_sb[5][64];
    float   sine_lev_sb[5][64];
    float   noise_lev_sb[5][64];
    float   sig_gain_sb[5][64];
    float   max_sig_gain_sbg[5][64];
    float   max_sig_gain_sb[5][64];
    float   noise_lev_sb_lim[5][64];
    float   sig_gain_sb_lim[5][64];
    float   boost_fact_sbg[5][64];
    float   boost_fact_sb[5][64];
    float   sig_gain_sb_adj[5][64];
    float   noise_lev_sb_adj[5][64];
    float   sine_lev_sb_adj[5][64];

    int     sine_idx_last;              ///< index in the last time slot of the previous interval
    int     noise_idx_last[64];

    int     acpl_q_prev[11][16];        ///< last quantized parameter set, for time-differential decoding

    /* A-CPL module state (TS 103 190-1 5.7.7), kept in the module's first input channel */
    float   acpl_alpha_prev[64];        ///< dequantized alpha per QMF subband, end of the previous frame
    float   acpl_beta_prev[64];
    DECLARE_ALIGNED(32, float, acpl_xhist)[2][19][64]; ///< decorrelator input after the delay of each subband (re, im)
    DECLARE_ALIGNED(32, float, acpl_yhist)[2][7][64];  ///< decorrelator output, the last 7 QMF time slots
    float   acpl_peak_decay[15];        ///< transient ducker state
    float   acpl_smooth[15];
    float   acpl_smooth_peak_diff[15];

    DECLARE_ALIGNED(32, float, pcm)[1312 + 2048]; ///< frame alignment delay line, then the new samples

    DECLARE_ALIGNED(32, float, qmf_filt)[640 - 64];    ///< the last inputs of the QMF analysis, newest first
    DECLARE_ALIGNED(32, float, qsyn_filt)[1280 - 128]; ///< the same for the synthesis
    DECLARE_ALIGNED(32, float, Q)[2][42][64]; ///< the last ts_offset_hfgen slots are of the next frame
    DECLARE_ALIGNED(32, float, Q_low)[2][42][64];
    DECLARE_ALIGNED(32, float, Q_low_prev)[2][42][64];
    DECLARE_ALIGNED(32, float, Q_low_ext)[2][42][64];
    DECLARE_ALIGNED(32, float, Q_high)[2][42][64];
    DECLARE_ALIGNED(32, float, cov)[64][3][3][2];
    DECLARE_ALIGNED(32, float, alpha0)[64][2];
    DECLARE_ALIGNED(32, float, alpha1)[64][2];
    DECLARE_ALIGNED(32, float, Y)[2][42][64];
    DECLARE_ALIGNED(32, float, Y_prev)[2][42][64];
    DECLARE_ALIGNED(32, float, qmf_sine)[2][42][64];
    DECLARE_ALIGNED(32, float, qmf_noise)[2][42][64];
    uint64_t sine_over_fic[42];         ///< subbands of Y where a tone replaces the waveform-coded lines, per slot
} SubstreamChannel;

/* advanced joint channel coding: the signals within a frame */
typedef struct AJCCBuffers {
    DECLARE_ALIGNED(32, float, x)[5][2][42][64];
    DECLARE_ALIGNED(32, float, w)[2][2][42][64];
    DECLARE_ALIGNED(32, float, y)[6][2][42][64];
    DECLARE_ALIGNED(32, float, z)[5][2][42][64];
} AJCCBuffers;

typedef struct Substream {
    SubstreamControl ctl;

    uint8_t mode_2ch;
    uint8_t chel_matsel;

    uint8_t coding_config;
    uint8_t mdct_stereo_proc[3];
    float   matrix_stereo[16][128][2][2];
    float   alpha_q[16][128];

    int     spec_frontend_l;
    int     spec_frontend_r;

    /* immersive_channel_element: the core tracks are in ssch[0..4] (A-E) and for ASPX_ACPL_x
     * ssch[7..8] (F, G); A-CPL and A-JCC leave the output channels in ssch[] by speaker index
     * (TS 103 190-2 table A.27): L R C Ls Rs Lb Rb Tfl Tfr Tbl Tbr LFE */
    uint8_t use_sap_add_ch;
    int     ajcc_core_mode_prev;        ///< -1 until the first frame
    int     ajcc_q_prev[14][15];        ///< last quantized parameter set, for DIFF_TIME
    float   ajcc_param_prev[2][25][64]; ///< d0-d9, w0-w14 per subband at the end of the last frame

    float   matrix_mc[5][16][128][2][2]; ///< chparam_info() parameters of a 3-, 4- or 5-channel data

    /* allocated for the channel mode, reset_substream() keeps them */
    SubstreamChannel *ssch;
    int               nb_ssch;
    AJCCBuffers      *ajcc;             ///< only for immersive channel modes
} Substream;

typedef struct PresentationSubstreamInfo {
    int     alternative;
    int     pres_ndot;
    int     substream_index;
} PresentationSubstreamInfo;

typedef struct SubstreamInfo {
    int     channel_mode;
    int     substream_index;
    int     hsf_ext_substream_index;
    int     sf_multiplier;
    int     bitrate_indicator;
    int     add_ch_base;
    int     iframe[4];
    int     back_channels_present;
    int     centre_present;
    int     top_channels_present;
} SubstreamInfo;

typedef struct SubstreamGroupInfo {
    int           channel_coded;
    SubstreamInfo ssinfo;
    int n_lf_substreams;
    int frame_rate_factor;          ///< of the presentation that the group belongs to
} SubstreamGroupInfo;

typedef struct PresentationInfo {
    int     single_substream;
    int     enable_presentation;
    int     presentation_config;
    int     presentation_version;
    int     add_emdf_substreams;
    int     n_add_emdf_substreams;
    int     n_substream_groups;
    int     group_index;            ///< group with the main audio
    int     mdcompat;
    int     presentation_id;                ///< -1: none signalled
    int     multiplier;
    int     multiplier_bit;
    int     pre_virtualized;
    int     frame_rate_factor;
    int     frame_rate_fraction;
    int     multi_pid;
    int     hsf_ext;
    EMDFInfo emdf[32];
    PresentationSubstreamInfo psinfo;
    SubstreamInfo ssinfo;
} PresentationInfo;

#define RS_TAPS   32       ///< of the filter of the sample rate converter
#define RS_PHASES 1024

#define MAX_CUTS 16

typedef struct AC4Cut {
    int64_t start, end;
    int     skip;                           ///< exported as skip if it takes a whole frame
    uint8_t reason;                         ///< of AV_PKT_DATA_SKIP_SAMPLES
} AC4Cut;

typedef struct AC4DecodeContext {
    AVClass        *class;                  ///< class for AVOptions
    AVCodecContext *avctx;                  ///< parent context
    AVFloatDSPContext *fdsp;
    GetBitContext   gbc;                    ///< bitstream reader

    int             target_presentation;
    int             selected_id;            ///< presentation_id of the presentation decoded last, or -1
    int             channel_mode;       ///< of the last frame
    int             back_channels_present;
    int             top_channels_present;
    int             substream_index;
    /* the presentations of the last frame that can be decoded, with the substream of their audio */
    struct {
        int id, substream_index;
    } last_presentation[8];
    int             nb_last_presentations;
    AVChannelLayout downmix_layout;          ///< requested downmix of immersive streams
    int             immersive_output;        ///< IMMERSIVE_OUT_*

    int             version;
    int             sequence_counter;
    int             sequence_counter_prev;
    int             wait_frames;
    int             nb_wait_frames;
    int             fs_index;
    int             frame_rate_index;
    int             frame_len_base;
    int             frame_len_base_idx;
    AVRational      resampling_ratio;
    int             rs_out5;                ///< samples output in 5 frames, or 0 without resampling
    int             rs_phase;               ///< t of TS 103 190-2 5.11, -1 before the first frame
    float           rs_cutoff;              ///< of the filter in rs_filter
    int             drain_samples;          ///< still to output at the end of the stream
    int             draining;               ///< before a restart, drain_samples come first
    int             skip_latency;           ///< the next output is the first since a restart
    int             latency;                ///< decoder_latency() at the last restart
    /* what is left out of the output: the latency at the start, and the skip, the padding and the
     * discard flag of packets. Counted from the start of the next frame, as the latency of the
     * decoder puts the audio of a packet in the frames after it. */
    AC4Cut          cut[MAX_CUTS];
    int             nb_cuts;
    /* the last timestamp of a packet, and the samples from there to the start of the next frame,
     * with those left out and those of lost frames */
    int64_t         anchor_pts;
    int64_t         anchor_samples;
    const uint8_t  *next_sync_frame;        ///< in the packet, after the one decoded last
    int64_t         packet_pts;             ///< timestamp of the packet
    int64_t         packet_samples;         ///< from the start of the packet to the current frame
    int             packet_phase;           ///< like rs_phase, also for frames that aren't decoded
    int             packet_counter;         ///< sequence counter of the frame before in the packet, or 0
    int             packet_rate_index;      ///< and its frame_rate_index
    int             packet_scheduled;       ///< the cuts of the packet are in cut
    int64_t         packet_skip;            ///< to skip from the start of the packet
    int             packet_skip_reason;
    int             num_qmf_timeslots;
    int             num_aspx_timeslots;
    int             num_ts_in_ats;
    int             ts_offset_hfgen;
    int             pcm_delay;              ///< d_pcm of TS 103 190-1 table 188
    int             control_delay;          ///< d_ctrl, in frames
    int             control_pos;
    int             iframe_global;
    int             have_iframe;            ///< the state is that of the previous frame
    int             left_out;               ///< frames after it needed an I-frame and weren't decoded
    int             unsupported;            ///< the last I-frame uses something not implemented
    int             nb_presentations;
    int             payload_base;
    int             short_program_id;
    int             nb_substreams;
    int             total_groups;
    int             substream_size[32];

    DECLARE_ALIGNED(32, float, winl)[2048];
    DECLARE_ALIGNED(32, float, winr)[2048];

    PresentationInfo   pinfo[8];
    SubstreamGroupInfo ssgroup[8];
    Substream          substream;
    DelayedControl     control[4];

    DECLARE_ALIGNED(32, float, render_pcm)[12][2048];
    DECLARE_ALIGNED(32, float, rs_filter)[RS_PHASES + 1][RS_TAPS];
    /* the last RS_TAPS samples, then a frame, and a sample that the filter reads with weight 0
     * when an output sample falls on the last of the frame */
    DECLARE_ALIGNED(32, float, rs_in)[12][RS_TAPS + 2048 + 1];

    /* set at init only: ac4_decode_frame() doesn't save what follows */
    DECLARE_ALIGNED(32, float, kbd_window)[8][5][2048];
    av_tx_fn           tx_fn[8][5];
    AVTXContext       *tx_ctx[8][5];

    float              quant_lut[8192];

    /* the input position and filter phase of each output sample, for the values in rs_pos_key; they
     * are worked out again when those change */
    int                rs_pos_key[4];
    uint16_t           rs_pos[2048], rs_pos_phase[2048];

    av_tx_fn           qmf_tx_fn;              ///< inverse MDCT of 64 subbands for the QMF filter banks
    AVTXContext       *qmf_tx_ctx;
} AC4DecodeContext;

enum ImmersiveCodecMode {
    ICM_SCPL,
    ICM_ASPX_SCPL,
    ICM_ASPX_ACPL_1,
    ICM_ASPX_ACPL_2,
    ICM_ASPX_AJCC,
};

enum ImmersiveOutput {
    IMMERSIVE_OUT_5_1,      ///< render to 5.1 (TS 103 190-2 table 43)
    IMMERSIVE_OUT_7_1,      ///< render to 7.1 (table 40)
    IMMERSIVE_OUT_TOP,      ///< the decoded channels, up to 7.1.4
};

/* parameter sets of ajcc_data() */
enum AJCCSet {
    AJCC_ALPHA1, AJCC_ALPHA2,
    AJCC_BETA1,  AJCC_BETA2,
    AJCC_DRY1, AJCC_DRY2, AJCC_DRY3, AJCC_DRY4,
    AJCC_WET1, AJCC_WET2, AJCC_WET3, AJCC_WET4, AJCC_WET5, AJCC_WET6,
};

enum StereoMode {
    SM_LEVEL,
    SM_BALANCE,
};

enum DataType {
    DT_SIGNAL,
    DT_NOISE,
};

enum SpectralFrontend {
    SF_ASF,
    SF_SSF,
};

enum HCBType {
    F0,
    DF,
    DT,
};

enum CodecMode {
    CM_SIMPLE,
    CM_ASPX,
    CM_ASPX_ACPL_1,
    CM_ASPX_ACPL_2,
    CM_ASPX_ACPL_3,
};

enum IntervalClass {
    FIXFIX,
    FIXVAR,
    VARFIX,
    VARVAR,
};

enum ACPLDataType {
    ALPHA1,
    ALPHA2,
    BETA1,
    BETA2,
    BETA3,
    GAMMA1,
    GAMMA2,
    GAMMA3,
    GAMMA4,
    GAMMA5,
    GAMMA6,
};

static const AVRational resampling_ratios[] = {
    {25025, 24000},
    {25, 24},
    {15, 16},
    {25025, 24000},
    {25, 24},
    {25025, 24000},
    {25, 24},
    {15, 16},
    {25025, 24000},
    {25, 24},
    {15, 16},
    {25025, 24000},
    {25, 24},
    {1, 1},
    {1, 1},
    {1, 1},
};

/* TS 103 190-1 table 188 by frame_rate_index: the delay of the PCM signal in samples, and the delay
 * in frames of the control data of the QMF domain tools that lines up with it */
static const uint16_t frame_alignment[16][2] = {
    {  288, 1 }, {  288, 1 }, {  352, 1 }, {   96, 1 }, {   96, 1 }, {  960, 2 }, {  960, 2 }, { 1056, 2 },
    {  672, 2 }, {  672, 2 }, { 1312, 4 }, {  864, 4 }, {  864, 4 }, {  352, 1 }, {  352, 1 }, {  352, 1 },
};

static const uint8_t channel_mode_nb_channels[] = {
    1, 2, 3, 5, 6, 7, 8, 7, 8, 7, 8, 11, 12, 13, 14, 24, 0
};

static const uint64_t channel_mode_layouts[] = {
    AV_CH_LAYOUT_MONO,
    AV_CH_LAYOUT_STEREO,
    AV_CH_LAYOUT_SURROUND,
    AV_CH_LAYOUT_5POINT0,
    AV_CH_LAYOUT_5POINT1,
    AV_CH_LAYOUT_7POINT0,
    AV_CH_LAYOUT_7POINT1,
    AV_CH_LAYOUT_7POINT0_FRONT,
    AV_CH_LAYOUT_7POINT0_FRONT|AV_CH_LOW_FREQUENCY,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
};

typedef struct AC4VLC {
    const VLCElem *table;
    int bits;
} AC4VLC;

static AC4VLC channel_mode_vlc;
static AC4VLC bitrate_indicator_vlc;
static AC4VLC scale_factors_vlc;
static AC4VLC snf_vlc;
static AC4VLC asf_codebook_vlc[11];
static AC4VLC acpl_codebook_vlc[4][2][3];
static AC4VLC ajcc_codebook_vlc[2][2][3];
static AC4VLC aspx_int_class_vlc;
static AC4VLC aspx_codebook_signal_vlc[2][2][3];
static AC4VLC aspx_codebook_noise_vlc[2][3];

/* All the VLC tables share one buffer; they are the same for every decoder. */
static VLCElem vlc_buf[53350];

static av_cold void init_vlc(AC4VLC *vlc, VLCInitState *state, int bits, int nb_codes,
                             const void *lens, const void *codes, int codes_size)
{
    vlc->bits  = bits;
    vlc->table = ff_vlc_init_tables(state, bits, nb_codes, lens, 1, 1,
                                    codes, codes_size, codes_size, 0);
}

#define INIT_VLC(vlc, bits, nb_codes, lens, lens_wrap, lens_size,              \
                 codes, codes_wrap, codes_size)                                \
    init_vlc(vlc, &state, bits, nb_codes, lens, codes, codes_size)

static av_cold void acpl_init_static_data(void);

static av_cold void ac4_init_static_data(void)
{
    acpl_init_static_data();
    VLCInitState state = VLC_INIT_STATE(vlc_buf);

    INIT_VLC(&channel_mode_vlc, 9, sizeof(channel_mode_bits),
             channel_mode_bits, 1, 1, channel_mode_codes, 2, 2);
    INIT_VLC(&bitrate_indicator_vlc, 5, sizeof(bitrate_indicator_bits),
             bitrate_indicator_bits, 1, 1, bitrate_indicator_codes, 1, 1);
    INIT_VLC(&scale_factors_vlc, 9, sizeof(scale_factors_bits),
             scale_factors_bits, 1, 1, scale_factors_codes, 1, 1);
    INIT_VLC(&snf_vlc, 6, sizeof(snf_bits),
             snf_bits, 1, 1, snf_codes, 1, 1);

    INIT_VLC(&asf_codebook_vlc[0], 9, sizeof(asf_codebook_1_bits),
             asf_codebook_1_bits, 1, 1, asf_codebook_1_codes, 1, 1);
    INIT_VLC(&asf_codebook_vlc[1], 9, sizeof(asf_codebook_2_bits),
             asf_codebook_2_bits, 1, 1, asf_codebook_2_codes, 1, 1);
    INIT_VLC(&asf_codebook_vlc[2], 9, sizeof(asf_codebook_3_bits),
             asf_codebook_3_bits, 1, 1, asf_codebook_3_codes, 1, 1);
    INIT_VLC(&asf_codebook_vlc[3], 9, sizeof(asf_codebook_4_bits),
             asf_codebook_4_bits, 1, 1, asf_codebook_4_codes, 1, 1);
    INIT_VLC(&asf_codebook_vlc[4], 9, sizeof(asf_codebook_5_bits),
             asf_codebook_5_bits, 1, 1, asf_codebook_5_codes, 1, 1);
    INIT_VLC(&asf_codebook_vlc[5], 9, sizeof(asf_codebook_6_bits),
             asf_codebook_6_bits, 1, 1, asf_codebook_6_codes, 1, 1);
    INIT_VLC(&asf_codebook_vlc[6], 9, sizeof(asf_codebook_7_bits),
             asf_codebook_7_bits, 1, 1, asf_codebook_7_codes, 1, 1);
    INIT_VLC(&asf_codebook_vlc[7], 9, sizeof(asf_codebook_8_bits),
             asf_codebook_8_bits, 1, 1, asf_codebook_8_codes, 1, 1);
    INIT_VLC(&asf_codebook_vlc[8], 9, sizeof(asf_codebook_9_bits),
             asf_codebook_9_bits, 1, 1, asf_codebook_9_codes, 1, 1);
    INIT_VLC(&asf_codebook_vlc[9], 9, sizeof(asf_codebook_10_bits),
             asf_codebook_10_bits, 1, 1, asf_codebook_10_codes, 1, 1);
    INIT_VLC(&asf_codebook_vlc[10], 9, sizeof(asf_codebook_11_bits),
             asf_codebook_11_bits, 1, 1, asf_codebook_11_codes, 1, 1);

    INIT_VLC(&aspx_int_class_vlc, 5, sizeof(aspx_int_class_bits),
             aspx_int_class_bits, 1, 1, aspx_int_class_codes, 1, 1);

    INIT_VLC(&aspx_codebook_signal_vlc[0][0][0], 9, sizeof(aspx_hcb_env_level_15_f0_bits),
             aspx_hcb_env_level_15_f0_bits, 1, 1, aspx_hcb_env_level_15_f0_codes, 4, 4);
    INIT_VLC(&aspx_codebook_signal_vlc[0][0][1], 9, sizeof(aspx_hcb_env_level_15_df_bits),
             aspx_hcb_env_level_15_df_bits, 1, 1, aspx_hcb_env_level_15_df_codes, 4, 4);
    INIT_VLC(&aspx_codebook_signal_vlc[0][0][2], 9, sizeof(aspx_hcb_env_level_15_dt_bits),
             aspx_hcb_env_level_15_dt_bits, 1, 1, aspx_hcb_env_level_15_dt_codes, 4, 4);

    INIT_VLC(&aspx_codebook_signal_vlc[0][1][0], 9, sizeof(aspx_hcb_env_level_30_f0_bits),
             aspx_hcb_env_level_30_f0_bits, 1, 1, aspx_hcb_env_level_30_f0_codes, 4, 4);
    INIT_VLC(&aspx_codebook_signal_vlc[0][1][1], 9, sizeof(aspx_hcb_env_level_30_df_bits),
             aspx_hcb_env_level_30_df_bits, 1, 1, aspx_hcb_env_level_30_df_codes, 4, 4);
    INIT_VLC(&aspx_codebook_signal_vlc[0][1][2], 9, sizeof(aspx_hcb_env_level_30_dt_bits),
             aspx_hcb_env_level_30_dt_bits, 1, 1, aspx_hcb_env_level_30_dt_codes, 4, 4);

    INIT_VLC(&aspx_codebook_signal_vlc[1][0][0], 9, sizeof(aspx_hcb_env_balance_15_f0_bits),
             aspx_hcb_env_balance_15_f0_bits, 1, 1, aspx_hcb_env_balance_15_f0_codes, 4, 4);
    INIT_VLC(&aspx_codebook_signal_vlc[1][0][1], 9, sizeof(aspx_hcb_env_balance_15_df_bits),
             aspx_hcb_env_balance_15_df_bits, 1, 1, aspx_hcb_env_balance_15_df_codes, 4, 4);
    INIT_VLC(&aspx_codebook_signal_vlc[1][0][2], 9, sizeof(aspx_hcb_env_balance_15_dt_bits),
             aspx_hcb_env_balance_15_dt_bits, 1, 1, aspx_hcb_env_balance_15_dt_codes, 4, 4);

    INIT_VLC(&aspx_codebook_signal_vlc[1][1][0], 9, sizeof(aspx_hcb_env_balance_30_f0_bits),
             aspx_hcb_env_balance_30_f0_bits, 1, 1, aspx_hcb_env_balance_30_f0_codes, 2, 2);
    INIT_VLC(&aspx_codebook_signal_vlc[1][1][1], 9, sizeof(aspx_hcb_env_balance_30_df_bits),
             aspx_hcb_env_balance_30_df_bits, 1, 1, aspx_hcb_env_balance_30_df_codes, 4, 4);
    INIT_VLC(&aspx_codebook_signal_vlc[1][1][2], 9, sizeof(aspx_hcb_env_balance_30_dt_bits),
             aspx_hcb_env_balance_30_dt_bits, 1, 1, aspx_hcb_env_balance_30_dt_codes, 2, 2);

    INIT_VLC(&aspx_codebook_noise_vlc[0][0], 9, sizeof(aspx_hcb_noise_level_f0_bits),
             aspx_hcb_noise_level_f0_bits, 1, 1, aspx_hcb_noise_level_f0_codes, 2, 2);
    INIT_VLC(&aspx_codebook_noise_vlc[0][1], 9, sizeof(aspx_hcb_noise_level_df_bits),
             aspx_hcb_noise_level_df_bits, 1, 1, aspx_hcb_noise_level_df_codes, 4, 4);
    INIT_VLC(&aspx_codebook_noise_vlc[0][2], 9, sizeof(aspx_hcb_noise_level_dt_bits),
             aspx_hcb_noise_level_dt_bits, 1, 1, aspx_hcb_noise_level_dt_codes, 2, 2);

    INIT_VLC(&aspx_codebook_noise_vlc[1][0], 9, sizeof(aspx_hcb_noise_balance_f0_bits),
             aspx_hcb_noise_balance_f0_bits, 1, 1, aspx_hcb_noise_balance_f0_codes, 2, 2);
    INIT_VLC(&aspx_codebook_noise_vlc[1][1], 9, sizeof(aspx_hcb_noise_balance_df_bits),
             aspx_hcb_noise_balance_df_bits, 1, 1, aspx_hcb_noise_balance_df_codes, 2, 2);
    INIT_VLC(&aspx_codebook_noise_vlc[1][2], 9, sizeof(aspx_hcb_noise_balance_dt_bits),
             aspx_hcb_noise_balance_dt_bits, 1, 1, aspx_hcb_noise_balance_dt_codes, 2, 2);

    INIT_VLC(&ajcc_codebook_vlc[0][0][0], 9, sizeof(ajcc_hcb_dry_fine_f0_bits),
             ajcc_hcb_dry_fine_f0_bits, 1, 1, ajcc_hcb_dry_fine_f0_codes, 4, 4);
    INIT_VLC(&ajcc_codebook_vlc[0][0][1], 9, sizeof(ajcc_hcb_dry_fine_df_bits),
             ajcc_hcb_dry_fine_df_bits, 1, 1, ajcc_hcb_dry_fine_df_codes, 4, 4);
    INIT_VLC(&ajcc_codebook_vlc[0][0][2], 9, sizeof(ajcc_hcb_dry_fine_dt_bits),
             ajcc_hcb_dry_fine_dt_bits, 1, 1, ajcc_hcb_dry_fine_dt_codes, 4, 4);
    INIT_VLC(&ajcc_codebook_vlc[0][1][0], 9, sizeof(ajcc_hcb_dry_coarse_f0_bits),
             ajcc_hcb_dry_coarse_f0_bits, 1, 1, ajcc_hcb_dry_coarse_f0_codes, 4, 4);
    INIT_VLC(&ajcc_codebook_vlc[0][1][1], 9, sizeof(ajcc_hcb_dry_coarse_df_bits),
             ajcc_hcb_dry_coarse_df_bits, 1, 1, ajcc_hcb_dry_coarse_df_codes, 4, 4);
    INIT_VLC(&ajcc_codebook_vlc[0][1][2], 9, sizeof(ajcc_hcb_dry_coarse_dt_bits),
             ajcc_hcb_dry_coarse_dt_bits, 1, 1, ajcc_hcb_dry_coarse_dt_codes, 4, 4);
    INIT_VLC(&ajcc_codebook_vlc[1][0][0], 9, sizeof(ajcc_hcb_wet_fine_f0_bits),
             ajcc_hcb_wet_fine_f0_bits, 1, 1, ajcc_hcb_wet_fine_f0_codes, 4, 4);
    INIT_VLC(&ajcc_codebook_vlc[1][0][1], 9, sizeof(ajcc_hcb_wet_fine_df_bits),
             ajcc_hcb_wet_fine_df_bits, 1, 1, ajcc_hcb_wet_fine_df_codes, 4, 4);
    INIT_VLC(&ajcc_codebook_vlc[1][0][2], 9, sizeof(ajcc_hcb_wet_fine_dt_bits),
             ajcc_hcb_wet_fine_dt_bits, 1, 1, ajcc_hcb_wet_fine_dt_codes, 4, 4);
    INIT_VLC(&ajcc_codebook_vlc[1][1][0], 9, sizeof(ajcc_hcb_wet_coarse_f0_bits),
             ajcc_hcb_wet_coarse_f0_bits, 1, 1, ajcc_hcb_wet_coarse_f0_codes, 4, 4);
    INIT_VLC(&ajcc_codebook_vlc[1][1][1], 9, sizeof(ajcc_hcb_wet_coarse_df_bits),
             ajcc_hcb_wet_coarse_df_bits, 1, 1, ajcc_hcb_wet_coarse_df_codes, 4, 4);
    INIT_VLC(&ajcc_codebook_vlc[1][1][2], 9, sizeof(ajcc_hcb_wet_coarse_dt_bits),
             ajcc_hcb_wet_coarse_dt_bits, 1, 1, ajcc_hcb_wet_coarse_dt_codes, 4, 4);

    INIT_VLC(&acpl_codebook_vlc[0][1][0], 9, sizeof(acpl_hcb_alpha_coarse_f0_bits),
             acpl_hcb_alpha_coarse_f0_bits, 1, 1, acpl_hcb_alpha_coarse_f0_codes, 2, 2);
    INIT_VLC(&acpl_codebook_vlc[0][1][1], 9, sizeof(acpl_hcb_alpha_coarse_df_bits),
             acpl_hcb_alpha_coarse_df_bits, 1, 1, acpl_hcb_alpha_coarse_df_codes, 4, 4);
    INIT_VLC(&acpl_codebook_vlc[0][1][2], 9, sizeof(acpl_hcb_alpha_coarse_dt_bits),
             acpl_hcb_alpha_coarse_dt_bits, 1, 1, acpl_hcb_alpha_coarse_dt_codes, 4, 4);

    INIT_VLC(&acpl_codebook_vlc[0][0][0], 9, sizeof(acpl_hcb_alpha_fine_f0_bits),
             acpl_hcb_alpha_fine_f0_bits, 1, 1, acpl_hcb_alpha_fine_f0_codes, 2, 2);
    INIT_VLC(&acpl_codebook_vlc[0][0][1], 9, sizeof(acpl_hcb_alpha_fine_df_bits),
             acpl_hcb_alpha_fine_df_bits, 1, 1, acpl_hcb_alpha_fine_df_codes, 4, 4);
    INIT_VLC(&acpl_codebook_vlc[0][0][2], 9, sizeof(acpl_hcb_alpha_fine_dt_bits),
             acpl_hcb_alpha_fine_dt_bits, 1, 1, acpl_hcb_alpha_fine_dt_codes, 4, 4);

    INIT_VLC(&acpl_codebook_vlc[1][1][0], 9, sizeof(acpl_hcb_beta_coarse_f0_bits),
             acpl_hcb_beta_coarse_f0_bits, 1, 1, acpl_hcb_beta_coarse_f0_codes, 1, 1);
    INIT_VLC(&acpl_codebook_vlc[1][1][1], 9, sizeof(acpl_hcb_beta_coarse_df_bits),
             acpl_hcb_beta_coarse_df_bits, 1, 1, acpl_hcb_beta_coarse_df_codes, 1, 1);
    INIT_VLC(&acpl_codebook_vlc[1][1][2], 9, sizeof(acpl_hcb_beta_coarse_dt_bits),
             acpl_hcb_beta_coarse_dt_bits, 1, 1, acpl_hcb_beta_coarse_dt_codes, 1, 1);

    INIT_VLC(&acpl_codebook_vlc[1][0][0], 9, sizeof(acpl_hcb_beta_fine_f0_bits),
             acpl_hcb_beta_fine_f0_bits, 1, 1, acpl_hcb_beta_fine_f0_codes, 1, 1);
    INIT_VLC(&acpl_codebook_vlc[1][0][1], 9, sizeof(acpl_hcb_beta_fine_df_bits),
             acpl_hcb_beta_fine_df_bits, 1, 1, acpl_hcb_beta_fine_df_codes, 4, 4);
    INIT_VLC(&acpl_codebook_vlc[1][0][2], 9, sizeof(acpl_hcb_beta_fine_dt_bits),
             acpl_hcb_beta_fine_dt_bits, 1, 1, acpl_hcb_beta_fine_dt_codes, 4, 4);

    INIT_VLC(&acpl_codebook_vlc[2][1][0], 9, sizeof(acpl_hcb_beta3_coarse_f0_bits),
             acpl_hcb_beta3_coarse_f0_bits, 1, 1, acpl_hcb_beta3_coarse_f0_codes, 1, 1);
    INIT_VLC(&acpl_codebook_vlc[2][1][1], 9, sizeof(acpl_hcb_beta3_coarse_df_bits),
             acpl_hcb_beta3_coarse_df_bits, 1, 1, acpl_hcb_beta3_coarse_df_codes, 4, 4);
    INIT_VLC(&acpl_codebook_vlc[2][1][2], 9, sizeof(acpl_hcb_beta3_coarse_dt_bits),
             acpl_hcb_beta3_coarse_dt_bits, 1, 1, acpl_hcb_beta3_coarse_dt_codes, 2, 2);

    INIT_VLC(&acpl_codebook_vlc[2][0][0], 9, sizeof(acpl_hcb_beta3_fine_f0_bits),
             acpl_hcb_beta3_fine_f0_bits, 1, 1, acpl_hcb_beta3_fine_f0_codes, 1, 1);
    INIT_VLC(&acpl_codebook_vlc[2][0][1], 9, sizeof(acpl_hcb_beta3_fine_df_bits),
             acpl_hcb_beta3_fine_df_bits, 1, 1, acpl_hcb_beta3_fine_df_codes, 4, 4);
    INIT_VLC(&acpl_codebook_vlc[2][0][2], 9, sizeof(acpl_hcb_beta3_fine_dt_bits),
             acpl_hcb_beta3_fine_dt_bits, 1, 1, acpl_hcb_beta3_fine_dt_codes, 4, 4);

    INIT_VLC(&acpl_codebook_vlc[3][1][0], 9, sizeof(acpl_hcb_gamma_coarse_f0_bits),
             acpl_hcb_gamma_coarse_f0_bits, 1, 1, acpl_hcb_gamma_coarse_f0_codes, 2, 2);
    INIT_VLC(&acpl_codebook_vlc[3][1][1], 9, sizeof(acpl_hcb_gamma_coarse_df_bits),
             acpl_hcb_gamma_coarse_df_bits, 1, 1, acpl_hcb_gamma_coarse_df_codes, 4, 4);
    INIT_VLC(&acpl_codebook_vlc[3][1][2], 9, sizeof(acpl_hcb_gamma_coarse_dt_bits),
             acpl_hcb_gamma_coarse_dt_bits, 1, 1, acpl_hcb_gamma_coarse_dt_codes, 4, 4);

    INIT_VLC(&acpl_codebook_vlc[3][0][0], 9, sizeof(acpl_hcb_gamma_fine_f0_bits),
             acpl_hcb_gamma_fine_f0_bits, 1, 1, acpl_hcb_gamma_fine_f0_codes, 4, 4);
    INIT_VLC(&acpl_codebook_vlc[3][0][1], 9, sizeof(acpl_hcb_gamma_fine_df_bits),
             acpl_hcb_gamma_fine_df_bits, 1, 1, acpl_hcb_gamma_fine_df_codes, 4, 4);
    INIT_VLC(&acpl_codebook_vlc[3][0][2], 9, sizeof(acpl_hcb_gamma_fine_dt_bits),
             acpl_hcb_gamma_fine_dt_bits, 1, 1, acpl_hcb_gamma_fine_dt_codes, 4, 4);
}

static AVOnce init_static_once = AV_ONCE_INIT;

static av_cold int ac4_decode_init(AVCodecContext *avctx)
{
    AC4DecodeContext *s = avctx->priv_data;
    int ret;

    s->avctx = avctx;

    avctx->sample_fmt = AV_SAMPLE_FMT_FLTP;

    ff_thread_once(&init_static_once, ac4_init_static_data);

    for (int j = 0; j < 8; j++) {
        const uint16_t *transf_lengths = transf_length_48khz[j];

        for (int i = 0; i < 5; i++) {
            int N_w = transf_lengths[i];
            float alpha = kbd_window_alpha[j][i];
            float scale = -1.f / N_w;

            if ((ret = av_tx_init(&s->tx_ctx[j][i], &s->tx_fn[j][i], AV_TX_FLOAT_MDCT, 1, N_w, &scale, 0)))
                return ret;

            ff_kbd_window_init(s->kbd_window[j][i], alpha, N_w);
        }
    }

    for (int i = 0; i < 8192; i++)
        s->quant_lut[i] = powf(i, 4.f / 3.f);

    if ((ret = av_tx_init(&s->qmf_tx_ctx, &s->qmf_tx_fn, AV_TX_FLOAT_MDCT, 1, 64, &(float){ 1.f }, 0)) < 0)
        return ret;

    if (!av_channel_layout_compare(&s->downmix_layout, &(AVChannelLayout)AV_CHANNEL_LAYOUT_5POINT1) ||
        !av_channel_layout_compare(&s->downmix_layout, &(AVChannelLayout)AV_CHANNEL_LAYOUT_5POINT1_BACK))
        s->immersive_output = IMMERSIVE_OUT_5_1;
    else if (!av_channel_layout_compare(&s->downmix_layout, &(AVChannelLayout)AV_CHANNEL_LAYOUT_7POINT1))
        s->immersive_output = IMMERSIVE_OUT_7_1;
    else if (!s->downmix_layout.nb_channels)
        s->immersive_output = IMMERSIVE_OUT_TOP;
    else {
        av_log(avctx, AV_LOG_ERROR, "unsupported downmix: only 5.1 and 7.1 can be requested\n");
        return AVERROR(EINVAL);
    }

    s->substream.ajcc_core_mode_prev = -1;
    s->channel_mode = -1;
    s->substream_index = -1;
    s->selected_id = -1;
    s->rs_phase = -1;
    s->skip_latency = 1;
    s->anchor_pts = AV_NOPTS_VALUE;

    s->fdsp = avpriv_float_dsp_alloc(avctx->flags & AV_CODEC_FLAG_BITEXACT);
    if (!s->fdsp)
        return AVERROR(ENOMEM);

    return 0;
}

/* The result is limited to 16 bits: more than any valid field needs, and
 * small enough for the callers to shift and add to without overflowing. */
static int variable_bits(GetBitContext *gb, int bits)
{
    int value = 0;
    int read_more;

    do {
        value += get_bits(gb, bits);
        read_more = get_bits1(gb);
        value = FFMIN(value, UINT16_MAX);
        if (read_more) {
            value <<= bits;
            value += 1 << bits;
        }
    } while (read_more && get_bits_left(gb) > 0);

    return FFMIN(value, UINT16_MAX);
}

/* The number of frames missing before this one, or -1 if it is not known. The counter runs from 1 to
 * 1020; after a 0, which marks a splice, any value is valid. */
static int lost_frames(int counter_prev, int counter)
{
    if (!counter_prev)
        return 0;
    if (!counter || counter == counter_prev)
        return -1;
    return (counter - counter_prev + 1019) % 1020;
}

static int frame_rate_multiply_info(AC4DecodeContext *s, PresentationInfo *p)
{
    GetBitContext *gb = &s->gbc;

    p->multiplier_bit = 0;

    switch (s->frame_rate_index) {
    case 2:
    case 3:
    case 4:
        p->multiplier = get_bits1(gb);
        if (p->multiplier)
            p->multiplier_bit = get_bits1(gb);
        p->frame_rate_factor = p->multiplier ? (p->multiplier_bit ? 4 : 2) : 1;
        break;
    case 0:
    case 1:
    case 7:
    case 8:
    case 9:
        p->multiplier = get_bits1(gb);
        p->frame_rate_factor = p->multiplier ? 2 : 1;
        break;
    default:
        p->frame_rate_factor = 1;
        break;
    }

    return 0;
}

static int emdf_payloads_substream_info(AC4DecodeContext *s, EMDFInfo *e)
{
    GetBitContext *gb = &s->gbc;

    e->substream_index = get_bits(gb, 2);
    if (e->substream_index == 3)
        e->substream_index += variable_bits(gb, 2);

    return 0;
}

static int emdf_protection(AC4DecodeContext *s, EMDFInfo *e)
{
    GetBitContext *gb = &s->gbc;
    int first, second;

    first = get_bits(gb, 2);
    second = get_bits(gb, 2);

    switch (first) {
    case 0:
        break;
    case 1:
        skip_bits(gb, 8);
        break;
    case 2:
        skip_bits_long(gb, 32);
        break;
    case 3:
        skip_bits_long(gb, 128);
        break;
    }

    switch (second) {
    case 0:
        break;
    case 1:
        skip_bits(gb, 8);
        break;
    case 2:
        skip_bits_long(gb, 32);
        break;
    case 3:
        skip_bits_long(gb, 128);
        break;
    }

    return 0;
}

static int emdf_info(AC4DecodeContext *s, EMDFInfo *e)
{
    GetBitContext *gb = &s->gbc;

    e->version = get_bits(gb, 2);
    if (e->version == 3)
        e->version += variable_bits(gb, 2);
    e->key_id = get_bits(gb, 3);
    if (e->key_id == 7)
        e->key_id += variable_bits(gb, 3);

    if (get_bits1(gb))
        emdf_payloads_substream_info(s, e);

    emdf_protection(s, e);

    return 0;
}

static int content_type(AC4DecodeContext *s, PresentationInfo *p)
{
    GetBitContext *gb = &s->gbc;

    skip_bits(gb, 3);
    if (get_bits1(gb)) {
        if (get_bits1(gb)) {
            skip_bits(gb, 1);
            skip_bits(gb, 16);
        } else {
            int language_tag_bytes = get_bits(gb, 6);

            skip_bits_long(gb, 8 * language_tag_bytes);
        }
    }

    return 0;
}

static int ac4_hsf_ext_substream_info(AC4DecodeContext *s, SubstreamInfo *ssi,
                                      int substream_present)
{
    GetBitContext *gb = &s->gbc;

    if (substream_present) {
        ssi->hsf_ext_substream_index = get_bits(gb, 2);
        if (ssi->hsf_ext_substream_index == 3)
            ssi->hsf_ext_substream_index += variable_bits(gb, 2);
    }

    return 0;
}

static int ac4_substream_info(AC4DecodeContext *s, PresentationInfo *p,
                              SubstreamInfo *ssi)
{
    GetBitContext *gb = &s->gbc;

    ssi->channel_mode = get_vlc2(gb, channel_mode_vlc.table, channel_mode_vlc.bits, 1);
    ssi->back_channels_present = ssi->centre_present = ssi->top_channels_present = 0;
    if (ssi->channel_mode < 0) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid channel mode: %d\n", ssi->channel_mode);
        return AVERROR_INVALIDDATA;
    }

    if (ssi->channel_mode == 16)
        ssi->channel_mode += variable_bits(gb, 2);

    if (s->fs_index == 1 && get_bits1(gb))
        ssi->sf_multiplier = 1 + get_bits1(gb);

    if (get_bits1(gb))
        ssi->bitrate_indicator = get_vlc2(gb, bitrate_indicator_vlc.table, bitrate_indicator_vlc.bits, 1);

    if (ssi->channel_mode == 7 ||
        ssi->channel_mode == 8 ||
        ssi->channel_mode == 9 ||
        ssi->channel_mode == 10) {
        ssi->add_ch_base = get_bits1(gb);
    }

    if (get_bits1(gb))
        content_type(s, p);

    for (int i = 0; i < p->frame_rate_factor; i++)
        ssi->iframe[i] = get_bits1(gb);

    ssi->substream_index = get_bits(gb, 2);
    if (ssi->substream_index == 3)
        ssi->substream_index += variable_bits(gb, 2);

    return 0;
}

static int presentation_config_ext_info(AC4DecodeContext *s)
{
    GetBitContext *gb = &s->gbc;
    int n_skip_bytes;

    n_skip_bytes = get_bits(gb, 5);
    if (get_bits1(gb))
        n_skip_bytes += variable_bits(gb, 2) << 5;

    skip_bits_long(gb, 8 * n_skip_bytes);

    return 0;
}

static int ac4_presentation_info(AC4DecodeContext *s, PresentationInfo *p)
{
    GetBitContext *gb = &s->gbc;
    int ret;

    p->ssinfo.substream_index = -1;

    p->single_substream = get_bits1(gb);
    if (p->single_substream != 1) {
        p->presentation_config = get_bits(gb, 3);
        if (p->presentation_config == 0x7) {
            p->presentation_config += variable_bits(gb, 2);
        }
    }

    p->presentation_version = get_unary(gb, 0, 31);

    p->add_emdf_substreams = 0;
    if (p->single_substream != 1 && p->presentation_config == 6) {
        p->add_emdf_substreams = 1;
    } else {
        p->mdcompat = get_bits(gb, 3);

        if (get_bits1(gb))
            p->presentation_id = variable_bits(gb, 2);

        frame_rate_multiply_info(s, p);
        emdf_info(s, &p->emdf[0]);

        if (p->single_substream == 1) {
            ret = ac4_substream_info(s, p, &p->ssinfo);
            if (ret < 0)
                return ret;
        } else {
            p->hsf_ext = get_bits1(gb);
            if (p->presentation_config <= 5) {
                // the main audio, then dialogue, dialogue enhancement or associated audio
                static const uint8_t nb_other[6] = { 1, 1, 1, 2, 2, 0 };
                SubstreamInfo other;

                ret = ac4_substream_info(s, p, &p->ssinfo);
                if (ret < 0)
                    return ret;
                if (p->hsf_ext) {
                    ret = ac4_hsf_ext_substream_info(s, &p->ssinfo, 1);
                    if (ret < 0)
                        return ret;
                }
                for (int i = 0; i < nb_other[p->presentation_config]; i++) {
                    ret = ac4_substream_info(s, p, &other);
                    if (ret < 0)
                        return ret;
                }
            } else {
                presentation_config_ext_info(s);
            }
        }

        p->pre_virtualized = get_bits1(gb);
        p->add_emdf_substreams = get_bits1(gb);
    }

    if (p->add_emdf_substreams) {
        p->n_add_emdf_substreams = get_bits(gb, 2);
        if (p->n_add_emdf_substreams == 0)
            p->n_add_emdf_substreams = variable_bits(gb, 2) + 4;
        if (p->n_add_emdf_substreams > FF_ARRAY_ELEMS(p->emdf)) {
            avpriv_request_sample(s->avctx, "%d EMDF substreams", p->n_add_emdf_substreams);
            return AVERROR_PATCHWELCOME;
        }

        for (int i = 0; i < p->n_add_emdf_substreams; i++)
            emdf_info(s, &p->emdf[i]);
    }

    return 0;
}

static int substream_index_table(AC4DecodeContext *s)
{
    GetBitContext *gb = &s->gbc;
    int size_present;

    s->nb_substreams = get_bits(gb, 2);
    if (s->nb_substreams == 0)
        s->nb_substreams = variable_bits(gb, 2) + 4;
    if (s->nb_substreams > FF_ARRAY_ELEMS(s->substream_size)) {
        avpriv_request_sample(s->avctx, "%d substreams", s->nb_substreams);
        s->nb_substreams = 0;
        return AVERROR_PATCHWELCOME;
    }

    if (s->nb_substreams == 1) {
        size_present = get_bits1(gb);
    } else {
        size_present = 1;
    }

    s->substream_size[0] = -1;      // not known: all the rest
    if (size_present) {
        for (int i = 0; i < s->nb_substreams; i++) {
            int more_bits = get_bits1(gb);

            s->substream_size[i] = get_bits(gb, 10);
            if (more_bits)
                s->substream_size[i] += variable_bits(gb, 2) << 10;
        }
    }

    return 0;
}

static int presentation_substream_info(AC4DecodeContext *s, PresentationSubstreamInfo *psi)
{
    GetBitContext *gb = &s->gbc;

    psi->alternative = get_bits1(gb);
    psi->pres_ndot = get_bits1(gb);
    psi->substream_index = get_bits(gb, 2);
    if (psi->substream_index == 3)
        psi->substream_index += variable_bits(gb, 2);

    return 0;
}

static int frame_rate_fractions_info(AC4DecodeContext *s, PresentationInfo *p)
{
    GetBitContext *gb = &s->gbc;

    p->frame_rate_fraction = 1;
    if (s->frame_rate_index >= 5 && s->frame_rate_index <= 9) {
        if (p->frame_rate_factor == 1) {
            if (get_bits1(gb))
                p->frame_rate_fraction = 2;
        }
    }

    if (s->frame_rate_index >= 10 && s->frame_rate_index <= 12) {
        if (get_bits1(gb)) {
            if (get_bits1(gb))
                p->frame_rate_fraction = 4;
            else
                p->frame_rate_fraction = 2;
        }
    }

    return 0;
}

static int oamd_substream_info(AC4DecodeContext *s, SubstreamGroupInfo *ssi,
                               int substreams_present)
{
    GetBitContext *gb = &s->gbc;

    skip_bits1(gb);
    if (substreams_present) {
        int substream_index = get_bits(gb, 2);
        if (substream_index == 3)
            substream_index += variable_bits(gb, 2);
    }

    return 0;
}

static int ac4_substream_info_chan(AC4DecodeContext *s, SubstreamInfo *ssi,
                                   int frame_rate_factor, int substreams_present)
{
    GetBitContext *gb = &s->gbc;

    ssi->channel_mode = get_vlc2(gb, channel_mode_vlc.table, channel_mode_vlc.bits, 3);
    ssi->back_channels_present = ssi->centre_present = ssi->top_channels_present = 0;
    if (ssi->channel_mode < 0) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid chan channel mode: %d\n", ssi->channel_mode);
        return AVERROR_INVALIDDATA;
    }

    if (ssi->channel_mode == 16)
        ssi->channel_mode += variable_bits(gb, 2);

    if (ssi->channel_mode == 11 ||
        ssi->channel_mode == 12 ||
        ssi->channel_mode == 13 ||
        ssi->channel_mode == 14) {
        ssi->back_channels_present = get_bits1(gb);
        ssi->centre_present        = get_bits1(gb);
        ssi->top_channels_present  = get_bits(gb, 2);
    }

    if (s->fs_index && get_bits1(gb))
        ssi->sf_multiplier = 1 + get_bits1(gb);

    if (get_bits1(gb))
        ssi->bitrate_indicator = get_vlc2(gb, bitrate_indicator_vlc.table, bitrate_indicator_vlc.bits, 1);

    if (ssi->channel_mode == 7 ||
        ssi->channel_mode == 8 ||
        ssi->channel_mode == 9 ||
        ssi->channel_mode == 10)
        ssi->add_ch_base = get_bits1(gb);

    for (int i = 0; i < frame_rate_factor; i++)
        ssi->iframe[i] = get_bits1(gb);

    if (substreams_present) {
        ssi->substream_index = get_bits(gb, 2);
        if (ssi->substream_index == 3)
            ssi->substream_index += variable_bits(gb, 2);
    } else {
        ssi->substream_index = -1;
    }

    return 0;
}

static int ac4_substream_group_info(AC4DecodeContext *s,
                                    SubstreamGroupInfo *g)
{
    GetBitContext *gb = &s->gbc;
    SubstreamInfo other, *ssi;
    int substreams_present;
    int hsf_ext;
    int ret;

    substreams_present = get_bits1(gb);
    hsf_ext = get_bits1(gb);
    if (get_bits1(gb)) {
        g->n_lf_substreams = 1;
    } else {
        g->n_lf_substreams = get_bits(gb, 2) + 2;
        if (g->n_lf_substreams == 5)
            g->n_lf_substreams += variable_bits(gb, 2);
    }
    g->channel_coded = get_bits1(gb);
    if (g->channel_coded) {
        for (int sus = 0; sus < g->n_lf_substreams; sus++) {
            if (s->version == 1)
                skip_bits1(gb);     // sus_ver

            ssi = sus ? &other : &g->ssinfo;
            ret = ac4_substream_info_chan(s, ssi, g->frame_rate_factor, substreams_present);
            if (ret < 0)
                return ret;
            if (hsf_ext)
                ac4_hsf_ext_substream_info(s, ssi, substreams_present);
        }
    } else {
        if (get_bits1(gb))
            oamd_substream_info(s, g, substreams_present);
        avpriv_request_sample(s->avctx, "object audio");
        return AVERROR_PATCHWELCOME;
    }

    if (get_bits1(gb))
        content_type(s, NULL);

    return 0;
}

/* returns the index of the substream group */
static int ac4_sgi_specifier(AC4DecodeContext *s, const PresentationInfo *p)
{
    GetBitContext *gb = &s->gbc;
    int group_index = get_bits(gb, 3);

    if (group_index == 7)
        group_index += variable_bits(gb, 2);

    s->total_groups = FFMAX(s->total_groups, group_index);
    if (group_index < FF_ARRAY_ELEMS(s->ssgroup))
        s->ssgroup[group_index].frame_rate_factor = p->frame_rate_factor;

    return group_index;
}

static int ac4_presentation_v1_info(AC4DecodeContext *s, PresentationInfo *p)
{
    GetBitContext *gb = &s->gbc;
    int single_substream_group;
    int ret;

    p->n_substream_groups = 0;
    p->add_emdf_substreams = 0;

    single_substream_group = p->single_substream = get_bits1(gb);
    if (single_substream_group != 1) {
        p->presentation_config = get_bits(gb, 3);
        if (p->presentation_config == 7)
            p->presentation_config += variable_bits(gb, 2);
    }
    if (s->version != 1)
        p->presentation_version = get_unary(gb, 0, 31);

    if (single_substream_group != 1 && p->presentation_config == 6) {
        p->add_emdf_substreams = 1;
    } else {
        if (s->version != 1)
            p->mdcompat = get_bits(gb, 3);

        if (get_bits1(gb))
            p->presentation_id = variable_bits(gb, 2);

        frame_rate_multiply_info(s, p);
        frame_rate_fractions_info(s, p);
        emdf_info(s, &p->emdf[0]);

        if (get_bits1(gb))
            p->enable_presentation = get_bits1(gb);

        if (single_substream_group == 1) {
            p->group_index = ac4_sgi_specifier(s, p);
            p->n_substream_groups = 1;
        } else {
            p->multi_pid = get_bits1(gb);
            switch (p->presentation_config) {
            case 0:
                /* Music and Effects + Dialogue */
                p->group_index = ac4_sgi_specifier(s, p);
                ac4_sgi_specifier(s, p);
                p->n_substream_groups = 2;
                break;
            case 1:
                /* Main + DE */
                p->group_index = ac4_sgi_specifier(s, p);
                ac4_sgi_specifier(s, p);
                p->n_substream_groups = 1;
                break;
            case 2:
                /* Main + Associated Audio */
                p->group_index = ac4_sgi_specifier(s, p);
                ac4_sgi_specifier(s, p);
                p->n_substream_groups = 2;
                break;
            case 3:
                /* Music and Effects + Dialogue + Associated Audio */
                p->group_index = ac4_sgi_specifier(s, p);
                ac4_sgi_specifier(s, p);
                ac4_sgi_specifier(s, p);
                p->n_substream_groups = 3;
                break;
            case 4:
                /* Main + DE + Associated Audio */
                p->group_index = ac4_sgi_specifier(s, p);
                ac4_sgi_specifier(s, p);
                ac4_sgi_specifier(s, p);
                p->n_substream_groups = 2;
                break;
            case 5:
                /* Arbitrary number of roles and substream groups */
                p->n_substream_groups = get_bits(gb, 2) + 2;
                if (p->n_substream_groups == 5)
                    p->n_substream_groups += variable_bits(gb, 2);
                if (p->n_substream_groups > FF_ARRAY_ELEMS(s->ssgroup)) {
                    avpriv_request_sample(s->avctx, "%d substream groups", p->n_substream_groups);
                    return AVERROR_PATCHWELCOME;
                }

                p->group_index = ac4_sgi_specifier(s, p);
                for (int sg = 1; sg < p->n_substream_groups; sg++)
                    ac4_sgi_specifier(s, p);
                break;
            default:
                /* EMDF and other data */
                presentation_config_ext_info(s);
                break;
            }
        }
        p->pre_virtualized = get_bits1(gb);
        p->add_emdf_substreams = get_bits1(gb);
        ret = presentation_substream_info(s, &p->psinfo);
        if (ret < 0)
            return ret;
    }

    if (p->add_emdf_substreams) {
        p->n_add_emdf_substreams = get_bits(gb, 2);
        if (p->n_add_emdf_substreams == 0)
            p->n_add_emdf_substreams = variable_bits(gb, 2) + 4;
        if (p->n_add_emdf_substreams > FF_ARRAY_ELEMS(p->emdf)) {
            avpriv_request_sample(s->avctx, "%d EMDF substreams", p->n_add_emdf_substreams);
            return AVERROR_PATCHWELCOME;
        }
        for (int i = 0; i < p->n_add_emdf_substreams; i++)
            emdf_info(s, &p->emdf[i]);
    }

    return 0;
}

static int get_num_ts_in_ats(int frame_length)
{
    if (frame_length <= 2048 && frame_length >= 1536)
        return 2;

    return 1;
}

/* forget the signal and everything coded relative to earlier frames */
static void reset_substream(AC4DecodeContext *s)
{
    Substream *ss = &s->substream;

    memset(ss, 0, offsetof(Substream, ssch));
    if (ss->ssch)
        memset(ss->ssch, 0, ss->nb_ssch * sizeof(*ss->ssch));
    memset(s->control, 0, sizeof(s->control));
    ss->ajcc_core_mode_prev = -1;
    s->control_pos = 0;
    s->have_iframe = 0;
    s->left_out = 0;
    memset(s->rs_in, 0, sizeof(s->rs_in));
    s->rs_phase = -1;
    /* the output starts again with the latency of the decoder; what was still in it is lost */
    s->skip_latency = 1;
    s->drain_samples = 0;
    s->nb_cuts = 0;
    s->anchor_pts = AV_NOPTS_VALUE;
}

static void free_channels(Substream *ss)
{
    av_freep(&ss->ssch);
    av_freep(&ss->ajcc);
    ss->nb_ssch = 0;
}

static int alloc_channels(Substream *ss, int channel_mode)
{
    static const uint8_t channels[5] = { 1, 2, 3, 5, 6 };
    const int immersive = channel_mode > 4;
    const int nb_ssch = immersive ? 12 : channels[channel_mode];

    if (nb_ssch == ss->nb_ssch)
        return 0;

    free_channels(ss);
    ss->ssch = av_calloc(nb_ssch, sizeof(*ss->ssch));
    if (immersive)
        ss->ajcc = av_mallocz(sizeof(*ss->ajcc));
    if (!ss->ssch || (immersive && !ss->ajcc)) {
        free_channels(ss);
        return AVERROR(ENOMEM);
    }
    ss->nb_ssch = nb_ssch;

    return 0;
}

/* The sample rate and the frame rate, and what depends on them (TS 103 190-1 4.3.3.2.5, 4.3.3.2.6) */
static void set_frame_rate(AC4DecodeContext *s, int fs_index, int frame_rate_index)
{
    s->fs_index = fs_index;
    s->frame_rate_index = frame_rate_index;
    s->frame_len_base = frame_len_base_48khz[frame_rate_index];
    s->frame_len_base_idx = frame_len_base_idx_48khz[frame_rate_index];
    s->pcm_delay = frame_alignment[frame_rate_index][0];
    s->control_delay = frame_alignment[frame_rate_index][1];
    s->num_ts_in_ats = get_num_ts_in_ats(s->frame_len_base);
    s->resampling_ratio = resampling_ratios[frame_rate_index];
    s->num_qmf_timeslots = s->frame_len_base / 64;
    s->num_aspx_timeslots = s->num_qmf_timeslots / s->num_ts_in_ats;
    s->ts_offset_hfgen = 3 * s->num_ts_in_ats;
}

static int ac4_toc(AC4DecodeContext *s)
{
    GetBitContext *gb = &s->gbc;
    int ret, fs_index, frame_rate_index;

    for (int ch = 0; ch < s->substream.nb_ssch; ch++)
        s->substream.ssch[ch].ctl.aspx_present = 0;

    s->version = get_bits(gb, 2);
    if (s->version == 3)
        s->version += variable_bits(gb, 2);
    s->sequence_counter_prev = s->sequence_counter;
    s->sequence_counter = get_bits(gb, 10);

    s->wait_frames = get_bits1(gb);
    if (s->wait_frames) {
        s->nb_wait_frames = get_bits(gb, 3);
        if (s->nb_wait_frames > 0)
            skip_bits(gb, 2);
    }

    fs_index = get_bits1(gb);
    frame_rate_index = get_bits(gb, 4);
    if (s->sequence_counter > 1020) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid sequence counter: %d\n", s->sequence_counter);
        return AVERROR_INVALIDDATA;
    }
    if (!frame_len_base_48khz[frame_rate_index] || (!fs_index && frame_rate_index != 13)) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid frame_rate_index: %d at %d Hz\n",
               frame_rate_index, fs_index ? 48000 : 44100);
        return AVERROR_INVALIDDATA;
    }
    /* the caller restores the rate if the frame is rejected, and resets the decoder if it changed */
    set_frame_rate(s, fs_index, frame_rate_index);
    s->iframe_global = get_bits1(gb);
    if (get_bits1(gb)) {
        s->nb_presentations = 1;
    } else {
        if (get_bits1(gb)) {
            s->nb_presentations = 2 + variable_bits(gb, 2);
        } else {
            s->nb_presentations = 0;
        }
    }

    if (s->nb_presentations > FF_ARRAY_ELEMS(s->pinfo)) {
        avpriv_request_sample(s->avctx, "%d presentations", s->nb_presentations);
        return AVERROR_PATCHWELCOME;
    }

    s->payload_base = 0;
    if (get_bits1(gb)) {
        s->payload_base = get_bits(gb, 5) + 1;
        if (s->payload_base == 0x20) {
            s->payload_base += variable_bits(gb, 3);
        }
    }

    for (int i = 0; i < s->nb_presentations; i++) {
        s->pinfo[i].enable_presentation = 1;    // unless it says otherwise
        s->pinfo[i].presentation_id = -1;
        s->pinfo[i].frame_rate_factor = 1;
        s->pinfo[i].frame_rate_fraction = 1;
    }

    if (s->version <= 1) {
        for (int i = 0; i < s->nb_presentations; i++) {
            ret = ac4_presentation_info(s, &s->pinfo[i]);
            if (ret < 0)
                return ret;
        }
    } else {
        if (get_bits1(gb)) {
            s->short_program_id = get_bits(gb, 16);
            if (get_bits1(gb)) {
                skip_bits_long(gb, 16 * 8);
            }
        }

        s->total_groups = 0;
        for (int i = 0; i < FF_ARRAY_ELEMS(s->ssgroup); i++)
            s->ssgroup[i].frame_rate_factor = 1;
        for (int i = 0; i < s->nb_presentations; i++) {
            ret = ac4_presentation_v1_info(s, &s->pinfo[i]);
            if (ret < 0)
                return ret;
        }

        if (s->total_groups >= FF_ARRAY_ELEMS(s->ssgroup)) {
            avpriv_request_sample(s->avctx, "%d substream groups", s->total_groups + 1);
            return AVERROR_PATCHWELCOME;
        }
        for (int i = 0; i <= s->total_groups; i++) {
            ret = ac4_substream_group_info(s, &s->ssgroup[i]);
            if (ret < 0)
                return ret;
        }

        /* An immersive stereo (IMS) presentation, of presentation version 2 with a presentation_id,
         * signals the 7.X layout its stereo signal was rendered from: its substream is coded as
         * stereo. A pre-virtualized one is headphone audio split over several substreams. */
        for (int i = 0; i < s->nb_presentations; i++) {
            const PresentationInfo *p = &s->pinfo[i];
            SubstreamInfo *ssi;

            if (p->presentation_version != 2 || !p->single_substream || p->pre_virtualized ||
                p->presentation_id < 0 || p->group_index > s->total_groups)
                continue;
            ssi = &s->ssgroup[p->group_index].ssinfo;
            if (ssi->channel_mode == 5 || ssi->channel_mode == 6)
                ssi->channel_mode = 1;
        }
    }

    ret = substream_index_table(s);
    if (ret < 0)
        return ret;

    align_get_bits(gb);

    return 0;
}

static int sb_to_pb(int acpl_num_param_bands_id, int acpl_qmf_band)
{
    if (acpl_qmf_band >= 0 &&
        acpl_qmf_band <= 8)
        return qmf_subbands[acpl_qmf_band][acpl_num_param_bands_id];
    if (acpl_qmf_band >= 9 &&
        acpl_qmf_band <= 10)
        return qmf_subbands[9][acpl_num_param_bands_id];
    if (acpl_qmf_band >= 11 &&
        acpl_qmf_band <= 13)
        return qmf_subbands[10][acpl_num_param_bands_id];
    if (acpl_qmf_band >= 14 &&
        acpl_qmf_band <= 17)
        return qmf_subbands[11][acpl_num_param_bands_id];
    if (acpl_qmf_band >= 18 &&
        acpl_qmf_band <= 22)
        return qmf_subbands[12][acpl_num_param_bands_id];
    if (acpl_qmf_band >= 23 &&
        acpl_qmf_band <= 34)
        return qmf_subbands[13][acpl_num_param_bands_id];
    if (acpl_qmf_band >= 35 &&
        acpl_qmf_band <= 63)
        return qmf_subbands[14][acpl_num_param_bands_id];
    return 0;
}

static int acpl_config_1ch(AC4DecodeContext *s, Substream *ss)
{
    GetBitContext *gb = &s->gbc;

    ss->ctl.acpl_param_band = 0;
    ss->ctl.acpl_num_param_bands_id = get_bits(gb, 2);
    ss->ctl.acpl_quant_mode[0] = get_bits1(gb);

    return 0;
}

static void aspx_config(AC4DecodeContext *s, Substream *ss)
{
    GetBitContext *gb = &s->gbc;

    ss->ctl.aspx_quant_mode_env = get_bits1(gb);
    ss->ctl.aspx_start_freq = get_bits(gb, 3);
    ss->ctl.aspx_stop_freq = get_bits(gb, 2);
    ss->ctl.aspx_master_freq_scale = get_bits1(gb);
    ss->ctl.aspx_interpolation = get_bits1(gb);
    ss->ctl.aspx_preflat = get_bits1(gb);
    ss->ctl.aspx_limiter = get_bits1(gb);
    ss->ctl.aspx_noise_sbg = get_bits(gb, 2);
    ss->ctl.aspx_num_env_bits_fixfix = get_bits1(gb);
    ss->ctl.aspx_freq_res_mode = get_bits(gb, 2);
}

static int get_transfer_length_from_idx(AC4DecodeContext *s, int idx)
{
    const uint16_t *transf_length_tab;

    switch (s->frame_len_base) {
    case 2048:
        transf_length_tab = transf_length_48khz_2048;
        break;
    case 1920:
        transf_length_tab = transf_length_48khz_1920;
        break;
    case 1536:
        transf_length_tab = transf_length_48khz_1536;
        break;
    case 1024:
        transf_length_tab = transf_length_48khz_1024;
        break;
    case 960:
        transf_length_tab = transf_length_48khz_960;
        break;
    case 768:
        transf_length_tab = transf_length_48khz_768;
        break;
    case 512:
        transf_length_tab = transf_length_48khz_512;
        break;
    case 384:
        transf_length_tab = transf_length_48khz_384;
        break;
    default:
        av_assert0(0);
    }

    return transf_length_tab[idx];
}

static int asf_transform_info(AC4DecodeContext *s, Substream *ss,
                              SubstreamChannel *ssch)
{
    GetBitContext *gb = &s->gbc;

    if (s->frame_len_base >= 1536) {
        ssch->scp.long_frame = get_bits1(gb);
        if (ssch->scp.long_frame == 0) {
            ssch->scp.transf_length_idx[0] = get_bits(gb, 2);
            ssch->scp.transf_length_idx[1] = get_bits(gb, 2);
            ssch->scp.transf_length[0] = get_transfer_length_from_idx(s, ssch->scp.transf_length_idx[0]);
            ssch->scp.transf_length[1] = get_transfer_length_from_idx(s, ssch->scp.transf_length_idx[1]);
        } else {
            ssch->scp.transf_length[0] = s->frame_len_base;
            ssch->scp.transf_length[1] = 0;
        }
    } else {
        ssch->scp.long_frame = 0;
        ssch->scp.transf_length_idx[0] = get_bits(gb, 2);
        ssch->scp.transf_length[0] = get_transfer_length_from_idx(s, ssch->scp.transf_length_idx[0]);
    }

    return 0;
}

static int get_msfbl_bits(int transf_length)
{
    if (transf_length <= 2048 && transf_length >= 1536)
        return 3;

    return 2;
}

static int get_grp_bits(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    /* only 0..3 index the tables (4 marks an LFE channel) */
    if (ssch->scp.transf_length_idx[0] > 3 || ssch->scp.transf_length_idx[1] > 3)
        return 0;

    if (s->frame_len_base >= 1536 && ssch->scp.long_frame == 1)
        return 0;

    if (s->frame_len_base >= 1536 && ssch->scp.long_frame == 0)
        return n_grp_bits_a[ssch->scp.transf_length_idx[0]][ssch->scp.transf_length_idx[1]];

    if (s->frame_len_base < 1536 && s->frame_len_base > 512)
        return n_grp_bits_b[ssch->scp.transf_length_idx[0]];

    if (s->frame_len_base <= 512)
        return n_grp_bits_c[ssch->scp.transf_length_idx[0]];

    return 0;
}

static int get_msfb_bits(int transf_length)
{
    if (transf_length <= 2048 && transf_length >= 384)
        return 6;

    if (transf_length <= 256 && transf_length >= 192)
        return 5;

    return 4;
}

static int get_side_bits(int transf_length)
{
    if (transf_length <= 2048 && transf_length >= 480)
        return 5;

    if (transf_length <= 384 && transf_length >= 240)
        return 4;

    return 3;
}

static int get_max_sfb(AC4DecodeContext *s, SubstreamChannel *ssch,
                       int g)
{
    int idx = 0;

    if (s->frame_len_base >= 1536 && (ssch->scp.long_frame == 0) &&
        (ssch->scp.transf_length_idx[0] != ssch->scp.transf_length_idx[1])) {
        int num_windows_0 = 1 << (3 - ssch->scp.transf_length_idx[0]);

        if (g >= ssch->scp.window_to_group[num_windows_0])
            idx = 1;
    }

    if ((ssch->scp.side_limited == 1) ||
        (ssch->scp.dual_maxsfb == 1 && ssch->scp.side_channel == 1))  {
        return ssch->scp.max_sfb_side[idx];
    } else {
        return ssch->scp.max_sfb[idx];
    }
}

static int get_transf_length(AC4DecodeContext *s, SubstreamChannel *ssch, int g, int *idx)
{
    const uint16_t *transf_length_tab;

    switch (s->frame_len_base) {
    case 2048:
        transf_length_tab = transf_length_48khz_2048;
        break;
    case 1920:
        transf_length_tab = transf_length_48khz_1920;
        break;
    case 1536:
        transf_length_tab = transf_length_48khz_1536;
        break;
    case 1024:
        transf_length_tab = transf_length_48khz_1024;
        break;
    case 960:
        transf_length_tab = transf_length_48khz_960;
        break;
    case 768:
        transf_length_tab = transf_length_48khz_768;
        break;
    case 512:
        transf_length_tab = transf_length_48khz_512;
        break;
    case 384:
        transf_length_tab = transf_length_48khz_384;
        break;
    default:
        av_assert0(0);
    }

    if (s->frame_len_base >= 1536) {
        if (ssch->scp.long_frame == 0) {
            int num_windows_0 = 1 << (3 - ssch->scp.transf_length_idx[0]);

            if (g < ssch->scp.window_to_group[num_windows_0]) {
                if (idx)
                    *idx = ssch->scp.transf_length_idx[0];
                return transf_length_tab[ssch->scp.transf_length_idx[0]];
            } else {
                if (idx)
                    *idx = ssch->scp.transf_length_idx[1];
                return transf_length_tab[ssch->scp.transf_length_idx[1]];
            }
        } else {
            if (idx)
                *idx = 4;
            return s->frame_len_base; // long frame, the transform length equals to frame_length
        }
    } else {
        if (idx)
            *idx = ssch->scp.transf_length_idx[0];
        return transf_length_tab[ssch->scp.transf_length_idx[0]];
    }
}

static int get_sfb_size(int transf_length)
{
    switch (transf_length) {
    case 2048:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_2048);
        break;
    case 1920:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_1920);
        break;
    case 1536:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_1536);
        break;
    case 1024:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_1024);
        break;
    case 960:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_960);
        break;
    case 768:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_768);
        break;
    case 512:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_512);
        break;
    case 480:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_480);
        break;
    case 384:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_384);
        break;
    case 256:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_256);
        break;
    case 240:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_240);
        break;
    case 192:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_192);
        break;
    case 128:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_128);
        break;
    case 120:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_120);
        break;
    case 96:
        return FF_ARRAY_ELEMS(sfb_offset_48khz_96);
        break;
    default:
        av_assert0(0);
    }
    return 0;
}

static const uint16_t *get_sfb_offset(int transf_length)
{
    switch (transf_length) {
    case 2048:
        return sfb_offset_48khz_2048;
        break;
    case 1920:
        return sfb_offset_48khz_1920;
        break;
    case 1536:
        return sfb_offset_48khz_1536;
        break;
    case 1024:
        return sfb_offset_48khz_1024;
        break;
    case 960:
        return sfb_offset_48khz_960;
        break;
    case 768:
        return sfb_offset_48khz_768;
        break;
    case 512:
        return sfb_offset_48khz_512;
        break;
    case 480:
        return sfb_offset_48khz_480;
        break;
    case 384:
        return sfb_offset_48khz_384;
        break;
    case 256:
        return sfb_offset_48khz_256;
        break;
    case 240:
        return sfb_offset_48khz_240;
        break;
    case 192:
        return sfb_offset_48khz_192;
        break;
    case 128:
        return sfb_offset_48khz_128;
        break;
    case 120:
        return sfb_offset_48khz_120;
        break;
    case 96:
        return sfb_offset_48khz_96;
        break;
    default:
        av_assert0(0);
    }

    return 0;
}

static int num_sfb_48(int transf_length)
{
    switch (transf_length) {
    case 2048:
        return 63; break;
    case 1920:
        return 61; break;
    case 1536:
        return 55; break;
    case 1024:
    case 960:
        return 49; break;
    case 768:
        return 43; break;
    case 512:
    case 480:
        return 36; break;
    case 384:
        return 33; break;
    case 256:
    case 240:
        return 20; break;
    case 192:
        return 18; break;
    case 128:
    case 120:
        return 14; break;
    case 96:
        return 12; break;
    default:
        av_assert0(0);
    }

    return 0;
}

static int asf_psy_elements(AC4DecodeContext *s, Substream *ss,
                            SubstreamChannel *ssch, int n_grp_bits)
{
    int group_offset, win_offset, win;

    ssch->scp.num_windows = 1;
    ssch->scp.num_window_groups = 1;
    ssch->scp.window_to_group[0] = 0;

    if (ssch->scp.long_frame == 0) {
        ssch->scp.num_windows = n_grp_bits + 1;
        if (ssch->scp.different_framing) {
            int num_windows_0 = 1 << (3 - ssch->scp.transf_length_idx[0]);

            for (int i = n_grp_bits; i >= num_windows_0; i--) {
                ssch->scp.scale_factor_grouping[i] = ssch->scp.scale_factor_grouping[i - 1];
            }

            ssch->scp.scale_factor_grouping[num_windows_0 - 1] = 0;
            ssch->scp.num_windows++;
        }

        for (int i = 0; i < ssch->scp.num_windows - 1; i++) {
            if (ssch->scp.scale_factor_grouping[i] == 0) {
                ssch->scp.num_window_groups++;
            }

            ssch->scp.window_to_group[i + 1] = ssch->scp.num_window_groups - 1;
        }
    }

    group_offset = 0;
    win_offset = 0;
    win = 0;
    memset(ssch->offset2sfb, 0, sizeof(ssch->offset2sfb));
    memset(ssch->offset2g, 0, sizeof(ssch->offset2g));
    for (int g = 0; g < ssch->scp.num_window_groups; g++) {
        int transf_length_g = get_transf_length(s, ssch, g, NULL);
        const uint16_t *sfb_offset = get_sfb_offset(transf_length_g);
        const int sfb_max_size = get_sfb_size(transf_length_g);
        int max_sfb;

        ssch->scp.num_win_in_group[g] = 0;
        for (int w = 0; w < ssch->scp.num_windows; w++) {
            if (ssch->scp.window_to_group[w] == g)
                ssch->scp.num_win_in_group[g]++;
        }

        max_sfb = get_max_sfb(s, ssch, g);
        if (max_sfb >= sfb_max_size || sfb_offset[max_sfb] > transf_length_g ||
            group_offset + sfb_offset[max_sfb] * ssch->scp.num_win_in_group[g] > FF_ARRAY_ELEMS(ssch->offset2sfb)) {
            av_log(s->avctx, AV_LOG_ERROR, "max_sfb=%d too large for a transform of %d\n", max_sfb, transf_length_g);
            return AVERROR_INVALIDDATA;
        }
        for (int sfb = 0; sfb < max_sfb; sfb++)
            ssch->sect_sfb_offset[g][sfb] = group_offset + sfb_offset[sfb] * ssch->scp.num_win_in_group[g];
        group_offset += sfb_offset[max_sfb] * ssch->scp.num_win_in_group[g];
        ssch->sect_sfb_offset[g][max_sfb] = group_offset;
        for (int sfb = 0; sfb < max_sfb; sfb++) {
            for (int j = ssch->sect_sfb_offset[g][sfb]; j < ssch->sect_sfb_offset[g][sfb+1]; j++) {
                ssch->offset2sfb[j] = sfb;
                ssch->offset2g[j] = g;
            }
        }

        for (int w = 0; w < ssch->scp.num_win_in_group[g]; w++) {
            ssch->win_offset[win + w] = win_offset;
            win_offset += transf_length_g;
        }
        win += ssch->scp.num_win_in_group[g];
    }

    return 0;
}

static int asf_psy_info(AC4DecodeContext *s, Substream *ss,
                        SubstreamChannel *ssch,
                        int dual_maxsfb, int side_limited)
{
    GetBitContext *gb = &s->gbc;
    int n_side_bits = get_side_bits(ssch->scp.transf_length[0]);
    int n_msfb_bits = get_msfb_bits(ssch->scp.transf_length[0]);
    int n_grp_bits = get_grp_bits(s, ssch);

    ssch->scp.different_framing = 0;
    if ((s->frame_len_base >= 1536) && (ssch->scp.long_frame == 0) &&
        (ssch->scp.transf_length_idx[0] != ssch->scp.transf_length_idx[1])) {
        ssch->scp.different_framing = 1;
    }

    if (side_limited) {
        ssch->scp.max_sfb_side[0] = get_bits(gb, n_side_bits);
    } else {
        ssch->scp.max_sfb[0] = get_bits(gb, n_msfb_bits);
        if (dual_maxsfb)
            ssch->scp.max_sfb_side[0] = get_bits(gb, n_msfb_bits);
    }

    if (ssch->scp.different_framing) {
        n_side_bits = get_side_bits(ssch->scp.transf_length[1]);
        n_msfb_bits = get_msfb_bits(ssch->scp.transf_length[1]);

        if (side_limited) {
            ssch->scp.max_sfb_side[1] = get_bits(gb, n_side_bits);
        } else {
            ssch->scp.max_sfb[1] = get_bits(gb, n_msfb_bits);
            if (dual_maxsfb)
                ssch->scp.max_sfb_side[1] = get_bits(gb, n_msfb_bits);
        }
    }

    memset(ssch->scp.scale_factor_grouping, 0, sizeof(ssch->scp.scale_factor_grouping));
    for (int i = 0; i < FFMIN(n_grp_bits, 15); i++)
        ssch->scp.scale_factor_grouping[i] = get_bits1(gb);

    return asf_psy_elements(s, ss, ssch, n_grp_bits);
}

static int sf_info(AC4DecodeContext *s, Substream *ss,
                   SubstreamChannel *ssch,
                   int spec_frontend, int dual_maxsfb,
                   int side_limited)
{
    int ret = 0;

    ssch->scp.dual_maxsfb = dual_maxsfb;
    ssch->scp.side_limited = side_limited;

    if (spec_frontend == SF_ASF) {
        asf_transform_info(s, ss, ssch);
        ret = asf_psy_info(s, ss, ssch, dual_maxsfb, side_limited);
    } else {
        avpriv_report_missing_feature(s->avctx, "Speech spectral frontend");
        ret = AVERROR_PATCHWELCOME;
    }

    return ret;
}

static int sap_data(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch)
{
    GetBitContext *gb = &s->gbc;

    if (!get_bits1(gb)) {
        for (int g = 0; g < ssch->scp.num_window_groups; g++) {
            int max_sfb_g = get_max_sfb(s, ssch, g);

            for (int sfb = 0; sfb < max_sfb_g; sfb += 2) {
                ssch->sap_coeff_used[g][sfb] = get_bits1(gb);
                if (sfb + 1 < max_sfb_g)
                    ssch->sap_coeff_used[g][sfb + 1] = ssch->sap_coeff_used[g][sfb];
            }
        }
    } else {
        for (int g = 0; g < ssch->scp.num_window_groups; g++) {
            int max_sfb_g = get_max_sfb(s, ssch, g);

            for (int sfb = 0; sfb < max_sfb_g; sfb++)
                ssch->sap_coeff_used[g][sfb] = 1;
        }
    }

    ssch->delta_code_time = 0;
    if (ssch->scp.num_window_groups != 1)
        ssch->delta_code_time = get_bits1(gb);

    for (int g = 0; g < ssch->scp.num_window_groups; g++) {
        int max_sfb_g = get_max_sfb(s, ssch, g);

        for (int sfb = 0; sfb < max_sfb_g; sfb += 2) {
            if (ssch->sap_coeff_used[g][sfb]) {
                ssch->dpcm_alpha_q[g][sfb] = get_vlc2(gb, scale_factors_vlc.table, scale_factors_vlc.bits, 3);
                if (ssch->dpcm_alpha_q[g][sfb] < 0) {
                    av_log(s->avctx, AV_LOG_ERROR, "invalid SAP data\n");
                    return AVERROR_INVALIDDATA;
                }
            }
        }
    }

    return 0;
}

static int asf_section_data(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch)
{
    GetBitContext *gb = &s->gbc;

    memset(&ssch->sect_cb, 0, sizeof(ssch->sect_cb));
    memset(&ssch->sfb_cb, 0, sizeof(ssch->sfb_cb));

    for (int g = 0; g < ssch->scp.num_window_groups; g++) {
        int gidx;
        int transf_length_g = get_transf_length(s, ssch, g, &gidx);
        int sect_esc_val;
        int n_sect_bits;
        int k, i, max_sfb;

        if (gidx <= 2) {
            sect_esc_val = (1 << 3) - 1;
            n_sect_bits = 3;
        } else {
            sect_esc_val = (1 << 5) - 1;
            n_sect_bits = 5;
        }
        k = 0;
        i = 0;
        ssch->num_sec_lsf[g] = 0;
        max_sfb = get_max_sfb(s, ssch, g);
        while (k < max_sfb) {
            int sect_len_incr;
            int sect_len;

            ssch->sect_cb[g][i] = get_bits(gb, 4);
            if (ssch->sect_cb[g][i] > 11) {
                av_log(s->avctx, AV_LOG_ERROR, "sect_cb[%d][%d] > 11\n", g, i);
                return AVERROR_INVALIDDATA;
            }
            sect_len = 1;
            sect_len_incr = get_bits(gb, n_sect_bits);
            while (sect_len_incr == sect_esc_val && sect_len <= max_sfb) {
                sect_len += sect_esc_val;
                sect_len_incr = get_bits(gb, n_sect_bits);
            }

            sect_len += sect_len_incr;
            if (k + sect_len > max_sfb) {
                av_log(s->avctx, AV_LOG_ERROR, "section %d of group %d is too long\n", i, g);
                return AVERROR_INVALIDDATA;
            }
            ssch->sect_start[g][i] = k;
            ssch->sect_end[g][i] = k + sect_len;

            if (ssch->sect_start[g][i] < num_sfb_48(transf_length_g) &&
                ssch->sect_end[g][i] >= num_sfb_48(transf_length_g)) {
                ssch->num_sec_lsf[g] = i + 1;
                if (ssch->sect_end[g][i] > num_sfb_48(transf_length_g)) {
                    ssch->sect_end[g][i] = num_sfb_48(transf_length_g);
                    i++;
                    ssch->sect_start[g][i] = num_sfb_48(transf_length_g);
                    ssch->sect_end[g][i] = k + sect_len;
                    ssch->sect_cb[g][i] = ssch->sect_cb[g][i-1];
                }
            }

            for (int sfb = k; sfb < k + sect_len; sfb++)
                ssch->sfb_cb[g][sfb] = ssch->sect_cb[g][i];
            k += sect_len;
            i++;
        }

        ssch->num_sec[g] = i;
        if (ssch->num_sec_lsf[g] == 0)
            ssch->num_sec_lsf[g] = ssch->num_sec[g];
    }

    return 0;
}

static int ext_decode(AC4DecodeContext *s)
{
    GetBitContext *gb = &s->gbc;
    int b, ext_val, N_ext = 0;

    b = get_bits1(gb);
    while (b) {
        if (++N_ext > 8)    // quantized values are at most 8191
            return AVERROR_INVALIDDATA;
        b = get_bits1(gb);
    }

    ext_val = get_bits(gb, N_ext + 4);

    return (1 << (N_ext + 4)) + ext_val;
}

static int asf_spectral_data(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch)
{
    GetBitContext *gb = &s->gbc;

    memset(&ssch->max_quant_idx, 0, sizeof(ssch->max_quant_idx));
    memset(&ssch->quant_spec, 0, sizeof(ssch->quant_spec));

    for (int g = 0; g < ssch->scp.num_window_groups; g++) {
        for (int i = 0; i < ssch->num_sec_lsf[g]; i++) {
            int sect_start_line, sect_end_line, cb;

            if (ssch->sect_cb[g][i] == 0 || ssch->sect_cb[g][i] > 11)
                continue;

            sect_start_line = ssch->sect_sfb_offset[g][ssch->sect_start[g][i]];
            sect_end_line = ssch->sect_sfb_offset[g][ssch->sect_end[g][i]];
            cb = ssch->sect_cb[g][i] - 1;

            for (int k = sect_start_line; k < sect_end_line;) {
                int cb_off = asf_codebook_off[cb];
                int cb_mod = asf_codebook_mod[cb];
                int x;

                if (asf_codebook_dim[cb] == 4) {
                    int cb_idx = get_vlc2(gb, asf_codebook_vlc[cb].table, asf_codebook_vlc[cb].bits, 3);
                    int cb_mod2 = 9;
                    int cb_mod3 = 27;

                    if (cb_idx < 0) {
                        av_log(s->avctx, AV_LOG_ERROR, "invalid 4-dimensional spectral codeword\n");
                        return AVERROR_INVALIDDATA;
                    }

                    ssch->quant_spec[k]   = (cb_idx / cb_mod3) - cb_off;
                    cb_idx -= (ssch->quant_spec[k]   + cb_off) * cb_mod3;
                    ssch->quant_spec[k+1] = (cb_idx / cb_mod2) - cb_off;
                    cb_idx -= (ssch->quant_spec[k+1] + cb_off) * cb_mod2;
                    ssch->quant_spec[k+2] = (cb_idx / cb_mod)  - cb_off;
                    cb_idx -= (ssch->quant_spec[k+2] + cb_off) * cb_mod;
                    ssch->quant_spec[k+3] = cb_idx - cb_off;

                    if (asf_codebook_unsigned[cb]) {
                        if (ssch->quant_spec[k] && get_bits1(gb))
                            ssch->quant_spec[k]   = -ssch->quant_spec[k];
                        if (ssch->quant_spec[k+1] && get_bits1(gb))
                            ssch->quant_spec[k+1] = -ssch->quant_spec[k+1];
                        if (ssch->quant_spec[k+2] && get_bits1(gb))
                            ssch->quant_spec[k+2] = -ssch->quant_spec[k+2];
                        if (ssch->quant_spec[k+3] && get_bits1(gb))
                            ssch->quant_spec[k+3] = -ssch->quant_spec[k+3];
                    }
                    x = ssch->offset2sfb[k];
                    ssch->max_quant_idx[g][x] = FFMAX(ssch->max_quant_idx[g][x], FFABS(ssch->quant_spec[k]));
                    x = ssch->offset2sfb[k+1];
                    ssch->max_quant_idx[g][x] = FFMAX(ssch->max_quant_idx[g][x], FFABS(ssch->quant_spec[k+1]));
                    x = ssch->offset2sfb[k+2];
                    ssch->max_quant_idx[g][x] = FFMAX(ssch->max_quant_idx[g][x], FFABS(ssch->quant_spec[k+2]));
                    x = ssch->offset2sfb[k+3];
                    ssch->max_quant_idx[g][x] = FFMAX(ssch->max_quant_idx[g][x], FFABS(ssch->quant_spec[k+3]));
                    k += 4;
                } else { /* (asf_codebook_dim[ssch->sect_cb[g][i]] == 2) */
                    int cb_idx = get_vlc2(gb, asf_codebook_vlc[cb].table, asf_codebook_vlc[cb].bits, 3);
                    int sign0 = 0, sign1 = 0;

                    if (cb_idx < 0) {
                        av_log(s->avctx, AV_LOG_ERROR, "invalid 2-dimensional spectral codeword\n");
                        return AVERROR_INVALIDDATA;
                    }

                    ssch->quant_spec[k]  = (cb_idx / cb_mod) - cb_off;
                    cb_idx -= (ssch->quant_spec[k] + cb_off) * cb_mod;
                    ssch->quant_spec[k+1] = cb_idx - cb_off;

                    if (asf_codebook_unsigned[cb]) {
                        if (ssch->quant_spec[k] && get_bits1(gb))
                            sign0 = 1;
                        if (ssch->quant_spec[k+1] && get_bits1(gb))
                            sign1 = 1;
                    }
                    if (ssch->sect_cb[g][i] == 11) {
                        for (int n = k; n < k + 2; n++) {
                            if (ssch->quant_spec[n] == 16) {
                                int ret = ext_decode(s);

                                if (ret < 0)
                                    return ret;
                                ssch->quant_spec[n] = ret;
                            }
                        }
                    }

                    if (sign0)
                        ssch->quant_spec[k] = -ssch->quant_spec[k];
                    if (sign1)
                        ssch->quant_spec[k+1] = -ssch->quant_spec[k+1];

                    x = ssch->offset2sfb[k];
                    ssch->max_quant_idx[g][x] = FFMAX(ssch->max_quant_idx[g][x], FFABS(ssch->quant_spec[k]));
                    x = ssch->offset2sfb[k+1];
                    ssch->max_quant_idx[g][x] = FFMAX(ssch->max_quant_idx[g][x], FFABS(ssch->quant_spec[k+1]));
                    k += 2;
                }
            }
        }
    }

    return 0;
}

static int asf_scalefac_data(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch)
{
    GetBitContext *gb = &s->gbc;
    int first_scf_found = 0;
    int scale_factor;

    scale_factor = get_bits(gb, 8);
    memset(ssch->sf_gain, 0, sizeof(ssch->sf_gain));

    for (int g = 0; g < ssch->scp.num_window_groups; g++) {
        int max_sfb = FFMIN(get_max_sfb(s, ssch, g), num_sfb_48(get_transf_length(s, ssch, g, NULL)));

        for (int sfb = 0; sfb < max_sfb; sfb++) {
            if ((ssch->sfb_cb[g][sfb]) != 0 && (ssch->max_quant_idx[g][sfb] > 0)) {
                if (first_scf_found == 1) {
                    ssch->dpcm_sf[g][sfb] = get_vlc2(gb, scale_factors_vlc.table, scale_factors_vlc.bits, 3);
                    if (ssch->dpcm_sf[g][sfb] < 0) {
                        av_log(s->avctx, AV_LOG_ERROR, "invalid scale factor\n");
                        return AVERROR_INVALIDDATA;
                    }
                    scale_factor += ssch->dpcm_sf[g][sfb] - 60;
                    if (scale_factor < 0 || scale_factor > 255) {
                        av_log(s->avctx, AV_LOG_ERROR, "invalid scale factor: %d\n", scale_factor);
                        return AVERROR_INVALIDDATA;
                    }
                } else {
                    first_scf_found = 1;
                }

                ssch->sf_gain[g][sfb] = powf(2.f, 0.25f * (scale_factor - 100));
            }
        }
    }

    return 0;
}

static int asf_snf_data(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch)
{
    GetBitContext *gb = &s->gbc;

    ssch->snf_data_exists = get_bits1(gb);
    if (ssch->snf_data_exists) {
        for (int g = 0; g < ssch->scp.num_window_groups; g++) {
            int transf_length_g = get_transf_length(s, ssch, g, NULL);
            int max_sfb = FFMIN(get_max_sfb(s, ssch, g), num_sfb_48(transf_length_g));

            for (int sfb = 0; sfb < max_sfb; sfb++) {
                if ((ssch->sfb_cb[g][sfb] == 0) || (ssch->max_quant_idx[g][sfb] == 0)) {
                    ssch->dpcm_snf[g][sfb] = get_vlc2(gb, snf_vlc.table, snf_vlc.bits, 3);
                    if (ssch->dpcm_snf[g][sfb] < 0) {
                        av_log(s->avctx, AV_LOG_ERROR, "invalid spectral noise fill data\n");
                        return AVERROR_INVALIDDATA;
                    }
                }
            }
        }
    }

    return 0;
}

static int sf_data(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch,
                   int iframe, int spec_frontend)
{
    int ret;

    if (spec_frontend == SF_ASF) {
        ret = asf_section_data(s, ss, ssch);
        if (ret < 0)
            return ret;
        ret = asf_spectral_data(s, ss, ssch);
        if (ret < 0)
            return ret;
        ret = asf_scalefac_data(s, ss, ssch);
        if (ret < 0)
            return ret;
        ret = asf_snf_data(s, ss, ssch);
        if (ret < 0)
            return ret;
    } else {
        return AVERROR_PATCHWELCOME;
    }

    return ret;
}

static int chparam_info(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch)
{
    GetBitContext *gb = &s->gbc;
    int ret;

    ssch->sap_mode = get_bits(gb, 2);

    if (ssch->sap_mode == 1) {
        for (int g = 0; g < ssch->scp.num_window_groups; g++) {
            int max_sfb_g = get_max_sfb(s, ssch, g);

            for (int sfb = 0; sfb < max_sfb_g; sfb++) {
                ssch->ms_used[g][sfb] = get_bits1(gb);
            }
        }
    }

    if (ssch->sap_mode == 3) {
        ret = sap_data(s, ss, ssch);
        if (ret < 0)
            return ret;
    }

    return 0;
}

/* the framing of a channel coded with the scale factor band information of another */
static void asf_copy_framing(SubstreamChannel *dst, const SubstreamChannel *src)
{
    dst->scp = src->scp;
    memcpy(dst->sect_sfb_offset, src->sect_sfb_offset, sizeof(dst->sect_sfb_offset));
    memcpy(dst->offset2sfb,      src->offset2sfb,      sizeof(dst->offset2sfb));
    memcpy(dst->offset2g,        src->offset2g,        sizeof(dst->offset2g));
    memcpy(dst->win_offset,      src->win_offset,      sizeof(dst->win_offset));
}

static int stereo_data(AC4DecodeContext *s, Substream *ss, int iframe)
{
    GetBitContext *gb = &s->gbc;
    int ret;

    ss->mdct_stereo_proc[0] = get_bits1(gb);
    if (ss->mdct_stereo_proc[0]) {
        ss->spec_frontend_l = SF_ASF;
        ss->spec_frontend_r = SF_ASF;
        ret = sf_info(s, ss, &ss->ssch[0], SF_ASF, 0, 0);
        if (ret < 0)
            return ret;

        asf_copy_framing(&ss->ssch[1], &ss->ssch[0]);

        ret = chparam_info(s, ss, &ss->ssch[0]);
        if (ret < 0)
            return ret;
    } else {
        ss->spec_frontend_l = get_bits1(gb);
        ret = sf_info(s, ss, &ss->ssch[0], ss->spec_frontend_l, 0, 0);
        if (ret < 0)
            return ret;
        ss->spec_frontend_r = get_bits1(gb);
        ret = sf_info(s, ss, &ss->ssch[1], ss->spec_frontend_r, 0, 0);
        if (ret < 0)
            return ret;
    }

    ret = sf_data(s, ss, &ss->ssch[0], iframe, ss->spec_frontend_l);
    if (ret < 0)
        return ret;
    ret = sf_data(s, ss, &ss->ssch[1], iframe, ss->spec_frontend_r);
    if (ret < 0)
        return ret;

    return 0;
}

static int companding_control(AC4DecodeContext *s, Substream *ss, int num_chan)
{
    GetBitContext *gb = &s->gbc;
    int sync_flag = 0;
    int need_avg = 0;
    int nc;

    if (num_chan > 1)
        sync_flag = get_bits1(gb);

    ss->ctl.compand_sync = sync_flag;
    ss->ctl.compand_avg = 0;
    nc = sync_flag ? 1 : num_chan;

    for (int i = 0; i < nc; i++) {
        ss->ctl.compand_on[i] = get_bits1(gb);
        if (!ss->ctl.compand_on[i])
            need_avg = 1;
    }

    if (need_avg == 1)
        ss->ctl.compand_avg = get_bits1(gb);

    return 0;
}

static int noise_mid_border(int aspx_tsg_ptr, int aspx_int_class, int num_atsg_sig)
{
    if (aspx_tsg_ptr == -1) {
       if (aspx_int_class == VARFIX)
           return 1;
       else
           return num_atsg_sig - 1;
    } else if (aspx_tsg_ptr >= 0) {
       if (aspx_int_class == VARFIX)
           return num_atsg_sig - 1;
       else
           return FFMAX(1, FFMIN(num_atsg_sig - 1, aspx_tsg_ptr));
    } else {
        av_assert0(0);
    }

    return 0;
}

static int freq_res(int *atsg_sig, int atsg, int aspx_tsg_ptr,
                    int num_aspx_timeslots, int aspx_freq_res_mode,
                    int *aspx_freq_res)
{
    int freq_res;

    switch (aspx_freq_res_mode) {
    case 0:
        freq_res = aspx_freq_res[atsg];
        break;
    case 1:
        freq_res = 0;
        break;
    case 2:
        if ((atsg < aspx_tsg_ptr && num_aspx_timeslots > 8) ||
            (atsg_sig[atsg+1]-atsg_sig[atsg]) > (num_aspx_timeslots/6.0+3.25))
            freq_res = 1;
        else
            freq_res = 0;
        break;
    case 3:
        freq_res = 1;
        break;
    default:
        av_assert0(0);
    }

    return freq_res;
}

static void get_tab_border(int *atsg_sig, int num_aspx_timeslots, int num_atsg)
{
    int size = (num_atsg + 1) * sizeof(int);

    switch (num_aspx_timeslots) {
    case 6:
        memcpy(atsg_sig, tab_border[0][num_atsg >> 1], size);
        break;
    case 8:
        memcpy(atsg_sig, tab_border[1][num_atsg >> 1], size);
        break;
    case 12:
        memcpy(atsg_sig, tab_border[2][num_atsg >> 1], size);
        break;
    case 15:
        memcpy(atsg_sig, tab_border[3][num_atsg >> 1], size);
        break;
    case 16:
        memcpy(atsg_sig, tab_border[4][num_atsg >> 1], size);
        break;
    default:
        av_assert0(0);
    }
}

static int aspx_atsg(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch, int iframe)
{
    int num_atsg_sig = ssch->ctl.aspx_num_env;
    int num_atsg_noise = ssch->ctl.aspx_num_noise;

    if (ssch->ctl.aspx_int_class == FIXFIX) {
        get_tab_border(ssch->ctl.atsg_sig, s->num_aspx_timeslots, num_atsg_sig);
        get_tab_border(ssch->ctl.atsg_noise, s->num_aspx_timeslots, num_atsg_noise);
        ssch->ctl.atsg_freqres[0] = freq_res(ssch->ctl.atsg_sig, 0, 0, s->num_aspx_timeslots,
                                         ss->ctl.aspx_freq_res_mode, ssch->ctl.aspx_freq_res);
        for (int atsg = 1; atsg < num_atsg_sig; atsg++)
            ssch->ctl.atsg_freqres[atsg] = ssch->ctl.atsg_freqres[0];
    } else {
        switch (ssch->ctl.aspx_int_class) {
        case FIXVAR:
            ssch->ctl.atsg_sig[0] = 0;
            ssch->ctl.atsg_sig[num_atsg_sig] = ssch->ctl.aspx_var_bord_right + s->num_aspx_timeslots;
            for (int tsg = 0; tsg < ssch->ctl.aspx_num_rel_right; tsg++)
                ssch->ctl.atsg_sig[num_atsg_sig-tsg-1] = ssch->ctl.atsg_sig[num_atsg_sig-tsg] - ssch->ctl.aspx_rel_bord_right[tsg];
            break;
        case VARFIX:
            if (iframe)
                ssch->ctl.atsg_sig[0] = ssch->ctl.aspx_var_bord_left;
            else
                ssch->ctl.atsg_sig[0] = ssch->ctl.previous_stop_pos - s->num_aspx_timeslots;
            ssch->ctl.atsg_sig[num_atsg_sig] = s->num_aspx_timeslots;
            for (int tsg = 0; tsg < ssch->ctl.aspx_num_rel_left; tsg++)
                ssch->ctl.atsg_sig[tsg+1] = ssch->ctl.atsg_sig[tsg] + ssch->ctl.aspx_rel_bord_left[tsg];
            break;
        case VARVAR:
            if (iframe)
                ssch->ctl.atsg_sig[0] = ssch->ctl.aspx_var_bord_left;
            else
                ssch->ctl.atsg_sig[0] = ssch->ctl.previous_stop_pos - s->num_aspx_timeslots;
            ssch->ctl.atsg_sig[num_atsg_sig] = ssch->ctl.aspx_var_bord_right + s->num_aspx_timeslots;
            for (int tsg = 0; tsg < ssch->ctl.aspx_num_rel_left; tsg++)
                ssch->ctl.atsg_sig[tsg+1] = ssch->ctl.atsg_sig[tsg] + ssch->ctl.aspx_rel_bord_left[tsg];
            for (int tsg = 0; tsg < ssch->ctl.aspx_num_rel_right; tsg++)
                ssch->ctl.atsg_sig[num_atsg_sig-tsg-1] = ssch->ctl.atsg_sig[num_atsg_sig-tsg] - ssch->ctl.aspx_rel_bord_right[tsg];
            break;
        }

        ssch->ctl.atsg_noise[0] = ssch->ctl.atsg_sig[0];
        ssch->ctl.atsg_noise[num_atsg_noise] = ssch->ctl.atsg_sig[num_atsg_sig];
        if (num_atsg_noise > 1)
            ssch->ctl.atsg_noise[1] = ssch->ctl.atsg_sig[noise_mid_border(ssch->ctl.aspx_tsg_ptr,
                                                                  ssch->ctl.aspx_int_class,
                                                                  num_atsg_sig)];
        for (int atsg = 0; atsg < num_atsg_sig; atsg++)
            ssch->ctl.atsg_freqres[atsg] = freq_res(ssch->ctl.atsg_sig, atsg, ssch->ctl.aspx_tsg_ptr,
                                                s->num_aspx_timeslots, ss->ctl.aspx_freq_res_mode,
                                                ssch->ctl.aspx_freq_res);
    }

    /* the borders must ascend and stay within the QMF buffers */
    for (int atsg = 0; atsg < num_atsg_sig; atsg++) {
        if (ssch->ctl.atsg_sig[atsg] < 0 || ssch->ctl.atsg_sig[atsg] >= ssch->ctl.atsg_sig[atsg + 1]) {
            av_log(s->avctx, AV_LOG_ERROR, "invalid aspx envelope borders\n");
            ssch->ctl.previous_stop_pos = s->num_aspx_timeslots;
            return AVERROR_INVALIDDATA;
        }
    }
    if (ssch->ctl.atsg_sig[num_atsg_sig] * s->num_ts_in_ats > s->num_qmf_timeslots + s->ts_offset_hfgen) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid aspx stop position\n");
        ssch->ctl.previous_stop_pos = s->num_aspx_timeslots;
        return AVERROR_INVALIDDATA;
    }

    ssch->ctl.previous_stop_pos = ssch->ctl.atsg_sig[num_atsg_sig];

    for (int atsg = 0; atsg < num_atsg_sig; atsg++) {
        if (ssch->ctl.atsg_freqres[atsg]) {
            ssch->ctl.num_sbg_sig[atsg] = ssch->ctl.num_sbg_sig_highres;
            memcpy(ssch->ctl.sbg_sig[atsg], ssch->ctl.sbg_sig_highres, 24 * 4);
        } else {
            ssch->ctl.num_sbg_sig[atsg] = ssch->ctl.num_sbg_sig_lowres;
            memcpy(ssch->ctl.sbg_sig[atsg], ssch->ctl.sbg_sig_lowres, 24 * 4);
        }
    }

    return 0;
}

static int aspx_framing(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch, int iframe)
{
    GetBitContext *gb = &s->gbc;

    ssch->ctl.aspx_num_rel_left = 0;
    ssch->ctl.aspx_num_rel_right = 0;

    ssch->ctl.aspx_int_class = get_vlc2(gb, aspx_int_class_vlc.table, aspx_int_class_vlc.bits, 1);
    if (ssch->ctl.aspx_int_class < 0) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid aspx int class: %d\n", ssch->ctl.aspx_int_class);
        return AVERROR_INVALIDDATA;
    }

    ssch->ctl.aspx_num_env_prev = ssch->ctl.aspx_num_env;
    ssch->ctl.aspx_tsg_ptr_prev = ssch->ctl.aspx_tsg_ptr;
    ssch->ctl.aspx_tsg_ptr = -1;    // FIXFIX intervals have no transient

    switch (ssch->ctl.aspx_int_class) {
    case FIXFIX:
        ssch->ctl.aspx_num_env = 1 << get_bits(gb, 1 + ss->ctl.aspx_num_env_bits_fixfix);
        if (ssch->ctl.aspx_num_env > 4) {
            av_log(s->avctx, AV_LOG_ERROR, "invalid aspx num env in FIXFIX: %d\n", ssch->ctl.aspx_num_env);
            ssch->ctl.aspx_num_env = ssch->ctl.aspx_num_env_prev;
            return AVERROR_INVALIDDATA;
        }

        if (ss->ctl.aspx_freq_res_mode == 0)
            ssch->ctl.aspx_freq_res[0] = get_bits1(gb);
        break;
    case FIXVAR:
        ssch->ctl.aspx_var_bord_right = get_bits(gb, 2);
        ssch->ctl.aspx_num_rel_right = get_bits(gb, 1 + (s->num_aspx_timeslots > 8));
        for (int i = 0; i < ssch->ctl.aspx_num_rel_right; i++)
            ssch->ctl.aspx_rel_bord_right[i] = 2 * get_bits(gb, 1 + (s->num_aspx_timeslots > 8)) + 2;
        break;
    case VARFIX:
        if (iframe)
            ssch->ctl.aspx_var_bord_left = get_bits(gb, 2);
        ssch->ctl.aspx_num_rel_left = get_bits(gb, 1 + (s->num_aspx_timeslots > 8));
        for (int i = 0; i < ssch->ctl.aspx_num_rel_left; i++)
            ssch->ctl.aspx_rel_bord_left[i] = 2 * get_bits(gb, 1 + (s->num_aspx_timeslots > 8)) + 2;
        break;
    case VARVAR:
        if (iframe)
            ssch->ctl.aspx_var_bord_left = get_bits(gb, 2);
        ssch->ctl.aspx_num_rel_left = get_bits(gb, 1 + (s->num_aspx_timeslots > 8));
        for (int i = 0; i < ssch->ctl.aspx_num_rel_left; i++)
            ssch->ctl.aspx_rel_bord_left[i] = 2 * get_bits(gb, 1 + (s->num_aspx_timeslots > 8)) + 2;
        ssch->ctl.aspx_var_bord_right = get_bits(gb, 2);
        ssch->ctl.aspx_num_rel_right = get_bits(gb, 1 + (s->num_aspx_timeslots > 8));
        for (int i = 0; i < ssch->ctl.aspx_num_rel_right; i++)
            ssch->ctl.aspx_rel_bord_right[i] = 2 * get_bits(gb, 1 + (s->num_aspx_timeslots > 8)) + 2;
        break;
    }

    if (ssch->ctl.aspx_int_class != FIXFIX) {
        int ptr_bits;

        ssch->ctl.aspx_num_env = ssch->ctl.aspx_num_rel_left + ssch->ctl.aspx_num_rel_right + 1;
        if (ssch->ctl.aspx_num_env > 5) {
            av_log(s->avctx, AV_LOG_ERROR, "invalid aspx num env: %d (class %d)\n", ssch->ctl.aspx_num_env, ssch->ctl.aspx_int_class);
            ssch->ctl.aspx_num_env = ssch->ctl.aspx_num_env_prev;
            return AVERROR_INVALIDDATA;
        }

        ptr_bits = ceilf(logf(ssch->ctl.aspx_num_env + 2) / logf(2));
        ssch->ctl.aspx_tsg_ptr = (int)get_bits(gb, ptr_bits) - 1;
        if (ss->ctl.aspx_freq_res_mode == 0)
            for (int env = 0; env < ssch->ctl.aspx_num_env; env++)
                ssch->ctl.aspx_freq_res[env] = get_bits1(gb);
    }

    ssch->ctl.aspx_num_noise_prev = ssch->ctl.aspx_num_noise;

    if (ssch->ctl.aspx_num_env > 1)
        ssch->ctl.aspx_num_noise = 2;
    else
        ssch->ctl.aspx_num_noise = 1;

    if (!ssch->ctl.aspx_num_env_prev)
        ssch->ctl.aspx_num_env_prev = ssch->ctl.aspx_num_env;
    if (!ssch->ctl.aspx_num_noise_prev)
        ssch->ctl.aspx_num_noise_prev = ssch->ctl.aspx_num_noise;

    return aspx_atsg(s, ss, ssch, iframe);
}

/* aspx_balance = 1: the second channel of a pair has the framing of the first one */
static void aspx_copy_framing(SubstreamChannel *dst, const SubstreamChannel *src)
{
    dst->ctl.aspx_num_env_prev   = dst->ctl.aspx_num_env ? dst->ctl.aspx_num_env : src->ctl.aspx_num_env;
    dst->ctl.aspx_num_noise_prev = dst->ctl.aspx_num_noise ? dst->ctl.aspx_num_noise : src->ctl.aspx_num_noise;
    dst->ctl.aspx_num_env        = src->ctl.aspx_num_env;
    dst->ctl.aspx_num_noise      = src->ctl.aspx_num_noise;
    dst->ctl.aspx_int_class      = src->ctl.aspx_int_class;
    dst->ctl.aspx_tsg_ptr_prev   = dst->ctl.aspx_tsg_ptr;
    dst->ctl.aspx_tsg_ptr        = src->ctl.aspx_tsg_ptr;
    dst->ctl.previous_stop_pos   = src->ctl.previous_stop_pos;
    memcpy(dst->ctl.atsg_freqres, src->ctl.atsg_freqres, sizeof(dst->ctl.atsg_freqres));
    memcpy(dst->ctl.atsg_sig, src->ctl.atsg_sig, sizeof(dst->ctl.atsg_sig));
    memcpy(dst->ctl.atsg_noise, src->ctl.atsg_noise, sizeof(dst->ctl.atsg_noise));
    memcpy(dst->ctl.num_sbg_sig, src->ctl.num_sbg_sig, sizeof(dst->ctl.num_sbg_sig));
    memcpy(dst->ctl.sbg_sig, src->ctl.sbg_sig, sizeof(dst->ctl.sbg_sig));
}

static void aspx_delta_dir(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    GetBitContext *gb = &s->gbc;

    for (int env = 0; env < ssch->ctl.aspx_num_env; env++)
        ssch->ctl.aspx_sig_delta_dir[env] = get_bits1(gb);

    for (int env = 0; env < ssch->ctl.aspx_num_noise; env++)
        ssch->ctl.aspx_noise_delta_dir[env] = get_bits1(gb);
}

static int aspx_hfgen_iwc_2ch(AC4DecodeContext *s, Substream *ss,
                              SubstreamChannel *ssch0,
                              SubstreamChannel *ssch1,
                              int aspx_balance)
{
    GetBitContext *gb = &s->gbc;
    int aspx_tic_left = 0, aspx_tic_right = 0;

    memcpy(ssch0->ctl.aspx_tna_mode_prev, ssch0->ctl.aspx_tna_mode, sizeof(ssch0->ctl.aspx_tna_mode));
    memcpy(ssch1->ctl.aspx_tna_mode_prev, ssch1->ctl.aspx_tna_mode, sizeof(ssch1->ctl.aspx_tna_mode));

    for (int n = 0; n < ssch0->ctl.num_sbg_noise; n++)
        ssch0->ctl.aspx_tna_mode[n] = get_bits(gb, 2);
    if (aspx_balance == 0) {
        for (int n = 0; n < ssch0->ctl.num_sbg_noise; n++)
            ssch1->ctl.aspx_tna_mode[n] = get_bits(gb, 2);
    } else {
        for (int n = 0; n < ssch0->ctl.num_sbg_noise; n++)
            ssch1->ctl.aspx_tna_mode[n] = ssch0->ctl.aspx_tna_mode[n];
    }
    memset(ssch0->ctl.aspx_add_harmonic, 0, sizeof(ssch0->ctl.aspx_add_harmonic));
    memset(ssch1->ctl.aspx_add_harmonic, 0, sizeof(ssch1->ctl.aspx_add_harmonic));
    if (get_bits1(gb)) {
        for (int n = 0; n < ssch0->ctl.num_sbg_sig_highres; n++)
            ssch0->ctl.aspx_add_harmonic[n] = get_bits1(gb);
    }
    if (get_bits1(gb)) {
        for (int n = 0; n < ssch0->ctl.num_sbg_sig_highres; n++)
            ssch1->ctl.aspx_add_harmonic[n] = get_bits1(gb);
    }

    for (int n = 0; n < ssch0->ctl.num_sbg_sig_highres; n++)
        ssch0->ctl.aspx_fic_used_in_sfb[n] = ssch1->ctl.aspx_fic_used_in_sfb[n] = 0;

    if (get_bits1(gb)) {
        if (get_bits1(gb)) {
            for (int n = 0; n < ssch0->ctl.num_sbg_sig_highres; n++)
                ssch0->ctl.aspx_fic_used_in_sfb[n] = get_bits1(gb);
        }

        if (get_bits1(gb)) {
            for (int n = 0; n < ssch0->ctl.num_sbg_sig_highres; n++)
                ssch1->ctl.aspx_fic_used_in_sfb[n] = get_bits1(gb);
        }
    }

    for (int n = 0; n < s->num_aspx_timeslots; n++)
        ssch0->ctl.aspx_tic_used_in_slot[n] = ssch1->ctl.aspx_tic_used_in_slot[n] = 0;

    if (get_bits1(gb)) {
        int aspx_tic_copy = get_bits1(gb);

        if (aspx_tic_copy == 0) {
            aspx_tic_left = get_bits1(gb);
            aspx_tic_right = get_bits1(gb);
        }

        if (aspx_tic_copy || aspx_tic_left) {
            for (int n = 0; n < s->num_aspx_timeslots; n++)
                ssch0->ctl.aspx_tic_used_in_slot[n] = get_bits1(gb);
        }

        if (aspx_tic_right) {
            for (int n = 0; n < s->num_aspx_timeslots; n++)
                ssch1->ctl.aspx_tic_used_in_slot[n] = get_bits1(gb);
        }

        if (aspx_tic_copy) {
            for (int n = 0; n < s->num_aspx_timeslots; n++)
                ssch1->ctl.aspx_tic_used_in_slot[n] = ssch0->ctl.aspx_tic_used_in_slot[n];
        }
    }

    return 0;
}

static const AC4VLC *get_aspx_hcb(int data_type, int quant_mode, int stereo_mode, int hcb_type)
{
    const AC4VLC *aspx_cb;

    if (data_type == DT_SIGNAL)
        aspx_cb = &aspx_codebook_signal_vlc[stereo_mode][quant_mode][hcb_type];
    else // NOISE
        aspx_cb = &aspx_codebook_noise_vlc[stereo_mode][hcb_type];

    return aspx_cb;
}

static int get_aspx_off(int data_type, int quant_mode, int stereo_mode, int hcb_type)
{
    int off;

    if (data_type == DT_SIGNAL)
        off = aspx_codebook_signal_off[stereo_mode][quant_mode][hcb_type];
    else // NOISE
        off = aspx_codebook_noise_off[stereo_mode][hcb_type];

    return off;
}

static int aspx_huff_data(AC4DecodeContext *s,
                          int data_type, int num_sbg,
                          int quant_mode, int stereo_mode,
                          int direction, int *data)
{
    GetBitContext *gb = &s->gbc;
    const AC4VLC *aspx_cb;
    int aspx_off;

    if (direction == 0) { // FREQ
        aspx_cb = get_aspx_hcb(data_type, quant_mode, stereo_mode, F0);
        aspx_off = get_aspx_off(data_type, quant_mode, stereo_mode, F0);
        data[0] = get_vlc2(gb, aspx_cb->table, aspx_cb->bits, 3);
        if (data[0] < 0) {
            av_log(s->avctx, AV_LOG_ERROR, "invalid A-SPX first value\n");
            return AVERROR_INVALIDDATA;
        }
        data[0] -= aspx_off;
        aspx_cb = get_aspx_hcb(data_type, quant_mode, stereo_mode, DF);
        aspx_off = get_aspx_off(data_type, quant_mode, stereo_mode, DF);
        for (int i = 1; i < num_sbg; i++) {
            data[i] = get_vlc2(gb, aspx_cb->table, aspx_cb->bits, 3);
            if (data[i] < 0) {
                av_log(s->avctx, AV_LOG_ERROR, "invalid A-SPX frequency delta\n");
                return AVERROR_INVALIDDATA;
            }
            data[i] -= aspx_off;
        }
    } else { // TIME
        aspx_cb = get_aspx_hcb(data_type, quant_mode, stereo_mode, DT);
        aspx_off = get_aspx_off(data_type, quant_mode, stereo_mode, DT);
        for (int i = 0; i < num_sbg; i++) {
            data[i] = get_vlc2(gb, aspx_cb->table, aspx_cb->bits, 3);
            if (data[i] < 0) {
                av_log(s->avctx, AV_LOG_ERROR, "invalid A-SPX time delta\n");
                return AVERROR_INVALIDDATA;
            }
            data[i] -= aspx_off;
        }
    }

    return 0;
}

static int aspx_ec_data(AC4DecodeContext *s,
                        Substream *ss,
                        SubstreamChannel *ssch,
                        int data_type, int num_env,
                        uint8_t *freq_res, int quant_mode,
                        int stereo_mode, int *direction)
{
    int dir, num_sbg, ret;

    for (int env = 0; env < num_env; env++) {
        if (data_type == DT_SIGNAL) {
            if (freq_res[env])
                num_sbg = ssch->ctl.num_sbg_sig_highres;
            else
                num_sbg = ssch->ctl.num_sbg_sig_lowres;
        } else {
            num_sbg = ssch->ctl.num_sbg_noise;
        }
        dir = direction[env];
        ret = aspx_huff_data(s, data_type, num_sbg, quant_mode, stereo_mode, dir,
                             ssch->ctl.aspx_data[data_type][env]);
        if (ret < 0)
            return ret;
    }

    return 0;
}

static int is_element_of_sbg_patches(int sbg_lim_sbg, int *sbg_patches,
                                     int num_sbg_patches)
{
    for (int i = 0; i <= num_sbg_patches; i++) {
        if (sbg_patches[i] == sbg_lim_sbg)
            return 1;
    }

    return 0;
}

static void remove_element(int *sbg_lim, int num_sbg_lim, int sbg)
{
    for (int i = sbg; i < num_sbg_lim; i++)
        sbg_lim[i] = sbg_lim[i + 1];
}

static int cmpints(const void *p1, const void *p2)
{
    int left  = *(const int *)p1;
    int right = *(const int *)p2;
    return FFDIFFSIGN(left, right);
}

static int aspx_elements(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch,
                         int iframe)
{
    int sb, j, sbg = 0, goal_sb, msb, usb;
    int source_band_low;
    int tries = 64;
    int idx[6];

    const int config = 1 + (ss->ctl.aspx_start_freq | ss->ctl.aspx_stop_freq << 3 |
                            ss->ctl.aspx_master_freq_scale << 5);

    ssch->ctl.master_reset = iframe && ssch->ctl.master_config != config;
    if (ssch->ctl.master_reset) {
        ssch->ctl.master_config = config;
        if (ss->ctl.aspx_master_freq_scale == 1) {
            ssch->ctl.num_sbg_master = 22 - 2 * ss->ctl.aspx_start_freq - 2 * ss->ctl.aspx_stop_freq;
            for (int sbg = 0; sbg <= ssch->ctl.num_sbg_master; sbg++) {
                ssch->ctl.sbg_master[sbg] = sbg_template_highres[2 * ss->ctl.aspx_start_freq + sbg];
            }
        } else {
            ssch->ctl.num_sbg_master = 20 - 2 * ss->ctl.aspx_start_freq - 2 * ss->ctl.aspx_stop_freq;
            for (int sbg = 0; sbg <= ssch->ctl.num_sbg_master; sbg++) {
                ssch->ctl.sbg_master[sbg] = sbg_template_lowres[2 * ss->ctl.aspx_start_freq + sbg];
            }
        }
    }

    if (ssch->ctl.num_sbg_master <= ssch->ctl.aspx_xover_subband_offset) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid aspx subband groups\n");
        return AVERROR_INVALIDDATA;
    }

    ssch->ctl.sba = ssch->ctl.sbg_master[0];
    ssch->ctl.sbz = ssch->ctl.sbg_master[ssch->ctl.num_sbg_master];

    ssch->ctl.num_sbg_sig_highres = ssch->ctl.num_sbg_master - ssch->ctl.aspx_xover_subband_offset;
    for (int sbg = 0; sbg <= ssch->ctl.num_sbg_sig_highres; sbg++)
        ssch->ctl.sbg_sig_highres[sbg] = ssch->ctl.sbg_master[sbg + ssch->ctl.aspx_xover_subband_offset];

    ssch->ctl.sbx = ssch->ctl.sbg_sig_highres[0];
    if (ssch->ctl.sbx <= 0)
        return AVERROR_INVALIDDATA;
    ssch->ctl.num_sb_aspx = ssch->ctl.sbg_sig_highres[ssch->ctl.num_sbg_sig_highres] - ssch->ctl.sbx;

    ssch->ctl.num_sbg_sig_lowres = ssch->ctl.num_sbg_sig_highres - floorf(ssch->ctl.num_sbg_sig_highres / 2.);
    ssch->ctl.sbg_sig_lowres[0] = ssch->ctl.sbg_sig_highres[0];
    if ((ssch->ctl.num_sbg_sig_highres & 1) == 0) {
        for (int sbg = 1; sbg <= ssch->ctl.num_sbg_sig_lowres; sbg++)
            ssch->ctl.sbg_sig_lowres[sbg] = ssch->ctl.sbg_sig_highres[2*sbg];
    } else {
        for (int sbg = 1; sbg <= ssch->ctl.num_sbg_sig_lowres; sbg++)
            ssch->ctl.sbg_sig_lowres[sbg] = ssch->ctl.sbg_sig_highres[2*sbg-1];
    }

    ssch->ctl.num_sbg_sig[0] = ssch->ctl.num_sbg_sig_lowres;
    ssch->ctl.num_sbg_sig[1] = ssch->ctl.num_sbg_sig_highres;

    ssch->ctl.num_sbg_noise = FFMAX(1, floorf(ss->ctl.aspx_noise_sbg * log2f(ssch->ctl.sbz / (float)ssch->ctl.sbx) + 0.5));
    if (ssch->ctl.num_sbg_noise > 5) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid num sbg noise: %d\n", ssch->ctl.num_sbg_noise);
        return AVERROR_INVALIDDATA;
    }

    idx[0] = 0;
    ssch->ctl.sbg_noise[0] = ssch->ctl.sbg_sig_lowres[0];
    for (int sbg = 1; sbg <= ssch->ctl.num_sbg_noise; sbg++) {
        idx[sbg] = idx[sbg-1];
        idx[sbg] += floorf((ssch->ctl.num_sbg_sig_lowres - idx[sbg - 1]) / (float)(ssch->ctl.num_sbg_noise + 1 - sbg));
        ssch->ctl.sbg_noise[sbg] = ssch->ctl.sbg_sig_lowres[idx[sbg]];
    }

    msb = ssch->ctl.sba;
    usb = ssch->ctl.sbx;
    ssch->ctl.num_sbg_patches = 0;
    if (s->fs_index)
        goal_sb = 43;
    else
        goal_sb = 46;
    if (ss->ctl.aspx_master_freq_scale == 1)
        source_band_low = 4;
    else
        source_band_low = 2;

    if (goal_sb < ssch->ctl.sbx + ssch->ctl.num_sb_aspx) {
        for (int i = 0; ssch->ctl.sbg_master[i] < goal_sb; i++)
            sbg = i + 1;
    } else {
        sbg = ssch->ctl.num_sbg_master;
    }

    do {
        int odd;

        j = sbg;
        sb = ssch->ctl.sbg_master[j];
        odd = (sb - 2 + ssch->ctl.sba) % 2;

        while (sb > (ssch->ctl.sba - source_band_low + msb - odd) && j >= 1) {
            j--;
            sb = ssch->ctl.sbg_master[j];
            odd = (sb - 2 + ssch->ctl.sba) % 2;
        }

        if (ssch->ctl.num_sbg_patches >= FF_ARRAY_ELEMS(ssch->ctl.sbg_patch_num_sb) ||
            ssch->ctl.sba - odd - FFMAX(sb - usb, 0) < 0 || !tries--) {
            av_log(s->avctx, AV_LOG_ERROR, "invalid aspx patches\n");
            ssch->ctl.num_sbg_patches = 0;
            return AVERROR_INVALIDDATA;
        }
        ssch->ctl.sbg_patch_num_sb[ssch->ctl.num_sbg_patches] = FFMAX(sb - usb, 0);
        ssch->ctl.sbg_patch_start_sb[ssch->ctl.num_sbg_patches] = ssch->ctl.sba - odd - FFMAX(sb - usb, 0);
        if (ssch->ctl.sbg_patch_num_sb[ssch->ctl.num_sbg_patches] > 0) {
            usb = sb;
            msb = sb;
            ssch->ctl.num_sbg_patches++;
        } else {
            msb = ssch->ctl.sbx;
        }

        if (ssch->ctl.sbg_master[sbg] - sb < 3)
            sbg = ssch->ctl.num_sbg_master;
    } while (sb != (ssch->ctl.sbx + ssch->ctl.num_sb_aspx) && j > 0);

    if ((ssch->ctl.num_sbg_patches > 1) && (ssch->ctl.sbg_patch_num_sb[ssch->ctl.num_sbg_patches - 1] < 3))
        ssch->ctl.num_sbg_patches--;

    if (ssch->ctl.num_sbg_patches >= FF_ARRAY_ELEMS(ssch->ctl.sbg_patches))
        return AVERROR_INVALIDDATA;

    ssch->ctl.sbg_patches[0] = ssch->ctl.sbx;
    for (int i = 1; i <= ssch->ctl.num_sbg_patches; i++)
        ssch->ctl.sbg_patches[i] = ssch->ctl.sbg_patches[i-1] + ssch->ctl.sbg_patch_num_sb[i-1];

    /* Copy sbg_sig_lowres into lower part of limiter table */
    for (int sbg = 0; sbg <= ssch->ctl.num_sbg_sig_lowres; sbg++)
        ssch->ctl.sbg_lim[sbg] = ssch->ctl.sbg_sig_lowres[sbg];

    /* Copy patch borders into higher part of limiter table */
    for (int sbg = 1; sbg < ssch->ctl.num_sbg_patches; sbg++)
        ssch->ctl.sbg_lim[sbg + ssch->ctl.num_sbg_sig_lowres] = ssch->ctl.sbg_patches[sbg];

    /* Sort patch borders + low res sbg into temporary limiter table */
    ssch->ctl.num_sbg_lim = ssch->ctl.num_sbg_sig_lowres + ssch->ctl.num_sbg_patches - 1;
    AV_QSORT(ssch->ctl.sbg_lim, ssch->ctl.num_sbg_lim + 1, int, cmpints);
    sbg = 1;

    while (sbg <= ssch->ctl.num_sbg_lim) {
        float num_octaves = log2(ssch->ctl.sbg_lim[sbg] / (float)ssch->ctl.sbg_lim[sbg - 1]);

        if (num_octaves < 0.245) {
            if (ssch->ctl.sbg_lim[sbg] == ssch->ctl.sbg_lim[sbg-1]) {
                remove_element(ssch->ctl.sbg_lim, ssch->ctl.num_sbg_lim, sbg);
                ssch->ctl.num_sbg_lim--;
                continue;
            } else {
                /* the last border stays too, the table has to cover the whole range */
                if (sbg == ssch->ctl.num_sbg_lim ||
                    is_element_of_sbg_patches(ssch->ctl.sbg_lim[sbg],
                                              ssch->ctl.sbg_patches,
                                              ssch->ctl.num_sbg_patches)) {
                    if (is_element_of_sbg_patches(ssch->ctl.sbg_lim[sbg - 1],
                                                  ssch->ctl.sbg_patches,
                                                  ssch->ctl.num_sbg_patches)) {
                        sbg++;
                        continue;
                    } else {
                        remove_element(ssch->ctl.sbg_lim, ssch->ctl.num_sbg_lim, sbg - 1);
                        ssch->ctl.num_sbg_lim--;
                        continue;
                    }
                } else {
                    remove_element(ssch->ctl.sbg_lim, ssch->ctl.num_sbg_lim, sbg);
                    ssch->ctl.num_sbg_lim--;
                    continue;
                }
            }
        } else {
            sbg++;
            continue;
        }
    }

    return 0;
}

static int aspx_data_2ch(AC4DecodeContext *s, Substream *ss,
                         SubstreamChannel *ssch0, SubstreamChannel *ssch1,
                         int iframe)
{
    GetBitContext *gb = &s->gbc;
    int ret;

    if (iframe) {
        ssch0->ctl.aspx_xover_subband_offset = get_bits(gb, 3);
        ssch1->ctl.aspx_xover_subband_offset = ssch0->ctl.aspx_xover_subband_offset;
    }

    ret = aspx_elements(s, ss, ssch0, iframe);
    if (ret < 0)
        return ret;
    ret = aspx_elements(s, ss, ssch1, iframe);
    if (ret < 0)
        return ret;

    ret = aspx_framing(s, ss, ssch0, iframe);
    if (ret < 0)
        return ret;

    ssch0->ctl.aspx_qmode_env = ssch1->ctl.aspx_qmode_env = ss->ctl.aspx_quant_mode_env;
    if (ssch0->ctl.aspx_int_class == FIXFIX && ssch0->ctl.aspx_num_env == 1)
        ssch0->ctl.aspx_qmode_env = ssch1->ctl.aspx_qmode_env = 0;

    ssch0->ctl.aspx_balance = ssch1->ctl.aspx_balance = get_bits1(gb);

    if (ssch0->ctl.aspx_balance == 0) {
        ret = aspx_framing(s, ss, ssch1, iframe);
        if (ret < 0)
            return ret;
        ssch1->ctl.aspx_qmode_env = ss->ctl.aspx_quant_mode_env;
        if (ssch1->ctl.aspx_int_class == FIXFIX && ssch1->ctl.aspx_num_env == 1)
            ssch1->ctl.aspx_qmode_env = 0;
    } else {
        aspx_copy_framing(ssch1, ssch0);
    }

    aspx_delta_dir(s, ssch0);
    aspx_delta_dir(s, ssch1);
    aspx_hfgen_iwc_2ch(s, ss, ssch0, ssch1, ssch0->ctl.aspx_balance);

    ret = aspx_ec_data(s, ss, ssch0, DT_SIGNAL,
                       ssch0->ctl.aspx_num_env,
                       ssch0->ctl.atsg_freqres,
                       ssch0->ctl.aspx_qmode_env,
                       SM_LEVEL,
                       ssch0->ctl.aspx_sig_delta_dir);
    if (ret < 0)
        return ret;
    ret = aspx_ec_data(s, ss, ssch1, DT_SIGNAL,
                       ssch1->ctl.aspx_num_env,
                       ssch1->ctl.atsg_freqres,
                       ssch1->ctl.aspx_qmode_env,
                       ssch0->ctl.aspx_balance ? SM_BALANCE : SM_LEVEL,
                       ssch1->ctl.aspx_sig_delta_dir);
    if (ret < 0)
        return ret;
    ret = aspx_ec_data(s, ss, ssch0, DT_NOISE,
                       ssch0->ctl.aspx_num_noise,
                       0,
                       0,
                       SM_LEVEL,
                       ssch0->ctl.aspx_noise_delta_dir);
    if (ret < 0)
        return ret;
    ret = aspx_ec_data(s, ss, ssch1, DT_NOISE,
                       ssch1->ctl.aspx_num_noise,
                       0,
                       0,
                       ssch0->ctl.aspx_balance ? SM_BALANCE : SM_LEVEL,
                       ssch1->ctl.aspx_noise_delta_dir);
    if (ret < 0)
        return ret;

    ssch0->ctl.aspx_present = ssch1->ctl.aspx_present = 1;

    return 0;
}

static int aspx_hfgen_iwc_1ch(AC4DecodeContext *s, Substream *ss,
                              SubstreamChannel *ssch)
{
    GetBitContext *gb = &s->gbc;

    memcpy(ssch->ctl.aspx_tna_mode_prev, ssch->ctl.aspx_tna_mode, sizeof(ssch->ctl.aspx_tna_mode));

    for (int n = 0; n < ssch->ctl.num_sbg_noise; n++)
        ssch->ctl.aspx_tna_mode[n] = get_bits(gb, 2);
    memset(ssch->ctl.aspx_add_harmonic, 0, sizeof(ssch->ctl.aspx_add_harmonic));
    if (get_bits1(gb)) {
        for (int n = 0; n < ssch->ctl.num_sbg_sig_highres; n++)
            ssch->ctl.aspx_add_harmonic[n] = get_bits1(gb);
    }

    for (int n = 0; n < ssch->ctl.num_sbg_sig_highres; n++)
        ssch->ctl.aspx_fic_used_in_sfb[n] = 0;

    if (get_bits1(gb)) {
        for (int n = 0; n < ssch->ctl.num_sbg_sig_highres; n++)
            ssch->ctl.aspx_fic_used_in_sfb[n] = get_bits1(gb);
    }

    for (int n = 0; n < s->num_aspx_timeslots; n++)
        ssch->ctl.aspx_tic_used_in_slot[n] = 0;

    if (get_bits1(gb)) {
        for (int n = 0; n < s->num_aspx_timeslots; n++)
            ssch->ctl.aspx_tic_used_in_slot[n] = get_bits1(gb);
    }

    return 0;
}

static int aspx_data_1ch(AC4DecodeContext *s, Substream *ss,
                         SubstreamChannel *ssch, int iframe)
{
    GetBitContext *gb = &s->gbc;
    int ret;

    if (iframe)
        ssch->ctl.aspx_xover_subband_offset = get_bits(gb, 3);

    ssch->ctl.aspx_balance = 0;

    ret = aspx_elements(s, ss, ssch, iframe);
    if (ret < 0)
        return ret;

    ret = aspx_framing(s, ss, ssch, iframe);
    if (ret < 0)
        return ret;

    ssch->ctl.aspx_qmode_env = ss->ctl.aspx_quant_mode_env;
    if (ssch->ctl.aspx_int_class == FIXFIX && ssch->ctl.aspx_num_env == 1)
        ssch->ctl.aspx_qmode_env = 0;

    aspx_delta_dir(s, ssch);
    aspx_hfgen_iwc_1ch(s, ss, ssch);

    ret = aspx_ec_data(s, ss, ssch, DT_SIGNAL,
                       ssch->ctl.aspx_num_env,
                       ssch->ctl.atsg_freqres,
                       ssch->ctl.aspx_qmode_env,
                       0,
                       ssch->ctl.aspx_sig_delta_dir);
    if (ret < 0)
        return ret;
    ret = aspx_ec_data(s, ss, ssch, DT_NOISE,
                       ssch->ctl.aspx_num_noise,
                       0,
                       0,
                       0,
                       ssch->ctl.aspx_noise_delta_dir);
    if (ret < 0)
        return ret;

    ssch->ctl.aspx_present = 1;

    return 0;
}

static int acpl_framing_data(AC4DecodeContext *s, Substream *ss,
                             SubstreamChannel *ssch)
{
    GetBitContext *gb = &s->gbc;

    ssch->ctl.acpl_interpolation_type = get_bits1(gb);
    ssch->ctl.acpl_num_param_sets_cod = get_bits1(gb);
    if (ssch->ctl.acpl_interpolation_type) {
        for (int ps = 0; ps < ssch->ctl.acpl_num_param_sets_cod + 1; ps++)
            ssch->ctl.acpl_param_timeslot[ps] = get_bits(gb, 5);
    }

    return 0;
}

static const AC4VLC *get_acpl_hcb(int data_type, int quant_mode, int hcb_type)
{
    const AC4VLC *acpl_cb;

    acpl_cb = &acpl_codebook_vlc[data_type][quant_mode][hcb_type];

    return acpl_cb;
}

/* Huffman codebook offsets cb_off (TS 103 190-1 table A.34 ff.), by [alpha, beta, beta3, gamma][fine, coarse][F0, DF, DT] */
static const uint8_t acpl_cb_off[4][2][3] = {
    { { 0, 32, 32 }, { 0, 16, 16 } },
    { { 0,  8,  8 }, { 0,  4,  4 } },
    { { 0, 16, 16 }, { 0,  8,  8 } },
    { { 20, 40, 40 }, { 10, 20, 20 } },
};

static int acpl_huff_data(AC4DecodeContext *s,
                          int data_type, int data_bands,
                          int start_band, int quant_mode,
                          int *data, int *diff_type_out)
{
    GetBitContext *gb = &s->gbc;
    int diff_type;
    const AC4VLC *acpl_cb;

    switch (data_type) {
    case ALPHA1:
    case ALPHA2:
        data_type = 0;
        break;
    case BETA1:
    case BETA2:
        data_type = 1;
        break;
    case BETA3:
        data_type = 2;
        break;
    default:
        data_type = 3;
        break;
    };

    diff_type = get_bits1(gb);
    *diff_type_out = diff_type;
    if (diff_type == 0) { // DIFF_FREQ
        acpl_cb = get_acpl_hcb(data_type, quant_mode, F0);
        data[start_band] = get_vlc2(gb, acpl_cb->table, acpl_cb->bits, 3);
        if (data[start_band] < 0) {
            av_log(s->avctx, AV_LOG_ERROR, "invalid A-CPL first value\n");
            return AVERROR_INVALIDDATA;
        }
        data[start_band] -= acpl_cb_off[data_type][quant_mode][F0];
        acpl_cb = get_acpl_hcb(data_type, quant_mode, DF);
        for (int i = start_band + 1; i < data_bands; i++) {
            data[i] = get_vlc2(gb, acpl_cb->table, acpl_cb->bits, 3);
            if (data[i] < 0) {
                av_log(s->avctx, AV_LOG_ERROR, "invalid A-CPL frequency delta\n");
                return AVERROR_INVALIDDATA;
            }
            data[i] -= acpl_cb_off[data_type][quant_mode][DF];
        }
    } else { // DIFF_TIME
        acpl_cb = get_acpl_hcb(data_type, quant_mode, DT);
        for (int i = start_band; i < data_bands; i++) {
            data[i] = get_vlc2(gb, acpl_cb->table, acpl_cb->bits, 3);
            if (data[i] < 0) {
                av_log(s->avctx, AV_LOG_ERROR, "invalid A-CPL time delta\n");
                return AVERROR_INVALIDDATA;
            }
            data[i] -= acpl_cb_off[data_type][quant_mode][DT];
        }
    }

    return 0;
}

static int acpl_ec_data(AC4DecodeContext *s, Substream *ss,
                        SubstreamChannel *ssch,
                        int data_type, int data_bands,
                        int start_band, int quant_mode)
{
    int ret;

    for (int ps = 0; ps < ssch->ctl.acpl_num_param_sets_cod + 1; ps++) {
        ret = acpl_huff_data(s, data_type, data_bands,
                             start_band, quant_mode,
                             ssch->ctl.acpl_data[data_type][ps],
                             &ssch->ctl.acpl_diff_type[data_type][ps]);
        if (ret < 0)
            return ret;
    }

    return 0;
}

static int acpl_data_1ch(AC4DecodeContext *s, Substream *ss,
                         SubstreamChannel *ssch)
{
    int ret, num_bands, start;

    acpl_framing_data(s, ss, ssch);

    num_bands = acpl_num_param_bands[ss->ctl.acpl_num_param_bands_id];
    start = ss->ctl.acpl_param_band;

    ret = acpl_ec_data(s, ss, ssch, ALPHA1, num_bands, start, ss->ctl.acpl_quant_mode[0]);
    if (ret < 0)
        return ret;

    ret = acpl_ec_data(s, ss, ssch, BETA1, num_bands, start, ss->ctl.acpl_quant_mode[0]);
    if (ret < 0)
        return ret;

    return 0;
}

static int channel_pair_element(AC4DecodeContext *s, int iframe)
{
    GetBitContext *gb = &s->gbc;
    Substream *ss = &s->substream;
    int spec_frontend;
    int ret;

    ss->ctl.codec_mode = get_bits(gb, 2);
    if (ss->ctl.codec_mode == CM_ASPX_ACPL_1) {
        avpriv_request_sample(s->avctx, "stereo_codec_mode %d", ss->ctl.codec_mode);
        return AVERROR_PATCHWELCOME;
    }
    if (iframe) {
        if (ss->ctl.codec_mode != CM_SIMPLE)
            aspx_config(s, ss);
        if (ss->ctl.codec_mode == CM_ASPX_ACPL_2)
            acpl_config_1ch(s, ss);
    }

    switch (ss->ctl.codec_mode) {
    case CM_SIMPLE:
        ret = stereo_data(s, ss, iframe);
        if (ret < 0)
            return ret;
        break;
    case CM_ASPX:
        companding_control(s, ss, 2);
        ret = stereo_data(s, ss, iframe);
        if (ret < 0)
            return ret;
        ret = aspx_data_2ch(s, ss, &ss->ssch[0], &ss->ssch[1], iframe);
        if (ret < 0)
            return ret;
        break;
    case CM_ASPX_ACPL_2:
        companding_control(s, ss, 1);
        ss->ssch[1].scp.num_window_groups = 0;  // nothing coded, A-CPL makes it
        spec_frontend = get_bits1(gb);
        ret = sf_info(s, ss, &ss->ssch[0], spec_frontend, 0, 0);
        if (ret < 0)
            return ret;
        ret = sf_data(s, ss, &ss->ssch[0], iframe, spec_frontend);
        if (ret < 0)
            return ret;
        ret = aspx_data_1ch(s, ss, &ss->ssch[0], iframe);
        if (ret < 0)
            return ret;
        ret = acpl_data_1ch(s, ss, &ss->ssch[0]);
        if (ret < 0)
            return ret;
        break;
    }

    return 0;
}

static int four_channel_data(AC4DecodeContext *s, Substream *ss, const uint8_t *tracks, int iframe)
{
    SubstreamChannel *ssch0 = &ss->ssch[tracks[0]];
    int ret;

    ret = sf_info(s, ss, ssch0, SF_ASF, 0, 0);
    if (ret < 0)
        return ret;

    for (int i = 1; i < 4; i++) {
        SubstreamChannel *ssch = &ss->ssch[tracks[i]];

        asf_copy_framing(ssch, ssch0);
    }

    for (int i = 0; i < 4; i++) {
        ret = chparam_info(s, ss, &ss->ssch[tracks[i]]);
        if (ret < 0)
            return ret;
    }

    for (int i = 0; i < 4; i++) {
        ret = sf_data(s, ss, &ss->ssch[tracks[i]], iframe, SF_ASF);
        if (ret < 0)
            return ret;
    }

    return 0;
}

static int get_chel_matsel(AC4DecodeContext *s, Substream *ss)
{
    int chel_matsel = get_bits(&s->gbc, 4);

    if (chel_matsel > 11) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid matrix selection code: %d\n", chel_matsel);
        return AVERROR_INVALIDDATA;
    }
    ss->chel_matsel = chel_matsel;

    return 0;
}

static int five_channel_info(AC4DecodeContext *s, Substream *ss)
{
    int ret = get_chel_matsel(s, ss);

    if (ret < 0)
        return ret;

    for (int i = 0; i < 5; i++) {
        ret = chparam_info(s, ss, &ss->ssch[i]);
        if (ret < 0)
            return ret;
    }

    return 0;
}

static int five_channel_data(AC4DecodeContext *s, Substream *ss, int iframe)
{
    int ret;

    ret = sf_info(s, ss, &ss->ssch[0], SF_ASF, 0, 0);
    if (ret < 0)
        return ret;

    for (int i = 1; i < 5; i++) {
        asf_copy_framing(&ss->ssch[i], &ss->ssch[0]);
    }

    ret = five_channel_info(s, ss);
    if (ret < 0)
        return ret;

    for (int i = 0; i < 5; i++) {
        ret = sf_data(s, ss, &ss->ssch[i], iframe, SF_ASF);
        if (ret < 0)
            return ret;
    }

    return 0;
}

static int sf_info_lfe(AC4DecodeContext *s, Substream *ss,
                        SubstreamChannel *ssch)
{
    GetBitContext *gb = &s->gbc;
    int n_msfbl_bits = get_msfbl_bits(s->frame_len_base);

    /* the LFE is one long window: no window grouping (get_grp_bits() would
     * look at this channel's previous transform lengths) */
    ssch->scp.long_frame = 1;
    ssch->scp.max_sfb[0] = get_bits(gb, n_msfbl_bits);
    ssch->scp.num_window_groups = 1;
    ssch->scp.transf_length_idx[0] = 4;

    return asf_psy_elements(s, ss, ssch, 0);
}

static int mono_data(AC4DecodeContext *s, Substream *ss,
                     SubstreamChannel *ssch, int lfe, int iframe)
{
    GetBitContext *gb = &s->gbc;
    int spec_frontend;
    int ret;

    if (lfe) {
        spec_frontend = SF_ASF;
        ret = sf_info_lfe(s, ss, ssch);
    } else {
        spec_frontend = get_bits1(gb);
        ret = sf_info(s, ss, ssch, spec_frontend, 0, 0);
    }
    if (ret < 0)
        return ret;
    return sf_data(s, ss, ssch, iframe, spec_frontend);
}

static const uint8_t acpl_fronts[4] = { 3, 4, 7, 8 };   // Ls, Rs, Tfl, Tfr

static int three_channel_info(AC4DecodeContext *s, Substream *ss,
                              SubstreamChannel *ssch0,
                              SubstreamChannel *ssch1,
                              SubstreamChannel *ssch2)
{
    int ret = get_chel_matsel(s, ss);

    if (ret < 0)
        return ret;
    ret = chparam_info(s, ss, ssch0);
    if (ret < 0)
        return ret;
    return chparam_info(s, ss, ssch1);
}

static int three_channel_data(AC4DecodeContext *s, Substream *ss,
                              SubstreamChannel *ssch0,
                              SubstreamChannel *ssch1,
                              SubstreamChannel *ssch2)
{
    int ret;

    ret = sf_info(s, ss, ssch0, SF_ASF, 0, 0);
    if (ret < 0)
        return ret;

    asf_copy_framing(ssch1, ssch0);

    asf_copy_framing(ssch2, ssch0);

    ret = three_channel_info(s, ss, ssch0, ssch1, ssch2);
    if (ret < 0)
        return ret;
    ret = sf_data(s, ss, ssch0, 0, SF_ASF);
    if (ret < 0)
        return ret;
    ret = sf_data(s, ss, ssch1, 0, SF_ASF);
    if (ret < 0)
        return ret;
    ret = sf_data(s, ss, ssch2, 0, SF_ASF);
    if (ret < 0)
        return ret;

    return 0;
}

static int two_channel_data(AC4DecodeContext *s, Substream *ss,
                            SubstreamChannel *ssch0,
                            SubstreamChannel *ssch1,
                            int x)
{
    GetBitContext *gb = &s->gbc;
    int ret;

    if (get_bits_left(gb) <= 0) {
        av_log(s->avctx, AV_LOG_ERROR, "two_channel_data underflow\n");
        return AVERROR_INVALIDDATA;
    }

    ss->mdct_stereo_proc[x] = get_bits1(gb);
    if (ss->mdct_stereo_proc[x]) {
        ret = sf_info(s, ss, ssch0, SF_ASF, 0, 0);
        if (ret < 0)
            return ret;

        asf_copy_framing(ssch1, ssch0);

        ret = chparam_info(s, ss, ssch0);
        if (ret < 0)
            return ret;
    } else {
        ret = sf_info(s, ss, ssch0, SF_ASF, 0, 0);
        if (ret < 0)
            return ret;
        ret = sf_info(s, ss, ssch1, SF_ASF, 0, 0);
        if (ret < 0)
            return ret;
    }
    ret = sf_data(s, ss, ssch0, 0, SF_ASF);
    if (ret < 0)
        return ret;
    ret = sf_data(s, ss, ssch1, 0, SF_ASF);
    if (ret < 0)
        return ret;

    return 0;
}

static int channel_element_3x(AC4DecodeContext *s, int iframe)
{
    GetBitContext *gb = &s->gbc;
    Substream *ss = &s->substream;
    int ret;

    ss->ctl.codec_mode = get_bits1(gb);
    if (ss->ctl.codec_mode == CM_ASPX) {
        if (iframe)
            aspx_config(s, ss);
        companding_control(s, ss, 3);
    }

    ss->coding_config = get_bits1(gb);
    switch (ss->coding_config) {
    case 0:
        ret = stereo_data(s, ss, iframe);
        if (ret < 0)
            return ret;
        ret = mono_data(s, ss, &ss->ssch[2], 0, iframe);
        if (ret < 0)
            return ret;
        break;
    case 1:
        ret = three_channel_data(s, ss,
                                 &ss->ssch[0],
                                 &ss->ssch[1],
                                 &ss->ssch[2]);
        if (ret < 0)
            return ret;
        break;
    }

    if (ss->ctl.codec_mode == CM_ASPX) {
        ret = aspx_data_2ch(s, ss, &ss->ssch[0], &ss->ssch[1], iframe);
        if (ret < 0)
            return ret;
        ret = aspx_data_1ch(s, ss, &ss->ssch[2], iframe);
        if (ret < 0)
            return ret;
    }

    return 0;
}

static const uint8_t tracks_lrs[4] = { 0, 1, 3, 4 };       // L, R, Ls, Rs

/* TS 103 190-1 table 180: L, R, C, Ls, Rs in ssch[0..4], for 5_X_channel_element() and the core of
 * immersive_channel_element() */
static int five_channel_core(AC4DecodeContext *s, Substream *ss, int iframe)
{
    GetBitContext *gb = &s->gbc;
    int ret = 0;

    memset(ss->mdct_stereo_proc, 0, sizeof(ss->mdct_stereo_proc));
    ss->coding_config = get_bits(gb, 2);        // core_5ch_grouping
    switch (ss->coding_config) {
    case 0:
        ss->mode_2ch = get_bits1(gb);
        ret = two_channel_data(s, ss, &ss->ssch[0], &ss->ssch[ss->mode_2ch ? 3 : 1], 0);
        if (ret < 0)
            return ret;
        ret = two_channel_data(s, ss, &ss->ssch[ss->mode_2ch ? 1 : 3], &ss->ssch[4], 1);
        if (ret < 0)
            return ret;
        ret = mono_data(s, ss, &ss->ssch[2], 0, iframe);
        break;
    case 1:
        ret = three_channel_data(s, ss, &ss->ssch[0], &ss->ssch[1], &ss->ssch[2]);
        if (ret < 0)
            return ret;
        ret = two_channel_data(s, ss, &ss->ssch[3], &ss->ssch[4], 0);
        break;
    case 2:
        ret = four_channel_data(s, ss, tracks_lrs, iframe);
        if (ret < 0)
            return ret;
        ret = mono_data(s, ss, &ss->ssch[2], 0, iframe);
        break;
    case 3:
        ret = five_channel_data(s, ss, iframe);
        break;
    }

    return ret;
}

static int channel_element_5x(AC4DecodeContext *s, int lfe, int iframe)
{
    GetBitContext *gb = &s->gbc;
    Substream *ss = &s->substream;
    int ret = 0;

    ss->ctl.codec_mode = get_bits(gb, 3);
    if (ss->ctl.codec_mode == CM_ASPX_ACPL_1 || ss->ctl.codec_mode == CM_ASPX_ACPL_3) {
        avpriv_request_sample(s->avctx, "5_X_codec_mode %d", ss->ctl.codec_mode);
        return AVERROR_PATCHWELCOME;
    }
    if (iframe) {
        if (ss->ctl.codec_mode != CM_SIMPLE)
            aspx_config(s, ss);
        if (ss->ctl.codec_mode == CM_ASPX_ACPL_2)
            acpl_config_1ch(s, ss);
    }

    if (lfe) {
        ret = mono_data(s, ss, &ss->ssch[5], 1, iframe);
        if (ret < 0)
            return ret;
    }

    switch (ss->ctl.codec_mode) {
    case CM_SIMPLE:
    case CM_ASPX:
        if (ss->ctl.codec_mode == CM_ASPX)
            companding_control(s, ss, 5);

        ret = five_channel_core(s, ss, iframe);
        if (ret < 0)
            return ret;

        if (ss->ctl.codec_mode == CM_ASPX) {
            ret = aspx_data_2ch(s, ss, &ss->ssch[0], &ss->ssch[1], iframe);
            if (ret < 0)
                return ret;
            ret = aspx_data_2ch(s, ss, &ss->ssch[3], &ss->ssch[4], iframe);
            if (ret < 0)
                return ret;
            ret = aspx_data_1ch(s, ss, &ss->ssch[2], iframe);
            if (ret < 0)
                return ret;
        }
        break;
    case CM_ASPX_ACPL_2:
        companding_control(s, ss, 3);
        ss->coding_config = get_bits1(gb);
        if (ss->coding_config)
            ret = three_channel_data(s, ss, &ss->ssch[0], &ss->ssch[1], &ss->ssch[2]);
        else
            ret = two_channel_data(s, ss, &ss->ssch[0], &ss->ssch[1], 0);
        if (ret < 0)
            return ret;

        if (ss->coding_config == 0) {
           ret = mono_data(s, ss, &ss->ssch[2], 0, iframe);
           if (ret < 0)
               return ret;
        }

        ret = aspx_data_2ch(s, ss, &ss->ssch[0], &ss->ssch[1], iframe);
        if (ret < 0)
            return ret;
        ret = aspx_data_1ch(s, ss, &ss->ssch[2], iframe);
        if (ret < 0)
            return ret;
        ret = acpl_data_1ch(s, ss, &ss->ssch[0]);
        if (ret < 0)
            return ret;
        ret = acpl_data_1ch(s, ss, &ss->ssch[1]);
        if (ret < 0)
            return ret;
        break;
    default:
        av_log(s->avctx, AV_LOG_ERROR, "invalid codec mode: %d\n", ss->ctl.codec_mode);
        return AVERROR_INVALIDDATA;
    }

    return ret;
}

/* TS 103 190-2 clauses 6.2.6.2-6.2.6.4 */
static int ajcc_framing_data(AC4DecodeContext *s, Substream *ss, int side)
{
    GetBitContext *gb = &s->gbc;

    ss->ctl.ajcc_interpolation_type[side] = get_bits1(gb);
    ss->ctl.ajcc_nps[side] = get_bits1(gb) + 1;
    if (ss->ctl.ajcc_interpolation_type[side])
        for (int ps = 0; ps < ss->ctl.ajcc_nps[side]; ps++)
            ss->ctl.ajcc_param_timeslot[side][ps] = get_bits(gb, 5);

    return 0;
}

static int ajcc_huff_data(AC4DecodeContext *s, Substream *ss, int set, int quant_mode, int ps)
{
    static const uint8_t ajcc_cb_off[2][2][3] = {
        { { 0, 22, 22 }, { 0, 11, 11 } },
        { { 0, 40, 40 }, { 0, 20, 20 } },
    };
    GetBitContext *gb = &s->gbc;
    const int bands = acpl_num_param_bands[ss->ctl.ajcc_num_param_bands_id];
    int *data = ss->ctl.ajcc_data[set][ps];
    const int acpl = set < AJCC_DRY1;       // alpha and beta use the A-CPL codebooks
    const int dtype = acpl ? set >= AJCC_BETA1 : set >= AJCC_WET1;
    const int diff_type = ss->ctl.ajcc_no_dt ? 0 : get_bits1(gb);

    ss->ctl.ajcc_diff_type[set][ps] = diff_type;
    for (int i = 0; i < bands; i++) {
        const int hcb = diff_type ? DT : !i ? F0 : DF;
        const AC4VLC *cb = acpl ? get_acpl_hcb(dtype, quant_mode, hcb) : &ajcc_codebook_vlc[dtype][quant_mode][hcb];

        data[i] = get_vlc2(gb, cb->table, cb->bits, 3);
        if (data[i] < 0) {
            av_log(s->avctx, AV_LOG_ERROR, "invalid A-JCC Huffman code\n");
            return AVERROR_INVALIDDATA;
        }
        data[i] -= acpl ? acpl_cb_off[dtype][quant_mode][hcb] : ajcc_cb_off[dtype][quant_mode][hcb];
    }

    return 0;
}

static int ajced(AC4DecodeContext *s, Substream *ss, int set, int quant_mode, int num_ps)
{
    for (int ps = 0; ps < num_ps; ps++) {
        int ret = ajcc_huff_data(s, ss, set, quant_mode, ps);

        if (ret < 0)
            return ret;
    }

    return 0;
}

/* TS 103 190-2 clause 6.2.6.1, b_5fronts = 0 */
static int ajcc_data(AC4DecodeContext *s, Substream *ss)
{
    GetBitContext *gb = &s->gbc;
    int ret;

    ss->ctl.ajcc_no_dt = get_bits1(gb);
    ss->ctl.ajcc_num_param_bands_id = get_bits(gb, 2);
    ss->ctl.ajcc_core_mode = get_bits1(gb);
    ss->ctl.ajcc_qm_ab = get_bits1(gb);
    ss->ctl.ajcc_qm_dw = get_bits1(gb);
    ajcc_framing_data(s, ss, 0);
    ajcc_framing_data(s, ss, 1);

    if ((ret = ajced(s, ss, AJCC_ALPHA1, ss->ctl.ajcc_qm_ab, ss->ctl.ajcc_nps[0])) < 0 ||
        (ret = ajced(s, ss, AJCC_ALPHA2, ss->ctl.ajcc_qm_ab, ss->ctl.ajcc_nps[1])) < 0 ||
        (ret = ajced(s, ss, AJCC_BETA1,  ss->ctl.ajcc_qm_ab, ss->ctl.ajcc_nps[0])) < 0 ||
        (ret = ajced(s, ss, AJCC_BETA2,  ss->ctl.ajcc_qm_ab, ss->ctl.ajcc_nps[1])) < 0 ||
        (ret = ajced(s, ss, AJCC_DRY1,   ss->ctl.ajcc_qm_dw, ss->ctl.ajcc_nps[0])) < 0 ||
        (ret = ajced(s, ss, AJCC_DRY2,   ss->ctl.ajcc_qm_dw, ss->ctl.ajcc_nps[0])) < 0 ||
        (ret = ajced(s, ss, AJCC_DRY3,   ss->ctl.ajcc_qm_dw, ss->ctl.ajcc_nps[1])) < 0 ||
        (ret = ajced(s, ss, AJCC_DRY4,   ss->ctl.ajcc_qm_dw, ss->ctl.ajcc_nps[1])) < 0 ||
        (ret = ajced(s, ss, AJCC_WET1,   ss->ctl.ajcc_qm_dw, ss->ctl.ajcc_nps[0])) < 0 ||
        (ret = ajced(s, ss, AJCC_WET2,   ss->ctl.ajcc_qm_dw, ss->ctl.ajcc_nps[0])) < 0 ||
        (ret = ajced(s, ss, AJCC_WET3,   ss->ctl.ajcc_qm_dw, ss->ctl.ajcc_nps[0])) < 0 ||
        (ret = ajced(s, ss, AJCC_WET4,   ss->ctl.ajcc_qm_dw, ss->ctl.ajcc_nps[1])) < 0 ||
        (ret = ajced(s, ss, AJCC_WET5,   ss->ctl.ajcc_qm_dw, ss->ctl.ajcc_nps[1])) < 0 ||
        (ret = ajced(s, ss, AJCC_WET6,   ss->ctl.ajcc_qm_dw, ss->ctl.ajcc_nps[1])) < 0)
        return ret;

    return 0;
}

/* TS 103 190-2 clause 6.2.4.1 with b_5fronts = 0, 7.0.4 and 7.1.4 (5.X.4 is these with Lb, Rb
 * silent); immersive_codec_mode ASPX_ACPL_2, which broadcasts and Dolby's test streams use, and
 * ASPX_AJCC */
static int immersive_channel_element(AC4DecodeContext *s, int lfe, int iframe)
{
    GetBitContext *gb = &s->gbc;
    Substream *ss = &s->substream;
    int ajcc, ret = 0;

    ss->ctl.immersive_codec_mode = get_bits1(gb) ? ICM_ASPX_AJCC : get_bits(gb, 2);
    if (ss->ctl.immersive_codec_mode != ICM_ASPX_AJCC &&
        ss->ctl.immersive_codec_mode != ICM_ASPX_ACPL_2) {
        avpriv_request_sample(s->avctx, "immersive_codec_mode %d", ss->ctl.immersive_codec_mode);
        return AVERROR_PATCHWELCOME;
    }
    ajcc = ss->ctl.immersive_codec_mode == ICM_ASPX_AJCC;

    if (iframe) {
        aspx_config(s, ss);
        if (!ajcc)
            acpl_config_1ch(s, ss);
    }

    if (lfe) {
        ret = mono_data(s, ss, &ss->ssch[11], 1, iframe);
        if (ret < 0)
            return ret;
    }

    if (ajcc)
        companding_control(s, ss, 5);

    ret = five_channel_core(s, ss, iframe);
    if (ret < 0)
        return ret;

    if (!ajcc) {
        // the two channels of the 5.X.2 core beyond the 5.X.0 one; the extra chparam_info()s sit
        // in unused tracks, 5.2.3.3 has no use for them
        ss->use_sap_add_ch = get_bits1(gb);
        if (ss->use_sap_add_ch) {
            for (int i = 0; i < 2; i++) {
                SubstreamChannel *ssch = &ss->ssch[5 + i];

                memcpy(&ssch->scp, &ss->ssch[3 + i].scp, sizeof(ssch->scp));
                ret = chparam_info(s, ss, ssch);
                if (ret < 0)
                    return ret;
            }
        }
        ret = two_channel_data(s, ss, &ss->ssch[7], &ss->ssch[8], 2);
        if (ret < 0)
            return ret;
    }

    ret = aspx_data_2ch(s, ss, &ss->ssch[0], &ss->ssch[1], iframe);
    if (ret < 0)
        return ret;
    ret = aspx_data_2ch(s, ss, &ss->ssch[3], &ss->ssch[4], iframe);
    if (ret < 0)
        return ret;
    if (!ajcc) {
        ret = aspx_data_2ch(s, ss, &ss->ssch[7], &ss->ssch[8], iframe);
        if (ret < 0)
            return ret;
    }
    ret = aspx_data_1ch(s, ss, &ss->ssch[2], iframe);
    if (ret < 0)
        return ret;

    if (ajcc)
        return ajcc_data(s, ss);

    for (int i = 0; i < 4; i++) {
        ret = acpl_data_1ch(s, ss, &ss->ssch[acpl_fronts[i]]);
        if (ret < 0)
            return ret;
    }

    return 0;
}

static int single_channel_element(AC4DecodeContext *s, int iframe)
{
    GetBitContext *gb = &s->gbc;
    Substream *ss = &s->substream;
    int ret = 0;

    ss->ctl.codec_mode = get_bits1(gb);
    if (iframe) {
        if (ss->ctl.codec_mode == CM_ASPX)
            aspx_config(s, ss);
    }
    if (ss->ctl.codec_mode == CM_SIMPLE) {
        ret = mono_data(s, ss, &ss->ssch[0], 0, iframe);
    } else {
        companding_control(s, ss, 1);
        ret = mono_data(s, ss, &ss->ssch[0], 0, iframe);
        if (ret < 0)
            return ret;
        ret = aspx_data_1ch(s, ss, &ss->ssch[0], iframe);
    }

    return ret;
}

static int audio_data(AC4DecodeContext *s, int channel_mode, int iframe)
{
    int ret = 0;

    switch (channel_mode) {
    case 0:
        ret = single_channel_element(s, iframe);
        break;
    case 1:
        ret = channel_pair_element(s, iframe);
        break;
    case 2:
        ret = channel_element_3x(s, iframe);
        break;
    case 3:
        ret = channel_element_5x(s, 0, iframe);
        break;
    case 4:
        ret = channel_element_5x(s, 1, iframe);
        break;
    case 11:
        ret = immersive_channel_element(s, 0, iframe);
        break;
    case 12:
        ret = immersive_channel_element(s, 1, iframe);
        break;
    default:
        avpriv_request_sample(s->avctx, "channel_mode %d", channel_mode);
        return AVERROR_PATCHWELCOME;
    }

    return ret;
}

static int ac4_substream(AC4DecodeContext *s, const SubstreamInfo *ssinfo, const uint8_t *buf, int size)
{
    GetBitContext *gb = &s->gbc;
    int audio_size, offset, ret, non_zero = 0;

    if ((ret = init_get_bits8(gb, buf, size)) < 0)
        return ret;

    audio_size = get_bits(gb, 15);
    if (get_bits1(gb))
        audio_size += variable_bits(gb, 7) << 15;
    align_get_bits(gb);

    offset = get_bits_count(gb) >> 3;
    if (audio_size > size - offset) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid audio_size: %d\n", audio_size);
        return AVERROR_INVALIDDATA;
    }

    if ((ret = init_get_bits8(gb, buf + offset, audio_size)) < 0)
        return ret;
    ret = audio_data(s, ssinfo->channel_mode, ssinfo->iframe[0]);
    if (ret < 0)
        return ret;

    if (get_bits_left(gb) < 0) {
        av_log(s->avctx, AV_LOG_ERROR, "substream audio data overread\n");
        return AVERROR_INVALIDDATA;
    }
    align_get_bits(gb);
    while (get_bits_left(gb) > 0)
        non_zero += !!get_bits(gb, 8);
    if (non_zero)
        av_log(s->avctx, AV_LOG_WARNING, "substream audio data underread: %d\n", non_zero);

    /* metadata() follows: loudness, DRC and dialogue enhancement, not used yet */

    return 0;
}

static void spectral_reordering(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    float *scaled_spec = ssch->scaled_spec;
    float *spec_reord = ssch->spec_reord;
    int *win_offset = ssch->win_offset;
    int k, win;

    k = 0;
    win = 0;
    memset(ssch->spec_reord, 0, sizeof(ssch->spec_reord));

    for (int g = 0; g < ssch->scp.num_window_groups; g++) {
        int transf_length_g = get_transf_length(s, ssch, g, NULL);
        const uint16_t *sfb_offset = get_sfb_offset(transf_length_g);
        int max_sfb = get_max_sfb(s, ssch, g);

        for (int sfb = 0; sfb < max_sfb; sfb++) {
            for (int w = 0; w < ssch->scp.num_win_in_group[g]; w++) {
                for (int l = sfb_offset[sfb]; l < sfb_offset[sfb+1]; l++)
                    spec_reord[win_offset[win+w] + l] = scaled_spec[k++];
            }
        }
        win += ssch->scp.num_win_in_group[g];
    }
}

static int compute_window(AC4DecodeContext *s, float *w, int N,
                          int N_prev, int Nfull, int dir)
{
    const uint16_t *transf_lengths = transf_length_48khz[s->frame_len_base_idx];
    float *kernel;
    int i, idx, N_w, N_skip;

    if (N <= N_prev)
        N_w = N;
    if (N > N_prev)
        N_w = N_prev;

    for (i = 0; i < 5; i++) {
        if (transf_lengths[i] == N_w) {
            idx = i;
            break;
        }
    }

    av_assert0(i < 5);

    N_skip = (N - N_w) / 2;
    kernel = s->kbd_window[s->frame_len_base_idx][idx];

    for (int n = 0; n < N; n++) {
        if (n >= 0 && n < N_skip)
            w[n] =  dir;
        else if (n >= N_skip && n < N_w + N_skip)
            w[n] = !dir ? kernel[n - N_skip] : kernel[N_w - n + N_skip - 1];
        else if (n >= N_w + N_skip && n < N_w + 2 * N_skip)
            w[n] = !dir;
        else
            av_assert0(0);
    }

    return 0;
}

/* The random numbers of TS 103 190-1 clause 5.2.8.3 */
typedef struct NoiseState {
    uint8_t offset_a, offset_b;
    uint8_t state_idx, current_idx;
} NoiseState;

/* pseudocode 24, where offset_a is always 0 */
static void noise_reset(NoiseState *n, int sequence_counter)
{
    const int b = sequence_counter & 255;

    n->offset_a    = 0;
    n->offset_b    = b;
    n->state_idx   = 1 + b + 255 * b * (255 + b) / 2;
    n->current_idx = 32386 * b;
}

/* pseudocode 57, the indices wrap at 256 */
static float noise_value(NoiseState *n)
{
    float value = random_noise[n->current_idx] + random_noise[n->state_idx];

    n->offset_a++;
    n->state_idx++;
    if (n->offset_a == 255) {
        n->current_idx++;
        n->offset_b++;
        n->offset_a = 0;
    }
    n->current_idx += n->offset_a;
    n->state_idx   += n->offset_a + n->offset_b;

    return value;
}

/* TS 103 190-1 clause 5.1.4: noise in the bands without any coded line, at a level relative to the
 * band before */
static void spectral_noise_fill(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    NoiseState noise;
    float level = 0.f;
    int pass = 0, k = 0;

    noise_reset(&noise, s->sequence_counter);

    /* the first pass only looks for the reference level, the first band that is not empty */
    for (; pass < 2; pass++, k = 0) {
        for (int g = 0; g < ssch->scp.num_window_groups; g++) {
            int transf_length_g = get_transf_length(s, ssch, g, NULL);
            const uint16_t *sfb_offset = get_sfb_offset(transf_length_g);
            int max_sfb = FFMIN(get_max_sfb(s, ssch, g), num_sfb_48(transf_length_g));

            for (int sfb = 0; sfb < max_sfb; sfb++) {
                int n = ssch->scp.num_win_in_group[g] * (sfb_offset[sfb + 1] - sfb_offset[sfb]);
                float energy = 0.f;

                if (k + n > s->frame_len_base)
                    return;
                for (int i = 0; i < n; i++)
                    energy += ssch->scaled_spec[k + i] * ssch->scaled_spec[k + i];

                if (energy > 0.f) {
                    level = log2f(energy / n);
                    if (!pass)
                        goto next_pass;
                } else if (pass && ssch->dpcm_snf[g][sfb]) {    // 0: no noise in this band
                    float rms;

                    level += ssch->dpcm_snf[g][sfb] - 17;
                    rms    = powf(2.f, 0.5f * av_clipf(level, -60.f, 60.f));
                    for (int i = 0; i < n; i++)
                        ssch->scaled_spec[k + i] = rms * noise_value(&noise);
                }
                k += n;
            }
        }
        if (!pass)
            return;     // nothing but empty bands
next_pass:;
    }
}

static void scale_spec(AC4DecodeContext *s, int ch)
{
    Substream *ss = &s->substream;
    SubstreamChannel *ssch = &ss->ssch[ch];
    const float *quant_lut = s->quant_lut;

    memset(ssch->scaled_spec, 0, sizeof(ssch->scaled_spec));

    for (int k = 0; k < s->frame_len_base; k++) {
        int x = ssch->quant_spec[k];
        int sfb = ssch->offset2sfb[k];
        int g = ssch->offset2g[k];

        if (!x)
            continue;
        ssch->scaled_spec[k] = ssch->sf_gain[g][sfb] * copysignf(quant_lut[FFABS(x)], x);
    }

    if (ssch->snf_data_exists && ssch->scp.num_window_groups)
        spectral_noise_fill(s, ssch);
}

/* the a, b, c, d parameters of one chparam_info() by window group and scale factor band */
static void chparam_matrix(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch0,
                           float (*matrix)[128][2][2])
{
    int max_sfb_prev;
    float sap_gain;

    memset(&ss->alpha_q, 0, sizeof(ss->alpha_q));

    max_sfb_prev = get_max_sfb(s, ssch0, 0);
    for (int g = 0; g < ssch0->scp.num_window_groups; g++) {
        int max_sfb_g = get_max_sfb(s, ssch0, g);

        for (int sfb = 0; sfb < max_sfb_g; sfb++) {
            float m[2][2];

            if (ssch0->sap_mode == 0 ||
                (ssch0->sap_mode == 1 && ssch0->ms_used[g][sfb] == 0)) {
                m[0][0] = m[1][1] = 1;
                m[0][1] = m[1][0] = 0;
            } else if (ssch0->sap_mode == 2 ||
                       ((ssch0->sap_mode == 1 && ssch0->ms_used[g][sfb] == 1))) {
                m[0][0] =
                m[0][1] =
                m[1][0] =  1;
                m[1][1] = -1;
            } else { // sap_mode == 3
                if (ssch0->sap_coeff_used[g][sfb]) { // setup alpha_q[g][sfb]
                    if (sfb & 1) {
                        ss->alpha_q[g][sfb] = ss->alpha_q[g][sfb-1];
                    } else {
                        float delta = ssch0->dpcm_alpha_q[g][sfb] - 60;
                        int code_delta;

                        if ((g == 0) || (max_sfb_g != max_sfb_prev)) {
                            code_delta = 0;
                        } else {
                            code_delta = ssch0->delta_code_time;
                        }

                        if (code_delta) {
                            ss->alpha_q[g][sfb] = ss->alpha_q[g-1][sfb] + delta;
                        } else if (sfb == 0) {
                            ss->alpha_q[g][sfb] = delta;
                        } else {
                            ss->alpha_q[g][sfb] = ss->alpha_q[g][sfb-2] + delta;
                        }
                    }
                    // inverse quantize alpha_q[g][sfb]
                    sap_gain = ss->alpha_q[g][sfb] * 0.1f;
                    m[0][0] =  1 + sap_gain;
                    m[0][1] =  1;
                    m[1][0] =  1 - sap_gain;
                    m[1][1] = -1;
                } else {
                    m[0][0] = 1;
                    m[0][1] = 0;
                    m[1][0] = 0;
                    m[1][1] = 1;
                }
            }

            memcpy(&matrix[g][sfb], m, sizeof(m));
        }

        max_sfb_prev = max_sfb_g;
    }
}

static int two_channel_processing(AC4DecodeContext *s, Substream *ss,
                                  SubstreamChannel *ssch0,
                                  SubstreamChannel *ssch1)
{
    chparam_matrix(s, ss, ssch0, ss->matrix_stereo);

    for (int k = 0; k < s->frame_len_base; k++) {
        int sfb = ssch0->offset2sfb[k];
        int g = ssch0->offset2g[k];
        float a = ss->matrix_stereo[g][sfb][0][0];
        float b = ss->matrix_stereo[g][sfb][0][1];
        float c = ss->matrix_stereo[g][sfb][1][0];
        float d = ss->matrix_stereo[g][sfb][1][1];
        float i0 = ssch0->scaled_spec[k];
        float i1 = ssch1->scaled_spec[k];
        float o0, o1;

        o0 = i0 * a + i1 * b;
        o1 = i0 * c + i1 * d;

        ssch0->scaled_spec[k] = o0;
        ssch1->scaled_spec[k] = o1;
    }

    return 0;
}

static int stereo_processing(AC4DecodeContext *s, Substream *ss)
{
    if (ss->mdct_stereo_proc[0] && ss->ctl.codec_mode != CM_ASPX_ACPL_2)
        two_channel_processing(s, ss, &ss->ssch[0], &ss->ssch[1]);

    return 0;
}

/* TS 103 190-1 tables 178 and 179: the three-channel transform by chel_matsel, as products of
 * two of m1 (one), the a, b, c, d of the two chparam_info()s; m0: no term */
enum { m0, m1, ma0, mb0, mc0, md0, ma1, mb1, mc1, md1 };
static const uint8_t chel_matrix[12][3][3][2] = {
    { { {ma0,ma1}, {mb0,ma1}, {mb1,m1} }, { {mc0,m1}, {md0,m1}, {m0,m0} }, { {ma0,mc1}, {mb0,mc1}, {md1,m1} } },
    { { {md0,m1}, {mc0,m1}, {m0,m0} }, { {mb0,ma1}, {ma0,ma1}, {mb1,m1} }, { {mb0,mc1}, {ma0,mc1}, {md1,m1} } },
    { { {ma0,ma1}, {mb1,m1}, {mb0,ma1} }, { {ma0,mc1}, {md1,m1}, {mb0,mc1} }, { {mc0,m1}, {m0,m0}, {md0,m1} } },
    { { {ma1,m1}, {mc0,mb1}, {md0,mb1} }, { {m0,m0}, {ma0,m1}, {mb0,m1} }, { {mc1,m1}, {mc0,md1}, {md0,md1} } },
    { { {ma0,m1}, {m0,m0}, {mb0,m1} }, { {mc0,mb1}, {ma1,m1}, {md0,mb1} }, { {mc0,md1}, {mc1,m1}, {md0,md1} } },
    { { {ma1,m1}, {md0,mb1}, {mc0,mb1} }, { {mc1,m1}, {md0,md1}, {mc0,md1} }, { {m0,m0}, {mb0,m1}, {ma0,m1} } },
    { { {md0,md1}, {mc0,md1}, {mc1,m1} }, { {mb0,m1}, {ma0,m1}, {m0,m0} }, { {md0,mb1}, {mc0,mb1}, {ma1,m1} } },
    { { {ma0,m1}, {mb0,m1}, {m0,m0} }, { {mc0,md1}, {md0,md1}, {mc1,m1} }, { {mc0,mb1}, {md0,mb1}, {ma1,m1} } },
    { { {md0,md1}, {mc1,m1}, {mc0,md1} }, { {md0,mb1}, {ma1,m1}, {mc0,mb1} }, { {mb0,m1}, {m0,m0}, {ma0,m1} } },
    { { {md1,m1}, {mb0,mc1}, {ma0,mc1} }, { {m0,m0}, {md0,m1}, {mc0,m1} }, { {mb1,m1}, {mb0,ma1}, {ma0,ma1} } },
    { { {md0,m1}, {m0,m0}, {mc0,m1} }, { {mb0,mc1}, {md1,m1}, {ma0,mc1} }, { {mb0,ma1}, {mb1,m1}, {ma0,ma1} } },
    { { {md1,m1}, {ma0,mc1}, {mb0,mc1} }, { {mb1,m1}, {ma0,ma1}, {mb0,ma1} }, { {m0,m0}, {mc0,m1}, {md0,m1} } },
};

static void chel_matrix_3(int matsel, float (*const m[2])[2], float out[3][3])
{
    float v[10] = { 0.f, 1.f, m[0][0][0], m[0][0][1], m[0][1][0], m[0][1][1],
                              m[1][0][0], m[1][0][1], m[1][1][0], m[1][1][1] };

    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            out[i][j] = v[chel_matrix[matsel][i][j][0]] * v[chel_matrix[matsel][i][j][1]];
}

/* TS 103 190-1 clause 5.3.3.3: the tracks of a three_channel_data() */
static void three_channel_processing(AC4DecodeContext *s, Substream *ss, int t0, int t1, int t2)
{
    SubstreamChannel *c[3] = { &ss->ssch[t0], &ss->ssch[t1], &ss->ssch[t2] };

    for (int i = 0; i < 2; i++)
        chparam_matrix(s, ss, c[i], ss->matrix_mc[i]);

    for (int k = 0; k < s->frame_len_base; k++) {
        const int sfb = c[0]->offset2sfb[k], g = c[0]->offset2g[k];
        float (*const m[2])[2] = { ss->matrix_mc[0][g][sfb], ss->matrix_mc[1][g][sfb] };
        float in[3] = { c[0]->scaled_spec[k], c[1]->scaled_spec[k], c[2]->scaled_spec[k] };
        float M[3][3];

        chel_matrix_3(ss->chel_matsel, m, M);
        for (int i = 0; i < 3; i++)
            c[i]->scaled_spec[k] = M[i][0] * in[0] + M[i][1] * in[1] + M[i][2] * in[2];
    }
}

/* TS 103 190-1 clause 5.3.3.4 */
static void four_channel_processing(AC4DecodeContext *s, Substream *ss, const uint8_t *tracks)
{
    SubstreamChannel *c[4] = { &ss->ssch[tracks[0]], &ss->ssch[tracks[1]],
                               &ss->ssch[tracks[2]], &ss->ssch[tracks[3]] };

    for (int i = 0; i < 4; i++)
        chparam_matrix(s, ss, c[i], ss->matrix_mc[i]);

    for (int k = 0; k < s->frame_len_base; k++) {
        const int sfb = c[0]->offset2sfb[k], g = c[0]->offset2g[k];
        float in[4] = { c[0]->scaled_spec[k], c[1]->scaled_spec[k], c[2]->scaled_spec[k], c[3]->scaled_spec[k] };
        float (*p0)[2] = ss->matrix_mc[0][g][sfb], (*p1)[2] = ss->matrix_mc[1][g][sfb];
        float (*p2)[2] = ss->matrix_mc[2][g][sfb], (*p3)[2] = ss->matrix_mc[3][g][sfb];
        float x0 = p0[0][0] * in[0] + p0[0][1] * in[1];
        float x1 = p0[1][0] * in[0] + p0[1][1] * in[1];
        float y0 = p1[0][0] * in[2] + p1[0][1] * in[3];
        float y1 = p1[1][0] * in[2] + p1[1][1] * in[3];

        c[0]->scaled_spec[k] = p2[0][0] * x0 + p2[0][1] * y0;
        c[1]->scaled_spec[k] = p3[0][0] * x1 + p3[0][1] * y1;
        c[2]->scaled_spec[k] = p2[1][0] * x0 + p2[1][1] * y0;
        c[3]->scaled_spec[k] = p3[1][0] * x1 + p3[1][1] * y1;
    }
}

/* TS 103 190-1 clause 5.3.3.5, tracks in ssch[0..4]: table 179 is the three-channel transform of
 * table 178 on I0-I2 and a 2x2 on I3, I4, then 2x2s pairing their outputs */
static void five_channel_processing(AC4DecodeContext *s, Substream *ss)
{
    SubstreamChannel *c = ss->ssch;

    for (int i = 0; i < 5; i++)
        chparam_matrix(s, ss, &c[i], ss->matrix_mc[i]);

    for (int k = 0; k < s->frame_len_base; k++) {
        const int sfb = c[0].offset2sfb[k], g = c[0].offset2g[k];
        float (*const m[2])[2] = { ss->matrix_mc[0][g][sfb], ss->matrix_mc[1][g][sfb] };
        float (*p2)[2] = ss->matrix_mc[2][g][sfb], (*p3)[2] = ss->matrix_mc[3][g][sfb];
        float (*p4)[2] = ss->matrix_mc[4][g][sfb];
        float in[5], p[3], q0, q1, M[3][3];

        for (int i = 0; i < 5; i++)
            in[i] = c[i].scaled_spec[k];
        chel_matrix_3(ss->chel_matsel, m, M);
        for (int i = 0; i < 3; i++)
            p[i] = M[i][0] * in[0] + M[i][1] * in[1] + M[i][2] * in[2];
        q0 = p2[0][0] * in[3] + p2[0][1] * in[4];
        q1 = p2[1][0] * in[3] + p2[1][1] * in[4];

        c[0].scaled_spec[k] = p3[0][0] * p[0] + p3[0][1] * q0;
        c[1].scaled_spec[k] = p4[0][0] * p[1] + p4[0][1] * q1;
        c[2].scaled_spec[k] = p[2];
        c[3].scaled_spec[k] = p3[1][0] * p[0] + p3[1][1] * q0;
        c[4].scaled_spec[k] = p4[1][0] * p[1] + p4[1][1] * q1;
    }
}

/* TS 103 190-1 table 180, TS 103 190-2 clauses 5.2.3.3 and 5.2.3.4 */
static void five_channel_core_processing(AC4DecodeContext *s, Substream *ss)
{
    switch (ss->coding_config) {
    case 0:
        if (ss->mdct_stereo_proc[0])
            two_channel_processing(s, ss, &ss->ssch[0], &ss->ssch[ss->mode_2ch ? 3 : 1]);
        if (ss->mdct_stereo_proc[1])
            two_channel_processing(s, ss, &ss->ssch[ss->mode_2ch ? 1 : 3], &ss->ssch[4]);
        break;
    case 1:
        three_channel_processing(s, ss, 0, 1, 2);
        if (ss->mdct_stereo_proc[0])
            two_channel_processing(s, ss, &ss->ssch[3], &ss->ssch[4]);
        break;
    case 2:
        four_channel_processing(s, ss, tracks_lrs);
        break;
    case 3:
        five_channel_processing(s, ss);
        break;
    }
    if (ss->mdct_stereo_proc[2])
        two_channel_processing(s, ss, &ss->ssch[7], &ss->ssch[8]);
}

/* TS 103 190-1 clause 5.3.4.2 and table 181: three channels of which two or all are coupled */
static void front_channel_processing(AC4DecodeContext *s, Substream *ss)
{
    if (ss->coding_config)
        three_channel_processing(s, ss, 0, 1, 2);
    else if (ss->mdct_stereo_proc[0])
        two_channel_processing(s, ss, &ss->ssch[0], &ss->ssch[1]);
}

/* The filter banks of TS 103 190-1 clauses 5.7.3 and 5.7.4 use an inverse MDCT of 64 subbands for the
 * complex modulation: it gives the DCT-IV of its input, in reverse order. The DCT-IV of the input
 * with every other value negated is the DST-IV of the input, also in reverse order. */
static void qmf_analysis(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    const int num_ts = s->num_qmf_timeslots;
    float *pcm = ssch->pcm;
    LOCAL_ALIGNED_32(float, buf, [2048 + 640 - 64]);
    LOCAL_ALIGNED_32(float, u, [128]);
    LOCAL_ALIGNED_32(float, re, [64]);
    LOCAL_ALIGNED_32(float, im, [64]);
    LOCAL_ALIGNED_32(float, out_re, [64]);

    for (int c = 0; c < 2; c++)
        memmove(ssch->Q[c][0], ssch->Q[c][s->num_qmf_timeslots],
                s->ts_offset_hfgen * sizeof(ssch->Q[c][0]));

    /* the time-domain input samples run backwards from the end of buf, so that they don't have to be
     * shifted for each time slot */
    memcpy(buf + 64 * num_ts, ssch->qmf_filt, sizeof(ssch->qmf_filt));

    for (int ts = 0; ts < num_ts; ts++) {
        const int out = s->ts_offset_hfgen + ts;
        float *qmf_filt = buf + 64 * (num_ts - 1 - ts);

        /* feed new audio samples */
        for (int sb = 63; sb >= 0; sb--)
            qmf_filt[sb] = pcm[ts * 64 + 63 - sb] / 32768.f;

        /* multiply input samples by window coefficients and sum them to create vector u */
        s->fdsp->vector_fmul(u, qmf_filt, qwin, 128);
        for (int n = 128; n < 640; n += 128)
            s->fdsp->vector_fmul_add(u, qmf_filt + n, qwin + n, u, 128);

        /* fold u, as the cosines and sines of pseudocode 65 are symmetric in n */
        re[0] = u[1] + u[0];
        im[0] = u[1] - u[0];
        for (int n = 1; n < 64; n++) {
            re[n] = u[n + 1] - u[128 - n];
            im[n] = u[n + 1] + u[128 - n];
        }
        for (int n = 1; n < 64; n += 2)
            im[n] = -im[n];

        /* compute 64 new subband samples */
        s->qmf_tx_fn(s->qmf_tx_ctx, out_re, re, sizeof(float));
        s->qmf_tx_fn(s->qmf_tx_ctx, ssch->Q[1][out], im, sizeof(float));
        for (int sb = 0; sb < 64; sb++)
            ssch->Q[0][out][sb] = out_re[63 - sb];
    }

    memcpy(ssch->qmf_filt, buf, sizeof(ssch->qmf_filt));
}

static void qmf_synthesis(AC4DecodeContext *s, SubstreamChannel *ssch, float *pcm)
{
    const int num_ts = s->num_qmf_timeslots;
    LOCAL_ALIGNED_32(float, buf, [2 * 2048 + 1280 - 128]);
    LOCAL_ALIGNED_32(float, in_im, [64]);
    LOCAL_ALIGNED_32(float, re, [64]);
    LOCAL_ALIGNED_32(float, im, [64]);
    LOCAL_ALIGNED_32(float, w, [64]);

    memcpy(buf + 128 * num_ts, ssch->qsyn_filt, sizeof(ssch->qsyn_filt));   // as in qmf_analysis()

    for (int ts = 0; ts < num_ts; ts++) {
        float *qsyn_filt = buf + 128 * (num_ts - 1 - ts);

        /* the sums of pseudocode 66 over the subbands, of which the second half mirrors the first */
        for (int sb = 0; sb < 64; sb += 2) {
            in_im[sb]     =  ssch->Q[1][ts][sb];
            in_im[sb + 1] = -ssch->Q[1][ts][sb + 1];
        }
        s->qmf_tx_fn(s->qmf_tx_ctx, re, ssch->Q[0][ts], sizeof(float));
        s->qmf_tx_fn(s->qmf_tx_ctx, im, in_im, sizeof(float));
        for (int n = 0; n < 64; n++) {
            qsyn_filt[n]      = (im[n] - re[63 - n]) * (1.f / 64);
            qsyn_filt[64 + n] = (im[63 - n] + re[n]) * (1.f / 64);
        }

        /* multiply by window coefficients and sum to 64 new time-domain output samples */
        s->fdsp->vector_fmul(w, qsyn_filt, qwin, 64);
        s->fdsp->vector_fmul_add(w, qsyn_filt + 192, qwin + 64, w, 64);
        for (int n = 1; n < 5; n++) {
            s->fdsp->vector_fmul_add(w, qsyn_filt + 256 * n,       qwin + 128 * n,      w, 64);
            s->fdsp->vector_fmul_add(w, qsyn_filt + 256 * n + 192, qwin + 128 * n + 64, w, 64);
        }
        memcpy(pcm + ts * 64, w, 64 * sizeof(*pcm));
    }

    memcpy(ssch->qsyn_filt, buf, sizeof(ssch->qsyn_filt));
}

static void spectral_synthesis(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    LOCAL_ALIGNED_32(float, in, [2048]);
    LOCAL_ALIGNED_32(float, x, [4096]);
    const int *win_offset = ssch->win_offset;
    float *overlap = ssch->overlap;
    float *winl = s->winl;
    float *winr = s->winr;
    float *pcm = ssch->pcm + s->pcm_delay;
    int Nfull = s->frame_len_base;
    int nskip, nskip_prev;
    int win = 0;

    memmove(ssch->pcm, ssch->pcm + Nfull, s->pcm_delay * sizeof(*pcm));
    memset(pcm, 0, Nfull * sizeof(*pcm));

    for (int g = 0; g < ssch->scp.num_window_groups; g++) {
        int midx = s->frame_len_base_idx;
        int idx;
        int N = get_transf_length(s, ssch, g, &idx);

        if (!ssch->N_prev)
            ssch->N_prev = Nfull;

        for (int w = 0; w < ssch->scp.num_win_in_group[g]; w++) {
            if (w < 2) {    // later windows of a group have the same neighbors as the second
                compute_window(s, winl, N, ssch->N_prev, Nfull, 0);
                compute_window(s, winr, ssch->N_prev, N, Nfull, 1);
            }

            nskip = (Nfull - N) / 2;
            nskip_prev = (Nfull - ssch->N_prev) / 2;

            memcpy(in, ssch->spec_reord + win_offset[win + w], N * 4);

            s->tx_fn[midx][idx](s->tx_ctx[midx][idx], x + (N >> 1), in, sizeof(float));

            for (int n = 0; n < N >> 1; n++) {
                x[n]       = -x[N-n-1];
                x[N*2-n-1] =  x[N+n];
            }

            for (int n = 0; n < N; n++)
                x[n] *= winl[n];

            /* window second half of previous block */
            for (int n = 0; n < ssch->N_prev; n++)
                overlap[nskip_prev + n] *= winr[n];

            /* overlap/add using first N samples from x[n] */
            for (int n = 0; n < N; n++)
                overlap[nskip + n] += x[n];

            /* output pcm */
            for (int n = 0; n < N; n++)
                pcm[win_offset[win + w] + n] = overlap[n];
            /* move samples in overlap[] not stored in pcm[] */
            for (int n = 0; n < nskip; n++)
                overlap[n] = overlap[N+n];

            /* store second N samples from x[n] for next overlap/add */
            for (int n = 0; n < N; n++)
                overlap[nskip + n] = x[N+n];

            ssch->N_prev = N;
        }

        win += ssch->scp.num_win_in_group[g];
    }
}

/* spectral_synthesis() of an empty spectrum: the end of the overlap of the last frame */
static void silent_synthesis(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    const int Nfull = s->frame_len_base;
    const int N_prev = ssch->N_prev ? ssch->N_prev : Nfull;

    memmove(ssch->pcm, ssch->pcm + Nfull, s->pcm_delay * sizeof(*ssch->pcm));

    compute_window(s, s->winr, N_prev, Nfull, Nfull, 1);
    for (int n = 0; n < N_prev; n++)
        ssch->overlap[(Nfull - N_prev) / 2 + n] *= s->winr[n];

    memcpy(ssch->pcm + s->pcm_delay, ssch->overlap, Nfull * sizeof(*ssch->pcm));
    memset(ssch->overlap, 0, sizeof(ssch->overlap));
    ssch->N_prev = Nfull;
}

static int polyfit(int order,
                   int countOfElements,
                   const float *const dependentValues,
                   const float *const independentValues,
                   float *coefficients)
{
    enum {maxOrder = 5};
    float B[maxOrder+1] = {0.0f};
    float P[((maxOrder+1) * 2)+1] = {0.0f};
    float A[(maxOrder + 1)*2*(maxOrder + 1)] = {0.0f};
    float x, y, powx;
    int ii, jj, kk;

    if (countOfElements <= order)
        return -1;

    // This method has imposed an arbitrary bound of
    // order <= maxOrder.  Increase maxOrder if necessary.
    if (order > maxOrder)
        return -1;

    // Identify the column vector
    for (ii = 0; ii < countOfElements; ii++) {
        x    = dependentValues[ii];
        y    = independentValues[ii];
        powx = 1;

        for (jj = 0; jj < (order + 1); jj++) {
            B[jj] = B[jj] + (y * powx);
            powx  = powx * x;
        }
    }

    // Initialize the PowX array
    P[0] = countOfElements;
    // Compute the sum of the Powers of X
    for (ii = 0; ii < countOfElements; ii++) {
        x    = dependentValues[ii];
        powx = dependentValues[ii];

        for (jj = 1; jj < (2 * (order + 1)) + 1; jj++) {
            P[jj] = P[jj] + powx;
            powx  = powx * x;
        }
    }

    // Initialize the reduction matrix
    //
    for (ii = 0; ii < (order + 1); ii++) {
        for (jj = 0; jj < (order + 1); jj++) {
            A[(ii * (2 * (order + 1))) + jj] = P[ii+jj];
        }
        A[(ii*(2 * (order + 1))) + (ii + (order + 1))] = 1;
    }

    // Move the Identity matrix portion of the redux matrix
    // to the left side (find the inverse of the left side
    // of the redux matrix
    for (ii = 0; ii < (order + 1); ii++) {
        x = A[(ii * (2 * (order + 1))) + ii];
        if (x != 0) {
            for (kk = 0; kk < (2 * (order + 1)); kk++) {
                A[(ii * (2 * (order + 1))) + kk] =
                    A[(ii * (2 * (order + 1))) + kk] / x;
            }

            for (jj = 0; jj < (order + 1); jj++) {
                if ((jj - ii) != 0) {
                    y = A[(jj * (2 * (order + 1))) + ii];
                    for (kk = 0; kk < (2 * (order + 1)); kk++) {
                        A[(jj * (2 * (order + 1))) + kk] =
                            A[(jj * (2 * (order + 1))) + kk] -
                            y * A[(ii * (2 * (order + 1))) + kk];
                    }
                }
            }
        } else { // Cannot work with singular matrices
            return -1;
        }
    }

    // Calculate and Identify the coefficients
    for (ii = 0; ii < order + 1; ii++) {
        x = 0;
        for (kk = 0; kk < (order + 1); kk++) {
            x = x + (A[(ii * (2 * (order + 1))) + (kk + (order + 1))] *
                     B[kk]);
        }
        coefficients[ii] = x;
    }

    return 0;
}

/* Beyond any valid scale factor (0 to 70 and 0 to 29). Damaged data must not reach further, or the
 * gains computed from them overflow and leave NaNs in the history of the A-CPL decorrelators. */
#define MAX_QSCF_SIG   72
#define MAX_QSCF_NOISE 32

static int get_qsignal_scale_factors(AC4DecodeContext *s, SubstreamChannel *ssch, int ch)
{
    int sbg_idx_high2low[24] = { 0 };
    int sbg_idx_low2high[24] = { 0 };
    int sbg_low = 0;
    int delta;

    for (int sbg = 0; sbg < ssch->ctl.num_sbg_sig_highres; sbg++) {
        if (ssch->ctl.sbg_sig_lowres[sbg_low+1] == ssch->ctl.sbg_sig_highres[sbg]) {
            sbg_low++;
            sbg_idx_low2high[sbg_low] = sbg;
        }
        sbg_idx_high2low[sbg] = sbg_low;
    }

    delta = ((ch == 1) && (ssch->ctl.aspx_balance == 1)) + 1;

    memcpy(ssch->qscf_sig_sbg_prev, ssch->qscf_sig_sbg, sizeof(ssch->qscf_sig_sbg));
    memset(ssch->qscf_sig_sbg, 0, sizeof(ssch->qscf_sig_sbg));

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        int freq_res_prev = atsg ? ssch->ctl.atsg_freqres[atsg - 1] : ssch->freqres_last_prev;

        for (int sbg = 0; sbg < ssch->ctl.num_sbg_sig[atsg]; sbg++) {
            int sbg_prev = sbg;

            if (!ssch->ctl.atsg_freqres[atsg] && freq_res_prev)
                sbg_prev = sbg_idx_low2high[sbg];
            else if (ssch->ctl.atsg_freqres[atsg] && !freq_res_prev)
                sbg_prev = sbg_idx_high2low[sbg];

            if (ssch->ctl.aspx_sig_delta_dir[atsg] == 0) { /* FREQ */
                ssch->qscf_sig_sbg[atsg][sbg] = 0;
                for (int i = 0; i <= sbg; i++) {
                    ssch->qscf_sig_sbg[atsg][sbg] += delta * ssch->ctl.aspx_data[0][atsg][i];
                }
            } else { /* TIME */
                if (atsg) {
                    ssch->qscf_sig_sbg[atsg][sbg] = ssch->qscf_sig_sbg[atsg-1][sbg_prev];
                } else {
                    int prev = ssch->qscf_sig_sbg_prev[ssch->ctl.aspx_num_env_prev - 1][sbg_prev];

                    /* the previous interval may have used the other step size */
                    if (ssch->ctl.aspx_qmode_env != ssch->aspx_qmode_env_prev)
                        prev = ssch->ctl.aspx_qmode_env ? prev / 2 : prev * 2;
                    ssch->qscf_sig_sbg[atsg][sbg] = prev;
                }
                ssch->qscf_sig_sbg[atsg][sbg] += delta * ssch->ctl.aspx_data[0][atsg][sbg];
            }
            ssch->qscf_sig_sbg[atsg][sbg] = av_clip(ssch->qscf_sig_sbg[atsg][sbg], -MAX_QSCF_SIG, MAX_QSCF_SIG);
        }
    }

    ssch->freqres_last_prev = ssch->ctl.atsg_freqres[ssch->ctl.aspx_num_env - 1];
    ssch->aspx_qmode_env_prev = ssch->ctl.aspx_qmode_env;

    return 0;
}

static int get_qnoise_scale_factors(AC4DecodeContext *s, SubstreamChannel *ssch, int ch)
{
    int delta;

    delta = ((ch == 1) && (ssch->ctl.aspx_balance == 1)) + 1;

    memcpy(ssch->qscf_noise_prev, ssch->qscf_noise_sbg, sizeof(ssch->qscf_noise_sbg));
    memset(ssch->qscf_noise_sbg, 0, sizeof(ssch->qscf_noise_sbg));

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_noise; atsg++) {
        for (int sbg = 0; sbg < ssch->ctl.num_sbg_noise; sbg++) {
            if (ssch->ctl.aspx_noise_delta_dir[atsg] == 0) { /* FREQ */
                for (int i = 0; i <= sbg; i++) {
                    ssch->qscf_noise_sbg[atsg][sbg] += delta * ssch->ctl.aspx_data[1][atsg][i];
                }
            } else { /* TIME */
                if (atsg == 0) {
                    ssch->qscf_noise_sbg[atsg][sbg]  = ssch->qscf_noise_prev[ssch->ctl.aspx_num_noise_prev-1][sbg];
                    ssch->qscf_noise_sbg[atsg][sbg] += delta * ssch->ctl.aspx_data[1][atsg][sbg];
                } else {
                    ssch->qscf_noise_sbg[atsg][sbg]  = ssch->qscf_noise_sbg[atsg-1][sbg];
                    ssch->qscf_noise_sbg[atsg][sbg] += delta * ssch->ctl.aspx_data[1][atsg][sbg];
                }
            }
            ssch->qscf_noise_sbg[atsg][sbg] = av_clip(ssch->qscf_noise_sbg[atsg][sbg], -MAX_QSCF_NOISE, MAX_QSCF_NOISE);
        }
    }

    return 0;
}

/* Whether a channel's windows, as parsed (or left over from an earlier frame
 * when this one was not fully parsed, as in immersive streams), fit the
 * spectrum and pcm buffers. */
static int channel_windows_valid(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    int win = 0, k = 0;

    if (ssch->scp.num_window_groups > FF_ARRAY_ELEMS(ssch->scp.num_win_in_group))
        return 0;
    for (int g = 0; g < ssch->scp.num_window_groups; g++) {
        int N = get_transf_length(s, ssch, g, NULL);
        int max_sfb = get_max_sfb(s, ssch, g);
        const uint16_t *sfb_offset;

        if (N <= 0 || N > FF_ARRAY_ELEMS(ssch->scaled_spec) || max_sfb < 0 ||
            max_sfb >= get_sfb_size(N))
            return 0;
        sfb_offset = get_sfb_offset(N);
        if (!sfb_offset)
            return 0;
        for (int w = 0; w < ssch->scp.num_win_in_group[g]; w++, win++) {
            if (win >= FF_ARRAY_ELEMS(ssch->win_offset) || ssch->win_offset[win] < 0 ||
                ssch->win_offset[win] + N > FF_ARRAY_ELEMS(ssch->scaled_spec) ||
                sfb_offset[max_sfb] > N)
                return 0;
            k += sfb_offset[max_sfb];
        }
    }
    return k <= FF_ARRAY_ELEMS(ssch->scaled_spec);
}

static int prepare_channel(AC4DecodeContext *s, int ch)
{
    Substream *ss = &s->substream;
    SubstreamChannel *ssch = &ss->ssch[ch];

    if (!channel_windows_valid(s, ssch)) {
        av_log(s->avctx, AV_LOG_ERROR, "channel %d: invalid window layout\n", ch);
        return AVERROR_INVALIDDATA;
    }
    spectral_reordering(s, ssch);
    spectral_synthesis(s, ssch);

    qmf_analysis(s, ssch);
    return 0;
}

/* Q holds samples around +-1, the A-SPX scale factors and EPSILONs assume +-32768:
 * Q_low, Q_high and Y are in that scale, assemble_hf_signal() goes back to Q's. */
static void aspx_processing(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    memcpy(ssch->Q_low_prev, ssch->Q_low, sizeof(ssch->Q_low));

    for (int c = 0; c < 2; c++)
        for (int ts = 0; ts < s->num_qmf_timeslots + s->ts_offset_hfgen; ts++)
            for (int sb = 0; sb < ssch->ctl.sbx; sb++)
                ssch->Q_low[c][ts][sb] = ssch->Q[c][ts][sb] * 32768.f;
}

static void mono_deq_signal_factors(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    float a = (ssch->ctl.aspx_qmode_env == 0) + 1;

    memset(ssch->scf_sig_sbg, 0, sizeof(ssch->scf_sig_sbg));

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        for (int sbg = 0; sbg < ssch->ctl.num_sbg_sig[atsg]; sbg++)
            ssch->scf_sig_sbg[atsg][sbg] = 64.f * powf(2, ssch->qscf_sig_sbg[atsg][sbg] / a);

        /* The first value can't be coded below 0. Pseudocode 82 tests scf_sig_sbg, which is never
         * negative: the quantized value must be meant. */
        if (ssch->ctl.aspx_sig_delta_dir[atsg] == 0 &&
            ssch->qscf_sig_sbg[atsg][0] == 0 &&
            ssch->qscf_sig_sbg[atsg][1] < 0) {
            ssch->scf_sig_sbg[atsg][0] = ssch->scf_sig_sbg[atsg][1];
        }
    }
}

static void mono_deq_noise_factors(AC4DecodeContext *s, SubstreamChannel *ssch)
{
#define NOISE_FLOOR_OFFSET 6

    memset(ssch->scf_noise_sbg, 0, sizeof(ssch->scf_noise_sbg));

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_noise; atsg++) {
        for (int sbg = 0; sbg < ssch->ctl.num_sbg_noise; sbg++)
            ssch->scf_noise_sbg[atsg][sbg] = powf(2, NOISE_FLOOR_OFFSET - ssch->qscf_noise_sbg[atsg][sbg]);
    }
}

static void stereo_deq_signoise_factors(AC4DecodeContext *s,
                                        SubstreamChannel *ssch0,
                                        SubstreamChannel *ssch1)
{
#define PAN_OFFSET 12

    float a = 1 + (ssch0->ctl.aspx_qmode_env == 0);

    for (int atsg = 0; atsg < ssch0->ctl.aspx_num_env; atsg++) {
        for (int sbg = 0; sbg < ssch0->ctl.num_sbg_sig[atsg]; sbg++) {
            float nom = 64.f * powf(2, ssch0->qscf_sig_sbg[atsg][sbg] / a + 1);
            float denom_a = 1 + powf(2, PAN_OFFSET - ssch1->qscf_sig_sbg[atsg][sbg] / a);
            float denom_b = 1 + powf(2, ssch1->qscf_sig_sbg[atsg][sbg] / a - PAN_OFFSET);

            ssch0->scf_sig_sbg[atsg][sbg] = nom / denom_a;
            ssch1->scf_sig_sbg[atsg][sbg] = nom / denom_b;
        }
    }

    for (int atsg = 0; atsg < ssch0->ctl.aspx_num_noise; atsg++) {
        for (int sbg = 0; sbg < ssch0->ctl.num_sbg_noise; sbg++) {
            float nom = powf(2, NOISE_FLOOR_OFFSET - ssch0->qscf_noise_sbg[atsg][sbg] + 1);
            float denom_a = 1 + powf(2, PAN_OFFSET - ssch1->qscf_noise_sbg[atsg][sbg]);
            float denom_b = 1 + powf(2, ssch1->qscf_noise_sbg[atsg][sbg] - PAN_OFFSET);

            ssch0->scf_noise_sbg[atsg][sbg] = nom / denom_a;
            ssch1->scf_noise_sbg[atsg][sbg] = nom / denom_b;
        }
    }
}

static void preflattening(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    float mean_energy = 0;
    int polynomial_order = 3;
    int num_qmf_subbands = ssch->ctl.sbx;
    float poly_array[64];
    float pow_env[64];
    float slope[64];
    float x[64];

    for (int i = 0; i < num_qmf_subbands; i++) {
        x[i] = i;
        slope[i] = 0;
    }
    /* Calculate the spectral signal envelope in dB over the current interval. */
    for (int sb = 0; sb < num_qmf_subbands; sb++) {
        pow_env[sb] = 0;
        for (int ts = ssch->ctl.atsg_sig[0] * s->num_ts_in_ats; ts < ssch->ctl.atsg_sig[ssch->ctl.aspx_num_env] * s->num_ts_in_ats; ts++) {
            pow_env[sb] += powf(ssch->Q_low[0][ts][sb], 2);
            pow_env[sb] += powf(ssch->Q_low[1][ts][sb], 2);
        }
        pow_env[sb] /= (ssch->ctl.atsg_sig[ssch->ctl.aspx_num_env] - ssch->ctl.atsg_sig[0]) * s->num_ts_in_ats;
        pow_env[sb] = 10 * log10f(pow_env[sb] + 1);
        mean_energy += pow_env[sb];
    }

    mean_energy /= num_qmf_subbands;
    polyfit(polynomial_order, num_qmf_subbands, x, pow_env, poly_array);

    /* Transform polynomial into slope */
    for (int k = polynomial_order; k >= 0; k--) {
        for (int sb = 0; sb < num_qmf_subbands; sb++)
            slope[sb] += powf(x[sb], k) * poly_array[k];
    }

    /* Derive a gain vector from the slope */
    for (int sb = 0; sb < num_qmf_subbands; sb++) {
        ssch->gain_vec[sb] = powf(10, (mean_energy - slope[sb]) / 20.f);
    }
}

static void get_chirps(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    memcpy(ssch->chirp_arr_prev, ssch->chirp_arr, sizeof(ssch->chirp_arr));

    for (int sbg = 0; sbg < ssch->ctl.num_sbg_noise; sbg++) {
        float new_chirp = new_chirp_tab[ssch->ctl.aspx_tna_mode[sbg]][ssch->ctl.aspx_tna_mode_prev[sbg]];

        if (new_chirp < ssch->chirp_arr_prev[sbg]) {
            new_chirp = 0.75000f * new_chirp + 0.25000f * ssch->chirp_arr_prev[sbg];
        } else {
            new_chirp = 0.90625f * new_chirp + 0.09375f * ssch->chirp_arr_prev[sbg];
        }

        if (new_chirp < 0.015625f) {
            ssch->chirp_arr[sbg] = 0.f;
        } else {
            ssch->chirp_arr[sbg] = new_chirp;
        }
    }
}

static void fcomplex_mul(float *r, float *i, float x, float yi, float u, float vi)
{
    *r = x*u - yi*vi;
    *i = x*vi + u*yi;
}

static void get_covariance(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    const int len = FFALIGN(ssch->ctl.sba, 16);
    int num_ts_ext;
    int ts_offset_hfadj = 4;
    LOCAL_ALIGNED_32(float, re, [64]);
    LOCAL_ALIGNED_32(float, im, [64]);
    LOCAL_ALIGNED_32(float, im_neg, [64]);

    /* Create an additional delay of ts_offset_hfadj QMF time slots */
    for (int c = 0; c < 2; c++) {
        memcpy(ssch->Q_low_ext[c][0], ssch->Q_low_prev[c][s->num_qmf_timeslots - ts_offset_hfadj],
               ts_offset_hfadj * sizeof(ssch->Q_low_ext[c][0]));
        memcpy(ssch->Q_low_ext[c][ts_offset_hfadj], ssch->Q_low[c][0],
               (s->num_qmf_timeslots + s->ts_offset_hfgen) * sizeof(ssch->Q_low_ext[c][0]));
    }

    num_ts_ext = s->num_qmf_timeslots + s->ts_offset_hfgen + ts_offset_hfadj;
    for (int i = 0; i < 3; i++) {
        for (int j = 1; j < 3; j++) {
            memset(re, 0, len * sizeof(*re));
            memset(im, 0, len * sizeof(*im));
            memset(im_neg, 0, len * sizeof(*im_neg));
            for (int ts = ts_offset_hfadj; ts < num_ts_ext; ts += 2) {
                const float *re0 = ssch->Q_low_ext[0][ts - 2 * i], *im0 = ssch->Q_low_ext[1][ts - 2 * i];
                const float *re1 = ssch->Q_low_ext[0][ts - 2 * j], *im1 = ssch->Q_low_ext[1][ts - 2 * j];

                s->fdsp->vector_fmul_add(re, re0, re1, re, len);
                s->fdsp->vector_fmul_add(re, im0, im1, re, len);
                s->fdsp->vector_fmul_add(im, im0, re1, im, len);
                s->fdsp->vector_fmul_add(im_neg, re0, im1, im_neg, len);
            }
            for (int sb = 0; sb < ssch->ctl.sba; sb++) {
                ssch->cov[sb][i][j][0] = re[sb];
                ssch->cov[sb][i][j][1] = im[sb] - im_neg[sb];
            }
        }
    }
}

static void get_alphas(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    const double EPSILON_INV = 1.0 / (1 << 20);

    /* Q_low is in the 16-bit scale: these products do not fit in a float */
    for (int sb = 0; sb < ssch->ctl.sba; sb++) {
        const float (*cov)[3][2] = (const float (*)[3][2])ssch->cov[sb];
        double c01r = cov[0][1][0], c01i = cov[0][1][1];
        double c02r = cov[0][2][0], c02i = cov[0][2][1];
        double c11r = cov[1][1][0], c11i = cov[1][1][1];
        double c12r = cov[1][2][0], c12i = cov[1][2][1];
        double c22r = cov[2][2][0], c22i = cov[2][2][1];
        double dr, di, d2, ar, ai, a1r = 0, a1i = 0, a0r = 0, a0i = 0;

        dr = c22r * c11r - c22i * c11i;
        di = c22r * c11i + c22i * c11r;
        dr -= (c12r * c12r + c12i * c12i) / (1.0 + EPSILON_INV);
        d2 = dr * dr + di * di;
        if (d2 != 0) {
            ar = (c01r * c12r - c01i * c12i) - (c02r * c11r - c02i * c11i);
            ai = (c01r * c12i + c01i * c12r) - (c02r * c11i + c02i * c11r);
            a1r = (ar * dr + ai * di) / d2;
            a1i = (ai * dr - ar * di) / d2;
        }

        d2 = c11r * c11r + c11i * c11i;
        if (d2 != 0) {
            ar = -c01r + a1r * c12r + a1i * c12i;
            ai = -c01i + a1i * c12r - a1r * c12i;
            a0r = (ar * c11r + ai * c11i) / d2;
            a0i = (ai * c11r - ar * c11i) / d2;
        }

        if (a0r * a0r + a0i * a0i >= 16 || a1r * a1r + a1i * a1i >= 16 ||
            !isfinite(a0r + a0i + a1r + a1i))
            a0r = a0i = a1r = a1i = 0;

        ssch->alpha0[sb][0] = a0r;
        ssch->alpha0[sb][1] = a0i;
        ssch->alpha1[sb][0] = a1r;
        ssch->alpha1[sb][1] = a1i;
    }
}

static void create_high_signal(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch)
{
    int ts_offset_hfadj = 4;

    for (int ts = ssch->ctl.atsg_sig[0] * s->num_ts_in_ats;
         ts < ssch->ctl.atsg_sig[ssch->ctl.aspx_num_env] * s->num_ts_in_ats; ts++) {
        int sum_sb_patches = 0;
        int g = 0;
        for (int i = 0; i < ssch->ctl.num_sbg_patches; i++) {
            for (int sb = 0; sb < ssch->ctl.sbg_patch_num_sb[i]; sb++) {
                float cplx[2] = { 0 };
                /* Map to High QMF Subband */
                int n, p;
                int sb_high = ssch->ctl.sbx + sum_sb_patches + sb;

                /* Map to current noise envelope */
                if (ssch->ctl.sbg_noise[g+1] == sb_high)
                    g++;

                n = ts + ts_offset_hfadj;
                /* Current low QMF Subband */
                p = ssch->ctl.sbg_patch_start_sb[i] + sb;
                ssch->Q_high[0][ts][sb_high] = ssch->Q_low_ext[0][n][p];
                ssch->Q_high[1][ts][sb_high] = ssch->Q_low_ext[1][n][p];

                fcomplex_mul(&cplx[0], &cplx[1], ssch->alpha0[p][0], ssch->alpha0[p][1], ssch->Q_low_ext[0][n-2][p], ssch->Q_low_ext[1][n-2][p]);
                fcomplex_mul(&cplx[0], &cplx[1], cplx[0], cplx[1], ssch->chirp_arr[g], 0);
                ssch->Q_high[0][ts][sb_high] += cplx[0];
                ssch->Q_high[1][ts][sb_high] += cplx[1];
                fcomplex_mul(&cplx[0], &cplx[1], ssch->alpha1[p][0], ssch->alpha1[p][1], ssch->Q_low_ext[0][n-4][p], ssch->Q_low_ext[1][n-4][p]);
                fcomplex_mul(&cplx[0], &cplx[1], cplx[0], cplx[1], powf(ssch->chirp_arr[g], 2), 0);
                ssch->Q_high[0][ts][sb_high] += cplx[0];
                ssch->Q_high[1][ts][sb_high] += cplx[1];
                if (ss->ctl.aspx_preflat)
                    fcomplex_mul(&ssch->Q_high[0][ts][sb_high], &ssch->Q_high[1][ts][sb_high], ssch->Q_high[0][ts][sb_high], ssch->Q_high[1][ts][sb_high], 1.f / ssch->gain_vec[p], 0);
            }
            sum_sb_patches += ssch->ctl.sbg_patch_num_sb[i];
        }
        /* nothing is copied to the subbands above the last patch */
        for (int sb = ssch->ctl.sbx + sum_sb_patches; sb < ssch->ctl.sbx + ssch->ctl.num_sb_aspx; sb++)
            ssch->Q_high[0][ts][sb] = ssch->Q_high[1][ts][sb] = 0.f;
    }
}

static void estimate_spectral_envelopes(AC4DecodeContext *s, Substream *ss, SubstreamChannel *ssch)
{
    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        int sbg = 0;
        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            int tsa, tsz;
            float est_sig = 0;

            /* Update current subband group */
            if (sb + ssch->ctl.sbx == ssch->ctl.sbg_sig[atsg][sbg+1])
                sbg++;

            tsa = ssch->ctl.atsg_sig[atsg]*s->num_ts_in_ats;
            tsz = ssch->ctl.atsg_sig[atsg+1]*s->num_ts_in_ats;
            for (int ts = tsa; ts < tsz; ts++) {
                if (ss->ctl.aspx_interpolation == 0) {
                    for (int j = ssch->ctl.sbg_sig[atsg][sbg]; j < ssch->ctl.sbg_sig[atsg][sbg+1]; j++) {
                        est_sig += ssch->Q_high[0][ts][j] * ssch->Q_high[0][ts][j] + ssch->Q_high[1][ts][j] * ssch->Q_high[1][ts][j];
                    }
                } else {
                    est_sig += ssch->Q_high[0][ts][sb+ssch->ctl.sbx] * ssch->Q_high[0][ts][sb+ssch->ctl.sbx] +
                               ssch->Q_high[1][ts][sb+ssch->ctl.sbx] * ssch->Q_high[1][ts][sb+ssch->ctl.sbx];
                }
            }

            /* The mean over the QMF time slots. Pseudocode 90 divides by the number of A-SPX time
             * slots, half as many for the longer frames, which would make the high band 3 dB too
             * low next to the noise and the sinusoids, and to Dolby's reference streams. */
            if (ss->ctl.aspx_interpolation == 0) {
                est_sig /= ssch->ctl.sbg_sig[atsg][sbg+1] - ssch->ctl.sbg_sig[atsg][sbg];
                est_sig /= tsz - tsa;
            } else {
                est_sig /= tsz - tsa;
            }
            ssch->est_sig_sb[atsg][sb] = est_sig;
        }
    }
}

static void map_signoise(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    int atsg_noise = 0;

    memset(ssch->scf_noise_sb, 0, sizeof(ssch->scf_noise_sb));
    memset(ssch->scf_sig_sb, 0, sizeof(ssch->scf_sig_sb));

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        /* Map Signal Envelopes from subband groups to QMF subbands */

        for (int sbg = 0; sbg < ssch->ctl.num_sbg_sig[atsg]; sbg++) {
            for (int sb = ssch->ctl.sbg_sig[atsg][sbg]-ssch->ctl.sbx; sb < ssch->ctl.sbg_sig[atsg][sbg+1]-ssch->ctl.sbx; sb++)
                ssch->scf_sig_sb[atsg][sb] = ssch->scf_sig_sbg[atsg][sbg];
        }

        if (atsg_noise + 1 < ssch->ctl.aspx_num_noise &&
            ssch->ctl.atsg_sig[atsg] == ssch->ctl.atsg_noise[atsg_noise + 1])
            atsg_noise++;

        /* Map Noise Floors from subband groups to QMF subbands, and to signal envelopes */
        for (int sbg = 0; sbg < ssch->ctl.num_sbg_noise; sbg++) {
            for (int sb = ssch->ctl.sbg_noise[sbg] - ssch->ctl.sbx; sb < ssch->ctl.sbg_noise[sbg + 1] - ssch->ctl.sbx; sb++)
                ssch->scf_noise_sb[atsg][sb] = ssch->scf_noise_sbg[atsg_noise][sbg];
        }
    }
}

static void add_sinusoids(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    float EPSILON = 1.0f;
    float LIM_GAIN = 1.41254f;
    float EPSILON0 = powf(10.f, -12.f);
    float MAX_SIG_GAIN = powf(10.f, 5.f);
    float MAX_BOOST_FACT = 1.584893192f;
    int p_sine_at_end;

    if (ssch->ctl.aspx_tsg_ptr_prev == ssch->ctl.aspx_num_env_prev)
        p_sine_at_end = 0;
    else
        p_sine_at_end = -1;

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        for (int sbg = 0; sbg < ssch->ctl.num_sbg_sig_highres; sbg++) {
            int sba = ssch->ctl.sbg_sig_highres[sbg] - ssch->ctl.sbx;
            int sbz = ssch->ctl.sbg_sig_highres[sbg+1] - ssch->ctl.sbx;
            int sb_mid = (sbz + sba) / 2;
            /* Map sinusoid markers to QMF subbands */
            for (int sb = ssch->ctl.sbg_sig_highres[sbg]-ssch->ctl.sbx; sb < ssch->ctl.sbg_sig_highres[sbg+1]-ssch->ctl.sbx; sb++) {
                if ((sb == sb_mid) && ((atsg >= ssch->ctl.aspx_tsg_ptr) || (p_sine_at_end == 0)
                                       || (ssch->sine_prev >> (sb + ssch->ctl.sbx) & 1))) {
                    ssch->sine_idx_sb[atsg][sb] = ssch->ctl.aspx_add_harmonic[sbg];
                } else {
                    ssch->sine_idx_sb[atsg][sb] = 0;
                }
            }
        }
    }

    /* by QMF subband and not relative to sbx, as the range of the next interval can differ */
    ssch->sine_prev = 0;
    for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
        if (ssch->sine_idx_sb[ssch->ctl.aspx_num_env - 1][sb])
            ssch->sine_prev |= UINT64_C(1) << (sb + ssch->ctl.sbx);
    }

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        for (int sbg = 0; sbg < ssch->ctl.num_sbg_sig[atsg]; sbg++) {
            int sine_present = 0;
            /* Additional sinusoid present in SF band? */
            for (int sb = ssch->ctl.sbg_sig[atsg][sbg]-ssch->ctl.sbx; sb < ssch->ctl.sbg_sig[atsg][sbg+1]-ssch->ctl.sbx; sb++) {
                if (ssch->sine_idx_sb[atsg][sb] == 1)
                    sine_present = 1;
            }

            /* Mark all subbands in current subband group accordingly */
            for (int sb = ssch->ctl.sbg_sig[atsg][sbg]-ssch->ctl.sbx; sb < ssch->ctl.sbg_sig[atsg][sbg+1]-ssch->ctl.sbx; sb++) {
                ssch->sine_area_sb[atsg][sb] = sine_present;
            }
        }
    }

    memset(ssch->noise_lev_sb, 0, sizeof(ssch->noise_lev_sb));

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            float sig_noise_fact = ssch->scf_sig_sb[atsg][sb] / (1+ssch->scf_noise_sb[atsg][sb]);

            ssch->sine_lev_sb[atsg][sb]  = sqrtf(sig_noise_fact * ssch->sine_idx_sb[atsg][sb]);
            ssch->noise_lev_sb[atsg][sb] = sqrtf(sig_noise_fact * ssch->scf_noise_sb[atsg][sb]);
        }
    }

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            if (ssch->sine_area_sb[atsg][sb] == 0) {
                float denom = EPSILON + ssch->est_sig_sb[atsg][sb];
                if (!(atsg == ssch->ctl.aspx_tsg_ptr || atsg == p_sine_at_end))
                    denom *= (1 + ssch->scf_noise_sb[atsg][sb]);
                ssch->sig_gain_sb[atsg][sb] = sqrtf(ssch->scf_sig_sb[atsg][sb] / denom);
            } else {
                float denom = EPSILON + ssch->est_sig_sb[atsg][sb];
                denom *= 1 + ssch->scf_noise_sb[atsg][sb];
                ssch->sig_gain_sb[atsg][sb] = sqrtf(ssch->scf_sig_sb[atsg][sb] * ssch->scf_noise_sb[atsg][sb] / denom);
            }
        }
    }

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        for (int sbg = 0; sbg < ssch->ctl.num_sbg_lim; sbg++) {
            float nom = 0;
            float denom = EPSILON0;
            for (int sb = ssch->ctl.sbg_lim[sbg]-ssch->ctl.sbx; sb < ssch->ctl.sbg_lim[sbg+1]-ssch->ctl.sbx; sb++) {
                nom += ssch->scf_sig_sb[atsg][sb];
                denom += ssch->est_sig_sb[atsg][sb];
            }

            ssch->max_sig_gain_sbg[atsg][sbg] = sqrtf(nom/denom) * LIM_GAIN;
        }

        /* Map to QMF subbands */
        for (int sb = 0, sbg = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            if (!s->substream.ctl.aspx_limiter) {
                ssch->max_sig_gain_sb[atsg][sb] = MAX_SIG_GAIN;
                continue;
            }
            if (sb == ssch->ctl.sbg_lim[sbg+1]-ssch->ctl.sbx)
                sbg++;
            ssch->max_sig_gain_sb[atsg][sb] = FFMIN(ssch->max_sig_gain_sbg[atsg][sbg], MAX_SIG_GAIN);
        }
    }

    memset(ssch->noise_lev_sb_lim, 0, sizeof(ssch->noise_lev_sb_lim));

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            float tmp = ssch->noise_lev_sb[atsg][sb];

            tmp *= ssch->max_sig_gain_sb[atsg][sb] / ssch->sig_gain_sb[atsg][sb];
            ssch->noise_lev_sb_lim[atsg][sb] = FFMIN(ssch->noise_lev_sb[atsg][sb], tmp);
        }
    }

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            ssch->sig_gain_sb_lim[atsg][sb] = FFMIN(ssch->sig_gain_sb[atsg][sb],
                                                    ssch->max_sig_gain_sb[atsg][sb]);
        }
    }

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        for (int sbg = 0; sbg < ssch->ctl.num_sbg_lim; sbg++) {
            float nom, denom;

            nom = denom = EPSILON0;
            for (int sb = ssch->ctl.sbg_lim[sbg]-ssch->ctl.sbx; sb < ssch->ctl.sbg_lim[sbg+1]-ssch->ctl.sbx; sb++) {
                nom   += ssch->scf_sig_sb[atsg][sb];
                denom += ssch->est_sig_sb[atsg][sb] * powf(ssch->sig_gain_sb_lim[atsg][sb], 2);
                denom += powf(ssch->sine_lev_sb[atsg][sb], 2);
                if (!((ssch->sine_lev_sb[atsg][sb] != 0)
                      || (atsg == ssch->ctl.aspx_tsg_ptr) || (atsg == p_sine_at_end)))
                    denom += powf(ssch->noise_lev_sb_lim[atsg][sb], 2);
            }
            ssch->boost_fact_sbg[atsg][sbg] = sqrtf(nom/denom);
        }
    }

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        int sbg = 0;
        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            if (sb == ssch->ctl.sbg_lim[sbg+1]-ssch->ctl.sbx)
                sbg++;
            ssch->boost_fact_sb[atsg][sb] = FFMIN(ssch->boost_fact_sbg[atsg][sbg], MAX_BOOST_FACT);
        }
    }

    memset(ssch->noise_lev_sb_adj, 0, sizeof(ssch->noise_lev_sb_adj));

    for (int atsg = 0; atsg < ssch->ctl.aspx_num_env; atsg++) {
        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            float boost_fact                 = ssch->boost_fact_sb[atsg][sb];
            ssch->sig_gain_sb_adj[atsg][sb]  = ssch->sig_gain_sb_lim[atsg][sb] * boost_fact;
            ssch->noise_lev_sb_adj[atsg][sb] = ssch->noise_lev_sb_lim[atsg][sb] * boost_fact;
            ssch->sine_lev_sb_adj[atsg][sb]  = ssch->sine_lev_sb[atsg][sb] * boost_fact;
        }
    }
}

static int sine_idx(int ts, AC4DecodeContext *s, SubstreamChannel *ssch)
{
    return (ssch->sine_idx_last + 1 + ts - ssch->ctl.atsg_sig[0] * s->num_ts_in_ats) & 3;
}

static int noise_idx(int sb, int ts, AC4DecodeContext *s, SubstreamChannel *ssch)
{
    int index = ssch->ctl.master_reset ? 0 : ssch->noise_idx_last[sb];

    index += ssch->ctl.num_sb_aspx * (ts - ssch->ctl.atsg_sig[0] * s->num_ts_in_ats);
    index += sb + 1;

    return index % 512;
}

static void generate_noise(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    int atsg = 0;

    memset(ssch->qmf_noise, 0, sizeof(ssch->qmf_noise));

    for (int ts = ssch->ctl.atsg_sig[0] * s->num_ts_in_ats;
         ts < ssch->ctl.atsg_sig[ssch->ctl.aspx_num_env] * s->num_ts_in_ats; ts++) {
        if (ts == ssch->ctl.atsg_sig[atsg+1] * s->num_ts_in_ats)
            atsg++;
        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            int idx = noise_idx(sb, ts, s, ssch);

            ssch->qmf_noise[0][ts][sb] = ssch->noise_lev_sb_adj[atsg][sb] * aspx_noise[idx][0];
            ssch->qmf_noise[1][ts][sb] = ssch->noise_lev_sb_adj[atsg][sb] * aspx_noise[idx][1];
        }
    }

    for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++)
        ssch->noise_idx_last[sb] = noise_idx(sb, ssch->ctl.atsg_sig[ssch->ctl.aspx_num_env] * s->num_ts_in_ats - 1, s, ssch);
}

static void generate_tones(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    int atsg = 0;

    for (int ts = ssch->ctl.atsg_sig[0] * s->num_ts_in_ats;
         ts < ssch->ctl.atsg_sig[ssch->ctl.aspx_num_env] * s->num_ts_in_ats; ts++) {
        if (ts == ssch->ctl.atsg_sig[atsg+1] * s->num_ts_in_ats)
            atsg++;
        const int idx = sine_idx(ts, s, ssch);

        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            const float sign = (sb + ssch->ctl.sbx) & 1 ? -1.f : 1.f;

            ssch->qmf_sine[0][ts][sb] = ssch->sine_lev_sb_adj[atsg][sb] * aspx_sine[0][idx];
            ssch->qmf_sine[1][ts][sb] = ssch->sine_lev_sb_adj[atsg][sb] * sign * aspx_sine[1][idx];
        }
    }

    ssch->sine_idx_last = sine_idx(ssch->ctl.atsg_sig[ssch->ctl.aspx_num_env] * s->num_ts_in_ats - 1, s, ssch);
}

/* The subbands of an envelope, from sbx on, that have a tone and frequency-interleaved lines */
static uint64_t sine_and_fic(const SubstreamChannel *ssch, int atsg)
{
    uint64_t mask = 0;

    for (int sbg = 0; sbg < ssch->ctl.num_sbg_sig_highres; sbg++) {
        if (!ssch->ctl.aspx_fic_used_in_sfb[sbg])
            continue;
        for (int sb = ssch->ctl.sbg_sig_highres[sbg] - ssch->ctl.sbx; sb < ssch->ctl.sbg_sig_highres[sbg + 1] - ssch->ctl.sbx; sb++) {
            if (ssch->sine_idx_sb[atsg][sb])
                mask |= UINT64_C(1) << sb;
        }
    }
    return mask;
}

/* Adds one slot of the high band to the waveform-coded lines there. A tone takes precedence over
 * lines that are frequency-interleaved (TS 103 190-1 5.7.6.5.2). */
static void add_hf_slot(SubstreamChannel *ssch, int ts, int ts_y)
{
    for (uint64_t mask = ssch->sine_over_fic[ts_y]; mask; mask &= mask - 1) {
        const int k = ff_ctzll(mask) + ssch->ctl.sbx;

        ssch->Q[0][ts][k] = ssch->Q[1][ts][k] = 0.f;
    }
    for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
        const int k = sb + ssch->ctl.sbx;

        ssch->Q[0][ts][k] += ssch->Y[0][ts_y][sb] / 32768.f;
        ssch->Q[1][ts][k] += ssch->Y[1][ts_y][sb] / 32768.f;
    }
}

static void assemble_hf_signal(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    int atsg = 0;

    memcpy(ssch->Y_prev, ssch->Y, sizeof(ssch->Y));
    memset(ssch->Y, 0, sizeof(ssch->Y));

    /* Get delayed QMF subsamples from delay buffer */
    for (int ts = 0; ts < ssch->ctl.atsg_sig[0] * s->num_ts_in_ats; ts++) {
        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            ssch->Y[0][ts][sb] = ssch->Y_prev[0][s->num_qmf_timeslots + ts][sb];
            ssch->Y[1][ts][sb] = ssch->Y_prev[1][s->num_qmf_timeslots + ts][sb];
        }
        ssch->sine_over_fic[ts] = ssch->sine_over_fic[s->num_qmf_timeslots + ts];
    }
    for (int ts = ssch->ctl.atsg_sig[0] * s->num_ts_in_ats; ts < FF_ARRAY_ELEMS(ssch->sine_over_fic); ts++)
        ssch->sine_over_fic[ts] = 0;
    for (int env = 0; env < ssch->ctl.aspx_num_env; env++) {
        const uint64_t mask = sine_and_fic(ssch, env);

        for (int ts = ssch->ctl.atsg_sig[env] * s->num_ts_in_ats; ts < ssch->ctl.atsg_sig[env + 1] * s->num_ts_in_ats; ts++)
            ssch->sine_over_fic[ts] = mask;
    }

    for (int ts = ssch->ctl.atsg_sig[0] * s->num_ts_in_ats;
         ts < ssch->ctl.atsg_sig[ssch->ctl.aspx_num_env] * s->num_ts_in_ats; ts++) {
        if (ts == ssch->ctl.atsg_sig[atsg+1] * s->num_ts_in_ats)
            atsg++;
        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            ssch->Y[0][ts][sb] = ssch->sig_gain_sb_adj[atsg][sb];
            ssch->Y[1][ts][sb] = 0;
            fcomplex_mul(&ssch->Y[0][ts][sb], &ssch->Y[1][ts][sb],
                         ssch->Y[0][ts][sb], ssch->Y[1][ts][sb],
                         ssch->Q_high[0][ts][sb + ssch->ctl.sbx],
                         ssch->Q_high[1][ts][sb + ssch->ctl.sbx]);
        }
    }

    for (int ts = ssch->ctl.atsg_sig[0] * s->num_ts_in_ats;
         ts < ssch->ctl.atsg_sig[ssch->ctl.aspx_num_env] * s->num_ts_in_ats; ts++) {
        for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++) {
            ssch->Y[0][ts][sb] += ssch->qmf_sine[0][ts][sb];
            ssch->Y[1][ts][sb] += ssch->qmf_sine[1][ts][sb];
            ssch->Y[0][ts][sb] += ssch->qmf_noise[0][ts][sb];
            ssch->Y[1][ts][sb] += ssch->qmf_noise[1][ts][sb];
        }
    }

    /* Waveform-coded lines above the crossover add to it, or replace it in the slots that are
     * time-interleaved. Y past the end of the frame is for the next one. */
    for (int ts = 0; ts < s->num_qmf_timeslots; ts++) {
        if (!ssch->ctl.aspx_tic_used_in_slot[ts / s->num_ts_in_ats])
            add_hf_slot(ssch, ts, ts);
    }
}

/* Stands in for the A-SPX of a lost frame: no high band but the end of the previous interval, and
 * the values that the next frame is coded relative to stay what they were. */
static void aspx_conceal(AC4DecodeContext *s, SubstreamChannel *ssch)
{
    const int env = ssch->ctl.aspx_num_env_prev - 1, noise = ssch->ctl.aspx_num_noise_prev - 1;
    int len;

    if (env < 0 || noise < 0)
        return;

    aspx_processing(s, ssch);

    for (int ts = 0; ts < ssch->ctl.atsg_sig[0] * s->num_ts_in_ats; ts++)
        add_hf_slot(ssch, ts, s->num_qmf_timeslots + ts);
    memset(ssch->Y, 0, sizeof(ssch->Y));
    memset(ssch->sine_over_fic, 0, sizeof(ssch->sine_over_fic));

    /* the generators run on through the interval of the lost frame as in generate_tones() and
     * generate_noise(), so that a tone keeps its phase */
    len = (ssch->ctl.atsg_sig[ssch->ctl.aspx_num_env] - ssch->ctl.atsg_sig[0]) * s->num_ts_in_ats;
    ssch->sine_idx_last = (ssch->sine_idx_last + len) & 3;
    for (int sb = 0; sb < ssch->ctl.num_sb_aspx; sb++)
        ssch->noise_idx_last[sb] = (ssch->noise_idx_last[sb] + ssch->ctl.num_sb_aspx * (len - 1) + sb + 1) % 512;

    memmove(ssch->qscf_sig_sbg[0], ssch->qscf_sig_sbg[env], sizeof(ssch->qscf_sig_sbg[0]));
    memmove(ssch->qscf_noise_sbg[0], ssch->qscf_noise_sbg[noise], sizeof(ssch->qscf_noise_sbg[0]));
}

/* A-SPX of one channel coded alone (aspx_data_1ch) */
static void aspx_1ch(AC4DecodeContext *s, Substream *ss, int c)
{
    SubstreamChannel *ssch = &ss->ssch[c];

    if (!ssch->ctl.aspx_present) {
        aspx_conceal(s, ssch);
        return;
    }

    aspx_processing(s, ssch);
    get_qsignal_scale_factors(s, ssch, 0);
    get_qnoise_scale_factors(s, ssch, 0);
    mono_deq_signal_factors(s, ssch);
    mono_deq_noise_factors(s, ssch);
    if (ss->ctl.aspx_preflat)
        preflattening(s, ssch);
    get_covariance(s, ssch);
    get_alphas(s, ssch);
    get_chirps(s, ssch);
    create_high_signal(s, ss, ssch);
    estimate_spectral_envelopes(s, ss, ssch);
    map_signoise(s, ssch);
    add_sinusoids(s, ssch);
    generate_tones(s, ssch);
    generate_noise(s, ssch);
    assemble_hf_signal(s, ssch);
}

/* A-SPX of a channel pair coded together (aspx_data_2ch) */
static void aspx_2ch(AC4DecodeContext *s, Substream *ss, int c0, int c1)
{
    SubstreamChannel *a = &ss->ssch[c0], *b = &ss->ssch[c1];

    if (!a->ctl.aspx_present || !b->ctl.aspx_present) {
        aspx_conceal(s, a);
        aspx_conceal(s, b);
        return;
    }

    aspx_processing(s, a);
    aspx_processing(s, b);
    get_qsignal_scale_factors(s, a, 0);
    get_qsignal_scale_factors(s, b, 1);
    get_qnoise_scale_factors(s, a, 0);
    get_qnoise_scale_factors(s, b, 1);
    if (a->ctl.aspx_balance == 0) {
        mono_deq_signal_factors(s, a);
        mono_deq_signal_factors(s, b);
        mono_deq_noise_factors(s, a);
        mono_deq_noise_factors(s, b);
    } else {
        stereo_deq_signoise_factors(s, a, b);
    }
    if (ss->ctl.aspx_preflat) {
        preflattening(s, a);
        preflattening(s, b);
    }
    get_covariance(s, a);
    get_covariance(s, b);
    get_alphas(s, a);
    get_alphas(s, b);
    get_chirps(s, a);
    get_chirps(s, b);
    create_high_signal(s, ss, a);
    create_high_signal(s, ss, b);
    estimate_spectral_envelopes(s, ss, a);
    estimate_spectral_envelopes(s, ss, b);
    map_signoise(s, a);
    map_signoise(s, b);
    add_sinusoids(s, a);
    add_sinusoids(s, b);
    generate_tones(s, a);
    generate_tones(s, b);
    generate_noise(s, a);
    generate_noise(s, b);
    assemble_hf_signal(s, a);
    assemble_hf_signal(s, b);
}

static int mono_aspx_processing(AC4DecodeContext *s, Substream *ss)
{
    if (ss->ctl.codec_mode == CM_ASPX)
        aspx_1ch(s, ss, 0);

    return 0;
}

static int stereo_aspx_processing(AC4DecodeContext *s, Substream *ss)
{
    if (ss->ctl.codec_mode == CM_ASPX)
        aspx_2ch(s, ss, 0, 1);
    else if (ss->ctl.codec_mode == CM_ASPX_ACPL_2)
        aspx_1ch(s, ss, 0);

    return 0;
}

static void m3channel_aspx_processing(AC4DecodeContext *s, Substream *ss)
{
    if (ss->ctl.codec_mode == CM_ASPX) {
        aspx_2ch(s, ss, 0, 1);
        aspx_1ch(s, ss, 2);
    }
}

/* A-SPX of a 5.x element: the channels and pairs that carry A-SPX data (channel_element_5x) */
static int m5channel_aspx_processing(AC4DecodeContext *s, Substream *ss)
{
    switch (ss->ctl.codec_mode) {
    case CM_ASPX:
        aspx_2ch(s, ss, 0, 1);
        aspx_2ch(s, ss, 3, 4);
        aspx_1ch(s, ss, 2);
        break;
    case CM_ASPX_ACPL_2:
        aspx_2ch(s, ss, 0, 1);
        aspx_1ch(s, ss, 2);
        break;
    }

    return 0;
}

/* ---------------------------------------------------------------------------------------------
 * Advanced coupling, A-CPL (ETSI TS 103 190-1 V1.4.1 clause 5.7.7): the surround channels of a
 * 5.x element coded with 5_X_codec_mode ASPX_ACPL_2, rebuilt in the QMF domain
 * from the front channels, a decorrelated copy of them, and the transmitted alpha/beta parameters.
 * (ASPX_ACPL_1, with residual signals, and ASPX_ACPL_3, the 2-channel configuration, are not done.)
 */

/* tables 203 and 205: alpha by quantized value, and the beta table column it selects */
static const float acpl_alpha_fine[33] = {
    -2.000000f, -1.809375f, -1.637500f, -1.484375f, -1.350000f, -1.234375f, -1.137500f, -1.059375f,
    -1.000000f, -0.940625f, -0.862500f, -0.765625f, -0.650000f, -0.515625f, -0.362500f, -0.190625f,
     0.000000f,  0.190625f,  0.362500f,  0.515625f,  0.650000f,  0.765625f,  0.862500f,  0.940625f,
     1.000000f,  1.059375f,  1.137500f,  1.234375f,  1.350000f,  1.484375f,  1.637500f,  1.809375f,
     2.000000f,
};
static const uint8_t acpl_ibeta_fine[33] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 7, 6, 5, 4, 3, 2, 1, 0, 1, 2, 3, 4, 5, 6, 7, 8, 7, 6, 5, 4, 3, 2, 1, 0,
};
static const float acpl_alpha_coarse[17] = {
    -2.000000f, -1.637500f, -1.350000f, -1.137500f, -1.000000f, -0.862500f, -0.650000f, -0.362500f,
     0.000000f,  0.362500f,  0.650000f,  0.862500f,  1.000000f,  1.137500f,  1.350000f,  1.637500f,
     2.000000f,
};
static const uint8_t acpl_ibeta_coarse[17] = {
    0, 1, 2, 3, 4, 3, 2, 1, 0, 1, 2, 3, 4, 3, 2, 1, 0,
};

/* tables 204 and 206: beta by [quantized beta][ibeta] */
static const float acpl_beta_fine[9][9] = {
    { 0.0000000f, 0.0000000f, 0.0000000f, 0.0000000f, 0.0000000f, 0.0000000f, 0.0000000f, 0.0000000f, 0.0000000f },
    { 0.2375000f, 0.2035449f, 0.1729297f, 0.1456543f, 0.1217188f, 0.1011230f, 0.0838672f, 0.0699512f, 0.0593750f },
    { 0.5500000f, 0.4713672f, 0.4004688f, 0.3373047f, 0.2818750f, 0.2341797f, 0.1942188f, 0.1619922f, 0.1375000f },
    { 0.9375000f, 0.8034668f, 0.6826172f, 0.5749512f, 0.4804688f, 0.3991699f, 0.3310547f, 0.2761230f, 0.2343750f },
    { 1.4000000f, 1.1998440f, 1.0193750f, 0.8585938f, 0.7175000f, 0.5960938f, 0.4943750f, 0.4123438f, 0.3500000f },
    { 1.9375000f, 1.6604980f, 1.4107420f, 1.1882319f, 0.9929688f, 0.8249512f, 0.6841797f, 0.5706543f, 0.4843750f },
    { 2.5500000f, 2.1854300f, 1.8567190f, 1.5638670f, 1.3068750f, 1.0857420f, 0.9004688f, 0.7510547f, 0.6375000f },
    { 3.2375000f, 2.7746389f, 2.3573050f, 1.9854980f, 1.6592190f, 1.3784670f, 1.1432420f, 0.9535449f, 0.8093750f },
    { 4.0000000f, 3.4281249f, 2.9124999f, 2.4531250f, 2.0500000f, 1.7031250f, 1.4125000f, 1.1781250f, 1.0000000f },
};
static const float acpl_beta_coarse[5][5] = {
    { 0.0000000f, 0.0000000f, 0.0000000f, 0.0000000f, 0.0000000f },
    { 0.5500000f, 0.4004688f, 0.2818750f, 0.1942188f, 0.1375000f },
    { 1.4000000f, 1.0193750f, 0.7175000f, 0.4943750f, 0.3500000f },
    { 2.5500000f, 1.8567190f, 1.3068750f, 0.9004688f, 0.6375000f },
    { 4.0000000f, 2.9124999f, 2.0500000f, 1.4125000f, 1.0000000f },
};

/* tables 198-201: the decorrelators' all-pass coefficients a[i] by [region][decorrelator] */
static const float acpl_decorr_a_k0[3][8] = {
    { 1.0000f,  0.5306f, -0.4533f, -0.6248f,  0.0424f,  0.4237f,  0.4311f,  0.1688f },
    { 1.0000f, -0.4178f,  0.1082f, -0.2368f, -0.1014f, -0.1052f, -0.3528f,  0.4665f },
    { 1.0000f,  0.4007f,  0.4747f,  0.2611f, -0.1211f, -0.4248f, -0.2989f, -0.1932f },
};
static const float acpl_decorr_a_k1[3][5] = {
    { 1.0000f,  0.5561f, -0.3039f, -0.5024f, -0.1850f },
    { 1.0000f,  0.0425f,  0.3235f, -0.1556f,  0.4958f },
    { 1.0000f, -0.4361f,  0.0345f,  0.5215f, -0.4178f },
};
static const float acpl_decorr_a_k2[3][3] = {
    { 1.0000f,  0.5773f,  0.3321f },
    { 1.0000f,  0.2327f, -0.3901f },
    { 1.0000f, -0.6057f,  0.3804f },
};

#define ACPL_TAPS  7    // of the longest filter, besides the first
#define ACPL_DELAY 12   // the longest one

/* the filters by tap and QMF subband, b of the input and -a of the output */
DECLARE_ALIGNED(32, static float, acpl_decorr_b)[3][ACPL_TAPS + 1][64];
DECLARE_ALIGNED(32, static float, acpl_decorr_c)[3][ACPL_TAPS + 1][64];

static av_cold void acpl_init_static_data(void)
{
    for (int d = 0; d < 3; d++) {
        for (int sb = 0; sb < 64; sb++) {
            const float *a = sb < 7 ? acpl_decorr_a_k0[d] : sb < 23 ? acpl_decorr_a_k1[d] : acpl_decorr_a_k2[d];
            const int len  = sb < 7 ? 7 : sb < 23 ? 4 : 2;

            for (int i = 0; i <= len; i++) {
                acpl_decorr_b[d][i][sb] =  a[len - i];
                acpl_decorr_c[d][i][sb] = -a[i];
            }
        }
    }
}

/* pseudocode 121 and tables 203-206: alpha and beta of each parameter set, per parameter band */
static void acpl_dequantize(Substream *ss, SubstreamChannel *ssch, int num_pset,
                            float alpha[2][16], float beta[2][16])
{
    const int fine = ss->ctl.acpl_quant_mode[0] == 0;
    const int start = ss->ctl.acpl_param_band;
    const int bands = acpl_num_param_bands[ss->ctl.acpl_num_param_bands_id];
    int q[2][2][16] = { { { 0 } } };                    // [alpha, beta][pset][band]

    for (int t = 0; t < 2; t++) {
        const int type = t ? BETA1 : ALPHA1;
        int *prev = ssch->acpl_q_prev[type];

        for (int ps = 0; ps < num_pset; ps++) {
            const int *d = ssch->ctl.acpl_data[type][ps];

            if (ssch->ctl.acpl_diff_type[type][ps] == 0) {  // DIFF_FREQ
                q[t][ps][start] = d[start];
                for (int i = start + 1; i < bands; i++)
                    q[t][ps][i] = q[t][ps][i - 1] + d[i];
            } else {                                    // DIFF_TIME
                for (int i = start; i < bands; i++)
                    q[t][ps][i] = prev[i] + d[i];
            }
            for (int i = start; i < bands; i++)
                prev[i] = q[t][ps][i];
        }
    }

    for (int ps = 0; ps < num_pset; ps++) {
        for (int pb = 0; pb < 16; pb++) {
            if (pb < start || pb >= bands) {
                alpha[ps][pb] = beta[ps][pb] = 0.f;
            } else if (fine) {
                int a = av_clip(q[0][ps][pb], 0, 32), b = av_clip(q[1][ps][pb], 0, 8);
                alpha[ps][pb] = acpl_alpha_fine[a];
                beta[ps][pb]  = acpl_beta_fine[b][acpl_ibeta_fine[a]];
            } else {
                int a = av_clip(q[0][ps][pb], 0, 16), b = av_clip(q[1][ps][pb], 0, 4);
                alpha[ps][pb] = acpl_alpha_coarse[a];
                beta[ps][pb]  = acpl_beta_coarse[b][acpl_ibeta_coarse[a]];
            }
        }
    }
}

/* pseudocodes 6 (A-JCC) and 109 (A-CPL): a parameter's value at QMF time slot ts, from its value
 * at the end of the previous frame and the one or two of this frame */
static float interpolate_param(int num_ts, int steep, int num_pset, const int timeslot[2],
                               float prev, float p0, float p1, int ts)
{
    if (!steep) {
        const int ts_2 = num_ts / 2;

        if (num_pset == 1)
            return prev + (ts + 1) * (p0 - prev) / num_ts;
        if (ts < ts_2)
            return prev + (ts + 1) * (p0 - prev) / ts_2;
        return p0 + (ts - ts_2 + 1) * (p1 - p0) / (num_ts - ts_2);
    }
    if (ts < timeslot[0])
        return prev;
    if (num_pset == 1 || ts < timeslot[1])
        return p0;
    return p1;
}

static float acpl_interpolate(AC4DecodeContext *s, SubstreamChannel *ssch, int num_pset,
                              float param[2][16], const float *prev, int pb, int sb, int ts)
{
    return interpolate_param(s->num_qmf_timeslots, ssch->ctl.acpl_interpolation_type, num_pset,
                             ssch->ctl.acpl_param_timeslot, prev[sb], param[0][pb], param[num_pset - 1][pb], ts);
}

/* pseudocode 111: decorrelator d over the whole frame, x and y as [re/im][ts][sb]; the filter
 * history of the previous frames is kept in st */
static void acpl_decorrelate(AC4DecodeContext *s, SubstreamChannel *st, int d,
                             float (*x)[42][64], float (*y)[42][64])
{
    const int num_ts = s->num_qmf_timeslots;
    LOCAL_ALIGNED_32(float, xb, [ACPL_TAPS + 42 + ACPL_DELAY], [64]);
    LOCAL_ALIGNED_32(float, yb, [ACPL_TAPS + 42], [64]);

    for (int c = 0; c < 2; c++) {
        memcpy(xb, st->acpl_xhist[c], sizeof(st->acpl_xhist[c]));
        memcpy(yb, st->acpl_yhist[c], sizeof(st->acpl_yhist[c]));

        for (int ts = 0; ts < num_ts; ts++) {
            float (*xp)[64] = xb + ACPL_TAPS + ts, (*yp)[64] = yb + ACPL_TAPS + ts;

            memcpy(xp[7],       x[c][ts],      7 * sizeof(**xp));
            memcpy(xp[10] + 7,  x[c][ts] + 7,  (23 - 7)  * sizeof(**xp));
            memcpy(xp[12] + 23, x[c][ts] + 23, (64 - 23) * sizeof(**xp));

            s->fdsp->vector_fmul(yp[0], xp[0], acpl_decorr_b[d][0], 64);
            for (int i = 1; i <= ACPL_TAPS; i++) {
                /* the coefficients of the shorter filters above are 0 */
                const int len = i <= 2 ? 64 : i <= 4 ? 32 : 16;

                s->fdsp->vector_fmul_add(yp[0], xp[-i], acpl_decorr_b[d][i], yp[0], len);
                s->fdsp->vector_fmul_add(yp[0], yp[-i], acpl_decorr_c[d][i], yp[0], len);
            }
        }

        memcpy(y[c], yb + ACPL_TAPS, num_ts * sizeof(*yb));
        memcpy(st->acpl_xhist[c], xb + num_ts, sizeof(st->acpl_xhist[c]));
        memcpy(st->acpl_yhist[c], yb + num_ts, sizeof(st->acpl_yhist[c]));
    }
}

/* pseudocode 112-114: the transient ducker, in place, one time slot at a time */
static void acpl_duck(AC4DecodeContext *s, SubstreamChannel *st, float (*u)[42][64])
{
    const float ALPHA = 0.76592833836465f, ALPHA_SMOOTH = 0.25f, GAMMA = 1.5f, EPSILON = 1.0e-9f;
    LOCAL_ALIGNED_32(float, g, [64]);
    uint8_t band[64];

    for (int sb = 0; sb < 64; sb++)
        band[sb] = sb_to_pb(0, sb);

    for (int ts = 0; ts < s->num_qmf_timeslots; ts++) {
        float energy[15] = { 0 }, gain[15];

        for (int sb = 0; sb < 64; sb++)
            energy[band[sb]] += u[0][ts][sb] * u[0][ts][sb] + u[1][ts][sb] * u[1][ts][sb];

        for (int pb = 0; pb < 15; pb++) {
            float peak = ALPHA * st->acpl_peak_decay[pb] < energy[pb] ? energy[pb] : ALPHA * st->acpl_peak_decay[pb];
            float smooth = (1.f - ALPHA_SMOOTH) * st->acpl_smooth[pb] + ALPHA_SMOOTH * energy[pb];
            float diff = (1.f - ALPHA_SMOOTH) * st->acpl_smooth_peak_diff[pb] + ALPHA_SMOOTH * (peak - energy[pb]);

            gain[pb] = GAMMA * diff > smooth ? smooth / (GAMMA * (diff + EPSILON)) : 1.f;
            st->acpl_peak_decay[pb] = peak;
            st->acpl_smooth[pb] = smooth;
            st->acpl_smooth_peak_diff[pb] = diff;
        }

        for (int sb = 0; sb < 64; sb++)
            g[sb] = gain[band[sb]];
        for (int c = 0; c < 2; c++)
            s->fdsp->vector_fmul(u[c][ts], u[c][ts], g, 64);
    }
}

/* pseudocode 116 and 117 for one module: front channel f and surround channel r, from the
 * parameters (and decorrelator d's state) kept in channel f; nothing is coded for r */
static void acpl_module(AC4DecodeContext *s, Substream *ss, int f, int r, int d,
                        float front_gain, float rear_gain)
{
    SubstreamChannel *front = &ss->ssch[f], *rear = &ss->ssch[r];
    const int num_ts = s->num_qmf_timeslots;
    const int num_pset = front->ctl.acpl_num_param_sets_cod + 1;
    float alpha[2][16], beta[2][16];
    LOCAL_ALIGNED_32(float, x0, [2], [42][64]);
    LOCAL_ALIGNED_32(float, y0, [2], [42][64]);
    LOCAL_ALIGNED_32(float, gain, [4], [64]);
    uint8_t band[64];

    for (int sb = 0; sb < 64; sb++)
        band[sb] = sb_to_pb(ss->ctl.acpl_num_param_bands_id, sb);

    acpl_dequantize(ss, front, num_pset, alpha, beta);

    for (int c = 0; c < 2; c++)
        for (int ts = 0; ts < num_ts; ts++)
            for (int sb = 0; sb < 64; sb++)
                x0[c][ts][sb] = 2.f * front->Q[c][ts][sb];

    acpl_decorrelate(s, front, d, x0, y0);
    acpl_duck(s, front, y0);

    for (int ts = 0; ts < num_ts; ts++) {
        for (int sb = 0; sb < 64; sb++) {
            const float a = acpl_interpolate(s, front, num_pset, alpha, front->acpl_alpha_prev, band[sb], sb, ts);
            const float b = acpl_interpolate(s, front, num_pset, beta, front->acpl_beta_prev, band[sb], sb, ts);

            gain[0][sb] =  0.5f * front_gain * (1.f + a);
            gain[1][sb] =  0.5f * front_gain * b;
            gain[2][sb] =  0.5f * rear_gain  * (1.f - a);
            gain[3][sb] = -0.5f * rear_gain  * b;
        }
        for (int c = 0; c < 2; c++) {
            s->fdsp->vector_fmul(front->Q[c][ts], x0[c][ts], gain[0], 64);
            s->fdsp->vector_fmul_add(front->Q[c][ts], y0[c][ts], gain[1], front->Q[c][ts], 64);
            s->fdsp->vector_fmul(rear->Q[c][ts], x0[c][ts], gain[2], 64);
            s->fdsp->vector_fmul_add(rear->Q[c][ts], y0[c][ts], gain[3], rear->Q[c][ts], 64);
        }
    }

    // pseudocode 110: the last parameter set, per subband, for the next frame's interpolation
    for (int sb = 0; sb < 64; sb++) {
        front->acpl_alpha_prev[sb] = alpha[num_pset - 1][band[sb]];
        front->acpl_beta_prev[sb]  = beta[num_pset - 1][band[sb]];
    }
}

/* clause 5.7.7.6.1: 5_X_codec_mode ASPX_ACPL_2 - L and R give L,Ls and R,Rs */
static void acpl_5x_processing(AC4DecodeContext *s, Substream *ss)
{
    acpl_module(s, ss, 0, 3, 0, 1.f, M_SQRT2); // L -> L, Ls with decorrelator D0
    acpl_module(s, ss, 1, 4, 1, 1.f, M_SQRT2); // R -> R, Rs with decorrelator D1
}

/* TS 103 190-2 pseudocode 2 with ASPX_ACPL_2, b_5fronts = 0: Ls -> Ls, Lb and so on */
static void acpl_immersive_processing(AC4DecodeContext *s, Substream *ss)
{
    static const uint8_t direct[3] = { 0, 1, 2 };

    acpl_module(s, ss, 3, 5, 0, M_SQRT2, M_SQRT2);
    acpl_module(s, ss, 4, 6, 0, M_SQRT2, M_SQRT2);
    acpl_module(s, ss, 7, 9, 1, M_SQRT2, M_SQRT2);
    acpl_module(s, ss, 8, 10, 1, M_SQRT2, M_SQRT2);

    for (int i = 0; i < 3; i++) {
        SubstreamChannel *ssch = &ss->ssch[direct[i]];

        for (int c = 0; c < 2; c++)
            for (int ts = 0; ts < s->num_qmf_timeslots; ts++)
                for (int sb = 0; sb < 64; sb++)
                    ssch->Q[c][ts][sb] *= 2.f;
    }
}

/* ---------------------------------------------------------------------------------------------
 * Companding (TS 103 190-1 clause 5.7.5), QMF domain, before A-SPX, on the time slots of the
 * channel's A-SPX interval. It may reach into the next frame: those slots stay in Q, and the next
 * interval starts after them.
 */
static void companding(AC4DecodeContext *s, Substream *ss, const uint8_t *chans, int nch)
{
    const float alpha = 0.65f, exponent = (1.f - alpha) / alpha, level = 0.9105f;
    const float G = powf(2.f, 1.f / alpha);
    const int num_ts = s->num_qmf_timeslots + s->ts_offset_hfgen;
    float l[5][42], g[5][42];

    for (int c = 0; c < nch; c++) {
        SubstreamChannel *ssch = &ss->ssch[chans[c]];
        const int k = ssch->ctl.sbx;

        for (int ts = 0; ts < num_ts; ts++) {
            l[c][ts] = 0.f;
            for (int sb = 0; sb < k; sb++) {
                const float re = fabsf(ssch->Q[0][ts][sb]), im = fabsf(ssch->Q[1][ts][sb]);

                l[c][ts] += FFMAX(re, im) + 0.5f * FFMIN(re, im);
            }
            l[c][ts] = k > 0 ? level * l[c][ts] / k : 0.f;
            g[c][ts] = powf(l[c][ts], exponent);
        }
    }

    if (ss->ctl.compand_sync) {
        for (int ts = 0; ts < num_ts; ts++) {
            float sum = 0.f;

            for (int c = 0; c < nch; c++)
                sum += g[c][ts];
            for (int c = 0; c < nch; c++)
                g[c][ts] = sum / nch;
        }
    }

    for (int c = 0; c < nch; c++) {
        SubstreamChannel *ssch = &ss->ssch[chans[c]];
        const int on = ss->ctl.compand_on[ss->ctl.compand_sync ? 0 : c];
        const int start = ssch->ctl.atsg_sig[0] * s->num_ts_in_ats;
        const int stop  = ssch->ctl.atsg_sig[ssch->ctl.aspx_num_env] * s->num_ts_in_ats;
        float avg = 0.f;

        if ((!on && !ss->ctl.compand_avg) || stop <= start)
            continue;
        if (!on) {
            for (int ts = start; ts < stop; ts++)
                avg += ss->ctl.compand_sync ? g[c][ts] : l[c][ts];
            avg /= stop - start;
            if (!ss->ctl.compand_sync)
                avg = powf(avg, exponent);
        }
        for (int ts = start; ts < stop; ts++) {
            const float gain = (on ? g[c][ts] : avg) * G;

            for (int sb = 0; sb < ssch->ctl.sbx; sb++) {
                ssch->Q[0][ts][sb] *= gain;
                ssch->Q[1][ts][sb] *= gain;
            }
        }
    }
}

/* ---------------------------------------------------------------------------------------------
 * Advanced joint channel coding, A-JCC (TS 103 190-2 clause 5.6): the 7.X.4 channels rebuilt in
 * the QMF domain from the five core channels (b_5fronts = 0, full decoding).
 */

/* pseudocode 3: quantized values of a parameter set from the Huffman-decoded differences */
static void ajcc_unpack(Substream *ss, int set, int nps, int q[2][15])
{
    const int bands = acpl_num_param_bands[ss->ctl.ajcc_num_param_bands_id];

    for (int ps = 0; ps < nps; ps++) {
        const int *d = ss->ctl.ajcc_data[set][ps];
        int *prev = ss->ajcc_q_prev[set];

        if (ss->ctl.ajcc_diff_type[set][ps] == 0) {         // DIFF_FREQ
            q[ps][0] = d[0];
            for (int i = 1; i < bands; i++)
                q[ps][i] = q[ps][i - 1] + d[i];
        } else {                                        // DIFF_TIME
            for (int i = 0; i < bands; i++)
                q[ps][i] = prev[i] + d[i];
        }
        memcpy(prev, q[ps], sizeof(ss->ajcc_q_prev[set]));
    }
}

/* pseudocode 4 and 5 */
static void ajcc_dequantize(Substream *ss, int set, int nps, float delta, float offset, float out[2][15])
{
    const int bands = acpl_num_param_bands[ss->ctl.ajcc_num_param_bands_id];
    int q[2][15] = { { 0 } };

    ajcc_unpack(ss, set, nps, q);
    for (int ps = 0; ps < nps; ps++)
        for (int i = 0; i < 15; i++)
            out[ps][i] = i < bands ? q[ps][i] * delta - offset : 0.f;
}

static void ajcc_dequantize_ab(Substream *ss, int m, int nps, float alpha[2][15], float beta[2][15])
{
    const int bands = acpl_num_param_bands[ss->ctl.ajcc_num_param_bands_id];
    const int fine = ss->ctl.ajcc_qm_ab == 0;
    int qa[2][15] = { { 0 } }, qb[2][15] = { { 0 } };

    ajcc_unpack(ss, AJCC_ALPHA1 + m, nps, qa);
    ajcc_unpack(ss, AJCC_BETA1 + m, nps, qb);
    for (int ps = 0; ps < nps; ps++) {
        for (int i = 0; i < bands; i++) {
            if (fine) {
                int a = av_clip(qa[ps][i], 0, 32), b = av_clip(qb[ps][i], 0, 8);

                alpha[ps][i] = acpl_alpha_fine[a];
                beta[ps][i]  = acpl_beta_fine[b][acpl_ibeta_fine[a]];
            } else {
                int a = av_clip(qa[ps][i], 0, 16), b = av_clip(qb[ps][i], 0, 4);

                alpha[ps][i] = acpl_alpha_coarse[a];
                beta[ps][i]  = acpl_beta_coarse[b][acpl_ibeta_coarse[a]];
            }
        }
    }
}

static float ajcc_interpolate(AC4DecodeContext *s, Substream *ss, int side, float param[2][15],
                              const float *prev, int pb, int sb, int ts)
{
    const int timeslot[2] = { ss->ctl.ajcc_param_timeslot[side][0], ss->ctl.ajcc_param_timeslot[side][1] };

    return interpolate_param(s->num_qmf_timeslots, ss->ctl.ajcc_interpolation_type[side],
                             ss->ctl.ajcc_nps[side], timeslot, prev[sb], param[0][pb], param[1][pb], ts);
}

/* pseudocode 11, for one side m (0 left, 1 right): z from core channels x0, x1 and decorrelated
 * signals y0, y1, y2 */
static void ajcc_module_2(AC4DecodeContext *s, Substream *ss, int m,
                          float (*x0)[42][64], float (*x1)[42][64],
                          float (*y0)[42][64], float (*y1)[42][64], float (*y2)[42][64],
                          float (*z)[2][42][64])
{
    const int nps = ss->ctl.ajcc_nps[m];
    const int bands_id = ss->ctl.ajcc_num_param_bands_id;
    const float r = M_SQRT1_2;
    float alpha[2][15] = { { 0 } }, beta[2][15] = { { 0 } };
    float dry1[2][15], dry2[2][15], wet1[2][15], wet2[2][15], wet3[2][15];
    float delta = ss->ctl.ajcc_qm_dw ? 0.2f : 0.1f;
    float d[10][2][15] = { { { 0 } } }, w[15][2][15] = { { { 0 } } };

    ajcc_dequantize_ab(ss, m, nps, alpha, beta);
    ajcc_dequantize(ss, AJCC_DRY1 + 2 * m, nps, delta, 0.6f, dry1);
    ajcc_dequantize(ss, AJCC_DRY2 + 2 * m, nps, delta, 0.6f, dry2);
    ajcc_dequantize(ss, AJCC_WET1 + 3 * m, nps, delta, 2.0f, wet1);
    ajcc_dequantize(ss, AJCC_WET2 + 3 * m, nps, delta, 2.0f, wet2);
    ajcc_dequantize(ss, AJCC_WET3 + 3 * m, nps, delta, 2.0f, wet3);

    for (int ps = 0; ps < nps; ps++) {
        for (int pb = 0; pb < 15; pb++) {
            const float a = alpha[ps][pb], b = beta[ps][pb], dr1 = dry1[ps][pb], dr2 = dry2[ps][pb];
            const float w1 = wet1[ps][pb], w2 = wet2[ps][pb], w3 = wet3[ps][pb];

            if (ss->ctl.ajcc_core_mode == 0) {
                d[0][ps][pb] = (1.f + a) / 2.f;
                d[3][ps][pb] = (1.f - a) / 2.f;
                d[6][ps][pb] = dr1;
                d[7][ps][pb] = dr2;
                d[9][ps][pb] = 1.f - dr1 - dr2;
                w[0][ps][pb] = b / 2.f;
                w[3][ps][pb] = -b / 2.f;
                w[6][ps][pb] = (w1 + w3) * r;
                w[7][ps][pb] = -w3 * r;
                w[9][ps][pb] = -w1 * r;
                w[11][ps][pb] = (w3 + w2) * r;
                w[12][ps][pb] = -w2 * r;
                w[14][ps][pb] = -w3 * r;
            } else {
                d[0][ps][pb] = dr1;
                d[1][ps][pb] = dr2;
                d[2][ps][pb] = 1.f - dr1 - dr2;
                d[8][ps][pb] = (1.f + a) / 2.f;
                d[9][ps][pb] = (1.f - a) / 2.f;
                w[0][ps][pb] = (w1 + w3) * r;
                w[1][ps][pb] = -w3 * r;
                w[2][ps][pb] = -w1 * r;
                w[5][ps][pb] = (w3 + w2) * r;
                w[6][ps][pb] = -w2 * r;
                w[7][ps][pb] = -w3 * r;
                w[13][ps][pb] = b / 2.f;
                w[14][ps][pb] = -b / 2.f;
            }
        }
    }

    for (int sb = 0; sb < 64; sb++) {
        const int pb = sb_to_pb(bands_id, sb);

        for (int ts = 0; ts < s->num_qmf_timeslots; ts++) {
            float id[10], iw[15];

            for (int i = 0; i < 10; i++)
                id[i] = ajcc_interpolate(s, ss, m, d[i], ss->ajcc_param_prev[m][i], pb, sb, ts);
            for (int i = 0; i < 15; i++)
                iw[i] = ajcc_interpolate(s, ss, m, w[i], ss->ajcc_param_prev[m][10 + i], pb, sb, ts);

            for (int c = 0; c < 2; c++) {
                const float a = x0[c][ts][sb], b = x1[c][ts][sb];
                const float e = y0[c][ts][sb], f = y1[c][ts][sb], g = y2[c][ts][sb];

                for (int i = 0; i < 5; i++)
                    z[i][c][ts][sb] = id[i] * a + id[5 + i] * b + iw[i] * e + iw[5 + i] * f + iw[10 + i] * g;
            }
        }
    }

    // pseudocode 7: the last parameter set, per subband, for the next frame's interpolation
    for (int sb = 0; sb < 64; sb++) {
        const int pb = sb_to_pb(bands_id, sb);

        for (int i = 0; i < 10; i++)
            ss->ajcc_param_prev[m][i][sb] = d[i][nps - 1][pb];
        for (int i = 0; i < 15; i++)
            ss->ajcc_param_prev[m][10 + i][sb] = w[i][nps - 1][pb];
    }
}

/* pseudocode 9: w1, w2 from x0, x3 and x1, x4 */
static void ajcc_input_pre_modification(AC4DecodeContext *s, Substream *ss)
{
    const int num_ts = s->num_qmf_timeslots;
    float g = 0.f, d = 0.f;

    if (ss->ajcc_core_mode_prev < 0)
        ss->ajcc_core_mode_prev = ss->ctl.ajcc_core_mode;

    if (ss->ctl.ajcc_core_mode == ss->ajcc_core_mode_prev) {
        if (ss->ctl.ajcc_core_mode == 0)
            g = 1.f;
    } else {
        if (ss->ctl.ajcc_core_mode == 0) {
            d = 1.f / num_ts;
        } else {
            g = 1.f;
            d = -1.f / num_ts;
        }
        ss->ajcc_core_mode_prev = ss->ctl.ajcc_core_mode;
    }

    for (int ts = 0; ts < num_ts; ts++) {
        g += d;
        for (int c = 0; c < 2; c++) {
            for (int sb = 0; sb < 64; sb++) {
                ss->ajcc->w[0][c][ts][sb] = g * ss->ajcc->x[3][c][ts][sb] + (1.f - g) * ss->ajcc->x[0][c][ts][sb];
                ss->ajcc->w[1][c][ts][sb] = g * ss->ajcc->x[4][c][ts][sb] + (1.f - g) * ss->ajcc->x[1][c][ts][sb];
            }
        }
    }
}

/* pseudocode 8, b_5fronts = 0: the output channels in ssch[] by speaker index */
static void ajcc_processing(AC4DecodeContext *s, Substream *ss)
{
    /* decorrelator instance: its input, the decorrelator, and the channel that keeps its state */
    const struct { float (*in)[42][64]; int d, state; } dec[6] = {
        { ss->ajcc->x[0], 0, 0 }, { ss->ajcc->w[0], 2, 5 }, { ss->ajcc->x[3], 1, 3 },
        { ss->ajcc->x[1], 0, 1 }, { ss->ajcc->w[1], 2, 6 }, { ss->ajcc->x[4], 1, 4 },
    };
    static const uint8_t out[2][5] = { { 0, 3, 5, 7, 9 }, { 1, 4, 6, 8, 10 } };
    const float scale = 2.f + M_SQRT1_2;
    const int num_ts = s->num_qmf_timeslots;

    for (int i = 0; i < 5; i++)
        for (int c = 0; c < 2; c++)
            for (int ts = 0; ts < num_ts; ts++)
                for (int sb = 0; sb < 64; sb++)
                    ss->ajcc->x[i][c][ts][sb] = scale * ss->ssch[i].Q[c][ts][sb];

    ajcc_input_pre_modification(s, ss);

    for (int i = 0; i < 6; i++) {
        acpl_decorrelate(s, &ss->ssch[dec[i].state], dec[i].d, dec[i].in, ss->ajcc->y[i]);
        acpl_duck(s, &ss->ssch[dec[i].state], ss->ajcc->y[i]);
    }

    for (int m = 0; m < 2; m++) {
        ajcc_module_2(s, ss, m, ss->ajcc->x[m], ss->ajcc->x[3 + m],
                      ss->ajcc->y[3 * m], ss->ajcc->y[3 * m + 1], ss->ajcc->y[3 * m + 2], ss->ajcc->z);

        for (int i = 0; i < 5; i++) {
            SubstreamChannel *ssch = &ss->ssch[out[m][i]];
            const float gain = i ? (float)M_SQRT2 : 1.f;

            for (int c = 0; c < 2; c++)
                for (int ts = 0; ts < num_ts; ts++)
                    for (int sb = 0; sb < 64; sb++)
                        ssch->Q[c][ts][sb] = gain * ss->ajcc->z[i][c][ts][sb];
        }
    }

    for (int c = 0; c < 2; c++)
        for (int ts = 0; ts < num_ts; ts++)
            for (int sb = 0; sb < 64; sb++)
                ss->ssch[2].Q[c][ts][sb] = ss->ajcc->x[2][c][ts][sb];
}

/* the output channel layout of a substream's channel mode */
static uint64_t output_layout(AC4DecodeContext *s, const SubstreamInfo *ssi)
{
    if (ssi->channel_mode == 11 || ssi->channel_mode == 12) {
        uint64_t layout = AV_CH_LAYOUT_5POINT0;

        if (ssi->channel_mode == 12)
            layout |= AV_CH_LOW_FREQUENCY;
        if (s->immersive_output == IMMERSIVE_OUT_7_1 ||
            (s->immersive_output == IMMERSIVE_OUT_TOP && ssi->back_channels_present))
            layout |= AV_CH_BACK_LEFT | AV_CH_BACK_RIGHT;
        if (s->immersive_output == IMMERSIVE_OUT_TOP) {
            if (ssi->top_channels_present == 3)
                layout |= AV_CH_TOP_FRONT_LEFT | AV_CH_TOP_FRONT_RIGHT |
                          AV_CH_TOP_BACK_LEFT | AV_CH_TOP_BACK_RIGHT;
            else if (ssi->top_channels_present)
                layout |= AV_CH_TOP_SIDE_LEFT | AV_CH_TOP_SIDE_RIGHT;
        }
        return layout;
    }
    if (ssi->channel_mode < 0 || ssi->channel_mode >= FF_ARRAY_ELEMS(channel_mode_layouts))
        return 0;
    return channel_mode_layouts[ssi->channel_mode];
}

/* TS 103 190-2 clause 5.10.2.5, tables 38, 40, 41 and 43 with the default custom downmix
 * parameters of table 130 (gain_b, gain_t2b and gain_t2e -3 dB, the others off): top channels into
 * the side channels, and for 5.1 output the back channels too. Channels by speaker index. */
static void immersive_render(AC4DecodeContext *s, Substream *ss, const SubstreamInfo *ssi, float *const *pcm)
{
    /* FL FR FC LFE BL BR SL SR TFL TFR TBL TBR; FFmpeg puts a single top pair (TSL TSR) last too */
    static const uint8_t order[12] = { 0, 1, 2, 11, 5, 6, 3, 4, 7, 8, 9, 10 };
    const int lfe = ssi->channel_mode == 12;
    const int top = s->immersive_output == IMMERSIVE_OUT_TOP;
    const int n = s->frame_len_base;
    const float m3db = 0.70794578f;                         // -3 dB
    int present[12] = { 1, 1, 1, 1, 1 };

    /* Channels that are not in the original content are coded as silence. Table 59: a single pair
     * of top channels (Tsl, Tsr) is carried in Tfl, Tfr (1) or Tbl, Tbr (2). */
    present[5] = present[6]  = ssi->back_channels_present;
    present[7] = present[8]  = ssi->top_channels_present & 1;
    present[9] = present[10] = ssi->top_channels_present >> 1;
    present[11] = lfe;

    for (int ch = 0; ch < 12; ch++) {
        if (!present[ch]) {
            memset(s->render_pcm[ch], 0, n * sizeof(float));
            continue;
        }
        qmf_synthesis(s, &ss->ssch[ch], s->render_pcm[ch]);
    }

    if (!top) {
        for (int side = 0; side < 2; side++) {
            float *ls = s->render_pcm[3 + side], *lb = s->render_pcm[5 + side];
            const float *tf = s->render_pcm[7 + side], *tb = s->render_pcm[9 + side];

            if (s->immersive_output == IMMERSIVE_OUT_5_1 && ssi->back_channels_present)
                for (int i = 0; i < n; i++)
                    ls[i] = m3db * (ls[i] + lb[i]);
            for (int i = 0; i < n; i++)
                ls[i] += m3db * (tf[i] + tb[i]);
        }
    }

    if (!top) {
        present[5] = present[6] = s->immersive_output == IMMERSIVE_OUT_7_1;
        present[7] = present[8] = present[9] = present[10] = 0;
    }
    for (int i = 0, out = 0; i < 12; i++)
        if (present[order[i]])
            memcpy(pcm[out++], s->render_pcm[order[i]], n * sizeof(float));
}

static void decode_channel(AC4DecodeContext *s, int ch, float *pcm)
{
    Substream *ss = &s->substream;
    SubstreamChannel *ssch = &ss->ssch[ch];

    qmf_synthesis(s, ssch, pcm);
}

/* The QMF synthesis of the channels in output order. */
static void render_output(AC4DecodeContext *s, const SubstreamInfo *ssi, float *const *pcm)
{
    /* The decoder keeps the LFE after the main channels (5.1: ssch[5], 7.1: ssch[7]); FFmpeg's
     * layouts want it fourth (FL FR FC LFE ...). out_order[n] is the decoder's channel that
     * becomes output channel n. */
    static const uint8_t order_5_1[6] = { 0, 1, 2, 5, 3, 4 };
    static const uint8_t order_7_1[8] = { 0, 1, 2, 7, 3, 4, 5, 6 };
    const uint8_t *out_order = NULL;

    if (ssi->channel_mode == 11 || ssi->channel_mode == 12) {
        immersive_render(s, &s->substream, ssi, pcm);
        return;
    }
    if (ssi->channel_mode == 4)
        out_order = order_5_1;
    else if (ssi->channel_mode == 6)
        out_order = order_7_1;

    for (int ch = 0; ch < s->avctx->ch_layout.nb_channels; ch++)
        decode_channel(s, out_order ? out_order[ch] : ch, pcm[ch]);
}

/* Store the control data of this frame and get that of the frame whose signal is in the QMF buffers
 * now (TS 103 190-1 clauses 5.6 and 5.7.2). */
static void delay_control(AC4DecodeContext *s)
{
    DelayedControl *d = &s->control[s->control_pos];
    Substream *ss = &s->substream;

    FFSWAP(SubstreamControl, d->ss, ss->ctl);
    for (int ch = 0; ch < ss->nb_ssch; ch++)
        FFSWAP(ChannelControl, d->ch[ch], ss->ssch[ch].ctl);
}

static void copy_control(Substream *ss, const DelayedControl *d)
{
    ss->ctl = d->ss;
    for (int ch = 0; ch < ss->nb_ssch; ch++)
        ss->ssch[ch].ctl = d->ch[ch];
}

/* back to the control data of this frame: the next one is coded relative to it */
static void restore_control(AC4DecodeContext *s)
{
    copy_control(&s->substream, &s->control[s->control_pos]);
    s->control_pos = (s->control_pos + 1) % s->control_delay;
}

/* the tools of the QMF domain: companding, A-SPX and advanced coupling */
static void qmf_processing(AC4DecodeContext *s, Substream *ss)
{
    /* table 212 */
    static const uint8_t compand_chans[5] = { 0, 1, 2, 3, 4 };
    const int mode = ss->ctl.channel_mode;

    if (mode == 11 || mode == 12) {
        const int ajcc = ss->ctl.immersive_codec_mode == ICM_ASPX_AJCC;

        if (ajcc)
            companding(s, ss, compand_chans, 5);
        aspx_2ch(s, ss, 0, 1);
        aspx_2ch(s, ss, 3, 4);
        if (!ajcc)
            aspx_2ch(s, ss, 7, 8);
        aspx_1ch(s, ss, 2);
        if (ajcc)
            ajcc_processing(s, ss);
        else
            acpl_immersive_processing(s, ss);
        return;
    }

    if (ss->ctl.codec_mode == CM_SIMPLE)
        return;

    // (A-SPX first: the A-CPL tool works on its output - TS 103 190-1 5.7.7.1)
    switch (mode) {
    case 0:
        companding(s, ss, compand_chans, 1);
        mono_aspx_processing(s, ss);
        break;
    case 1:
        companding(s, ss, compand_chans, ss->ctl.codec_mode == CM_ASPX ? 2 : 1);
        stereo_aspx_processing(s, ss);
        if (ss->ctl.codec_mode == CM_ASPX_ACPL_2)
            acpl_module(s, ss, 0, 1, 0, 1.f, 1.f);   // clause 5.7.7.5
        break;
    case 2:
        companding(s, ss, compand_chans, 3);
        m3channel_aspx_processing(s, ss);
        break;
    case 3:
    case 4:
        companding(s, ss, compand_chans, ss->ctl.codec_mode == CM_ASPX ? 5 : 3);
        m5channel_aspx_processing(s, ss);
        if (ss->ctl.codec_mode == CM_ASPX_ACPL_2)
            acpl_5x_processing(s, ss);
        break;
    }
}

/* Put a silent frame in place of one that was lost: the signal before the gap fades out, and the
 * signal, the delayed control data and the filters stay aligned with each other. It is rendered
 * only if pcm is set: at the end of the stream, and into the sample rate converter. */
static void conceal_frame(AC4DecodeContext *s, const SubstreamInfo *ssi, float *const *pcm)
{
    Substream *ss = &s->substream;

    /* A-CPL and A-JCC: no change */
    memset(ss->ctl.ajcc_data, 0, sizeof(ss->ctl.ajcc_data));
    memset(ss->ctl.ajcc_diff_type, 1, sizeof(ss->ctl.ajcc_diff_type));

    for (int ch = 0; ch < ss->nb_ssch; ch++) {
        SubstreamChannel *ssch = &ss->ssch[ch];
        ChannelControl *ctl = &ssch->ctl;

        memset(ctl->acpl_data, 0, sizeof(ctl->acpl_data));
        for (int i = 0; i < FF_ARRAY_ELEMS(ctl->acpl_diff_type); i++)
            ctl->acpl_diff_type[i][0] = ctl->acpl_diff_type[i][1] = 1;

        /* one A-SPX interval, from the end of the last one to the end of the frame */
        ctl->aspx_present = 0;
        if (ctl->aspx_num_env && ctl->aspx_num_noise) {
            ctl->aspx_num_env_prev   = ctl->aspx_num_env;
            ctl->aspx_num_noise_prev = ctl->aspx_num_noise;
            ctl->aspx_num_env        = 1;
            ctl->aspx_num_noise      = 1;
            ctl->aspx_tsg_ptr        = -1;
            ctl->atsg_sig[0]         = FFMAX(ctl->previous_stop_pos - s->num_aspx_timeslots, 0);
            ctl->atsg_sig[1]         = s->num_aspx_timeslots;
            ctl->previous_stop_pos   = s->num_aspx_timeslots;
        }

        silent_synthesis(s, ssch);
        qmf_analysis(s, ssch);
    }

    delay_control(s);
    qmf_processing(s, ss);
    restore_control(s);

    if (pcm) {
        render_output(s, ssi, pcm);
        return;
    }
    for (int ch = 0; ch < ss->nb_ssch; ch++)
        qmf_synthesis(s, &ss->ssch[ch], s->render_pcm[0]);
}

static const SubstreamInfo *presentation_substream(const AC4DecodeContext *s, const PresentationInfo *p)
{
    return s->version >= 2 ? &s->ssgroup[p->group_index].ssinfo : &p->ssinfo;
}

/* Whether a single substream of this frame holds the presentation, in a channel mode that is
 * implemented: not music and effects with separate dialogue or other groups to mix, nor audio frames
 * in several substreams (frame_rate_factor) or spread over several frames (frame_rate_fraction). */
static int presentation_supported(const AC4DecodeContext *s, const PresentationInfo *p)
{
    const SubstreamInfo *ssi;

    if (p->presentation_version > 2)
        return 0;       // not for decoders of this version of the specification
    if (p->frame_rate_factor > 1 || p->frame_rate_fraction > 1)
        return 0;
    if (s->version >= 2 && (!p->n_substream_groups ||
                            s->ssgroup[p->group_index].n_lf_substreams > 1))
        return 0;
    if (s->version >= 2 && !p->single_substream && p->presentation_config == 5)
        return 0;       // main and HSF extension in version 0, any groups in version 2
    if (!p->single_substream && (p->presentation_config == 0 || p->presentation_config == 3 ||
                                 p->presentation_config > 5))
        return 0;

    ssi = presentation_substream(s, p);
    if (ssi->substream_index < 0 || (s->nb_substreams > 1 && ssi->substream_index >= s->nb_substreams))
        return 0;       // in another stream
    return (ssi->channel_mode >= 0 && ssi->channel_mode <= 4) ||
           ssi->channel_mode == 11 || ssi->channel_mode == 12;
}

static int find_presentation(const AC4DecodeContext *s, int id)
{
    for (int i = 0; i < s->nb_presentations; i++)
        if (s->pinfo[i].enable_presentation && s->pinfo[i].presentation_id == id)
            return i;
    return -1;
}

/* Whether the audio of the presentation goes on from the last frame. Its substream_index only locates
 * it in this frame, and can change; the presentation_id tells which of the last presentations it is. */
static int same_audio(const AC4DecodeContext *s, const PresentationInfo *p)
{
    const int id = p->presentation_id;
    int nb = 0, nb_last = 0, last = -1;

    if (id < 0 && s->nb_presentations == 1 &&
        s->nb_last_presentations == 1 && s->last_presentation[0].id < 0)
        return 1;       // the only one, then and now
    for (int i = 0; i < s->nb_presentations; i++)
        nb += s->pinfo[i].enable_presentation && s->pinfo[i].presentation_id == id;
    for (int i = 0; i < s->nb_last_presentations; i++) {
        if (s->last_presentation[i].id == id) {
            last = s->last_presentation[i].substream_index;
            nb_last++;
        }
    }
    if (id < 0 || nb != 1 || nb_last != 1)
        last = presentation_substream(s, p)->substream_index;
    return last == s->substream_index;
}

static void store_presentations(AC4DecodeContext *s)
{
    s->nb_last_presentations = 0;
    for (int i = 0; i < s->nb_presentations; i++) {
        const PresentationInfo *p = &s->pinfo[i];

        if (!p->enable_presentation || !presentation_supported(s, p))
            continue;
        s->last_presentation[s->nb_last_presentations].id = p->presentation_id;
        s->last_presentation[s->nb_last_presentations++].substream_index =
            presentation_substream(s, p)->substream_index;
    }
}

/* The presentation with the requested presentation_id, or the first one that can be decoded if
 * none was requested. Presentations are found again by their presentation_id, as their order and
 * number can change (TS 103 190-2 4.8.2); only a table of contents without any is indexed. */
static int select_presentation(AC4DecodeContext *s, PresentationInfo **presentation)
{
    const int target = s->target_presentation;
    int i, have_ids = 0;

    if (!s->nb_presentations) {
        av_log(s->avctx, AV_LOG_ERROR, "no presentation\n");
        return AVERROR_INVALIDDATA;
    }
    for (i = 0; i < s->nb_presentations; i++)
        have_ids |= s->pinfo[i].presentation_id >= 0;

    if (target >= 0) {
        i = have_ids ? find_presentation(s, target) : target;
        if (i < 0 || i >= s->nb_presentations || !s->pinfo[i].enable_presentation) {
            av_log(s->avctx, AV_LOG_ERROR, "presentation %d is not in this frame\n", target);
            return AVERROR(EINVAL);
        }
        if (!presentation_supported(s, &s->pinfo[i])) {
            avpriv_request_sample(s->avctx, "this type of presentation");
            return AVERROR_PATCHWELCOME;
        }
        *presentation = &s->pinfo[i];
        return 0;
    }

    /* the one decoded so far, as long as it is there */
    if (s->selected_id >= 0 && (i = find_presentation(s, s->selected_id)) >= 0 &&
        presentation_supported(s, &s->pinfo[i])) {
        *presentation = &s->pinfo[i];
        return 0;
    }
    for (i = 0; i < s->nb_presentations; i++) {
        if (s->pinfo[i].enable_presentation && presentation_supported(s, &s->pinfo[i])) {
            *presentation = &s->pinfo[i];
            s->selected_id = s->pinfo[i].presentation_id;
            return 0;
        }
    }

    avpriv_request_sample(s->avctx, "this type of presentation");
    return AVERROR_PATCHWELCOME;
}

/* A windowed sinc (Kaiser, beta 9) with a cutoff at 97 % of the lower Nyquist frequency, for
 * RS_PHASES + 1 fractional positions between two input samples, each with a gain of 1. */
static void resampler_init(AC4DecodeContext *s, float cutoff)
{
    const double i0_beta = av_bessel_i0(9.0);

    for (int ph = 0; ph <= RS_PHASES; ph++) {
        double sum = 0, h[RS_TAPS];

        for (int j = 0; j < RS_TAPS; j++) {
            const double d = j - (RS_TAPS / 2 - 1) - (double)ph / RS_PHASES;
            const double w = fabs(d) >= RS_TAPS / 2 ? 0 :
                             av_bessel_i0(9.0 * sqrt(1 - 4 * d * d / (RS_TAPS * RS_TAPS))) / i0_beta;
            const double x = M_PI * cutoff * d;

            h[j] = w * (d == 0 ? 1 : sin(x) / x);
            sum += h[j];
        }
        for (int j = 0; j < RS_TAPS; j++)
            s->rs_filter[ph][j] = h[j] / sum;
    }
    s->rs_cutoff = cutoff;
}

/* The samples output for a frame, from the phase of the sample rate converter */
static int output_samples(const AC4DecodeContext *s, int phase)
{
    if (!s->rs_out5)
        return s->frame_len_base;
    return (phase + 1) * s->rs_out5 / 5 - phase * s->rs_out5 / 5;
}

/* The same for a frame rate, also before the decoder is set up for it */
static int frame_samples(int frame_rate_index, int phase)
{
    const AVRational ratio = resampling_ratios[frame_rate_index];
    const int out5 = av_rescale(5 * frame_len_base_48khz[frame_rate_index], ratio.num, ratio.den);

    return (phase + 1) * out5 / 5 - phase * out5 / 5;
}

/* The phase t of the resampler in a sequence of five frames, locked to the sequence counter
 * (TS 103 190-2 5.11), from that of the frame before, or -1 */
static int next_phase(int sequence_counter, int phase)
{
    if (sequence_counter)
        return sequence_counter % 5;
    return phase < 0 ? 0 : (phase + 1) % 5;
}

/* Sets the phase for this frame, and returns the number of samples output for it. */
static int resampler_samples(AC4DecodeContext *s)
{
    s->rs_phase = next_phase(s->sequence_counter, s->rs_phase);
    return output_samples(s, s->rs_phase);
}

/* Output sample k of the five frames, counted from 1, lies at input sample 5 * n * k / rs_out5 from
 * their start; this frame outputs those after its first input sample up to its last, delayed by
 * half the filter length. */
static void resampler_positions(AC4DecodeContext *s, int nb_samples)
{
    const int n = s->frame_len_base, t = s->rs_phase, out5 = s->rs_out5;
    const int step = 5 * n / out5, step_rem = 5 * n % out5;
    const int64_t pos = 5LL * n * ((int64_t)t * out5 / 5 + 1) - ((int64_t)t * n + RS_TAPS / 2) * out5;
    int ip  = pos >= 0 ? pos / out5 : -((-pos + out5 - 1) / out5);     // input sample before it
    int rem = pos - (int64_t)ip * out5;                                 // and the fraction, of out5

    for (int i = 0; i < nb_samples; i++) {
        s->rs_pos[i]       = RS_TAPS + ip - (RS_TAPS / 2 - 1);
        s->rs_pos_phase[i] = (rem * RS_PHASES + out5 / 2) / out5;

        ip  += step;
        rem += step_rem;
        if (rem >= out5) {
            rem -= out5;
            ip++;
        }
    }
}

static void resample(AC4DecodeContext *s, float *in, float *out, int nb_samples)
{
    const int n = s->frame_len_base;
    const int key[4] = { n, s->rs_out5, s->rs_phase, nb_samples };
    LOCAL_ALIGNED_32(float, x, [8], [RS_TAPS + 2048 + 8]);

    av_assert1(nb_samples <= FF_ARRAY_ELEMS(s->rs_pos));
    if (memcmp(key, s->rs_pos_key, sizeof(key))) {
        resampler_positions(s, nb_samples);
        memcpy(s->rs_pos_key, key, sizeof(key));
    }

    /* scalarproduct_float() needs aligned input: one copy for each position of it to a multiple of 8 */
    for (int k = 0; k < 8; k++)
        memcpy(x[k], in + k, (RS_TAPS + n + 1 - k) * sizeof(*in));
    for (int i = 0; i < nb_samples; i++) {
        const int o = s->rs_pos[i];

        out[i] = s->fdsp->scalarproduct_float(x[o & 7] + (o & ~7), s->rs_filter[s->rs_pos_phase[i]], RS_TAPS);
    }
    memcpy(in, in + n, RS_TAPS * sizeof(*in));
}

/* Samples from the input of the decoder to its output, at the output rate: half a frame in the
 * transform (TS 103 190-1 5.5), the frame alignment delay (5.6), the A-SPX look-ahead in the QMF
 * domain (5.7.6), the QMF analysis and synthesis filter banks (5.7.3, 5.7.4), and the delay of the
 * sample rate converter, less the output sample by which it is ahead (see resample()).
 * A change between 29.97 and 30 fps, or another such pair, keeps the state of the decoder, but the
 * same delay is then up to two samples longer or shorter at the output rate. The timestamps, the
 * cuts and the drain all go on with the latency from the last restart, so that they stay in line
 * with each other and with the number of samples output. */
static int decoder_latency(const AC4DecodeContext *s)
{
    const int d = s->frame_len_base / 2 + s->pcm_delay + 64 * s->ts_offset_hfgen + 577;

    if (!s->rs_out5)
        return d;
    return av_rescale(d + RS_TAPS / 2, s->rs_out5, 5 * s->frame_len_base) - 1;
}

/* The time of the output this many samples after the start of the next frame */
static int64_t output_pts(const AC4DecodeContext *s, int64_t samples)
{
    const AVCodecContext *avctx = s->avctx;
    int64_t diff;

    if (s->anchor_pts == AV_NOPTS_VALUE || !avctx->pkt_timebase.num)
        return AV_NOPTS_VALUE;
    diff = av_rescale_q(s->anchor_samples + samples, (AVRational){ 1, avctx->sample_rate },
                        avctx->pkt_timebase);
    return diff == AV_NOPTS_VALUE ? AV_NOPTS_VALUE : av_sat_add64(s->anchor_pts, diff);
}

static void add_cut(AC4DecodeContext *s, int64_t start, int64_t end, int skip, int reason)
{
    start = FFMAX(start, 0);
    if (end <= start)
        return;
    for (int i = 0; i < s->nb_cuts; i++) {
        AC4Cut *cut = &s->cut[i];

        if (cut->skip == skip && cut->reason == reason && start <= cut->end && end >= cut->start) {
            cut->start = FFMIN(cut->start, start);
            cut->end   = FFMAX(cut->end, end);
            return;
        }
    }
    if (s->nb_cuts == MAX_CUTS) {
        av_log(s->avctx, AV_LOG_WARNING, "too many samples to discard, ignoring some\n");
        return;
    }
    s->cut[s->nb_cuts++] = (AC4Cut){ start, end, skip, reason };
}

/* Take the parts of the cuts in the next n samples, in order and without overlaps, and make the
 * cuts count from the sample after them. Returns how many parts there are. */
static int take_cuts(AC4DecodeContext *s, int n, AC4Cut *part)
{
    int64_t pos = 0;
    int nb = 0, i, j;

    for (i = 1; i < s->nb_cuts; i++)
        for (j = i; j > 0 && s->cut[j].start < s->cut[j - 1].start; j--)
            FFSWAP(AC4Cut, s->cut[j], s->cut[j - 1]);
    for (i = j = 0; i < s->nb_cuts; i++) {
        AC4Cut cut = s->cut[i];
        const int64_t start = FFMAX(cut.start, pos), end = FFMIN(cut.end, n);

        if (start < end) {
            part[nb++] = (AC4Cut){ start, end, cut.skip, cut.reason };
            pos = end;
        }
        if (cut.end > n) {
            cut.start = FFMAX(cut.start - n, 0);
            cut.end  -= n;
            s->cut[j++] = cut;
        }
    }
    s->nb_cuts = j;
    return nb;
}

/* Get the buffer of a frame. Its samples are not those of the last packet, whose skip, padding
 * and discard flag are in the cuts. */
static int get_output_buffer(AVCodecContext *avctx, AVFrame *frame)
{
    int ret = ff_get_buffer(avctx, frame, 0);

    if (ret < 0)
        return ret;
    frame->flags &= ~AV_FRAME_FLAG_DISCARD;
    av_frame_remove_side_data(frame, AV_FRAME_DATA_SKIP_SAMPLES);
    if (avctx->flags2 & AV_CODEC_FLAG2_SKIP_MANUAL) {
        /* for finish_output(), which can't fail: the samples are out of the decoder by then */
        AVFrameSideData *side = av_frame_new_side_data(frame, AV_FRAME_DATA_SKIP_SAMPLES, 10);

        if (!side)
            return AVERROR(ENOMEM);
        memset(side->data, 0, side->size);
    }
    return 0;
}

/* Leave the cuts out of the frame, and set its timing. The timestamp is that of the first sample
 * left. A cut inside the frame joins the samples before and after it, so these are early by its
 * length. With AV_CODEC_FLAG2_SKIP_MANUAL, the samples stay, and the cuts at the start and the end
 * are exported as skip and padding; those inside can't be, and stay in. */
static void finish_output(AVCodecContext *avctx, AVFrame *frame)
{
    AC4DecodeContext *s = avctx->priv_data;
    const int n = frame->nb_samples;
    AC4Cut part[MAX_CUTS];
    const int nb = take_cuts(s, n, part);
    int first = 0, last = nb, lead = 0, trail = n, dst = 0, src = 0;

    /* the parts before first are at the start of the frame, up to lead, and those from last on at
     * its end, from trail on */
    while (first < nb && part[first].start == lead)
        lead = part[first++].end;
    while (last > 0 && part[last - 1].end == trail)
        trail = part[--last].start;

    if (avctx->flags2 & AV_CODEC_FLAG2_SKIP_MANUAL) {
        AVFrameSideData *side = av_frame_get_side_data(frame, AV_FRAME_DATA_SKIP_SAMPLES);

        if (lead == n) {                // all of it: the part after the skips is padding
            for (first = lead = 0; first < nb && part[first].skip; first++)
                lead = part[first].end;
            last  = first;
            trail = lead;
        }
        if (lead || trail < n) {
            AV_WL32(side->data, lead);
            AV_WL32(side->data + 4, n - trail);
            for (int i = 0; i < first; i++)
                side->data[8] = FFMAX(side->data[8], part[i].reason);
            for (int i = last; i < nb; i++)
                side->data[9] = FFMAX(side->data[9], part[i].reason);
        } else {
            av_frame_remove_side_data(frame, AV_FRAME_DATA_SKIP_SAMPLES);
        }
        lead = 0;
    } else if (nb) {
        for (int i = 0; i <= nb; i++) {
            const int len = (i < nb ? part[i].start : n) - src;

            if (dst != src && len)
                for (int ch = 0; ch < avctx->ch_layout.nb_channels; ch++)
                    memmove((float *)frame->extended_data[ch] + dst,
                            (float *)frame->extended_data[ch] + src, len * sizeof(float));
            dst += len;
            if (i < nb)
                src = part[i].end;
        }
        frame->nb_samples = dst;
    }

    if (avctx->pkt_timebase.num) {
        const int64_t duration = av_rescale_q(frame->nb_samples, (AVRational){ 1, avctx->sample_rate },
                                              avctx->pkt_timebase);

        frame->pts      = output_pts(s, lead);
        frame->duration = duration == AV_NOPTS_VALUE ? 0 : duration;
    }
    s->anchor_samples += n;
}

/* Find the sync frame (TS 103 190-1 annex G) at the start of data. Returns its size and sets
 * start to the offset of its raw frame, or returns 0 if there is none. */
static int find_sync_frame(const uint8_t *data, int size, int *start)
{
    int header, frame_size;

    *start = 0;
    if (size < 8)
        return 0;
    header = AV_RB16(data);
    if (header != 0xAC40 && header != 0xAC41)
        return 0;
    frame_size = AV_RB16(data + 2);
    *start = 4;
    if (frame_size == 0xFFFF) {
        frame_size = AV_RB24(data + 4);
        *start = 7;
    }
    if (!frame_size)
        return AVERROR_INVALIDDATA;
    frame_size += *start + (header == 0xAC41 ? 2 : 0);      // crc_word
    return frame_size > size ? AVERROR_INVALIDDATA : frame_size;
}

/* The samples of the frames missing between two of a packet, which the decoder conceals at the frame
 * rate of the one before them */
static int gap_samples(int counter_prev, int counter, int iframe_global, int frame_rate_index)
{
    const int lost = !counter && iframe_global ? 0 : lost_frames(counter_prev, counter);
    int samples = 0;

    if (lost <= MAX_CONCEALED_FRAMES)
        for (int i = 0; i < lost; i++)
            samples += frame_samples(frame_rate_index, ((counter_prev + i) % 1020 + 1) % 5);
    return samples;
}

/* The samples output for the sync frames in data, which follow the current frame in its packet */
static int64_t following_samples(const AC4DecodeContext *s, const uint8_t *data, int size)
{
    int counter_prev = s->sequence_counter, rate_prev = s->frame_rate_index;
    int phase = s->rs_phase, start, ret;
    int64_t samples = 0;

    while ((ret = find_sync_frame(data, size, &start)) > 0) {
        GetBitContext gb;
        int counter, frame_rate_index;

        if (init_get_bits8(&gb, data + start, ret - start) < 0 || ret - start < 8)
            break;
        if (get_bits(&gb, 2) == 3)
            variable_bits(&gb, 2);
        counter = get_bits(&gb, 10);
        if (get_bits1(&gb) && get_bits(&gb, 3))
            skip_bits(&gb, 2);
        skip_bits1(&gb);        // fs_index
        frame_rate_index = get_bits(&gb, 4);
        if (!frame_len_base_48khz[frame_rate_index])
            break;

        phase    = next_phase(counter, phase);
        samples += gap_samples(counter_prev, counter, get_bits1(&gb), rate_prev) +
                   frame_samples(frame_rate_index, phase);
        counter_prev = counter;
        rate_prev    = frame_rate_index;
        data += ret;
        size -= ret;
    }
    return samples;
}

/* Get what to skip from the start of a new packet. What is left of the skip of the packet before
 * goes on in this one if none of that packet was decoded. */
static void update_packet_skip(AC4DecodeContext *s, const AVPacket *avpkt)
{
    size_t size;
    const uint8_t *side = av_packet_get_side_data(avpkt, AV_PKT_DATA_SKIP_SAMPLES, &size);

    if (side && size >= 10 && AV_RL32(side)) {
        s->packet_skip        = AV_RL32(side);
        s->packet_skip_reason = side[8];
    } else if (s->packet_scheduled) {
        s->packet_skip = 0;
    } else {
        s->packet_skip = FFMAX(s->packet_skip - s->packet_samples, 0);
    }
}

/* Schedule what to leave out of the output of a packet, before the output of the current frame, the
 * first one decoded or the first after a restart; it is followed by others from consumed on. The
 * output starts with the samples from before that frame, as many as the latency of the decoder. */
static void schedule_cuts(AC4DecodeContext *s, const AVPacket *avpkt, int nb_samples, int consumed)
{
    const int64_t latency = s->latency;
    const int64_t skip = FFMAX(s->packet_skip - s->packet_samples, 0);
    const int skip_reason = s->packet_skip_reason;
    const uint8_t *side;
    int64_t padding = 0, total = nb_samples;
    int padding_reason = 0;
    size_t size;

    side = av_packet_get_side_data(avpkt, AV_PKT_DATA_SKIP_SAMPLES, &size);
    if (side && size >= 10) {
        padding        = AV_RL32(side + 4);
        padding_reason = side[9];
    }

    if (padding || avpkt->flags & AV_PKT_FLAG_DISCARD)
        total += following_samples(s, avpkt->data + consumed, avpkt->size - consumed);

    if (s->skip_latency) {
        /* the output starts with the latency of the decoder; leave it out, and output its
         * length at the end of the stream */
        s->avctx->internal->skip_samples = 0;
        s->drain_samples = latency;
        s->skip_latency  = 0;
        add_cut(s, 0, latency + skip, 1, skip_reason);
    } else if (skip) {
        add_cut(s, latency, latency + skip, 1, skip_reason);
    }
    if (avpkt->flags & AV_PKT_FLAG_DISCARD)
        add_cut(s, latency, latency + total, 0, 0);
    if (padding)
        add_cut(s, latency + total - padding, latency + total, 0, padding_reason);
    s->packet_scheduled = 1;
}

/* A lost frame has no output. What would have been left out of it is left out with it, and the
 * time goes on. */
static void skip_lost_output(AC4DecodeContext *s, int sequence_counter)
{
    /* the next frame sets the phase of the sample rate converter again */
    const int n = output_samples(s, sequence_counter % 5);
    AC4Cut part[MAX_CUTS];

    take_cuts(s, n, part);
    s->anchor_samples += n;
}

/* At the end of the stream, or before a restart for other audio, output what is still in the decoder:
 * as many samples as its latency, after the last frame, from frames of silence. */
static int drain_frame(AVCodecContext *avctx, AVFrame *frame, int *got_frame_ptr)
{
    AC4DecodeContext *s = avctx->priv_data;
    const SubstreamInfo ssi = {
        .channel_mode          = s->channel_mode,
        .back_channels_present = s->back_channels_present,
        .top_channels_present  = s->top_channels_present,
    };
    float *pcm[12];
    int ret;

    if (!s->have_iframe)
        return 0;

    /* a frame that is cut out entirely would end the drain: go on to the next one */
    while (s->drain_samples > 0) {
        const int sequence_counter = s->sequence_counter, rs_phase = s->rs_phase;

        s->sequence_counter = 0;    // the next frame for the phase of the sample rate converter
        frame->nb_samples = s->rs_out5 ? resampler_samples(s) : s->frame_len_base;
        if ((ret = get_output_buffer(avctx, frame)) < 0) {
            /* nothing was taken out of the decoder: the caller can try again */
            s->sequence_counter = sequence_counter;
            s->rs_phase = rs_phase;
            return ret;
        }
        for (int ch = 0; ch < avctx->ch_layout.nb_channels; ch++)
            pcm[ch] = s->rs_out5 ? s->rs_in[ch] + RS_TAPS : (float *)frame->extended_data[ch];

        conceal_frame(s, &ssi, pcm);
        if (s->rs_out5)
            for (int ch = 0; ch < avctx->ch_layout.nb_channels; ch++)
                resample(s, s->rs_in[ch], (float *)frame->extended_data[ch], frame->nb_samples);

        frame->nb_samples = FFMIN(frame->nb_samples, s->drain_samples);
        s->drain_samples -= frame->nb_samples;

        frame->pts = AV_NOPTS_VALUE;    // not that of the last packet
        finish_output(avctx, frame);
        if (frame->nb_samples) {
            *got_frame_ptr = 1;
            return 0;
        }
        av_frame_unref(frame);
    }
    return 0;
}

static int ac4_decode_frame(AVCodecContext *avctx, AVFrame *frame,
                            int *got_frame_ptr, AVPacket *avpkt)
{
    AC4DecodeContext *s = avctx->priv_data;
    GetBitContext *gb = &s->gbc;
    const int fs_index = s->fs_index, frame_rate_index = s->frame_rate_index;
    const int frame_len_base_idx = s->frame_len_base_idx, pcm_delay = s->pcm_delay;
    const int selected_id = s->selected_id, sample_rate = avctx->sample_rate;
    const uint64_t layout = avctx->ch_layout.u.mask;
    int ret, index, offset, size, lost, iframe, restart, start_offset, nb_samples;
    int rs_phase, rs_out5, changed, parsed = 0, drain = 0;
    int packet_phase, packet_counter, packet_rate_index;
    int64_t packet_samples;
    float rs_cutoff;
    int end = avpkt->size, consumed = avpkt->size;
    const SubstreamInfo *ssinfo;
    PresentationInfo *p;
    AC4DecodeContext *saved = NULL;
    float *pcm[12];

    if (!avpkt->size)
        return drain_frame(avctx, frame, got_frame_ptr);
    if (avpkt->data != s->next_sync_frame) {
        update_packet_skip(s, avpkt);
        s->packet_pts       = avpkt->pts;
        s->packet_samples   = 0;
        s->packet_phase     = s->rs_phase;
        s->packet_counter   = 0;
        s->packet_scheduled = 0;
    }
    s->next_sync_frame = NULL;
    if (s->draining) {
        ret = drain_frame(avctx, frame, got_frame_ptr);
        if (ret < 0)
            return ret;
        if (*got_frame_ptr) {
            s->next_sync_frame = avpkt->data;
            return 0;
        }
        s->draining = 0;
        reset_substream(s);
        s->channel_mode = -1;
    }
    if (avpkt->size < 8) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid packet size: %d\n", avpkt->size);
        return AVERROR_INVALIDDATA;
    }

    /* parse the raw frame of a sync frame only, and return the size of the sync frame so that a
     * packet holding several gets decoded one after the other */
    ret = find_sync_frame(avpkt->data, avpkt->size, &start_offset);
    if (ret < 0) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid sync frame size\n");
        return ret;
    }
    if (ret) {
        const int crc = avpkt->data[1] == 0x41;

        consumed = ret;
        end = consumed - (crc ? 2 : 0);
        if (crc && (avctx->err_recognition & (AV_EF_CRCCHECK | AV_EF_CAREFUL)) &&
            av_crc(av_crc_get_table(AV_CRC_16_ANSI), 0, avpkt->data + 2, consumed - 2)) {
            av_log(s->avctx, AV_LOG_ERROR, "sync frame CRC mismatch\n");
            if (avctx->err_recognition & AV_EF_EXPLODE)
                return AVERROR_INVALIDDATA;
        }
    }

    if ((ret = init_get_bits8(gb, avpkt->data, end)) < 0)
        return ret;
    skip_bits_long(gb, start_offset * 8);

    ret = ac4_toc(s);
    if (ret >= 0)
        ret = select_presentation(s, &p);
    if (ret < 0)
        goto skip;
    parsed = 1;
    packet_samples    = s->packet_samples;
    packet_phase      = s->packet_phase;
    packet_counter    = s->packet_counter;
    packet_rate_index = s->packet_rate_index;
    s->packet_samples += gap_samples(s->packet_counter, s->sequence_counter, s->iframe_global,
                                     s->packet_rate_index);
    s->packet_phase      = next_phase(s->sequence_counter, s->packet_phase);
    s->packet_counter    = s->sequence_counter;
    s->packet_rate_index = s->frame_rate_index;

    ssinfo = presentation_substream(s, p);
    iframe = ssinfo->iframe[0];     // set without iframe_global if only this substream starts here
    /* what is delayed or overlapped is at another rate (44.1 and 48 kHz can share a frame length),
     * or belongs to other audio or other channels */
    restart = s->fs_index != fs_index || s->frame_len_base_idx != frame_len_base_idx ||
              s->pcm_delay != pcm_delay ||
              !same_audio(s, p) ||
              ssinfo->channel_mode != s->channel_mode ||
              ssinfo->back_channels_present != s->back_channels_present ||
              ssinfo->top_channels_present  != s->top_channels_present;
    changed = restart;
    lost = s->have_iframe && !restart ? lost_frames(s->sequence_counter_prev, s->sequence_counter) : 0;
    if (s->iframe_global && !s->sequence_counter && !s->left_out)
        lost = 0;                   // a splice prepared for seamless output (TS 103 190-1 4.3.3.2.2)
    if (lost < 0 || lost > MAX_CONCEALED_FRAMES)
        restart = 1;
    if (!iframe && (!s->have_iframe || restart || s->unsupported)) {
        /* only an I-frame can start the decoder */
        ret = s->unsupported ? AVERROR_PATCHWELCOME : consumed;
        goto skip;
    }
    if (lost)
        av_log(s->avctx, AV_LOG_WARNING, "frames are missing: sequence counter %d after %d\n",
               s->sequence_counter, s->sequence_counter_prev);

    index = ssinfo->substream_index;
    if (index >= 0 && s->nb_substreams == 1)
        index = 0;              // some streams leave out the others without renumbering it
    if (index < 0 || index >= s->nb_substreams) {
        av_log(s->avctx, AV_LOG_ERROR, "the audio of the presentation is not in this stream\n");
        ret = AVERROR_INVALIDDATA;
        goto skip;
    }

    offset = (get_bits_count(gb) >> 3) + s->payload_base;
    for (int i = 0; i < index && offset < end; i++)
        offset += s->substream_size[i];
    size = s->substream_size[index];
    if (size < 0)
        size = end - offset;
    if (size <= 0 || offset < 0 || offset > end - size) {
        av_log(s->avctx, AV_LOG_ERROR, "invalid substream size\n");
        ret = AVERROR_INVALIDDATA;
        goto skip;
    }

    if (restart) {
        lost = 0;
        if (s->have_iframe) {
            /* go back to the state of the frame before if this one turns out to be damaged */
            saved = av_memdup(s, offsetof(AC4DecodeContext, kbd_window));
            if (!saved) {
                ret = AVERROR(ENOMEM);
                goto skip;
            }
            s->substream.ssch    = NULL;
            s->substream.ajcc    = NULL;
            s->substream.nb_ssch = 0;
        }
        reset_substream(s);
        s->channel_mode = -1;
        if ((ret = alloc_channels(&s->substream, ssinfo->channel_mode)) < 0)
            goto fail;
        s->channel_mode = ssinfo->channel_mode;
        s->back_channels_present = ssinfo->back_channels_present;
        s->top_channels_present  = ssinfo->top_channels_present;
    }

    for (int i = 0; i < lost; i++) {
        skip_lost_output(s, (s->sequence_counter_prev + i) % 1020 + 1);
        if (s->rs_out5 && i == lost - 1) {
            /* the sample rate converter goes on from the end of the concealed frames */
            const SubstreamInfo prev = {
                .channel_mode          = s->channel_mode,
                .back_channels_present = s->back_channels_present,
                .top_channels_present  = s->top_channels_present,
            };

            for (int ch = 0; ch < avctx->ch_layout.nb_channels; ch++)
                pcm[ch] = s->rs_in[ch] + RS_TAPS;
            conceal_frame(s, &prev, pcm);
            for (int ch = 0; ch < avctx->ch_layout.nb_channels; ch++)
                memcpy(s->rs_in[ch], s->rs_in[ch] + s->frame_len_base, RS_TAPS * sizeof(*s->rs_in[ch]));
        } else {
            conceal_frame(s, NULL, NULL);
        }
    }

    s->substream.ctl.channel_mode = ssinfo->channel_mode;
    ret = ac4_substream(s, ssinfo, avpkt->data + offset, size);
    if (iframe)
        s->unsupported = ret == AVERROR_PATCHWELCOME;
    if (ret < 0)
        goto reject;
    if (saved && changed && saved->drain_samples > 0) {
        /* this frame can be decoded: first output the end of the audio before it, from the state
         * of the frame before, then start again with this frame */
        drain = 1;
        goto fail;
    }

    /* The codec runs at an internal frame length tied to the video frame rate (frame_len_base);
     * a sample rate converter takes it to the external rate, 48 kHz, at the decoder resampling
     * ratio (TS 103 190-1 4.3.3.2.6 and 6.2.15). */
    avctx->sample_rate = s->fs_index ? 48000 : 44100;
    av_channel_layout_uninit(&avctx->ch_layout);
    av_channel_layout_from_mask(&avctx->ch_layout, output_layout(s, ssinfo));
    rs_phase  = s->rs_phase;
    rs_out5   = s->rs_out5;
    rs_cutoff = s->rs_cutoff;
    s->rs_out5 = av_rescale(5 * s->frame_len_base, s->resampling_ratio.num, s->resampling_ratio.den);
    if (s->rs_out5 == 5 * s->frame_len_base) {
        s->rs_out5 = 0;
        frame->nb_samples = s->frame_len_base;
    } else {
        const float cutoff = 0.97f * FFMIN(1.f, (float)av_q2d(s->resampling_ratio));

        if (cutoff != s->rs_cutoff)
            resampler_init(s, cutoff);
        frame->nb_samples = resampler_samples(s);
    }
    if ((ret = get_output_buffer(avctx, frame)) < 0) {
        s->rs_phase = rs_phase;
        s->rs_out5  = rs_out5;
        if (rs_cutoff && rs_cutoff != s->rs_cutoff)
            resampler_init(s, rs_cutoff);
        goto reject;
    }
    if (s->skip_latency)
        s->latency = decoder_latency(s);
    /* what the decoder outputs for a frame started as long before it as its latency; the timestamp
     * is that of the first sync frame of the packet, which may not have been decoded */
    if (s->packet_pts != AV_NOPTS_VALUE && (!s->packet_scheduled || s->skip_latency)) {
        s->anchor_pts     = s->packet_pts;
        s->anchor_samples = s->packet_samples - s->latency;
    }
    for (int ch = 0; ch < avctx->ch_layout.nb_channels; ch++)
        pcm[ch] = s->rs_out5 ? s->rs_in[ch] + RS_TAPS : (float *)frame->extended_data[ch];

    if (ssinfo->channel_mode == 11 || ssinfo->channel_mode == 12) {
        static const uint8_t core[7] = { 0, 1, 2, 3, 4, 7, 8 };
        Substream *ss = &s->substream;
        const int ajcc = ss->ctl.immersive_codec_mode == ICM_ASPX_AJCC;
        const int nb_core = ajcc ? 5 : 7;

        for (int i = 0; i < nb_core; i++)
            scale_spec(s, core[i]);
        if (ssinfo->channel_mode == 12)
            scale_spec(s, 11);
        five_channel_core_processing(s, ss);

        for (int i = 0; i < nb_core; i++)
            if ((ret = prepare_channel(s, core[i])) < 0)
                goto fail;
        if (ssinfo->channel_mode == 12 && (ret = prepare_channel(s, 11)) < 0)
            goto fail;

        delay_control(s);
        qmf_processing(s, ss);
        restore_control(s);

        render_output(s, ssinfo, pcm);
        goto end;
    }

    for (int ch = 0; ch < avctx->ch_layout.nb_channels; ch++)
        scale_spec(s, ch);

    switch (ssinfo->channel_mode) {
    case 0:
        /* nothing to do */
        break;
    case 1:
        stereo_processing(s, &s->substream);
        break;
    case 2:
        front_channel_processing(s, &s->substream);
        break;
    case 3:
    case 4:
        if (s->substream.ctl.codec_mode == CM_ASPX_ACPL_2)
            front_channel_processing(s, &s->substream);
        else
            five_channel_core_processing(s, &s->substream);
        break;
    }

    for (int ch = 0; ch < avctx->ch_layout.nb_channels; ch++)
        if ((ret = prepare_channel(s, ch)) < 0)
            goto fail;

    delay_control(s);
    qmf_processing(s, &s->substream);
    restore_control(s);

    render_output(s, ssinfo, pcm);

end:
    if (s->rs_out5)
        for (int ch = 0; ch < avctx->ch_layout.nb_channels; ch++)
            resample(s, s->rs_in[ch], (float *)frame->extended_data[ch], frame->nb_samples);
    nb_samples = frame->nb_samples;
    if (!s->packet_scheduled || s->skip_latency)
        schedule_cuts(s, avpkt, nb_samples, consumed);
    finish_output(avctx, frame);
    s->packet_samples += nb_samples;
    s->have_iframe = 1;
    s->left_out = 0;
    s->substream_index = ssinfo->substream_index;
    store_presentations(s);
    if (saved) {
        free_channels(&saved->substream);
        av_freep(&saved);
    }
    if (consumed < avpkt->size)
        s->next_sync_frame = avpkt->data + consumed;
    if (!frame->nb_samples) {
        av_frame_unref(frame);
        return consumed;
    }

    if (iframe)
        frame->flags |= AV_FRAME_FLAG_KEY;
    else
        frame->flags &= ~AV_FRAME_FLAG_KEY;

    *got_frame_ptr = 1;

    return consumed;

reject:
    if (!saved) {
        /* forget what was parsed and go on from the frame before */
        copy_control(&s->substream, &s->control[(s->control_pos + s->control_delay - 1) % s->control_delay]);
        s->sequence_counter_prev = (s->sequence_counter_prev + lost - 1) % 1020 + 1;    // concealed
        goto skip;
    }
fail:
    if (saved) {
        free_channels(&s->substream);
        memcpy(s, saved, offsetof(AC4DecodeContext, kbd_window));
        av_free(saved);
        avctx->sample_rate = sample_rate;
        av_channel_layout_uninit(&avctx->ch_layout);
        av_channel_layout_from_mask(&avctx->ch_layout, layout);
    } else {
        reset_substream(s);
    }
skip:
    if (drain) {
        s->packet_samples    = packet_samples;
        s->packet_phase      = packet_phase;
        s->packet_counter    = packet_counter;
        s->packet_rate_index = packet_rate_index;
    } else {
        if (parsed)
            s->packet_samples += frame_samples(s->frame_rate_index, s->packet_phase);
        if (ret >= 0)
            s->left_out = 1;
    }
    /* the state is still that of the previous frame, so the next one will find this one missing,
     * and concealment and the drain go on at its rate */
    if (s->have_iframe) {
        set_frame_rate(s, fs_index, frame_rate_index);
        s->selected_id = selected_id;
    }
    s->sequence_counter = s->sequence_counter_prev;
    if (drain) {
        /* the caller gives the rest of the packet again, here all of it */
        s->draining = 1;
        s->next_sync_frame = avpkt->data;
        return ac4_decode_frame(avctx, frame, got_frame_ptr, avpkt);
    }
    if (ret >= 0 && consumed < avpkt->size)
        s->next_sync_frame = avpkt->data + consumed;
    return ret;
}

static av_cold void ac4_flush(AVCodecContext *avctx)
{
    AC4DecodeContext *s = avctx->priv_data;

    s->sequence_counter = 0;
    s->sequence_counter_prev = 0;
    s->unsupported = 0;
    s->next_sync_frame = NULL;
    s->draining = 0;
    s->packet_skip = 0;
    reset_substream(s);
}

static av_cold int ac4_decode_end(AVCodecContext *avctx)
{
    AC4DecodeContext *s = avctx->priv_data;

    av_freep(&s->fdsp);
    free_channels(&s->substream);

    for (int j = 0; j < 8; j++)
        for (int i = 0; i < 5; i++)
            av_tx_uninit(&s->tx_ctx[j][i]);
    av_tx_uninit(&s->qmf_tx_ctx);

    return 0;
}

#define OFFSET(param) offsetof(AC4DecodeContext, param)
#define FLAGS (AV_OPT_FLAG_DECODING_PARAM | AV_OPT_FLAG_AUDIO_PARAM)

static const AVOption options[] = {
    { "presentation", "select a presentation by its presentation_id, or by index if the stream has none (-1: the first one that can be decoded)", OFFSET(target_presentation), AV_OPT_TYPE_INT, {.i64 = -1 }, -1, INT_MAX, FLAGS },
    { "downmix", "request a 5.1 or 7.1 downmix of immersive streams", OFFSET(downmix_layout), AV_OPT_TYPE_CHLAYOUT, {.str = NULL}, .flags = FLAGS },
    { NULL },
};

static const AVClass ac4_decoder_class = {
    .class_name = "AC4 decoder",
    .item_name  = av_default_item_name,
    .option     = options,
    .version    = LIBAVUTIL_VERSION_INT,
};

const FFCodec ff_ac4_decoder = {
    .p.name         = "ac4",
    CODEC_LONG_NAME("AC-4"),
    .p.type         = AVMEDIA_TYPE_AUDIO,
    .p.id           = AV_CODEC_ID_AC4,
    .p.priv_class   = &ac4_decoder_class,
    .priv_data_size = sizeof(AC4DecodeContext),
    .init           = ac4_decode_init,
    .close          = ac4_decode_end,
    FF_CODEC_DECODE_CB(ac4_decode_frame),
    .flush          = ac4_flush,
    .p.capabilities = AV_CODEC_CAP_DR1 | AV_CODEC_CAP_CHANNEL_CONF | AV_CODEC_CAP_DELAY,
    .caps_internal  = FF_CODEC_CAP_INIT_CLEANUP,
    CODEC_SAMPLEFMTS(AV_SAMPLE_FMT_FLTP),
};
