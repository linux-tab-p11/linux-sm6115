/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Qualcomm CAMSS ISP Driver - Userspace API
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __UAPI_QCOM_CAMSS_CONFIG_H
#define __UAPI_QCOM_CAMSS_CONFIG_H

#include <linux/types.h>
#include <linux/media/v4l2-isp.h>

/**
 * enum camss_params_block_type - CAMSS ISP parameter block identifiers
 *
 * Each value identifies one ISP parameter block layout. The value is placed
 * in the @type field of &struct v4l2_isp_block_header.
 *
 * The name suffix is the generation and revision of the hardware IQ module
 * the block describes, as reported by the GEN and REV fields of that module's
 * HW_VERSION register.
 *
 * Blocks are keyed on the module version rather than on the engine embedding
 * it, so any CAMSS engine carrying the same IQ module version consumes the
 * same block.  A module revision with a different layout is a distinct block.
 *
 * @CAMSS_PARAMS_WB_GAIN_V1_4: white balance gains and offsets
 *	(CLC_WB 1.4), &struct camss_params_wb_gain_v1_4
 * @CAMSS_PARAMS_CHROMA_ENHAN_V1_2: RGB to YUV colour transfer matrix
 *	(CLC_CHROMA_ENHAN 1.2), &struct camss_params_chroma_enhan_v1_2
 * @CAMSS_PARAMS_COLOR_CORRECT_V1_3: colour correction matrix
 *	(CLC_CC 1.3), &struct camss_params_color_correct_v1_3
 * @CAMSS_PARAMS_GLUT_V1_5: per-channel gamma correction curves
 *	(CLC_GLUT 1.5), &struct camss_params_glut_v1_5
 * @CAMSS_PARAMS_LSC_V3_5: lens shading correction of the TFE
 *	(CLC_LENS_ROLL_OFF 3.5), &struct camss_params_lsc_v3_5
 * @CAMSS_PARAMS_BPCABF_V4_1: bad pixel correction and adaptive Bayer filter
 *	(CLC_BPCABF 4.1), &struct camss_params_bpcabf_v4_1
 * @CAMSS_PARAMS_WNR_V2_4: wavelet noise reduction
 *	(CLC_WNR 2.4), &struct camss_params_wnr_v2_4
 * @CAMSS_PARAMS_ASF_V3_2: adaptive spatial filter, the sharpening
 *	(CLC_ASF 3.2), &struct camss_params_asf_v3_2
 * @CAMSS_PARAMS_GTM_V1_2: global tone mapping
 *	(CLC_GTM 1.2), &struct camss_params_gtm_v1_2
 * @CAMSS_PARAMS_LTM_V1_5: local tone mapping
 *	(CLC_LTM 1.5), &struct camss_params_ltm_v1_5
 * @CAMSS_PARAMS_CSMCE_V1_1: chroma suppression and memory colour enhancement
 *	(CLC_CSMCE 1.1), &struct camss_params_csmce_v1_1
 * @CAMSS_PARAMS_PDAF: phase detection pixels taken by the CAMIF of the TFE,
 *	&struct camss_params_pdaf
 */
enum camss_params_block_type {
	CAMSS_PARAMS_WB_GAIN_V1_4 = 1,
	CAMSS_PARAMS_CHROMA_ENHAN_V1_2 = 2,
	CAMSS_PARAMS_COLOR_CORRECT_V1_3 = 3,
	CAMSS_PARAMS_GLUT_V1_5 = 4,
	CAMSS_PARAMS_LSC_V3_5 = 5,
	CAMSS_PARAMS_BPCABF_V4_1 = 6,
	CAMSS_PARAMS_WNR_V2_4 = 7,
	CAMSS_PARAMS_ASF_V3_2 = 8,
	CAMSS_PARAMS_GTM_V1_2 = 9,
	CAMSS_PARAMS_LTM_V1_5 = 10,
	CAMSS_PARAMS_CSMCE_V1_1 = 11,
	CAMSS_PARAMS_PDAF = 12,
};

/* Number of entries in each CLC_GLUT 1.5 channel curve. */
#define CAMSS_GLUT_SIZE_V1_5	256

/**
 * struct camss_params_wb_gain_v1_4 - White Balance gains
 *
 * Implements the CLC_WB 1.4 pipeline module. The pipeline applies three
 * sequential operations per channel::
 *
 *   1. Subtract sub-offset (black-level subtraction)
 *   2. Multiply by gain    (colour balance)
 *   3. Add add-offset      (output pedestal)
 *
 * Gains are 15uQ10 (15-bit unsigned, 10 fractional bits). Offsets
 * are 16-bit unsigned, normalised to full input scale (65535 = 1.0)
 *
 * @header:   block header; @header.type = CAMSS_PARAMS_WB_GAIN_V1_4
 * @g_gain:   green channel gain (15uQ10, 1024 = 1.0)
 * @b_gain:   blue  channel gain (15uQ10, 1024 = 1.0)
 * @r_gain:   red   channel gain (15uQ10, 1024 = 1.0)
 * @g_sub:    green sub-offset, subtracted before gain (16u)
 * @b_sub:    blue  sub-offset, subtracted before gain (16u)
 * @r_sub:    red   sub-offset, subtracted before gain (16u)
 * @g_add:    green add-offset, added after gain (16u)
 * @b_add:    blue  add-offset, added after gain (16u)
 * @r_add:    red   add-offset, added after gain (16u)
 * @_pad:     padding for 64-bit alignment, must be zero
 */
struct camss_params_wb_gain_v1_4 {
	struct v4l2_isp_block_header header;
	__u16 g_gain;
	__u16 b_gain;
	__u16 r_gain;
	__u16 g_sub;
	__u16 b_sub;
	__u16 r_sub;
	__u16 g_add;
	__u16 b_add;
	__u16 r_add;
	__u16 _pad[3];
} __attribute__((aligned(8)));

/**
 * struct camss_params_chroma_enhan_v1_2 - RGB to YUV colour transfer matrix
 *
 * Implements the CLC_CHROMA_ENHAN 1.2 pipeline module. All coefficients are
 * signed 12-bit fixed-point Q3.8 (range roughly -8.0 to +7.996).
 *
 * RGB2Y - Luma (Y) coefficients::
 *
 *   Y = v0 * R + v1 * G + v2 * B
 *
 * RGB2Cb - Chroma (Cb) coefficients::
 *
 *   Cb = a x ((B - G) + b(R - G)) + KCb
 *   with:
 *     a = ap, when (B-G) + b(R-G) > 0; a = am, when (B-G) + b(R-G) ≤ 0;
 *     b = bp when (R-G) > 0; b = bm when (R-G) ≤ 0
 *
 * RGB2Cr - Chroma (Cr) coefficients::
 *
 *   Cr = c x ((R - G) + d(B - G)) + KCr
 *   with:
 *     c = cp, when (R-G) + d(B-G) > 0; c = cm, when (R-G) + d(B-G) ≤ 0
 *     d = dp when (B-G) > 0; d = dm when (B-G) ≤ 0
 *
 * @header:   generic block header;
 *	      @header.type = CAMSS_PARAMS_CHROMA_ENHAN_V1_2
 * @luma_v0:  R-to-Y coefficient (12sQ8)
 * @luma_v1:  G-to-Y coefficient (12sQ8)
 * @luma_v2:  B-to-Y coefficient (12sQ8)
 * @luma_k:   Y output offset    (9s,  0 = no offset)
 * @coeff_ap: Cb positive coefficient (12sQ8)
 * @coeff_am: Cb negative coefficient (12sQ8)
 * @coeff_bp: Cb positive coefficient (12sQ8)
 * @coeff_bm: Cb negative coefficient (12sQ8)
 * @coeff_cp: Cr positive coefficient (12sQ8)
 * @coeff_cm: Cr negative coefficient (12sQ8)
 * @coeff_dp: Cr positive coefficient (12sQ8)
 * @coeff_dm: Cr negative coefficient (12sQ8)
 * @kcb:      Cb output offset        (11s)
 * @kcr:      Cr output offset        (11s)
 * @_pad:     padding for 64-bit alignment, must be zero
 */
struct camss_params_chroma_enhan_v1_2 {
	struct v4l2_isp_block_header header;
	__s16 luma_v0;
	__s16 luma_v1;
	__s16 luma_v2;
	__s16 luma_k;
	__s16 coeff_ap;
	__s16 coeff_am;
	__s16 coeff_bp;
	__s16 coeff_bm;
	__s16 coeff_cp;
	__s16 coeff_cm;
	__s16 coeff_dp;
	__s16 coeff_dm;
	__s16 kcb;
	__s16 kcr;
	__u16 _pad[2];
} __attribute__((aligned(8)));

/**
 * struct camss_params_color_correct_v1_3 - colour correction matrix
 *
 * Implements the CLC_CC 1.3 pipeline module.  The matrix computes::
 *
 *   Out_ch0 (G) = a0*G + b0*B + c0*R + k0
 *   Out_ch1 (B) = a1*G + b1*B + c1*R + k1
 *   Out_ch2 (R) = a2*G + b2*B + c2*R + k2
 *
 * The @qfactor member selects the fixed-point format of all coefficients::
 *
 *   0 = 12sQ7  (range ~-16.0 .. +15.992)
 *   1 = 12sQ8  (range  ~-8.0 ..  +7.996)
 *   2 = 12sQ9  (range  ~-4.0 ..  +3.998)
 *   3 = 12sQ10 (range  ~-2.0 ..  +1.999)
 *
 * @header:  block header; @header.type = CAMSS_PARAMS_COLOR_CORRECT_V1_3
 * @a:       G-input coefficients per output channel (12s;
 *           a[0]=Out_G, a[1]=Out_B, a[2]=Out_R)
 * @b:       B-input coefficients (12s)
 * @c:       R-input coefficients (12s)
 * @k:       per-output-channel offsets (typically 9s effective)
 * @qfactor: Q-format selector (2u), see above
 * @_pad:    padding for 64-bit alignment, must be zero
 */
struct camss_params_color_correct_v1_3 {
	struct v4l2_isp_block_header header;
	__s16 a[3];
	__s16 b[3];
	__s16 c[3];
	__s16 k[3];
	__u16 qfactor;
	__u16 _pad[3];
} __attribute__((aligned(8)));

/**
 * struct camss_params_glut_v1_5 - per-channel gamma correction curves
 *
 * Implements the CLC_GLUT 1.5 pipeline module, applied in the RGB domain.  It
 * holds one independent lookup table per colour channel. Each table is a
 * direct (not segmented) map of input level to output level.
 *
 * Each table has @CAMSS_GLUT_SIZE_V1_5 (256) entries of 16-bit unsigned
 * output. The number of significant output bits follows the width of the
 * engine's internal bus; the upper bits are ignored by the hardware.
 *
 * The module maps a 12-bit input to an 8-bit output: the top 8 input bits
 * index the table and the low 4 bits are used to linearly interpolate
 * between adjacent entries. Entry i therefore represents the output for
 * input level i/255 of full scale.
 * Output range: 0x00 = black, 0xFF = white.
 *
 * How to fill a curve (same on all three channels for pure luminance
 * gamma; different curves per channel additionally shift colour balance)::
 *
 *   Identity (pass-through, gamma 1.0):
 *     lut[i] = i;                                // i = 0..255
 *
 *   Encode with gamma g (e.g. sRGB-like, g = 2.2):
 *     lut[i] = round(pow(i / 255.0, 1.0 / g) * 255.0);
 *
 * @header:  block header; @header.type = CAMSS_PARAMS_GLUT_V1_5
 * @glut:    green channel gamma curve
 * @blut:    blue  channel gamma curve
 * @rlut:    red   channel gamma curve
 */
struct camss_params_glut_v1_5 {
	struct v4l2_isp_block_header header;
	__u16 glut[CAMSS_GLUT_SIZE_V1_5];
	__u16 blut[CAMSS_GLUT_SIZE_V1_5];
	__u16 rlut[CAMSS_GLUT_SIZE_V1_5];
} __attribute__((aligned(8)));

/* Lens shading mesh: nodes per row and per column */
#define CAMSS_LSC_MESH_WIDTH_V3_5	17
#define CAMSS_LSC_MESH_HEIGHT_V3_5	13
#define CAMSS_LSC_MESH_SIZE_V3_5	(CAMSS_LSC_MESH_WIDTH_V3_5 * CAMSS_LSC_MESH_HEIGHT_V3_5)

/**
 * struct camss_params_lsc_v3_5 - lens shading correction
 *
 * Implements the CLC_LENS_ROLL_OFF module of the TFE, in the Bayer domain
 * before the output to memory. Each pixel is multiplied by a gain
 * interpolated from a mesh of 17x13 nodes per Bayer channel: the mesh spans
 * the whole image entering the TFE, nodes on its edges and corners. The
 * driver computes the geometry of the interpolation from the size of the
 * image.
 *
 * The channels are positional: @gain[0] applies to the top-left pixel of each
 * 2x2 Bayer cell, @gain[1] to the top-right, @gain[2] to the bottom-left and
 * @gain[3] to the bottom-right one. For a GRBG sensor that is Gr, R, B, Gb.
 *
 * The black level is subtracted before applying the gain and added back
 * after it, so that it isn't amplified.
 *
 * @header:      block header; @header.type = CAMSS_PARAMS_LSC_V3_5
 * @black_level: black level, normalised to full input scale (65535 = 1.0)
 * @_pad:        padding for 64-bit alignment, must be zero
 * @gain:        mesh gains per channel, row by row (13uQ10, 1024 = 1.0,
 *               up to 7.999)
 */
struct camss_params_lsc_v3_5 {
	struct v4l2_isp_block_header header;
	__u16 black_level;
	__u16 _pad[3];
	__u16 gain[4][CAMSS_LSC_MESH_SIZE_V3_5];
} __attribute__((aligned(8)));

/**
 * struct camss_params_pdaf - phase detection pixels of the TFE
 *
 * The CAMIF of the pixel path can pick the phase detection (PD) pixels out
 * of the Bayer frame: inside a window, it keeps the lines and the pixels set
 * in two patterns that repeat every 16 lines and 16 pixels (bit 0 is the
 * first line, or pixel, of each period). The kept pixels go to the RDI2
 * output when that is set to the 16-bit format V4L2_PIX_FMT_Y16 of size
 * (kept pixels per line) x (kept lines), one sample per pixel, 10 bits in the
 * low bits.
 *
 * @header:        block header; @header.type = CAMSS_PARAMS_PDAF
 * @x_first:       first pixel of the window
 * @x_last:        last pixel of the window
 * @y_first:       first line of the window
 * @y_last:        last line of the window
 * @line_pattern:  lines to keep in each period of 16
 * @pixel_pattern: pixels to keep in each period of 16
 * @_pad:          padding for 64-bit alignment, must be zero
 */
struct camss_params_pdaf {
	struct v4l2_isp_block_header header;
	__u16 x_first;
	__u16 x_last;
	__u16 y_first;
	__u16 y_last;
	__u16 line_pattern;
	__u16 pixel_pattern;
	__u16 _pad[2];
} __attribute__((aligned(8)));

/* Entries of the noise curve of the adaptive Bayer filter */
#define CAMSS_ABF_NOISE_LUT_SIZE_V4_1	65

/**
 * struct camss_params_bpcabf_v4_1 - bad pixel correction and adaptive Bayer filter
 *
 * Implements the CLC_BPCABF module of the OPE, in the Bayer domain before the
 * white balance. It corrects defective (hot and cold) pixels against their
 * neighbours of the same colour (BPC), and filters the noise with weights
 * from a noise curve indexed by intensity (ABF), optionally modulated by
 * the distance from the centre of the image (radial noise reduction, RNR).
 * The fields hold the values of the hardware registers.
 *
 * Bad pixel correction:
 *
 * @bpc_enable:          enable the bad pixel correction
 * @single_bpc_enable:   correct a single bad pixel per neighbourhood
 * @bpc_fmax:            upper outlier factor (6u, Q4: 16 = 1.0)
 * @bpc_fmin:            lower outlier factor (6u, Q4)
 * @bpc_max_shift:       shift of the upper threshold (4u)
 * @bpc_min_shift:       shift of the lower threshold (4u)
 * @bpc_offset:          threshold offset (10u)
 * @bpc_black_level:     black level of the input (10u, 12-bit scale)
 *
 * Adaptive Bayer filter:
 *
 * @abf_enable:          enable the adaptive Bayer filter
 * @hot_pixel_correction_disable: don't correct hot pixels in the filter
 * @cold_pixel_correction_disable: don't correct cold pixels in the filter
 * @same_channel_recovery: recover details from the same channel only
 * @cross_process_enable: process across the colour channels
 * @fmax:                upper outlier factor of the filter (7u)
 * @fmin:                lower outlier factor of the filter (7u)
 * @bcc_offset:          offset of the cluster correction (13u)
 * @bpc_filter_offset:   offset of the pixel correction in the filter (13u)
 * @correction_thresh:   correction threshold (11u)
 * @distance_ker_grgb:   distance kernel of the green channels (3u, 2u, 2u)
 * @distance_ker_rb:     distance kernel of the red and blue channels
 * @curve_offset:        noise curve offset per channel, R, Gr, Gb, B (7u)
 * @anchor_lo:           lower intensity anchor (10u)
 * @anchor_gap:          gap between the intensity anchors (10u)
 * @rb_lo, @grgb_lo:     filter strength at the lower anchor (9u, Q8)
 * @rb_slope, @grgb_slope: slope of the strength between the anchors (10s)
 * @rb_shift, @grgb_shift: shift of the slopes (4u)
 * @noise_lut:           inverse noise standard deviation per intensity bin,
 *                       8192 / sigma (9u); the driver programs entry i with
 *                       its difference to entry i + 1
 *
 * Radial noise reduction, against the squared distance from the centre of the
 * image normalised to 4095 at the far corner:
 *
 * @rnr_anchor:          squared distance anchors (12u)
 * @rnr_noise_base:      noise scale at each anchor (8u, Q8 with 255 = 1.0)
 * @rnr_noise_slope:     slope after each anchor (8u)
 * @rnr_noise_shift:     shift of each slope (4u)
 * @rnr_thresh_base:     threshold scale at each anchor (8u)
 * @rnr_thresh_slope:    threshold slope after each anchor (8u)
 * @rnr_thresh_shift:    shift of each threshold slope (4u)
 *
 * @header:              block header; @header.type = CAMSS_PARAMS_BPCABF_V4_1
 * @_pad0, @_pad1:       padding, must be zero
 */
struct camss_params_bpcabf_v4_1 {
	struct v4l2_isp_block_header header;
	__u8 bpc_enable;
	__u8 single_bpc_enable;
	__u8 abf_enable;
	__u8 hot_pixel_correction_disable;
	__u8 cold_pixel_correction_disable;
	__u8 same_channel_recovery;
	__u8 cross_process_enable;
	__u8 bpc_fmax;
	__u8 bpc_fmin;
	__u8 bpc_max_shift;
	__u8 bpc_min_shift;
	__u8 fmax;
	__u8 fmin;
	__u8 distance_ker_grgb[3];
	__u8 distance_ker_rb[3];
	__u8 curve_offset[4];
	__u8 rb_shift;
	__u8 grgb_shift;
	__u8 _pad0;
	__u16 bpc_offset;
	__u16 bpc_black_level;
	__u16 bcc_offset;
	__u16 bpc_filter_offset;
	__u16 correction_thresh;
	__u16 anchor_lo;
	__u16 anchor_gap;
	__u16 rb_lo;
	__s16 rb_slope;
	__u16 grgb_lo;
	__s16 grgb_slope;
	__u16 rnr_anchor[4];
	__u8 rnr_noise_base[4];
	__u8 rnr_noise_slope[4];
	__u8 rnr_noise_shift[4];
	__u8 rnr_thresh_base[4];
	__u8 rnr_thresh_slope[4];
	__u8 rnr_thresh_shift[4];
	__u16 noise_lut[CAMSS_ABF_NOISE_LUT_SIZE_V4_1];
	__u16 _pad1[3];
} __attribute__((aligned(8)));

/* Wavelet layers of the luma and chroma noise reduction */
#define CAMSS_WNR_LUMA_LAYERS_V2_4		3
#define CAMSS_WNR_CHROMA_LAYERS_V2_4		4
/* Anchors of the radial modulation */
#define CAMSS_WNR_RADIAL_ANCHORS_V2_4	4

/**
 * struct camss_params_wnr_v2_4 - wavelet noise reduction
 *
 * Implements the CLC_WNR module of the OPE, in the YUV domain: it shrinks the
 * wavelet coefficients of 3 luma and 4 chroma layers against a noise model,
 * optionally modulated by the distance from the centre of the image. The
 * fields hold the values of the hardware registers, except for the radial
 * modulation, from which the driver computes the per stripe geometry.
 *
 * @luma_enable:          enable the luma noise reduction
 * @chroma_enable:        enable the chroma noise reduction
 * @luma_layer_enable:    enable each luma layer
 * @luma_weight:          weight of the filtered layer (5u, 16 = 1.0)
 * @luma_threshold:       threshold of each layer (12u)
 * @luma_noise_inv:       inverse noise level of each layer (17u)
 * @chroma_layer_enable:  enable each chroma layer
 * @chroma_weight:        weight of the filtered layer (5u, 16 = 1.0)
 * @chroma_flag:          per layer mode flag
 * @chroma_threshold:     thresholds of each layer, for the two chroma
 *                        components (12u)
 * @chroma_noise_inv:     inverse noise levels of each layer (17u)
 *
 * Radial modulation, against the squared distance from the centre of the
 * plane normalised to the far corner:
 *
 * @luma_radial_enable, @chroma_radial_enable: modulate the strength of each
 *                        layer with the distance
 * @luma_weight_radial_enable, @chroma_weight_radial_enable: modulate the
 *                        weight of each layer with the distance
 * @radial_anchor:        squared distances of the anchors (12u Q12,
 *                        4096 = far corner)
 * @luma_strength_cf, @chroma_strength_cf: strength scale at the anchors
 *                        (8u Q8)
 * @luma_weight_cf, @chroma_weight_cf: weight scale at the anchors (8u Q8)
 *
 * @header:               block header; @header.type = CAMSS_PARAMS_WNR_V2_4
 * @_pad0, @_pad1:        padding, must be zero
 */
struct camss_params_wnr_v2_4 {
	struct v4l2_isp_block_header header;
	__u8 luma_enable;
	__u8 chroma_enable;
	__u8 luma_layer_enable[CAMSS_WNR_LUMA_LAYERS_V2_4];
	__u8 luma_weight[CAMSS_WNR_LUMA_LAYERS_V2_4];
	__u8 luma_radial_enable[CAMSS_WNR_LUMA_LAYERS_V2_4];
	__u8 luma_weight_radial_enable[CAMSS_WNR_LUMA_LAYERS_V2_4];
	__u8 chroma_layer_enable[CAMSS_WNR_CHROMA_LAYERS_V2_4];
	__u8 chroma_weight[CAMSS_WNR_CHROMA_LAYERS_V2_4];
	__u8 chroma_flag[CAMSS_WNR_CHROMA_LAYERS_V2_4];
	__u8 chroma_radial_enable[CAMSS_WNR_CHROMA_LAYERS_V2_4];
	__u8 chroma_weight_radial_enable[CAMSS_WNR_CHROMA_LAYERS_V2_4];
	__u8 luma_strength_cf[CAMSS_WNR_RADIAL_ANCHORS_V2_4];
	__u8 luma_weight_cf[CAMSS_WNR_RADIAL_ANCHORS_V2_4];
	__u8 chroma_strength_cf[CAMSS_WNR_RADIAL_ANCHORS_V2_4];
	__u8 chroma_weight_cf[CAMSS_WNR_RADIAL_ANCHORS_V2_4];
	__u8 _pad0[2];
	__u16 radial_anchor[CAMSS_WNR_RADIAL_ANCHORS_V2_4];
	__u16 luma_threshold[CAMSS_WNR_LUMA_LAYERS_V2_4];
	__u16 chroma_threshold[2][CAMSS_WNR_CHROMA_LAYERS_V2_4];
	__u16 _pad1;
	__u32 luma_noise_inv[CAMSS_WNR_LUMA_LAYERS_V2_4];
	__u32 chroma_noise_inv[2][CAMSS_WNR_CHROMA_LAYERS_V2_4];
} __attribute__((aligned(8)));

/* Lookup tables of the adaptive spatial filter */
#define CAMSS_ASF_LUTS_V3_2			8
#define CAMSS_ASF_LUT_SIZE_V3_2		256
#define CAMSS_ASF_KERNEL_SIZE_V3_2		10
#define CAMSS_ASF_RADIAL_ANCHORS_V3_2	4

/**
 * struct camss_params_asf_v3_2 - adaptive spatial filter
 *
 * Implements the CLC_ASF module of the OPE, the sharpening of the luma: the
 * difference between a sharpening and a low pass kernel, scaled by gains
 * that depend on the local activity through lookup tables, clamped, and
 * optionally modulated by the distance from the centre of the image. The
 * fields hold the values of the hardware registers, except for the radial
 * modulation, from which the driver computes the per stripe geometry.
 *
 * @enable:               enable the module
 * @mode:                 bits 2 to 6 of the module configuration, at their
 *                        positions (bit 2 enables a special effect)
 * @strength:             special effect strength (5u)
 * @luma_target:          gamma corrected luma target (8u)
 * @gain_cap:             cap of the sharpening gain (8u, Q5)
 * @median_blend_upper:   upper offset of the median blend (4u)
 * @median_blend_lower:   lower offset of the median blend (4u)
 * @activity_clamp_threshold: threshold of the activity clamp (8u)
 * @clamp_upper:          upper clamp of the sharpening (9s)
 * @clamp_lower:          lower clamp of the sharpening (9s)
 * @nz_flags:             tap flags of the kernels (2u): bit 0 enables the
 *                        taps, with all at 0 only the centre tap works
 * @sharpen_coeff:        sharpening kernel (10s, 11s and 12s for the last two)
 * @lpf_coeff:            low pass kernel (same format)
 * @contrast_coeff:       coefficients of the contrast min-max (8u)
 * @radial_anchor:        squared distances of the radial anchors (12u Q12,
 *                        4096 = far corner)
 * @activity_cf:          activity scale at the anchors (11u Q8)
 * @gain_cf:              gain scale at the anchors (11u Q8)
 * @lut:                  lookup tables, in the order of the hardware
 *                        packing: soft threshold weight (A), gain weight (B),
 *                        activity normalisation (C), positive gain (D),
 *                        negative gain (E), soft threshold (F), and the two
 *                        contrast gains (G, H)
 *
 * @header:               block header; @header.type = CAMSS_PARAMS_ASF_V3_2
 * @_pad0, @_pad1:        padding, must be zero
 */
struct camss_params_asf_v3_2 {
	struct v4l2_isp_block_header header;
	__u8 enable;
	__u8 mode;
	__u8 strength;
	__u8 luma_target;
	__u8 gain_cap;
	__u8 median_blend_upper;
	__u8 median_blend_lower;
	__u8 activity_clamp_threshold;
	__s16 clamp_upper;
	__s16 clamp_lower;
	__u8 nz_flags[8];
	__s16 sharpen_coeff[CAMSS_ASF_KERNEL_SIZE_V3_2];
	__s16 lpf_coeff[CAMSS_ASF_KERNEL_SIZE_V3_2];
	__u8 contrast_coeff[5];
	__u8 _pad0;
	__u16 radial_anchor[CAMSS_ASF_RADIAL_ANCHORS_V3_2];
	__u16 activity_cf[CAMSS_ASF_RADIAL_ANCHORS_V3_2];
	__u16 gain_cf[CAMSS_ASF_RADIAL_ANCHORS_V3_2];
	__u16 _pad1[3];
	__u8 lut[CAMSS_ASF_LUTS_V3_2][CAMSS_ASF_LUT_SIZE_V3_2];
} __attribute__((aligned(8)));

/* Knots of the global tone mapping curve */
#define CAMSS_GTM_KNOTS_V1_2			65

/**
 * struct camss_params_gtm_v1_2 - Global tone mapping
 *
 * Implements the CLC_GTM module of the OPE: each linear RGB pixel is scaled
 * by a gain that depends on its level, 0 to 4095. The curve goes through
 * gains at 65 knots, interpolated linearly between them; the knots are, in
 * levels: 0 to 256 by 8, then 268, 288, 304, 328, 352, 380, 412, 448, 488,
 * 536, 596, 664, 744, 828, 928, 1032, 1152, 1276, 1412, 1560, 1716, 1880,
 * 2056, 2244, 2440, 2648, 2864, 3088, 3328, 3572, 3828 and 4096.
 *
 * @header: block header; @header.type = CAMSS_PARAMS_GTM_V1_2
 * @gain:   gains at the knots (Q10, 1024 = 1.0)
 * @_pad:   padding, must be zero
 */
struct camss_params_gtm_v1_2 {
	struct v4l2_isp_block_header header;
	__u16 gain[CAMSS_GTM_KNOTS_V1_2];
	__u16 _pad[3];
} __attribute__((aligned(8)));

/* Lookup tables of the local tone mapping, in 32 bit words */
#define CAMSS_LTM_WT_SIZE_V1_5		24
#define CAMSS_LTM_CURVE_SIZE_V1_5		64
#define CAMSS_LTM_SCALE_SIZE_V1_5		64
#define CAMSS_LTM_MASK_SIZE_V1_5		64
#define CAMSS_LTM_LCE_SIZE_V1_5		16
#define CAMSS_LTM_LUT_SIZE_V1_5		(CAMSS_LTM_WT_SIZE_V1_5 + CAMSS_LTM_CURVE_SIZE_V1_5 +	\
					 CAMSS_LTM_SCALE_SIZE_V1_5 + CAMSS_LTM_MASK_SIZE_V1_5 +	\
					 2 * CAMSS_LTM_LCE_SIZE_V1_5)

#define CAMSS_LTM_FL_MASK_FILTER	(1U << 0)
#define CAMSS_LTM_FL_IMAGE_PROCESS	(1U << 1)

/**
 * struct camss_params_ltm_v1_5 - Local tone mapping
 *
 * Implements the CLC_LTM module of the OPE. The module collects a grid of
 * the downscaled luminance of each frame (13 x 10 nodes), and processes the
 * next frame with it: each pixel follows tone curves blended from the
 * neighbouring nodes. The driver handles the grid (its geometry along the
 * stripes, the write engine and the reload of the previous frame); the
 * parameters below are the tuning, in the units of the hardware.
 *
 * @flags:         CAMSS_LTM_FL_* (bits 8 and 9 of the module configuration)
 * @rgb2y:         luminance weights of red, green and blue (6u Q6), and the
 *                 weight of the maximum channel (7u Q6)
 * @ip_cfg:        the two fields of the interpolation configuration (10u)
 * @dc_min_step:   minimum difference between the consecutive levels of each
 *                 node of the grid (10u, at most 127; 0 = as collected).
 *                 A node holds nine increasing luminance levels of its
 *                 cell: over a nearly flat cell they bunch together, and
 *                 the module turns the small gradients of the cell into
 *                 visible steps. The driver spreads them around the middle
 *                 one before the next frame.
 * @lut:           lookup tables 1 to 6, as the hardware takes them: the
 *                 weights (24, plain values), then the tone curve, the
 *                 scale, the mask curve (64 each) and the positive and
 *                 negative local contrast scales (16 each), with the value
 *                 in bits 11:0 and the difference to the next one in bits
 *                 23:12 (signed)
 *
 * @header:        block header; @header.type = CAMSS_PARAMS_LTM_V1_5
 * @_pad, @_pad1:  padding, must be zero
 */
struct camss_params_ltm_v1_5 {
	struct v4l2_isp_block_header header;
	__u8 flags;
	__u8 rgb2y[4];
	__u8 _pad;
	__u16 dc_min_step;
	__u16 ip_cfg[2];
	__u32 lut[CAMSS_LTM_LUT_SIZE_V1_5];
	__u32 _pad1;
} __attribute__((aligned(8)));

/* Configuration registers of the chroma suppression and memory colours */
#define CAMSS_CSMCE_REGS_V1_1		12

/**
 * struct camss_params_csmce_v1_1 - Chroma suppression and memory colour enhancement
 *
 * Implements the CSMCE11 module of the OPE: it lowers the chroma of the
 * darkest and brightest pixels, and moves the hue and saturation of three
 * memory colour ranges in the CbCr plane. The registers follow the
 * enable register of the module, packed as by
 * OPECSMCE11Titan5x::PackIQRegisterSetting.
 *
 * @header: block header; @header.type = CAMSS_PARAMS_CSMCE_V1_1
 * @cfg:    configuration registers, from the second register of the module
 */
struct camss_params_csmce_v1_1 {
	struct v4l2_isp_block_header header;
	__u32 cfg[CAMSS_CSMCE_REGS_V1_1];
} __attribute__((aligned(8)));

/* Statistics of the TFE (V4L2_META_FMT_QCOM_ISP_STATS) */
#define CAMSS_STATS_BG_GRID_WIDTH	16
#define CAMSS_STATS_BG_GRID_HEIGHT	16
#define CAMSS_STATS_BG_REGIONS		(CAMSS_STATS_BG_GRID_WIDTH * CAMSS_STATS_BG_GRID_HEIGHT)
#define CAMSS_STATS_BHIST_BINS		1024
#define CAMSS_STATS_BAF_GRID_WIDTH	6
#define CAMSS_STATS_BAF_GRID_HEIGHT	6
#define CAMSS_STATS_BAF_REGIONS		(CAMSS_STATS_BAF_GRID_WIDTH * CAMSS_STATS_BAF_GRID_HEIGHT)
#define CAMSS_STATS_TL_GRID_WIDTH	32
#define CAMSS_STATS_TL_GRID_HEIGHT	24
#define CAMSS_STATS_TL_REGIONS		(CAMSS_STATS_TL_GRID_WIDTH * CAMSS_STATS_TL_GRID_HEIGHT)

#define CAMSS_STATS_FL_BHIST		(1U << 0)
#define CAMSS_STATS_FL_AEC_BG		(1U << 1)
#define CAMSS_STATS_FL_AWB_BG		(1U << 2)
#define CAMSS_STATS_FL_BAF		(1U << 3)
#define CAMSS_STATS_FL_TL_BG		(1U << 4)

/**
 * struct camss_stats_bg_region - Bayer grid region
 *
 * @sum:   sums of the pixels of the four Bayer channels, at 8 bits per pixel
 *         and with the black level: green of the red lines, green of the
 *         blue lines, red, blue
 * @count: pixels of each channel in the sums
 */
struct camss_stats_bg_region {
	__u32 sum[4];
	__u16 count[4];
};

/* Fields of the words of struct camss_stats_baf_region */
#define CAMSS_STATS_BAF_SUM_MASK	((1ULL << 37) - 1)
#define CAMSS_STATS_BAF_COUNT_SHIFT	39
#define CAMSS_STATS_BAF_COUNT_MASK	((1ULL << 23) - 1)
#define CAMSS_STATS_BAF_SHARP_MASK	((1ULL << 40) - 1)

/**
 * struct camss_stats_baf_region - Region of the focus statistics
 *
 * The TFE computes a luma of each 2x2 Bayer block, filters it with a
 * horizontal band-pass filter (FIR and IIR) and a vertical one (IIR), and
 * accumulates the absolute outputs over the region.
 *
 * @h: horizontal filter: [0] bits 36:0 sum of the luma, bits 61:39 number of
 *     the blocks in the sum; [1] bits 39:0 sum of the filter outputs, the
 *     sharpness
 * @v: vertical filter, as @h
 */
struct camss_stats_baf_region {
	__u64 h[2];
	__u64 v[2];
};

/**
 * struct camss_stats_tfe - Statistics of a frame computed by the TFE
 *
 * The TFE writes the statistics of each frame of its pixel path: a
 * histogram of the Bayer pixels, and two grids of 16x16 regions of the
 * pixel sums of each Bayer channel (one for the exposure, one for the white
 * balance) over the centre of the frame, a grid of focus statistics, and a
 * finer grid of the Bayer channels over the whole frame for the correction of
 * the residual colour shading (tintless).
 * The write engines align their
 * addresses down to 4096 bytes: the sections start at multiples of it, and
 * the header follows the first four sections, the tintless grid the header.
 *
 * @bhist:           histogram of the Bayer pixels, 1024 bins
 * @aec_bg:          grid of the exposure, row-major
 * @awb_bg:          grid of the white balance, row-major
 * @baf:             grid of 6x6 regions of the focus statistics over the
 *                   centre half of the frame (at most 1024 pixels wide),
 *                   row-major
 * @_pad0, @_pad1, @_pad2: padding to the next 4096 bytes
 * @flags:           valid sections, CAMSS_STATS_FL_*
 * @sequence:        frame sequence number, as the buffers of the pixel path
 * @bg_x, @bg_y:     top left corner of the grids, in pixels
 * @bg_region_width, @bg_region_height: size of a region, in pixels
 * @baf_x, @baf_y:   top left corner of the focus grid, in pixels
 * @baf_region_width, @baf_region_height: size of a focus region, in pixels
 * @tl_x, @tl_y:     top left corner of the tintless grid, in pixels
 * @tl_region_width, @tl_region_height: size of a tintless region, in pixels
 * @_reserved:       reserved, zero
 * @_pad3:           padding to the next 4096 bytes
 * @tl_bg:           grid of 32x24 regions of the Bayer channels over the
 *                   whole frame, as @aec_bg, row-major; the pixels above a
 *                   threshold close to the saturation are left out
 */
struct camss_stats_tfe {
	__u32 bhist[CAMSS_STATS_BHIST_BINS];
	struct camss_stats_bg_region aec_bg[CAMSS_STATS_BG_REGIONS];
	__u8 _pad0[2048];
	struct camss_stats_bg_region awb_bg[CAMSS_STATS_BG_REGIONS];
	__u8 _pad1[2048];
	struct camss_stats_baf_region baf[CAMSS_STATS_BAF_REGIONS];
	__u8 _pad2[4096 - CAMSS_STATS_BAF_REGIONS * sizeof(struct camss_stats_baf_region)];
	__u32 flags;
	__u32 sequence;
	__u16 bg_x;
	__u16 bg_y;
	__u16 bg_region_width;
	__u16 bg_region_height;
	__u16 baf_x;
	__u16 baf_y;
	__u16 baf_region_width;
	__u16 baf_region_height;
	__u16 tl_x;
	__u16 tl_y;
	__u16 tl_region_width;
	__u16 tl_region_height;
	__u32 _reserved[8];
	__u8 _pad3[4096 - 64];
	struct camss_stats_bg_region tl_bg[CAMSS_STATS_TL_REGIONS];
};

/* Statistics of the OPE (V4L2_META_FMT_QCOM_OPE_STATS) */
#define CAMSS_STATS_RS_COLS		8
#define CAMSS_STATS_RS_MAX_ROWS		256

#define CAMSS_STATS_FL_RS		(1U << 0)

/**
 * struct camss_stats_ope - Statistics of a frame computed by the OPE
 *
 * The row sums: the frame split in @rs_rows rows of 8 regions, centred, each
 * region the sum of the luma of its pixels shifted right by @rs_shift. The
 * flicker of the lights shows as bands along the rows.
 *
 * @rs:               sums of the regions, row-major
 * @flags:            valid sections, CAMSS_STATS_FL_*
 * @sequence:         frame sequence number, as the output buffers of the OPE
 * @rs_x, @rs_y:      top left corner of the regions, in pixels of the input
 * @rs_region_width, @rs_region_height: size of a region, in pixels
 * @rs_rows:          rows of regions in @rs
 * @rs_shift:         right shift of the sums
 * @_reserved:        reserved, zero
 */
struct camss_stats_ope {
	__u16 rs[CAMSS_STATS_RS_MAX_ROWS][CAMSS_STATS_RS_COLS];
	__u32 flags;
	__u32 sequence;
	__u16 rs_x;
	__u16 rs_y;
	__u16 rs_region_width;
	__u16 rs_region_height;
	__u16 rs_rows;
	__u16 rs_shift;
	__u32 _reserved[11];
};

#define CAMSS_PARAMS_TFE_MAX_PAYLOAD		\
	(sizeof(struct camss_params_lsc_v3_5)	+\
	 sizeof(struct camss_params_pdaf))

#define CAMSS_PARAMS_OPE_MAX_PAYLOAD			\
	(sizeof(struct camss_params_wb_gain_v1_4)	+\
	 sizeof(struct camss_params_chroma_enhan_v1_2)	+\
	 sizeof(struct camss_params_color_correct_v1_3)	+\
	 sizeof(struct camss_params_glut_v1_5)	+\
	 sizeof(struct camss_params_bpcabf_v4_1)	+\
	 sizeof(struct camss_params_wnr_v2_4)	+\
	 sizeof(struct camss_params_asf_v3_2)	+\
	 sizeof(struct camss_params_gtm_v1_2)	+\
	 sizeof(struct camss_params_ltm_v1_5)	+\
	 sizeof(struct camss_params_csmce_v1_1))

#endif /* __UAPI_QCOM_CAMSS_CONFIG_H */
