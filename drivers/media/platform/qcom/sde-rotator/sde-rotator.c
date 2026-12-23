// SPDX-License-Identifier: GPL-2.0-only
/*
 * Memory to memory rotator of the SM8150 display subsystem
 *
 * Copyright (c) 2015-2019, The Linux Foundation. All rights reserved.
 */

#include <linux/clk.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/sync_file.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#define ROTTOP_SW_RESET_OVERRIDE	0x028
#define ROTTOP_INTR_EN			0x030
#define ROTTOP_INTR_STATUS		0x034
#define ROTTOP_INTR_CLEAR		0x038
#define ROTTOP_INTR_DONE		BIT(0)
#define ROTTOP_START_CTRL		0x040
#define ROTTOP_STATUS			0x044
#define ROTTOP_OP_MODE			0x048
#define ROTTOP_OP_MODE_ENABLE		BIT(0)
#define ROTTOP_OP_MODE_ROT90		BIT(1)
#define ROTTOP_DNSC			0x04c

#define SSPP_SRC_SIZE			0x100
#define SSPP_SRC_IMG_SIZE		0x104
#define SSPP_SRC_XY			0x108
#define SSPP_OUT_SIZE			0x10c
#define SSPP_OUT_XY			0x110
#define SSPP_SRC_ADDR(n)		(0x114 + 4 * (n))
#define SSPP_SRC_YSTRIDE0		0x124
#define SSPP_SRC_YSTRIDE1		0x128
#define SSPP_TILE_FRAME_SIZE		0x12c
#define SSPP_SRC_FORMAT			0x130
#define SSPP_SRC_FORMAT_ROT90		BIT(11)
#define SSPP_SRC_FORMAT_10BIT		BIT(14)
#define SSPP_SRC_UNPACK_PATTERN		0x134
#define SSPP_SRC_OP_MODE		0x138
#define SSPP_SRC_OP_MODE_UBWC		BIT(0)
#define SSPP_SRC_OP_MODE_HFLIP		BIT(13)
#define SSPP_SRC_OP_MODE_VFLIP		BIT(14)
#define SSPP_SRC_OP_MODE_PE_OVERRIDE	BIT(31)
#define SSPP_UBWC_STATIC_CTRL		0x144
#define SSPP_FETCH_CONFIG		0x148
#define SSPP_FETCH_CONFIG_DEFAULT	0x87
#define SSPP_FETCH_CONFIG_EXT		BIT(15)
#define SSPP_FETCH_CONFIG_BLOCK_96	BIT(17)
#define SSPP_FETCH_CONFIG_BANK		(2 << 18)
#define SSPP_DANGER_LUT			0x160
#define SSPP_SAFE_LUT			0x164
#define SSPP_CREQ_LUT			0x168
#define SSPP_SRC_ADDR_SW_STATUS		0x170
#define SSPP_CREQ_LUT_0			0x174
#define SSPP_CREQ_LUT_1			0x178
#define SSPP_CDP_CNTL			0x234
#define SSPP_UBWC_ERROR_STATUS		0x238

#define WB_DST_FORMAT			0x300
#define WB_DST_FORMAT_10BIT		BIT(21)
#define WB_DST_OP_MODE			0x304
#define WB_DST_OP_MODE_UBWC		BIT(0)
#define WB_DST_PACK_PATTERN		0x308
#define WB_DST_ADDR(n)			(0x30c + 4 * (n))
#define WB_DST_YSTRIDE0			0x31c
#define WB_DST_YSTRIDE1			0x320
#define WB_TRAFFIC_SHAPER		0x340
#define WB_TRAFFIC_SHAPER_ENABLE	BIT(31)
#define WB_DST_WRITE_CONFIG		0x348
#define WB_DST_WRITE_CONFIG_BANK	(2 << 8)
#define WB_DST_WRITE_CONFIG_FULL	BIT(10)
#define WB_OUT_SIZE			0x374
#define WB_DANGER_LUT			0x384
#define WB_SAFE_LUT			0x388
#define WB_SYS_CACHE_MODE		0x394
#define WB_CREQ_LUT_0			0x398
#define WB_CREQ_LUT_1			0x39c
#define WB_DST_ADDR_SW_STATUS		0x5b0
#define WB_CDP_CNTL			0x5b4
#define WB_UBWC_ERROR_STATUS		0x5bc
#define WB_OUT_IMG_SIZE			0x5c0
#define WB_OUT_XY			0x5c4

#define CDP_ENABLE			BIT(0)
#define CDP_UBWC_META			BIT(1)
#define CDP_TILE_AMORTIZE		BIT(2)
#define CDP_PRELOAD_AHEAD_64		BIT(3)

#define VBIF_WRITE_GATHER_EN		0x0ac
#define VBIF_RD_LIM_CONF		0x0b0
#define VBIF_WR_LIM_CONF		0x0c0
#define VBIF_OUT_AXI_AMEMTYPE_CONF0	0x160
#define VBIF_XIN_HALT_CTRL0		0x200
#define VBIF_XIN_HALT_CTRL1		0x204
#define VBIF_QOS_RP_REMAP(n)		(0x550 + 8 * (n))
#define VBIF_QOS_LVL_REMAP(n)		(0x590 + 8 * (n))

/* The two clients of the rotator VBIF */
#define XIN_SSPP			0
#define XIN_WB				1

/* Fields shared by SSPP_SRC_FORMAT and WB_DST_FORMAT, 8 bits per component */
#define FORMAT_YUV420			(3 << 23 | BIT(15) | 0x3f)
#define FORMAT_PLANAR			(1 << 19 | BIT(17))
#define FORMAT_SEMI_PLANAR		(2 << 19 | BIT(12) | BIT(9))
#define FORMAT_TIGHT			BIT(17)
#define FORMAT_ALIGN_MSB		BIT(18)
#define FORMAT_TILED			(2u << 30)

#define PATTERN_CB_CR			0x201
#define PATTERN_CR_CB			0x102

#define ROT_NAME			"sde_rotator"
#define ROT_MAX_LINE			4096
#define ROT_MAX_SIZE			8192
#define ROT_DEFAULT_FPS			60
#define ROT_MAX_FPS			240
#define ROT_TIMEOUT_MS			336

/* The interface of the msm-4.14 driver */
#define ROT_CID_SECURE			(V4L2_CID_USER_BASE + 0x1000)
#define ROT_CID_SECURE_CAMERA		(V4L2_CID_USER_BASE + 0x2000)

struct msm_sde_rotator_fence {
	__u32 index;
	__u32 type;
	__s32 fd;
	__u32 reserved[5];
};

struct msm_sde_rotator_comp_ratio {
	__u32 index;
	__u32 type;
	__u32 numer;
	__u32 denom;
	__u32 reserved[4];
};

#define VIDIOC_G_SDE_ROTATOR_FENCE \
	_IOWR('V', BASE_VIDIOC_PRIVATE + 10, struct msm_sde_rotator_fence)
#define VIDIOC_S_SDE_ROTATOR_FENCE \
	_IOWR('V', BASE_VIDIOC_PRIVATE + 11, struct msm_sde_rotator_fence)
#define VIDIOC_S_SDE_ROTATOR_COMP_RATIO \
	_IOWR('V', BASE_VIDIOC_PRIVATE + 13, struct msm_sde_rotator_comp_ratio)

/**
 * struct rot_format - memory layout of a YUV 4:2:0 format
 * @fourcc:	V4L2 pixel format
 * @reg:	bits common to the source and the destination format register
 * @pattern:	order of the chroma components
 * @bpp_num:	numerator of the bytes per luma sample of a line
 * @bpp_den:	denominator of the bytes per luma sample of a line
 * @w_align:	alignment of a line in samples
 * @y_rows:	alignment of the number of luma lines
 * @c_rows:	alignment of the number of chroma lines
 * @tile_w:	width in samples of the tile a UBWC metadata byte describes
 * @tile_h:	height in lines of the tile a UBWC metadata byte describes
 * @ten_bit:	10 bits per component
 * @planar:	three planes, supported only as the source
 */
struct rot_format {
	u32 fourcc;
	u32 reg;
	u32 pattern;
	u8 bpp_num;
	u8 bpp_den;
	u8 w_align;
	u8 y_rows;
	u8 c_rows;
	u8 tile_w;
	u8 tile_h;
	bool ten_bit;
	bool planar;
};

static const struct rot_format rot_formats[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.reg = FORMAT_YUV420 | FORMAT_SEMI_PLANAR | FORMAT_TIGHT,
		.pattern = PATTERN_CB_CR,
		.bpp_num = 1, .bpp_den = 1,
		.w_align = 1, .y_rows = 1, .c_rows = 1,
	}, {
		.fourcc = V4L2_PIX_FMT_NV21,
		.reg = FORMAT_YUV420 | FORMAT_SEMI_PLANAR | FORMAT_TIGHT,
		.pattern = PATTERN_CR_CB,
		.bpp_num = 1, .bpp_den = 1,
		.w_align = 1, .y_rows = 1, .c_rows = 1,
	}, {
		/* NV12 as Venus lays it out */
		.fourcc = v4l2_fourcc('Q', 'N', 'V', '2'),
		.reg = FORMAT_YUV420 | FORMAT_SEMI_PLANAR | FORMAT_TIGHT,
		.pattern = PATTERN_CB_CR,
		.bpp_num = 1, .bpp_den = 1,
		.w_align = 128, .y_rows = 32, .c_rows = 16,
	}, {
		/* NV21 as Venus lays it out */
		.fourcc = v4l2_fourcc('Q', 'N', 'V', '1'),
		.reg = FORMAT_YUV420 | FORMAT_SEMI_PLANAR | FORMAT_TIGHT,
		.pattern = PATTERN_CR_CB,
		.bpp_num = 1, .bpp_den = 1,
		.w_align = 128, .y_rows = 32, .c_rows = 16,
	}, {
		.fourcc = V4L2_PIX_FMT_P010,
		.reg = FORMAT_YUV420 | FORMAT_SEMI_PLANAR | FORMAT_ALIGN_MSB,
		.pattern = PATTERN_CB_CR,
		.bpp_num = 2, .bpp_den = 1,
		.w_align = 1, .y_rows = 1, .c_rows = 1,
		.ten_bit = true,
	}, {
		/* P010 as Venus lays it out */
		.fourcc = v4l2_fourcc('Q', 'P', '1', '0'),
		.reg = FORMAT_YUV420 | FORMAT_SEMI_PLANAR | FORMAT_ALIGN_MSB,
		.pattern = PATTERN_CB_CR,
		.bpp_num = 2, .bpp_den = 1,
		.w_align = 128, .y_rows = 32, .c_rows = 16,
		.ten_bit = true,
	}, {
		/* UBWC NV12 */
		.fourcc = v4l2_fourcc('Q', '1', '2', '8'),
		.reg = FORMAT_YUV420 | FORMAT_SEMI_PLANAR | FORMAT_TIGHT |
		       FORMAT_TILED,
		.pattern = PATTERN_CB_CR,
		.bpp_num = 1, .bpp_den = 1,
		.w_align = 128, .y_rows = 32, .c_rows = 32,
		.tile_w = 32, .tile_h = 8,
	}, {
		/* UBWC P010 */
		.fourcc = v4l2_fourcc('Q', '1', '2', 'B'),
		.reg = FORMAT_YUV420 | FORMAT_SEMI_PLANAR | FORMAT_ALIGN_MSB |
		       FORMAT_TILED,
		.pattern = PATTERN_CB_CR,
		.bpp_num = 2, .bpp_den = 1,
		.w_align = 128, .y_rows = 16, .c_rows = 16,
		.tile_w = 32, .tile_h = 4,
		.ten_bit = true,
	}, {
		/* UBWC NV12 with 10 bits, three samples in 32 bits */
		.fourcc = v4l2_fourcc('Q', '1', '2', 'A'),
		.reg = FORMAT_YUV420 | FORMAT_SEMI_PLANAR | FORMAT_TIGHT |
		       FORMAT_TILED,
		.pattern = PATTERN_CB_CR,
		.bpp_num = 4, .bpp_den = 3,
		.w_align = 192, .y_rows = 16, .c_rows = 16,
		.tile_w = 48, .tile_h = 4,
		.ten_bit = true,
	}, {
		/* YV12 with lines aligned to 16 bytes, last as it is no output */
		.fourcc = v4l2_fourcc('Y', 'U', '4', '2'),
		.reg = FORMAT_YUV420 | FORMAT_PLANAR,
		.pattern = PATTERN_CB_CR,
		.bpp_num = 1, .bpp_den = 1,
		.w_align = 16, .y_rows = 1, .c_rows = 1,
		.planar = true,
	},
};

struct rot_image {
	const struct rot_format *fmt;
	u32 width;
	u32 height;
	struct v4l2_rect rect;
	/* In the order of the address registers */
	u32 stride[4];
	u32 offset[4];
	u32 size;
};

struct rot_job {
	struct rot_image src;
	struct rot_image dst;
	bool hflip;
	bool vflip;
	bool rot90;
	/* 0 for none, 1 for 1.5, otherwise the factor */
	u32 downscale;
	u32 fps;
	unsigned long clk_rate;
	u32 bw_kbps;
};

struct rot_dev {
	struct device *dev;
	void __iomem *base;
	void __iomem *vbif;
	struct clk_bulk_data *clks;
	int num_clks;
	struct icc_path *mem_path;
	struct icc_path *reg_path;

	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;

	/* Serializes the ioctls and guards the totals */
	struct mutex lock;
	unsigned long clk_rate;
	u32 bw_kbps;

	/* Claimed by whoever completes the job, the interrupt or the timeout */
	struct rot_ctx *running;
	struct delayed_work timeout;
};

struct rot_ctx {
	struct v4l2_fh fh;
	struct rot_dev *rot;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *rotate;

	struct rot_image src;
	struct rot_image dst;
	struct v4l2_fract interval;

	/* Fixed while both queues are streaming */
	struct rot_job job;
	bool streaming;

	struct dma_fence *in_fence;
	struct dma_fence_cb in_fence_cb;
	struct work_struct in_fence_work;
	bool in_fence_pending;

	struct dma_fence *out_fence;
	u64 fence_context;
	u64 fence_seqno;
};

static struct rot_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct rot_ctx, fh);
}

static struct rot_image *rot_get_image(struct rot_ctx *ctx, u32 type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->src : &ctx->dst;
}

static const struct rot_format *rot_find_format(u32 type, u32 fourcc)
{
	for (int i = 0; i < ARRAY_SIZE(rot_formats); i++)
		if (rot_formats[i].fourcc == fourcc &&
		    (V4L2_TYPE_IS_OUTPUT(type) || !rot_formats[i].planar))
			return &rot_formats[i];

	return NULL;
}

static void rot_set_layout(struct rot_image *img)
{
	const struct rot_format *fmt = img->fmt;
	u32 y_stride = roundup(img->width, fmt->w_align) * fmt->bpp_num /
		       fmt->bpp_den;
	u32 c_stride = fmt->planar ? roundup(img->width / 2, fmt->w_align) :
				     y_stride;
	u32 y_size = y_stride * roundup(img->height, fmt->y_rows);
	u32 c_size = c_stride * roundup(img->height / 2, fmt->c_rows);

	memset(img->stride, 0, sizeof(img->stride));
	memset(img->offset, 0, sizeof(img->offset));
	img->stride[0] = y_stride;
	img->stride[1] = c_stride;

	if (fmt->tile_w) {
		u32 stride = ALIGN(DIV_ROUND_UP(img->width, fmt->tile_w), 64);
		u32 y_tiles = DIV_ROUND_UP(img->height, fmt->tile_h);
		u32 c_tiles = DIV_ROUND_UP(img->height / 2, fmt->tile_h);

		/* Luma metadata, luma, chroma metadata, chroma */
		img->stride[2] = stride;
		img->stride[3] = stride;
		img->offset[0] = ALIGN(stride * ALIGN(y_tiles, 16), SZ_4K);
		img->offset[3] = img->offset[0] + y_size;
		img->offset[1] = img->offset[3] +
				 ALIGN(stride * ALIGN(c_tiles, 16), SZ_4K);
		img->size = img->offset[1] + c_size;
		return;
	}

	img->offset[1] = y_size;
	img->size = y_size + c_size;
	if (fmt->planar) {
		img->stride[2] = c_stride;
		img->offset[2] = img->size;
		img->size += c_size;
	}
}

/* Returns 0 for no scaling, 1 for 1.5, otherwise the power of two */
static int rot_get_downscale(u32 in, u32 out)
{
	if (in == out)
		return 0;
	if (in * 2 == out * 3)
		return 1;
	if (in % out || !is_power_of_2(in / out) || in / out > 64)
		return -EINVAL;

	return in / out;
}

static int rot_prepare_job(struct rot_ctx *ctx)
{
	struct rot_job *job = &ctx->job;
	const struct rot_format *in = ctx->src.fmt, *out = ctx->dst.fmt;
	const struct v4l2_rect *src = &ctx->src.rect, *dst = &ctx->dst.rect;
	bool turn = ctx->rotate->cur.val >= 180;
	int scale_w, scale_h;
	u64 rate;

	job->src = ctx->src;
	job->dst = ctx->dst;
	job->hflip = ctx->hflip->cur.val ^ turn;
	job->vflip = ctx->vflip->cur.val ^ turn;
	job->rot90 = ctx->rotate->cur.val % 180;

	/* There is no conversion of the component depth or packing */
	if (in->ten_bit != out->ten_bit || (in->reg ^ out->reg) & FORMAT_TIGHT)
		return -EINVAL;

	if (src->width > ROT_MAX_LINE)
		return -EINVAL;

	/* Compressed images are only written from their first tile on */
	if (out->tile_w && (dst->left || dst->top))
		return -EINVAL;

	scale_w = rot_get_downscale(src->width,
				    job->rot90 ? dst->height : dst->width);
	scale_h = rot_get_downscale(src->height,
				    job->rot90 ? dst->width : dst->height);
	if (scale_w < 0 || scale_w != scale_h)
		return -EINVAL;
	if (out->tile_w && scale_w > (out->ten_bit ? 2 : 4))
		return -EINVAL;
	job->downscale = scale_w;

	job->fps = ROT_DEFAULT_FPS;
	if (ctx->interval.numerator)
		job->fps = clamp(ctx->interval.denominator /
				 ctx->interval.numerator, 1, ROT_MAX_FPS);

	/*
	 * 3.6 pixels per clock with a margin of 5%, less 270 us of overhead
	 * per frame
	 */
	rate = (u64)job->src.width * job->src.height * job->fps;
	job->clk_rate = div_u64(rate * 8750, 3 * (10000 - 27 * job->fps));
	job->bw_kbps = div_u64((u64)(job->src.size + job->dst.size) * job->fps,
			       1000);

	return 0;
}

static u32 rot_pack(u32 low, u32 high)
{
	return low | high << 16;
}

static u32 rot_cdp(const struct rot_format *fmt)
{
	return CDP_ENABLE | CDP_PRELOAD_AHEAD_64 |
	       (fmt->tile_w ? CDP_UBWC_META | CDP_TILE_AMORTIZE : 0);
}

static void rot_write_planes(struct rot_dev *rot, const struct rot_image *img,
			     dma_addr_t addr, u32 addr_reg, u32 stride_reg)
{
	for (int i = 0; i < ARRAY_SIZE(img->offset); i++)
		writel_relaxed(img->stride[i] ? addr + img->offset[i] : 0,
			       rot->base + addr_reg + 4 * i);
	writel_relaxed(rot_pack(img->stride[0], img->stride[1]),
		       rot->base + stride_reg);
	writel_relaxed(rot_pack(img->stride[2], img->stride[3]),
		       rot->base + stride_reg + 4);
}

static void rot_setup_source(struct rot_dev *rot, const struct rot_job *job,
			     dma_addr_t addr)
{
	const struct rot_image *img = &job->src;
	const struct rot_format *fmt = img->fmt;
	void __iomem *base = rot->base;
	u32 size = rot_pack(img->rect.width, img->rect.height);
	u32 pos = rot_pack(img->rect.left, img->rect.top);
	u32 val;

	writel_relaxed(size, base + SSPP_SRC_SIZE);
	writel_relaxed(0, base + SSPP_SRC_IMG_SIZE);
	writel_relaxed(pos, base + SSPP_SRC_XY);
	writel_relaxed(size, base + SSPP_OUT_SIZE);
	writel_relaxed(pos, base + SSPP_OUT_XY);
	rot_write_planes(rot, img, addr, SSPP_SRC_ADDR(0), SSPP_SRC_YSTRIDE0);
	writel_relaxed(0, base + SSPP_TILE_FRAME_SIZE);

	val = fmt->reg;
	if (job->rot90)
		val |= SSPP_SRC_FORMAT_ROT90;
	if (fmt->ten_bit)
		val |= SSPP_SRC_FORMAT_10BIT;
	writel_relaxed(val, base + SSPP_SRC_FORMAT);
	writel_relaxed(fmt->pattern, base + SSPP_SRC_UNPACK_PATTERN);

	val = SSPP_SRC_OP_MODE_PE_OVERRIDE;
	if (fmt->tile_w)
		val |= SSPP_SRC_OP_MODE_UBWC;
	if (job->hflip)
		val |= SSPP_SRC_OP_MODE_HFLIP;
	if (job->vflip)
		val |= SSPP_SRC_OP_MODE_VFLIP;
	writel_relaxed(val, base + SSPP_SRC_OP_MODE);

	/* Blocks of 128 pixels, or 96 for three samples per word */
	val = SSPP_FETCH_CONFIG_DEFAULT | SSPP_FETCH_CONFIG_BANK;
	if (fmt->bpp_den == 3)
		val |= SSPP_FETCH_CONFIG_BLOCK_96;
	if (job->downscale == 1)
		val |= SSPP_FETCH_CONFIG_EXT;
	writel_relaxed(val, base + SSPP_FETCH_CONFIG);
	writel_relaxed(BIT(30), base + SSPP_UBWC_STATIC_CTRL);
	writel_relaxed(0, base + SSPP_SRC_ADDR_SW_STATUS);

	writel_relaxed(rot_cdp(fmt), base + SSPP_CDP_CNTL);
	writel_relaxed(0, base + SSPP_CREQ_LUT);
	writel_relaxed(0, base + SSPP_CREQ_LUT_0);
	writel_relaxed(0, base + SSPP_CREQ_LUT_1);
	writel_relaxed(0, base + SSPP_DANGER_LUT);
	writel_relaxed(0xffff, base + SSPP_SAFE_LUT);
}

static void rot_setup_destination(struct rot_dev *rot,
				  const struct rot_job *job, dma_addr_t addr)
{
	const struct rot_image *img = &job->dst;
	const struct rot_format *fmt = img->fmt;
	const struct v4l2_rect *src = &job->src.rect;
	void __iomem *base = rot->base;
	u32 val;

	writel_relaxed(fmt->reg | (fmt->ten_bit ? WB_DST_FORMAT_10BIT : 0),
		       base + WB_DST_FORMAT);
	writel_relaxed(fmt->tile_w ? WB_DST_OP_MODE_UBWC : 0,
		       base + WB_DST_OP_MODE);
	writel_relaxed(fmt->pattern, base + WB_DST_PACK_PATTERN);
	rot_write_planes(rot, img, addr, WB_DST_ADDR(0), WB_DST_YSTRIDE0);
	writel_relaxed(rot_pack(img->width, img->height),
		       base + WB_OUT_IMG_SIZE);
	writel_relaxed(rot_pack(img->rect.width, img->rect.height),
		       base + WB_OUT_SIZE);
	writel_relaxed(rot_pack(img->rect.left, img->rect.top),
		       base + WB_OUT_XY);
	writel_relaxed(0, base + WB_DST_ADDR_SW_STATUS);
	writel_relaxed(rot_pack(job->downscale, job->downscale),
		       base + ROTTOP_DNSC);

	/* Full lines in whole bursts need no partial writes */
	val = WB_DST_WRITE_CONFIG_BANK;
	if (!fmt->tile_w && img->rect.width == img->width &&
	    IS_ALIGNED(img->stride[0], 32))
		val |= WB_DST_WRITE_CONFIG_FULL;
	writel_relaxed(val, base + WB_DST_WRITE_CONFIG);
	writel_relaxed(0, base + WB_SYS_CACHE_MODE);
	writel_relaxed(ROTTOP_OP_MODE_ENABLE |
		       (job->rot90 ? ROTTOP_OP_MODE_ROT90 : 0),
		       base + ROTTOP_OP_MODE);

	writel_relaxed(rot_cdp(fmt), base + WB_CDP_CNTL);
	writel_relaxed(0, base + WB_CREQ_LUT_0);
	writel_relaxed(0, base + WB_CREQ_LUT_1);
	writel_relaxed(0, base + WB_DANGER_LUT);
	writel_relaxed(0xffff, base + WB_SAFE_LUT);

	/*
	 * Spread the writes of a 4K frame over 12 ms, in bytes per tick of the
	 * 19.2 MHz clock, unless the frame rate leaves no time for that.
	 */
	val = 0;
	if (src->width * src->height >= 3840 * 2160 && job->fps <= 30) {
		val = img->rect.width * img->rect.height * 3 / 2 / 230400;
		val = WB_TRAFFIC_SHAPER_ENABLE | clamp(val, 1, 255);
	}
	writel_relaxed(val, base + WB_TRAFFIC_SHAPER);
}

static void rot_halt_client(struct rot_dev *rot, u32 xin)
{
	u32 val;

	writel_relaxed(BIT(xin), rot->vbif + VBIF_XIN_HALT_CTRL0);
	if (readl_poll_timeout(rot->vbif + VBIF_XIN_HALT_CTRL1, val,
			       val & BIT(xin), 10, 4000))
		dev_warn(rot->dev, "client %u does not halt\n", xin);
	writel_relaxed(0, rot->vbif + VBIF_XIN_HALT_CTRL0);
}

/* Leave memory bandwidth to the display when there is time to spare */
static void rot_limit_requests(struct rot_dev *rot, const struct rot_job *job)
{
	u64 rate = (u64)job->src.width * job->src.height * job->fps;
	u32 limit = 32;

	if (rate <= 1920 * 1088 * 30)
		limit = 2;
	else if (rate <= 1920 * 1088 * 60)
		limit = 4;

	writel_relaxed(limit << (8 * XIN_SSPP), rot->vbif + VBIF_RD_LIM_CONF);
	rot_halt_client(rot, XIN_SSPP);
	writel_relaxed(limit << (8 * XIN_WB), rot->vbif + VBIF_WR_LIM_CONF);
	rot_halt_client(rot, XIN_WB);
}

static void rot_finish_job(struct rot_ctx *ctx, enum vb2_buffer_state state)
{
	struct rot_dev *rot = ctx->rot;

	if (state == VB2_BUF_STATE_ERROR)
		dma_fence_set_error(ctx->out_fence, -EIO);
	dma_fence_signal(ctx->out_fence);

	pm_runtime_put_autosuspend(rot->dev);
	v4l2_m2m_buf_done_and_job_finish(rot->m2m_dev, ctx->fh.m2m_ctx, state);
}

static irqreturn_t rot_irq(int irq, void *data)
{
	struct rot_dev *rot = data;
	struct rot_ctx *ctx;

	if (!(readl_relaxed(rot->base + ROTTOP_INTR_STATUS) & ROTTOP_INTR_DONE))
		return IRQ_NONE;

	writel(ROTTOP_INTR_DONE, rot->base + ROTTOP_INTR_CLEAR);

	ctx = xchg(&rot->running, NULL);
	if (ctx) {
		cancel_delayed_work(&rot->timeout);
		rot_finish_job(ctx, VB2_BUF_STATE_DONE);
	}

	return IRQ_HANDLED;
}

static void rot_timeout(struct work_struct *work)
{
	struct rot_dev *rot = container_of(work, struct rot_dev, timeout.work);
	struct rot_ctx *ctx = xchg(&rot->running, NULL);

	if (!ctx)
		return;

	dev_err(rot->dev, "job failed, status %#x, ubwc %#x %#x\n",
		readl_relaxed(rot->base + ROTTOP_STATUS),
		readl_relaxed(rot->base + SSPP_UBWC_ERROR_STATUS),
		readl_relaxed(rot->base + WB_UBWC_ERROR_STATUS));

	writel(1, rot->base + ROTTOP_SW_RESET_OVERRIDE);
	usleep_range(10000, 20000);
	writel_relaxed(0, rot->base + ROTTOP_OP_MODE);
	writel(0, rot->base + ROTTOP_SW_RESET_OVERRIDE);
	rot_halt_client(rot, XIN_SSPP);
	rot_halt_client(rot, XIN_WB);
	writel(ROTTOP_INTR_DONE, rot->base + ROTTOP_INTR_CLEAR);

	rot_finish_job(ctx, VB2_BUF_STATE_ERROR);
}

static void rot_device_run(void *priv)
{
	struct rot_ctx *ctx = priv;
	struct rot_dev *rot = ctx->rot;
	struct rot_job *job = &ctx->job;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	int ret;

	pm_runtime_get_noresume(rot->dev);
	ret = pm_runtime_resume(rot->dev);
	if (ret >= 0)
		ret = icc_set_bw(rot->mem_path, READ_ONCE(rot->bw_kbps), 0);
	if (!ret)
		ret = dev_pm_opp_set_rate(rot->dev, READ_ONCE(rot->clk_rate));
	if (ret) {
		dev_err(rot->dev, "power up failed: %d\n", ret);
		rot_finish_job(ctx, VB2_BUF_STATE_ERROR);
		return;
	}

	writel_relaxed(0, rot->base + ROTTOP_START_CTRL);
	rot_setup_source(rot, job, vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0));
	rot_setup_destination(rot, job,
			      vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0));
	rot_limit_requests(rot, job);

	/* A timeout that lost to the interrupt must not claim this job */
	cancel_delayed_work_sync(&rot->timeout);
	WRITE_ONCE(rot->running, ctx);
	schedule_delayed_work(&rot->timeout, msecs_to_jiffies(ROT_TIMEOUT_MS));
	writel(1, rot->base + ROTTOP_START_CTRL);
}

static int rot_job_ready(void *priv)
{
	struct rot_ctx *ctx = priv;

	return !READ_ONCE(ctx->in_fence_pending);
}

static const struct v4l2_m2m_ops rot_m2m_ops = {
	.device_run = rot_device_run,
	.job_ready = rot_job_ready,
};

static const char *rot_fence_get_driver_name(struct dma_fence *fence)
{
	return ROT_NAME;
}

static const char *rot_fence_get_timeline_name(struct dma_fence *fence)
{
	return ROT_NAME;
}

static const struct dma_fence_ops rot_fence_ops = {
	.get_driver_name = rot_fence_get_driver_name,
	.get_timeline_name = rot_fence_get_timeline_name,
};

static void rot_in_fence_work(struct work_struct *work)
{
	struct rot_ctx *ctx = container_of(work, struct rot_ctx, in_fence_work);

	v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
}

static void rot_in_fence_signaled(struct dma_fence *fence,
				  struct dma_fence_cb *cb)
{
	struct rot_ctx *ctx = container_of(cb, struct rot_ctx, in_fence_cb);

	WRITE_ONCE(ctx->in_fence_pending, false);
	schedule_work(&ctx->in_fence_work);
}

/* Takes over the reference to the fence, NULL for a buffer that is ready */
static void rot_set_in_fence(struct rot_ctx *ctx, struct dma_fence *fence)
{
	if (ctx->in_fence) {
		dma_fence_remove_callback(ctx->in_fence, &ctx->in_fence_cb);
		dma_fence_put(ctx->in_fence);
	}

	ctx->in_fence = fence;
	WRITE_ONCE(ctx->in_fence_pending, !!fence);
	if (fence && dma_fence_add_callback(fence, &ctx->in_fence_cb,
					    rot_in_fence_signaled))
		WRITE_ONCE(ctx->in_fence_pending, false);
}

static int rot_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	*nplanes = 1;
	sizes[0] = rot_get_image(vb2_get_drv_priv(q), q->type)->size;

	return 0;
}

static int rot_buf_prepare(struct vb2_buffer *vb)
{
	struct rot_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct dma_fence *fence;

	if (vb2_plane_size(vb, 0) < rot_get_image(ctx, vb->type)->size)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		return 0;

	fence = kzalloc_obj(*fence);
	if (!fence)
		return -ENOMEM;

	dma_fence_init(fence, &rot_fence_ops, NULL, ctx->fence_context,
		       ++ctx->fence_seqno);
	ctx->out_fence = fence;

	return 0;
}

static void rot_buf_finish(struct vb2_buffer *vb)
{
	struct rot_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		return;

	if (!dma_fence_is_signaled(ctx->out_fence)) {
		dma_fence_set_error(ctx->out_fence, -ECANCELED);
		dma_fence_signal(ctx->out_fence);
	}
	dma_fence_put(ctx->out_fence);
	ctx->out_fence = NULL;
}

static void rot_buf_queue(struct vb2_buffer *vb)
{
	struct rot_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void rot_return_buffer(struct rot_ctx *ctx, u32 type,
			      enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *buf;

	if (V4L2_TYPE_IS_OUTPUT(type))
		buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	else
		buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (buf)
		v4l2_m2m_buf_done(buf, state);
}

static int rot_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct rot_ctx *ctx = vb2_get_drv_priv(q);
	struct rot_dev *rot = ctx->rot;
	struct vb2_queue *other;
	int ret;

	other = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
				V4L2_TYPE_IS_OUTPUT(q->type) ?
				V4L2_BUF_TYPE_VIDEO_CAPTURE :
				V4L2_BUF_TYPE_VIDEO_OUTPUT);
	if (!vb2_is_streaming(other))
		return 0;

	ret = rot_prepare_job(ctx);
	if (ret) {
		rot_return_buffer(ctx, q->type, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	WRITE_ONCE(rot->clk_rate, rot->clk_rate + ctx->job.clk_rate);
	WRITE_ONCE(rot->bw_kbps, rot->bw_kbps + ctx->job.bw_kbps);
	ctx->streaming = true;

	return 0;
}

static void rot_stop_streaming(struct vb2_queue *q)
{
	struct rot_ctx *ctx = vb2_get_drv_priv(q);
	struct rot_dev *rot = ctx->rot;

	if (ctx->streaming) {
		WRITE_ONCE(rot->clk_rate, rot->clk_rate - ctx->job.clk_rate);
		WRITE_ONCE(rot->bw_kbps, rot->bw_kbps - ctx->job.bw_kbps);
		ctx->streaming = false;
	}

	if (V4L2_TYPE_IS_OUTPUT(q->type))
		rot_set_in_fence(ctx, NULL);
	rot_return_buffer(ctx, q->type, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops rot_vb2_ops = {
	.queue_setup = rot_queue_setup,
	.buf_prepare = rot_buf_prepare,
	.buf_finish = rot_buf_finish,
	.buf_queue = rot_buf_queue,
	.start_streaming = rot_start_streaming,
	.stop_streaming = rot_stop_streaming,
};

static int rot_queue_init(void *priv, struct vb2_queue *src,
			  struct vb2_queue *dst)
{
	struct rot_ctx *ctx = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src->allow_zero_bytesused = 1;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

	for (struct vb2_queue *q = src; q; q = q == src ? dst : NULL) {
		q->io_modes = VB2_DMABUF;
		q->drv_priv = ctx;
		q->ops = &rot_vb2_ops;
		q->mem_ops = &vb2_dma_contig_memops;
		q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->rot->lock;
		q->dev = ctx->rot->dev;

		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}

	return 0;
}

static int rot_querycap(struct file *file, void *priv,
			struct v4l2_capability *cap)
{
	strscpy(cap->driver, ROT_NAME);
	strscpy(cap->card, ROT_NAME);

	return 0;
}

static int rot_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(rot_formats) ||
	    !rot_find_format(f->type, rot_formats[f->index].fourcc))
		return -EINVAL;

	f->pixelformat = rot_formats[f->index].fourcc;
	snprintf(f->description, sizeof(f->description), "%p4cc",
		 &f->pixelformat);

	return 0;
}

static void rot_fill_pix(const struct rot_image *img,
			 struct v4l2_pix_format *pix)
{
	pix->width = img->width;
	pix->height = img->height;
	pix->pixelformat = img->fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = img->stride[0];
	pix->sizeimage = img->size;
}

static int rot_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	rot_fill_pix(rot_get_image(file_to_ctx(file), f->type), &f->fmt.pix);

	return 0;
}

static int rot_set_image(struct v4l2_format *f, struct rot_image *img)
{
	const struct rot_format *fmt;

	fmt = rot_find_format(f->type, f->fmt.pix.pixelformat);
	if (!fmt)
		return -EINVAL;

	img->fmt = fmt;
	img->width = round_up(clamp(f->fmt.pix.width, 2, ROT_MAX_SIZE), 2);
	img->height = round_up(clamp(f->fmt.pix.height, 2, ROT_MAX_SIZE), 2);
	img->rect = (struct v4l2_rect){ 0, 0, img->width, img->height };
	rot_set_layout(img);
	rot_fill_pix(img, &f->fmt.pix);

	return 0;
}

static int rot_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct rot_image img;

	return rot_set_image(f, &img);
}

static int rot_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct rot_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *q = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);

	/* The HAL keeps the old buffers until its next VIDIOC_REQBUFS. */
	if (vb2_is_streaming(q) || q->queued_count)
		return -EBUSY;

	return rot_set_image(f, rot_get_image(ctx, f->type));
}

static bool rot_is_selection(const struct v4l2_selection *s)
{
	return s->target == (V4L2_TYPE_IS_OUTPUT(s->type) ?
			     V4L2_SEL_TGT_CROP : V4L2_SEL_TGT_COMPOSE);
}

static int rot_g_selection(struct file *file, void *priv,
			   struct v4l2_selection *s)
{
	if (!rot_is_selection(s))
		return -EINVAL;

	s->r = rot_get_image(file_to_ctx(file), s->type)->rect;

	return 0;
}

static int rot_s_selection(struct file *file, void *priv,
			   struct v4l2_selection *s)
{
	struct rot_image *img = rot_get_image(file_to_ctx(file), s->type);
	const struct v4l2_rect *r = &s->r;

	if (!rot_is_selection(s))
		return -EINVAL;

	/* The chroma is subsampled both ways */
	if ((r->left | r->top | r->width | r->height) & 1 ||
	    r->left < 0 || r->top < 0 || !r->width || !r->height ||
	    r->width > img->width || r->left > img->width - r->width ||
	    r->height > img->height || r->top > img->height - r->height)
		return -EINVAL;

	img->rect = *r;

	return 0;
}

static int rot_g_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	if (!V4L2_TYPE_IS_OUTPUT(a->type))
		return -EINVAL;

	a->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.output.timeperframe = file_to_ctx(file)->interval;

	return 0;
}

static int rot_s_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	if (!V4L2_TYPE_IS_OUTPUT(a->type))
		return -EINVAL;

	file_to_ctx(file)->interval = a->parm.output.timeperframe;

	return rot_g_parm(file, priv, a);
}

/*
 * The HAL passes the descriptor of the dma-buf in the user pointer and expects
 * to find it there again.
 */
static int rot_reqbufs(struct file *file, void *priv,
		       struct v4l2_requestbuffers *rb)
{
	int ret;

	if (rb->memory != V4L2_MEMORY_USERPTR)
		return -EINVAL;

	/* The fences of a context belong to the only buffer of each queue */
	rb->count = min(rb->count, 1);
	rb->memory = V4L2_MEMORY_DMABUF;
	ret = v4l2_m2m_ioctl_reqbufs(file, priv, rb);
	rb->memory = V4L2_MEMORY_USERPTR;

	return ret;
}

static void rot_show_userptr(struct v4l2_buffer *b)
{
	b->memory = V4L2_MEMORY_USERPTR;
	b->m.userptr = b->m.fd;
}

static int rot_querybuf(struct file *file, void *priv, struct v4l2_buffer *b)
{
	int ret = v4l2_m2m_ioctl_querybuf(file, priv, b);

	rot_show_userptr(b);

	return ret;
}

static int rot_qbuf(struct file *file, void *priv, struct v4l2_buffer *b)
{
	int ret;

	if (b->memory != V4L2_MEMORY_USERPTR)
		return -EINVAL;

	b->memory = V4L2_MEMORY_DMABUF;
	b->m.fd = b->m.userptr;
	/* The size of the dma-buf counts, not what the HAL believes it to be */
	b->length = 0;
	b->bytesused = 0;
	ret = v4l2_m2m_ioctl_qbuf(file, priv, b);
	rot_show_userptr(b);

	return ret;
}

static int rot_dqbuf(struct file *file, void *priv, struct v4l2_buffer *b)
{
	int ret = v4l2_m2m_ioctl_dqbuf(file, priv, b);

	rot_show_userptr(b);

	return ret;
}

static int rot_get_out_fence(struct rot_ctx *ctx,
			     struct msm_sde_rotator_fence *arg)
{
	struct sync_file *sync_file;
	int fd;

	if (!V4L2_TYPE_IS_CAPTURE(arg->type) || arg->index || !ctx->out_fence)
		return -EINVAL;

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0)
		return fd;

	sync_file = sync_file_create(ctx->out_fence);
	if (!sync_file) {
		put_unused_fd(fd);
		return -ENOMEM;
	}

	fd_install(fd, sync_file->file);
	arg->fd = fd;

	return 0;
}

static int rot_put_in_fence(struct rot_ctx *ctx,
			    const struct msm_sde_rotator_fence *arg)
{
	struct dma_fence *fence = NULL;

	if (!V4L2_TYPE_IS_OUTPUT(arg->type) || arg->index)
		return -EINVAL;

	if (arg->fd >= 0) {
		fence = sync_file_get_fence(arg->fd);
		if (!fence)
			return -EINVAL;
	}
	rot_set_in_fence(ctx, fence);

	return 0;
}

static long rot_private_ioctl(struct file *file, void *priv, bool valid_prio,
			      unsigned int cmd, void *arg)
{
	switch (cmd) {
	case VIDIOC_G_SDE_ROTATOR_FENCE:
		return rot_get_out_fence(file_to_ctx(file), arg);
	case VIDIOC_S_SDE_ROTATOR_FENCE:
		return rot_put_in_fence(file_to_ctx(file), arg);
	case VIDIOC_S_SDE_ROTATOR_COMP_RATIO:
		/* Bandwidth is requested for the uncompressed size */
		return 0;
	default:
		return -ENOTTY;
	}
}

static const struct v4l2_ioctl_ops rot_ioctl_ops = {
	.vidioc_querycap = rot_querycap,
	.vidioc_enum_fmt_vid_cap = rot_enum_fmt,
	.vidioc_enum_fmt_vid_out = rot_enum_fmt,
	.vidioc_g_fmt_vid_cap = rot_g_fmt,
	.vidioc_g_fmt_vid_out = rot_g_fmt,
	.vidioc_try_fmt_vid_cap = rot_try_fmt,
	.vidioc_try_fmt_vid_out = rot_try_fmt,
	.vidioc_s_fmt_vid_cap = rot_s_fmt,
	.vidioc_s_fmt_vid_out = rot_s_fmt,
	.vidioc_g_selection = rot_g_selection,
	.vidioc_s_selection = rot_s_selection,
	.vidioc_g_parm = rot_g_parm,
	.vidioc_s_parm = rot_s_parm,
	.vidioc_reqbufs = rot_reqbufs,
	.vidioc_querybuf = rot_querybuf,
	.vidioc_qbuf = rot_qbuf,
	.vidioc_dqbuf = rot_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_default = rot_private_ioctl,
};

/* The secure context bank of the rotator is not available */
static int rot_try_secure(struct v4l2_ctrl *ctrl)
{
	return ctrl->val ? -EINVAL : 0;
}

static const struct v4l2_ctrl_ops rot_secure_ops = {
	.try_ctrl = rot_try_secure,
};

static const struct v4l2_ctrl_config rot_secure_ctrls[] = {
	{
		.ops = &rot_secure_ops,
		.id = ROT_CID_SECURE,
		.name = "Secure",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.max = 1,
		.step = 1,
	}, {
		.ops = &rot_secure_ops,
		.id = ROT_CID_SECURE_CAMERA,
		.name = "Secure Camera",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.max = 1,
		.step = 1,
	},
};

static int rot_open(struct file *file)
{
	struct rot_dev *rot = video_drvdata(file);
	struct v4l2_format f = {
		.fmt.pix = {
			.width = 640,
			.height = 480,
			.pixelformat = V4L2_PIX_FMT_NV12,
		},
	};
	struct rot_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->rot = rot;
	ctx->fence_context = dma_fence_context_alloc(1);
	INIT_WORK(&ctx->in_fence_work, rot_in_fence_work);
	rot_set_image(&f, &ctx->src);
	ctx->dst = ctx->src;

	v4l2_ctrl_handler_init(&ctx->ctrls, 5);
	ctx->hflip = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_HFLIP,
				       0, 1, 1, 0);
	ctx->vflip = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_VFLIP,
				       0, 1, 1, 0);
	ctx->rotate = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_ROTATE,
					0, 270, 90, 0);
	for (int i = 0; i < ARRAY_SIZE(rot_secure_ctrls); i++)
		v4l2_ctrl_new_custom(&ctx->ctrls, &rot_secure_ctrls[i], NULL);
	ret = ctx->ctrls.error;
	if (ret)
		goto err_free_ctrls;

	v4l2_fh_init(&ctx->fh, &rot->vdev);
	ctx->fh.ctrl_handler = &ctx->ctrls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(rot->m2m_dev, ctx, rot_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_exit_fh;
	}
	v4l2_fh_add(&ctx->fh, file);

	return 0;

err_exit_fh:
	v4l2_fh_exit(&ctx->fh);
err_free_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return ret;
}

static int rot_release(struct file *file)
{
	struct rot_ctx *ctx = file_to_ctx(file);
	struct rot_dev *rot = ctx->rot;

	mutex_lock(&rot->lock);
	rot_set_in_fence(ctx, NULL);
	cancel_work_sync(&ctx->in_fence_work);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&rot->lock);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations rot_fops = {
	.owner = THIS_MODULE,
	.open = rot_open,
	.release = rot_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
};

/* Read by the display HAL */
static ssize_t caps_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	return sysfs_emit(buf, "min_downscale=1.5\n"
			       "downscale_compression=1\n"
			       "max_line_width=%d\n", ROT_MAX_LINE);
}
static DEVICE_ATTR_RO(caps);

static struct attribute *rot_attrs[] = {
	&dev_attr_caps.attr,
	NULL
};
ATTRIBUTE_GROUPS(rot);

static int rot_runtime_suspend(struct device *dev)
{
	struct rot_dev *rot = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(rot->num_clks, rot->clks);
	icc_set_bw(rot->mem_path, 0, 0);
	icc_set_bw(rot->reg_path, 0, 0);

	return 0;
}

static int rot_runtime_resume(struct device *dev)
{
	struct rot_dev *rot = dev_get_drvdata(dev);
	int ret;

	ret = icc_set_bw(rot->reg_path, 0, 76800);
	if (ret)
		return ret;

	ret = clk_bulk_prepare_enable(rot->num_clks, rot->clks);
	if (ret) {
		icc_set_bw(rot->reg_path, 0, 0);
		return ret;
	}

	/* Write-back cacheable, priority 3 at every level, for both clients */
	writel_relaxed(0x33, rot->vbif + VBIF_OUT_AXI_AMEMTYPE_CONF0);
	for (int i = 0; i < 8; i++) {
		writel_relaxed(0x33, rot->vbif + VBIF_QOS_RP_REMAP(i));
		writel_relaxed(0x33, rot->vbif + VBIF_QOS_LVL_REMAP(i));
	}
	writel_relaxed(BIT(XIN_WB), rot->vbif + VBIF_WRITE_GATHER_EN);
	writel_relaxed(ROTTOP_INTR_DONE, rot->base + ROTTOP_INTR_EN);

	return 0;
}

static int rot_suspend(struct device *dev)
{
	struct rot_dev *rot = dev_get_drvdata(dev);

	v4l2_m2m_suspend(rot->m2m_dev);

	return pm_runtime_force_suspend(dev);
}

static int rot_resume(struct device *dev)
{
	struct rot_dev *rot = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	v4l2_m2m_resume(rot->m2m_dev);

	return ret;
}

static const struct dev_pm_ops rot_pm_ops = {
	RUNTIME_PM_OPS(rot_runtime_suspend, rot_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(rot_suspend, rot_resume)
};

static int rot_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct video_device *vdev;
	struct rot_dev *rot;
	int irq, ret;

	rot = devm_kzalloc(dev, sizeof(*rot), GFP_KERNEL);
	if (!rot)
		return -ENOMEM;

	rot->dev = dev;
	platform_set_drvdata(pdev, rot);
	INIT_DELAYED_WORK(&rot->timeout, rot_timeout);

	ret = devm_mutex_init(dev, &rot->lock);
	if (ret)
		return ret;

	rot->base = devm_platform_ioremap_resource_byname(pdev, "rot");
	if (IS_ERR(rot->base))
		return PTR_ERR(rot->base);

	rot->vbif = devm_platform_ioremap_resource_byname(pdev, "vbif");
	if (IS_ERR(rot->vbif))
		return PTR_ERR(rot->vbif);

	rot->num_clks = devm_clk_bulk_get_all(dev, &rot->clks);
	if (rot->num_clks < 0)
		return dev_err_probe(dev, rot->num_clks, "no clocks\n");

	rot->mem_path = devm_of_icc_get(dev, "rot-mem");
	if (IS_ERR(rot->mem_path))
		return dev_err_probe(dev, PTR_ERR(rot->mem_path),
				     "no memory path\n");

	rot->reg_path = devm_of_icc_get(dev, "cpu-cfg");
	if (IS_ERR(rot->reg_path))
		return dev_err_probe(dev, PTR_ERR(rot->reg_path),
				     "no register path\n");

	ret = devm_pm_opp_set_clkname(dev, "core");
	if (ret)
		return ret;

	ret = devm_pm_opp_of_add_table(dev);
	if (ret)
		return dev_err_probe(dev, ret, "invalid OPP table\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, rot_irq, 0, ROT_NAME, rot);
	if (ret)
		return ret;

	ret = v4l2_device_register(dev, &rot->v4l2_dev);
	if (ret)
		return ret;

	rot->m2m_dev = v4l2_m2m_init(&rot_m2m_ops);
	if (IS_ERR(rot->m2m_dev)) {
		ret = PTR_ERR(rot->m2m_dev);
		goto err_unregister_v4l2;
	}

	pm_runtime_set_autosuspend_delay(dev, 50);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	vdev = &rot->vdev;
	strscpy(vdev->name, ROT_NAME);
	vdev->fops = &rot_fops;
	vdev->ioctl_ops = &rot_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = &rot->v4l2_dev;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	vdev->lock = &rot->lock;
	/* S_CROP selects the area to read and the area to write */
	set_bit(V4L2_FL_QUIRK_INVERTED_CROP, &vdev->flags);
	video_set_drvdata(vdev, rot);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_disable_pm;

	return 0;

err_disable_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	v4l2_m2m_release(rot->m2m_dev);
err_unregister_v4l2:
	v4l2_device_unregister(&rot->v4l2_dev);
	return ret;
}

static void rot_remove(struct platform_device *pdev)
{
	struct rot_dev *rot = platform_get_drvdata(pdev);

	video_unregister_device(&rot->vdev);
	cancel_delayed_work_sync(&rot->timeout);
	pm_runtime_dont_use_autosuspend(rot->dev);
	pm_runtime_disable(rot->dev);
	v4l2_m2m_release(rot->m2m_dev);
	v4l2_device_unregister(&rot->v4l2_dev);
}

static const struct of_device_id rot_of_match[] = {
	{ .compatible = "qcom,sm8150-sde-rotator" },
	{ }
};
MODULE_DEVICE_TABLE(of, rot_of_match);

static struct platform_driver rot_driver = {
	.probe = rot_probe,
	.remove = rot_remove,
	.driver = {
		.name = "qcom-sde-rotator",
		.of_match_table = rot_of_match,
		.pm = pm_ptr(&rot_pm_ops),
		.dev_groups = rot_groups,
	},
};
module_platform_driver(rot_driver);

MODULE_DESCRIPTION("Qualcomm SM8150 display rotator driver");
MODULE_LICENSE("GPL");
