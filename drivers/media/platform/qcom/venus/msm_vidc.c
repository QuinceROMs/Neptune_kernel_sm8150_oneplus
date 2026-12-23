// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/dma-buf.h>
#include <linux/log2.h>
#include <linux/math.h>
#include <linux/overflow.h>
#include <linux/pm_runtime.h>
#include <linux/poll.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "core.h"
#include "msm_vidc.h"

#define VIDC_MSM_PIX_FMT_NV12_UBWC	v4l2_fourcc('Q', '1', '2', '8')
#define VIDC_MSM_PIX_FMT_TP10_UBWC	v4l2_fourcc('Q', '1', '2', 'A')
#define VIDC_MSM_PIX_FMT_P010		v4l2_fourcc('Q', 'P', '1', '0')

static ssize_t link_name_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	return sysfs_emit(buf, "%s", to_video_device(dev)->name);
}
static DEVICE_ATTR_RO(link_name);

static struct attribute *venus_msm_attrs[] = {
	&dev_attr_link_name.attr,
	NULL,
};
ATTRIBUTE_GROUPS(venus_msm);

int venus_msm_register_device(struct video_device *vdev, bool encoder)
{
	strscpy(vdev->name, encoder ? "venus_enc" : "venus_dec", sizeof(vdev->name));
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE |
			    V4L2_CAP_VIDEO_OUTPUT_MPLANE | V4L2_CAP_STREAMING;
	vdev->dev.groups = venus_msm_groups;
	set_bit(V4L2_FL_QUIRK_INVERTED_CROP, &vdev->flags);

	return video_register_device(vdev, VFL_TYPE_VIDEO, encoder ? 33 : 32);
}
EXPORT_SYMBOL_GPL(venus_msm_register_device);

void venus_msm_querycap(struct v4l2_capability *cap, bool encoder)
{
	strscpy(cap->driver, "msm_vidc_driver", sizeof(cap->driver));
	strscpy(cap->card, encoder ? "msm_vidc_venc" : "msm_vidc_vdec", sizeof(cap->card));
	cap->version = KERNEL_VERSION(0, 0, 1);
	cap->bus_info[0] = '\0';
}
EXPORT_SYMBOL_GPL(venus_msm_querycap);

int venus_msm_reqbufs(struct file *file, void *fh, struct v4l2_requestbuffers *req)
{
	struct venus_inst *inst = to_inst(file);
	u32 memory = req->memory;
	int ret;

	if (inst->core->msm_vidc && memory == V4L2_MEMORY_USERPTR)
		req->memory = V4L2_MEMORY_DMABUF;
	ret = v4l2_m2m_ioctl_reqbufs(file, fh, req);
	req->memory = memory;
	if (ret && inst->core->msm_vidc)
		dev_warn_ratelimited(inst->core->dev,
				     "msm_vidc reqbufs failed: ret=%d sess=%u type=%u count=%u state=%u codec=%x err=%x in=%ux%u out=%ux%u\n",
				     ret, inst->session_type, req->type, req->count, inst->state,
				     inst->hfi_codec, inst->error, inst->out_width,
				     inst->out_height, inst->width, inst->height);
	return ret;
}
EXPORT_SYMBOL_GPL(venus_msm_reqbufs);

int venus_msm_prepare_format(struct file *file, struct vb2_queue *q,
			     unsigned int *restore_count)
{
	struct venus_inst *inst = to_inst(file);
	struct v4l2_requestbuffers release = {
		.type = q->type,
		.memory = V4L2_MEMORY_DMABUF,
	};
	struct device *dev = inst->core->dev;
	unsigned int count, i;
	int ret;

	*restore_count = 0;

	if (!inst->core->msm_vidc)
		return vb2_is_busy(q) ? -EBUSY : 0;

	if (vb2_is_streaming(q) || q->queued_count)
		return -EBUSY;

	if (vb2_is_busy(q)) {
		if (q->memory != V4L2_MEMORY_DMABUF)
			return -EBUSY;

		for (i = 0; i < q->max_num_buffers; i++) {
			struct vb2_buffer *vb = vb2_get_buffer(q, i);

			if (vb && (vb->prepared || vb->planes[0].dbuf))
				return -EBUSY;
		}
	}

	/* OMX reserves empty slots before deciding on the final format. */
	if (inst->state == INST_INIT) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret)
			return ret;

		mutex_lock(&inst->lock);
		ret = hfi_session_deinit(inst);
		mutex_unlock(&inst->lock);
		pm_runtime_put_autosuspend(dev);
		if (ret)
			return ret;
	}

	if (vb2_is_busy(q)) {
		count = vb2_get_num_buffers(q);
		ret = v4l2_m2m_ioctl_reqbufs(file, NULL, &release);
		if (ret)
			return ret;
		*restore_count = count;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(venus_msm_prepare_format);

int venus_msm_restore_format(struct file *file, void *fh, struct vb2_queue *q,
			     unsigned int count)
{
	struct v4l2_requestbuffers req = {
		.count = count,
		.type = q->type,
		.memory = V4L2_MEMORY_DMABUF,
	};

	if (!count)
		return 0;

	return v4l2_m2m_ioctl_reqbufs(file, fh, &req);
}
EXPORT_SYMBOL_GPL(venus_msm_restore_format);

static bool venus_msm_referenced(struct vb2_buffer *vb)
{
	return vb->planes[0].dbuf &&
	       READ_ONCE(to_venus_buffer(to_vb2_v4l2_buffer(vb))->flags) &
	       HFI_BUFFERFLAG_READONLY;
}

static void venus_msm_swap_memory(struct venus_inst *inst, struct vb2_buffer *a,
				  struct vb2_buffer *b)
{
	struct venus_buffer *buf_a = to_venus_buffer(to_vb2_v4l2_buffer(a));
	struct venus_buffer *buf_b = to_venus_buffer(to_vb2_v4l2_buffer(b));

	guard(spinlock)(&inst->registeredbufs_lock);

	swap(a->planes[0], b->planes[0]);
	swap(buf_a->dma_addr, buf_b->dma_addr);
	swap(buf_a->size, buf_b->size);
	swap(buf_a->flags, buf_b->flags);
	swap(buf_a->dmabuf_map_synced, buf_b->dmabuf_map_synced);

	if (a->planes[0].mem_priv && b->planes[0].mem_priv)
		return;

	/* One slot was empty and has not been through buf_init(). */
	if (b->planes[0].mem_priv)
		swap(buf_a, buf_b);
	INIT_LIST_HEAD(&buf_a->ref_list);
	if (V4L2_TYPE_IS_CAPTURE(a->type)) {
		list_del_init(&buf_b->reg_list);
		list_add_tail(&buf_a->reg_list, &inst->registeredbufs);
	}
}

/*
 * Userspace picks any free index for a buffer, so the mapping has to follow
 * the dma-buf. The firmware then sees one address per buffer, and a reference
 * frame it still reads keeps its mapping when its index is reused.
 */
static int venus_msm_claim_memory(struct venus_inst *inst, u32 type,
				  unsigned int index, const struct v4l2_plane *plane)
{
	struct vb2_queue *q = v4l2_m2m_get_vq(inst->m2m_ctx, type);
	struct vb2_buffer *vb = vb2_get_buffer(q, index);
	struct vb2_buffer *other, *owner = NULL, *spare = NULL;
	struct dma_buf *dmabuf;
	unsigned int i;
	int ret = 0;

	if (!vb || vb->state != VB2_BUF_STATE_DEQUEUED || vb->prepared)
		return 0;

	dmabuf = dma_buf_get(plane->m.fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	if (vb->planes[0].dbuf != dmabuf) {
		for (i = 0; i < q->max_num_buffers && !owner; i++) {
			other = vb2_get_buffer(q, i);
			if (!other || other == vb || other->prepared ||
			    other->state != VB2_BUF_STATE_DEQUEUED)
				continue;
			if (other->planes[0].dbuf == dmabuf)
				owner = other;
			else if (!spare && !venus_msm_referenced(other))
				spare = other;
		}

		if (owner)
			venus_msm_swap_memory(inst, vb, owner);
		else if (venus_msm_referenced(vb) && spare)
			venus_msm_swap_memory(inst, vb, spare);
	}

	if (venus_msm_referenced(vb) &&
	    (vb->planes[0].dbuf != dmabuf ||
	     vb->planes[0].length != (plane->length ?: dmabuf->size)))
		ret = -EBUSY;
	dma_buf_put(dmabuf);

	return ret;
}

static void venus_msm_log_qbuf_err(struct venus_inst *inst,
				   const struct v4l2_buffer *buf,
				   const struct v4l2_plane *plane, int ret)
{
	struct vb2_queue *q = v4l2_m2m_get_vq(inst->m2m_ctx, buf->type);
	struct vb2_buffer *vb = q ? vb2_get_buffer(q, buf->index) : NULL;
	u32 pixfmt = inst->fmt_out ? inst->fmt_out->pixfmt : 0;

	dev_warn_ratelimited(inst->core->dev,
			     "msm_vidc qbuf failed: ret=%d sess=%u type=%u idx=%u len=%u flags=0x%x fd=%d used=%u plen=%u off=%u nbufs=%u min=%u in=%u fmt=%p4cc %ux%u\n",
			     ret, inst->session_type, buf->type, buf->index,
			     buf->length, buf->flags, plane ? plane->m.fd : -1,
			     plane ? plane->bytesused : 0, plane ? plane->length : 0,
			     plane ? plane->data_offset : 0,
			     q ? vb2_get_num_buffers(q) : 0,
			     vb ? vb->planes[0].min_length : 0,
			     inst->input_buf_size, &pixfmt,
			     inst->out_width, inst->out_height);
}

u32 venus_msm_extradata_size(struct venus_inst *inst)
{
	return inst->msm_extradata ? SZ_16K : 0;
}
EXPORT_SYMBOL_GPL(venus_msm_extradata_size);

static unsigned int venus_msm_num_planes(struct venus_inst *inst, u32 type)
{
	return V4L2_TYPE_IS_CAPTURE(type) && inst->msm_extradata ? 2 : 1;
}

void venus_msm_unmap_extradata(struct vb2_buffer *vb)
{
	struct venus_buffer *buf = to_venus_buffer(to_vb2_v4l2_buffer(vb));

	if (!buf->extradata_priv)
		return;

	vb2_dma_contig_memops.unmap_dmabuf(buf->extradata_priv);
	vb2_dma_contig_memops.detach_dmabuf(buf->extradata_priv);
	dma_buf_put(buf->extradata_dbuf);
	buf->extradata_priv = NULL;
	buf->extradata_addr = 0;
}
EXPORT_SYMBOL_GPL(venus_msm_unmap_extradata);

/*
 * Userspace takes the extradata buffer of every frame from a separate pool.
 * It cannot be a vb2 plane: vb2 maps the planes of a buffer together, so a new
 * extradata buffer would unmap a frame the firmware still reads as reference.
 */
int venus_msm_map_extradata(struct vb2_buffer *vb)
{
	struct venus_inst *inst = vb2_get_drv_priv(vb->vb2_queue);
	struct venus_buffer *buf = to_venus_buffer(to_vb2_v4l2_buffer(vb));
	struct dma_buf *dmabuf;
	void *priv;
	int ret;

	venus_msm_unmap_extradata(vb);

	dmabuf = dma_buf_get(buf->extradata_fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	priv = vb2_dma_contig_memops.attach_dmabuf(vb, inst->core->dev, dmabuf,
						   venus_msm_extradata_size(inst));
	if (IS_ERR(priv)) {
		ret = PTR_ERR(priv);
		goto put_dmabuf;
	}

	ret = vb2_dma_contig_memops.map_dmabuf(priv);
	if (ret)
		goto detach;

	buf->extradata_addr = *(dma_addr_t *)vb2_dma_contig_memops.cookie(vb, priv);
	buf->extradata_dbuf = dmabuf;
	buf->extradata_priv = priv;
	return 0;

detach:
	vb2_dma_contig_memops.detach_dmabuf(priv);
put_dmabuf:
	dma_buf_put(dmabuf);
	return ret;
}
EXPORT_SYMBOL_GPL(venus_msm_map_extradata);

static void venus_msm_store_planes(struct venus_inst *inst, u32 type, u32 index,
				   const struct v4l2_plane *planes)
{
	struct vb2_queue *q = v4l2_m2m_get_vq(inst->m2m_ctx, type);
	struct vb2_buffer *vb = vb2_get_buffer(q, index);
	struct venus_buffer *buffer;

	if (!vb || vb->state != VB2_BUF_STATE_DEQUEUED)
		return;

	buffer = to_venus_buffer(to_vb2_v4l2_buffer(vb));
	buffer->input_tag = planes[0].reserved[VIDC_MSM_PLANE_INPUT_TAG];
	buffer->output_tag = planes[0].reserved[VIDC_MSM_PLANE_OUTPUT_TAG];
	if (venus_msm_num_planes(inst, type) > 1)
		buffer->extradata_fd = planes[1].m.fd;
}

/*
 * Userspace owns the tags on this ABI and may requeue a buffer with a new one
 * before the frame decoded from it is returned. The address in the firmware
 * response identifies the buffer.
 */
u32 venus_msm_buf_index(struct venus_inst *inst, u32 type, u32 addr, u32 input_tag)
{
	struct v4l2_m2m_queue_ctx *q_ctx = V4L2_TYPE_IS_OUTPUT(type) ?
					   &inst->m2m_ctx->out_q_ctx :
					   &inst->m2m_ctx->cap_q_ctx;
	struct v4l2_m2m_buffer *b;

	guard(spinlock_irqsave)(&q_ctx->rdy_spinlock);
	list_for_each_entry(b, &q_ctx->rdy_queue, list) {
		struct venus_buffer *buffer = to_venus_buffer(&b->vb);

		if (buffer->dma_addr != addr)
			continue;

		buffer->input_tag = input_tag;
		return b->vb.vb2_buf.index;
	}

	return U32_MAX;
}

int venus_msm_qbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct venus_inst *inst = to_inst(file);
	struct v4l2_plane planes[VIDEO_MAX_PLANES];
	struct v4l2_plane *user_planes = buf->m.planes;
	unsigned int num_planes = buf->length;
	unsigned int i;
	int ret;

	if (!inst->core->msm_vidc || buf->memory != V4L2_MEMORY_USERPTR)
		return v4l2_m2m_ioctl_qbuf(file, fh, buf);

	if (!V4L2_TYPE_IS_MULTIPLANAR(buf->type) || !user_planes ||
	    num_planes < venus_msm_num_planes(inst, buf->type) ||
	    num_planes > ARRAY_SIZE(planes)) {
		venus_msm_log_qbuf_err(inst, buf, NULL, -EINVAL);
		return -EINVAL;
	}

	memcpy(planes, user_planes, num_planes * sizeof(*planes));
	for (i = 0; i < num_planes; i++) {
		struct v4l2_plane *plane = &planes[i];

		plane->m.fd = plane->reserved[0];
		plane->data_offset = plane->reserved[1];
		if (!V4L2_TYPE_IS_OUTPUT(buf->type) && plane->data_offset) {
			venus_msm_log_qbuf_err(inst, buf, &planes[0], -EINVAL);
			return -EINVAL;
		}
		if (check_add_overflow(plane->bytesused, plane->data_offset,
				       &plane->bytesused) || plane->bytesused > plane->length) {
			venus_msm_log_qbuf_err(inst, buf, &planes[0], -EINVAL);
			return -EINVAL;
		}
	}

	if (inst->session_type == VIDC_SESSION_TYPE_DEC) {
		ret = venus_msm_claim_memory(inst, buf->type, buf->index, planes);
		if (ret) {
			venus_msm_log_qbuf_err(inst, buf, &planes[0], ret);
			return ret;
		}
	}

	venus_msm_store_planes(inst, buf->type, buf->index, planes);

	buf->memory = V4L2_MEMORY_DMABUF;
	buf->m.planes = planes;
	ret = v4l2_m2m_ioctl_qbuf(file, fh, buf);
	buf->m.planes = user_planes;
	buf->length = num_planes;
	buf->memory = V4L2_MEMORY_USERPTR;
	if (ret)
		venus_msm_log_qbuf_err(inst, buf, &planes[0], ret);
	return ret;
}
EXPORT_SYMBOL_GPL(venus_msm_qbuf);

int venus_msm_dqbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct venus_inst *inst = to_inst(file);
	struct vb2_v4l2_buffer *vbuf;
	struct venus_buffer *buffer;
	struct vb2_queue *vq;
	unsigned int num_planes = venus_msm_num_planes(inst, buf->type);
	unsigned int i;
	int ret;

	if (!inst->core->msm_vidc || buf->memory != V4L2_MEMORY_USERPTR)
		return v4l2_m2m_ioctl_dqbuf(file, fh, buf);

	if (buf->length < num_planes)
		return -EINVAL;

	vq = v4l2_m2m_get_vq(inst->m2m_ctx, buf->type);
	if (!vq)
		return -EINVAL;

	buf->memory = V4L2_MEMORY_DMABUF;
	ret = vb2_dqbuf(vq, buf, true);
	buf->memory = V4L2_MEMORY_USERPTR;
	if (ret)
		return ret;

	/* vb2 clears this bit because it is V4L2_BUF_FLAG_IN_REQUEST upstream. */
	vbuf = to_vb2_v4l2_buffer(vb2_get_buffer(vq, buf->index));
	buf->flags |= vbuf->flags & VIDC_MSM_BUF_FLAG_ENDOFSUBFRAME;

	for (i = 0; i < buf->length; i++) {
		struct v4l2_plane *plane = &buf->m.planes[i];

		plane->reserved[0] = plane->m.fd;
		plane->reserved[1] = plane->data_offset;
		plane->bytesused -= min(plane->bytesused, plane->data_offset);
	}

	buffer = to_venus_buffer(vbuf);
	buf->m.planes[0].reserved[VIDC_MSM_PLANE_INPUT_TAG] = buffer->input_tag;
	buf->m.planes[0].reserved[VIDC_MSM_PLANE_OUTPUT_TAG] = buffer->output_tag;

	if (num_planes > 1) {
		struct v4l2_plane *plane = &buf->m.planes[1];

		memset(plane, 0, sizeof(*plane));
		plane->length = venus_msm_extradata_size(inst);
		plane->bytesused = plane->length;
		plane->m.fd = buffer->extradata_fd;
		plane->reserved[0] = plane->m.fd;
		buf->length = num_planes;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(venus_msm_dqbuf);

int venus_msm_subscribe(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	struct venus_inst *inst = container_of(fh, struct venus_inst, fh);

	if (!inst->core->msm_vidc)
		return -EINVAL;

	switch (sub->type) {
	case VIDC_MSM_EVENT_RELEASE_BUFFER:
	case VIDC_MSM_EVENT_RELEASE_UNQUEUED:
		return v4l2_event_subscribe(fh, sub, VIDEO_MAX_FRAME, NULL);
	case VIDC_MSM_EVENT_FLUSH_DONE:
	case VIDC_MSM_EVENT_SETTINGS_OK:
	case VIDC_MSM_EVENT_SETTINGS_CHANGE:
	case VIDC_MSM_EVENT_SYS_ERROR:
	case VIDC_MSM_EVENT_OVERLOAD:
	case VIDC_MSM_EVENT_UNSUPPORTED:
		return v4l2_event_subscribe(fh, sub, 4, NULL);
	default:
		return -EINVAL;
	}
}
EXPORT_SYMBOL_GPL(venus_msm_subscribe);

void venus_msm_event(struct venus_inst *inst, u32 type, const u32 *data, size_t size)
{
	struct v4l2_event event = { .type = type };

	if (!inst->core->msm_vidc)
		return;

	if (data)
		memcpy(event.u.data, data, min(size, sizeof(event.u.data)));
	v4l2_event_queue_fh(&inst->fh, &event);
}
EXPORT_SYMBOL_GPL(venus_msm_event);

static void venus_msm_flush_queue(struct venus_inst *inst, unsigned int type)
{
	struct vb2_v4l2_buffer *vbuf;
	struct venus_buffer *buf;

	if (type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		while ((vbuf = v4l2_m2m_src_buf_remove(inst->m2m_ctx))) {
			vb2_set_plane_payload(&vbuf->vb2_buf, 0, 0);
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		}
		memset(inst->tss, 0, sizeof(inst->tss));
		return;
	}

	while ((vbuf = v4l2_m2m_dst_buf_remove(inst->m2m_ctx))) {
		buf = to_venus_buffer(vbuf);
		scoped_guard(spinlock, &inst->registeredbufs_lock) {
			list_del_init(&buf->ref_list);
			WRITE_ONCE(buf->flags, 0);
		}
		vb2_set_plane_payload(&vbuf->vb2_buf, 0, 0);
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}

	scoped_guard(spinlock, &inst->registeredbufs_lock) {
		list_for_each_entry(buf, &inst->registeredbufs, reg_list) {
			list_del_init(&buf->ref_list);
			WRITE_ONCE(buf->flags,
				   READ_ONCE(buf->flags) & ~HFI_BUFFERFLAG_READONLY);
		}
	}
}

int venus_msm_flush(struct venus_inst *inst, u32 flags)
{
	struct venus_core *core = inst->core;
	struct device *dev = inst->session_type == VIDC_SESSION_TYPE_DEC ?
			     core->dev_dec : core->dev_enc;
	bool do_hfi;
	u32 flush_type;
	int ret = 0;

	switch (flags) {
	case VIDC_MSM_FLUSH_OUTPUT:
		flush_type = HFI_FLUSH_INPUT;
		break;
	case VIDC_MSM_FLUSH_CAPTURE:
		flush_type = HFI_FLUSH_OUTPUT;
		break;
	case VIDC_MSM_FLUSH_OUTPUT | VIDC_MSM_FLUSH_CAPTURE:
		flush_type = HFI_FLUSH_ALL;
		break;
	default:
		return -EINVAL;
	}

	guard(mutex)(&inst->ctx_q_lock);

	mutex_lock(&inst->lock);
	inst->msm_flushing = true;
	do_hfi = inst->state == INST_START;
	mutex_unlock(&inst->lock);

	if (do_hfi) {
		ret = pm_runtime_resume_and_get(dev);
		if (!ret) {
			/*
			 * Wait outside inst->lock so venus_isr_thread cannot
			 * deadlock in vdec_event_change() ahead of FLUSH_DONE.
			 */
			ret = hfi_session_flush(inst, flush_type, true);
			pm_runtime_put_autosuspend(dev);
		}
		if (ret)
			dev_warn_ratelimited(dev,
					     "msm_vidc flush failed: ret=%d sess=%u flags=0x%x state=%u codec=%u err=%u\n",
					     ret, inst->session_type, flags,
					     inst->state, inst->codec_state,
					     inst->error);
	}

	mutex_lock(&inst->lock);
	inst->msm_flushing = false;
	if (!ret) {
		if (flags & VIDC_MSM_FLUSH_OUTPUT)
			venus_msm_flush_queue(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
		if (flags & VIDC_MSM_FLUSH_CAPTURE)
			venus_msm_flush_queue(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	}
	mutex_unlock(&inst->lock);

	if (!ret)
		venus_msm_event(inst, VIDC_MSM_EVENT_FLUSH_DONE, &flags, sizeof(flags));

	return ret;
}
EXPORT_SYMBOL_GPL(venus_msm_flush);

u32 venus_msm_pixel_format(u32 pixfmt, bool to_native)
{
	if (to_native) {
		if (pixfmt == VIDC_MSM_PIX_FMT_NV12_UBWC)
			return V4L2_PIX_FMT_QC08C;
		if (pixfmt == VIDC_MSM_PIX_FMT_TP10_UBWC)
			return V4L2_PIX_FMT_QC10C;
		if (pixfmt == VIDC_MSM_PIX_FMT_P010)
			return V4L2_PIX_FMT_P010;
	} else {
		if (pixfmt == V4L2_PIX_FMT_QC08C)
			return VIDC_MSM_PIX_FMT_NV12_UBWC;
		if (pixfmt == V4L2_PIX_FMT_QC10C)
			return VIDC_MSM_PIX_FMT_TP10_UBWC;
		if (pixfmt == V4L2_PIX_FMT_P010)
			return VIDC_MSM_PIX_FMT_P010;
	}

	return pixfmt;
}
EXPORT_SYMBOL_GPL(venus_msm_pixel_format);

void venus_msm_enum_format(struct v4l2_fmtdesc *f)
{
	/* The generic V4L2 format table only knows the native fourccs. */
	f->pixelformat = venus_msm_pixel_format(f->pixelformat, false);
	switch (f->pixelformat) {
	case VIDC_MSM_PIX_FMT_NV12_UBWC:
		strscpy(f->description, "UBWC Y/CbCr 4:2:0");
		break;
	case VIDC_MSM_PIX_FMT_TP10_UBWC:
		strscpy(f->description, "UBWC Y/CbCr 4:2:0 10bit");
		break;
	case VIDC_MSM_PIX_FMT_P010:
		strscpy(f->description, "Y/CbCr 4:2:0 10bit");
		break;
	}
}
EXPORT_SYMBOL_GPL(venus_msm_enum_format);

void venus_msm_raw_layout(struct venus_inst *inst, struct v4l2_pix_format_mplane *pixmp)
{
	struct v4l2_plane_pix_format *plane = &pixmp->plane_fmt[0];
	u32 width = pixmp->width;

	switch (pixmp->pixelformat) {
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV21:
	case V4L2_PIX_FMT_QC08C:
		plane->bytesperline = ALIGN(width, 128);
		plane->reserved[0] = ALIGN(pixmp->height, 32);
		break;
	case V4L2_PIX_FMT_QC10C:
		plane->bytesperline = roundup(width, 192) * 4 / 3;
		plane->reserved[0] = ALIGN(pixmp->height, 16);
		break;
	case V4L2_PIX_FMT_P010:
		plane->bytesperline = ALIGN(width * 2, 256);
		plane->reserved[0] = ALIGN(pixmp->height, 32);
		break;
	default:
		return;
	}

	if (inst->msm_extradata) {
		pixmp->num_planes = 2;
		memset(&pixmp->plane_fmt[1], 0, sizeof(pixmp->plane_fmt[1]));
		pixmp->plane_fmt[1].sizeimage = venus_msm_extradata_size(inst);
	}
}
EXPORT_SYMBOL_GPL(venus_msm_raw_layout);

u32 venus_msm_buffer_flags(u32 flags, u32 hfi_flags)
{
	if (hfi_flags & HFI_BUFFERFLAG_EOS) {
		flags &= ~V4L2_BUF_FLAG_LAST;
		flags |= VIDC_MSM_BUF_FLAG_EOS;
	}
	if (hfi_flags & HFI_BUFFERFLAG_CODECCONFIG)
		flags |= VIDC_MSM_BUF_FLAG_CODECCONFIG;
	if (hfi_flags & HFI_BUFFERFLAG_READONLY)
		flags |= VIDC_MSM_BUF_FLAG_READONLY;
	if (hfi_flags & HFI_BUFFERFLAG_DATACORRUPT)
		flags |= VIDC_MSM_BUF_FLAG_DATACORRUPT;
	if (hfi_flags & HFI_BUFFERFLAG_DROP_FRAME)
		flags |= VIDC_MSM_BUF_FLAG_DROP_FRAME;
	if (hfi_flags & HFI_BUFFERFLAG_ENDOFSUBFRAME)
		flags |= VIDC_MSM_BUF_FLAG_ENDOFSUBFRAME;
	return flags;
}
EXPORT_SYMBOL_GPL(venus_msm_buffer_flags);

static u32 venus_msm_extradata_property(u32 type)
{
	switch (type) {
	case VIDC_MSM_EXTRADATA_STREAM_USERDATA:
		return HFI_PROPERTY_PARAM_VDEC_STREAM_USERDATA_EXTRADATA;
	case VIDC_MSM_EXTRADATA_OUTPUT_CROP:
		return HFI_PROPERTY_PARAM_INDEX_EXTRADATA;
	case VIDC_MSM_EXTRADATA_DISPLAY_COLOUR_SEI:
		return HFI_PROPERTY_PARAM_VDEC_MASTERING_DISPLAY_SEI_EXTRADATA;
	case VIDC_MSM_EXTRADATA_CONTENT_LIGHT_SEI:
		return HFI_PROPERTY_PARAM_VDEC_CONTENT_LIGHT_SEI_EXTRADATA;
	case VIDC_MSM_EXTRADATA_VUI_DISPLAY:
		return HFI_PROPERTY_PARAM_VUI_DISPLAY_INFO_EXTRADATA;
	case VIDC_MSM_EXTRADATA_VPX_COLORSPACE:
		return HFI_PROPERTY_PARAM_VDEC_VPX_COLORSPACE_EXTRADATA;
	default:
		return 0;
	}
}

static int venus_msm_set_extradata(struct venus_inst *inst, u32 property)
{
	struct hfi_index_extradata_config config = {
		.enable = 1,
		.index_extra_data_id = property == HFI_PROPERTY_PARAM_INDEX_EXTRADATA ?
				       HFI_INDEX_EXTRADATA_OUTPUT_CROP : property,
	};

	return hfi_session_set_property(inst, property, &config);
}

int venus_msm_session_properties(struct venus_inst *inst)
{
	struct hfi_enable enable = { .enable = inst->msm_realtime };
	unsigned long extradata = inst->msm_extradata;
	unsigned int type;
	int ret;

	if (!inst->core->msm_vidc)
		return 0;

	ret = hfi_session_set_property(inst, HFI_PROPERTY_CONFIG_REALTIME, &enable);
	if (ret)
		return ret;

	if (inst->msm_operating_rate) {
		ret = hfi_session_set_property(inst, HFI_PROPERTY_CONFIG_OPERATING_RATE,
					       &inst->msm_operating_rate);
		if (ret)
			return ret;
	}

	for_each_set_bit(type, &extradata, BITS_PER_TYPE(u32)) {
		ret = venus_msm_set_extradata(inst, venus_msm_extradata_property(type));
		if (ret)
			return ret;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(venus_msm_session_properties);

int venus_msm_session_control(struct venus_inst *inst, u32 id, u32 value)
{
	struct hfi_enable enable = { .enable = value };
	u32 property;
	void *data;
	int ret = 0;

	mutex_lock(&inst->lock);
	switch (id) {
	case VIDC_MSM_CID_PRIORITY:
		inst->msm_realtime = value;
		property = HFI_PROPERTY_CONFIG_REALTIME;
		data = &enable;
		break;
	case VIDC_MSM_CID_OPERATING_RATE:
		inst->msm_operating_rate = value;
		property = HFI_PROPERTY_CONFIG_OPERATING_RATE;
		data = &value;
		break;
	case VIDC_MSM_CID_LOW_LATENCY:
		inst->msm_low_latency = value;
		property = HFI_PROPERTY_PARAM_VENC_LOW_LATENCY_MODE;
		data = &enable;
		if (inst->session_type == VIDC_SESSION_TYPE_DEC)
			goto out;
		break;
	case VIDC_MSM_CID_EXTRADATA:
		property = venus_msm_extradata_property(value);
		if (!property) {
			ret = -EINVAL;
			goto out;
		}
		inst->msm_extradata |= BIT(value);
		if (inst->state == INST_START)
			ret = venus_msm_set_extradata(inst, property);
		goto out;
	default:
		ret = -EINVAL;
		goto out;
	}

	if (inst->state == INST_START)
		ret = hfi_session_set_property(inst, property, data);
out:
	mutex_unlock(&inst->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(venus_msm_session_control);

const char * const venus_msm_hevc_profile_menu[] = {
	"Main", "Main10", "Main Still Pic", NULL,
};
EXPORT_SYMBOL_GPL(venus_msm_hevc_profile_menu);

const char * const venus_msm_hevc_level_menu[] = {
	"Main Tier Level 1", "Main Tier Level 2",
	"Main Tier Level 2.1", "Main Tier Level 3",
	"Main Tier Level 3.1", "Main Tier Level 4",
	"Main Tier Level 4.1", "Main Tier Level 5",
	"Main Tier Level 5.1", "Main Tier Level 5.2",
	"Main Tier Level 6", "Main Tier Level 6.1", "Main Tier Level 6.2",
	"High Tier Level 1", "High Tier Level 2",
	"High Tier Level 2.1", "High Tier Level 3",
	"High Tier Level 3.1", "High Tier Level 4",
	"High Tier Level 4.1", "High Tier Level 5",
	"High Tier Level 5.1", "High Tier Level 5.2",
	"High Tier Level 6", "High Tier Level 6.1", "High Tier Level 6.2",
	"Level unknown", NULL,
};
EXPORT_SYMBOL_GPL(venus_msm_hevc_level_menu);

static const struct hfi_capability *
venus_msm_find_cap(const struct hfi_plat_caps *caps, u32 type)
{
	unsigned int i;

	if (!caps)
		return NULL;

	for (i = 0; i < caps->num_caps; i++)
		if (caps->caps[i].capability_type == type)
			return &caps->caps[i];

	return NULL;
}

static u32 venus_msm_h264_profile_mask(const struct hfi_plat_caps *caps)
{
	static const struct {
		u32 hfi;
		u32 v4l2;
	} map[] = {
		{ HFI_H264_PROFILE_BASELINE, V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE },
		{ HFI_H264_PROFILE_CONSTRAINED_BASE,
		  V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE },
		{ HFI_H264_PROFILE_MAIN, V4L2_MPEG_VIDEO_H264_PROFILE_MAIN },
		{ HFI_H264_PROFILE_HIGH, V4L2_MPEG_VIDEO_H264_PROFILE_HIGH },
		{ HFI_H264_PROFILE_STEREO_HIGH, V4L2_MPEG_VIDEO_H264_PROFILE_STEREO_HIGH },
		{ HFI_H264_PROFILE_MULTIVIEW_HIGH, V4L2_MPEG_VIDEO_H264_PROFILE_MULTIVIEW_HIGH },
		{ HFI_H264_PROFILE_CONSTRAINED_HIGH,
		  V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_HIGH },
	};
	u32 mask = 0;
	unsigned int i, j;

	if (caps) {
		for (i = 0; i < caps->num_pl; i++)
			for (j = 0; j < ARRAY_SIZE(map); j++)
				if (caps->pl[i].profile == map[j].hfi)
					mask |= BIT(map[j].v4l2);
	}

	if (!mask)
		mask = BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
		       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE) |
		       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MAIN) |
		       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH) |
		       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_HIGH);

	return mask;
}

static u32 venus_msm_hevc_profile_mask(const struct hfi_plat_caps *caps)
{
	u32 mask = 0;
	unsigned int i;

	if (caps) {
		for (i = 0; i < caps->num_pl; i++) {
			switch (caps->pl[i].profile) {
			case HFI_HEVC_PROFILE_MAIN:
				mask |= BIT(0);
				break;
			case HFI_HEVC_PROFILE_MAIN10:
				mask |= BIT(1);
				break;
			case HFI_HEVC_PROFILE_MAIN_STILL_PIC:
				mask |= BIT(2);
				break;
			}
		}
	}

	return mask ?: (BIT(0) | BIT(1) | BIT(2));
}

static s32 venus_msm_h264_max_level(const struct hfi_plat_caps *caps)
{
	u32 max_hfi = 0;
	unsigned int i;

	if (caps)
		for (i = 0; i < caps->num_pl; i++)
			max_hfi = max(max_hfi, caps->pl[i].level);

	if (!max_hfi)
		return V4L2_MPEG_VIDEO_H264_LEVEL_6_0;

	return min_t(u32, ilog2(max_hfi), V4L2_MPEG_VIDEO_H264_LEVEL_6_0);
}

static s32 venus_msm_hevc_max_level(const struct hfi_plat_caps *caps)
{
	s32 max_v4l2 = -1;
	unsigned int i;

	if (caps) {
		for (i = 0; i < caps->num_pl; i++) {
			u32 raw = caps->pl[i].level;
			u32 bits = raw & GENMASK(27, 0);
			u32 tier = raw >> 28;
			s32 level;

			if (!bits)
				continue;
			level = min_t(u32, ilog2(bits), 12) * 2 +
				(tier == HFI_HEVC_TIER_HIGH0 ? 1 : 0);
			max_v4l2 = max(max_v4l2, level);
		}
	}

	return max_v4l2 >= 0 ? max_v4l2 : 21;
}

static s32 venus_msm_vp8_max_level(const struct hfi_plat_caps *caps)
{
	u32 max_hfi = 0;
	unsigned int i;

	if (caps)
		for (i = 0; i < caps->num_pl; i++)
			max_hfi = max(max_hfi, caps->pl[i].level);

	if (!max_hfi)
		return 4;

	return min_t(u32, ilog2(max_hfi) + 1, 4);
}

long venus_msm_queryctrl(struct venus_inst *inst, void __user *arg)
{
	struct v4l2_queryctrl qctrl;
	const struct hfi_plat_caps *caps;
	const struct hfi_capability *cap = NULL;
	u32 codec = inst->hfi_codec;
	u32 id;
	int ret;

	if (copy_from_user(&qctrl, arg, sizeof(qctrl)))
		return -EFAULT;

	id = qctrl.id;
	memset(&qctrl, 0, sizeof(qctrl));
	qctrl.id = id;

	ret = v4l2_queryctrl(inst->fh.ctrl_handler, &qctrl);
	if (ret)
		return ret;

	switch (qctrl.id) {
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		codec = HFI_VIDEO_CODEC_H264;
		break;
	case VIDC_MSM_CID_HEVC_PROFILE:
	case VIDC_MSM_CID_HEVC_TIER_LEVEL:
		codec = HFI_VIDEO_CODEC_HEVC;
		break;
	case VIDC_MSM_CID_VP8_PROFILE_LEVEL:
		codec = HFI_VIDEO_CODEC_VP8;
		break;
	}

	caps = venus_caps_by_codec(inst->core, codec, inst->session_type);

	switch (qctrl.id) {
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		qctrl.flags = venus_msm_h264_profile_mask(caps);
		break;
	case VIDC_MSM_CID_HEVC_PROFILE:
		qctrl.flags = venus_msm_hevc_profile_mask(caps);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		qctrl.maximum = venus_msm_h264_max_level(caps);
		break;
	case VIDC_MSM_CID_HEVC_TIER_LEVEL:
		qctrl.maximum = venus_msm_hevc_max_level(caps);
		break;
	case VIDC_MSM_CID_VP8_PROFILE_LEVEL:
		qctrl.maximum = venus_msm_vp8_max_level(caps);
		break;
	case VIDC_MSM_CID_HIER_P_NUM_LAYERS:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_HIER_P_NUM_ENH_LAYERS);
		break;
	case VIDC_MSM_CID_HIER_B_NUM_LAYERS:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_HIER_B_NUM_ENH_LAYERS);
		break;
	case VIDC_MSM_CID_HYBRID_HIERP_MODE:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_HIER_P_HYBRID_NUM_ENH_LAYERS);
		break;
	case VIDC_MSM_CID_BLUR_WIDTH:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_BLUR_WIDTH);
		break;
	case VIDC_MSM_CID_BLUR_HEIGHT:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_BLUR_HEIGHT);
		break;
	case VIDC_MSM_CID_COLOR_SPACE_CAPS:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_COLOR_SPACE_CONVERSION);
		break;
	case VIDC_MSM_CID_ROTATION_CAPS:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_ROTATION);
		break;
	case VIDC_MSM_CID_B_FRAMES:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_BFRAME);
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_BITRATE);
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_PEAK:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_PEAKBITRATE);
		break;
	case V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_MB:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_SLICE_MB);
		break;
	case V4L2_CID_MPEG_VIDEO_MULTI_SLICE_MAX_BYTES:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_SLICE_BYTE);
		break;
	case VIDC_MSM_CID_OPERATING_RATE:
		cap = venus_msm_find_cap(caps, HFI_CAPABILITY_FRAMERATE);
		break;
	}

	if (cap && cap->max >= cap->min) {
		qctrl.minimum = cap->min;
		qctrl.maximum = cap->max;
		qctrl.step = cap->step_size ?: 1;
	}

	if (copy_to_user(arg, &qctrl, sizeof(qctrl)))
		return -EFAULT;

	return 0;
}
EXPORT_SYMBOL_GPL(venus_msm_queryctrl);

__poll_t venus_msm_poll(struct file *file, struct poll_table_struct *wait)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct venus_inst *inst = container_of(fh, struct venus_inst, fh);
	struct v4l2_m2m_ctx *m2m_ctx = fh->m2m_ctx;
	struct vb2_queue *src_q, *dst_q;
	__poll_t req_events, rc = 0;
	unsigned long flags;

	if (!inst->core->msm_vidc)
		return v4l2_m2m_fop_poll(file, wait);

	if (m2m_ctx->q_lock)
		mutex_lock(m2m_ctx->q_lock);

	src_q = v4l2_m2m_get_src_vq(m2m_ctx);
	dst_q = v4l2_m2m_get_dst_vq(m2m_ctx);
	req_events = poll_requested_events(wait);

	poll_wait(file, &src_q->done_wq, wait);
	poll_wait(file, &dst_q->done_wq, wait);
	poll_wait(file, &fh->wait, wait);

	if (req_events & (EPOLLOUT | EPOLLWRNORM | EPOLLIN | EPOLLRDNORM)) {
		if (src_q->error && dst_q->error) {
			rc |= EPOLLERR;
		} else {
			spin_lock_irqsave(&src_q->done_lock, flags);
			if (!list_empty(&src_q->done_list))
				rc |= EPOLLOUT | EPOLLWRNORM;
			spin_unlock_irqrestore(&src_q->done_lock, flags);

			spin_lock_irqsave(&dst_q->done_lock, flags);
			if (!list_empty(&dst_q->done_list) || dst_q->last_buffer_dequeued)
				rc |= EPOLLIN | EPOLLRDNORM;
			spin_unlock_irqrestore(&dst_q->done_lock, flags);
		}
	}

	if (v4l2_event_pending(fh))
		rc |= EPOLLPRI;

	if (m2m_ctx->q_lock)
		mutex_unlock(m2m_ctx->q_lock);

	return rc;
}
EXPORT_SYMBOL_GPL(venus_msm_poll);
