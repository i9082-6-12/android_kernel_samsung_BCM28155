// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM28155 (Capri / Kona) VideoCore IV DRM/KMS & V3D-over-VCHIQ Driver
 *
 * Exposes standard DRM driver "vc4" (primary + render node) for:
 *   - Mesa3D Gallium vc4 (OpenGL ES 2.0 / 2.1 hardware acceleration)
 *   - ChromiumOS minigbm (DRV_VC4) + PRIME dma-buf zero-copy sharing
 *   - Android drm_hwcomposer (HWC3) multi-plane atomic KMS modesetting
 *
 * Bridges:
 *   - Multi-plane atomic KMS display commits -> VideoCore IV 'WFCI' v10 HVS
 *     compositor with zero-copy 'KHST' KHRN_REQ_UMEM_WRAP + KHRN_REQ_TASK_SHOW
 *     (with automatic 'FBUF' v2 fallback if 'WFCI' is unavailable)
 *   - Pipelined DRM_IOCTL_VC4_* 3D commands -> VideoCore IV 'KHST'/'KHAB' v15
 *     using the serialized 'KHST' v15 wire protocol and 'khrn_fmem' fixups.
 */

#include <linux/bitops.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/dma-resv.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>
#ifdef CONFIG_KERNEL_MODE_NEON
#include <asm/neon.h>
#include <asm/simd.h>
#endif

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_rect.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_syncobj.h>
#include <drm/drm_vblank.h>
#include <uapi/drm/vc4_drm.h>

#include <linux/raspberrypi/vchiq.h>

#include "vc4_packet.h"
#include "vc_kona_shader.h"

/* Default Samsung GT-I9082 (baffin) LCD geometry */
#define VC_KONA_DEFAULT_WIDTH		480
#define VC_KONA_DEFAULT_HEIGHT		800
#define VC_KONA_DEFAULT_REFRESH		60
#define VC_KONA_VBLANK_PERIOD_NS	16666667ULL
#define VC_KONA_NUM_PLANES		8

static bool vc_kona_enable_vblank = true;
module_param_named(enable_vblank, vc_kona_enable_vblank, bool, 0444);
MODULE_PARM_DESC(enable_vblank, "Enable DRM vblank tracking");

static bool vc_kona_enable_wfc = true;
module_param_named(enable_wfc, vc_kona_enable_wfc, bool, 0444);
MODULE_PARM_DESC(enable_wfc, "Enable VideoCore IV 'WFCI' multi-plane HVS compositor");

static bool vc_kona_wfc_invert_y;
module_param_named(wfc_invert_y, vc_kona_wfc_invert_y, bool, 0644);
MODULE_PARM_DESC(wfc_invert_y, "Invert Y orientation flag passed to KHRN_REQ_TASK_SHOW");

#ifdef CONFIG_KERNEL_MODE_NEON
extern void vc_kona_neon_blit_xbgr_to_xrgb(void *dst, const void *src,
					   u32 width, u32 height,
					   u32 src_pitch, u32 dst_pitch);
#endif

/* BCM28155 VideoCore IV V3D 2.1 hardware identification */
#define VC_KONA_V3D_IDENT0		0x02443356U /* V3D major 2, 'V3D' */
#define VC_KONA_V3D_IDENT1		0x00101411U /* V3D 2.1 (rev=1), 1 slice, 4 QPUs, 1 TMU, 16 sem, 16KB VPM */
#define VC_KONA_V3D_IDENT2		0x00000101U /* VRI=1, TUPS=1, TLB=0 */
#define VC_MEM_ADDR_MASK		0x3fffffffU

/* VideoCore IV 'WFCI' v10 OpenWF HVS Multi-Plane Compositor Service */
#define VC_WFC_FOURCC			VCHIQ_MAKE_FOURCC('W', 'F', 'C', 'I')
#define VC_WFC_MAGIC			0x5746436dU /* 'WFCm' */
#define VC_WFC_VER			10
#define VC_WFC_VER_MIN			9

#define WFC_IPC_MSG_SET_CLIENT_PID	0
#define WFC_IPC_MSG_CREATE_CONTEXT	2
#define WFC_IPC_MSG_DESTROY_CONTEXT	3
#define WFC_IPC_MSG_COMMIT_SCENE	4
#define WFC_IPC_MSG_ACTIVATE		5
#define WFC_IPC_MSG_DEACTIVATE		6
#define WFC_IPC_MSG_STREAM_DESTROY	9
#define WFC_IPC_MSG_STREAM_CREATE	0x14
#define WFC_IPC_MSG_SET_UPDATE_LISTENER	0x16
#define WFC_IPC_MSG_CALLBACK		0x18
#define WFC_IPC_MSG_CONTEXT_EVENT	0x19

#define WFC_CONTEXT_TYPE_ON_SCREEN	0x7071U
#define WFC_ROTATION_0			0x7081U
#define WFC_ROTATION_90			0x7082U
#define WFC_ROTATION_180		0x7083U
#define WFC_ROTATION_270		0x7084U
#define WFC_SCALE_FILTER_NONE		0x7151U
#define WFC_SCALE_FILTER_FASTER		0x7152U
#define WFC_SCALE_FILTER_BETTER		0x7153U
#define WFC_TRANSPARENCY_NONE		0U
#define WFC_TRANSPARENCY_GLOBAL_ALPHA	1U
#define WFC_TRANSPARENCY_SOURCE		2U
#define WFC_TRANSPARENCY_NON_PREMULT	0x80000000U

#define VC_WFC_CTX_ID			0x10000001U
#define VC_WFC_STREAM_BASE_ID		0x20000001U

struct wfc_ipc_hdr {
	u32 magic;
	u32 type;
	u32 waiter;
} __packed;

struct wfc_element {
	s32 dest_rect[4];
	u32 src_rect[4];	/* IEEE-754 float32 bits */
	u32 flip;
	u32 rotation;
	u32 scale_filter;
	u32 transparency_types;
	u32 global_alpha;	/* IEEE-754 float32 bits */
	u32 source_stream;
	u32 mask_stream;
} __packed;

struct wfc_scene {
	u32 rotation;
	u32 bg_color[4];	/* IEEE-754 float32 bits: R, G, B, A */
	u32 commit_count;
	u32 element_count;
	struct wfc_element elements[VC_KONA_NUM_PLANES];
} __packed;

struct wfc_commit_scene_msg {
	struct wfc_ipc_hdr hdr;
	u32 cb_fn;
	u32 cb_data;
	u32 ctx_id;
	u32 flags;
	struct wfc_scene scene;
} __packed;

/* VideoCore IV 'FBUF' v2 VCHIQ display fallback service */
#define VC_FB_FOURCC			VCHIQ_MAKE_FOURCC('F', 'B', 'U', 'F')
#define VC_FB_VER			2
#define VC_FB_VER_MIN			0

enum vc_fb_msg_type {
	VC_FB_MSG_GET_SCRN_INFO = 0,
	VC_FB_MSG_ALLOC = 1,
	VC_FB_MSG_FREE = 2,
	VC_FB_MSG_PAN = 3,
	VC_FB_MSG_SWAP = 4,
};

struct vc_fb_get_scrn_info_req {
	s32 type;
	u32 scrn;
};

struct vc_fb_scrn_info_resp {
	u32 width;
	u32 height;
	u32 bits_per_pixel;
};

struct vc_fb_alloc_req {
	s32 type;
	u32 scrn;
	u32 width;
	u32 height;
	u32 bits_per_pixel;
	u32 num_frames;
	u32 layer;
	u32 alpha_per_pixel;
	u32 default_alpha;
	u32 scale;
	u32 nopad;
	u32 alloc;
};

struct vc_fb_alloc_resp {
	u32 res_handle;
	u32 res_mem;
	u32 line_bytes;
	u32 frame_bytes;
};

struct vc_fb_free_req {
	s32 type;
	u32 res_handle;
};

struct vc_fb_swap_req {
	s32 type;
	u32 res_handle;
	u32 active_frame;
};

/* VideoCore IV 'KHST'/'KHAB' v15 KHRN V3D submission service */
/* VCHIQ 'dspc' v2 LCD panel power control (matches Broadcom vc_display.c) */
#define VC_DSPC_FOURCC			VCHIQ_MAKE_FOURCC('d', 's', 'p', 'c')
#define VC_DSPC_VER			2
#define VC_DSPC_MAGIC_HEADER		VC_DSPC_FOURCC
#define VC_DSPC_MAGIC_FOOTER		(~VC_DSPC_MAGIC_HEADER)
#define VC_DSPC_CMD_SET_POWER		1
#define VC_DSPC_CMD_CONTROL_WRITE	5
#define VC_DSPC_CMD_GET_NAME		7
#define VC_DSPC_POWER_OFF		0
#define VC_DSPC_POWER_BLANK		1
#define VC_DSPC_POWER_FULL		4
#define VC_DSPC_POWER_UNKNOWN		0xffffffffU

struct vc_dspc_req {
	u32 magic_header;
	u32 response_tag;
	u32 command;
	u32 display;
	u32 params[3];
	u32 magic_footer;
} __packed;

struct vc_dspc_rsp {
	u32 result;
	u32 response_tag;
} __packed;

#define VC_KHST_FOURCC			VCHIQ_MAKE_FOURCC('K', 'H', 'S', 'T')
#define VC_KHAB_FOURCC			VCHIQ_MAKE_FOURCC('K', 'H', 'A', 'B')
#define VC_KHRN_VER			15
#define VC_KHRN_WIRE_MAX		512
#define VC_KHRN_INIT_REPLY_LEN		0x74
#define VC_KHRN_FMEM_SIZE		0x1ffe0
#define VC_KHRN_FIX_BLOCK_SIZE		0x208
#define VC_KHRN_FIX_ENTRIES		32
#define VC_KHRN_FRUIT_HDR_SIZE		0x34

#define KHRN_REQ_INIT			0x01
#define KHRN_REQ_UMEM_ACQUIRE		0x05
#define KHRN_REQ_UMEM_RELEASE		0x07
#define KHRN_REQ_UMEM_WRAP		0x0a
#define KHRN_REQ_TASK_BIN		0x1a
#define KHRN_REQ_TASK_RENDER		0x1b
#define KHRN_REQ_UNMEM_TRANSMIT		0x1c
#define KHRN_REQ_TASK_SHOW		0x1e
#define KHRN_REQ_WAIT			0x20

/* Verified KHRN_IMAGE_FORMAT_T values from BCM28155 gralloc.capri.so & libGLES_vc4.so */
#define KHRN_FMT_ABGR_8888_RSO		0x00009428U
#define KHRN_FMT_XBGR_8888_RSO		0x00008428U
#define KHRN_FMT_ARGB_8888_RSO		0x0000f428U
#define KHRN_FMT_XRGB_8888_RSO		0x0000e428U
#define KHRN_FMT_RGB_565_RSO		0x0001a418U

#define KHRN_SLOW_DEPS_BASE		0x4000000000000001ULL

struct khrn_task_show_payload {
	u32 stream;
	u32 format;
	u16 width;
	u16 height;
	u32 stride;
	u32 umem_hdl;
	u32 offset;
	u32 flags0;
	u32 flags1;
} __packed;

/* Special fixup handles recognized by BCM28155 VC4 firmware */
#define KHRN_FIX_FRUIT_SELF		0xfffffffbU
#define KHRN_FIX_TILE_ALLOC_ADDR	0xfffffffdU
#define KHRN_FIX_TILE_STATE_ADDR	0xfffffffeU
#define KHRN_FIX_TILE_ALLOC_SIZE	0xffffffffU

/* Persistent CMA scratch ring for relocated shader_rec + uniforms */
#define VC_KONA_EXEC_BUF_SIZE		(2 * 1024 * 1024)
#define VC_KONA_EXEC_SLOTS		8
#define VC_KONA_EXEC_SLOT_SIZE		(VC_KONA_EXEC_BUF_SIZE / VC_KONA_EXEC_SLOTS)
#define VC_KONA_MAX_SHADER_STATES	1024

struct vc_kona_drm;

struct vc_kona_fence {
	struct dma_fence base;
};

struct vc_kona_job_slot {
	struct vc_kona_drm *vc;
	struct work_struct retire_work;
	struct completion retired;
	u64 seqno;
	u64 render_id;
	struct dma_fence *fence;
	struct drm_gem_object **bos;
	u32 bo_count;
};

struct vc_kona_bo {
	struct drm_gem_dma_object base;
	struct vc4_validated_shader_info *validated_shader;
	u64 modifier;
	u64 seqno;
	u64 last_render_id;
	struct dma_fence *last_fence;
	u32 vc_umem_hdl;
	u32 wfc_stream;
	u64 wfc_shown_seqno;
	u32 wfc_shown_epoch;
	u32 wfc_shown_fmt;
	u16 wfc_shown_w;
	u16 wfc_shown_h;
	u32 wfc_shown_pitch;
	u32 wfc_shown_off;
	bool is_shader;
};

struct vc_kona_shader_state {
	u32 addr;
	u32 max_index;
};

struct vc_kona_fmem {
	u8 *buf;
	u32 front_pos;
	u32 back_pos;
	u32 cur_fix_off;
	bool overflow;
};

struct vc_kona_drm {
	struct drm_device drm;
	struct drm_plane planes[VC_KONA_NUM_PLANES];
	u32 num_planes;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;

	/* Display state */
	u32 width;
	u32 height;
	u32 width_mm;
	u32 height_mm;
	bool suspended;
	struct hrtimer vblank_timer;
	bool vblank_enabled;

	/* VCHIQ connection */
	struct vchiq_instance *vchiq_inst;
	phys_addr_t vc_mem_phys;

	/* VCHIQ 'WFCI' v10 multi-plane HVS display channel */
	struct mutex wfc_mutex;
	unsigned int wfc_svc;
	bool wfc_ready;
	u32 wfc_ctx_id;
	u32 wfc_next_stream_id;
	u32 wfc_epoch;
	u32 wfc_commit_count;
	u32 wfc_waiter_seq;
	u32 wfc_pending_cb_seq;
	struct completion wfc_reply_done;
	struct completion wfc_commit_done;
	u8 wfc_reply_buf[64];
	u32 wfc_reply_len;
	struct wfc_commit_scene_msg wfc_commit_msg;

	/* VCHIQ 'dspc' v2 LCD panel power control */
	struct mutex dspc_mutex;
	unsigned int dspc_svc;
	bool dspc_ready;
	u32 dspc_tag;
	u32 dspc_power;
	struct completion dspc_reply_done;
	u8 dspc_reply_buf[64];
	u32 dspc_reply_len;

	/* VCHIQ 'FBUF' display fallback channel */
	struct mutex fb_mutex;
	unsigned int fb_svc;
	bool fb_ready;
	struct completion fb_reply_done;
	u8 fb_reply_buf[64];
	u32 fb_reply_len;
	u32 fb_res_handle;
	u32 fb_line_bytes;
	u32 fb_frame_bytes;
	u32 fb_active_frame;
	void __iomem *vc_fb_base;
	size_t vc_fb_size;

	/* VCHIQ 'KHST'/'KHAB' 3D channel (lock order: khst_rpc_mutex -> khst_tx_mutex,
	 * submit_mutex -> khst_tx_mutex)
	 */
	struct mutex submit_mutex;
	struct mutex khst_rpc_mutex;
	struct mutex khst_tx_mutex;
	unsigned int khst_svc;
	unsigned int khab_svc;
	bool khrn_ready;
	bool khrn_v3d_enabled;
	u32 khrn_timeouts;
	u64 khrn_deps_seq;
	u64 khrn_slow_deps_seq;
	u64 khrn_last_bulk_id;
	u64 khrn_last_bin_id;
	u64 khrn_last_render_id;
	struct completion khst_reply_done;
	u8 khst_reply_buf[128];
	u32 khst_reply_len;
	u8 khrn_wire_buf[VC_KHRN_WIRE_MAX];
	u8 *khrn_fmem_buf;

	/* Persistent CMA scratch ring for relocated shader recs & uniforms */
	void *exec_vaddr;
	dma_addr_t exec_dma;
	size_t exec_size;

	/* Pipelined 3D job slots & dma_fence retirement */
	struct workqueue_struct *retire_wq;
	struct vc_kona_job_slot slots[VC_KONA_EXEC_SLOTS];
	u32 slot_head;
	u64 fence_context;
	spinlock_t fence_lock;
	atomic64_t next_seqno;
	u64 finished_seqno;
	u64 finished_render_id;
};

static inline struct vc_kona_drm *to_vc_kona(struct drm_device *drm)
{
	return container_of(drm, struct vc_kona_drm, drm);
}

static inline struct vc_kona_bo *to_vc_kona_bo(struct drm_gem_object *obj)
{
	return container_of(to_drm_gem_dma_obj(obj), struct vc_kona_bo, base);
}

/* ---- VCHIQ 'WFCI' v10 Multi-Plane HVS Compositor Helpers ---- */

static int vc_wfc_vchiq_cb(struct vchiq_instance *inst, enum vchiq_reason reason,
			   struct vchiq_header *hdr, unsigned int handle,
			   void *bulk_userdata)
{
	struct vc_kona_drm *vc = vchiq_get_service_userdata(inst, handle);

	if (reason == VCHIQ_MESSAGE_AVAILABLE && hdr) {
		if (vc && hdr->size >= sizeof(struct wfc_ipc_hdr)) {
			const u32 *w = (const u32 *)hdr->data;
			u32 msg_type = w[1];

			if (msg_type == WFC_IPC_MSG_CALLBACK) {
				complete(&vc->wfc_commit_done);
			} else if (msg_type == WFC_IPC_MSG_CONTEXT_EVENT) {
				u32 ev_mask = hdr->size >= 20 ? w[4] : 0;

				dev_info_once(vc->drm.dev,
					      "WFCI HW VSync/context event active (mask=0x%x, sz=%u)\n",
					      ev_mask, hdr->size);
				if ((ev_mask & 1) && READ_ONCE(vc->vblank_enabled)) {
					drm_crtc_handle_vblank(&vc->crtc);
					hrtimer_start(&vc->vblank_timer,
						      ns_to_ktime(VC_KONA_VBLANK_PERIOD_NS),
						      HRTIMER_MODE_REL);
				}
			} else {
				u32 payload_len = hdr->size - sizeof(struct wfc_ipc_hdr);
				u32 copy_len = min_t(u32, payload_len,
						     sizeof(vc->wfc_reply_buf));

				if (copy_len)
					memcpy(vc->wfc_reply_buf,
					       (const u8 *)hdr->data + sizeof(struct wfc_ipc_hdr),
					       copy_len);
				vc->wfc_reply_len = copy_len;
				complete(&vc->wfc_reply_done);
			}
		}
		vchiq_release_message(inst, handle, hdr);
	}
	return 0;
}

static int vc_wfc_send(struct vc_kona_drm *vc, void *msg, u32 len)
{
	struct wfc_ipc_hdr *hdr = msg;
	int ret;

	hdr->magic = VC_WFC_MAGIC;
	hdr->waiter = 0;

	vchiq_use_service(vc->vchiq_inst, vc->wfc_svc);
	ret = vchiq_queue_kernel_message(vc->vchiq_inst, vc->wfc_svc, msg, len);
	vchiq_release_service(vc->vchiq_inst, vc->wfc_svc);
	return ret;
}

static int vc_wfc_sendwait(struct vc_kona_drm *vc, void *msg, u32 len,
			   void *resp, u32 resp_len, unsigned int timeout_ms)
{
	struct wfc_ipc_hdr *hdr = msg;
	int ret;

	hdr->magic = VC_WFC_MAGIC;
	hdr->waiter = ++vc->wfc_waiter_seq;
	if (!hdr->waiter)
		hdr->waiter = ++vc->wfc_waiter_seq;

	reinit_completion(&vc->wfc_reply_done);
	vchiq_use_service(vc->vchiq_inst, vc->wfc_svc);
	ret = vchiq_queue_kernel_message(vc->vchiq_inst, vc->wfc_svc, msg, len);
	if (ret) {
		vchiq_release_service(vc->vchiq_inst, vc->wfc_svc);
		return ret;
	}

	if (!wait_for_completion_timeout(&vc->wfc_reply_done,
					 msecs_to_jiffies(timeout_ms))) {
		vchiq_release_service(vc->vchiq_inst, vc->wfc_svc);
		return -ETIMEDOUT;
	}

	vchiq_release_service(vc->vchiq_inst, vc->wfc_svc);
	if (resp && resp_len) {
		if (vc->wfc_reply_len < resp_len)
			return -EIO;
		memcpy(resp, vc->wfc_reply_buf, resp_len);
	}
	return 0;
}

static int vc_wfc_commit_scene(struct vc_kona_drm *vc,
			       const struct wfc_scene *scene, bool sync)
{
	struct wfc_commit_scene_msg *msg = &vc->wfc_commit_msg;
	u32 status = 0;
	int tries, ret;

	BUILD_BUG_ON(sizeof(struct wfc_element) != 0x3c);
	BUILD_BUG_ON(sizeof(struct wfc_scene) != 0x1fc);
	BUILD_BUG_ON(sizeof(struct wfc_commit_scene_msg) != 0x218);

	memset(msg, 0, sizeof(*msg));
	msg->hdr.type = WFC_IPC_MSG_COMMIT_SCENE;
	msg->ctx_id = vc->wfc_ctx_id;
	msg->flags = sync ? 3U : 2U;
	if (sync) {
		msg->cb_fn = 0x57464343U; /* non-zero cookie echoed in 0x18 callback */
		msg->cb_data = ++vc->wfc_pending_cb_seq;
	}
	memcpy(&msg->scene, scene, sizeof(*scene));

	for (tries = 0; tries < 25; tries++) {
		if (sync)
			reinit_completion(&vc->wfc_commit_done);
		ret = vc_wfc_sendwait(vc, msg, sizeof(*msg),
				      &status, sizeof(status), 500);
		if (ret)
			return ret;
		if (status == 0)
			break;
		if (status != 1)
			return -EIO;
		usleep_range(500, 1000);
	}
	if (status != 0)
		return -EBUSY;

	if (sync) {
		if (!wait_for_completion_timeout(&vc->wfc_commit_done,
						 msecs_to_jiffies(200)))
			dev_warn_ratelimited(vc->drm.dev,
					     "WFCI commit_scene callback timeout (commit=%u)\n",
					     scene->commit_count);
	}
	return 0;
}

static u32 vc_wfc_stream_create_locked(struct vc_kona_drm *vc)
{
	u32 id;
	u32 smsg[8];
	u32 shdl = 0;

	if (!vc->wfc_ready)
		return 0;

	if (vc->wfc_next_stream_id < VC_WFC_STREAM_BASE_ID)
		vc->wfc_next_stream_id = VC_WFC_STREAM_BASE_ID;
	id = vc->wfc_next_stream_id++;

	smsg[0] = 0;
	smsg[1] = WFC_IPC_MSG_STREAM_CREATE;
	smsg[2] = 0;
	smsg[3] = id;
	smsg[4] = 8;
	smsg[5] = 0;
	smsg[6] = 1;
	smsg[7] = 0;

	if (vc_wfc_sendwait(vc, smsg, sizeof(smsg), &shdl, sizeof(shdl), 500) || !shdl)
		return 0;
	return shdl;
}

static void vc_wfc_stream_destroy_locked(struct vc_kona_drm *vc, u32 shdl)
{
	u32 sdest[6] = {
		0, WFC_IPC_MSG_STREAM_DESTROY, 0,
		shdl, 1, 0
	};

	if (vc->wfc_ready && shdl)
		vc_wfc_send(vc, sdest, sizeof(sdest));
}

static void vc_wfc_shutdown(struct vc_kona_drm *vc)
{
	if (!vc->wfc_svc)
		return;

	if (vc->wfc_ready) {
		u32 mask_msg[4] = { 0, WFC_IPC_MSG_SET_UPDATE_LISTENER, 0, 0 };
		u32 deact_msg[4] = { 0, WFC_IPC_MSG_DEACTIVATE, 0, vc->wfc_ctx_id };
		u32 dest_ctx[4] = { 0, WFC_IPC_MSG_DESTROY_CONTEXT, 0, vc->wfc_ctx_id };

		vc_wfc_send(vc, mask_msg, sizeof(mask_msg));
		vc_wfc_send(vc, deact_msg, sizeof(deact_msg));
		vc_wfc_send(vc, dest_ctx, sizeof(dest_ctx));
		vc->wfc_ready = false;
	}

	vchiq_close_service(vc->vchiq_inst, vc->wfc_svc);
	vc->wfc_svc = 0;
}

/* ---- VCHIQ 'FBUF' Display Fallback Helpers ---- */

static int vc_fb_vchiq_cb(struct vchiq_instance *inst, enum vchiq_reason reason,
			  struct vchiq_header *hdr, unsigned int handle,
			  void *bulk_userdata)
{
	struct vc_kona_drm *vc = vchiq_get_service_userdata(inst, handle);

	if (reason == VCHIQ_MESSAGE_AVAILABLE && hdr) {
		if (vc) {
			u32 copy_len = min_t(u32, hdr->size, sizeof(vc->fb_reply_buf));

			memcpy(vc->fb_reply_buf, hdr->data, copy_len);
			vc->fb_reply_len = copy_len;
			complete(&vc->fb_reply_done);
		}
		vchiq_release_message(inst, handle, hdr);
	}
	return 0;
}

static int vc_fb_rpc(struct vc_kona_drm *vc, void *req, u32 req_len,
		     void *resp, u32 resp_len)
{
	int ret;

	if (!vc->fb_ready)
		return -ENODEV;

	reinit_completion(&vc->fb_reply_done);
	vchiq_use_service(vc->vchiq_inst, vc->fb_svc);
	ret = vchiq_queue_kernel_message(vc->vchiq_inst, vc->fb_svc, req, req_len);
	if (ret) {
		vchiq_release_service(vc->vchiq_inst, vc->fb_svc);
		return ret;
	}

	if (!wait_for_completion_timeout(&vc->fb_reply_done, msecs_to_jiffies(2000))) {
		vchiq_release_service(vc->vchiq_inst, vc->fb_svc);
		return -ETIMEDOUT;
	}

	vchiq_release_service(vc->vchiq_inst, vc->fb_svc);
	if (resp && resp_len) {
		if (vc->fb_reply_len < resp_len)
			return -EIO;
		memcpy(resp, vc->fb_reply_buf, resp_len);
	}
	return 0;
}

/* ---- VCHIQ 'dspc' v2 LCD Panel Power Control ---- */

static int vc_dspc_vchiq_cb(struct vchiq_instance *inst, enum vchiq_reason reason,
			    struct vchiq_header *hdr, unsigned int handle,
			    void *bulk_userdata)
{
	struct vc_kona_drm *vc = vchiq_get_service_userdata(inst, handle);

	if (reason == VCHIQ_MESSAGE_AVAILABLE && hdr) {
		if (vc) {
			u32 copy_len = min_t(u32, hdr->size, sizeof(vc->dspc_reply_buf));

			memcpy(vc->dspc_reply_buf, hdr->data, copy_len);
			vc->dspc_reply_len = copy_len;
			complete(&vc->dspc_reply_done);
		}
		vchiq_release_message(inst, handle, hdr);
	}
	return 0;
}

static int vc_dspc_rpc(struct vc_kona_drm *vc, u32 command, const u32 *params,
		       size_t params_count, const void *extra_in,
		       size_t extra_in_len, void *extra_out, size_t extra_max,
		       size_t *extra_len_out)
{
	struct {
		struct vc_dspc_req req;
		u8 data[16];
	} __packed tx;
	struct vc_dspc_rsp rsp;
	size_t i;
	int ret;

	if (!vc->dspc_ready)
		return -ENODEV;
	if (extra_in_len > sizeof(tx.data))
		return -EINVAL;

	mutex_lock(&vc->dspc_mutex);

	memset(&tx, 0, sizeof(tx));
	tx.req.magic_header = VC_DSPC_MAGIC_HEADER;
	tx.req.response_tag = ++vc->dspc_tag;
	tx.req.command = command;
	tx.req.display = 0;
	for (i = 0; i < params_count && i < ARRAY_SIZE(tx.req.params); i++)
		tx.req.params[i] = params[i];
	tx.req.magic_footer = VC_DSPC_MAGIC_FOOTER;
	if (extra_in && extra_in_len)
		memcpy(tx.data, extra_in, extra_in_len);

	reinit_completion(&vc->dspc_reply_done);
	vchiq_use_service(vc->vchiq_inst, vc->dspc_svc);
	ret = vchiq_queue_kernel_message(vc->vchiq_inst, vc->dspc_svc,
					 &tx, sizeof(tx.req) + extra_in_len);
	if (ret) {
		vchiq_release_service(vc->vchiq_inst, vc->dspc_svc);
		mutex_unlock(&vc->dspc_mutex);
		return ret;
	}

	if (!wait_for_completion_timeout(&vc->dspc_reply_done,
					 msecs_to_jiffies(2000))) {
		vchiq_release_service(vc->vchiq_inst, vc->dspc_svc);
		mutex_unlock(&vc->dspc_mutex);
		dev_warn(vc->drm.dev, "VCHIQ 'dspc' cmd %u timed out\n", command);
		return -ETIMEDOUT;
	}

	vchiq_release_service(vc->vchiq_inst, vc->dspc_svc);

	if (vc->dspc_reply_len < sizeof(rsp)) {
		mutex_unlock(&vc->dspc_mutex);
		return -EIO;
	}
	memcpy(&rsp, vc->dspc_reply_buf, sizeof(rsp));
	if (extra_out && extra_max) {
		size_t avail = vc->dspc_reply_len - sizeof(rsp);
		size_t to_copy = min(avail, extra_max);

		if (to_copy)
			memcpy(extra_out, vc->dspc_reply_buf + sizeof(rsp), to_copy);
		if (extra_len_out)
			*extra_len_out = to_copy;
	}
	mutex_unlock(&vc->dspc_mutex);

	return rsp.result ? -EIO : 0;
}

static void vc_dspc_cabc_off(struct vc_kona_drm *vc)
{
	u32 params[2] = { 0x55, 1 };
	u8 val = 0x00;
	int ret;

	ret = vc_dspc_rpc(vc, VC_DSPC_CMD_CONTROL_WRITE, params, 2,
			  &val, sizeof(val), NULL, 0, NULL);
	if (ret)
		dev_warn(vc->drm.dev, "VCHIQ 'dspc' CABC off failed (%d)\n", ret);
	msleep(5);
}

static void vc_dspc_set_power(struct vc_kona_drm *vc, u32 power_level)
{
	u32 prev;
	int ret;

	if (!vc->dspc_ready || vc->dspc_power == power_level)
		return;

	prev = vc->dspc_power;
	ret = vc_dspc_rpc(vc, VC_DSPC_CMD_SET_POWER, &power_level, 1,
			  NULL, 0, NULL, 0, NULL);
	dev_info(vc->drm.dev, "VCHIQ 'dspc' set_power(%u -> %u) ret=%d\n",
		 prev, power_level, ret);
	if (ret) {
		dev_warn(vc->drm.dev, "VCHIQ 'dspc' set_power(%u) failed (%d)\n",
			 power_level, ret);
		return;
	}

	vc->dspc_power = power_level;
	if (prev == VC_DSPC_POWER_OFF && power_level == VC_DSPC_POWER_FULL)
		vc_dspc_cabc_off(vc);
}

static void vc_dspc_init(struct vc_kona_drm *vc)
{
	struct vchiq_service_params_kernel params;
	char name[48];
	size_t name_len = 0;

	memset(&params, 0, sizeof(params));
	params.fourcc = VC_DSPC_FOURCC;
	params.callback = vc_dspc_vchiq_cb;
	params.userdata = vc;
	params.version = VC_DSPC_VER;
	params.version_min = VC_DSPC_VER;

	if (vchiq_open_service(vc->vchiq_inst, &params, &vc->dspc_svc) != 0) {
		dev_warn(vc->drm.dev, "VCHIQ 'dspc' v2 service unavailable\n");
		return;
	}

	vchiq_release_service(vc->vchiq_inst, vc->dspc_svc);
	vc->dspc_ready = true;
	vc->dspc_power = VC_DSPC_POWER_FULL;

	memset(name, 0, sizeof(name));
	if (vc_dspc_rpc(vc, VC_DSPC_CMD_GET_NAME, NULL, 0, NULL, 0,
			name, sizeof(name) - 1, &name_len) == 0 && name_len)
		dev_info(vc->drm.dev, "VCHIQ 'dspc' v2 LCD panel ready: %s\n", name);
	else
		dev_info(vc->drm.dev, "VCHIQ 'dspc' v2 LCD panel power control ready\n");
}

/* ---- VCHIQ 'KHST'/'KHAB' v15 Wire Protocol Helpers ---- */

static int vc_khst_vchiq_cb(struct vchiq_instance *inst, enum vchiq_reason reason,
			    struct vchiq_header *hdr, unsigned int handle,
			    void *bulk_userdata)
{
	struct vc_kona_drm *vc = vchiq_get_service_userdata(inst, handle);

	if (reason == VCHIQ_MESSAGE_AVAILABLE && hdr) {
		if (vc) {
			u32 copy_len = min_t(u32, hdr->size, sizeof(vc->khst_reply_buf));

			memcpy(vc->khst_reply_buf, hdr->data, copy_len);
			vc->khst_reply_len = copy_len;
			complete(&vc->khst_reply_done);
		}
		vchiq_release_message(inst, handle, hdr);
	}
	return 0;
}

static int vc_khab_vchiq_cb(struct vchiq_instance *inst, enum vchiq_reason reason,
			    struct vchiq_header *hdr, unsigned int handle,
			    void *bulk_userdata)
{
	struct vc_kona_drm *vc = vchiq_get_service_userdata(inst, handle);

	if (reason == VCHIQ_MESSAGE_AVAILABLE && hdr) {
		if (vc && hdr->size >= 12) {
			const u32 *w = (const u32 *)hdr->data;

			if (w[2] == 0 || w[2] == 4)
				dev_warn_ratelimited(vc->drm.dev,
						     "VCHIQ 'KHAB' async msg type=%u a=0x%x b=0x%x\n",
						     w[2],
						     hdr->size >= 16 ? w[3] : 0,
						     hdr->size >= 20 ? w[4] : 0);
		}
		vchiq_release_message(inst, handle, hdr);
	}
	return 0;
}

/*
 * Exact serialized 'KHST' v15 wire message layout (verified via Ghidra
 * FUN_00048364 / khrn_fruit_transmit / khrn_channel_send in libGLES_vc4.so):
 *
 *   [0x00..0x77] u64 deps[15]       (120 bytes)
 *   [0x78..0x7f] u64 deps_id        (8 bytes, monotonic >= 1)
 *   [0x80..0x87] u32 xp_deps[2]     (8 bytes)
 *   [0x88..0x8b] u32 req_type       (4 bytes)
 *   [0x8c..    ] payload            (variable by req_type)
 *   [end-4..end] u32 total_wire_len (4 bytes, includes this field)
 *
 * Caller must hold khst_tx_mutex. For expect_reply=true, caller must also hold
 * khst_rpc_mutex (and khst_tx_mutex is released before sleeping on reply so
 * fire-and-forget GPU submissions never block behind KHRN_REQ_WAIT).
 */
static int vc_khrn_send_wire_locked(struct vc_kona_drm *vc, u32 req_type,
				    u64 dep0, u64 dep1, u32 xp_dep0,
				    u64 *out_deps_id,
				    const void *payload, u32 payload_len,
				    bool expect_reply, bool slow)
{
	u32 wire_len = 140 + payload_len + 4;
	u8 *p = vc->khrn_wire_buf;
	u64 deps_id;
	int ret;

	if (wire_len > sizeof(vc->khrn_wire_buf))
		return -EINVAL;

	if (slow) {
		/*
		 * Exact khrn_deps_init_slow() semantics from libGLES_vc4.so:
		 * slow tasks (KHRN_REQ_TASK_SHOW) use bit 62 namespace
		 * 0x4000000000000001++ and chain sequentially via deps[0] so
		 * fast-queue KHRN_REQ_WAIT (bit 63) never stalls on display.
		 */
		deps_id = vc->khrn_slow_deps_seq++;
		dep0 = (deps_id != KHRN_SLOW_DEPS_BASE) ? (deps_id - 1) : 0;
		dep1 = 0;
	} else {
		deps_id = vc->khrn_deps_seq++;
	}
	if (out_deps_id)
		*out_deps_id = deps_id;

	memset(p, 0, 140);
	if (dep0)
		memcpy(p, &dep0, sizeof(dep0));
	if (dep1 && dep1 != dep0)
		memcpy(p + 8, &dep1, sizeof(dep1));
	memcpy(p + 120, &deps_id, sizeof(deps_id));
	if (xp_dep0)
		memcpy(p + 128, &xp_dep0, sizeof(xp_dep0));
	memcpy(p + 136, &req_type, sizeof(req_type));
	if (payload && payload_len)
		memcpy(p + 140, payload, payload_len);
	memcpy(p + 140 + payload_len, &wire_len, sizeof(wire_len));

	if (expect_reply)
		reinit_completion(&vc->khst_reply_done);

	vchiq_use_service(vc->vchiq_inst, vc->khst_svc);
	ret = vchiq_queue_kernel_message(vc->vchiq_inst, vc->khst_svc,
					 p, wire_len);
	if (ret || !expect_reply)
		vchiq_release_service(vc->vchiq_inst, vc->khst_svc);
	return ret;
}

static int vc_khrn_rpc(struct vc_kona_drm *vc, u32 req_type,
		       u64 dep0, u64 dep1, u32 xp_dep0, u64 *out_deps_id,
		       const void *payload, u32 payload_len,
		       void *reply, u32 reply_len, unsigned int timeout_ms)
{
	int ret;

	mutex_lock(&vc->khst_rpc_mutex);
	mutex_lock(&vc->khst_tx_mutex);
	ret = vc_khrn_send_wire_locked(vc, req_type, dep0, dep1, xp_dep0,
				       out_deps_id, payload, payload_len,
				       true, false);
	mutex_unlock(&vc->khst_tx_mutex);
	if (ret) {
		mutex_unlock(&vc->khst_rpc_mutex);
		return ret;
	}

	if (!wait_for_completion_timeout(&vc->khst_reply_done,
					 msecs_to_jiffies(timeout_ms))) {
		vchiq_release_service(vc->vchiq_inst, vc->khst_svc);
		mutex_unlock(&vc->khst_rpc_mutex);
		return -ETIMEDOUT;
	}

	vchiq_release_service(vc->vchiq_inst, vc->khst_svc);
	if (reply && reply_len) {
		if (vc->khst_reply_len < reply_len) {
			mutex_unlock(&vc->khst_rpc_mutex);
			return -EIO;
		}
		memcpy(reply, vc->khst_reply_buf, reply_len);
	}
	mutex_unlock(&vc->khst_rpc_mutex);
	return 0;
}

static int vc_khrn_handshake(struct vc_kona_drm *vc)
{
	u32 resp[VC_KHRN_INIT_REPLY_LEN / sizeof(u32)];
	int ret;

	memset(resp, 0, sizeof(resp));
	ret = vc_khrn_rpc(vc, KHRN_REQ_INIT, 0, 0, 0, NULL, NULL, 0,
			  resp, sizeof(resp), 2000);
	if (ret) {
		dev_warn(vc->drm.dev,
			 "VCHIQ 'KHST' KHRN_REQ_INIT handshake failed (%d, rx=%u)\n",
			 ret, vc->khst_reply_len);
		return ret;
	}

	dev_info(vc->drm.dev,
		 "VCHIQ 'KHST' v15 init OK (rx=%u bytes, w0=0x%08x w1=0x%08x w2=0x%08x)\n",
		 vc->khst_reply_len, resp[0], resp[1], resp[2]);
	return 0;
}

static u32 vc_khrn_umem_wrap(struct vc_kona_drm *vc, u32 vc_bus_addr, u32 size)
{
	u32 payload[2] = { size, vc_bus_addr };
	u32 hdl = 0;
	int ret;

	if (!vc->khrn_ready || !size)
		return 0;

	ret = vc_khrn_rpc(vc, KHRN_REQ_UMEM_WRAP, 0, 0, 0, NULL,
			  payload, sizeof(payload), &hdl, sizeof(hdl), 500);
	if (ret) {
		dev_warn_ratelimited(vc->drm.dev,
				     "KHRN_REQ_UMEM_WRAP failed (addr=0x%x sz=%u ret=%d)\n",
				     vc_bus_addr, size, ret);
		return 0;
	}
	return hdl;
}

static int vc_khrn_umem_acquire(struct vc_kona_drm *vc, u32 umem_hdl)
{
	int ret;

	if (!vc->khrn_ready || !umem_hdl)
		return -EINVAL;

	mutex_lock(&vc->khst_tx_mutex);
	ret = vc_khrn_send_wire_locked(vc, KHRN_REQ_UMEM_ACQUIRE, 0, 0, 0,
				       NULL, &umem_hdl, sizeof(umem_hdl),
				       false, false);
	mutex_unlock(&vc->khst_tx_mutex);
	return ret;
}

static int vc_khrn_umem_release(struct vc_kona_drm *vc, u32 umem_hdl)
{
	int ret;

	if (!vc->khrn_ready || !umem_hdl)
		return 0;

	mutex_lock(&vc->khst_tx_mutex);
	ret = vc_khrn_send_wire_locked(vc, KHRN_REQ_UMEM_RELEASE, 0, 0, 0,
				       NULL, &umem_hdl, sizeof(umem_hdl),
				       false, false);
	mutex_unlock(&vc->khst_tx_mutex);
	return ret;
}

static int vc_khrn_task_show(struct vc_kona_drm *vc, u32 stream, u32 format,
			     u16 width, u16 height, u32 stride,
			     u32 umem_hdl, u32 offset, u64 *out_show_id)
{
	struct khrn_task_show_payload payload = {
		.stream = stream,
		.format = format,
		.width = width,
		.height = height,
		.stride = stride,
		.umem_hdl = umem_hdl,
		.offset = offset,
		.flags0 = vc_kona_wfc_invert_y ? 1U : 0U,
		.flags1 = 1U,
	};
	int ret;

	BUILD_BUG_ON(sizeof(payload) != 32);

	mutex_lock(&vc->khst_tx_mutex);
	ret = vc_khrn_send_wire_locked(vc, KHRN_REQ_TASK_SHOW,
				       0, 0, umem_hdl, out_show_id,
				       &payload, sizeof(payload), false, true);
	mutex_unlock(&vc->khst_tx_mutex);
	return ret;
}

/* Caller holds khst_tx_mutex */
static int vc_khrn_unmem_transmit_locked(struct vc_kona_drm *vc,
					 const void *front, u32 front_len,
					 const void *back, u32 back_len,
					 u64 *out_upload_id)
{
	u32 payload[17];
	u64 dep0 = vc->khrn_last_bulk_id;
	u64 upload_id = 0;
	int ret;

	memset(payload, 0, sizeof(payload));
	payload[0] = 2; /* count = 2 chunks (front + back) */
	payload[1] = front_len;
	payload[2] = back_len;

	ret = vc_khrn_send_wire_locked(vc, KHRN_REQ_UNMEM_TRANSMIT, dep0, 0, 0,
				       &upload_id, payload, sizeof(payload),
				       false, false);
	if (ret)
		return ret;

	vc->khrn_last_bulk_id = upload_id;
	if (out_upload_id)
		*out_upload_id = upload_id;

	vchiq_use_service(vc->vchiq_inst, vc->khst_svc);
	ret = vchiq_bulk_transmit(vc->vchiq_inst, vc->khst_svc, front, front_len,
				  NULL, VCHIQ_BULK_MODE_BLOCKING);
	if (!ret)
		ret = vchiq_bulk_transmit(vc->vchiq_inst, vc->khst_svc, back, back_len,
					  NULL, VCHIQ_BULK_MODE_BLOCKING);
	vchiq_release_service(vc->vchiq_inst, vc->khst_svc);
	return ret;
}

/* Caller holds khst_tx_mutex */
static int vc_khrn_submit_bin_render_locked(struct vc_kona_drm *vc, u32 req_type,
					    u64 dep0, u64 dep1, u64 upload_id,
					    u32 bin_mem_req, u64 *out_task_id)
{
	u8 payload[44];
	u32 w[8];
	u32 cookie = 0;

	w[0] = (req_type == KHRN_REQ_TASK_RENDER) ? 1U : 0U;
	w[1] = 0;
	w[2] = 0x12; /* glxx_hw_render_state_flush parameter */
	w[3] = bin_mem_req; /* xtiles * ytiles * 0x50 */
	w[4] = 0;
	w[5] = 1;
	w[6] = 0xf;
	w[7] = 0xf;

	memcpy(payload, w, sizeof(w));
	memcpy(payload + 32, &upload_id, sizeof(upload_id));
	memcpy(payload + 40, &cookie, sizeof(cookie));

	return vc_khrn_send_wire_locked(vc, req_type, dep0, dep1, 0,
					out_task_id, payload, sizeof(payload),
					false, false);
}

static int vc_khrn_wait(struct vc_kona_drm *vc, u64 wait_for_id)
{
	u32 status = 0;
	u64 dep0;

	if (!vc->khrn_ready)
		return 0;

	dep0 = wait_for_id ? (wait_for_id | (1ULL << 63)) :
	       ((vc->khrn_deps_seq - 1) | (1ULL << 63));

	return vc_khrn_rpc(vc, KHRN_REQ_WAIT, dep0, 0, 0, NULL,
			   NULL, 0, &status, sizeof(status), 2000);
}

/* ---- 'khrn_fmem' Buffer & Fixup Builder ---- */

static void vc_fmem_init(struct vc_kona_fmem *fm, u8 *buf)
{
	u32 *blk;

	fm->buf = buf;
	fm->front_pos = VC_KHRN_FRUIT_HDR_SIZE;
	fm->back_pos = VC_KHRN_FMEM_SIZE - VC_KHRN_FIX_BLOCK_SIZE;
	fm->cur_fix_off = fm->back_pos;
	fm->overflow = false;

	memset(buf, 0, VC_KHRN_FRUIT_HDR_SIZE);
	blk = (u32 *)(buf + fm->cur_fix_off);
	memset(blk, 0, VC_KHRN_FIX_BLOCK_SIZE);
}

static bool vc_fmem_add_fix(struct vc_kona_fmem *fm, u32 target_off,
			    u32 handle, u32 addend)
{
	u32 *blk;
	u32 count;

	if (fm->overflow)
		return false;

	blk = (u32 *)(fm->buf + fm->cur_fix_off);
	count = blk[0x204 / 4];

	if (count >= VC_KHRN_FIX_ENTRIES) {
		u32 new_off;

		if (fm->back_pos < VC_KHRN_FIX_BLOCK_SIZE ||
		    fm->back_pos - VC_KHRN_FIX_BLOCK_SIZE < fm->front_pos + 32) {
			fm->overflow = true;
			return false;
		}
		new_off = (fm->back_pos - VC_KHRN_FIX_BLOCK_SIZE) & ~3U;
		blk[0x200 / 4] = new_off;
		fm->back_pos = new_off;
		fm->cur_fix_off = new_off;
		blk = (u32 *)(fm->buf + new_off);
		memset(blk, 0, VC_KHRN_FIX_BLOCK_SIZE);
		count = 0;
	}

	blk[count] = target_off;
	blk[0x20 + count] = handle;
	blk[0x40 + count] = addend;
	blk[0x60 + count] = 0;
	blk[0x204 / 4] = count + 1;
	return true;
}

static void *vc_fmem_alloc_front(struct vc_kona_fmem *fm, u32 len)
{
	void *p;

	if (fm->overflow || fm->front_pos + len + 16 > fm->back_pos) {
		fm->overflow = true;
		return NULL;
	}
	p = fm->buf + fm->front_pos;
	fm->front_pos += len;
	return p;
}

static inline void vc_fmem_u8(struct vc_kona_fmem *fm, u8 v)
{
	u8 *p = vc_fmem_alloc_front(fm, 1);

	if (p)
		*p = v;
}

static inline void vc_fmem_u16(struct vc_kona_fmem *fm, u16 v)
{
	u8 *p = vc_fmem_alloc_front(fm, 2);

	if (p)
		memcpy(p, &v, 2);
}

static inline void vc_fmem_u32(struct vc_kona_fmem *fm, u32 v)
{
	u8 *p = vc_fmem_alloc_front(fm, 4);

	if (p)
		memcpy(p, &v, 4);
}

static bool vc_kona_init_wfc(struct vc_kona_drm *vc)
{
	struct vchiq_service_params_kernel params;
	u32 pid_msg[5] = { 0, WFC_IPC_MSG_SET_CLIENT_PID, 0, 1, 0 };
	u32 ctx_msg[8] = {
		0, WFC_IPC_MSG_CREATE_CONTEXT, 0,
		VC_WFC_CTX_ID, WFC_CONTEXT_TYPE_ON_SCREEN, 0, 1, 0
	};
	u32 act_msg[4] = { 0, WFC_IPC_MSG_ACTIVATE, 0, VC_WFC_CTX_ID };
	u32 mask_msg[4] = { 0, WFC_IPC_MSG_SET_UPDATE_LISTENER, 0, 1 };
	u32 status = 0xffffffffU;
	u32 test_umem;
	int ret;

	if (!vc_kona_enable_wfc || !vc->khrn_ready)
		return false;

	/* Verify zero-copy ARM CMA wrapping works on this VC-Firmware */
	test_umem = vc_khrn_umem_wrap(vc, (u32)vc->exec_dma, PAGE_SIZE);
	if (!test_umem) {
		dev_warn(vc->drm.dev,
			 "KHRN_REQ_UMEM_WRAP unavailable for %pad, falling back to 'FBUF'\n",
			 &vc->exec_dma);
		return false;
	}
	vc_khrn_umem_release(vc, test_umem);

	memset(&params, 0, sizeof(params));
	params.fourcc = VC_WFC_FOURCC;
	params.callback = vc_wfc_vchiq_cb;
	params.userdata = vc;
	params.version = VC_WFC_VER;
	params.version_min = VC_WFC_VER_MIN;

	ret = vchiq_open_service(vc->vchiq_inst, &params, &vc->wfc_svc);
	if (ret) {
		dev_warn(vc->drm.dev, "VCHIQ 'WFCI' v10 open failed (%d)\n", ret);
		vc->wfc_svc = 0;
		return false;
	}
	vchiq_release_service(vc->vchiq_inst, vc->wfc_svc);

	ret = vc_wfc_send(vc, pid_msg, sizeof(pid_msg));
	if (ret)
		goto fail;

	ret = vc_wfc_sendwait(vc, ctx_msg, sizeof(ctx_msg),
			      &status, sizeof(status), 1000);
	if (ret || status == 0xffffffffU) {
		dev_warn(vc->drm.dev,
			 "WFCI create_context failed (ret=%d status=0x%x)\n",
			 ret, status);
		goto fail;
	}
	if ((status >> 16) && (status & 0xffffU)) {
		vc->width = status >> 16;
		vc->height = status & 0xffffU;
	}
	vc->wfc_ctx_id = VC_WFC_CTX_ID;
	vc->wfc_next_stream_id = VC_WFC_STREAM_BASE_ID;
	vc->wfc_epoch = 1;

	vc_wfc_send(vc, act_msg, sizeof(act_msg));
	vc_wfc_send(vc, mask_msg, sizeof(mask_msg));

	vc->wfc_ready = true;
	dev_info(vc->drm.dev,
		 "VCHIQ 'WFCI' v10 HVS compositor ready (ctx=0x%x, %u zero-copy planes, per-BO streams, test_umem=0x%x)\n",
		 vc->wfc_ctx_id, VC_KONA_NUM_PLANES, test_umem);
	return true;

fail:
	vc_wfc_shutdown(vc);
	return false;
}

static void vc_kona_init_vchiq(struct vc_kona_drm *vc)
{
	struct vchiq_state *state = vchiq_kona_get_state();
	struct vchiq_service_params_kernel params;
	struct vc_fb_get_scrn_info_req info_req;
	struct vc_fb_scrn_info_resp info_resp;
	struct vc_fb_alloc_req alloc_req;
	struct vc_fb_alloc_resp alloc_resp;
	int ret;

	if (!state) {
		dev_warn(vc->drm.dev, "VCHIQ state not ready yet\n");
		return;
	}

	vc->vc_mem_phys = vchiq_kona_get_vc_mem_phys();
	ret = vchiq_initialise(state, &vc->vchiq_inst);
	if (ret) {
		dev_err(vc->drm.dev, "vchiq_initialise failed (%d)\n", ret);
		return;
	}

	ret = vchiq_connect(vc->vchiq_inst);
	if (ret) {
		dev_err(vc->drm.dev, "vchiq_connect failed (%d)\n", ret);
		vchiq_shutdown(vc->vchiq_inst);
		vc->vchiq_inst = NULL;
		return;
	}

	/* 1. Open 'KHST' & 'KHAB' v15 services and perform KHRN_REQ_INIT handshake */
	memset(&params, 0, sizeof(params));
	params.fourcc = VC_KHST_FOURCC;
	params.callback = vc_khst_vchiq_cb;
	params.userdata = vc;
	params.version = VC_KHRN_VER;
	params.version_min = VC_KHRN_VER;

	if (vchiq_open_service(vc->vchiq_inst, &params, &vc->khst_svc) == 0) {
		vchiq_release_service(vc->vchiq_inst, vc->khst_svc);
		params.fourcc = VC_KHAB_FOURCC;
		params.callback = vc_khab_vchiq_cb;
		if (vchiq_open_service(vc->vchiq_inst, &params, &vc->khab_svc) == 0) {
			vchiq_release_service(vc->vchiq_inst, vc->khab_svc);
			if (vc_khrn_handshake(vc) == 0) {
				vc->khrn_ready = true;
				vc->khrn_v3d_enabled = true;
				dev_info(vc->drm.dev,
					 "VCHIQ 'KHST'/'KHAB' v15 V3D 2.1 hardware ready\n");
			}
		} else {
			dev_warn(vc->drm.dev, "VCHIQ 'KHAB' v15 service unavailable\n");
		}
	} else {
		dev_warn(vc->drm.dev, "VCHIQ 'KHST' v15 service unavailable\n");
	}

	/* 2. Open 'dspc' v2 LCD panel power control */
	vc_dspc_init(vc);

	/* 3. Prefer 'WFCI' v10 zero-copy multi-plane HVS compositor */
	if (vc_kona_init_wfc(vc))
		return;

	/* 3. Fallback: open 'FBUF' v2 single-plane double-buffered LCD FB */
	memset(&params, 0, sizeof(params));
	params.fourcc = VC_FB_FOURCC;
	params.callback = vc_fb_vchiq_cb;
	params.userdata = vc;
	params.version = VC_FB_VER;
	params.version_min = VC_FB_VER_MIN;

	if (vchiq_open_service(vc->vchiq_inst, &params, &vc->fb_svc) == 0) {
		vchiq_release_service(vc->vchiq_inst, vc->fb_svc);
		vc->fb_ready = true;

		info_req.type = VC_FB_MSG_GET_SCRN_INFO;
		info_req.scrn = 0;
		if (vc_fb_rpc(vc, &info_req, sizeof(info_req),
			      &info_resp, sizeof(info_resp)) == 0 &&
		    info_resp.width && info_resp.height) {
			vc->width = info_resp.width;
			vc->height = info_resp.height;
		}

		memset(&alloc_req, 0, sizeof(alloc_req));
		alloc_req.type = VC_FB_MSG_ALLOC;
		alloc_req.scrn = 0;
		alloc_req.width = vc->width;
		alloc_req.height = vc->height;
		alloc_req.bits_per_pixel = 32;
		alloc_req.num_frames = 2;
		alloc_req.layer = (u32)-50;
		alloc_req.alpha_per_pixel = 0;
		alloc_req.default_alpha = 255;
		alloc_req.scale = 1;
		alloc_req.nopad = 1;

		if (vc_fb_rpc(vc, &alloc_req, sizeof(alloc_req),
			      &alloc_resp, sizeof(alloc_resp)) == 0 &&
		    alloc_resp.res_handle && alloc_resp.res_mem) {
			phys_addr_t fb_phys = vc->vc_mem_phys +
					      (alloc_resp.res_mem & VC_MEM_ADDR_MASK);
			size_t total_sz = (size_t)alloc_resp.frame_bytes * 2;

			vc->fb_res_handle = alloc_resp.res_handle;
			vc->fb_line_bytes = alloc_resp.line_bytes;
			vc->fb_frame_bytes = alloc_resp.frame_bytes;
			vc->vc_fb_size = total_sz;
			vc->vc_fb_base = ioremap_wc(fb_phys, total_sz);
			dev_info(vc->drm.dev,
				 "VCHIQ 'FBUF' LCD fallback ready (%ux%u, pitch=%u, fb=%pa)\n",
				 vc->width, vc->height, vc->fb_line_bytes, &fb_phys);
		}
	} else {
		dev_warn(vc->drm.dev, "VCHIQ 'FBUF' service unavailable\n");
	}
}

/* ---- DMA Fence & Pipelined Job Retirement ---- */

static const char *vc_kona_fence_get_driver_name(struct dma_fence *fence)
{
	return "vc4";
}

static const char *vc_kona_fence_get_timeline_name(struct dma_fence *fence)
{
	return "vc4-kona";
}

static const struct dma_fence_ops vc_kona_fence_ops = {
	.get_driver_name = vc_kona_fence_get_driver_name,
	.get_timeline_name = vc_kona_fence_get_timeline_name,
};

static struct dma_fence *vc_kona_fence_create(struct vc_kona_drm *vc, u64 seqno)
{
	struct vc_kona_fence *f;

	f = kzalloc(sizeof(*f), GFP_KERNEL);
	if (!f)
		return NULL;

	dma_fence_init(&f->base, &vc_kona_fence_ops, &vc->fence_lock,
		       vc->fence_context, seqno);
	return &f->base;
}

static void vc_kona_retire_work(struct work_struct *work)
{
	struct vc_kona_job_slot *slot =
		container_of(work, struct vc_kona_job_slot, retire_work);
	struct vc_kona_drm *vc = slot->vc;
	int kh_ret;
	u32 i;

	if (slot->render_id && vc->khrn_v3d_enabled) {
		kh_ret = vc_khrn_wait(vc, slot->render_id);
		if (kh_ret) {
			dev_err_ratelimited(vc->drm.dev,
					    "V3D KHST wait failed (%d, seq=%llu, id=%llu)\n",
					    kh_ret, slot->seqno, slot->render_id);
			if (++vc->khrn_timeouts >= 8) {
				dev_err(vc->drm.dev,
					"Disabling V3D KHST offload after %u timeouts\n",
					vc->khrn_timeouts);
				vc->khrn_v3d_enabled = false;
			}
		} else {
			vc->khrn_timeouts = 0;
		}
	}

	if (slot->seqno > READ_ONCE(vc->finished_seqno))
		WRITE_ONCE(vc->finished_seqno, slot->seqno);
	if (slot->render_id > READ_ONCE(vc->finished_render_id))
		WRITE_ONCE(vc->finished_render_id, slot->render_id);

	/*
	 * Signal fence BEFORE releasing BO references so any final BO free
	 * waiting on bo->last_fence returns immediately without deadlocking.
	 */
	{
		struct dma_fence *fence;
		unsigned long flags;

		spin_lock_irqsave(&vc->fence_lock, flags);
		fence = slot->fence;
		slot->fence = NULL;
		slot->seqno = 0;
		spin_unlock_irqrestore(&vc->fence_lock, flags);

		if (fence) {
			dma_fence_signal(fence);
			dma_fence_put(fence);
		}
	}

	if (slot->bos) {
		for (i = 0; i < slot->bo_count; i++) {
			if (slot->bos[i])
				drm_gem_object_put(slot->bos[i]);
		}
		kvfree(slot->bos);
		slot->bos = NULL;
		slot->bo_count = 0;
	}

	slot->render_id = 0;
	complete_all(&slot->retired);
}

/* ---- DRM GEM BO Hooks ---- */

static void vc_kona_gem_free_object(struct drm_gem_object *obj)
{
	struct vc_kona_drm *vc = to_vc_kona(obj->dev);
	struct vc_kona_bo *bo = to_vc_kona_bo(obj);
	struct dma_fence *fence;
	unsigned long flags;

	spin_lock_irqsave(&vc->fence_lock, flags);
	fence = bo->last_fence;
	bo->last_fence = NULL;
	spin_unlock_irqrestore(&vc->fence_lock, flags);

	if (fence) {
		dma_fence_wait(fence, false);
		dma_fence_put(fence);
	}

	if (bo->wfc_stream) {
		mutex_lock(&vc->wfc_mutex);
		vc_wfc_stream_destroy_locked(vc, bo->wfc_stream);
		bo->wfc_stream = 0;
		mutex_unlock(&vc->wfc_mutex);
	}

	if (bo->vc_umem_hdl) {
		vc_khrn_umem_release(vc, bo->vc_umem_hdl);
		bo->vc_umem_hdl = 0;
	}

	if (bo->validated_shader) {
		kfree(bo->validated_shader->texture_samples);
		kfree(bo->validated_shader->uniform_addr_offsets);
		kfree(bo->validated_shader);
		bo->validated_shader = NULL;
	}
	drm_gem_dma_free(to_drm_gem_dma_obj(obj));
}

static const struct drm_gem_object_funcs vc_kona_gem_funcs = {
	.free		= vc_kona_gem_free_object,
	.print_info	= drm_gem_dma_object_print_info,
	.get_sg_table	= drm_gem_dma_object_get_sg_table,
	.vmap		= drm_gem_dma_object_vmap,
	.mmap		= drm_gem_dma_object_mmap,
	.vm_ops		= &drm_gem_dma_vm_ops,
};

static struct drm_gem_object *vc_kona_gem_create_object(struct drm_device *drm,
							size_t size)
{
	struct vc_kona_bo *bo;

	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	bo->modifier = DRM_FORMAT_MOD_LINEAR;
	bo->base.base.funcs = &vc_kona_gem_funcs;
	return &bo->base.base;
}

/* ---- VC4 UAPI IOCTLs ---- */

static int vc_kona_get_param_ioctl(struct drm_device *drm, void *data,
				   struct drm_file *file_priv)
{
	struct drm_vc4_get_param *args = data;

	if (args->pad != 0)
		return -EINVAL;

	switch (args->param) {
	case DRM_VC4_PARAM_V3D_IDENT0:
		args->value = VC_KONA_V3D_IDENT0;
		break;
	case DRM_VC4_PARAM_V3D_IDENT1:
		args->value = VC_KONA_V3D_IDENT1;
		break;
	case DRM_VC4_PARAM_V3D_IDENT2:
		args->value = VC_KONA_V3D_IDENT2;
		break;
	case DRM_VC4_PARAM_SUPPORTS_BRANCHES:
	case DRM_VC4_PARAM_SUPPORTS_ETC1:
	case DRM_VC4_PARAM_SUPPORTS_THREADED_FS:
	case DRM_VC4_PARAM_SUPPORTS_FIXED_RCL_ORDER:
		args->value = 1;
		break;
	case DRM_VC4_PARAM_SUPPORTS_MADVISE:
	case DRM_VC4_PARAM_SUPPORTS_PERFMON:
		args->value = 0;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int vc_kona_create_bo_ioctl(struct drm_device *drm, void *data,
				   struct drm_file *file_priv)
{
	struct drm_vc4_create_bo *args = data;
	struct drm_gem_dma_object *dma_obj;
	int ret;

	if (!args->size)
		return -EINVAL;

	dma_obj = drm_gem_dma_create(drm, PAGE_ALIGN(args->size));
	if (IS_ERR(dma_obj))
		return PTR_ERR(dma_obj);

	if (dma_obj->dma_addr < 0xc0000000U)
		dev_warn_once(drm->dev,
			      "GEM DMA allocation %pad below VC4 CMA window\n",
			      &dma_obj->dma_addr);

	ret = drm_gem_handle_create(file_priv, &dma_obj->base, &args->handle);
	drm_gem_object_put(&dma_obj->base);
	return ret;
}

static int vc_kona_create_shader_bo_ioctl(struct drm_device *drm, void *data,
					  struct drm_file *file_priv)
{
	struct drm_vc4_create_shader_bo *args = data;
	struct drm_gem_dma_object *dma_obj;
	struct vc_kona_bo *bo;
	int ret;

	if (!args->size || (args->size & 7) || args->flags || args->pad)
		return -EINVAL;

	dma_obj = drm_gem_dma_create(drm, PAGE_ALIGN(args->size));
	if (IS_ERR(dma_obj))
		return PTR_ERR(dma_obj);

	if (copy_from_user(dma_obj->vaddr, u64_to_user_ptr(args->data), args->size)) {
		drm_gem_object_put(&dma_obj->base);
		return -EFAULT;
	}

	bo = to_vc_kona_bo(&dma_obj->base);
	bo->is_shader = true;
	bo->validated_shader = vc_kona_validate_shader(dma_obj, 0);
	if (!bo->validated_shader) {
		drm_gem_object_put(&dma_obj->base);
		return -EINVAL;
	}
	wmb();

	ret = drm_gem_handle_create(file_priv, &dma_obj->base, &args->handle);
	drm_gem_object_put(&dma_obj->base);
	return ret;
}

static int vc_kona_mmap_bo_ioctl(struct drm_device *drm, void *data,
				 struct drm_file *file_priv)
{
	struct drm_vc4_mmap_bo *args = data;
	struct drm_gem_object *obj;
	int ret;

	if (args->flags != 0)
		return -EINVAL;

	obj = drm_gem_object_lookup(file_priv, args->handle);
	if (!obj)
		return -ENOENT;

	ret = drm_gem_create_mmap_offset(obj);
	if (!ret)
		args->offset = drm_vma_node_offset_addr(&obj->vma_node);

	drm_gem_object_put(obj);
	return ret;
}

static int vc_kona_get_tiling_ioctl(struct drm_device *drm, void *data,
				    struct drm_file *file_priv)
{
	struct drm_vc4_get_tiling *args = data;
	struct drm_gem_object *obj;

	if (args->flags != 0)
		return -EINVAL;

	obj = drm_gem_object_lookup(file_priv, args->handle);
	if (!obj)
		return -ENOENT;

	args->modifier = to_vc_kona_bo(obj)->modifier;
	drm_gem_object_put(obj);
	return 0;
}

static int vc_kona_set_tiling_ioctl(struct drm_device *drm, void *data,
				    struct drm_file *file_priv)
{
	struct drm_vc4_set_tiling *args = data;
	struct drm_gem_object *obj;

	if (args->flags != 0)
		return -EINVAL;
	if (args->modifier != DRM_FORMAT_MOD_LINEAR &&
	    args->modifier != DRM_FORMAT_MOD_BROADCOM_VC4_T_TILED)
		return -EINVAL;

	obj = drm_gem_object_lookup(file_priv, args->handle);
	if (!obj)
		return -ENOENT;

	to_vc_kona_bo(obj)->modifier = args->modifier;
	drm_gem_object_put(obj);
	return 0;
}

static int vc_kona_label_bo_ioctl(struct drm_device *drm, void *data,
				  struct drm_file *file_priv)
{
	return 0;
}

static int vc_kona_gem_madvise_ioctl(struct drm_device *drm, void *data,
				     struct drm_file *file_priv)
{
	struct drm_vc4_gem_madvise *args = data;

	args->retained = 1;
	return 0;
}

static int vc_kona_wait_seqno_ioctl(struct drm_device *drm, void *data,
				    struct drm_file *file_priv)
{
	struct vc_kona_drm *vc = to_vc_kona(drm);
	struct drm_vc4_wait_seqno *args = data;
	struct dma_fence *fence = NULL;
	unsigned long flags;
	unsigned long timeout;
	long ret;
	u32 i;

	if (READ_ONCE(vc->finished_seqno) >= args->seqno)
		return 0;

	spin_lock_irqsave(&vc->fence_lock, flags);
	for (i = 0; i < VC_KONA_EXEC_SLOTS; i++) {
		if (vc->slots[i].seqno == args->seqno && vc->slots[i].fence) {
			fence = dma_fence_get(vc->slots[i].fence);
			break;
		}
	}
	spin_unlock_irqrestore(&vc->fence_lock, flags);

	if (!fence) {
		if (READ_ONCE(vc->finished_seqno) >= args->seqno)
			return 0;
		flush_workqueue(vc->retire_wq);
		return 0;
	}

	timeout = args->timeout_ns ?
		  nsecs_to_jiffies(min_t(u64, args->timeout_ns, 5ULL * NSEC_PER_SEC)) :
		  0;
	ret = dma_fence_wait_timeout(fence, true, timeout);
	dma_fence_put(fence);
	if (ret == 0)
		return -ETIME;
	if (ret < 0)
		return (int)ret;
	return 0;
}

static int vc_kona_wait_bo_ioctl(struct drm_device *drm, void *data,
				 struct drm_file *file_priv)
{
	struct vc_kona_drm *vc = to_vc_kona(drm);
	struct drm_vc4_wait_bo *args = data;
	struct drm_gem_object *obj;
	struct vc_kona_bo *bo;
	struct dma_fence *fence;
	unsigned long flags;
	unsigned long timeout;
	long ret;

	obj = drm_gem_object_lookup(file_priv, args->handle);
	if (!obj)
		return -ENOENT;

	bo = to_vc_kona_bo(obj);
	spin_lock_irqsave(&vc->fence_lock, flags);
	fence = bo->last_fence ? dma_fence_get(bo->last_fence) : NULL;
	spin_unlock_irqrestore(&vc->fence_lock, flags);

	if (!fence) {
		drm_gem_object_put(obj);
		return 0;
	}

	timeout = args->timeout_ns ?
		  nsecs_to_jiffies(min_t(u64, args->timeout_ns, 5ULL * NSEC_PER_SEC)) :
		  0;
	ret = dma_fence_wait_timeout(fence, true, timeout);
	dma_fence_put(fence);
	drm_gem_object_put(obj);
	if (ret == 0)
		return -ETIME;
	if (ret < 0)
		return (int)ret;
	return 0;
}

/* ---- V3D 2.1 Command List Relocation & RCL Generation ---- */

static inline u32 vc_gl_shader_rec_size(u32 pointer_bits)
{
	u32 attr_count = pointer_bits & 7;
	bool extended = !!(pointer_bits & 8);

	if (attr_count == 0)
		attr_count = 8;

	return extended ? (100 + attr_count * 4) : (36 + attr_count * 8);
}

static u16 vc_kona_bcl_pkt_len(u8 cmd)
{
	switch (cmd) {
	case VC4_PACKET_HALT:
	case VC4_PACKET_NOP:
	case VC4_PACKET_FLUSH:
	case VC4_PACKET_FLUSH_ALL:
	case VC4_PACKET_START_TILE_BINNING:
	case VC4_PACKET_INCREMENT_SEMAPHORE:
		return 1;
	case VC4_PACKET_PRIMITIVE_LIST_FORMAT:
		return VC4_PACKET_PRIMITIVE_LIST_FORMAT_SIZE;
	case VC4_PACKET_RHT_X_BOUNDARY:
		return VC4_PACKET_RHT_X_BOUNDARY_SIZE;
	case VC4_PACKET_CONFIGURATION_BITS:
		return VC4_PACKET_CONFIGURATION_BITS_SIZE;
	case VC4_PACKET_GL_SHADER_STATE:
	case VC4_PACKET_FLAT_SHADE_FLAGS:
	case VC4_PACKET_POINT_SIZE:
	case VC4_PACKET_LINE_WIDTH:
	case VC4_PACKET_DEPTH_OFFSET:
	case VC4_PACKET_VIEWPORT_OFFSET:
		return 5;
	case VC4_PACKET_CLIP_WINDOW:
	case VC4_PACKET_CLIPPER_XY_SCALING:
	case VC4_PACKET_CLIPPER_Z_SCALING:
	case VC4_PACKET_GEM_HANDLES:
		return 9;
	case VC4_PACKET_GL_ARRAY_PRIMITIVE:
		return VC4_PACKET_GL_ARRAY_PRIMITIVE_SIZE;
	case VC4_PACKET_GL_INDEXED_PRIMITIVE:
		return VC4_PACKET_GL_INDEXED_PRIMITIVE_SIZE;
	case VC4_PACKET_TILE_BINNING_MODE_CONFIG:
		return VC4_PACKET_TILE_BINNING_MODE_CONFIG_SIZE;
	default:
		return 0;
	}
}

static struct drm_gem_dma_object *
vc_kona_lookup_bo(struct drm_gem_object **bos, u32 bo_count, u32 hindex)
{
	if (hindex >= bo_count || !bos[hindex])
		return NULL;
	return to_drm_gem_dma_obj(bos[hindex]);
}

static u32 vc_kona_full_res_addr(struct drm_vc4_submit_cl *args,
				 struct drm_gem_dma_object *bo,
				 struct drm_vc4_submit_rcl_surface *surf,
				 u8 x, u8 y)
{
	return (u32)bo->dma_addr + surf->offset +
	       VC4_TILE_BUFFER_SIZE * (DIV_ROUND_UP(args->width, 32) * y + x);
}

static void vc_kona_emit_tile_coords(struct vc_kona_fmem *fm, u8 x, u8 y)
{
	vc_fmem_u8(fm, VC4_PACKET_TILE_COORDINATES);
	vc_fmem_u8(fm, x);
	vc_fmem_u8(fm, y);
}

static void vc_kona_emit_store_none(struct vc_kona_fmem *fm, bool disable_clear)
{
	u16 bits = VC4_SET_FIELD(VC4_LOADSTORE_TILE_BUFFER_NONE,
				 VC4_LOADSTORE_TILE_BUFFER_BUFFER);

	if (disable_clear)
		bits |= VC4_STORE_TILE_BUFFER_DISABLE_COLOR_CLEAR |
			VC4_STORE_TILE_BUFFER_DISABLE_ZS_CLEAR |
			VC4_STORE_TILE_BUFFER_DISABLE_VG_MASK_CLEAR;

	vc_fmem_u8(fm, VC4_PACKET_STORE_TILE_BUFFER_GENERAL);
	vc_fmem_u16(fm, bits);
	vc_fmem_u32(fm, 0);
}

static int vc_kona_reloc_shader_recs(struct vc_kona_drm *vc,
				     struct drm_vc4_submit_cl *args,
				     struct drm_gem_object **bos,
				     const struct vc_kona_shader_state *states,
				     u32 state_count,
				     const u8 *sr_in, u32 sr_rem,
				     const u8 *uni_in, u32 uni_rem,
				     u8 *sr_out, u8 *uni_out, u32 uni_dma)
{
	static const u32 shader_reloc_offsets[3] = { 4, 16, 28 };
	u32 s;

	for (s = 0; s < state_count; s++) {
		u32 addr_bits = states[s].addr;
		u32 nr_attrs = (addr_bits & 7) ? (addr_bits & 7) : 8;
		u32 pkt_size = vc_gl_shader_rec_size(addr_bits);
		u32 nr_relocs = 3 + nr_attrs;
		const u32 *src_handles;
		struct drm_gem_dma_object *rbo[3 + 8];
		const u8 *pkt_u;
		u8 *pkt_v;
		u32 i;

		if (nr_relocs * 4 > sr_rem)
			return -EINVAL;
		src_handles = (const u32 *)sr_in;
		sr_in += nr_relocs * 4;
		sr_rem -= nr_relocs * 4;

		if (pkt_size > sr_rem)
			return -EINVAL;
		pkt_u = sr_in;
		pkt_v = sr_out;
		memcpy(pkt_v, pkt_u, pkt_size);
		sr_in += pkt_size;
		sr_rem -= pkt_size;
		sr_out += roundup(pkt_size, 16);

		for (i = 0; i < nr_relocs; i++) {
			rbo[i] = vc_kona_lookup_bo(bos, args->bo_handle_count,
						   src_handles[i]);
			if (!rbo[i])
				return -EINVAL;
		}

		for (i = 0; i < 3; i++) {
			struct vc4_validated_shader_info *vs =
				to_vc_kona_bo(&rbo[i]->base)->validated_shader;
			u32 o = shader_reloc_offsets[i];
			u32 src_off;
			const u32 *tex_handles;
			const u8 *uni_data;
			u32 code_addr, t, u;

			if (!vs || vs->uniforms_src_size > uni_rem)
				return -EINVAL;

			memcpy(&src_off, pkt_u + o, 4);
			code_addr = (u32)rbo[i]->dma_addr + src_off;
			memcpy(pkt_v + o, &code_addr, 4);

			tex_handles = (const u32 *)uni_in;
			uni_data = (const u8 *)(tex_handles + vs->num_texture_samples);
			memcpy(uni_out, uni_data, vs->uniforms_size);

			for (t = 0; t < vs->num_texture_samples; t++) {
				struct vc4_texture_sample_info *samp =
					&vs->texture_samples[t];
				struct drm_gem_dma_object *tex =
					vc_kona_lookup_bo(bos, args->bo_handle_count,
							  tex_handles[t]);
				u32 p0, val;

				if (!tex || samp->p_offset[0] + 4 > vs->uniforms_size)
					return -EINVAL;
				memcpy(&p0, uni_data + samp->p_offset[0], 4);
				val = (u32)tex->dma_addr + p0;
				memcpy(uni_out + samp->p_offset[0], &val, 4);
			}

			for (u = 0; u < vs->num_uniform_addr_offsets; u++) {
				u32 uoff = vs->uniform_addr_offsets[u];

				if ((uoff + 1) * 4 <= vs->uniforms_size)
					((u32 *)uni_out)[uoff] = uni_dma;
			}

			memcpy(pkt_v + o + 4, &uni_dma, 4);

			uni_in += vs->uniforms_src_size;
			uni_rem -= vs->uniforms_src_size;
			uni_out += vs->uniforms_size;
			uni_dma += vs->uniforms_size;
		}

		for (i = 0; i < nr_attrs; i++) {
			struct drm_gem_dma_object *vbo = rbo[3 + i];
			u32 o = 36 + i * 8;
			u32 off, vaddr;

			memcpy(&off, pkt_u + o, 4);
			vaddr = (u32)vbo->dma_addr + off;
			memcpy(pkt_v + o, &vaddr, 4);
		}
	}

	return 0;
}

static int vc_kona_submit_cl_ioctl(struct drm_device *drm, void *data,
				   struct drm_file *file_priv)
{
	struct vc_kona_drm *vc = to_vc_kona(drm);
	struct drm_vc4_submit_cl *args = data;
	struct drm_syncobj *out_sync = NULL;
	struct drm_gem_object **bos = NULL;
	u32 *handles = NULL;
	u8 *bin_u = NULL;
	u8 *sr_u = NULL;
	u8 *uni_u = NULL;
	struct vc_kona_shader_state *shader_states = NULL;
	struct drm_gem_dma_object *color_read = NULL;
	struct drm_gem_dma_object *color_write = NULL;
	struct drm_gem_dma_object *zs_read = NULL;
	struct drm_gem_dma_object *zs_write = NULL;
	struct drm_gem_dma_object *msaa_color_write = NULL;
	struct drm_gem_dma_object *msaa_zs_write = NULL;
	struct vc_kona_fmem fm;
	u32 bo_index[2] = { ~0U, ~0U };
	u32 shader_state_count = 0;
	u32 bin_tiles_x = 0, bin_tiles_y = 0;
	bool has_bin = args->bin_cl_size != 0;
	bool found_bcfg = false, found_flush = false;
	u32 shader_rec_dma, uniforms_dma, sr_aligned;
	u32 rcl_off, rcl_end;
	u32 *fruit_hdr;
	u64 seqno;
	unsigned int i;
	int ret = 0;

	if (args->bin_cl_size > (512 * 1024) ||
	    args->shader_rec_size > (1024 * 1024) ||
	    args->uniforms_size > (1024 * 1024) ||
	    args->shader_rec_count > VC_KONA_MAX_SHADER_STATES ||
	    args->bo_handle_count > 1024)
		return -EINVAL;

	if (args->min_x_tile > args->max_x_tile ||
	    args->min_y_tile > args->max_y_tile)
		return -EINVAL;

	if (args->out_sync) {
		out_sync = drm_syncobj_find(file_priv, args->out_sync);
		if (!out_sync)
			return -ENOENT;
	}

	if (args->bo_handle_count) {
		handles = kvmalloc_array(args->bo_handle_count, sizeof(u32), GFP_KERNEL);
		bos = kvmalloc_array(args->bo_handle_count, sizeof(*bos),
				     GFP_KERNEL | __GFP_ZERO);
		if (!handles || !bos) {
			ret = -ENOMEM;
			goto out_free;
		}
		if (copy_from_user(handles, u64_to_user_ptr(args->bo_handles),
				   args->bo_handle_count * sizeof(u32))) {
			ret = -EFAULT;
			goto out_free;
		}
		for (i = 0; i < args->bo_handle_count; i++) {
			bos[i] = drm_gem_object_lookup(file_priv, handles[i]);
			if (!bos[i]) {
				ret = -ENOENT;
				goto out_free;
			}
		}
	}

	if (args->color_read.hindex != ~0U) {
		color_read = vc_kona_lookup_bo(bos, args->bo_handle_count,
					       args->color_read.hindex);
		if (!color_read) {
			ret = -EINVAL;
			goto out_free;
		}
	}
	if (args->color_write.hindex != ~0U) {
		color_write = vc_kona_lookup_bo(bos, args->bo_handle_count,
						args->color_write.hindex);
		if (!color_write) {
			ret = -EINVAL;
			goto out_free;
		}
	}
	if (args->zs_read.hindex != ~0U) {
		zs_read = vc_kona_lookup_bo(bos, args->bo_handle_count,
					    args->zs_read.hindex);
		if (!zs_read) {
			ret = -EINVAL;
			goto out_free;
		}
	}
	if (args->zs_write.hindex != ~0U) {
		zs_write = vc_kona_lookup_bo(bos, args->bo_handle_count,
					     args->zs_write.hindex);
		if (!zs_write) {
			ret = -EINVAL;
			goto out_free;
		}
	}
	if (args->msaa_color_write.hindex != ~0U) {
		msaa_color_write = vc_kona_lookup_bo(bos, args->bo_handle_count,
						     args->msaa_color_write.hindex);
		if (!msaa_color_write) {
			ret = -EINVAL;
			goto out_free;
		}
	}
	if (args->msaa_zs_write.hindex != ~0U) {
		msaa_zs_write = vc_kona_lookup_bo(bos, args->bo_handle_count,
						  args->msaa_zs_write.hindex);
		if (!msaa_zs_write) {
			ret = -EINVAL;
			goto out_free;
		}
	}

	if (args->bin_cl_size) {
		bin_u = kvmalloc(args->bin_cl_size, GFP_KERNEL);
		if (!bin_u) {
			ret = -ENOMEM;
			goto out_free;
		}
		if (copy_from_user(bin_u, u64_to_user_ptr(args->bin_cl),
				   args->bin_cl_size)) {
			ret = -EFAULT;
			goto out_free;
		}
	}
	if (args->shader_rec_size) {
		sr_u = kvmalloc(args->shader_rec_size, GFP_KERNEL);
		if (!sr_u) {
			ret = -ENOMEM;
			goto out_free;
		}
		if (copy_from_user(sr_u, u64_to_user_ptr(args->shader_rec),
				   args->shader_rec_size)) {
			ret = -EFAULT;
			goto out_free;
		}
	}
	if (args->uniforms_size) {
		uni_u = kvmalloc(args->uniforms_size, GFP_KERNEL);
		if (!uni_u) {
			ret = -ENOMEM;
			goto out_free;
		}
		if (copy_from_user(uni_u, u64_to_user_ptr(args->uniforms),
				   args->uniforms_size)) {
			ret = -EFAULT;
			goto out_free;
		}
	}
	if (args->shader_rec_count) {
		shader_states = kvmalloc_array(args->shader_rec_count,
					       sizeof(*shader_states), GFP_KERNEL);
		if (!shader_states) {
			ret = -ENOMEM;
			goto out_free;
		}
	}

	seqno = atomic64_inc_return(&vc->next_seqno);

	mutex_lock(&vc->submit_mutex);
	if (vc->khrn_v3d_enabled && vc->khrn_fmem_buf && vc->exec_vaddr) {
		u32 src_off = 0;
		u32 sr_pos_dma;
		u8 min_x = args->min_x_tile, max_x = args->max_x_tile;
		u8 min_y = args->min_y_tile, max_y = args->max_y_tile;
		u8 xtiles = max_x - min_x + 1;
		u8 ytiles = max_y - min_y + 1;
		bool pos_x = true, pos_y = true;
		bool oversized_exec;
		u32 slot_idx;
		struct vc_kona_job_slot *slot;
		void *slot_exec_vaddr;
		dma_addr_t slot_exec_dma;
		u8 xi, yi;

		sr_aligned = ALIGN(args->shader_rec_size + 64, 64);
		if (sr_aligned + args->uniforms_size > vc->exec_size) {
			mutex_unlock(&vc->submit_mutex);
			ret = -ENOMEM;
			goto out_free;
		}

		oversized_exec = (sr_aligned + args->uniforms_size) >
				 VC_KONA_EXEC_SLOT_SIZE;
		if (oversized_exec) {
			flush_workqueue(vc->retire_wq);
			slot_idx = 0;
			slot = &vc->slots[0];
			slot_exec_vaddr = vc->exec_vaddr;
			slot_exec_dma = vc->exec_dma;
		} else {
			slot_idx = vc->slot_head % VC_KONA_EXEC_SLOTS;
			vc->slot_head++;
			slot = &vc->slots[slot_idx];
			wait_for_completion(&slot->retired);
			slot_exec_vaddr = (u8 *)vc->exec_vaddr +
					  (size_t)slot_idx * VC_KONA_EXEC_SLOT_SIZE;
			slot_exec_dma = vc->exec_dma +
					(dma_addr_t)slot_idx * VC_KONA_EXEC_SLOT_SIZE;
		}

		shader_rec_dma = (u32)slot_exec_dma;
		uniforms_dma = shader_rec_dma + sr_aligned;
		sr_pos_dma = shader_rec_dma;

		vc_fmem_init(&fm, vc->khrn_fmem_buf);

		/* 1. Build validated & relocated Binning Command List (BCL) */
		if (has_bin) {
			while (src_off < args->bin_cl_size && !fm.overflow) {
				u8 cmd = bin_u[src_off];
				u16 plen = vc_kona_bcl_pkt_len(cmd);
				u32 dst_off;
				u8 *dst;

				if (!plen || src_off + plen > args->bin_cl_size) {
					ret = -EINVAL;
					break;
				}

				if (cmd == VC4_PACKET_GEM_HANDLES) {
					memcpy(bo_index, bin_u + src_off + 1, 8);
					src_off += plen;
					continue;
				}
				/* VC4 firmware serializes bin->render via KHST deps */
				if (cmd == VC4_PACKET_INCREMENT_SEMAPHORE) {
					src_off += plen;
					continue;
				}

				dst_off = fm.front_pos;
				dst = vc_fmem_alloc_front(&fm, plen);
				if (!dst)
					break;
				memcpy(dst, bin_u + src_off, plen);

				if (cmd == VC4_PACKET_TILE_BINNING_MODE_CONFIG) {
					u32 neg_tsda;
					u32 zero = 0;

					found_bcfg = true;
					bin_tiles_x = dst[13];
					bin_tiles_y = dst[14];
					neg_tsda = -(bin_tiles_x * bin_tiles_y * 48U);
					memcpy(dst + 1, &zero, 4);
					memcpy(dst + 5, &neg_tsda, 4);
					memcpy(dst + 9, &neg_tsda, 4);
					dst[15] = (dst[15] & VC4_BIN_CONFIG_MS_MODE_4X) ?
						  0x45 : 0x44;
					vc_fmem_add_fix(&fm, dst_off + 1,
							KHRN_FIX_TILE_ALLOC_ADDR, 0);
					vc_fmem_add_fix(&fm, dst_off + 5,
							KHRN_FIX_TILE_ALLOC_SIZE, 0);
					vc_fmem_add_fix(&fm, dst_off + 9,
							KHRN_FIX_TILE_STATE_ADDR, 0);
				} else if (cmd == VC4_PACKET_GL_INDEXED_PRIMITIVE) {
					struct drm_gem_dma_object *ib =
						vc_kona_lookup_bo(bos,
								  args->bo_handle_count,
								  bo_index[0]);
					u32 ib_off, ib_addr;

					if (!ib) {
						ret = -EINVAL;
						break;
					}
					memcpy(&ib_off, bin_u + src_off + 6, 4);
					ib_addr = (u32)ib->dma_addr + ib_off;
					memcpy(dst + 6, &ib_addr, 4);
				} else if (cmd == VC4_PACKET_GL_SHADER_STATE) {
					u32 saddr, patched;

					if (shader_state_count >= args->shader_rec_count) {
						ret = -EINVAL;
						break;
					}
					memcpy(&saddr, bin_u + src_off + 1, 4);
					if (saddr & ~0xfU) {
						ret = -EINVAL;
						break;
					}
					shader_states[shader_state_count].addr = saddr;
					shader_states[shader_state_count].max_index = 0;
					shader_state_count++;
					patched = sr_pos_dma | saddr;
					memcpy(dst + 1, &patched, 4);
					sr_pos_dma += roundup(vc_gl_shader_rec_size(saddr), 16);
				} else if (cmd == VC4_PACKET_FLUSH) {
					found_flush = true;
				}

				src_off += plen;
				if (cmd == VC4_PACKET_HALT)
					break;
			}
			if (!ret && !found_flush)
				vc_fmem_u8(&fm, VC4_PACKET_FLUSH);
		} else {
			/* Clear-only job: emit minimal 18-byte no-op BCL */
			u32 pkt_off = fm.front_pos;
			u8 *dst = vc_fmem_alloc_front(&fm, 18);

			bin_tiles_x = max_x + 1;
			bin_tiles_y = max_y + 1;
			if (dst) {
				u32 zero = 0;
				u32 neg_tsda = -(bin_tiles_x * bin_tiles_y * 48U);

				dst[0] = VC4_PACKET_TILE_BINNING_MODE_CONFIG;
				memcpy(dst + 1, &zero, 4);
				memcpy(dst + 5, &neg_tsda, 4);
				memcpy(dst + 9, &neg_tsda, 4);
				dst[13] = bin_tiles_x;
				dst[14] = bin_tiles_y;
				dst[15] = (args->color_write.bits &
					   VC4_RENDER_CONFIG_MS_MODE_4X) ? 0x45 : 0x44;
				dst[16] = VC4_PACKET_START_TILE_BINNING;
				dst[17] = VC4_PACKET_FLUSH;
				vc_fmem_add_fix(&fm, pkt_off + 1,
						KHRN_FIX_TILE_ALLOC_ADDR, 0);
				vc_fmem_add_fix(&fm, pkt_off + 5,
						KHRN_FIX_TILE_ALLOC_SIZE, 0);
				vc_fmem_add_fix(&fm, pkt_off + 9,
						KHRN_FIX_TILE_STATE_ADDR, 0);
				found_bcfg = true;
			}
		}

		if (!ret && has_bin && !found_bcfg)
			ret = -EINVAL;

		/* 2. Relocate shader records + uniforms into CMA exec slot */
		if (!ret && shader_state_count)
			ret = vc_kona_reloc_shader_recs(vc, args, bos,
							shader_states,
							shader_state_count,
							sr_u, args->shader_rec_size,
							uni_u, args->uniforms_size,
							slot_exec_vaddr,
							(u8 *)slot_exec_vaddr + sr_aligned,
							uniforms_dma);

		/* 3. Generate V3D 2.1 Render Command List (RCL) */
		rcl_off = fm.front_pos;

		if (!ret && !fm.overflow) {
			if (args->flags & VC4_SUBMIT_CL_FIXED_RCL_ORDER) {
				if (!(args->flags & VC4_SUBMIT_CL_RCL_ORDER_INCREASING_X))
					pos_x = false;
				if (!(args->flags & VC4_SUBMIT_CL_RCL_ORDER_INCREASING_Y))
					pos_y = false;
			}

			if (args->flags & VC4_SUBMIT_CL_USE_CLEAR_COLOR) {
				vc_fmem_u8(&fm, VC4_PACKET_CLEAR_COLORS);
				vc_fmem_u32(&fm, args->clear_color[0]);
				vc_fmem_u32(&fm, args->clear_color[1]);
				vc_fmem_u32(&fm, args->clear_z);
				vc_fmem_u8(&fm, args->clear_s);
			}

			vc_fmem_u8(&fm, VC4_PACKET_TILE_RENDERING_MODE_CONFIG);
			vc_fmem_u32(&fm, color_write ?
				    ((u32)color_write->dma_addr + args->color_write.offset) :
				    0);
			vc_fmem_u16(&fm, args->width);
			vc_fmem_u16(&fm, args->height);
			vc_fmem_u16(&fm, args->color_write.bits);

			if (args->flags & VC4_SUBMIT_CL_USE_CLEAR_COLOR) {
				vc_kona_emit_tile_coords(&fm, 0, 0);
				vc_kona_emit_store_none(&fm, false);
			}

			for (yi = 0; yi < ytiles && !fm.overflow; yi++) {
				u8 y = pos_y ? (min_y + yi) : (max_y - yi);

				for (xi = 0; xi < xtiles && !fm.overflow; xi++) {
					u8 x = pos_x ? (min_x + xi) : (max_x - xi);
					bool last = (xi == xtiles - 1 && yi == ytiles - 1);

					if (color_read) {
						if (args->color_read.flags &
						    VC4_SUBMIT_RCL_SURFACE_READ_IS_FULL_RES) {
							vc_fmem_u8(&fm,
								   VC4_PACKET_LOAD_FULL_RES_TILE_BUFFER);
							vc_fmem_u32(&fm,
								    vc_kona_full_res_addr(args,
											  color_read,
											  &args->color_read,
											  x, y) |
								    VC4_LOADSTORE_FULL_RES_DISABLE_ZS);
						} else {
							vc_fmem_u8(&fm,
								   VC4_PACKET_LOAD_TILE_BUFFER_GENERAL);
							vc_fmem_u16(&fm, args->color_read.bits);
							vc_fmem_u32(&fm,
								    (u32)color_read->dma_addr +
								    args->color_read.offset);
						}
					}

					if (zs_read) {
						if (color_read) {
							vc_kona_emit_tile_coords(&fm, x, y);
							vc_kona_emit_store_none(&fm, true);
						}
						if (args->zs_read.flags &
						    VC4_SUBMIT_RCL_SURFACE_READ_IS_FULL_RES) {
							vc_fmem_u8(&fm,
								   VC4_PACKET_LOAD_FULL_RES_TILE_BUFFER);
							vc_fmem_u32(&fm,
								    vc_kona_full_res_addr(args,
											  zs_read,
											  &args->zs_read,
											  x, y) |
								    VC4_LOADSTORE_FULL_RES_DISABLE_COLOR);
						} else {
							vc_fmem_u8(&fm,
								   VC4_PACKET_LOAD_TILE_BUFFER_GENERAL);
							vc_fmem_u16(&fm, args->zs_read.bits);
							vc_fmem_u32(&fm,
								    (u32)zs_read->dma_addr +
								    args->zs_read.offset);
						}
					}

					vc_kona_emit_tile_coords(&fm, x, y);

					if (has_bin) {
						u32 br_addr_off;

						vc_fmem_u8(&fm, VC4_PACKET_BRANCH_TO_SUB_LIST);
						br_addr_off = fm.front_pos;
						vc_fmem_u32(&fm, (y * bin_tiles_x + x) * 32U);
						vc_fmem_add_fix(&fm, br_addr_off,
								KHRN_FIX_TILE_ALLOC_ADDR, 0);
					}

					if (msaa_color_write) {
						bool last_w = !msaa_zs_write && !zs_write &&
							      !color_write;
						u32 bits = VC4_LOADSTORE_FULL_RES_DISABLE_ZS;

						if (!last_w)
							bits |= VC4_LOADSTORE_FULL_RES_DISABLE_CLEAR_ALL;
						else if (last)
							bits |= VC4_LOADSTORE_FULL_RES_EOF;
						vc_fmem_u8(&fm,
							   VC4_PACKET_STORE_FULL_RES_TILE_BUFFER);
						vc_fmem_u32(&fm,
							    vc_kona_full_res_addr(args,
										  msaa_color_write,
										  &args->msaa_color_write,
										  x, y) | bits);
					}

					if (msaa_zs_write) {
						bool last_w = !zs_write && !color_write;
						u32 bits = VC4_LOADSTORE_FULL_RES_DISABLE_COLOR;

						if (msaa_color_write)
							vc_kona_emit_tile_coords(&fm, x, y);
						if (!last_w)
							bits |= VC4_LOADSTORE_FULL_RES_DISABLE_CLEAR_ALL;
						else if (last)
							bits |= VC4_LOADSTORE_FULL_RES_EOF;
						vc_fmem_u8(&fm,
							   VC4_PACKET_STORE_FULL_RES_TILE_BUFFER);
						vc_fmem_u32(&fm,
							    vc_kona_full_res_addr(args,
										  msaa_zs_write,
										  &args->msaa_zs_write,
										  x, y) | bits);
					}

					if (zs_write) {
						bool last_w = !color_write;

						if (msaa_color_write || msaa_zs_write)
							vc_kona_emit_tile_coords(&fm, x, y);
						vc_fmem_u8(&fm,
							   VC4_PACKET_STORE_TILE_BUFFER_GENERAL);
						vc_fmem_u16(&fm, args->zs_write.bits |
							    (last_w ? 0 :
							     VC4_STORE_TILE_BUFFER_DISABLE_COLOR_CLEAR));
						vc_fmem_u32(&fm,
							    ((u32)zs_write->dma_addr +
							     args->zs_write.offset) |
							    ((last && last_w) ?
							     VC4_LOADSTORE_TILE_BUFFER_EOF : 0));
					}

					if (color_write) {
						if (msaa_color_write || msaa_zs_write || zs_write)
							vc_kona_emit_tile_coords(&fm, x, y);
						vc_fmem_u8(&fm, last ?
							   VC4_PACKET_STORE_MS_TILE_BUFFER_AND_EOF :
							   VC4_PACKET_STORE_MS_TILE_BUFFER);
					}
				}
			}

			/* Match stock libGLES_vc4.so RCL terminator */
			vc_fmem_u8(&fm, VC4_PACKET_HALT);
			vc_fmem_u32(&fm, 0xc1e0c1e0U);
		}

		rcl_end = fm.front_pos;

		/* 4. Populate fruit header + self-relocs and dispatch asynchronously over 'KHST' v15 */
		if (!ret && !fm.overflow) {
			u32 front_len, back_len;
			u32 bin_mem_req = bin_tiles_x * bin_tiles_y * 0x50U;
			u64 upload_id = 0, bin_id = 0, render_id = 0;
			int kh_ret;

			fruit_hdr = (u32 *)fm.buf;
			fruit_hdr[0] = VC_KHRN_FMEM_SIZE - VC_KHRN_FIX_BLOCK_SIZE;
			fruit_hdr[1] = VC_KHRN_FRUIT_HDR_SIZE | 0x80000000U;
			fruit_hdr[2] = rcl_off | 0x80000000U;
			fruit_hdr[3] = rcl_off | 0x80000000U;
			fruit_hdr[4] = rcl_end | 0x80000000U;
			fruit_hdr[5] = 0x14U;

			vc_fmem_add_fix(&fm, 0x04, KHRN_FIX_FRUIT_SELF, fruit_hdr[1]);
			vc_fmem_add_fix(&fm, 0x08, KHRN_FIX_FRUIT_SELF, fruit_hdr[2]);
			vc_fmem_add_fix(&fm, 0x0c, KHRN_FIX_FRUIT_SELF, fruit_hdr[3]);
			vc_fmem_add_fix(&fm, 0x10, KHRN_FIX_FRUIT_SELF, fruit_hdr[4]);
			vc_fmem_add_fix(&fm, 0x14, KHRN_FIX_FRUIT_SELF, fruit_hdr[5]);

			if (!fm.overflow) {
				struct dma_fence *fence = NULL;

				front_len = ALIGN(max_t(u32, fm.front_pos, 32U), 32U);
				back_len = ALIGN(max_t(u32,
						       VC_KHRN_FMEM_SIZE - fm.back_pos,
						       32U), 32U);
				if (front_len + back_len + 0x100 > VC_KHRN_FMEM_SIZE) {
					front_len = 0x1000;
					back_len = VC_KHRN_FMEM_SIZE - 0x1000;
				}

				/* Flush CMA shader_rec/uniforms writes before V3D DMA */
				wmb();

				mutex_lock(&vc->khst_tx_mutex);
				kh_ret = vc_khrn_unmem_transmit_locked(vc,
								       fm.buf, front_len,
								       fm.buf + VC_KHRN_FMEM_SIZE - back_len,
								       back_len, &upload_id);
				if (!kh_ret) {
					kh_ret = vc_khrn_submit_bin_render_locked(vc,
										  KHRN_REQ_TASK_BIN,
										  upload_id,
										  vc->khrn_last_bin_id,
										  upload_id,
										  bin_mem_req,
										  &bin_id);
					if (!kh_ret)
						vc->khrn_last_bin_id = bin_id;
				}
				if (!kh_ret) {
					kh_ret = vc_khrn_submit_bin_render_locked(vc,
										  KHRN_REQ_TASK_RENDER,
										  bin_id,
										  vc->khrn_last_render_id,
										  upload_id,
										  bin_mem_req,
										  &render_id);
					if (!kh_ret)
						vc->khrn_last_render_id = render_id;
				}
				mutex_unlock(&vc->khst_tx_mutex);

				if (kh_ret) {
					dev_err_ratelimited(drm->dev,
							    "V3D KHST submit failed (%d, bcl=%u rcl=%u tiles=%ux%u)\n",
							    kh_ret, args->bin_cl_size,
							    rcl_end - rcl_off,
							    bin_tiles_x, bin_tiles_y);
					if (++vc->khrn_timeouts >= 8) {
						dev_err(drm->dev,
							"Disabling V3D KHST offload after %u timeouts\n",
							vc->khrn_timeouts);
						vc->khrn_v3d_enabled = false;
					}
					WRITE_ONCE(vc->finished_seqno, seqno);
					if (out_sync) {
						struct dma_fence *stub = dma_fence_get_stub();

						drm_syncobj_replace_fence(out_sync, stub);
						dma_fence_put(stub);
					}
				} else {
					unsigned long flags;

					fence = vc_kona_fence_create(vc, seqno);
					if (fence) {
						/* Attach fence & render_id to all referenced BOs */
						if (bos) {
							for (i = 0; i < args->bo_handle_count; i++) {
								struct vc_kona_bo *kbo;
								struct dma_fence *old_f;

								if (!bos[i])
									continue;
								kbo = to_vc_kona_bo(bos[i]);
								spin_lock_irqsave(&vc->fence_lock, flags);
								old_f = kbo->last_fence;
								kbo->last_fence = dma_fence_get(fence);
								kbo->seqno = seqno;
								kbo->last_render_id = render_id;
								spin_unlock_irqrestore(&vc->fence_lock, flags);
								if (old_f)
									dma_fence_put(old_f);
							}
						}

						/* Attach write fence to implicit dma_resv of render targets */
						if (color_write) {
							struct dma_resv *resv = color_write->base.resv;

							if (dma_resv_lock(resv, NULL) == 0) {
								if (dma_resv_reserve_fences(resv, 1) == 0)
									dma_resv_add_fence(resv, fence,
											   DMA_RESV_USAGE_WRITE);
								dma_resv_unlock(resv);
							}
						}

						if (out_sync)
							drm_syncobj_replace_fence(out_sync, fence);

						/* Hand BO ownership + fence ref to async retire worker */
						reinit_completion(&slot->retired);
						slot->render_id = render_id;
						slot->bos = bos;
						slot->bo_count = args->bo_handle_count;
						bos = NULL;

						spin_lock_irqsave(&vc->fence_lock, flags);
						slot->seqno = seqno;
						slot->fence = fence; /* transfers initial ref */
						spin_unlock_irqrestore(&vc->fence_lock, flags);

						queue_work(vc->retire_wq, &slot->retire_work);
						if (oversized_exec)
							wait_for_completion(&slot->retired);
					} else {
						vc_khrn_wait(vc, render_id);
						WRITE_ONCE(vc->finished_seqno, seqno);
						WRITE_ONCE(vc->finished_render_id, render_id);
						if (out_sync) {
							struct dma_fence *stub = dma_fence_get_stub();

							drm_syncobj_replace_fence(out_sync, stub);
							dma_fence_put(stub);
						}
					}
				}
			}
		} else if (fm.overflow) {
			dev_warn_ratelimited(drm->dev,
					     "V3D fmem overflow (bcl=%u tiles=%ux%u)\n",
					     args->bin_cl_size, bin_tiles_x, bin_tiles_y);
			WRITE_ONCE(vc->finished_seqno, seqno);
			if (out_sync) {
				struct dma_fence *stub = dma_fence_get_stub();

				drm_syncobj_replace_fence(out_sync, stub);
				dma_fence_put(stub);
			}
		}
	} else {
		WRITE_ONCE(vc->finished_seqno, seqno);
		if (out_sync) {
			struct dma_fence *stub = dma_fence_get_stub();

			drm_syncobj_replace_fence(out_sync, stub);
			dma_fence_put(stub);
		}
	}
	mutex_unlock(&vc->submit_mutex);

	if (ret)
		goto out_free;

	args->seqno = seqno;

out_free:
	kvfree(shader_states);
	kvfree(uni_u);
	kvfree(sr_u);
	kvfree(bin_u);
	if (bos) {
		for (i = 0; i < args->bo_handle_count; i++) {
			if (bos[i])
				drm_gem_object_put(bos[i]);
		}
		kvfree(bos);
	}
	kvfree(handles);
	if (out_sync)
		drm_syncobj_put(out_sync);
	return ret;
}

static const struct drm_ioctl_desc vc_kona_drm_ioctls[] = {
	DRM_IOCTL_DEF_DRV(VC4_SUBMIT_CL, vc_kona_submit_cl_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VC4_WAIT_SEQNO, vc_kona_wait_seqno_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VC4_WAIT_BO, vc_kona_wait_bo_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VC4_CREATE_BO, vc_kona_create_bo_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VC4_MMAP_BO, vc_kona_mmap_bo_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VC4_CREATE_SHADER_BO, vc_kona_create_shader_bo_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VC4_GET_PARAM, vc_kona_get_param_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VC4_SET_TILING, vc_kona_set_tiling_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VC4_GET_TILING, vc_kona_get_tiling_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VC4_LABEL_BO, vc_kona_label_bo_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(VC4_GEM_MADVISE, vc_kona_gem_madvise_ioctl, DRM_RENDER_ALLOW),
};

/* ---- DRM/KMS Connector, Multi-Plane HVS & CRTC ---- */

static inline u32 vc_u32_16_16_to_f32_bits(u32 fp16)
{
	int msb;
	u32 exp, mant;

	if (!fp16)
		return 0;

	msb = fls(fp16) - 1;
	exp = (u32)(msb + 111); /* (msb - 16) + 127 */
	if (msb >= 23)
		mant = (fp16 >> (msb - 23)) & 0x7fffffU;
	else
		mant = (fp16 << (23 - msb)) & 0x7fffffU;
	return (exp << 23) | mant;
}

static inline u32 vc_u16_alpha_to_f32_bits(u16 alpha)
{
	if (alpha >= 0xffff)
		return 0x3f800000U; /* 1.0f */
	if (!alpha)
		return 0U;
	return vc_u32_16_16_to_f32_bits(((u32)alpha * 65536U + 32767U) / 65535U);
}

static u32 vc_drm_fmt_to_khrn(u32 drm_fmt, bool *has_alpha)
{
	switch (drm_fmt) {
	case DRM_FORMAT_ABGR8888:
		*has_alpha = true;
		return KHRN_FMT_ABGR_8888_RSO;
	case DRM_FORMAT_XBGR8888:
		*has_alpha = false;
		return KHRN_FMT_XBGR_8888_RSO;
	case DRM_FORMAT_ARGB8888:
		*has_alpha = true;
		return KHRN_FMT_ARGB_8888_RSO;
	case DRM_FORMAT_XRGB8888:
		*has_alpha = false;
		return KHRN_FMT_XRGB_8888_RSO;
	case DRM_FORMAT_RGB565:
		*has_alpha = false;
		return KHRN_FMT_RGB_565_RSO;
	default:
		*has_alpha = false;
		return 0;
	}
}

static int vc_kona_conn_get_modes(struct drm_connector *connector)
{
	struct vc_kona_drm *vc = to_vc_kona(connector->dev);
	struct drm_display_mode *mode;

	mode = drm_cvt_mode(connector->dev, vc->width, vc->height,
			    VC_KONA_DEFAULT_REFRESH, false, false, false);
	if (!mode)
		return 0;

	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	mode->width_mm = vc->width_mm;
	mode->height_mm = vc->height_mm;
	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);

	connector->display_info.width_mm = vc->width_mm;
	connector->display_info.height_mm = vc->height_mm;
	return 1;
}

static const struct drm_connector_helper_funcs vc_kona_conn_helper_funcs = {
	.get_modes = vc_kona_conn_get_modes,
};

static const struct drm_connector_funcs vc_kona_conn_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static enum hrtimer_restart vc_kona_vblank_timer_cb(struct hrtimer *timer)
{
	struct vc_kona_drm *vc = container_of(timer, struct vc_kona_drm,
					      vblank_timer);

	if (!READ_ONCE(vc->vblank_enabled))
		return HRTIMER_NORESTART;

	drm_crtc_handle_vblank(&vc->crtc);
	hrtimer_forward_now(timer, ns_to_ktime(VC_KONA_VBLANK_PERIOD_NS));
	return HRTIMER_RESTART;
}

static int vc_kona_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct vc_kona_drm *vc = to_vc_kona(crtc->dev);

	WRITE_ONCE(vc->vblank_enabled, true);
	hrtimer_start(&vc->vblank_timer, ns_to_ktime(VC_KONA_VBLANK_PERIOD_NS),
		      HRTIMER_MODE_REL);
	return 0;
}

static void vc_kona_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct vc_kona_drm *vc = to_vc_kona(crtc->dev);

	WRITE_ONCE(vc->vblank_enabled, false);
	hrtimer_try_to_cancel(&vc->vblank_timer);
}

static void vc_kona_crtc_atomic_enable(struct drm_crtc *crtc,
				       struct drm_atomic_state *state)
{
	struct vc_kona_drm *vc = to_vc_kona(crtc->dev);
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);

	vc_dspc_set_power(vc, VC_DSPC_POWER_FULL);

	mutex_lock(&vc->wfc_mutex);
	vc->wfc_epoch++;
	mutex_unlock(&vc->wfc_mutex);

	if (vc_kona_enable_vblank && crtc_state) {
		drm_calc_timestamping_constants(crtc, &crtc_state->adjusted_mode);
		drm_crtc_vblank_on(crtc);
	}
}

static void vc_kona_crtc_atomic_disable(struct drm_crtc *crtc,
					struct drm_atomic_state *state)
{
	struct vc_kona_drm *vc = to_vc_kona(crtc->dev);

	if (vc_kona_enable_vblank)
		drm_crtc_vblank_off(crtc);

	vc_dspc_set_power(vc, VC_DSPC_POWER_OFF);
}

static inline u32 vc_kona_swab_rb32(u32 p)
{
	return (p & 0xFF00FF00U) |
	       ((p & 0x00FF0000U) >> 16) |
	       ((p & 0x000000FFU) << 16);
}

static void vc_kona_blit_xbgr_to_xrgb(void __iomem *dst_io, const void *src,
				      u32 width, u32 height,
				      u32 src_pitch, u32 dst_pitch)
{
#ifdef CONFIG_KERNEL_MODE_NEON
	if (may_use_simd()) {
		kernel_neon_begin();
		vc_kona_neon_blit_xbgr_to_xrgb((void __force *)dst_io, src,
					       width, height,
					       src_pitch, dst_pitch);
		kernel_neon_end();
		return;
	}
#endif
	{
		u8 __iomem *drow = dst_io;
		const u8 *srow = src;
		u32 y;

		for (y = 0; y < height; y++) {
			const u32 *s = (const u32 *)srow;
			u32 __iomem *d = (u32 __iomem *)drow;
			u32 x = 0;

			for (; x + 4 <= width; x += 4) {
				u32 p0 = s[x];
				u32 p1 = s[x + 1];
				u32 p2 = s[x + 2];
				u32 p3 = s[x + 3];

				writel_relaxed(vc_kona_swab_rb32(p0), &d[x]);
				writel_relaxed(vc_kona_swab_rb32(p1), &d[x + 1]);
				writel_relaxed(vc_kona_swab_rb32(p2), &d[x + 2]);
				writel_relaxed(vc_kona_swab_rb32(p3), &d[x + 3]);
			}
			for (; x < width; x++)
				writel_relaxed(vc_kona_swab_rb32(s[x]), &d[x]);

			srow += src_pitch;
			drow += dst_pitch;
		}
	}
}

static void vc_kona_blit_rgb565_to_xrgb(void __iomem *dst_io, const void *src,
					u32 width, u32 height,
					u32 src_pitch, u32 dst_pitch)
{
	u8 __iomem *drow = dst_io;
	const u8 *srow = src;
	u32 y;

	for (y = 0; y < height; y++) {
		const u16 *s = (const u16 *)srow;
		u32 __iomem *d = (u32 __iomem *)drow;
		u32 x;

		for (x = 0; x < width; x++) {
			u32 p = s[x];
			u32 r = ((p >> 11) & 0x1f) * 255 / 31;
			u32 g = ((p >> 5) & 0x3f) * 255 / 63;
			u32 b = (p & 0x1f) * 255 / 31;

			writel_relaxed(0xFF000000U | (r << 16) | (g << 8) | b,
				       &d[x]);
		}
		srow += src_pitch;
		drow += dst_pitch;
	}
}

static void vc_kona_flush_wfc(struct vc_kona_drm *vc, struct drm_crtc *crtc)
{
	struct drm_plane *ordered[VC_KONA_NUM_PLANES] = {};
	struct drm_plane *plane;
	struct wfc_scene scene;
	u32 z, i;

	memset(&scene, 0, sizeof(scene));
	scene.rotation = WFC_ROTATION_0;
	scene.bg_color[3] = 0x3f800000U; /* opaque black (0, 0, 0, 1.0f) */

	drm_for_each_plane(plane, crtc->dev) {
		struct drm_plane_state *ps = plane->state;

		if (!ps || ps->crtc != crtc || !ps->fb || !ps->visible)
			continue;

		if (ps->normalized_zpos < VC_KONA_NUM_PLANES &&
		    !ordered[ps->normalized_zpos]) {
			ordered[ps->normalized_zpos] = plane;
		} else {
			for (i = 0; i < VC_KONA_NUM_PLANES; i++) {
				if (!ordered[i]) {
					ordered[i] = plane;
					break;
				}
			}
		}
	}

	/* Flush ARM write-combining writes before VideoCore HVS DMA */
	wmb();

	mutex_lock(&vc->wfc_mutex);
	scene.commit_count = ++vc->wfc_commit_count;

	for (z = 0; z < VC_KONA_NUM_PLANES; z++) {
		struct drm_plane_state *ps;
		struct drm_framebuffer *fb;
		struct drm_gem_dma_object *gem;
		struct vc_kona_bo *bo;
		struct wfc_element *el;
		struct dma_fence *bo_fence;
		unsigned long fflags;
		bool has_alpha = false;
		u32 khrn_fmt, stream_hdl, trans;
		u32 src_w, src_h, dst_w, dst_h;
		unsigned int rot;
		bool rot_90_270;

		plane = ordered[z];
		if (!plane)
			continue;

		ps = plane->state;
		fb = ps->fb;
		gem = drm_fb_dma_get_gem_obj(fb, 0);
		if (!gem || !fb->format)
			continue;

		khrn_fmt = vc_drm_fmt_to_khrn(fb->format->format, &has_alpha);
		if (!khrn_fmt)
			continue;

		bo = to_vc_kona_bo(&gem->base);

		/* Ensure any in-flight V3D render into this BO has retired */
		spin_lock_irqsave(&vc->fence_lock, fflags);
		bo_fence = bo->last_fence ? dma_fence_get(bo->last_fence) : NULL;
		spin_unlock_irqrestore(&vc->fence_lock, fflags);
		if (bo_fence) {
			if (!dma_fence_is_signaled(bo_fence))
				dma_fence_wait_timeout(bo_fence, false,
						       msecs_to_jiffies(200));
			dma_fence_put(bo_fence);
		}

		if (!bo->vc_umem_hdl) {
			bo->vc_umem_hdl = vc_khrn_umem_wrap(vc, (u32)gem->dma_addr,
							    (u32)gem->base.size);
			if (!bo->vc_umem_hdl)
				continue;
		}

		if (!bo->wfc_stream) {
			bo->wfc_stream = vc_wfc_stream_create_locked(vc);
			if (!bo->wfc_stream)
				continue;
		}

		{
			u64 bo_seq = READ_ONCE(bo->seqno);

			stream_hdl = bo->wfc_stream;
			if (!bo_seq || bo->wfc_shown_epoch != vc->wfc_epoch ||
			    bo->wfc_shown_seqno != bo_seq ||
			    bo->wfc_shown_fmt != khrn_fmt ||
			    bo->wfc_shown_w != fb->width ||
			    bo->wfc_shown_h != fb->height ||
			    bo->wfc_shown_pitch != fb->pitches[0] ||
			    bo->wfc_shown_off != fb->offsets[0]) {
				vc_khrn_umem_acquire(vc, bo->vc_umem_hdl);
				vc_khrn_task_show(vc, stream_hdl, khrn_fmt,
						  fb->width, fb->height, fb->pitches[0],
						  bo->vc_umem_hdl, fb->offsets[0], NULL);
				bo->wfc_shown_epoch = vc->wfc_epoch;
				bo->wfc_shown_seqno = bo_seq;
				bo->wfc_shown_fmt = khrn_fmt;
				bo->wfc_shown_w = fb->width;
				bo->wfc_shown_h = fb->height;
				bo->wfc_shown_pitch = fb->pitches[0];
				bo->wfc_shown_off = fb->offsets[0];
				dev_info_once(vc->drm.dev,
					      "WFCI first show: stream=0x%x fmt=0x%x %ux%u pitch=%u umem=0x%x dma=%pad\n",
					      stream_hdl, khrn_fmt, fb->width, fb->height,
					      fb->pitches[0], bo->vc_umem_hdl, &gem->dma_addr);
			}
		}

		el = &scene.elements[scene.element_count++];
		dst_w = (u32)drm_rect_width(&ps->dst);
		dst_h = (u32)drm_rect_height(&ps->dst);
		el->dest_rect[0] = ps->dst.x1;
		el->dest_rect[1] = ps->dst.y1;
		el->dest_rect[2] = (s32)dst_w;
		el->dest_rect[3] = (s32)dst_h;

		el->src_rect[0] = vc_u32_16_16_to_f32_bits((u32)ps->src.x1);
		el->src_rect[1] = vc_u32_16_16_to_f32_bits((u32)ps->src.y1);
		el->src_rect[2] = vc_u32_16_16_to_f32_bits((u32)drm_rect_width(&ps->src));
		el->src_rect[3] = vc_u32_16_16_to_f32_bits((u32)drm_rect_height(&ps->src));

		rot = drm_rotation_simplify(ps->rotation,
					    DRM_MODE_ROTATE_0 | DRM_MODE_ROTATE_90 |
					    DRM_MODE_ROTATE_180 | DRM_MODE_ROTATE_270 |
					    DRM_MODE_REFLECT_Y);
		el->flip = (rot & DRM_MODE_REFLECT_Y) ? 1U : 0U;
		rot_90_270 = false;
		switch (rot & DRM_MODE_ROTATE_MASK) {
		case DRM_MODE_ROTATE_270: /* 90 deg CW */
			el->rotation = WFC_ROTATION_90;
			rot_90_270 = true;
			break;
		case DRM_MODE_ROTATE_180:
			el->rotation = WFC_ROTATION_180;
			break;
		case DRM_MODE_ROTATE_90: /* 270 deg CW */
			el->rotation = WFC_ROTATION_270;
			rot_90_270 = true;
			break;
		default:
			el->rotation = WFC_ROTATION_0;
			break;
		}

		src_w = (u32)drm_rect_width(&ps->src) >> 16;
		src_h = (u32)drm_rect_height(&ps->src) >> 16;
		if ((rot_90_270 && (src_w != dst_h || src_h != dst_w)) ||
		    (!rot_90_270 && (src_w != dst_w || src_h != dst_h)))
			el->scale_filter = WFC_SCALE_FILTER_FASTER;
		else
			el->scale_filter = WFC_SCALE_FILTER_NONE;

		trans = WFC_TRANSPARENCY_NONE;
		if (has_alpha) {
			if (ps->pixel_blend_mode == DRM_MODE_BLEND_COVERAGE)
				trans = WFC_TRANSPARENCY_NON_PREMULT;
			else if (ps->pixel_blend_mode != DRM_MODE_BLEND_PIXEL_NONE)
				trans = WFC_TRANSPARENCY_SOURCE;
		}
		if (ps->alpha < 0xffff)
			trans |= WFC_TRANSPARENCY_GLOBAL_ALPHA;
		el->transparency_types = trans;
		el->global_alpha = vc_u16_alpha_to_f32_bits(ps->alpha);
		el->source_stream = stream_hdl;
		el->mask_stream = 0;
	}

	{
		int ret = vc_wfc_commit_scene(vc, &scene, scene.element_count > 0);

		if (ret)
			dev_warn_ratelimited(vc->drm.dev,
					     "WFCI commit_scene failed (%d, elems=%u)\n",
					     ret, scene.element_count);
	}
	mutex_unlock(&vc->wfc_mutex);
}

static void vc_kona_flush_fbuf(struct vc_kona_drm *vc)
{
	struct drm_plane_state *state = vc->planes[0].state;
	struct drm_framebuffer *fb = state ? state->fb : NULL;

	if (fb && vc->vc_fb_base && vc->fb_ready) {
		struct drm_gem_dma_object *gem = drm_fb_dma_get_gem_obj(fb, 0);

		if (gem && gem->vaddr) {
			u32 next_frame = vc->fb_active_frame ^ 1;
			void __iomem *dst = vc->vc_fb_base +
					    (size_t)next_frame * vc->fb_frame_bytes;
			u32 rows = min_t(u32, fb->height, vc->height);
			u32 cols = min_t(u32, fb->width, vc->width);
			u32 fmt = fb->format ? fb->format->format : DRM_FORMAT_XRGB8888;
			struct vc_fb_swap_req swap_req;
			u32 resp = 0;

			mutex_lock(&vc->fb_mutex);
			if (fmt == DRM_FORMAT_ABGR8888 || fmt == DRM_FORMAT_XBGR8888) {
				vc_kona_blit_xbgr_to_xrgb(dst, gem->vaddr,
							  cols, rows,
							  fb->pitches[0],
							  vc->fb_line_bytes);
			} else if (fmt == DRM_FORMAT_RGB565) {
				vc_kona_blit_rgb565_to_xrgb(dst, gem->vaddr,
							    cols, rows,
							    fb->pitches[0],
							    vc->fb_line_bytes);
			} else {
				u32 row_bytes = min_t(u32, fb->pitches[0],
						      vc->fb_line_bytes);

				if (fb->pitches[0] == vc->fb_line_bytes) {
					memcpy_toio(dst, gem->vaddr,
						    (size_t)row_bytes * rows);
				} else {
					u32 y;

					for (y = 0; y < rows; y++) {
						memcpy_toio(dst + (size_t)y * vc->fb_line_bytes,
							    (u8 *)gem->vaddr + (size_t)y * fb->pitches[0],
							    row_bytes);
					}
				}
			}
			wmb();

			swap_req.type = VC_FB_MSG_SWAP;
			swap_req.res_handle = vc->fb_res_handle;
			swap_req.active_frame = next_frame;
			if (vc_fb_rpc(vc, &swap_req, sizeof(swap_req),
				      &resp, sizeof(resp)) == 0)
				vc->fb_active_frame = next_frame;
			mutex_unlock(&vc->fb_mutex);
		}
	}
}

static void vc_kona_crtc_atomic_flush(struct drm_crtc *crtc,
				      struct drm_atomic_state *state)
{
	struct vc_kona_drm *vc = to_vc_kona(crtc->dev);

	if (!vc->suspended) {
		if (vc->wfc_ready)
			vc_kona_flush_wfc(vc, crtc);
		else if (vc->fb_ready)
			vc_kona_flush_fbuf(vc);
	}

	if (crtc->state->event) {
		spin_lock_irq(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
		spin_unlock_irq(&crtc->dev->event_lock);
	}
}

static const struct drm_crtc_helper_funcs vc_kona_crtc_helper_funcs = {
	.atomic_flush = vc_kona_crtc_atomic_flush,
	.atomic_enable = vc_kona_crtc_atomic_enable,
	.atomic_disable = vc_kona_crtc_atomic_disable,
};

static const struct drm_crtc_funcs vc_kona_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = vc_kona_crtc_enable_vblank,
	.disable_vblank = vc_kona_crtc_disable_vblank,
};

static int vc_kona_plane_atomic_check(struct drm_plane *plane,
				      struct drm_atomic_state *state)
{
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!new_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_crtc_state(state, new_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	return drm_atomic_helper_check_plane_state(new_state, crtc_state,
						   1 << 12, 16 << 16,
						   true, true);
}

static void vc_kona_plane_atomic_update(struct drm_plane *plane,
					struct drm_atomic_state *state)
{
	/* All active planes are committed atomically in vc_kona_crtc_atomic_flush */
}

static const struct drm_plane_helper_funcs vc_kona_plane_helper_funcs = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = vc_kona_plane_atomic_check,
	.atomic_update = vc_kona_plane_atomic_update,
};

static const struct drm_plane_funcs vc_kona_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static const u32 vc_kona_formats[] = {
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_RGB565,
};

static const struct drm_mode_config_funcs vc_kona_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(vc_kona_drm_fops);

static const struct drm_driver vc_kona_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC |
			   DRIVER_RENDER | DRIVER_SYNCOBJ,
	.ioctls = vc_kona_drm_ioctls,
	.num_ioctls = ARRAY_SIZE(vc_kona_drm_ioctls),
	.fops = &vc_kona_drm_fops,
	.gem_create_object = vc_kona_gem_create_object,
	DRM_GEM_DMA_DRIVER_OPS_VMAP,
	.name = "vc4",
	.desc = "Broadcom BCM28155 Kona VideoCore IV DRM/KMS & V3D-over-VCHIQ",
	.date = "20261215",
	.major = 0,
	.minor = 0,
	.patchlevel = 0,
};

static int vc_kona_drm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vc_kona_drm *vc;
	struct drm_device *drm;
	u32 i;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	vc = devm_drm_dev_alloc(dev, &vc_kona_drm_driver,
				struct vc_kona_drm, drm);
	if (IS_ERR(vc))
		return PTR_ERR(vc);

	drm = &vc->drm;
	mutex_init(&vc->wfc_mutex);
	mutex_init(&vc->fb_mutex);
	mutex_init(&vc->submit_mutex);
	mutex_init(&vc->khst_rpc_mutex);
	mutex_init(&vc->khst_tx_mutex);
	spin_lock_init(&vc->fence_lock);
	init_completion(&vc->wfc_reply_done);
	init_completion(&vc->wfc_commit_done);
	mutex_init(&vc->dspc_mutex);
	init_completion(&vc->dspc_reply_done);
	vc->dspc_power = VC_DSPC_POWER_UNKNOWN;
	init_completion(&vc->fb_reply_done);
	init_completion(&vc->khst_reply_done);
	hrtimer_init(&vc->vblank_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	vc->vblank_timer.function = vc_kona_vblank_timer_cb;
	vc->fence_context = dma_fence_context_alloc(1);
	atomic64_set(&vc->next_seqno, 0);
	vc->khrn_deps_seq = 1;
	vc->khrn_slow_deps_seq = KHRN_SLOW_DEPS_BASE;
	platform_set_drvdata(pdev, vc);

	vc->retire_wq = alloc_ordered_workqueue("vc-kona-retire", WQ_HIGHPRI);
	if (!vc->retire_wq)
		return -ENOMEM;

	for (i = 0; i < VC_KONA_EXEC_SLOTS; i++) {
		vc->slots[i].vc = vc;
		INIT_WORK(&vc->slots[i].retire_work, vc_kona_retire_work);
		init_completion(&vc->slots[i].retired);
		complete_all(&vc->slots[i].retired);
	}

	vc->khrn_fmem_buf = devm_kzalloc(dev, VC_KHRN_FMEM_SIZE, GFP_KERNEL);
	if (!vc->khrn_fmem_buf) {
		ret = -ENOMEM;
		goto err_wq;
	}

	vc->exec_size = VC_KONA_EXEC_BUF_SIZE;
	vc->exec_vaddr = dmam_alloc_coherent(dev, vc->exec_size,
					     &vc->exec_dma, GFP_KERNEL);
	if (!vc->exec_vaddr) {
		ret = -ENOMEM;
		goto err_wq;
	}

	vc->width = VC_KONA_DEFAULT_WIDTH;
	vc->height = VC_KONA_DEFAULT_HEIGHT;
	vc->width_mm = 65;
	vc->height_mm = 109;
	of_property_read_u32(dev->of_node, "brcm,width", &vc->width);
	of_property_read_u32(dev->of_node, "brcm,height", &vc->height);

	/* Defer probe until Kona VCHIQ has initialized if VCHIQ is enabled */
	if (IS_ENABLED(CONFIG_BCM2835_VCHIQ) && !vchiq_kona_get_state()) {
		ret = -EPROBE_DEFER;
		goto err_wq;
	}

	vc_kona_init_vchiq(vc);

	ret = drmm_mode_config_init(drm);
	if (ret)
		goto err_vchiq;

	drm->mode_config.min_width = 16;
	drm->mode_config.max_width = 2048;
	drm->mode_config.min_height = 16;
	drm->mode_config.max_height = 2048;
	drm->mode_config.preferred_depth = 32;
	drm->mode_config.normalize_zpos = true;
	drm->mode_config.funcs = &vc_kona_mode_config_funcs;

	vc->num_planes = vc->wfc_ready ? VC_KONA_NUM_PLANES : 1;
	for (i = 0; i < vc->num_planes; i++) {
		enum drm_plane_type ptype = (i == 0) ?
			DRM_PLANE_TYPE_PRIMARY : DRM_PLANE_TYPE_OVERLAY;

		ret = drm_universal_plane_init(drm, &vc->planes[i], 0x1,
					       &vc_kona_plane_funcs,
					       vc_kona_formats,
					       ARRAY_SIZE(vc_kona_formats),
					       NULL, ptype, NULL);
		if (ret)
			goto err_vchiq;

		drm_plane_helper_add(&vc->planes[i], &vc_kona_plane_helper_funcs);

		if (vc->wfc_ready) {
			drm_plane_create_zpos_property(&vc->planes[i], i, 0,
						       VC_KONA_NUM_PLANES - 1);
			drm_plane_create_alpha_property(&vc->planes[i]);
			drm_plane_create_blend_mode_property(&vc->planes[i],
				BIT(DRM_MODE_BLEND_PIXEL_NONE) |
				BIT(DRM_MODE_BLEND_PREMULTI) |
				BIT(DRM_MODE_BLEND_COVERAGE));
			drm_plane_create_rotation_property(&vc->planes[i],
				DRM_MODE_ROTATE_0,
				DRM_MODE_ROTATE_0 | DRM_MODE_ROTATE_90 |
				DRM_MODE_ROTATE_180 | DRM_MODE_ROTATE_270 |
				DRM_MODE_REFLECT_X | DRM_MODE_REFLECT_Y);
		}
	}

	ret = drm_crtc_init_with_planes(drm, &vc->crtc, &vc->planes[0], NULL,
					&vc_kona_crtc_funcs, NULL);
	if (ret)
		goto err_vchiq;
	drm_crtc_helper_add(&vc->crtc, &vc_kona_crtc_helper_funcs);

	ret = drm_simple_encoder_init(drm, &vc->encoder, DRM_MODE_ENCODER_DSI);
	if (ret)
		goto err_vchiq;
	vc->encoder.possible_crtcs = drm_crtc_mask(&vc->crtc);

	ret = drm_connector_init(drm, &vc->connector, &vc_kona_conn_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		goto err_vchiq;
	drm_connector_helper_add(&vc->connector, &vc_kona_conn_helper_funcs);

	ret = drm_connector_attach_encoder(&vc->connector, &vc->encoder);
	if (ret)
		goto err_vchiq;

	if (vc_kona_enable_vblank) {
		ret = drm_vblank_init(drm, 1);
		if (ret)
			goto err_vchiq;
	}

	drm_mode_config_reset(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_vchiq;

	drm_fbdev_dma_setup(drm, 32);

	dev_info(dev, "Broadcom Kona VC4 DRM/KMS+V3D ready (%ux%u, wfc=%d planes=%u, fb=%d, khrn=%d, exec=%pad)\n",
		 vc->width, vc->height, vc->wfc_ready, vc->num_planes,
		 vc->fb_ready, vc->khrn_ready, &vc->exec_dma);
	return 0;

err_vchiq:
	vc_wfc_shutdown(vc);
	if (vc->vc_fb_base)
		iounmap(vc->vc_fb_base);
	if (vc->vchiq_inst) {
		if (vc->dspc_ready)
			vchiq_close_service(vc->vchiq_inst, vc->dspc_svc);
		if (vc->fb_ready)
			vchiq_close_service(vc->vchiq_inst, vc->fb_svc);
		if (vc->khst_svc)
			vchiq_close_service(vc->vchiq_inst, vc->khst_svc);
		if (vc->khab_svc)
			vchiq_close_service(vc->vchiq_inst, vc->khab_svc);
		vchiq_shutdown(vc->vchiq_inst);
		vc->vchiq_inst = NULL;
	}
err_wq:
	destroy_workqueue(vc->retire_wq);
	return ret;
}

static void vc_kona_drm_remove(struct platform_device *pdev)
{
	struct vc_kona_drm *vc = platform_get_drvdata(pdev);

	WRITE_ONCE(vc->vblank_enabled, false);
	hrtimer_cancel(&vc->vblank_timer);
	drm_dev_unplug(&vc->drm);
	drm_atomic_helper_shutdown(&vc->drm);
	flush_workqueue(vc->retire_wq);
	destroy_workqueue(vc->retire_wq);

	vc_wfc_shutdown(vc);

	if (vc->vc_fb_base)
		iounmap(vc->vc_fb_base);
	if (vc->fb_ready && vc->fb_res_handle) {
		struct vc_fb_free_req req = {
			.type = VC_FB_MSG_FREE,
			.res_handle = vc->fb_res_handle,
		};
		u32 resp = 0;

		vc_fb_rpc(vc, &req, sizeof(req), &resp, sizeof(resp));
	}
	if (vc->vchiq_inst) {
		if (vc->dspc_ready)
			vchiq_close_service(vc->vchiq_inst, vc->dspc_svc);
		if (vc->fb_ready)
			vchiq_close_service(vc->vchiq_inst, vc->fb_svc);
		if (vc->khst_svc)
			vchiq_close_service(vc->vchiq_inst, vc->khst_svc);
		if (vc->khab_svc)
			vchiq_close_service(vc->vchiq_inst, vc->khab_svc);
		vchiq_shutdown(vc->vchiq_inst);
	}
}

static int vc_kona_drm_suspend(struct device *dev)
{
	struct vc_kona_drm *vc = dev_get_drvdata(dev);

	vc->suspended = true;
	flush_workqueue(vc->retire_wq);
	mutex_lock(&vc->wfc_mutex);
	vc->wfc_epoch++;
	mutex_unlock(&vc->wfc_mutex);
	return drm_mode_config_helper_suspend(&vc->drm);
}

static int vc_kona_drm_resume(struct device *dev)
{
	struct vc_kona_drm *vc = dev_get_drvdata(dev);

	vc->suspended = false;
	return drm_mode_config_helper_resume(&vc->drm);
}

static DEFINE_SIMPLE_DEV_PM_OPS(vc_kona_drm_pm_ops,
				vc_kona_drm_suspend, vc_kona_drm_resume);

static const struct of_device_id vc_kona_drm_of_match[] = {
	{ .compatible = "brcm,bcm28155-vc-drm" },
	{ }
};
MODULE_DEVICE_TABLE(of, vc_kona_drm_of_match);

static struct platform_driver vc_kona_drm_platform_driver = {
	.probe = vc_kona_drm_probe,
	.remove = vc_kona_drm_remove,
	.driver = {
		.name = "vc-kona-drm",
		.of_match_table = vc_kona_drm_of_match,
		.pm = pm_sleep_ptr(&vc_kona_drm_pm_ops),
	},
};
module_platform_driver(vc_kona_drm_platform_driver);

MODULE_AUTHOR("Samsung GT-I9082 Mainline Bring-up");
MODULE_DESCRIPTION("Broadcom BCM28155 Kona VideoCore IV DRM/KMS & V3D-over-VCHIQ Driver");
MODULE_LICENSE("GPL");
