/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef _VC_KONA_SHADER_H
#define _VC_KONA_SHADER_H

#include <linux/types.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_print.h>

struct vc4_texture_sample_info {
	bool is_direct;
	u32 p_offset[4];
};

struct vc4_validated_shader_info {
	u32 uniforms_size;
	u32 uniforms_src_size;
	u32 num_texture_samples;
	struct vc4_texture_sample_info *texture_samples;

	u32 num_uniform_addr_offsets;
	u32 *uniform_addr_offsets;

	bool is_threaded;
};

struct vc4_validated_shader_info *
vc_kona_validate_shader(struct drm_gem_dma_object *shader_obj, u32 offset);

#endif /* _VC_KONA_SHADER_H */
