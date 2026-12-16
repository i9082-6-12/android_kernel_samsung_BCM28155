// SPDX-License-Identifier: GPL-2.0-only
/*
 * ARM NEON accelerated pixel format blit helpers for Broadcom Kona VC4 DRM.
 *
 * Converts Android RGBA8888 (DRM_FORMAT_ABGR8888/XBGR8888) DMA buffers to
 * VideoCore IV 'FBUF' XRGB8888 using 32-byte NEON burst loads (vld4.8) and
 * write-combining burst stores (vst4.8) with zero-cycle R<->B lane swap.
 */

#include <linux/types.h>

void vc_kona_neon_blit_xbgr_to_xrgb(void *dst, const void *src,
				    u32 width, u32 height,
				    u32 src_pitch, u32 dst_pitch);

void vc_kona_neon_blit_xbgr_to_xrgb(void *dst, const void *src,
				    u32 width, u32 height,
				    u32 src_pitch, u32 dst_pitch)
{
	u8 *drow = dst;
	const u8 *srow = src;
	u32 y;

	for (y = 0; y < height; y++) {
		const u8 *s = srow;
		u8 *d = drow;
		u32 x = 0;

		/* 8 pixels (32 bytes) per NEON burst: swap lane 0 (R) <-> lane 2 (B) */
		for (; x + 8 <= width; x += 8) {
			asm volatile(
				"pld [%0, #64]\n\t"
				"vld4.8 {d0, d1, d2, d3}, [%0]!\n\t"
				"vswp d0, d2\n\t"
				"vst4.8 {d0, d1, d2, d3}, [%1]!\n\t"
				: "+r"(s), "+r"(d)
				:
				: "d0", "d1", "d2", "d3", "memory"
			);
		}

#ifdef __clang__
#pragma clang loop vectorize(disable)
#endif
		for (; x < width; x++) {
			u32 p;

			p = *(const u32 *)s;
			*(u32 *)d = (p & 0xFF00FF00U) |
				    ((p & 0x00FF0000U) >> 16) |
				    ((p & 0x000000FFU) << 16);
			s += 4;
			d += 4;
		}

		srow += src_pitch;
		drow += dst_pitch;
	}
}
