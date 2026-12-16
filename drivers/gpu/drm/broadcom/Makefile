# SPDX-License-Identifier: GPL-2.0-only
ccflags-y += -I$(srctree)/drivers/staging/vc04_services/include \
             -I$(srctree)/drivers/gpu/drm/vc4
vc_kona-y := vc_kona_drm.o vc_kona_shader.o
vc_kona-$(CONFIG_KERNEL_MODE_NEON) += vc_kona_neon.o
CFLAGS_vc_kona_neon.o += $(CC_FLAGS_FPU)
obj-$(CONFIG_DRM_VC_KONA) += vc_kona.o
