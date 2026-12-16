# SPDX-License-Identifier: GPL-2.0-only
# Composite Broadcom BCM28155 (Capri) Cellular Modem / FUSE IPC / RIL / SIM module

MODEM_DIR := $(srctree)/drivers/char/broadcom/modem
BRCM_INC  := $(srctree)/drivers/char/broadcom/include

ccflags-y += -I$(BRCM_INC)
ccflags-y += -I$(BRCM_INC)/linux/broadcom
ccflags-y += -I$(srctree)/drivers/char/broadcom/fuse_log
ccflags-y += -I$(MODEM_DIR)/ipc
ccflags-y += -I$(MODEM_DIR)/rpc
ccflags-y += -I$(MODEM_DIR)/rpc/rpc_CIB/public
ccflags-y += -I$(MODEM_DIR)/rpc/rpc_CIB/arpc/inc
ccflags-y += -I$(MODEM_DIR)/rpc/rpc_CIB/srpc/inc
ccflags-y += -I$(MODEM_DIR)/public
ccflags-y += -I$(MODEM_DIR)/public/sysinterface/util/public
ccflags-y += -I$(MODEM_DIR)/sysrpc
ccflags-y += -I$(MODEM_DIR)/sysrpc/sysrpc-capi
ccflags-y += -I$(MODEM_DIR)/sysrpc/sysrpc-capi/public
ccflags-y += -I$(MODEM_DIR)/sysrpc/sysrpc-capi/gen
ccflags-y += -I$(MODEM_DIR)/security
ccflags-y += -I$(MODEM_DIR)/security/crypto

ccflags-y += -DUNDER_LINUX
ccflags-y += -DUNDER_LINUX_MODEM
ccflags-y += -DLINUX_RPC_KERNEL
ccflags-y += -DRPC_INCLUDED
ccflags-y += -DFUSE_APPS_PROCESSOR
ccflags-y += -DFUSE_DUAL_PROCESSOR_ARCHITECTURE
ccflags-y += -DCONFIG_BRCM_FUSE_IPC_CIB
ccflags-y += -DCONFIG_BRCM_FUSE_RIL_CIB
ccflags-y += -D_RHEA_
ccflags-y += -D_CAPRI_
ccflags-y += -DPMU_BCM59055
ccflags-y += -D_BSDTYPES_DEFINED -DTYPEDEF_U_CHAR -DTYPEDEF_U_SHORT
ccflags-y += -DBCM_INT_ID_RESERVED36=36

# Silence legacy Broadcom CIB code style warnings on modern Clang 19+
ccflags-y += -Wno-unused-variable -Wno-unused-function -Wno-unused-but-set-variable
ccflags-y += -Wno-missing-prototypes -Wno-missing-declarations
ccflags-y += -Wno-pointer-sign -Wno-format -Wno-switch -Wno-enum-conversion
ccflags-y += -Wno-cast-function-type-strict -Wno-incompatible-pointer-types-discards-qualifiers
ccflags-y += -Wno-sometimes-uninitialized -Wno-uninitialized -Wno-tautological-compare
ccflags-y += -Wno-implicit-fallthrough -Wno-parentheses -Wno-logical-not-parentheses
ccflags-y += -Wno-strict-prototypes -Wno-empty-body -Wno-misleading-indentation
ccflags-y += -Wno-frame-larger-than

obj-$(CONFIG_BCM_MODEM) += brcm_modem.o

brcm_modem-y := \
	modem_main.o \
	ipc/ipc_buffer.o \
	ipc/ipc_bufferpool.o \
	ipc/ipc_powersaving.o \
	ipc/ipc_queues.o \
	ipc/ipc_sharedmemory.o \
	ipc/ipc_trace.o \
	ipc/ipc_server.o \
	ipc/ipc_server_ccb.o \
	ipc/ipc_crashsupport.o \
	ipc/ipc_stubs.o \
	ipc/lnx_support.o \
	ipc/irq_apcp.o \
	sysparm/sysparm.o \
	rpc/rpc_stubs.o \
	rpc/rpc_CIB/arpc/src/rpc_msg.o \
	rpc/rpc_CIB/arpc/src/rpc_lookup.o \
	rpc/rpc_CIB/arpc/src/rpc_api.o \
	rpc/rpc_CIB/arpc/src/rpc_ipc.o \
	rpc/rpc_CIB/arpc/src/rpc_sys.o \
	rpc/rpc_CIB/srpc/src/rpc_sync.o \
	rpc/rpc_CIB/xdr/src/xdr.o \
	rpc/rpc_CIB/xdr/src/xdr_array.o \
	rpc/rpc_CIB/xdr/src/xdr_mem.o \
	rpc/rpc_CIB/xdr/src/xdr_reference.o \
	rpc/rpc_ipc_kernel.o \
	rpc/mqueue.o \
	rpc/rpc_wakelock.o \
	rpc/rpc_debug.o \
	rpc/rpc_client_msgs.o \
	rpc/fuse_rpc_main.o \
	sysrpc/sysrpc.o \
	sysrpc/bcm_sysrpc_handler.o \
	sysrpc/sys_gen_rpc.o \
	sysrpc/sys_msg.o \
	sysrpc/sys_rpc.o \
	sysrpc/bcmpmu_rpc_bridge.o \
	net/bcm_fuse_net.o \
	security/security.o \
	security/simlockfun.o \
	security/crypto/crypto_api.o \
	security/bcm28155_sec_api.o \
	vsp/fuse_vsp.o
