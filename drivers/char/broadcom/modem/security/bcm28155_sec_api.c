// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM28155 (Capri) TrustZone Secure Monitor Call (SMC) Bridge
 * Used by /dev/bcm_security for SIM lock / AES crypto services.
 */

#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/smp.h>
#include <asm/cacheflush.h>
#include <mach/sec_api.h>

#define SEC_EXIT_NORMAL		1
#define SSAPI_RET_FROM_INT_SERV	4
#define SEC_BUFFER_ADDR		0x3404C000UL
#define SEC_BUFFER_SIZE		0x00000400UL

struct sec_api_data {
	unsigned int service_id;
	unsigned int arg0;
	unsigned int arg1;
	unsigned int arg2;
	unsigned int arg3;
	unsigned int result;
};

static u32 __iomem *sec_bounce;
static DEFINE_MUTEX(sec_api_lock);

unsigned int get_secure_buffer(void)
{
	return SEC_BUFFER_ADDR;
}

unsigned int get_secure_buffer_size(void)
{
	return SEC_BUFFER_SIZE;
}

void secure_api_call_init(void)
{
	if (!sec_bounce)
		sec_bounce = ioremap(SEC_BUFFER_ADDR, SEC_BUFFER_SIZE);
}

static u32 capri_smc(struct sec_api_data *data)
{
	register u32 r4 asm("r4") = data->service_id;
	register u32 r5 asm("r5") = 0x3;
	register u32 r6 asm("r6") = SEC_BUFFER_ADDR;
	register u32 r12 asm("r12") = 0;
	register u32 r0 asm("r0") = 0;

	do {
		asm volatile(
			".arch_extension sec\n"
			"smc #0\n"
			: "+r"(r12), "+r"(r4), "+r"(r5), "+r"(r6), "+r"(r0)
			:
			: "r1", "r2", "r3", "r7", "r8", "r14", "memory");
		r4 = SSAPI_RET_FROM_INT_SERV;
		r5 = 0x3;
		r6 = SEC_BUFFER_ADDR;
	} while (r12 != SEC_EXIT_NORMAL);

	return r0;
}

static void secure_api_call_on_cpu0(void *info)
{
	struct sec_api_data *data = info;

	if (!sec_bounce) {
		data->result = 0;
		return;
	}

	writel(data->arg0, sec_bounce + 0);
	writel(data->arg1, sec_bounce + 1);
	writel(data->arg2, sec_bounce + 2);
	writel(data->arg3, sec_bounce + 3);
	flush_cache_all();
	data->result = capri_smc(data);
}

unsigned int secure_api_call(unsigned int service_id, unsigned int arg0,
			     unsigned int arg1, unsigned int arg2,
			     unsigned int arg3)
{
	struct sec_api_data data = {
		.service_id = service_id,
		.arg0 = arg0,
		.arg1 = arg1,
		.arg2 = arg2,
		.arg3 = arg3,
	};

	mutex_lock(&sec_api_lock);
	if (!sec_bounce)
		secure_api_call_init();
	if (sec_bounce)
		smp_call_function_single(0, secure_api_call_on_cpu0, &data, 1);
	mutex_unlock(&sec_api_lock);

	return data.result;
}
