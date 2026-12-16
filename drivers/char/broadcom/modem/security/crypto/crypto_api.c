/*********************************************************************
*
* Copyright 2010 Broadcom Corporation.  All rights reserved.
*
* Unless you and Broadcom execute a separate written software license agreement
* governing use of this software, this software is licensed to you under the
* terms of the GNU General Public License version 2, available at
* http://www.gnu.org/copyleft/gpl.html (the "GPL").
*
* Notwithstanding the above, under no circumstances may you combine this
* software in any way with any other Broadcom software provided under a license
* other than the GPL, without Broadcom's express prior written consent.
***************************************************************************/
#include <linux/slab.h>
#include <linux/dma-mapping.h>
#include <linux/broadcom/bcm_modem_dt.h>
#include <mach/sec_api.h>
#include "crypto_api.h"

unsigned char EncDec(unsigned char *outDataPtr, const unsigned char *inDataPtr,
		     unsigned int inDataSize, unsigned int inEncDec)
{
	void *aes_buf_vir = NULL;
	dma_addr_t aes_buf_phy;
	unsigned char *aes_v = NULL;
	unsigned char *aes_p = NULL;

	if (!g_bcm_modem_dt.dev || (outDataPtr == NULL) ||
	    (inDataSize > SZ_4K) ||
	    (inDataSize < AES_BLOCK_SIZE) ||
	    ((inDataSize % AES_BLOCK_SIZE) != 0)) {
		pr_err("EncDec invalid args size=%u enc=%u\n",
		       inDataSize, inEncDec);
		return 0;
	}

	aes_buf_vir = dma_alloc_coherent(g_bcm_modem_dt.dev, SZ_4K,
					 &aes_buf_phy, GFP_KERNEL);
	if (aes_buf_vir == NULL) {
		pr_info("%s: dma buffer alloc for aes failed\n", __func__);
		return 0;
	}
	aes_v = (unsigned char *)aes_buf_vir;
	aes_p = (unsigned char *)(uintptr_t)aes_buf_phy;

	memset(aes_v, 0x00, SZ_4K);
	memcpy(&aes_v[0], inDataPtr, inDataSize);

	secure_api_call(SSAPI_ROW_AES,
			(unsigned int)(uintptr_t)&aes_p[0],
			inDataSize,
			(unsigned int)(uintptr_t)&aes_p[inDataSize],
			inEncDec);

	memcpy(outDataPtr, &aes_v[inDataSize], inDataSize);
	dma_free_coherent(g_bcm_modem_dt.dev, SZ_4K, aes_buf_vir, aes_buf_phy);

	return 1;
}
