/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _BCM_COMPAT_NS_IOREMAP_H_
#define _BCM_COMPAT_NS_IOREMAP_H_

#include <linux/io.h>
#include <linux/vmalloc.h>

static inline void __iomem *plat_ioremap_ns(unsigned long vaddr, size_t size,
					    phys_addr_t paddr)
{
	(void)vaddr;
	return ioremap(paddr, size);
}

static inline void plat_iounmap_ns(void __iomem *addr, size_t size)
{
	(void)size;
	if (addr)
		iounmap(addr);
}

static inline struct vm_struct *plat_get_vm_area(unsigned long pages)
{
	static struct vm_struct dummy_area;

	(void)pages;
	return &dummy_area;
}

#endif /* _BCM_COMPAT_NS_IOREMAP_H_ */
