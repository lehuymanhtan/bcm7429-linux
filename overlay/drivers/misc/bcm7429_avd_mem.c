// SPDX-License-Identifier: GPL-2.0-only
/*
 * Broadcom BCM7429 AVD0/SVD0 Reserved Contiguous Memory & Cache-Sync Driver
 *
 * Exposes /dev/bcm7429-avd backed by the Device Tree `avd_mem` reserved-memory
 * region (64 MB @ 0x0c000000, no-map). Supports cached (CCA=3) and uncached
 * (O_SYNC, CCA=2) userspace mmap plus explicit MIPS32 L1/L2 cache invalidate
 * and writeback-invalidate ioctls for zero-copy DMA with AVD0/SVD0.
 */

#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/uaccess.h>

#ifdef CONFIG_MIPS
#include <asm/addrspace.h>
#include <asm/cpu-info.h>
#endif

#include "bcm7429_avd_uapi.h"

struct bcm7429_avd_mem_dev {
	struct device *dev;
	struct miscdevice mdev;
	phys_addr_t phys_base;
	resource_size_t size;
};

static struct bcm7429_avd_mem_dev *g_avd_dev;

static int bcm7429_avd_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct bcm7429_avd_mem_dev *adev = g_avd_dev;
	unsigned long req_size = vma->vm_end - vma->vm_start;
	unsigned long off = vma->vm_pgoff << PAGE_SHIFT;
	unsigned long pfn;

	if (!adev)
		return -ENODEV;
	if (off >= adev->size || req_size > adev->size - off)
		return -EINVAL;

	pfn = (adev->phys_base + off) >> PAGE_SHIFT;
	if (file->f_flags & O_SYNC)
		vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
	else
		vma->vm_page_prot = vm_get_page_prot(vma->vm_flags);

	return remap_pfn_range(vma, vma->vm_start, pfn, req_size,
			       vma->vm_page_prot);
}

static long bcm7429_avd_ioctl(struct file *file, unsigned int cmd,
			      unsigned long arg)
{
	struct bcm7429_avd_mem_dev *adev = g_avd_dev;
	void __user *argp = (void __user *)arg;

	if (!adev)
		return -ENODEV;

	switch (cmd) {
	case BCM7429_AVD_GET_INFO: {
		struct bcm7429_avd_info info = {
			.phys_base = (u32)adev->phys_base,
			.size      = (u32)adev->size,
		};

		if (copy_to_user(argp, &info, sizeof(info)))
			return -EFAULT;
		return 0;
	}
	case BCM7429_AVD_CACHE_INV:
	case BCM7429_AVD_CACHE_WBACK: {
		struct bcm7429_avd_cache_range r;
		unsigned long start_off, end_off, aligned_size;
		unsigned long kseg0_addr;

		if (copy_from_user(&r, argp, sizeof(r)))
			return -EFAULT;
		if (r.size == 0 || r.offset >= adev->size ||
		    r.size > adev->size - r.offset)
			return -EINVAL;

		/* Align to 64-byte BMIPS5000 L1/L2 cache line boundaries */
		start_off = r.offset & ~63UL;
		end_off = ALIGN((unsigned long)r.offset + r.size, 64UL);
		if (end_off > adev->size)
			end_off = adev->size;
		aligned_size = end_off - start_off;

#ifdef CONFIG_MIPS
		kseg0_addr = (unsigned long)CKSEG0ADDR(adev->phys_base + start_off);
		if (cmd == BCM7429_AVD_CACHE_INV)
			dma_cache_inv(kseg0_addr, aligned_size);
		else
			dma_cache_wback_inv(kseg0_addr, aligned_size);
#else
		(void)kseg0_addr;
		(void)aligned_size;
#endif
		return 0;
	}
	default:
		return -ENOTTY;
	}
}

static const struct file_operations bcm7429_avd_fops = {
	.owner		= THIS_MODULE,
	.mmap		= bcm7429_avd_mmap,
	.unlocked_ioctl	= bcm7429_avd_ioctl,
};

static int bcm7429_avd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *mem_np;
	struct resource mem_res;
	struct bcm7429_avd_mem_dev *adev;
	int ret;

	mem_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!mem_np)
		return dev_err_probe(dev, -ENODEV, "missing memory-region phandle\n");

	ret = of_address_to_resource(mem_np, 0, &mem_res);
	of_node_put(mem_np);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse memory-region\n");

#ifdef CONFIG_MIPS
	if (mem_res.start + resource_size(&mem_res) > 0x20000000ULL)
		return dev_err_probe(dev, -EINVAL,
				     "avd_mem must reside within KSEG0 (<512MB)\n");
#endif

	adev = devm_kzalloc(dev, sizeof(*adev), GFP_KERNEL);
	if (!adev)
		return -ENOMEM;

	adev->dev = dev;
	adev->phys_base = mem_res.start;
	adev->size = resource_size(&mem_res);
	adev->mdev.minor = MISC_DYNAMIC_MINOR;
	adev->mdev.name = "bcm7429-avd";
	adev->mdev.fops = &bcm7429_avd_fops;
	adev->mdev.parent = dev;

	ret = misc_register(&adev->mdev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register misc device\n");

	g_avd_dev = adev;
	platform_set_drvdata(pdev, adev);
	dev_info(dev, "BCM7429 AVD0 memory: /dev/%s PA=0x%08llx size=%llu MB (cached/uncached mmap + L1/L2 cache sync)\n",
		 adev->mdev.name,
		 (unsigned long long)adev->phys_base,
		 (unsigned long long)(adev->size >> 20));
	return 0;
}

static void bcm7429_avd_remove(struct platform_device *pdev)
{
	struct bcm7429_avd_mem_dev *adev = platform_get_drvdata(pdev);

	if (adev) {
		g_avd_dev = NULL;
		misc_deregister(&adev->mdev);
	}
}

static const struct of_device_id bcm7429_avd_of_match[] = {
	{ .compatible = "brcm,bcm7429-avd-mem" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcm7429_avd_of_match);

static struct platform_driver bcm7429_avd_driver = {
	.probe		= bcm7429_avd_probe,
	.remove		= bcm7429_avd_remove,
	.driver		= {
		.name		= "bcm7429-avd-mem",
		.of_match_table	= bcm7429_avd_of_match,
	},
};
module_platform_driver(bcm7429_avd_driver);

MODULE_DESCRIPTION("Broadcom BCM7429 AVD0/SVD0 Cached Reserved Memory & Cache-Sync Driver");
MODULE_LICENSE("GPL");
