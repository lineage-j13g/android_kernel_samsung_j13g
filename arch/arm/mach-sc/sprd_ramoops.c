/*
 * j13g / scx35 (DT boot) RAM oops & console buffer for UART-less debugging.
 *
 * android-3.18's ramoops has no device-tree binding, so register the
 * "ramoops" platform device from machine code.  The region is only
 * memblock_reserve()d: persistent_ram then vmap()s the pages itself.
 * Do NOT memblock_remove() it: ARM maps lowmem with 2MB PMD pairs, and a
 * hole that is not 2MB aligned makes map_lowmem() hit BUG() in
 * early_pte_alloc() (found by booting this kernel in QEMU -M j13g).
 *
 * Default placement: inside the hole the stock j13g DTS leaves between the
 * framebuffer carve-out (0x9effc000 + 0x465000 = 0x9f461000) and the ION
 * carve-out (0x9f5fc000).  The Spreadtrum BSP put its own ram_console just
 * below ION too.  Override with CONFIG_SPRD_RAMOOPS_BASE/_SIZE.
 *
 * After a crash: reboot (warm) into a recovery and read
 *   /sys/fs/pstore/console-ramoops   (previous boot's kernel log)
 *   /sys/fs/pstore/dmesg-ramoops-N   (oops/panic dumps)
 */
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/memblock.h>
#include <linux/platform_device.h>
#include <linux/pstore_ram.h>

static struct ramoops_platform_data sprd_ramoops_data = {
	.mem_size	= CONFIG_SPRD_RAMOOPS_SIZE,
	.mem_address	= CONFIG_SPRD_RAMOOPS_BASE,
	.mem_type	= 0,
	.record_size	= CONFIG_SPRD_RAMOOPS_SIZE / 4,
	.console_size	= CONFIG_SPRD_RAMOOPS_SIZE / 2,
	.ftrace_size	= 0,
	.pmsg_size	= CONFIG_SPRD_RAMOOPS_SIZE / 8,
	.dump_oops	= 1,
};

static struct platform_device sprd_ramoops_dev = {
	.name	= "ramoops",
	.id	= -1,
	.dev	= {
		.platform_data = &sprd_ramoops_data,
	},
};

static bool sprd_ramoops_ok __initdata;

void __init sprd_ramoops_reserve(void)
{
	phys_addr_t base = CONFIG_SPRD_RAMOOPS_BASE;
	phys_addr_t size = CONFIG_SPRD_RAMOOPS_SIZE;

	if (!memblock_is_region_memory(base, size)) {
		pr_err("ramoops: 0x%08llx+0x%llx is not RAM, disabled\n",
		       (unsigned long long)base, (unsigned long long)size);
		return;
	}
	if (memblock_is_region_reserved(base, size)) {
		pr_err("ramoops: 0x%08llx+0x%llx overlaps a reservation, disabled\n",
		       (unsigned long long)base, (unsigned long long)size);
		return;
	}
	memblock_reserve(base, size);
	sprd_ramoops_ok = true;
}

void __init sprd_ramoops_register(void)
{
	if (!sprd_ramoops_ok)
		return;
	if (platform_device_register(&sprd_ramoops_dev))
		pr_err("ramoops: platform_device_register failed\n");
}
