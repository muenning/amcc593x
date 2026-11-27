// SPDX-License-Identifier: GPL-2.0
/*
 * amcc593x - Driver for AMCC S5933-S5935 PCI matchmaker chip.
 *
 * Copyright (c) 1998-2026 Konstantin Münning <konstantin@muenning.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
 *
 * Additional vendor/device IDs are added after driver is loaded with:
 *   echo "vendor device subvendor subdevice class class_mask driver_data" > /sys/bus/pci/drivers/amcc593x/new_id
 *   (see Documentation/PCI/pci.txt)
 *
 * Based on my generic driver written in Pascal. Implementation ideas
 * were taken from different Linux kernel source drivers.
 *
 * NOTES:
 *  - AMCC chip is quite buggy. Special care mus be taken to not freeze
 *    the bus/the system. BusMaster (DMA) transfers must be stopped
 *    on the initiator side (local bus reset with AMCC_IO_Reset or whatever)
 *    before the DMA is diabled via control register (IOCTLs AMCC_IO_ReadFIFO
 *    or AMCC_IO_WriteFIFO). Same before using AMCC_IO_WriteFifoSetup or
 *    AMCC_IO_ReadFifoGetAddr as they disable DMA before programming
 *    registers.
 *  - Device nodes are /dev/amcc/N with N the device number in probing order.
 *
 * FIXME:
 *  - different FIXMEs in the source
 *
 * TODO:
 *  - check which functions/data need/need not to be static
 *  - introduce locks if/where needed
 *  - export interrupt callback for future stuff (see rtc.c)
 *  - submit for inclusion in official kernel?
 *
 * CHANGELOG
 *  - 20060208 V1.0
 *  - 20080101 V1.1
 *    - Replace pci_module_init with pci_register_driver
 *    - Replace SA_SHIRQ with IRQF_SHARED
 *  - 20080809 V1.2
 *    - rtc and wtc flags are reset on query
 *    - improve rtc and wtc flags by counting them and reporting the
 *      status separately for each query and modifying only own data.
 *      by this it should work in multithreaded environments if only
 *      one thread is using one file handle.
 *    - same device can be opened several times and memory can be allocated
 *      for each associated file including auto-init between file handles.
 *      this is a quick and compatible workaround to have more than 4MB buffer
 *  - 20090819 V1.3
 *    - fixes for 2.6.27
 *    - fixes for 2.6.30 (compatible?!)
 *  - 20111129 V1.4
 *    - fixes for 3.1 (compatible?!)
 *  - 20130920 V1.5
 *    - fixes for 3.10 (compatible?!)
 *  - 20160718 V1.6
 *    - fixes for 4.4 (compatible?!)
 *  - 20180914 V1.7
 *    - fixes of included headers for compilation
 *  - 20230329 V1.8
 *    - changed major from 246 to 123 (in range for local/experimental use)
 *  - 20231223 V1.9
 *    - replaced obsolete pci_alloc_consistent/pci_free_consistent with
 *      dma_alloc_coherent/dma_free_coherent
 *  - 20241009 V1.10
 *    -replaced MAX_ORDER-1 with MAX_ORDER. For kernels > 6.4.
 *     Alternatively old MAX_ORDER cound be replaced by NR_PAGE_ORDERS.
 *     See https://lwn.net/Articles/956321/
 *  - 20250220 V1.11
 *    - adapted to kernel 6.12 : no_llseek -> noop_llseek
 *  - 20260521 V1.12
 *    - first try to allow 32 bit userspace on 64 bit systems
 *    - modernization and adaptation to kernel design rules
 *  - 20261124 V1.13
 *    - completed to allow 32 bit userspace on 64 bit systems
 *    - some cleanup and re-sorting
 */

// including only what is srictly required
//#include <linux/device.h>
#include <linux/cdev.h>
//#include <linux/dma-mapping.h>
//#include <linux/errno.h>
//#include <linux/interrupt.h>
//#include <linux/kdev_t.h>
//#include <linux/kernel.h>
//#include <linux/module.h>
#include <linux/pci.h>
#include <linux/poll.h>
//#include <linux/sched/signal.h>

#include "amcc593x.h"

/* defines */
#define VERSION		"1.13"
#define DEV_NAME	"amcc"
#define MAX_CARDS	8
#define MAX_ADDR	5

/* insmod args */
unsigned int verbose = 1;
module_param(verbose, int, 0644);
MODULE_PARM_DESC(verbose, "verbose messages");

MODULE_DESCRIPTION("amcc593x - driver module for AMCC S5933-S5935 PCI matchmaker chip");
MODULE_AUTHOR("Konstantin Münning");
MODULE_LICENSE("GPL");

/* types */
struct amcc_card {
	unsigned char used;
	unsigned char idx;
	char name[16];
	struct pci_dev *pdev;
	struct device *cdev; // sysfs
	unsigned int opencount;    // remove?

	unsigned long base_addr[MAX_ADDR];
	unsigned int base_addr_len[MAX_ADDR];
	unsigned int base_addr_type[MAX_ADDR];

	wait_queue_head_t wait_queue;
	struct fasync_struct *async_queue;

	u8 irqflags;
	unsigned int irq_count;   // interrupt counter
	int rtc;   // read terminal count indicator
	int wtc;   // write terminal count indicator
	struct amcc_dma_data rcurdma;      // current read dma settings
	struct amcc_dma_data wcurdma;      // current read dma settings
	// DMA next address for autoinit
	struct amcc_dma_data raidma;      // to validate autoinit
	struct amcc_dma_data waidma;      // to validate autoinit
};

struct amcc_fh {        //file operations
	struct amcc_card *card;
	struct amcc_dma_data dma;
	void *dma_buf;  // pointer in kernel space
	dma_addr_t dma_handle;

	// interrupt counter for read query, leave to 0 on file open so
	// first query delivers actual status if any interrupts occured
	unsigned int irq_count;
	// last values to determine flags
	int rtc;   // read terminal count indicator
	int wtc;   // write terminal count indicator
};

// static vars
static dev_t amcc_devt;
static struct cdev amcc_cdev;
static struct amcc_card cards[MAX_CARDS];       // card data

// helper functions for device access
static void write8(struct amcc_card *card, u8 res_idx, unsigned int offset, u8 data)
{
	unsigned long addr;

	if ((!card) ||
	    (res_idx >= MAX_ADDR) ||
	    (offset+1 > card->base_addr_len[res_idx]))
		return;
	addr = card->base_addr[res_idx]+offset;
	if (card->base_addr_type[res_idx]) {
		outb(data, addr);
	} else {
		writeb(data, (void *)addr);
	};
};

static void write16(struct amcc_card *card, u8 res_idx, unsigned int offset, u16 data)
{
	unsigned long addr;

	if ((!card) ||
	    (res_idx >= MAX_ADDR) ||
	    (offset+2 > card->base_addr_len[res_idx]))
		return;
	addr = card->base_addr[res_idx]+offset;
	if (card->base_addr_type[res_idx]) {
		outw(data, addr);
	} else {
		writew(data, (void *)addr);
	};
};

static void write32(struct amcc_card *card, u8 res_idx, unsigned int offset, u32 data)
{
	unsigned long addr;

	if ((!card) ||
	    (res_idx >= MAX_ADDR) ||
	    (offset+4 > card->base_addr_len[res_idx]))
		return;
	addr = card->base_addr[res_idx]+offset;
	if (card->base_addr_type[res_idx]) {
		outl(data, addr);
	} else {
		writel(data, (void *)addr);
	};
};

static u8 read8(struct amcc_card *card, u8 res_idx, unsigned int offset)
{
	unsigned long addr;

	if ((!card) ||
	    (res_idx >= MAX_ADDR) ||
	    (offset+1 > card->base_addr_len[res_idx]))
		return 0;
	addr = card->base_addr[res_idx]+offset;
	if (card->base_addr_type[res_idx]) {
		return inb(addr);
	} else {
		return readb((void *)addr);
	};
};

static u16 read16(struct amcc_card *card, u8 res_idx, unsigned int offset)
{
	unsigned long addr;

	if ((!card) ||
	    (res_idx >= MAX_ADDR) ||
	    (offset+2 > card->base_addr_len[res_idx]))
		return 0;
	addr = card->base_addr[res_idx]+offset;
	if (card->base_addr_type[res_idx]) {
		return inw(addr);
	} else {
		return readw((void *)addr);
	};
};

static u32 read32(struct amcc_card *card, u8 res_idx, unsigned int offset)
{
	unsigned long addr;

	if ((!card) ||
	    (res_idx >= MAX_ADDR) ||
	    (offset+4 > card->base_addr_len[res_idx]))
		return 0;
	addr = card->base_addr[res_idx]+offset;
	if (card->base_addr_type[res_idx]) {
		return inl(addr);
	} else {
		return readl((void *)addr);
	};
};

// get userdata in temp buffer, execute ioctl, return userdata, release buffer
// so *func=userdata_ioctl can directly access the data through *arg
int userdata_ioctl_helper(struct file *file,
		unsigned int cmd, unsigned long arg,
		__typeof__(userdata_ioctl) *func)
{
	char    sbuf[128];      // small buffer to avoid kmalloc
	void    *mbuf = NULL;
	void    *parg = NULL;
	int     err  = -EINVAL;

	/*  Copy arguments into temp kernel buffer  */
	switch (_IOC_DIR(cmd)) {
	case _IOC_NONE:
		parg = NULL;
		break;
	case _IOC_READ:
	case _IOC_WRITE:
	case (_IOC_WRITE|_IOC_READ):
		if (_IOC_SIZE(cmd) <= sizeof(sbuf)) {
			parg = sbuf;
		} else {
			/* too big to allocate from stack */
			mbuf = kmalloc(_IOC_SIZE(cmd), GFP_KERNEL);
			if (!mbuf)
				return -ENOMEM;
			parg = mbuf;
		};

		err = -EFAULT;
		if (_IOC_DIR(cmd)&_IOC_WRITE)
			if (copy_from_user(parg, (void __user *)arg, _IOC_SIZE(cmd)))
				goto out;
		break;
	};

	/* call driver */
	err = func(/*inode,*/file, cmd, parg);
	if (err < 0)
		goto out;

	/*  Copy results into user buffer  */
	if (_IOC_DIR(cmd)&(_IOC_WRITE|_IOC_READ))
		if (copy_to_user((void __user *)arg, parg, _IOC_SIZE(cmd)))
			err = -EFAULT;
out:
	kfree(mbuf);	// kfree(NULL) is safe, no check is required
	return err;
};

// called by userdata_ioctl_helper so *arg is already a kernel pointer
int userdata_ioctl(struct file *file,
		   unsigned int cmd, void *arg)
{
	struct amcc_fh *fh = file->private_data;
	if (!fh)
		return -ENODEV;

	struct amcc_card *card = fh->card;
	if ((!card) || (!card->used))
		return -ENODEV;

//dev_info(&card->pdev->dev, "%s: IOCTL %X\n",card->name,cmd);
	switch (cmd) {
	case AMCC_IO_GetStatus: {
		struct amcc_status *status = arg;

		status->irq_count = card->irq_count;
		status->irq_flags = card->irqflags;
		status->rtc = (fh->rtc != card->rtc);
		if (status->rtc)
			fh->rtc = card->rtc;	// here it's OK to miss an additional rtc as the flag is already set
		status->wtc = (fh->wtc != card->wtc);
		if (status->wtc)
			fh->wtc = card->wtc;	// here it's OK to miss an additional wtc as the flag is already set
		break;
	};
	case AMCC_IO_GetRegister: {
		struct amcc_register *reg = arg;
// checked in read32 if (reg->index>AMCC_OP_REG_MCSR) return -EINVAL;
		reg->value = read32(card, 0, reg->index);
		break;
	};
	case AMCC_IO_SetRegister: {
		struct amcc_register *reg = arg;
// checked in write32  if (reg->index>AMCC_OP_REG_MCSR) return -EINVAL;
		write32(card, 0, reg->index, reg->value);
		break;
	};
	case AMCC_IO_Read8: {
		struct amcc_register *reg = arg;

		if (reg->base > MAX_ADDR)
			return -EINVAL;
		reg->value = read8(card, reg->base, reg->index);
//dev_info(&card->pdev->dev, "%s: AMCC_IO_Read8 base %d offset %X=%2X\n",card->name,reg->base,reg->index,reg->value);
		break;
	};
	case AMCC_IO_ReadFifoSetup: {
		struct amcc_dma *dma = arg;

		if ((!dma->cnt) ||
		    (dma->addr          > fh->dma.size) ||
		    (dma->cnt           > fh->dma.size) ||
		    (dma->addr+dma->cnt > fh->dma.size))
			return -EINVAL;
		//FIFO disable
		write8(card, 0, AMCC_OP_REG_MCSR+1,
		 read8(card, 0, AMCC_OP_REG_MCSR+1)&~0x70);
		//FIFO reset
		write8(card, 0, AMCC_OP_REG_MCSR+3,
		 read8(card, 0, AMCC_OP_REG_MCSR+3)|0x02);
		//management und priority
		if (dma->manag)
			write8(card, 0, AMCC_OP_REG_MCSR+1,
			 read8(card, 0, AMCC_OP_REG_MCSR+1)|0x20);
		if (dma->prio)
			write8(card, 0, AMCC_OP_REG_MCSR+1,
			 read8(card, 0, AMCC_OP_REG_MCSR+1)|0x10);
		//address and count
		card->rcurdma = fh->dma;
		card->rcurdma.virt_addr += dma->addr;
		card->rcurdma.bus_addr += dma->addr;
		card->rcurdma.size = dma->cnt;
		fh->rtc = card->rtc;
//                write32(card, 0, AMCC_OP_REG_MRAR,fh->dma.bus_addr+dma->addr);
		write32(card, 0, AMCC_OP_REG_MRAR, card->rcurdma.bus_addr);
		write32(card, 0, AMCC_OP_REG_MRTC, card->rcurdma.size);
		break;
	};
	case AMCC_IO_WriteFifoSetup: {
		struct amcc_dma *dma = arg;

		if ((!dma->cnt) ||
		    (dma->addr          > fh->dma.size) ||
		    (dma->cnt           > fh->dma.size) ||
		    (dma->addr+dma->cnt > fh->dma.size))
			return -EINVAL;
		//FIFO disable
		write8(card, 0, AMCC_OP_REG_MCSR+1,
		 read8(card, 0, AMCC_OP_REG_MCSR+1)&~0x07);
		//FIFO reset
		write8(card, 0, AMCC_OP_REG_MCSR+3,
		 read8(card, 0, AMCC_OP_REG_MCSR+3)|0x04);
		//management und priority
		if (dma->manag)
			write8(card, 0, AMCC_OP_REG_MCSR+1,
			 read8(card, 0, AMCC_OP_REG_MCSR+1)|0x02);
		if (dma->prio)
			write8(card, 0, AMCC_OP_REG_MCSR+1,
			 read8(card, 0, AMCC_OP_REG_MCSR+1)|0x01);
		//address and count
		card->wcurdma = fh->dma;
		card->wcurdma.virt_addr += dma->addr;
		card->wcurdma.bus_addr += dma->addr;
		card->wcurdma.size = dma->cnt;
		fh->wtc = card->wtc;
		write32(card, 0, AMCC_OP_REG_MWAR, card->wcurdma.bus_addr);
		write32(card, 0, AMCC_OP_REG_MWTC, card->wcurdma.size);
		break;
	};
	case AMCC_IO_ReadAutoInit: {
		struct amcc_dma *dma = arg;
//		if (verbose)
//			dev_info(&card->pdev->dev, "%s: ReadAutoInit to %u, %u\n",card->name,dma->addr,dma->cnt);
		//check for valid AutoInit values
		if ((dma->addr          > fh->dma.size) ||
		    (dma->cnt           > fh->dma.size) ||
		    (dma->addr+dma->cnt > fh->dma.size))
			return -EINVAL;
		card->raidma = fh->dma;
		card->raidma.virt_addr += dma->addr;
		card->raidma.bus_addr += dma->addr;
		card->raidma.size = dma->cnt;
		break;
	};
	case AMCC_IO_WriteAutoInit: {
		struct amcc_dma *dma = arg;
//		if (verbose)
//			dev_info(&card->pdev->dev, "%s: WriteAutoInit to %u, %u\n",card->name,dma->addr,dma->cnt);
		//check for valid AutoInit values
		if ((dma->addr          > fh->dma.size) ||
		    (dma->cnt           > fh->dma.size) ||
		    (dma->addr+dma->cnt > fh->dma.size))
			return -EINVAL;
		card->waidma = fh->dma;
		card->waidma.virt_addr += dma->addr;
		card->waidma.bus_addr += dma->addr;
		card->waidma.size = dma->cnt;
		break;
	};
	case AMCC_IO_Write8: {
		struct amcc_register *reg = arg;
//dev_info(&card->pdev->dev, "%s: AMCC_IO_Write8 base %d offset %X=%2X\n",card->name,reg->base,reg->index,reg->value);
		if (reg->base > MAX_ADDR)
			return -EINVAL;
		write8(card, reg->base, reg->index, reg->value);
		break;
	};
	case AMCC_IO_Read16: {
		struct amcc_register *reg = arg;

		if (reg->base > MAX_ADDR)
			return -EINVAL;
		reg->value = read16(card, reg->base, reg->index);
		break;
	};
	case AMCC_IO_Write16: {
		struct amcc_register *reg = arg;

		if (reg->base > MAX_ADDR)
			return -EINVAL;
		write16(card, reg->base, reg->index, reg->value);
		break;
	};
	case AMCC_IO_Read32: {
		struct amcc_register *reg = arg;

		if (reg->base > MAX_ADDR)
			return -EINVAL;
		reg->value = read32(card, reg->base, reg->index);
		break;
	};
	case AMCC_IO_Write32: {
		struct amcc_register *reg = arg;

		if (reg->base > MAX_ADDR)
			return -EINVAL;
		write32(card, reg->base, reg->index, reg->value);
		break;
	};
	case AMCC_IO_GetDMAData: {
/*
		struct amcc_dma_data *dma = (struct amcc_dma_data *)arg;
		if (copy_to_user(dma, &fh->dma, sizeof(*dma)))
			return -EFAULT;
*/
		struct amcc_dma_data *dma=arg;
		*dma=fh->dma;
		break;
	};
	default:
		dev_warn(&fh->card->pdev->dev, "%s: Unknown IOCTL %X (%X)\n", card->name, cmd, (unsigned int)AMCC_IO_GetDMAData);
		return -ENOIOCTLCMD;
	};
	return 0;
};

// allocate DMA buffer data
// FIXME: allocate array of pages to allow bigger dma areas
void alloc_dma(struct file *file, unsigned int size)
{
	struct amcc_fh *fh = file->private_data;

	if (verbose)
//		printk(KERN_INFO "%s: dealloc %u, alloc %u, order=%u/%u\n", fh->card->name, fh->dma.size, size, get_order(size), NR_PAGE_ORDERS);
		dev_info(&fh->card->pdev->dev, "%s: dealloc %u, alloc %u, order=%u/%u\n", fh->card->name, fh->dma.size, size, get_order(size), NR_PAGE_ORDERS);

//        if (size>AMCC_MAX_DMA_BUF_SIZE) {
	// get_order(0) returns 20 which makes it impossible to free memory...
	if (size && (get_order(size) > NR_PAGE_ORDERS)) {
		dev_warn(&fh->card->pdev->dev, "%s: requested DMA of %u bytes too big, order=%u>%u\n", fh->card->name, size, get_order(size), NR_PAGE_ORDERS);
		return;
	};
	// realloc only if different amount of pages needed
	if (((size+PAGE_SIZE-1)&PAGE_MASK) == ((fh->dma.size+PAGE_SIZE-1)&PAGE_MASK)) {
		fh->dma.size = size;
		return;
	};
	if (fh->dma.size) {
//              pci_free_consistent(fh->card->pdev,
//			(fh->dma.size+PAGE_SIZE-1)&PAGE_MASK,
//			fh->dma_buf, fh->dma_handle);
		dma_free_coherent(&fh->card->pdev->dev,
			(fh->dma.size+PAGE_SIZE-1)&PAGE_MASK,
			fh->dma_buf, fh->dma_handle);
//		kfree(fh->dma_buf);
		memset(&fh->dma, 0, sizeof(fh->dma));
	};
	if (!size)
		return;
	// alloc full pages
//	fh->dma_buf = kmalloc((size+PAGE_SIZE-1)&PAGE_MASK,GFP_KERNEL);
//	fh->dma_buf = kmalloc((size+PAGE_SIZE-1)&PAGE_MASK,GFP_DMA|__GFP_WAIT|__GFP_REPEAT);
	fh->dma_buf = dma_alloc_coherent(&fh->card->pdev->dev,
		(size+PAGE_SIZE-1)&PAGE_MASK,
		&fh->dma_handle, GFP_ATOMIC);
//	fh->dma_buf = pci_alloc_consistent(fh->card->pdev,
//		(size+PAGE_SIZE-1)&PAGE_MASK,
//		&fh->dma_handle);
	if (!fh->dma_buf) {
		dev_warn(&fh->card->pdev->dev, "%s: DMA allocation of %u bytes failed\n", fh->card->name, size);
		return;
	};
//	fh->dma.bus_addr = virt_to_bus(fh->dma_buf);
	fh->dma.bus_addr = virt_to_phys(fh->dma_buf);
	fh->dma.size = size;
};

static long amcc_unlocked_ioctl(struct file *file,
				unsigned int cmd, unsigned long arg)
{
	struct amcc_fh *fh = file->private_data;
	struct amcc_card *card;

	if (!fh)
		return -ENODEV;
	card = fh->card;
	if ((!card) || (!card->used))
		return -ENODEV;

//	if (verbose)
//		dev_info(&card->pdev->dev, "%s: IOCTL %X, arg=%lu\n",card->name,cmd,arg);

	switch (cmd) {
	case AMCC_IO_Reset:
		if (arg) {
			write8(card, 0, AMCC_OP_REG_MCSR+3,
			 read8(card, 0, AMCC_OP_REG_MCSR+3)|1);
		} else {
			write8(card, 0, AMCC_OP_REG_MCSR+3,
			 read8(card, 0, AMCC_OP_REG_MCSR+3)&~1);
		};
		break;
	case AMCC_IO_GetResetOld:
	case AMCC_IO_GetReset:
		put_user(read8(card, 0, AMCC_OP_REG_MCSR+3)&0x01,
			(__u8 __user *)arg);
//		u8 *status = arg;
//		*status = read8(card, 0, AMCC_OP_REG_MCSR+3)&0x01;
		break;
	case AMCC_IO_ReadFIFO:
		if (arg) {
			write8(card, 0, AMCC_OP_REG_MCSR+1,
			 read8(card, 0, AMCC_OP_REG_MCSR+1)|(1<<6));
		} else {
			write8(card, 0, AMCC_OP_REG_MCSR+1,
			 read8(card, 0, AMCC_OP_REG_MCSR+1)&~(1<<6));
		};
		break;
	case AMCC_IO_WriteFIFO:
		if (arg) {
			write8(card, 0, AMCC_OP_REG_MCSR+1,
			 read8(card, 0, AMCC_OP_REG_MCSR+1)|(1<<2));
		} else {
			write8(card, 0, AMCC_OP_REG_MCSR+1,
			 read8(card, 0, AMCC_OP_REG_MCSR+1)&~(1<<2));
		};
		break;
	case AMCC_IO_ReadFifoGetAddr:
		put_user(card->rcurdma.virt_addr+
			read32(card, 0, AMCC_OP_REG_MRAR)-card->rcurdma.bus_addr,
			(dma_addr_t __user *)arg);
//		dma_addr_t __user *addr = arg;
//		*addr = card->rcurdma.virt_addr+
//			read32(card, 0, AMCC_OP_REG_MRAR)-card->rcurdma.bus_addr;
		break;
	case AMCC_IO_WriteFifoGetAddr:
		put_user(card->wcurdma.virt_addr+
			read32(card, 0, AMCC_OP_REG_MWAR)-card->wcurdma.bus_addr,
			(dma_addr_t __user *)arg);
//		dma_addr_t __user *addr = arg;
//		*addr = card->wcurdma.virt_addr+
//			read32(card, 0, AMCC_OP_REG_MWAR)-card->wcurdma.bus_addr;
		break;
	case AMCC_IO_EOI:
		write8(card, 0, AMCC_OP_REG_INTCSR+2,
		 read8(card, 0, AMCC_OP_REG_INTCSR+2));
		break;
	case AMCC_IO_SetDMABufferSize:
		alloc_dma(file, arg);
//		if (verbose)
//			dev_info(&card->pdev->dev, "%s: SetDMABufferSize to %u, result %u\n",card->name,(unsigned int)arg,fh->dma.size);
		if (fh->dma.size != arg)
			return -ENOMEM;
		break;
	case AMCC_IO_GetDMABufferSize:
		put_user(fh->dma.size,
			(__u32 __user *)arg);
//		__u32 __user *size = arg;
//		if (verbose)
//			dev_info(&card->pdev->dev, "%s: GetDMABufferSize = %u\n",card->name,fh->dma.size);
//		*size = fh->dma.size;
		break;
	default:
		return userdata_ioctl_helper(file, cmd, arg, userdata_ioctl);
	};
	return 0;
};

// for 32 bit userspace on 64 bit host
#ifdef CONFIG_COMPAT
struct compat_amcc_dma_data {
	compat_uptr_t virt_addr; //userspace address
	__u32 bus_addr;  //bus address
	__u32 size;
};

#define COMPAT_AMCC_IO_ReadFifoGetAddr _IOR(AMCC_IOC_MAGIC, 0x16, compat_uptr_t)
#define COMPAT_AMCC_IO_WriteFifoGetAddr _IOR(AMCC_IOC_MAGIC, 0x18, compat_uptr_t)
#define COMPAT_AMCC_IO_GetDMAData      _IOR(AMCC_IOC_MAGIC, 0x62, struct compat_amcc_dma_data)

static long amcc_compat_ioctl(struct file *file,
			      unsigned int cmd, unsigned long arg)
{
	struct amcc_fh *fh = file->private_data;

	if (!fh)
		return -ENODEV;

	struct amcc_card *card = fh->card;
	if ((!card) || (!card->used))
		return -ENODEV;

//	if (verbose)
//		dev_info(&card->pdev->dev, "%s: IOCTL %X, arg=%lu\n",card->name,cmd,arg);
//		dev_info(&fh->card->pdev->dev, "Compat IOCTL %u\n", cmd);

//	compat_uptr_t *addr = compat_ptr(arg);
	void __user *argp = (void __user *)arg;
	switch (cmd) {
	case COMPAT_AMCC_IO_ReadFifoGetAddr:
		put_user(ptr_to_compat((void *)card->rcurdma.virt_addr+
			read32(card, 0, AMCC_OP_REG_MRAR)-card->rcurdma.bus_addr),
			(compat_uptr_t *)argp);
		break;
	case COMPAT_AMCC_IO_WriteFifoGetAddr:
		put_user(ptr_to_compat((void *)card->wcurdma.virt_addr+
			read32(card, 0, AMCC_OP_REG_MWAR)-card->wcurdma.bus_addr),
			(compat_uptr_t *)argp);
		break;
	case COMPAT_AMCC_IO_GetDMAData: {
		struct compat_amcc_dma_data dma;
		memset(&dma, 0, sizeof(dma));
//		if (copy_from_user(&dma, argp, sizeof(dma)))
//			return -EFAULT;

		dma.virt_addr=ptr_to_compat((void *)fh->dma.virt_addr);
		dma.bus_addr=fh->dma.bus_addr;
		dma.size=fh->dma.size;

		if (copy_to_user(argp, &dma, sizeof(dma)))
			return -EFAULT;
		break;
	};
	default:
		return amcc_unlocked_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
	};
	return 0;

//	dev_info(&fh->card->pdev->dev, "Compat IOCTL %u\n", cmd);
}
#endif

static ssize_t amcc_read(struct file *file, char __user *data,
			 size_t count, loff_t *ppos)
{
	struct amcc_fh *fh = file->private_data;
	struct amcc_card *card;
	DECLARE_WAITQUEUE(wait, current);
	unsigned int irq_count;   // cache
	unsigned int elapsed_irq;
	ssize_t retval;

	if (!fh)
		return -ENODEV;
	card = fh->card;
	if ((!card) || (!card->used))
		return -ENODEV;

	add_wait_queue(&card->wait_queue, &wait);

	do {    // from rtc.c
		__set_current_state(TASK_INTERRUPTIBLE);

		// must come first to avoid the following
		irq_count = card->irq_count;
		if (fh->irq_count != irq_count)
			break;

		if (file->f_flags&O_NONBLOCK) {
			retval = -EAGAIN;
			goto out;
		};
		if (signal_pending(current)) {
			retval = -ERESTARTSYS;
			goto out;
		};
		schedule();
	} while (1);

	elapsed_irq = irq_count-fh->irq_count;
	if (fh->irq_count > irq_count)
		elapsed_irq = -elapsed_irq;	// irq_count overflow
	fh->irq_count = irq_count;
	retval = snprintf(data, count, "%d\t%d\t%X\t%d\t%d\n",
		elapsed_irq, fh->irq_count, card->irqflags, card->rtc, card->wtc);

out:
	__set_current_state(TASK_RUNNING);
	remove_wait_queue(&card->wait_queue, &wait);

	return retval;
};

/*
static void vm_open(struct vm_area_struct *vma)
{
	if (verbose)
		dev_info(&card->pdev->dev, "vm_open %08lX-%08lX\n",vma->vm_start,vma->vm_end);
};

static void vm_close(struct vm_area_struct *vma)
{
	if (verbose) dev_info(&card->pdev->dev, "vm_close\n");
	if (verbose) dev_info(&card->pdev->dev, "vma: %08lX-%08lX, flags %lX, pgoff %lX, file %p\n",
	 vma->vm_start,vma->vm_end,vma->vm_flags,vma->vm_pgoff,vma->vm_file);
};

static struct page* vm_nopage(struct vm_area_struct *vma,unsigned long vaddr,int *type)
{
	struct page *page;

	if (verbose) dev_info(&card->pdev->dev, "vm_nopage: fault @ %08lX [vma %08lX-%08lX]\n",
		vaddr,vma->vm_start,vma->vm_end);
	if (vaddr>vma->vm_end) return NOPAGE_SIGBUS;
	page=alloc_page(GFP_USER);
	if (!page) return NOPAGE_OOM;
	clear_user_page(page_address(page),vaddr,page);
	if (type) *type=VM_FAULT_MINOR;
	return page;
};

static struct vm_operations_struct vm_ops =
{
	.open     = vm_open,
	.close    = vm_close,
	.nopage   = vm_nopage,
};
*/

static int amcc_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct amcc_fh *fh = file->private_data;
	if (!fh)
		return -ENODEV;

	struct amcc_card *card = fh->card;
	if ((!card) || (!card->used))
		return -ENODEV;

//	if (verbose)
//		dev_info(&card->pdev->dev, "%s: mmap on file %p\n",card->name,file);
//	if (verbose)
//		dev_info(&card->pdev->dev, "vma: %08lX-%08lX, flags %lX, pgoff %lX, file %p\n",
//			 vma->vm_start,vma->vm_end,vma->vm_flags,vma->vm_pgoff,vma->vm_file);

	/* Validate mapping request matches allocated DMA buffer */
	unsigned long vsize = vma->vm_end - vma->vm_start;
	if (fh->dma.size > vsize) {
		dev_err(&card->pdev->dev, "%s: mmap size mismatch: requested %u larger than allocated %lu\n",
			card->name, fh->dma.size, vsize);
		return -EINVAL;
	};

	/* Ensure the kernel buffer is actually allocated */
	if (!fh->dma_buf || !fh->dma_handle) {
		dev_err(&card->pdev->dev, "%s: DMA buffer not allocated for mmap\n", card->name);
		return -ENODEV;
	};

	if ((!fh->dma.size) || (!fh->dma.bus_addr))
		return -EAGAIN;

/*
	if (remap_pfn_range(vma,
		vma->vm_start,
		fh->dma.bus_addr>>PAGE_SHIFT,
		((fh->dma.size+PAGE_SIZE-1)&PAGE_MASK),  //vma->vm_end-vma->vm_start,
		vma->vm_page_prot))
		return -EAGAIN;
*/

	/*
	 * Modern IOMMU-safe mapping (handles Intel VT-d / AMD-Vi correctly).
	 * Replaces deprecated remap_pfn_range() which bypasses IOMMU page tables.
	 */
	int result = dma_mmap_coherent(&card->pdev->dev,
			vma, fh->dma_buf, fh->dma_handle, fh->dma.size);
	if (result) {
		dev_err(&card->pdev->dev, "%s: ailed to map DMA buffer for userspace: %d\n", card->name, result);
//		return -EIO;
		return result;
	};

	/* Prevent CPU cache coherency issues with DMA transfers */
	vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);

	/* Lock VMA flags after mapping to prevent unsafe modifications */
	vm_flags_mod(vma, VM_DONTEXPAND | VM_DONTDUMP, 0);

	fh->dma.virt_addr = vma->vm_start;
// test	vma->vm_start = NULL;

//	if (verbose)
//		dev_info(&card->pdev->dev, "dma: %08X@%p, size %u\n",
//			 fh->dma.bus_addr,(void *)fh->dma.virt_addr,fh->dma.size);
	return 0;
};

static unsigned int amcc_poll(struct file *file, poll_table *wait)
{
	struct amcc_fh *fh = file->private_data;
	struct amcc_card *card;
	unsigned int irq_count;

	if (!fh)
		return -ENODEV;
	card = fh->card;
	if ((!card) || (!card->used))
		return -ENODEV;

	if (verbose)
		dev_info(&card->pdev->dev, "%s: poll\n", card->name);

	irq_count = card->irq_count;
	poll_wait(file, &card->wait_queue, wait);
	if (irq_count != card->irq_count)
		return POLLIN|POLLRDNORM;
	return 0;
};

static int amcc_fasync(int fd, struct file *file, int on)
{
	struct amcc_fh *fh = file->private_data;
	struct amcc_card *card;

	if (!fh)
		return -ENODEV;
	card = fh->card;
	if ((!card) || (!card->used))
		return -ENODEV;

	if (verbose)
		dev_info(&card->pdev->dev, "%s: fasync on %d: %d\n", card->name, fd, on);

	return fasync_helper(fd, file, on, &card->async_queue);
};

static int amcc_open(struct inode *inode, struct file *file)
{
	unsigned int minor = iminor(inode);
	struct amcc_card *card;
	struct amcc_fh *fh;

	if (minor >= MAX_CARDS)
		return -ENODEV;
	card = &cards[minor];
	if (!card->used)
		return -ENODEV;

	if (!card->base_addr_len[0]) {
		dev_err(&card->pdev->dev, "%s: ERROR: base address unreachable! Card not functional\n", card->name);
		return -ENODEV;
	};

	fh = kzalloc(sizeof(*fh), GFP_KERNEL);
	if (!fh) {
// unnecessary warning as kernel already logs OOM
//		dev_err(&card->pdev->dev, "%s: kzalloc @ open failed\n", card->name);
		return -ENOMEM;
	};
	fh->card = card;
// FIXME	INIT_LIST_HEAD(&file->f_list); /* Not strictly needed, but considered good practice */
	file->private_data = fh;
/*
	fh->wait_queue.lock=SPIN_LOCK_UNLOCKED;
	fh->wait_queue.task_list.next=&fh->wait_queue.task_list;
	fh->wait_queue.task_list.prev=&fh->wait_queue.task_list;
*/

	card->opencount++;
	if (verbose)
		dev_info(&card->pdev->dev, "%s: open (%d)\n", card->name, card->opencount);
//dev_info(&card->pdev->dev, "%s: Virt=%lX, Phys=%lX\n", card->name,(long)0x08078624,virt_to_phys((void *)0x08078624));
//dev_info(&card->pdev->dev, "%s: Virt=%lX, Bus =%lX\n", card->name,(long)0x08078624,virt_to_bus((void *)0x08078624));

	//enable interrupts
	write8(card, 0, AMCC_OP_REG_INTCSR+1,
	 read8(card, 0, AMCC_OP_REG_INTCSR+1)|0xc0);      // only RTX+WTX interrupts
//         read8(card, 0, AMCC_OP_REG_INTCSR+1)|0xf0);      // all interrupts

	//read+write fifo reset
//        write8(card, 0, AMCC_OP_REG_MCSR+3,
//         read8(card, 0, AMCC_OP_REG_MCSR+3)|0x6);     // reset to 0 by chip

	return 0;
};

static int amcc_release(struct inode *inode, struct file *file)
{
	struct amcc_fh *fh = file->private_data;
	struct amcc_card *card;

	if (!fh)
		return -ENODEV;
	card = fh->card;
	if ((!card) || (!card->used))
		return -ENODEV;

	if (verbose)
		dev_info(&card->pdev->dev, "%s: release (%d)\n", card->name, card->opencount);
	if (!--card->opencount) { // stop card on last close or if this handle runs it
		// issue card reset
		write8(card, 0, AMCC_OP_REG_MCSR+3, read8(card, 0, AMCC_OP_REG_MCSR+3)|1);
		// stop DMA and issue reset card
		write32(card, 0, AMCC_OP_REG_MCSR, 0x01000000);
		// shutdown IRQs
		write32(card, 0, AMCC_OP_REG_INTCSR, 0);
	} else {
		// stop card DMA on buffer of this handle
		if ((card->rcurdma.bus_addr >= fh->dma.bus_addr) &&
		    (card->rcurdma.bus_addr <  fh->dma.bus_addr+fh->dma.size)) {
//			if (verbose)
//				dev_info(&card->pdev->dev, "%s: read DMA had to be stopped\n", card->name);
			write8(card, 0, AMCC_OP_REG_MCSR+1,
			 read8(card, 0, AMCC_OP_REG_MCSR+1)&~(1<<6));
		};
		// stop card DMA on buffer of this handle
		if ((card->wcurdma.bus_addr >= fh->dma.bus_addr) &&
		    (card->wcurdma.bus_addr <  fh->dma.bus_addr+fh->dma.size)) {
//			if (verbose)
//				dev_info(&card->pdev->dev, "%s: write DMA had to be stopped\n", card->name);
			write8(card, 0, AMCC_OP_REG_MCSR+1,
			 read8(card, 0, AMCC_OP_REG_MCSR+1)&~(1<<2));
		};
	};
	// release now unused memory (allocated to file handle)
	alloc_dma(file, 0);

	// stop ASYNC
	if (file->f_flags&FASYNC)
		amcc_fasync(-1, file, 0);

	file->private_data = NULL;
	kfree(fh);
	return 0;
};

static const struct file_operations amcc_fops = {
	.owner          = THIS_MODULE,
	.llseek         = noop_llseek,
	.open           = amcc_open,
	.release        = amcc_release,
	.unlocked_ioctl = amcc_unlocked_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl   = amcc_compat_ioctl,
#endif
	.read           = amcc_read,
	.mmap           = amcc_mmap,
	.poll           = amcc_poll,
	.fasync         = amcc_fasync,
};

// Interrupt handler
static irqreturn_t amcc_irq(int irq, void *dev_id)
{
	struct amcc_card *card = dev_id;
	u8 irqflags;    // cache

	// check IRQ flags (IRQ source)
	irqflags = read8(card, 0, AMCC_OP_REG_INTCSR+2);
	if (!irqflags)
		return IRQ_NONE; // other IRQ source
	// acknowledge IRQ
	card->irqflags = irqflags;
	write8(card, 0, AMCC_OP_REG_INTCSR+2, irqflags);
	card->irq_count++;
	wake_up_interruptible(&card->wait_queue);

//if (verbose)
//	dev_info(&card->pdev->dev, "%s: interrupt, flags %2X\n", card->name, irqflags);

	// handle interrupt(s)
	if (irqflags&AMCC_IRQ_OMBI) {
//if (verbose)
//	dev_info(&card->pdev->dev, "%s: OMB interrupt\n", card->name);
	};

	if (irqflags&AMCC_IRQ_IMBI) {
//if (verbose)
//	dev_info(&card->pdev->dev, "%s: IMB interrupt\n", card->name);
	};

	if (irqflags&AMCC_IRQ_WTXI) {
//if (verbose)
//	dev_info(&card->pdev->dev, "%s: WTX interrupt\n", card->name);
		card->wtc++;
		//check for AutoInit
		if (card->waidma.size) {
			card->wcurdma = card->waidma;
			write32(card, 0, AMCC_OP_REG_MWAR, card->wcurdma.bus_addr);
			write32(card, 0, AMCC_OP_REG_MWTC, card->wcurdma.size);
		};
	};

	if (irqflags&AMCC_IRQ_RTXI) {
//if (verbose)
//	dev_info(&card->pdev->dev, "%s: RTX interrupt\n", card->name);
		card->rtc++;
		//check for AutoInit
		if (card->raidma.size) {
			card->rcurdma = card->raidma;
			write32(card, 0, AMCC_OP_REG_MRAR, card->rcurdma.bus_addr);
			write32(card, 0, AMCC_OP_REG_MRTC, card->rcurdma.size);
		};
	};

	if (irqflags&AMCC_IRQ_MABI) {
//if (verbose)
//	dev_info(&card->pdev->dev, "%s: MAB interrupt\n", card->name);
	};

	if (irqflags&AMCC_IRQ_TABI) {
//if (verbose)
//	dev_info(&card->pdev->dev, "%s: TAB interrupt\n", card->name);
	};

	kill_fasync(&card->async_queue, SIGIO, POLL_IN);

	return IRQ_HANDLED;
};

static void cdev_release(struct device *cdev)
{
	kfree(cdev);
};

static struct class amcc_class = {
	.name		= KBUILD_MODNAME,
//	.name		= DEV_NAME,
//	.owner		= THIS_MODULE,
	.dev_release	= cdev_release,
};

// Remove/Init
static void amcc_remove(struct pci_dev *pci_dev)
{
	struct amcc_card *card = pci_get_drvdata(pci_dev);
	int c;

	if (verbose)
		dev_info(&card->pdev->dev, "%s: remove\n", card->name);

	// issue card reset
	write8(card, 0, AMCC_OP_REG_MCSR+3, read8(card, 0, AMCC_OP_REG_MCSR+3)|1);
	// stop DMA and issue reset card
	write32(card, 0, AMCC_OP_REG_MCSR, 0x01000000);
	// shutdown IRQs
	write32(card, 0, AMCC_OP_REG_INTCSR, 0);

	// remove device
	device_unregister(card->cdev);

	//free allocated memory

	// free ressources
	for (c = 0; c < MAX_ADDR; c++) {
		if (card->base_addr_len[c]) {
			if (card->base_addr_type[c]) {
				release_region(card->base_addr[c], card->base_addr_len[c]);
			} else {
				iounmap((void *)card->base_addr[c]);
				release_mem_region(pci_resource_start(card->pdev, c), card->base_addr_len[c]);
			};
		};
	};

	pci_set_drvdata(pci_dev, NULL);
	memset(card, 0, sizeof(*card));      // clear data structure
	return;
};

// FIXME: correctly probe device
static int amcc_probe(struct pci_dev *pdev, const struct pci_device_id *pci_id)
{
	unsigned char idx = 0;
	struct amcc_card *card;
	unsigned char rev, cmd, lat;
	int c, len, result;
	char row_buf[128]; // ~70 bytes needed max; 128 is safe

	if (verbose)
		dev_info(&pdev->dev, "probe Vendor ID: %04X, Device ID: %04X at %s:\n",
		       pdev->vendor, pdev->device, pci_name(pdev));

	while ((idx < MAX_CARDS) && (cards[idx].used)) idx++;
	if (idx >= MAX_CARDS)
		return -ENODEV;
//dev_info(&pdev->dev, "Test0 - %d\n",idx);
	card = &cards[idx];
	memset(card, 0, sizeof(*card));      // clear data structure

	/* fill card structure */
	card->used = 1;
	card->idx = idx;
	snprintf(card->name, sizeof(card->name), "%s%d", KBUILD_MODNAME, idx);
	card->pdev = pdev;
	card->wait_queue.lock = __SPIN_LOCK_UNLOCKED(card->wait_queue.lock);
	card->wait_queue.head.next = &card->wait_queue.head;
	card->wait_queue.head.prev = &card->wait_queue.head;

	if (verbose) {
		pci_read_config_byte(pdev, PCI_CLASS_REVISION, &rev);
		pci_read_config_byte(pdev, PCI_COMMAND, &cmd);
		pci_read_config_byte(pdev, PCI_LATENCY_TIMER, &lat);
		dev_info(&pdev->dev, "#  b dfn irq rev cmd lat    addr0    addr1    addr2    addr3    addr4\n");
//		dev_info(&pdev->dev, "%1d%3d%4d%4d%4d%4d%4d", idx, pdev->bus->number, pdev->devfn, pdev->irq, rev, cmd, lat);
		len = scnprintf(row_buf, sizeof(row_buf),
			"%1d%3d%4d%4d%4d%4d%4d", idx, pdev->bus->number, pdev->devfn, pdev->irq, rev, cmd, lat);

		for (c = 0; c < MAX_ADDR && len < sizeof(row_buf) - 1; c++)
			len += scnprintf(row_buf + len, sizeof(row_buf) - len,
				" %08lX", (unsigned long)pci_resource_start(pdev, c));
		dev_info(&pdev->dev, "%s\n", row_buf);
	};

	result = pcim_enable_device(pdev);
	if (result) {
		dev_err(&pdev->dev, "%s: failed to enable PCI device\n", card->name);
		return result;
	}

	/* DMA mask: the chip is 32-bit addressable, use 32-bit DMA */
	if (dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32))) {
		dev_err(&pdev->dev, "AMCC: 32-bit DMA not available\n");
		return -EINVAL;
	};

	// IRQ
	result = devm_request_irq(&pdev->dev,
		pdev->irq, amcc_irq, IRQF_SHARED, card->name, card);
	if (result) {
		return result;
	};

	// device (sysfs class)
	card->cdev = kzalloc(sizeof(*card->cdev), GFP_KERNEL);
	if (!card->cdev) {
		return -ENOMEM;
	};
	card->cdev->class = &amcc_class;
	card->cdev->devt = MKDEV(MAJOR(amcc_devt), idx);

	// ! is replaced with / so device node is amcc/N
	dev_set_name(card->cdev, "%s!%d",DEV_NAME,card->idx);

	if (device_register(card->cdev)) {
		kfree(card->cdev);
		return -ENODEV;
	};

	// map resources
	for (c = 0; c < MAX_ADDR; c++) {
		card->base_addr_type[c] = pci_resource_flags(pdev, c)&IORESOURCE_IO;
		card->base_addr_len[c] = pci_resource_len(pdev, c);
		card->base_addr[c] = pci_resource_start(pdev, c);
		if (card->base_addr_len[c]) {
			if (verbose)
				dev_info(&pdev->dev, "%s: mapping resource %d (%d) %lX+%lX\n",
				       card->name, c, card->base_addr_type[c] != 0, card->base_addr[c], (unsigned long)pci_resource_end(card->pdev, c));
			if (card->base_addr_type[c]) {
				if (request_region(card->base_addr[c], card->base_addr_len[c], card->name) == NULL) {
					dev_err(&card->pdev->dev, "%s: I/O resource %d, %lX-%lX busy\n",
						card->name, c, card->base_addr[c], (unsigned long)pci_resource_end(card->pdev, c));
					card->base_addr_len[c] = 0;
				};
			} else {
				if (request_mem_region(card->base_addr[c], card->base_addr_len[c], card->name) == NULL) {
					dev_err(&card->pdev->dev, "%s: Memory resource %d, %lX-%lX busy\n",
						card->name, c, card->base_addr[c], (unsigned long)pci_resource_end(card->pdev, c));
					card->base_addr_len[c] = 0;
				} else {
					card->base_addr[c] = (unsigned long)ioremap(card->base_addr[c], card->base_addr_len[c]);
					if (!card->base_addr[c]) {
						dev_err(&card->pdev->dev, "%s: ioremap on resource %d failed\n", card->name, c);
						release_mem_region(pci_resource_start(card->pdev, c), card->base_addr_len[c]);
						card->base_addr_len[c] = 0;
					};
				};
			};
		};
	};

	if (card->base_addr_len[0]) {
		// issue card reset
		write8(card, 0, AMCC_OP_REG_MCSR+3, read8(card, 0, AMCC_OP_REG_MCSR+3)|1);
		// stop DMA
		write32(card, 0, AMCC_OP_REG_MCSR, 0);
		// shutdown IRQs
		write32(card, 0, AMCC_OP_REG_INTCSR, 0);
	} else {
		dev_err(&card->pdev->dev, "%s: ERROR: base address unreachable, card not functional\n", card->name);
	};

	pci_set_master(pdev);
	pci_set_drvdata(pdev, card);
	return 0;
};

// strange, for some reason PCI_VENDOR_IDs are undefined here and in addition
// the AMCC official numbers differ from the defined in pci_ids.h.
// So better using directly the right numbers.
// Additional vendor/device IDs are added after driver is loaded with:
// echo "vendor device subvendor subdevice class class_mask driver_data" > /sys/bus/pci/drivers/amcc593x/new_id
// (see Documentation/PCI/pci.txt)
// since commit	8895d3bcb8ba960b1b83f95d772b641352ea8e51 (2014-04-02) feeding ID values already defined in the
// table returns EEXIST so software must silently ignore this or not provide default IDs.
static struct pci_device_id amcc_pci_tbl[] = {
//	{0x10e8,0x4750,PCI_ANY_ID, PCI_ANY_ID, 0, 0, 0},
	{ PCI_DEVICE(0x10e8, 0x4750) },
//	{ PCI_DEVICE(0x10b4, 0x5933) }, /* AMCC S5933 */
//	{ PCI_DEVICE(0x10b4, 0x5934) }, /* AMCC S5934 */
//	{ PCI_DEVICE(0x10b4, 0x5935) }, /* AMCC S5935 */
	{ }
};

MODULE_DEVICE_TABLE(pci, amcc_pci_tbl);

static struct pci_driver amcc_pci_driver = {
//	.name     = "amcc593x",
	.name     = KBUILD_MODNAME,
	.id_table = amcc_pci_tbl,
	.probe    = amcc_probe,
	.remove   = amcc_remove,
#ifdef CONFIG_PM
//	.suspend  = amcc_suspend,
//	.resume   = amcc_resume,
#endif
};

static int __init amcc_module_init(void)
{
	int result;

	/* Allocate a range of minors for up to MAX_CARDS devices */
	result = alloc_chrdev_region(&amcc_devt, 0, MAX_CARDS, KBUILD_MODNAME);
	if (result < 0) {
		pr_err("%s: failed to allocate char device region, error %d\n", KBUILD_MODNAME, result);
		return result;
	};

	if (verbose)
		pr_info("%s: version %s, module_init, device major: %d\n", KBUILD_MODNAME, VERSION, MAJOR(amcc_devt));
	memset(&cards, 0, sizeof(cards));      // clear data structure

	/* Initialize and register a single cdev that handles all minors */
	cdev_init(&amcc_cdev, &amcc_fops);
	amcc_cdev.owner = THIS_MODULE;
	result = cdev_add(&amcc_cdev, amcc_devt, MAX_CARDS);
	if (result) {
		pr_err("%s: failed to add cdev\n", KBUILD_MODNAME);
		goto err_unreg_region;
	};

	result = class_register(&amcc_class);
	if (result) {
		pr_err("%s: failed to register class\n", KBUILD_MODNAME);
		goto err_del_cdev;
	};

	result = pci_register_driver(&amcc_pci_driver);
	if (result) {
		pr_err("%s: failed to register PCI driver\n", KBUILD_MODNAME);
		goto err_unreg_class;
	};

	return 0;

err_unreg_class:
	class_unregister(&amcc_class);
err_del_cdev:
	cdev_del(&amcc_cdev);
err_unreg_region:
	unregister_chrdev_region(amcc_devt, MAX_CARDS);
	return result;
};

static void __exit amcc_module_exit(void)
{
	if (verbose)
		pr_info("%s: module_exit\n", KBUILD_MODNAME);
	pci_unregister_driver(&amcc_pci_driver);
	class_unregister(&amcc_class);
	cdev_del(&amcc_cdev);
	unregister_chrdev_region(amcc_devt, MAX_CARDS);
	return;
};

module_init(amcc_module_init);
module_exit(amcc_module_exit);

// END
