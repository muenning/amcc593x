/* SPDX-License-Identifier: GPL-2.0
 *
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
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
 */
#ifndef _AMCC593X_H_
#define _AMCC593X_H_

#define AMCC_OP_REG_OMB1        0x00
#define AMCC_OP_REG_OMB2        0x04
#define AMCC_OP_REG_OMB3        0x08
#define AMCC_OP_REG_OMB4        0x0c
#define AMCC_OP_REG_IMB1        0x10
#define AMCC_OP_REG_IMB2        0x14
#define AMCC_OP_REG_IMB3        0x18
#define AMCC_OP_REG_IMB4        0x1c
#define AMCC_OP_REG_FIFO        0x20
#define AMCC_OP_REG_MWAR        0x24
#define AMCC_OP_REG_MWTC        0x28
#define AMCC_OP_REG_MRAR        0x2c
#define AMCC_OP_REG_MRTC        0x30
#define AMCC_OP_REG_MBEF        0x34
#define AMCC_OP_REG_INTCSR      0x38
#define AMCC_OP_REG_MCSR        0x3c

/* MCSR+1/2/3 byte offsets for specific registers */
#define AMCC_OP_REG_MCSR_XX     (AMCC_OP_REG_MCSR + 1) /* FIXME: set proper name */
#define AMCC_OP_REG_MCSR_NVDATA (AMCC_OP_REG_MCSR + 2) /* Data in byte 2 */
#define AMCC_OP_REG_MCSR_NVCMD  (AMCC_OP_REG_MCSR + 3) /* Command in byte 3 */

/* INTCSR+2 flags */
#define AMCC_IRQ_OMBI   (1<<0)
#define AMCC_IRQ_IMBI   (1<<1)
#define AMCC_IRQ_WTXI   (1<<2)
#define AMCC_IRQ_RTXI   (1<<3)
#define AMCC_IRQ_MABI   (1<<4)
#define AMCC_IRQ_TABI   (1<<5)

/* others */
// max buffer size defined by kernel MAX_ORDER (results in usually 4MB)
//#define AMCC_MAX_DMA_BUF_SIZE   (128*1024*1024) /* max 128MB DMA buffer */

/* IOCTL types */
struct amcc_status {
	__u32 irq_count;
	__u32 irq_flags;
	__u32 rtc;
	__u32 wtc;
};

struct amcc_register {
	__u32 index;
	__u32 base;
	__u32 value;
};

//for mmap
struct amcc_dma_data {
	dma_addr_t virt_addr; //userspace address (mmap)
	__u32 bus_addr;  //bus address, keep __u32 even for 64 bit systems as it is for information only
	__u32 size;
};

// for DMA setup IOCTL
struct amcc_dma {
	__u32 addr;
	__u32 cnt;
	__u32 manag;
	__u32 prio;
};

/* IOCTL definitions */
#define AMCC_IOC_MAGIC 'a'

#define AMCC_IO_GetStatus       _IOR(AMCC_IOC_MAGIC, 0x00, struct amcc_status)
/*
 *  {Liefert den IRQ zu einer Karte}
 *1  FUNCTION AMCCGetIRQ(card:Byte):Byte;
 *  {Liefert Selektor/Segment/IO-Adresse num einer Karte}
 *2  FUNCTION AMCCGetAddr(card,num:Byte):Word;
 *  {Liefert den Inhalt eines Registers}
 */
#define AMCC_IO_GetRegister     _IOWR(AMCC_IOC_MAGIC, 0x03, struct amcc_register)
#define AMCC_IO_SetRegister     _IOW(AMCC_IOC_MAGIC, 0x03, struct amcc_register)
#define AMCC_IO_Reset           _IO(AMCC_IOC_MAGIC, 0x04)
#define AMCC_IO_GetReset        _IOR(AMCC_IOC_MAGIC, 0x04, __u8)
#define AMCC_IO_GetResetOld     _IOWR(AMCC_IOC_MAGIC, 0x04, __u8)	// compatibility to old userspace, don't use
/*
 *  {Initialisiert die internen Fifos}
 *10  PROCEDURE AMCCReadFifoReset(card:Byte);
 *11  PROCEDURE AMCCWriteFifoReset(card:Byte);
 *  {Erlaubt bzw. sperrt das FIFO-DMA}
 */
#define AMCC_IO_ReadFIFO        _IO(AMCC_IOC_MAGIC, 0x12)
#define AMCC_IO_WriteFIFO       _IO(AMCC_IOC_MAGIC, 0x13)
#define AMCC_IO_ReadFifoSetup   _IOW(AMCC_IOC_MAGIC, 0x14, struct amcc_dma)
#define AMCC_IO_WriteFifoSetup  _IOW(AMCC_IOC_MAGIC, 0x15, struct amcc_dma)
#define AMCC_IO_ReadFifoGetAddr _IOR(AMCC_IOC_MAGIC, 0x16, void *)
//17  FUNCTION AMCCReadFifoGetCount(card:Byte):LongInt;
#define AMCC_IO_WriteFifoGetAddr _IOR(AMCC_IOC_MAGIC, 0x18, void *)
//19  FUNCTION AMCCWriteFifoGetCount(card:Byte):LongInt;

#define AMCC_IO_ReadAutoInit    _IOW(AMCC_IOC_MAGIC, 0x20, struct amcc_dma)
#define AMCC_IO_WriteAutoInit   _IOW(AMCC_IOC_MAGIC, 0x21, struct amcc_dma)

#define AMCC_IO_Read8           _IOWR(AMCC_IOC_MAGIC, 0x40, struct amcc_register)
#define AMCC_IO_Write8          _IOW(AMCC_IOC_MAGIC, 0x40, struct amcc_register)
#define AMCC_IO_Read16          _IOWR(AMCC_IOC_MAGIC, 0x41, struct amcc_register)
#define AMCC_IO_Write16         _IOW(AMCC_IOC_MAGIC, 0x41, struct amcc_register)
#define AMCC_IO_Read32          _IOWR(AMCC_IOC_MAGIC, 0x42, struct amcc_register)
#define AMCC_IO_Write32         _IOW(AMCC_IOC_MAGIC, 0x42, struct amcc_register)
#define AMCC_IO_EOI             _IO(AMCC_IOC_MAGIC, 0x50)
#define AMCC_IO_SetDMABufferSize _IO(AMCC_IOC_MAGIC, 0x60)
#define AMCC_IO_GetDMABufferSize _IOR(AMCC_IOC_MAGIC, 0x61, __u32)
#define AMCC_IO_GetDMAData      _IOR(AMCC_IOC_MAGIC, 0x62, struct amcc_dma_data)

/* Function prototypes */
int userdata_ioctl(struct file *file, unsigned int cmd, void *arg);
int userdata_ioctl_helper(struct file *file,
		unsigned int cmd, unsigned long arg,
		__typeof__(userdata_ioctl) *func);
//		int (*func)(struct file *file, unsigned int cmd, void *arg));
void alloc_dma(struct file *file, unsigned int size);

#endif /* _AMCC593X_H_ */
