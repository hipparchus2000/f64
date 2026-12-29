/*
 * RAMdisk root device -- replaces bkunix dev/bkfd.c (floppy ROM).
 * Same driver interface bio.c already uses: fdstrategy(bp) with
 * b_addr / b_blkno / b_wcount (negative 16-bit words) / B_READ,
 * completion by setting B_DONE (synchronous here, so iowait()
 * returns immediately; an SD driver in stage D completes from
 * interrupt and must wakeup()).
 *
 * Root filesystem design (stage C): a V6-format image (512-byte
 * blocks, superblock in block 1, ilist from block 2) built on the
 * host by bkunix fsutil/mkfs and either embedded in .rodata or
 * loaded at RAMDISK_BASE by the boot ROM/SD loader.  On-disk
 * structures must be defined packed with fixed-width fields
 * (u16/u32) -- the in-core LP64 struct filsys/inode layout does
 * NOT match the PDP-11 on-disk layout.  See BLOCKERS.md class 3.
 * Stage B backing store is a zeroed .bss array with a magic
 * superblock stub; no filesystem is mounted yet.
 */
#include "v6f64.h"

static uchar ramdisk[NRAMBLK][BSIZE];
extern const uchar root_image[]; extern const uchar root_image_end[];

void ramdisk_init(void)
{
    ulong n=(ulong)(root_image_end-root_image);
    if(n>sizeof ramdisk)n=sizeof ramdisk;
    memcpy(ramdisk,root_image,n);
}

void fdstrategy(struct buf *bp)
{
    long bytes = -(long)bp->b_wcount * 2;   /* words -> bytes */
    uchar *dst;
    const uchar *src;
    long i;

    if (bp->b_blkno >= NRAMBLK || bytes < 0 || bytes > BSIZE) {
        bp->b_flags |= B_DONE | B_ERROR;
        bp->b_error = EIO;
        return;
    }
    if (bp->b_flags & B_READ) {
        src = ramdisk[bp->b_blkno];
        dst = (uchar *)bp->b_addr;
    } else {
        src = (const uchar *)bp->b_addr;
        dst = ramdisk[bp->b_blkno];
    }
    for (i = 0; i < bytes; i++)
        dst[i] = src[i];
    bp->b_flags |= B_DONE;
}
