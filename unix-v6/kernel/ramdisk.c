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

void ramdisk_init(void)
{
    const char *magic = "V6F64RD";
    int i;
    /* Block 1 = superblock (V6 convention).  Stub fields only. */
    for (i = 0; magic[i]; i++)
        ramdisk[1][i] = magic[i];
    ramdisk[1][8] = NRAMBLK & 0xff;         /* s_fsize, u16 LE stub */
    ramdisk[1][9] = (NRAMBLK >> 8) & 0xff;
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
