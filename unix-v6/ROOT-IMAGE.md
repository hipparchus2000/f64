# Root image layout — decision (stage C, 29 Dec 2026)

Sensible default taken without waiting: **F64-native V6 layout**, not a
byte-compatible PDP-11 V6 image. Rationale: no existing V6 image needs
reading, LP64 alignment makes raw PDP-11 structs wrong (BLOCKERS.md
class 3), and a documented fixed-width format is auditable. If Jeff
later wants fsutil compatibility, conversion belongs in the host tool.

Format (`tools/mkroot.py` builds, `kernel/fs.c` mounts):
- 512-byte blocks (V6 BSIZE retained). Block 0 boot (zero), block 1
  superblock, blocks 2.. ilist, then data.
- All on-disk integers little-endian fixed width; no C struct is ever
  read raw. Superblock: magic `V6F64FS1`, u32 nblocks, u32 ninodes,
  u32 isize (ilist blocks), u32 time.
- Inode 128 bytes, 4/block: u16 mode (040000 dir / 0100000 regular,
  low bits perms), u16 nlink, u16 uid, u16 gid, u32 size, u32 mtime,
  u32 addr[24] direct blocks (12 KiB max file stage C; indirect blocks
  are stage D), padding zero.
- Directory entries 16 bytes: u16 ino (0 = free), char name[14]
  (V6 DIRSIZ retained), `.` and `..` present.
- Root image embedded in kernel `.rodata` for emulator stage C;
  same image loads at RAMDISK_BASE / from SD in stage D unchanged.
- Contents: `/bin/init`, `/bin/sh`, `/bin/echo`, `/bin/cat`,
  `/etc/motd`. User binaries are flat F64 images (clang RISC-V +
  rv2f64), position-independent medany, loaded at slot base by exec.
