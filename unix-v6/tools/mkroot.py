#!/usr/bin/env python3
"""Build F64-native V6 root image. See ../ROOT-IMAGE.md.
V6-derived format; Caldera licence in ../Caldera-License."""
import struct, sys
BS=512; NB=256; NINO=64; ISIZE=(NINO*128)//BS
img=bytearray(NB*BS); inodes={}; next_blk=[2+ISIZE]
def alloc(data):
    blks=[]
    for i in range(0,max(len(data),1),BS):
        b=next_blk[0]; next_blk[0]+=1; blks.append(b)
        img[b*BS:b*BS+len(data[i:i+BS])]=data[i:i+BS]
    assert len(blks)<=24, "file >12KiB stage C limit"
    return blks
def put(ino,mode,data): inodes[ino]=(mode,len(data),alloc(data))
def dirdata(entries):
    out=bytearray()
    for ino,name in entries:
        out+=struct.pack('<H',ino)+name.encode().ljust(14,b'\0')[:14]
    return bytes(out)
bindir=sys.argv[1]; out=sys.argv[2]
files={n:open(f'{bindir}/{n}.bin','rb').read() for n in ('init','sh','echo','cat')}
# ino: 1 root, 2 bin, 3 etc, 4 motd, 5..8 programs
put(4,0o100644,b"V6 Unix on F64 -- root mounted from RAMdisk\n")
for i,n in enumerate(('init','sh','echo','cat')): put(5+i,0o100755,files[n])
put(2,0o040755,dirdata([(2,'.'),(1,'..')]+[(5+i,n) for i,n in enumerate(('init','sh','echo','cat'))]))
put(3,0o040755,dirdata([(3,'.'),(1,'..'),(4,'motd')]))
put(1,0o040755,dirdata([(1,'.'),(1,'..'),(2,'bin'),(3,'etc')]))
img[BS:BS+8]=b'V6F64FS1'
struct.pack_into('<IIII',img,BS+8,NB,NINO,ISIZE,0)
for ino,(mode,size,blks) in inodes.items():
    off=2*BS+(ino-1)*128
    struct.pack_into('<HHHHII',img,off,mode,1,0,0,size,0)
    for i,b in enumerate(blks): struct.pack_into('<I',img,off+16+4*i,b)
open(out,'wb').write(img)
print(f"root image {len(img)} bytes, {next_blk[0]} blocks used, inodes {sorted(inodes)}")
