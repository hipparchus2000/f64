"""Golden models: inference accelerator + blitter (Stage 8a/8b)."""
def matmul_int8(A,B,shift=0,relu=False):
    M,K,N=len(A),len(B),len(B[0])
    out=[]
    for i in range(M):
        row=[]
        for j in range(N):
            acc=sum(A[i][k]*B[k][j] for k in range(K))
            v=acc>>shift  # arithmetic, matches VHDL shift_right signed
            row.append(max(0,v) if relu else v)
        out.append(row)
    return out
def blend(s,d,a):
    r=0xFF000000
    for c in range(3):
        v=((s>>(c*8)&255)*a+(d>>(c*8)&255)*(255-a))>>8
        r|=v<<(c*8)
    return r
def blit(dst,src,w,h,mode,colour=0,alpha=0,sstride=None,dstride=None,dx=0,dy=0):
    sstride=sstride or w; dstride=dstride or w
    out=list(dst)
    for y in range(h):
        for x in range(w):
            di=(dy+y)*dstride+dx+x
            if mode==0: out[di]=colour
            elif mode==1: out[di]=src[y*sstride+x]
            else: out[di]=blend(src[y*sstride+x],out[di],alpha)
    return out
