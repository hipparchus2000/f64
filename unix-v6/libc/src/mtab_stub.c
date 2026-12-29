/*
 * Mount-table access, stage A stub.
 * Derived from bkunix (MIT, see LICENSE-bkunix); V6 under the
 * Caldera licence (Caldera-License).
 *
 * bkunix readmtab.c (kept in src/excluded/) opens /bkunix,
 * finds the _mount symbol in its PDP-11 a.out symbol table, and
 * dereferences kernel pointers directly from userland.  None of
 * that survives: a.out is replaced (DESIGN.md), kernel memory
 * is not user-readable under paging, and every offset in it is
 * a 16-bit int offset.  Stage B needs a mount-info syscall
 * (proposed SYS 64) returning fixed records; until then df and
 * mount link and report "cannot open mount table" honestly.
 */
#include <errno.h>
#include <mtab.h>
int openmtab(void) { errno = ENOSYS; return 0; }
int readmtab(int mt, int *a, int *b, int *c, int *d)
{ (void)mt; (void)a; (void)b; (void)c; (void)d; errno = ENOSYS; return -1; }
void resetmtab(int mt) { (void)mt; }
