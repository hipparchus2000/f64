/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _STDARG_H_
#define _STDARG_H_ 1
/* Compiler varargs.  The bkunix char*-walking va_arg assumed the
 * PDP-11 stack layout (args contiguous, int-sized slots) and is
 * wrong under the RISC-V/F64 register varargs ABI. */
typedef __builtin_va_list va_list;
#define va_start(v,a) __builtin_va_start(v,a)
#define va_end(v)     __builtin_va_end(v)
#define va_arg(v,t)   __builtin_va_arg(v,t)
#endif
