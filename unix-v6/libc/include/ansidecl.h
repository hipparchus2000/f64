/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _ANSIDECL_H_
#define _ANSIDECL_H_ 1
/* LP64 port: prototypes always on.  The bkunix original also
 * #undef'd const/volatile/signed/inline away; that is dropped --
 * clang needs the real keywords and no source depends on it. */
#define PARAMS(args) args
#endif
