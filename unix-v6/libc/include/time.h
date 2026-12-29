/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _TIME_H_
#define _TIME_H_ 1
#include <ansidecl.h>
struct tm {
    int tm_sec; int tm_min; int tm_hour; int tm_mday;
    int tm_mon; int tm_year; int tm_wday; int tm_yday;
    int tm_isdst;
    long tm_gmtoff;
    char *tm_zone;
};
extern char *tzname[2];
extern long timezone;
extern int daylight;
struct tm *gmtime(long*);
struct tm *localtime(long*);
char *asctime(struct tm*);
char *ctime(long*);
#endif
