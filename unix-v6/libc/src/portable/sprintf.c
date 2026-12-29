/* LP64 port: varargs definition; string-buffer count was 16-bit INT_MAX. See ../AUDIT.md. */
/*
 * Formatted output to string buffer.
 *
 * This file is part of BKUNIX project, which is distributed
 * under the terms of the MIT License.
 * See the accompanying file "LICENSE" for more details.
 */
#include <stdarg.h>
#include <stdio.h>

int
sprintf(char *str, char *fmt, ...)
{
	FILE _strbuf;
	va_list	args;
	int err;

	_strbuf._flag = _IOWRT + _IOSTRG;
	_strbuf._ptr = str;
	_strbuf._cnt = 0x3fffffff; /* was 32767: 16-bit int max */

	va_start (args, fmt);
	err = vfprintf (&_strbuf, fmt, args);
	va_end (args);

	putc('\0', &_strbuf);
	return err;
}
