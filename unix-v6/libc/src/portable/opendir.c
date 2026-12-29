/* LP64 port: DIR was int and the fd was cast to DIR*;
 * now a real struct (see dirent.h). See ../AUDIT.md. */
/*
 * Open a directory.
 *
 * This file is part of BKUNIX project, which is distributed
 * under the terms of the MIT License.
 * See the accompanying file "LICENSE" for more details.
 */
#include <dirent.h>
#include <stdlib.h>
#include <unistd.h>
DIR *
opendir(name)
	char *name;
{
	register DIR *d;
	int fd = open(name, 0);
	if (fd < 0)
		return 0;
	d = (DIR*) malloc(sizeof(DIR));
	if (!d) { close(fd); return 0; }
	d->fd = fd;
	return d;
}
