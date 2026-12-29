/* LP64 port: DIR was int and the fd was cast to DIR*;
 * now a real struct (see dirent.h). See ../AUDIT.md. */
/*
 * Close a directory.
 *
 * This file is part of BKUNIX project, which is distributed
 * under the terms of the MIT License.
 * See the accompanying file "LICENSE" for more details.
 */
#include <dirent.h>
#include <stdlib.h>
#include <unistd.h>
int
closedir(dirp)
	register DIR *dirp;
{
	int r = close(dirp->fd);
	free((char*)dirp);
	return r;
}
int
dirfd(dirp)
	register DIR *dirp;
{
	return dirp->fd;
}
