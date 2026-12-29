/* LP64 port: DIR was int and the fd was cast to DIR*;
 * now a real struct (see dirent.h). See ../AUDIT.md. */
/*
 * Get next entry in a directory.
 *
 * This file is part of BKUNIX project, which is distributed
 * under the terms of the MIT License.
 * See the accompanying file "LICENSE" for more details.
 */
#include <dirent.h>
#include <unistd.h>
struct dirent *
readdir(dirp)
	register DIR *dirp;
{
	while (read(dirp->fd, (char*)&dirp->ent, sizeof(dirp->ent)) == sizeof(dirp->ent)) {
		if (dirp->ent.d_ino != 0)
			return &dirp->ent;
	}
	return 0;
}
