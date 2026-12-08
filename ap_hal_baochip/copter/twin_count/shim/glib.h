/*
 * Stand-in for <glib.h> when compiling count_plugin.c: qemu-plugin.h names
 * two GLib types in the prototypes of its register and memory functions,
 * which the plugin does not call. The toolchain shell has no GLib headers.
 */
#ifndef TWIN_COUNT_GLIB_SHIM_H
#define TWIN_COUNT_GLIB_SHIM_H

typedef struct _GArray GArray;
typedef struct _GByteArray GByteArray;

#endif
