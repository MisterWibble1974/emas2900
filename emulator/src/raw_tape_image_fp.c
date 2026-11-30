/* raw-tape IPL accessor — returns the mounted image FILE* for a drive. */
#include "include/vme.h"
#include "include/raw_tape.h"

#include <stdio.h>

/* Mount a tape image on the currently selected drive, read-only (the default: the IPL media must not change).
 * The sidecar record map is <path>.manifest; without it the image is not a tape and the mount fails. */
int mtu_load_image_rw(system_t *sys, const char *path, bool writable) {
    (void)sys;
    if (!path) return -1;
    char manifest[VME_DEVICE_CONFIG_PATH_MAX + 16];
    int n = snprintf(manifest, sizeof(manifest), "%s.manifest", path);
    if (n < 0 || (size_t)n >= sizeof(manifest)) return -1;
    int cur = mtu_get_drive();
    if (cur < 0) return -1;
    return raw_tape_mount(cur, path, !writable, manifest);
}

int mtu_load_image(system_t *sys, const char *path) {
    return mtu_load_image_rw(sys, path, false);
}

FILE *raw_tape_image_fp(int drive) {
    if (!raw_tape_is_mounted(drive)) return NULL;
    struct raw_drive_t *d = raw_tape_drive_ptr(drive);
    return d ? raw_tape_drive_image(d) : NULL;
}
