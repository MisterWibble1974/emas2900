#define _FILE_OFFSET_BITS 64
#include "include/raw_tape.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <unistd.h>

typedef struct {
    uint64_t offset;
    uint32_t length;
} indexed_record_t;

typedef struct raw_drive_t {
    FILE *image;
    indexed_record_t *records;
    size_t record_count;
    size_t capacity;            /* entries allocated in records[] */
    size_t position;
    uint64_t data_end;          /* byte length of the payload in the image */
    uint32_t status;
    bool mounted;
    bool write_protect;
    char manifest_path[512];    /* rewritten after every write on a writable mount */
} raw_drive_t;

#define RAW_TAPE_DRIVES RAW_TAPE_DRIVE_COUNT

static struct raw_drive_t drives[RAW_TAPE_DRIVES];

static int manifest_load(const char *image_path, const char *manifest_path,
                         indexed_record_t **records_out, size_t *count_out) {
    FILE *image = fopen(image_path, "rb");
    if (!image) return -1;
    if (fseeko(image, 0, SEEK_END) != 0) { fclose(image); return -1; }
    off_t end = ftello(image);
    fclose(image);
    if (end < 0) return -1;

    FILE *manifest = fopen(manifest_path, "r");
    if (!manifest) return -1;
    indexed_record_t *records = NULL;
    size_t count = 0, capacity = 0;
    uint64_t offset = 0;
    char line[256];
    int result = -1;
    while (fgets(line, sizeof(line), manifest)) {
        char kind[16], extra;
        unsigned long long length = 0, repeat = 1;
        int fields;
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;
        fields = sscanf(line, " %15s %llu %llu %c", kind, &length, &repeat, &extra);
        if (fields < 1 || fields > 3) goto done;
        bool mark = strcmp(kind, "mark") == 0;
        bool record = strcmp(kind, "record") == 0;
        if ((mark && fields != 1) ||
            (record && (fields < 2 || length == 0 || length > UINT32_MAX ||
                        (fields == 3 && (repeat == 0 || repeat > SIZE_MAX)))) ||
            (!mark && !record)) goto done;
        if (mark) repeat = 1;
        else if (fields == 2) repeat = 1;
        if (repeat > SIZE_MAX - count) goto done;
        size_t needed = count + (size_t)repeat;
        if (needed > capacity) {
            size_t next = capacity ? capacity : 64;
            while (next < needed) {
                if (next > SIZE_MAX / 2) { next = needed; break; }
                next *= 2;
            }
            if (next > SIZE_MAX / sizeof(*records)) goto done;
            indexed_record_t *grown = realloc(records, next * sizeof(*records));
            if (!grown) goto done;
            records = grown;
            capacity = next;
        }
        uint32_t record_length = mark ? 0 : (uint32_t)length;
        for (size_t i = 0; i < (size_t)repeat; i++) {
            if (offset > (uint64_t)end || record_length > (uint64_t)end - offset) goto done;
            records[count].offset = offset;
            records[count].length = mark ? RAW_TAPE_MARK : record_length;
            offset += record_length;
            count++;
        }
    }
    if (ferror(manifest) || offset != (uint64_t)end) goto done;
    *records_out = records;
    *count_out = count;
    records = NULL;
    result = 0;
done:
    free(records);
    fclose(manifest);
    return result;
}

void raw_tape_init(void) {
    for (int i = 0; i < RAW_TAPE_DRIVES; i++) {
        if (drives[i].image) fclose(drives[i].image);
        free(drives[i].records);
        memset(&drives[i], 0, sizeof(drives[i]));
    }
}

int raw_tape_unmount(int drive) {
    if (drive < 0 || drive >= RAW_TAPE_DRIVES) return -1;
    raw_drive_t *d = &drives[drive];
    if (d->image) fclose(d->image);
    free(d->records);
    memset(d, 0, sizeof(*d));
    return 0;
}

static int mount_indexed_records(int drive, const char *image_path, const char *manifest_path,
                                 bool write_protect, indexed_record_t *records, size_t count) {
    FILE *image = fopen(image_path, write_protect ? "rb" : "r+b");
    if (!image) { free(records); return -1; }
    if (fseeko(image, 0, SEEK_END) != 0) { fclose(image); free(records); return -1; }
    raw_drive_t *d = &drives[drive];
    d->image = image;
    d->records = records;
    d->record_count = count;
    d->capacity = count;
    d->data_end = (uint64_t)ftello(image);
    d->status = RAW_TAPE_STAT_READY | (count == 0 ? RAW_TAPE_STAT_EOT : 0);
    d->mounted = true;
    d->write_protect = write_protect;
    snprintf(d->manifest_path, sizeof(d->manifest_path), "%s", manifest_path);
    return 0;
}

int raw_tape_mount(int drive, const char *image_path, bool write_protect,
                   const char *manifest_path) {
    if (drive < 0 || drive >= RAW_TAPE_DRIVES || !image_path || !manifest_path) return -1;
    raw_tape_unmount(drive);
    indexed_record_t *records = NULL;
    size_t count = 0;
    if (manifest_load(image_path, manifest_path, &records, &count) != 0) return -1;
    return mount_indexed_records(drive, image_path, manifest_path, write_protect, records, count);
}

bool raw_tape_is_mounted(int drive) {
    return drive >= 0 && drive < RAW_TAPE_DRIVES && drives[drive].mounted;
}

raw_drive_t *raw_tape_drive_ptr(int drive) {
    if (drive < 0 || drive >= RAW_TAPE_DRIVES) return NULL;
    return &drives[drive];
}

FILE *raw_tape_drive_image(const struct raw_drive_t *d) {
    return d ? d->image : NULL;
}

static int read_record(int drive, void *buffer, uint32_t capacity,
                       uint32_t *actual_length, bool forward) {
    if (drive < 0 || drive >= RAW_TAPE_DRIVES || !actual_length || (!buffer && capacity)) return -1;
    raw_drive_t *d = &drives[drive];
    if (!d->mounted) return -1;
    d->status &= ~(RAW_TAPE_STAT_BOT | RAW_TAPE_STAT_EOT | RAW_TAPE_STAT_FILEMARK | RAW_TAPE_STAT_ERROR);
    size_t index;
    if (forward) {
        if (d->position >= d->record_count) {
            d->status |= RAW_TAPE_STAT_EOT;
            return -1;
        }
        index = d->position;
    } else {
        if (d->position == 0) {
            d->status |= RAW_TAPE_STAT_BOT;
            return -1;
        }
        index = d->position - 1;
    }
    indexed_record_t rec = d->records[index];
    if (rec.length != RAW_TAPE_MARK && rec.length > capacity) {
        d->status |= RAW_TAPE_STAT_ERROR;
        return -1;
    }
    if (rec.length != RAW_TAPE_MARK && rec.length != 0 &&
        (fseeko(d->image, (off_t)rec.offset, SEEK_SET) != 0 ||
         fread(buffer, 1, rec.length, d->image) != rec.length)) {
        d->status |= RAW_TAPE_STAT_ERROR;
        return -1;
    }
    *actual_length = rec.length;
    if (rec.length == RAW_TAPE_MARK) {
        *actual_length = 0;
        d->status |= RAW_TAPE_STAT_FILEMARK;
    }
    d->position = forward ? index + 1 : index;
    if (d->position == 0) d->status |= RAW_TAPE_STAT_BOT;
    if (d->position == d->record_count) d->status |= RAW_TAPE_STAT_EOT;
    return 0;
}

int raw_tape_read_forward(int drive, void *buffer, uint32_t capacity, uint32_t *actual_length) {
    return read_record(drive, buffer, capacity, actual_length, true);
}

int raw_tape_read_backward(int drive, void *buffer, uint32_t capacity, uint32_t *actual_length) {
    return read_record(drive, buffer, capacity, actual_length, false);
}

static int space(int drive, bool forward, bool to_mark) {
    if (drive < 0 || drive >= RAW_TAPE_DRIVES || !drives[drive].mounted) return -1;
    raw_drive_t *d = &drives[drive];
    d->status &= ~(RAW_TAPE_STAT_BOT | RAW_TAPE_STAT_EOT | RAW_TAPE_STAT_FILEMARK);
    bool mark = false;
    if (forward) {
        while (d->position < d->record_count) {
            indexed_record_t rec = d->records[d->position++];
            if (rec.length == RAW_TAPE_MARK) { mark = true; break; }
            if (!to_mark) break;
        }
    } else {
        while (d->position > 0) {
            indexed_record_t rec = d->records[--d->position];
            if (rec.length == RAW_TAPE_MARK) { mark = true; break; }
            if (!to_mark) break;
        }
    }
    if (mark) d->status |= RAW_TAPE_STAT_FILEMARK;
    if (d->position == 0) d->status |= RAW_TAPE_STAT_BOT;
    if (d->position == d->record_count) d->status |= RAW_TAPE_STAT_EOT;
    return 0;
}

int raw_tape_space_block(int drive, bool forward) { return space(drive, forward, false); }
int raw_tape_space_file(int drive, bool forward) { return space(drive, forward, true); }

int raw_tape_rewind(int drive) {
    if (drive < 0 || drive >= RAW_TAPE_DRIVES || !drives[drive].mounted) return -1;
    drives[drive].position = 0;
    drives[drive].status = RAW_TAPE_STAT_READY | RAW_TAPE_STAT_BOT;
    return 0;
}

uint32_t raw_tape_status(int drive) {
    return drive >= 0 && drive < RAW_TAPE_DRIVES ? drives[drive].status : 0;
}

/* Writable media.  A write goes where the tape is positioned: everything recorded after that point is erased
 * (as on a real drive, which cannot leave stale data past a write), the new record or file mark is appended to
 * the image, the image is cut to the new end, and the sidecar record map is rewritten so that a later mount
 * reads back exactly what was written.  Read-only mounts refuse writes and leave every byte alone. */
static int manifest_rewrite(raw_drive_t *d) {
    char tmp[sizeof(d->manifest_path) + 8];
    snprintf(tmp, sizeof(tmp), "%s.tmp", d->manifest_path);
    FILE *m = fopen(tmp, "w");
    if (!m) return -1;
    for (size_t i = 0; i < d->record_count; i++) {
        if (d->records[i].length == RAW_TAPE_MARK) fprintf(m, "mark\n");
        else fprintf(m, "record %u\n", (unsigned)d->records[i].length);
    }
    int bad = ferror(m);
    if (fclose(m) != 0 || bad) { remove(tmp); return -1; }
    return rename(tmp, d->manifest_path) == 0 ? 0 : -1;
}

static int append_at_position(int drive, const void *buffer, uint32_t length, bool mark) {
    raw_drive_t *d = &drives[drive];
    if (d->write_protect) {
        d->status |= RAW_TAPE_STAT_WRITE_PROT | RAW_TAPE_STAT_ERROR;
        return -1;
    }
    if (!mark && length == 0) {
        /* The sidecar grammar has no zero-length record, so one could not be read back. */
        d->status |= RAW_TAPE_STAT_ERROR;
        return -1;
    }
    size_t pos = d->position;
    if (pos + 1 > d->capacity) {
        size_t next = d->capacity ? d->capacity * 2 : 64;
        if (next < pos + 1) next = pos + 1;
        indexed_record_t *grown = realloc(d->records, next * sizeof(*d->records));
        if (!grown) { d->status |= RAW_TAPE_STAT_ERROR; return -1; }
        d->records = grown;
        d->capacity = next;
    }
    /* The new record starts where the old one at this position started, or at the end of the payload. */
    uint64_t at = pos < d->record_count ? d->records[pos].offset : d->data_end;
    uint64_t bytes = mark ? 0 : length;
    if (fseeko(d->image, (off_t)at, SEEK_SET) != 0 ||
        (bytes && fwrite(buffer, 1, (size_t)bytes, d->image) != (size_t)bytes) ||
        fflush(d->image) != 0 ||
        ftruncate(fileno(d->image), (off_t)(at + bytes)) != 0) {
        d->status |= RAW_TAPE_STAT_ERROR;
        return -1;
    }
    d->records[pos].offset = at;
    d->records[pos].length = mark ? RAW_TAPE_MARK : length;
    d->record_count = pos + 1;
    d->data_end = at + bytes;
    d->position = pos + 1;
    if (manifest_rewrite(d) != 0) {
        d->status |= RAW_TAPE_STAT_ERROR;
        return -1;
    }
    d->status &= ~(RAW_TAPE_STAT_WRITE_PROT | RAW_TAPE_STAT_ERROR | RAW_TAPE_STAT_BOT | RAW_TAPE_STAT_EOT |
                   RAW_TAPE_STAT_FILEMARK);
    d->status |= RAW_TAPE_STAT_READY;
    if (d->position == 0) d->status |= RAW_TAPE_STAT_BOT;
    if (d->position == d->record_count) d->status |= RAW_TAPE_STAT_EOT;
    if (mark) d->status |= RAW_TAPE_STAT_FILEMARK;
    return 0;
}

int raw_tape_write_forward(int drive, const void *buffer, uint32_t length) {
    if (drive < 0 || drive >= RAW_TAPE_DRIVES) return -1;
    raw_drive_t *d = &drives[drive];
    if (!d->mounted) return -1;
    if (!buffer && length) return -1;
    return append_at_position(drive, buffer, length, false);
}

/* Writing backwards is not a tape operation this backend models (a record is always laid down going forward), so
 * it is refused with an error rather than pretending to succeed. */
int raw_tape_write_backward(int drive, const void *buffer, uint32_t length) {
    (void)buffer; (void)length;
    if (drive < 0 || drive >= RAW_TAPE_DRIVES) return -1;
    raw_drive_t *d = &drives[drive];
    if (!d->mounted) return -1;
    d->status |= RAW_TAPE_STAT_ERROR;
    return -1;
}

int raw_tape_write_mark(int drive) {
    if (drive < 0 || drive >= RAW_TAPE_DRIVES) return -1;
    raw_drive_t *d = &drives[drive];
    if (!d->mounted) return -1;
    return append_at_position(drive, NULL, 0, true);
}
