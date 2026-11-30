#ifndef RAW_TAPE_H
#define RAW_TAPE_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

typedef struct raw_drive_t raw_drive_t;

#define RAW_TAPE_STAT_READY    0x01u
#define RAW_TAPE_STAT_BOT      0x02u
#define RAW_TAPE_STAT_EOT      0x04u
#define RAW_TAPE_STAT_FILEMARK 0x08u
#define RAW_TAPE_STAT_ERROR    0x80u
#define RAW_TAPE_STAT_WRITE_PROT 0x10u
#define RAW_TAPE_DRIVE_COUNT 8
#define RAW_TAPE_MARK UINT32_MAX
#define RAW_TAPE_STAT_BOT      0x02u
#define RAW_TAPE_STAT_EOT      0x04u
#define RAW_TAPE_STAT_FILEMARK 0x08u
#define RAW_TAPE_STAT_ERROR    0x80u
#define RAW_TAPE_STAT_WRITE_PROT 0x10u
#define RAW_TAPE_DRIVE_COUNT 8
#define RAW_TAPE_MARK UINT32_MAX

/* Sidecar grammar: one `record <byte-length> [repeat-count]` or `mark` per line.
 * Entries concatenate over the image bytes; marks consume no payload bytes. */

/* Write support. The raw-tape backend is mounted read-only by default; media
 * that was opened from a host file are treated as immutable (the device returns
 * write-protected status). Write-gated variants share the same signature as the
 * read variants so the MMIO dispatch can route them uniformly; they fail with
 * -1 and raise RAW_TAPE_STAT_WRITE_PROT | RAW_TAPE_STAT_ERROR on read-only
 * media. */

int raw_tape_write_forward(int drive, const void *buffer, uint32_t length);
int raw_tape_write_backward(int drive, const void *buffer, uint32_t length);
int raw_tape_write_mark(int drive);

void raw_tape_init(void);
int raw_tape_mount(int drive, const char *image_path, bool write_protect,
                   const char *manifest_path);
int raw_tape_unmount(int drive);
bool raw_tape_is_mounted(int drive);
struct raw_drive_t *raw_tape_drive_ptr(int drive);
FILE *raw_tape_drive_image(const struct raw_drive_t *d);
int raw_tape_read_forward(int drive, void *buffer, uint32_t capacity,
                          uint32_t *actual_length);
int raw_tape_read_backward(int drive, void *buffer, uint32_t capacity,
                           uint32_t *actual_length);

void raw_tape_init(void);
int raw_tape_mount(int drive, const char *image_path, bool write_protect,
                   const char *manifest_path);
int raw_tape_unmount(int drive);
bool raw_tape_is_mounted(int drive);
struct raw_drive_t *raw_tape_drive_ptr(int drive);
FILE *raw_tape_drive_image(const struct raw_drive_t *d);
int raw_tape_read_forward(int drive, void *buffer, uint32_t capacity,
                          uint32_t *actual_length);
int raw_tape_read_backward(int drive, void *buffer, uint32_t capacity,
                           uint32_t *actual_length);
int raw_tape_space_block(int drive, bool forward);
int raw_tape_space_file(int drive, bool forward);
int raw_tape_rewind(int drive);
uint32_t raw_tape_status(int drive);
int raw_tape_space_file(int drive, bool forward);
int raw_tape_rewind(int drive);
uint32_t raw_tape_status(int drive);

#endif
