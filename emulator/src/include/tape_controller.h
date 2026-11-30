#ifndef TAPE_CONTROLLER_H
#define TAPE_CONTROLLER_H

#include "vme.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

#define NUM_TAPE_DRIVES 8

/* Tape Commands */
#define TAPE_CMD_READ_FORWARD    0x10
#define TAPE_CMD_READ_BACKWARD   0x11
#define TAPE_CMD_WRITE           0x12
#define TAPE_CMD_WRITE_MARK      0x13
#define TAPE_CMD_FSB             0x14  /* Forward Space Block */
#define TAPE_CMD_BSB             0x15  /* Backward Space Block */
#define TAPE_CMD_FSF             0x16  /* Forward Space File */
#define TAPE_CMD_BSF             0x17  /* Backward Space File */
#define TAPE_CMD_REWIND          0x18
#define TAPE_CMD_REWIND_UNLOAD   0x19
#define TAPE_CMD_ERASE_GAP       0x1A
#define TAPE_CMD_NOP             0x1B

/* Tape Status Flags */
#define TAPE_STAT_READY          0x01  /* Drive ready */
#define TAPE_STAT_BOT            0x02  /* Beginning of Tape */
#define TAPE_STAT_EOT            0x04  /* End of Tape */
#define TAPE_STAT_FILEMARK       0x08  /* File mark detected */
#define TAPE_STAT_WRITE_PROT     0x10  /* Write protected (no write ring) */
#define TAPE_STAT_BUSY           0x20  /* Drive busy */
#define TAPE_STAT_ERROR          0x80  /* Error condition */

/* Tape Record Format (simh .tap):
 * uint32_t leading_len (big-endian)
 * payload[leading_len]
 * uint32_t trailing_len (big-endian, must match leading_len)
 * 
 * File mark: leading_len == 0, trailing_len == 0
 * EOT marker: leading_len == 0xFFFFFFFF
 */

typedef enum {
    TAPE_DENSITY_800_BPI  = 0,  /* NRZI */
    TAPE_DENSITY_1600_BPI = 1,  /* PE - Phase Encoded */
    TAPE_DENSITY_6250_BPI = 2,  /* GCR - Group Coded Recording */
} tape_density_t;

typedef struct {
    FILE* fp;
    char path[256];
    bool write_protect;
    bool at_bot;
    bool at_eot;
    bool last_was_filemark;
    uint64_t position;
    uint32_t record_index;
    uint32_t status;
    tape_density_t density;
    bool mounted;
} TapeDrive;

typedef struct {
    TapeDrive drives[NUM_TAPE_DRIVES];
    int selected_drive;
    uint32_t status;
    uint32_t sense;
    bool busy;
} TapeControllerState;

/* Initialize tape controller */
void tape_controller_init(void);

/* Drive management */
int tape_mount(int drive, const char* path, bool write_protect);
int tape_unmount(int drive);
bool tape_is_mounted(int drive);

/* Tape operations */
int tape_read_forward(int drive, void* buffer, uint32_t max_len, uint32_t* actual_len);
int tape_read_backward(int drive, void* buffer, uint32_t max_len, uint32_t* actual_len);
int tape_write(int drive, const void* buffer, uint32_t len);
int tape_write_mark(int drive);
int tape_fsb(int drive);
int tape_bsb(int drive);
int tape_fsf(int drive);
int tape_bsf(int drive);
int tape_rewind(int drive);
int tape_rewind_unload(int drive);
int tape_erase_gap(int drive);

/* Status */
uint32_t tape_get_status(int drive);
void tape_set_status(int drive, uint32_t status);
void tape_clear_status(int drive, uint32_t status);

/* Utility */
void tape_print_status(int drive);
TapeControllerState* tape_controller_get_state(void);
TapeDrive* tape_controller_get_drive(int drive);
int tape_controller_select_drive(int drive);

#endif /* TAPE_CONTROLLER_H */