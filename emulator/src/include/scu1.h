#ifndef SCU1_H
#define SCU1_H

#include "vme.h"
#include <stdint.h>
#include <stdbool.h>

/* EMAS2 SCU1 Block 3 Infrastructure Support */
#define SCU1_REQUIRED           true

/* SCU1 Infrastructure Constants (PSD sheet 27) */
#define SCU1_INFRA_CODE        0x01U    /* Infrastructure: SCU1 only */

/* SCU1 Block 3 Register Addresses (64-bit external block) */
#define SCU1_REG_CFLAGA           0x00U          /* Channel flag address register */
#define SCU1_REG_PCFLAGA          0x10U          /* Poll channel flag address register */
#define SCU1_REG_CCFLAGA          0x20U          /* Connect channel flag address register */
#define SCU1_REG_DCU              0x30U          /* DCU status register */
#define SCU1_REG_CRESP0           0x40U          /* Command response 0 register */
#define SCU1_REG_CRESP1           0x50U          /* Command response 1 register */
#define SCU1_REG_TCBR             0x60U          /* Task control block response register */

/* SCU1 Block 3 TCB Structure (EMAS2 stboot1s.asm) */
#define TCB0_OFFSET              0x00U          /* TCB command/status */
#define TCB1_OFFSET              0x04U          /* Data segment base address */
#define TCB2_OFFSET              0x08U          /* Descriptor */
#define TCB3_OFFSET              0x0CU          /* Destination address */
#define TCB4_OFFSET              0x10U          /* Next TCB address */
#define TCBR_OFFSET              0x14U          /* Response word */

/* SCU1 Block 3 Command Values */
#define TCB_CMD_READ             0x02U          /* Read stream */
#define TCB_CMD_REWIND           0x38U          /* Rewind stream */
#define TCB_CMD_SKIPD            0x200U         /* Skip data (EMAS stboot1s.asm SKIPD X'200') */
#define TCB_CMD_SKIPW            0x68U          /* Skip words */
#define TCB_CMD_SENSE            0x04U          /* Sense (disc23s.imp:915, GROPE SENSE 0x2C404004) */
#define TCB_CMD_IDENTIFY         0x0AU          /* Identify (gdc03s.imp:1271, 0x2F00400A) */
#define TCB_CMD_SENDPROP         0x0EU          /* Send property codes (GROPE SENDPROP 0x2C40400E) */

/* DCU1 interrupt word (INTWD, gdc03s.imp:689 / grope22s.imp DO): DCU number<<24 | flags | stream. */
#define DCU_INT_STREAM_INT       0x00200000U
#define DCU_INT_TTERM            0x00008000U    /* a TCB terminated */
#define DCU_INT_CONNECT_TERM     0x00201000U    /* stream connected */
#define DCU_INT_DISCONNECT_TERM  0x00202000U

/* SCU1 Block 3 Status Values */
/* TCBR success rule (stboot1s.asm FIREWR and supervisor/enter18s.imp): the
 * bootstrap spins while TCBR is zero, then treats the response as success when
 * TCBR AND OKMASK is zero. So a response is success when it is non-zero and
 * bits 31 and 30 are clear. The value 0x1 meets this rule, but the exact word
 * the controller writes is not in the project. */
#define TCBR_OK_MASK             0x10000001U    /* Normal termination: TERMINATED (0x10000000, grope22s GROPE(3) ignores a stream without it), bits 31 and 30 clear */
#define TCBR_TM_MASK             TMMASK         /* Transfer marked */
#define TCBR_ERROR_MASK          0x40000000U    /* Error (sets bit 30, fails the OKMASK test) */

/* SCU1 Block 3 Status Constants */
#define OKMASK              0xC0000000U      /* Failure mask: EMAS branches to error when bit 31 or 30 is set */
#define TMMASK              0x02000000U      /* Transfer marked flag */

/* SCU1 Block 3 Functions */
void scu1_init(void);
void scu1_block3_write64(system_t *sys, uint32_t addr, uint64_t data);
uint64_t scu1_block3_read64(system_t *sys, uint32_t addr);

/* SCU1 Infrastructure Detection */
bool scu1_is_scu1_infrastructure(system_t *sys);

/* SCU1 Device Configuration */
void scu1_configure_devices(system_t *sys);

/* DCU1 interrupt words queued by activate operations.  The class-4 delivery path in cpu.c uses the oldest
 * as the interrupt's parameter (peek), and removes it once the interrupt has been taken (pop). */
bool scu1_peek_interrupt_word(uint32_t *word);
void scu1_pop_interrupt_word(void);
bool scu1_interrupt_words_pending(void);

/* Called every few thousand beats: host console input for an S-series terminal stream. */
void scu1_poll(system_t *sys);

#endif
