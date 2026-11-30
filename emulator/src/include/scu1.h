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

/* SCU1 Block 3 Status Values */
/* TCBR success rule (stboot1s.asm FIREWR and supervisor/enter18s.imp): the
 * bootstrap spins while TCBR is zero, then treats the response as success when
 * TCBR AND OKMASK is zero. So a response is success when it is non-zero and
 * bits 31 and 30 are clear. The value 0x1 meets this rule, but the exact word
 * the controller writes is not in the project. */
#define TCBR_OK_MASK             0x00000001U    /* Normal termination (non-zero, bits 31 and 30 clear) */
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

#endif
