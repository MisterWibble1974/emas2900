#include "vme.h"
#include "scu1.h"
#include "raw_tape.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>

/* Simple test framework */
#define ASSERT_EQ(expected, actual, msg) do { \
    if ((expected) != (actual)) { \
        printf("FAILED: %s (%llu != %llu)\n", msg, (unsigned long long)(expected), (unsigned long long)(actual)); \
        exit(1); \
    } else { \
        printf("PASSED: %s\n", msg); \
    } \
} while(0)

#define ASSERT_TRUE(condition, msg) do { \
    if (!(condition)) { \
        printf("FAILED: %s\n", msg); \
        exit(1); \
    } else { \
        printf("PASSED: %s\n", msg); \
    } \
} while(0)

static system_t test_sys;

void setup_test_system() {
    if (test_sys.main_store) mem_shutdown(&test_sys);
    memset(&test_sys, 0, sizeof(system_t));
    cpu_init(&test_sys);
    mem_init(&test_sys);  /* identity segment map, so guest addresses translate */
    test_sys.ocp_characteristics = (0x01u << IMGLINE_INFRA_SHIFT);  /* SCU1 infrastructure: code 0x01 */
    test_sys.master_beats = 0;
}

void teardown_test_system() {
    if (test_sys.main_store) {
        free(test_sys.main_store);
        test_sys.main_store = NULL;
    }
}

void test_scu1_infrastructure_detection() {
    printf("=== Testing SCU1 Infrastructure Detection ===\n");
    
    setup_test_system();
    
    /* Test SCU1 infrastructure detection */
    bool is_scu1 = scu1_is_scu1_infrastructure(&test_sys);
    ASSERT_TRUE(is_scu1, "SCU1 infrastructure detection");
    
    printf("SCU1 infrastructure detection PASSED\n");
}

void test_scu1_init() {
    printf("=== Testing SCU1 Initialization ===\n");
    
    setup_test_system();
    scu1_init();
    scu1_configure_devices(&test_sys);
    
    /* Verify configuration was successful */
    bool is_scu1 = scu1_is_scu1_infrastructure(&test_sys);
    ASSERT_TRUE(is_scu1, "SCU1 initialization configuration");
    
    printf("SCU1 initialization PASSED\n");
}

void test_scu1_block3_registers() {
    printf("=== Testing SCU1 Block 3 Register Operations ===\n");
    
    setup_test_system();
    scu1_init();
    scu1_configure_devices(&test_sys);
    
    /* Test CFLAGA register write */
    scu1_block3_write64(&test_sys, SCU1_REG_CFLAGA, 0x123456789ABCDEF0ULL);
    uint64_t cflaga = scu1_block3_read64(&test_sys, SCU1_REG_CFLAGA);
    ASSERT_EQ(0x123456789ABCDEF0ULL, cflaga, "SCU1 CFLAGA register write/read");
    
    /* Test PCFLAGA register write */
    scu1_block3_write64(&test_sys, SCU1_REG_PCFLAGA, 0x5555555555555555ULL);
    uint64_t pcflaga = scu1_block3_read64(&test_sys, SCU1_REG_PCFLAGA);
    ASSERT_EQ(0x5555555555555555ULL, pcflaga, "SCU1 PCFLAGA register write/read");
    
    /* Test CCFLAGA register write */
    scu1_block3_write64(&test_sys, SCU1_REG_CCFLAGA, 0xAAAAAAAABBBBBBBBULL);
    uint64_t ccflaga = scu1_block3_read64(&test_sys, SCU1_REG_CCFLAGA);
    printf("DEBUG: CCFLAGA write/read - expected: 0x%llx, actual: 0x%llx\n", (unsigned long long)0xAAAAAAAABBBBBBBBULL, (unsigned long long)ccflaga);
    ASSERT_EQ(0xAAAAAAAABBBBBBBBULL, ccflaga, "SCU1 CCFLAGA register write/read");
    
    /* Test DCU register write */
    scu1_block3_write64(&test_sys, SCU1_REG_DCU, 0xCCCCCCCCULL);
    uint64_t dcu = scu1_block3_read64(&test_sys, SCU1_REG_DCU);
    ASSERT_EQ(0xCCCCCCCCULL, dcu, "SCU1 DCU register write/read");
    
    /* Test CRESP0 register write */
    scu1_block3_write64(&test_sys, SCU1_REG_CRESP0, 0xEEEEEEEEEEEEEEFull);
    uint64_t cresp0 = scu1_block3_read64(&test_sys, SCU1_REG_CRESP0);
    ASSERT_EQ(0xEEEEEEEEEEEEEEFull, cresp0, "SCU1 CRESP0 register write/read");
    
    /* Test CRESP1 register write */
    scu1_block3_write64(&test_sys, SCU1_REG_CRESP1, 0xFFFFFFFFFFFFFFFULL);
    uint64_t cresp1 = scu1_block3_read64(&test_sys, SCU1_REG_CRESP1);
    ASSERT_EQ(0xFFFFFFFFFFFFFFFULL, cresp1, "SCU1 CRESP1 register write/read");
    
    printf("SCU1 Block 3 register operations PASSED\n");
}

void test_scu1_connect_operations() {
    printf("=== Testing SCU1 Connect Operations ===\n");
    
    setup_test_system();
    scu1_init();
    scu1_configure_devices(&test_sys);
    
    /* Test connect operation (CFLAGA with trigger bit set) */
    uint64_t connect_data = 0x8000000000000000ULL;  /* Trigger bit set */
    scu1_block3_write64(&test_sys, SCU1_REG_CFLAGA, connect_data);
    
    /* Verify CFLAG register cleared and interrupt set */
    uint64_t cflaga = scu1_block3_read64(&test_sys, SCU1_REG_CFLAGA);
    ASSERT_EQ(0ULL, cflaga, "CFLAG register cleared after connect");
    
    printf("SCU1 connect operations PASSED\n");
}

void test_scu1_cpu_block3_integration() {
    printf("=== Testing CPU to SCU1 Block 3 Integration ===\n");
    
    setup_test_system();
    scu1_init();
    scu1_configure_devices(&test_sys);
    
    /* Image Store Address for Block 3 (port 0, reg 0x20: Stream Area Base / CCFLAGA) */
    uint32_t is_ccflaga = 0x60000020U;
    uint32_t is_cflaga  = 0x60000000U;
    uint32_t is_pcflaga = 0x60000010U;
    
    /* Write stream area base (CCARA) with dynamic TCB base at real address 0x2000 */
    uint64_t ccara_val = 0x0003C00000002000ULL;
    bool w_ok = cpu_image_store_write(&test_sys, is_ccflaga, ccara_val);
    ASSERT_TRUE(w_ok, "CPU 64-bit image store write to Block 3 CCFLAGA");
    
    /* Verify readback through scu1 */
    uint64_t read_cc = scu1_block3_read64(&test_sys, is_ccflaga);
    ASSERT_EQ(ccara_val, read_cc, "Block 3 CCFLAGA readback matches written CCARA");
    
    /* Set up an in-memory TCB at real address 0x2000 with REWIND command */
    mem_write32_phys(&test_sys, 0x2000 + TCB0_OFFSET, TCB_CMD_REWIND);
    mem_write32_phys(&test_sys, 0x2000 + TCBR_OFFSET, 0);
    
    /* The stream-base write above must not start a channel operation */
    ASSERT_EQ(0U, mem_read32_phys(&test_sys, 0x2000 + TCBR_OFFSET), "CCFLAGA write does not run the TCB");
    
    /* Trigger channel I/O via 64-bit CFLAGA write */
    uint64_t fire_cmd = 0x8000000000000001ULL;  /* Trigger bit (bit 63) set */
    w_ok = cpu_image_store_write(&test_sys, is_cflaga, fire_cmd);
    ASSERT_TRUE(w_ok, "CPU 64-bit image store write to Block 3 CFLAGA trigger");
    
    /* Trigger should be accepted and cleared */
    uint32_t out_word = 0xFFFFFFFFU;
    bool r_ok = cpu_image_store_read(&test_sys, is_cflaga, &out_word);
    ASSERT_TRUE(r_ok, "CPU image store read of Block 3 CFLAGA");
    ASSERT_EQ(0U, out_word, "Block 3 CFLAGA top word is 0 after channel accept");
    
    /* In-memory TCB response should be updated to OK */
    uint32_t tcbr = mem_read32_phys(&test_sys, 0x2000 + TCBR_OFFSET);
    ASSERT_EQ(TCBR_OK_MASK, tcbr, "In-memory TCB response word (TCBR) updated to TCBR_OK_MASK");
    ASSERT_EQ(0U, tcbr & OKMASK, "Success response has bits 31 and 30 clear (EMAS reads zero)");
    
    /* Read PCFLAGA to clear pending interrupt */
    r_ok = cpu_image_store_read(&test_sys, is_pcflaga, &out_word);
    ASSERT_TRUE(r_ok, "CPU image store read of Block 3 PCFLAGA");
    
    teardown_test_system();
    printf("CPU to SCU1 Block 3 integration PASSED\n");
}

/* A READ TCB must copy the next tape record into guest memory at TCB3 and
 * report success in TCBR. Uses a two-record tape: "HELLO" then a filemark. */
void test_scu1_tcb_read_from_tape() {
    printf("=== Testing SCU1 TCB READ from tape ===\n");

    setup_test_system();
    scu1_init();
    scu1_configure_devices(&test_sys);

    const char *img = "/tmp/scu1_read_test.tape";
    const char *man = "/tmp/scu1_read_test.manifest";
    FILE *f = fopen(img, "wb");
    ASSERT_TRUE(f != NULL, "create test tape image");
    fwrite("HELLO", 1, 5, f);
    fclose(f);
    f = fopen(man, "w");
    ASSERT_TRUE(f != NULL, "create test tape manifest");
    fprintf(f, "record 5\nmark\n");
    fclose(f);
    ASSERT_EQ(0, raw_tape_mount(0, img, true, man), "mount test tape on drive 0");

    /* TCB at real 0x2000: READ 5 bytes into real 0x3000 */
    mem_write32_phys(&test_sys, 0x2000 + TCB0_OFFSET, TCB_CMD_READ);
    mem_write32_phys(&test_sys, 0x2000 + TCB2_OFFSET, 5);
    mem_write32_phys(&test_sys, 0x2000 + TCB3_OFFSET, 0x3000);
    mem_write32_phys(&test_sys, 0x2000 + TCBR_OFFSET, 0);

    uint64_t ccara_val = 0x0003C00000002000ULL;
    cpu_image_store_write(&test_sys, 0x60000020U, ccara_val);
    cpu_image_store_write(&test_sys, 0x60000000U, 0x8000000000000001ULL);

    ASSERT_EQ(0x48U, mem_read8_phys(&test_sys, 0x3000), "READ copies first byte 'H' to guest memory");
    ASSERT_EQ(0x4FU, mem_read8_phys(&test_sys, 0x3004), "READ copies last byte 'O' to guest memory");
    ASSERT_EQ(TCBR_OK_MASK, mem_read32_phys(&test_sys, 0x2000 + TCBR_OFFSET), "READ sets TCBR to OK");

    /* An untranslatable destination must fail the TCB without consuming the
     * record. Re-mount the tape so the record is unread again, then point TCB3
     * at 0x01000000, which is beyond the identity-mapped store and faults. */
    ASSERT_EQ(0, raw_tape_mount(0, img, true, man), "remount test tape for fault case");
    mem_write32_phys(&test_sys, 0x2000 + TCB0_OFFSET, TCB_CMD_READ);
    mem_write32_phys(&test_sys, 0x2000 + TCB2_OFFSET, 5);
    mem_write32_phys(&test_sys, 0x2000 + TCB3_OFFSET, 0x01000000);
    mem_write32_phys(&test_sys, 0x2000 + TCBR_OFFSET, 0);
    cpu_image_store_write(&test_sys, 0x60000000U, 0x8000000000000001ULL);
    ASSERT_EQ(TCBR_ERROR_MASK, mem_read32_phys(&test_sys, 0x2000 + TCBR_OFFSET), "untranslatable destination sets TCBR error");
    ASSERT_TRUE((mem_read32_phys(&test_sys, 0x2000 + TCBR_OFFSET) & OKMASK) != 0, "error response fails the OKMASK test");

    raw_tape_unmount(0);
    remove(img);
    remove(man);
    teardown_test_system();
    printf("SCU1 TCB READ from tape PASSED\n");
}

void test_scu1_tcb_completion_raises_irq() {
    printf("=== Testing SCU1 TCB completion raises console I/O IRQ ===\n");

    setup_test_system();
    scu1_init();
    scu1_configure_devices(&test_sys);

    /* Latch a TCB base via CCFLAGA so the trigger runs a TCB */
    uint64_t ccara_val = 0x0003C00000002000ULL;
    cpu_image_store_write(&test_sys, 0x60000020U, ccara_val);
    mem_write32_phys(&test_sys, 0x2000 + TCB0_OFFSET, TCB_CMD_REWIND);
    mem_write32_phys(&test_sys, 0x2000 + TCBR_OFFSET, 0);

    /* Clear any pending interrupts from setup */
    test_sys.cpu->pending_interrupts = 0;

    /* Trigger channel I/O via CFLAGA */
    cpu_image_store_write(&test_sys, 0x60000000U, 0x8000000000000001ULL);

    ASSERT_TRUE((test_sys.cpu->pending_interrupts & (1U << INT_PRIO_CONSOLE_IO)) != 0,
                "CFLAGA trigger raises INT_PRIO_CONSOLE_IO");

    /* After trigger, polling PCFLAGA must read 0 so FIREIO's CST poll completes */
    uint32_t pcflag = 0xFFFFFFFFU;
    bool pc_ok = cpu_image_store_read(&test_sys, 0x60000010U, &pcflag);
    ASSERT_TRUE(pc_ok, "PCFLAGA read after trigger succeeds");
    ASSERT_EQ(0U, pcflag, "PCFLAGA reads 0 after channel completion");

    teardown_test_system();
    printf("SCU1 TCB completion IRQ PASSED\n");
}

/* Simulate the stboot1s FIREIO handshake: connect (CFLAG1+CFLAG2 store),
 * wait-for-accept poll on CFLAGA, then wait-for-response poll on TCBR,
 * and verify success (TCBR & OKMASK == 0) plus PCFLAGA completion. */
void test_scu1_fireio_handshake() {
    printf("=== Testing SCU1 FIREIO handshake ===\n");

    setup_test_system();
    scu1_init();
    scu1_configure_devices(&test_sys);

    const char *img = "/tmp/scu1_fireio_test.tape";
    const char *man = "/tmp/scu1_fireio_test.manifest";
    FILE *f = fopen(img, "wb");
    ASSERT_TRUE(f != NULL, "create test tape image");
    fwrite("HELLO", 1, 5, f);
    fclose(f);
    f = fopen(man, "w");
    ASSERT_TRUE(f != NULL, "create test tape manifest");
    fprintf(f, "record 5\nmark\n");
    fclose(f);
    ASSERT_EQ(0, raw_tape_mount(0, img, true, man), "mount test tape on drive 0");

    /* TCB at real 0x2000: READ 5 bytes into real 0x3000 */
    mem_write32_phys(&test_sys, 0x2000 + TCB0_OFFSET, TCB_CMD_READ);
    mem_write32_phys(&test_sys, 0x2000 + TCB2_OFFSET, 5);
    mem_write32_phys(&test_sys, 0x2000 + TCB3_OFFSET, 0x3000);
    mem_write32_phys(&test_sys, 0x2000 + TCBR_OFFSET, 0);

    uint64_t ccara_val = 0x0003C00000002000ULL;
    cpu_image_store_write(&test_sys, 0x60000020U, ccara_val);

    /* Connect: CFLAG1 (0x80000000) in high word, stream in low word */
    uint64_t fire_cmd = 0x8000000000000003ULL;
    cpu_image_store_write(&test_sys, 0x60000000U, fire_cmd);

    /* FIREW accept poll: CFLAGA must read 0 */
    uint32_t cflag = 0xFFFFFFFFU;
    bool rok = cpu_image_store_read(&test_sys, 0x60000000U, &cflag);
    ASSERT_TRUE(rok, "FIREW CFLAGA read succeeds");
    ASSERT_EQ(0U, cflag, "FIREW accept poll reads 0");

    /* FIREWR: TCBR must be non-zero */
    uint32_t tcbr = mem_read32_phys(&test_sys, 0x2000 + TCBR_OFFSET);
    ASSERT_TRUE(tcbr != 0, "FIREWR TCBR is non-zero");
    ASSERT_EQ(0U, tcbr & OKMASK, "FIREWR success: TCBR & OKMASK == 0");

    /* PCFLAGA completion poll reads 0 */
    uint32_t pcflag = 0xFFFFFFFFU;
    rok = cpu_image_store_read(&test_sys, 0x60000010U, &pcflag);
    ASSERT_TRUE(rok, "PCFLAGA completion read succeeds");
    ASSERT_EQ(0U, pcflag, "PCFLAGA reads 0 after completion");

    raw_tape_unmount(0);
    remove(img);
    remove(man);
    teardown_test_system();
    printf("SCU1 FIREIO handshake PASSED\n");
}

/* DCU1 activate words as CHOPSUPE and gdc03s write them (high word = TCB virtual address, low word =
 * op<<24 | stream) and chained TCBs (NTCB, chain flag 0x00400000). */
void test_scu1_dcu1_activate_and_chain() {
    printf("=== Testing SCU1 DCU1 activate word and TCB chains ===\n");
    setup_test_system();
    scu1_init();
    scu1_configure_devices(&test_sys);
    const uint32_t A = 0x2000, B = 0x2100;

    /* Connect sets the stream's state and runs no TCB. */
    mem_write32_phys(&test_sys, A + TCB0_OFFSET, TCB_CMD_REWIND);
    mem_write32_phys(&test_sys, A + TCBR_OFFSET, 0);
    scu1_block3_write64(&test_sys, SCU1_REG_CFLAGA, ((uint64_t)A << 32) | 0x03000005u);
    ASSERT_EQ(0U, mem_read32_phys(&test_sys, A + TCBR_OFFSET), "connect activate runs no TCB");
    ASSERT_EQ(0ULL, scu1_block3_read64(&test_sys, SCU1_REG_CFLAGA), "connect activate is accepted (CFLAGA reads 0)");

    /* Start runs the TCB at the virtual address in the high word. */
    scu1_block3_write64(&test_sys, SCU1_REG_CFLAGA, ((uint64_t)A << 32) | 0x01000005u);
    ASSERT_EQ(TCBR_OK_MASK, mem_read32_phys(&test_sys, A + TCBR_OFFSET), "start activate runs the TCB at TCBAD");

    /* A chain: A has the chain flag and NTCB=B; B is an unsupported command, so it answers with an error. */
    mem_write32_phys(&test_sys, A + TCB0_OFFSET, TCB_CMD_REWIND | 0x00400000u);
    mem_write32_phys(&test_sys, A + TCB4_OFFSET, B);
    mem_write32_phys(&test_sys, A + TCBR_OFFSET, 0);
    mem_write32_phys(&test_sys, B + TCB0_OFFSET, 0x7Fu);  /* an op the model does not know */
    mem_write32_phys(&test_sys, B + TCBR_OFFSET, 0);
    scu1_block3_write64(&test_sys, SCU1_REG_CFLAGA, ((uint64_t)A << 32) | 0x01000005u);
    ASSERT_EQ(TCBR_OK_MASK, mem_read32_phys(&test_sys, A + TCBR_OFFSET), "chain: first TCB completes");
    ASSERT_EQ(TCBR_ERROR_MASK, mem_read32_phys(&test_sys, B + TCBR_OFFSET), "chain: NTCB is followed");

    /* Without the chain flag NTCB is ignored. */
    mem_write32_phys(&test_sys, A + TCB0_OFFSET, TCB_CMD_REWIND);
    mem_write32_phys(&test_sys, B + TCBR_OFFSET, 0);
    scu1_block3_write64(&test_sys, SCU1_REG_CFLAGA, ((uint64_t)A << 32) | 0x01000005u);
    ASSERT_EQ(0U, mem_read32_phys(&test_sys, B + TCBR_OFFSET), "chain flag clear: NTCB not followed");

    /* A TCB that points at itself stops at the hop limit instead of looping. */
    mem_write32_phys(&test_sys, A + TCB0_OFFSET, TCB_CMD_REWIND | 0x00400000u);
    mem_write32_phys(&test_sys, A + TCB4_OFFSET, A);
    scu1_block3_write64(&test_sys, SCU1_REG_CFLAGA, ((uint64_t)A << 32) | 0x01000005u);
    ASSERT_TRUE(true, "looped chain terminates");

    /* Disconnect is accepted without running a TCB. */
    mem_write32_phys(&test_sys, B + TCBR_OFFSET, 0);
    scu1_block3_write64(&test_sys, SCU1_REG_CFLAGA, ((uint64_t)B << 32) | 0x02000005u);
    ASSERT_EQ(0U, mem_read32_phys(&test_sys, B + TCBR_OFFSET), "disconnect activate runs no TCB");
    teardown_test_system();
    printf("SCU1 DCU1 activate and chain PASSED\n");
}

/* What S-series GROPE does to find a stream (grope22s.imp DO): connect and wait for the connect-term interrupt
 * word, then send-properties (8 bytes) and sense (12 bytes), each completed through the TCB response. */
void test_scu1_dcu1_stream_discovery() {
    printf("=== Testing SCU1 DCU1 stream discovery ===\n");
    setup_test_system();
    scu1_init();
    scu1_configure_devices(&test_sys);
    test_sys.device_layout.num_devices = 1;
    memset(&test_sys.device_layout.devices[0], 0, sizeof test_sys.device_layout.devices[0]);
    test_sys.device_layout.devices[0].port = 2;
    test_sys.device_layout.devices[0].trunk = 0;
    strcpy(test_sys.device_layout.devices[0].stream, "1");
    strcpy(test_sys.device_layout.devices[0].type, "terminal");
    const uint32_t T = 0x2000, BUF = 0x3000;
    uint32_t w;

    /* Connect to a stream with no device: no interrupt, so GROPE would find nothing there. */
    scu1_block3_write64(&test_sys, 0x60000000U | (2u << 22), ((uint64_t)T << 32) | 0x03000000u | 7u);
    ASSERT_TRUE(!scu1_interrupt_words_pending(), "connect to an absent stream raises no interrupt");

    /* Connect to stream 1 on port 2: connect-term interrupt word = DCU<<24 | 0x201000 | stream. */
    scu1_block3_write64(&test_sys, 0x60000000U | (2u << 22), ((uint64_t)T << 32) | 0x03000000u | 1u);
    ASSERT_TRUE(scu1_peek_interrupt_word(&w), "connect to a present stream queues an interrupt word");
    ASSERT_EQ(0x02201001U, w, "connect-term word names DCU, CONNECT TERM and stream");
    scu1_pop_interrupt_word();
    ASSERT_TRUE(!scu1_interrupt_words_pending(), "popping empties the queue");

    /* Send properties: the terminal's OP property word lands in the buffer. */
    mem_write32_phys(&test_sys, T + TCB0_OFFSET, 0x2C40400Eu);
    mem_write32_phys(&test_sys, T + TCB2_OFFSET, 8);
    mem_write32_phys(&test_sys, T + TCB3_OFFSET, BUF);
    mem_write32_phys(&test_sys, T + TCB4_OFFSET, 0);
    mem_write32_phys(&test_sys, T + TCBR_OFFSET, 0);
    mem_write32_phys(&test_sys, BUF, 0xFFFFFFFFu);
    scu1_block3_write64(&test_sys, 0x60000000U | (2u << 22), ((uint64_t)T << 32) | 0x01000000u | 1u);
    ASSERT_EQ(TCBR_OK_MASK, mem_read32_phys(&test_sys, T + TCBR_OFFSET), "send-properties completes");
    ASSERT_EQ(0x08000001U, mem_read32_phys(&test_sys, BUF), "send-properties writes the OP property word");
    ASSERT_TRUE(scu1_peek_interrupt_word(&w), "start queues a termination interrupt");
    ASSERT_EQ(0x02208001U, w, "termination word = DCU, STREAM INT, TTERM, stream");
    scu1_pop_interrupt_word();

    /* Sense: 12 bytes, zeroed. */
    for (int i = 0; i < 3; i++) mem_write32_phys(&test_sys, BUF + 4 * i, 0xFFFFFFFFu);
    mem_write32_phys(&test_sys, T + TCB0_OFFSET, 0x2C404004u);
    mem_write32_phys(&test_sys, T + TCB2_OFFSET, 12);
    mem_write32_phys(&test_sys, T + TCBR_OFFSET, 0);
    scu1_block3_write64(&test_sys, 0x60000000U | (2u << 22), ((uint64_t)T << 32) | 0x01000000u | 1u);
    ASSERT_EQ(TCBR_OK_MASK, mem_read32_phys(&test_sys, T + TCBR_OFFSET), "sense completes");
    ASSERT_EQ(0U, mem_read32_phys(&test_sys, BUF + 8), "sense zeroes all 12 bytes");
    scu1_pop_interrupt_word();

    /* Identify completes with no data. */
    mem_write32_phys(&test_sys, T + TCB0_OFFSET, 0x2F00400Au);
    mem_write32_phys(&test_sys, T + TCB2_OFFSET, 0);
    mem_write32_phys(&test_sys, T + TCBR_OFFSET, 0);
    scu1_block3_write64(&test_sys, 0x60000000U | (2u << 22), ((uint64_t)T << 32) | 0x01000000u | 1u);
    ASSERT_EQ(TCBR_OK_MASK, mem_read32_phys(&test_sys, T + TCBR_OFFSET), "identify completes");
    scu1_pop_interrupt_word();
    teardown_test_system();
    printf("SCU1 DCU1 stream discovery PASSED\n");
}

/* Disc commands over a DCU1 stream: label read after restore, and a positioned write then read back. */
void test_scu1_dcu1_disc() {
    printf("=== Testing SCU1 DCU1 disc commands ===\n");
    setup_test_system();
    scu1_init();
    scu1_configure_devices(&test_sys);
    const char *img = "scu1_disc_test.img";
    FILE *f = fopen(img, "wb");
    ASSERT_TRUE(f != NULL, "create the test disc image");
    const dcu2_drive_spec_t *sp0 = dcu2_get_drive_spec(DCU2_DRIVE_EDS100);
    const uint32_t pages = (uint32_t)sp0->cylinders * sp0->heads_per_cyl * sp0->sectors_per_track;
    fseek(f, (long)pages * 4096 - 1, SEEK_SET); fputc(0, f);
    fseek(f, 0, SEEK_SET); fwrite("VOL EMAS01 LABEL", 1, 16, f);
    fclose(f);
    ASSERT_EQ(0, dcu2_init_with_drive(&test_sys, DCU2_DRIVE_EDS100), "init EDS100");
    ASSERT_EQ(0, dcu2_load_image(&test_sys, img), "load the disc image");

    test_sys.device_layout.num_devices = 1;
    memset(&test_sys.device_layout.devices[0], 0, sizeof test_sys.device_layout.devices[0]);
    test_sys.device_layout.devices[0].port = 1;
    strcpy(test_sys.device_layout.devices[0].stream, "0");
    strcpy(test_sys.device_layout.devices[0].type, "EDS100");
    const uint32_t T = 0x2000, BUF = 0x3000, act = 0x60000000U | (1u << 22);
    const uint64_t start = ((uint64_t)T << 32) | 0x01000000u;

    /* Sense returns the disc class in its first word. */
    mem_write32_phys(&test_sys, T + TCB0_OFFSET, 0x2C004004u);
    mem_write32_phys(&test_sys, T + TCB1_OFFSET, 1);
    mem_write32_phys(&test_sys, T + TCB2_OFFSET, 32);
    mem_write32_phys(&test_sys, T + TCB3_OFFSET, BUF);
    mem_write32_phys(&test_sys, T + TCB4_OFFSET, 0);
    mem_write32_phys(&test_sys, T + TCBR_OFFSET, 0);
    scu1_block3_write64(&test_sys, act, start);
    ASSERT_EQ(TCBR_OK_MASK, mem_read32_phys(&test_sys, T + TCBR_OFFSET), "disc sense completes");
    ASSERT_EQ(0x80000000U, mem_read32_phys(&test_sys, BUF + 24), "disc sense word 6 (SENSE4) says a medium is mounted");

    /* Label read: restore (FN 0x20) and read 80 bytes, the buffer named through the STE. */
    mem_write32_phys(&test_sys, T + TCB0_OFFSET, 0x2000C012u);
    mem_write32_phys(&test_sys, T + TCB2_OFFSET, 80);
    mem_write32_phys(&test_sys, T + 28, 0x20000000u);     /* INIT FN at byte 28 */
    mem_write32_phys(&test_sys, T + TCBR_OFFSET, 0);
    mem_write32_phys(&test_sys, BUF, 0);
    scu1_block3_write64(&test_sys, act, start);
    ASSERT_EQ(TCBR_OK_MASK, mem_read32_phys(&test_sys, T + TCBR_OFFSET), "label read completes");
    ASSERT_EQ(0x3031204CU, mem_read32_phys(&test_sys, BUF), "label read returns the sector's data after its 8-byte key (\"01 L\")");

    /* Write cylinder 1, head 2, sector 2, then read it back from another buffer. */
    for (int i = 0; i < 4096; i += 4) mem_write32_phys(&test_sys, 0x4000 + i, 0xA5000000u | (uint32_t)i);
    mem_write32_phys(&test_sys, T + TCB0_OFFSET, 0x20408023u);
    mem_write32_phys(&test_sys, T + TCB2_OFFSET, 4096);
    mem_write32_phys(&test_sys, T + TCB3_OFFSET, 0x4000);
    mem_write32_phys(&test_sys, T + 28, 0x1C000000u);           /* FN = seek; SEG byte (29) unused */
    mem_write32_phys(&test_sys, T + 30, 0x00010200u | 0u);      /* CYL = 1 (30-31), HEAD = 2 (32), HDLIMIT = 0 */
    mem_write32_phys(&test_sys, T + 36, 0x00000200u);           /* SHEAD (36-37) = 0, SECT (38) = 2 */
    mem_write32_phys(&test_sys, T + TCBR_OFFSET, 0);
    scu1_block3_write64(&test_sys, act, start);
    ASSERT_EQ(TCBR_OK_MASK, mem_read32_phys(&test_sys, T + TCBR_OFFSET), "positioned write completes");
    uint8_t chk[8];
    const uint32_t lba = (1u * sp0->heads_per_cyl + 2u) * sp0->sectors_per_track + 1u;
    ASSERT_EQ(8, dcu2_read_bytes(&test_sys, lba, 4, chk, 8), "read the written page from the image");
    ASSERT_TRUE(chk[0] == 0xA5 && chk[3] == 0x04 && chk[4] == 0xA5, "the page landed at (cyl*heads+head)*sectors+sect-1");

    mem_write32_phys(&test_sys, T + TCB0_OFFSET, 0x20408022u);
    mem_write32_phys(&test_sys, T + TCB3_OFFSET, 0x5000);
    mem_write32_phys(&test_sys, T + TCBR_OFFSET, 0);
    scu1_block3_write64(&test_sys, act, start);
    ASSERT_EQ(TCBR_OK_MASK, mem_read32_phys(&test_sys, T + TCBR_OFFSET), "positioned read completes");
    ASSERT_EQ(0xA5000FFCU, mem_read32_phys(&test_sys, 0x5000 + 0xFFC), "read-back matches the written page");

    /* Out of range cylinder fails. */
    mem_write32_phys(&test_sys, T + 30, 0xFFFF0200u);
    mem_write32_phys(&test_sys, T + TCBR_OFFSET, 0);
    scu1_block3_write64(&test_sys, act, start);
    ASSERT_EQ(TCBR_ERROR_MASK, mem_read32_phys(&test_sys, T + TCBR_OFFSET), "an out-of-range cylinder fails the TCB");
    dcu2_shutdown(&test_sys);
    remove(img);
    teardown_test_system();
    printf("SCU1 DCU1 disc commands PASSED\n");
}

int main() {
    printf("=== Starting SCU1 Implementation Tests ===\n");
    
    test_scu1_infrastructure_detection();
    test_scu1_init();
    test_scu1_block3_registers();
    test_scu1_connect_operations();
    test_scu1_cpu_block3_integration();
    test_scu1_tcb_read_from_tape();
    test_scu1_tcb_completion_raises_irq();
    test_scu1_fireio_handshake();
    test_scu1_dcu1_activate_and_chain();
    test_scu1_dcu1_stream_discovery();
    test_scu1_dcu1_disc();
    
    printf("=== All SCU1 Tests PASSED ===\n");
    printf("SCU1 implementation is ready for EMAS2 bootstrap compatibility testing.\n");
    
    return 0;
}
