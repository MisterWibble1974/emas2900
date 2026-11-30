/* CPU Confidence Test Runner
 *
 * Runs the assembled CPU confidence test program under the emulator at ring 0,
 * reads the [EMULATOR 0,0,0] lines the SFL test prints via OUT, and verifies
 * that every determined test printed 1 (pass).  Test cases that print 2 are
 * marked INDETERMINATE and ignored until their expected results are verified.
 *
 * A run with any determined 0 is a failure, and a run with no determined lines
 * at all is an error.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <unistd.h>
#include <sys/wait.h>
#include <errno.h>
#include <stdint.h>

#define VME_BINARY "./vme"
#define TEST_IMAGE "tests/cpu_confidence_test.img"

static int total_passed = 0;
static int total_failed = 0;
static int result_count = 0;

static void record_pass(void) {
    total_passed++;
    result_count++;
}

static void record_fail(void) {
    total_failed++;
    result_count++;
}

static int run_emulator(const char *test_img, uint32_t steps, uint32_t ring,
                        char *output, size_t output_size) {
    int pipefd[2];
    if (pipe(pipefd) < 0) return -1;

    pid_t pid = fork();
    if (pid < 0) {
        close(pipefd[0]);
        close(pipefd[1]);
        return -1;
    }

    if (pid == 0) {
        close(pipefd[0]);
        dup2(pipefd[1], STDOUT_FILENO);
        dup2(pipefd[1], STDERR_FILENO);
        close(pipefd[1]);

        char steps_str[32], ring_str[32];
        snprintf(steps_str, sizeof(steps_str), "%u", steps);
        snprintf(ring_str, sizeof(ring_str), "%u", ring);

        execl(VME_BINARY, "vme", "--no-config", "--run", test_img,
              steps_str, ring_str, (char *)NULL);
        _exit(127);
    }

    close(pipefd[1]);
    /* Drain to EOF, keeping the first output_size-1 bytes.  A single read()
     * returned whatever had been written by that instant, so the parse raced
     * the emulator and could miss the OUT lines entirely.  The pipe must still
     * be drained after the buffer fills, or the child blocks on write and the
     * waitpid() below deadlocks. */
    size_t used = 0;
    char sink[4096];
    for (;;) {
        bool room = used < output_size - 1;
        ssize_t n = read(pipefd[0], room ? output + used : sink,
                         room ? (output_size - 1 - used) : sizeof(sink));
        if (n < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (n == 0) break;
        if (room) used += (size_t)n;
    }
    output[used] = '\0';
    close(pipefd[0]);

    int status;
    waitpid(pid, &status, 0);
    return WEXITSTATUS(status);
}

static int parse_out_lines(const char *output, uint32_t *out_values,
                           int out_capacity) {
    if (!output || !out_values) return 0;
    int count = 0;
    const char *tag = "[EMULATOR 0,0,0]";
    const size_t tag_len = strlen(tag);
    const char *p = output;
    while (*p && count < out_capacity) {
        if (strncmp(p, tag, tag_len) == 0) {
            const char *after = p + tag_len;
            while (*after == ' ' || *after == '\t') after++;
            /* Only a numeric token is a result.  main.c's own banner lines
             * ("[EMULATOR 0,0,0] START" / "FINISH") carry the same tag with a
             * word after it, and strtoul() would read them as 0 and record a
             * failure. */
            if (*after >= '0' && *after <= '9') {
                uint32_t v = (uint32_t)strtoul(after, NULL, 10);
                out_values[count++] = v;
            }
        }
        p = strchr(p, '\n');
        if (!p) break;
        p++;
    }
    return count;
}

static int run_test_program(const char *test_img, uint32_t steps, uint32_t ring) {
    char output[65536];
    int exit_code = run_emulator(test_img, steps, ring, output, sizeof(output));
    if (exit_code < 0) {
        fprintf(stderr, "Failed to run emulator\n");
        return -1;
    }

    uint32_t out_vals[4096];
    int out_count = parse_out_lines(output, out_vals,
                                    (int)sizeof(out_vals)/sizeof(out_vals[0]));
    if (out_count == 0) {
        fprintf(stderr, "Error: no [EMULATOR 0,0,0] output lines were recorded\n");
        return -1;
    }

    /* Values of 2 are INDETERMINATE and ignored.  The SFL program emits one
     * determined line per test and then a final 0 as an end-of-output marker;
     * that marker must not be counted as a failing test, so it is validated and
     * dropped before the results are tallied. */
    uint32_t det[4096];
    int det_count = 0;
    for (int i = 0; i < out_count; i++) {
        if (out_vals[i] == 2) continue;
        det[det_count++] = out_vals[i];
    }
    if (det_count == 0) {
        fprintf(stderr, "Error: no determined [EMULATOR 0,0,0] lines were recorded "
                        "(only INDETERMINATE=2 lines were produced)\n");
        return -1;
    }
    if (det[det_count - 1] != 0) {
        fprintf(stderr, "Error: the last determined [EMULATOR 0,0,0] line was %u, "
                        "not the trailing 0 that marks the end of test output\n",
                det[det_count - 1]);
        return -1;
    }
    for (int i = 0; i < det_count - 1; i++) {
        if (det[i] == 1) {
            record_pass();
        } else if (det[i] == 0) {
            record_fail();
        }
    }
    return 0;
}

static void print_summary(int determined) {
    printf("\n=== CPU Confidence Test Summary ===\n");
    printf("Test cases executed: %d\n", result_count);
    printf("Determined tests: %d\n", determined);
    printf("Passed: %d\n", total_passed);
    printf("Failed: %d\n", total_failed);
    if (total_failed > 0) {
        printf("\nFailures:\n");
        for (int i = 0; i < total_failed; i++) {
            printf("  FAIL: test case %d (expected 1, got 0)\n", i + 1);
        }
    }
    printf("====================================\n");
    if (total_failed == 0 && determined > 0) {
        printf("All determined tests passed.\n");
    }
}

int main(int argc, char **argv) {
    printf("CPU Confidence Test Runner\n");
    printf("==========================\n\n");

    if (access(VME_BINARY, X_OK) != 0) {
        fprintf(stderr, "Error: %s not found or not executable. Run 'make' first.\n",
                VME_BINARY);
        return 1;
    }

    if (access(TEST_IMAGE, R_OK) != 0) {
        fprintf(stderr, "Error: %s not found. Run 'make cpu_confidence_test.img' first.\n",
                TEST_IMAGE);
        return 1;
    }

    uint32_t steps = 50000;
    uint32_t ring = 0;

    if (argc > 1) steps = strtoul(argv[1], NULL, 10);
    if (argc > 2) ring = strtoul(argv[2], NULL, 10);

    printf("Running test image: %s\n", TEST_IMAGE);
    printf("Steps: %u, Ring: %u\n\n", steps, ring);

    int rc = run_test_program(TEST_IMAGE, steps, ring);
    if (rc != 0) {
        fprintf(stderr, "Emulator execution failed\n");
        return 1;
    }

    int determined = total_passed + total_failed;
    print_summary(determined);
    if (result_count == 0) {
        fprintf(stderr, "Error: no CPU confidence results were recorded; the "
                        "runner checks nothing yet\n");
        return 1;
    }
    return total_failed > 0 ? 1 : 0;
}
