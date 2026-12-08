/*
 * Minimal bare-metal-compatible C11 unit test harness for sfwa/dronecan.
 * Supports CTest single-case dispatch on host and unified execution under
 * sfwa-qa target-test (QEMU Cortex-M7 with SFWA_QA_TARGET_TEST=1).
 */
#ifndef DC_TEST_H
#define DC_TEST_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int dc_test_failures;

#define DC_CHECK(cond)                                                                           \
    do {                                                                                         \
        if (!(cond)) {                                                                           \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                               \
            dc_test_failures++;                                                                  \
            return;                                                                              \
        }                                                                                        \
    } while (0)

typedef struct {
    const char* name;
    void (*fn)(void);
} dc_test_case_t;

#ifdef SFWA_QA_TARGET_TEST
#define DC_TEST_MAIN(suite_name, cases)                                                          \
    int main(void)                                                                               \
    {                                                                                            \
        const size_t n = sizeof(cases) / sizeof((cases)[0]);                                     \
        dc_test_failures = 0;                                                                    \
        for (size_t i = 0U; i < n; i++) {                                                        \
            (cases)[i].fn();                                                                     \
        }                                                                                        \
        if (dc_test_failures != 0) {                                                             \
            printf("[%s] FAILED (%d)\n", (suite_name), dc_test_failures);                        \
            return 1;                                                                            \
        }                                                                                        \
        printf("[%s] PASS (%u cases)\n", (suite_name), (unsigned)n);                             \
        return 0;                                                                                \
    }
#else
#define DC_TEST_MAIN(suite_name, cases)                                                          \
    int main(int argc, char** argv)                                                              \
    {                                                                                            \
        const size_t n = sizeof(cases) / sizeof((cases)[0]);                                     \
        dc_test_failures = 0;                                                                    \
        if (argc > 1) {                                                                          \
            bool found = false;                                                                  \
            for (size_t i = 0U; i < n; i++) {                                                    \
                if (strcmp(argv[1], (cases)[i].name) == 0) {                                     \
                    found = true;                                                                \
                    (cases)[i].fn();                                                             \
                    break;                                                                       \
                }                                                                                \
            }                                                                                    \
            if (!found) {                                                                        \
                printf("[%s] unknown test case: %s\n", (suite_name), argv[1]);                   \
                return 1;                                                                        \
            }                                                                                    \
        } else {                                                                                 \
            for (size_t i = 0U; i < n; i++) {                                                    \
                (cases)[i].fn();                                                                 \
            }                                                                                    \
        }                                                                                        \
        if (dc_test_failures != 0) {                                                             \
            printf("[%s] FAILED (%d)\n", (suite_name), dc_test_failures);                        \
            return 1;                                                                            \
        }                                                                                        \
        return 0;                                                                                \
    }
#endif

#endif /* DC_TEST_H */
