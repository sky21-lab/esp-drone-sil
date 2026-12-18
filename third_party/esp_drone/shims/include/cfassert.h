#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

void assertFail(const char *exp, const char *file, int line);
uint32_t silAssertGetFailCount(void);
void silAssertResetFailCount(void);

#ifdef __cplusplus
}
#endif

#define ASSERT(e)                                                              \
  do {                                                                         \
    if (!(e)) {                                                                \
      assertFail(#e, __FILE__, __LINE__);                                      \
    }                                                                          \
  } while (0)

#define IF_DEBUG_ASSERT(e) ASSERT(e)
#define ASSERT_FAILED() assertFail("", __FILE__, __LINE__)
#define ASSERT_DMA_SAFE(PTR) ((void)(PTR))
