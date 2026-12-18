#include "cfassert.h"
#include <stdio.h>

static uint32_t g_assertFailCount = 0;

void assertFail(const char *exp, const char *file, int line) {
  g_assertFailCount++;
  fprintf(stderr, "[SIL ASSERT FAIL] %s at %s:%d\n", exp ? exp : "(null)", file ? file : "?", line);
}

uint32_t silAssertGetFailCount(void) {
  return g_assertFailCount;
}

void silAssertResetFailCount(void) {
  g_assertFailCount = 0;
}
