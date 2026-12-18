#pragma once

#include <stdarg.h>
#include <stdio.h>

#ifndef DEBUG_MODULE
#define DEBUG_MODULE "SIL"
#endif

#ifdef SIL_VERBOSE_DEBUG
#define DEBUG_PRINT(fmt, ...) fprintf(stderr, "[%s] " fmt, DEBUG_MODULE, ##__VA_ARGS__)
#define DEBUG_PRINTE(fmt, ...) fprintf(stderr, "[%s][E] " fmt, DEBUG_MODULE, ##__VA_ARGS__)
#define DEBUG_PRINTW(fmt, ...) fprintf(stderr, "[%s][W] " fmt, DEBUG_MODULE, ##__VA_ARGS__)
#define DEBUG_PRINTI(fmt, ...) fprintf(stderr, "[%s][I] " fmt, DEBUG_MODULE, ##__VA_ARGS__)
#define DEBUG_PRINTD(fmt, ...) fprintf(stderr, "[%s][D] " fmt, DEBUG_MODULE, ##__VA_ARGS__)
#define DEBUG_PRINTV(fmt, ...) fprintf(stderr, "[%s][V] " fmt, DEBUG_MODULE, ##__VA_ARGS__)
#else
#define DEBUG_PRINT(fmt, ...) ((void)0)
#define DEBUG_PRINTE(fmt, ...) fprintf(stderr, "[%s][E] " fmt, DEBUG_MODULE, ##__VA_ARGS__)
#define DEBUG_PRINTW(fmt, ...) ((void)0)
#define DEBUG_PRINTI(fmt, ...) ((void)0)
#define DEBUG_PRINTD(fmt, ...) ((void)0)
#define DEBUG_PRINTV(fmt, ...) ((void)0)
#endif

#define DEBUG_PRINT_OS(fmt, ...) ((void)0)
#define TEST_AND_PRINT(e, msgOK, msgFail) ((void)(e))
#define FAIL_PRINT(msg) ((void)0)
