#ifndef TELEMETRY_FORMAT_H
#define TELEMETRY_FORMAT_H

#include <stddef.h>

/* The serial protocol uses decimal integers, %02X, %s, %.0..5f and %.3/4/6g. */
int Telemetry_Format(char *buffer, size_t size, const char *format, ...)
    __attribute__((format(printf, 3, 4)));

#endif
