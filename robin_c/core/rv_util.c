/* rv_util.c - error formatting for the core modules. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "rv_util.h"

void rv_set_error(PmxError *err, const char *fmt, ...) {
    va_list ap;
    if (!err) return;
    va_start(ap, fmt);
    vsnprintf(err->message, sizeof err->message, fmt, ap);
    va_end(ap);
}

void rv_error_prefix(PmxError *err, const char *fmt, ...) {
    char prefix[256], old[sizeof err->message];
    va_list ap;
    if (!err) return;
    va_start(ap, fmt);
    vsnprintf(prefix, sizeof prefix, fmt, ap);
    va_end(ap);
    memcpy(old, err->message, sizeof old);
    old[sizeof old - 1] = '\0';
    snprintf(err->message, sizeof err->message, "%s: %s", prefix, old);
}
