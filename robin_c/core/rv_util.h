/* rv_util.h - small helpers shared by the core modules (headless). */
#ifndef RV_UTIL_H
#define RV_UTIL_H

#include "pmx.h" /* PmxError */

#ifdef __cplusplus
extern "C" {
#endif

/* printf into err->message (err may be NULL). */
void rv_set_error(PmxError *err, const char *fmt, ...);
/* Prepend "<prefix>: " to the message already in *err. */
void rv_error_prefix(PmxError *err, const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#endif /* RV_UTIL_H */
