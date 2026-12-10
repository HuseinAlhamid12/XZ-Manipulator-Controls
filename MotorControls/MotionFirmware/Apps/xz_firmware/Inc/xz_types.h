#ifndef XZ_TYPES_H
#define XZ_TYPES_H

/*
 * Shared fixed-width types, error codes, and allocation poisoning for the
 * HAL-agnostic XZ-Firmware core. Include system headers BEFORE this header:
 * identifiers poisoned below may not appear in any later declaration.
 */

#include <stdbool.h> /* IWYU pragma: export */
#include <stddef.h> /* IWYU pragma: export */
#include <stdint.h> /* IWYU pragma: export */

#if defined(__GNUC__) || defined(__clang__)
#define XZ_NODISCARD __attribute__((warn_unused_result))
#pragma GCC poison malloc calloc realloc free alloca
#else
#define XZ_NODISCARD
#endif

/** Result of every fallible core operation; XZ_OK is the only success. */
typedef enum {
    XZ_OK = 0,
    XZ_ERR_NULL,       /**< Required pointer argument was NULL. */
    XZ_ERR_RANGE,      /**< Argument outside its documented physical range. */
    XZ_ERR_OVERFLOW,   /**< Integer conversion would overflow its target type. */
    XZ_ERR_CONFIG,     /**< Configuration failed validation. */
    XZ_ERR_STATE,      /**< Operation not permitted in the current state. */
    XZ_ERR_BUSY,       /**< Resource already in use. */
    XZ_ERR_FAULT,      /**< A latched fault prevents the operation. */
    XZ_ERR_BUFFER,     /**< Caller buffer too small. */
    XZ_ERR_HW          /**< Hardware layer refused or failed the request. */
} xz_err_t;

/** Mechanical axes; values index the diagnostic records (X=0, Z=1). */
typedef enum {
    XZ_AXIS_X = 0,
    XZ_AXIS_Z = 1,
    XZ_AXIS_R = 2
} xz_axis_t;

#define XZ_AXIS_COUNT 3U

#endif /* XZ_TYPES_H */
