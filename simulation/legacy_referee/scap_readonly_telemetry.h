#ifndef SCAP_READONLY_TELEMETRY_H
#define SCAP_READONLY_TELEMETRY_H

#include <stddef.h>
#include "scap_adaptive.h"

/* D1 is independent of the fixed T1/T2 schemas. No hardware access or writes.
 * Returns zero on truncation; never emits a partial record. */
size_t ScapReadonly_Format(char *out, size_t size, const scap_adaptive_evidence_t *e,
                           uint32_t now_ms, uint32_t build_tag, const uint32_t uid[3],
                           uint32_t reset_flags);

#endif
