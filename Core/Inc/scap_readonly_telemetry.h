#pragma once
#include <stddef.h>
#include <stdint.h>
/* D2 board identity. Referee-fit evidence has been removed. */
size_t ScapReadonly_Format(char *out,size_t size,uint32_t now_ms,uint32_t build_tag,
                           const uint32_t uid[3],uint32_t reset_flags);
