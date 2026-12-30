/* RTT CLI v1. Fixed-size framing; CRC detects truncated/corrupt SWD requests.
 * Request: 0x18, length, id:u32le, printable ASCII command, crc32:u32le.
 * CRC covers length+id+command (IEEE CRC-32, same as zlib.crc32).
 * Reply: 0x02, id:u32le, UTF-8 console text, 0x04, text crc32:u32le.
 * One request per TCP connection. No automatic command retries.
 */
#ifndef RTT_CLI_PROTOCOL_H
#define RTT_CLI_PROTOCOL_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#define RTT_CLI_MAX_COMMAND 119u
#define RTT_CLI_MAX_REQUEST (RTT_CLI_MAX_COMMAND + 10u)

static inline uint32_t rtt_cli_crc_update(uint32_t crc, const void *data, size_t size) {
  const uint8_t *p = (const uint8_t *)data;
  while (size--) {
    crc ^= *p++;
    for (unsigned i=0;i<8;i++) crc = (crc >> 1) ^ (0xedb88320u & (0u-(crc&1u)));
  }
  return crc;
}
static inline uint32_t rtt_cli_u32(const uint8_t *p) {
  return (uint32_t)p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24;
}
static inline void rtt_cli_put_u32(uint8_t *p, uint32_t x) {
  for(unsigned i=0;i<4;i++) p[i]=(uint8_t)(x>>(8u*i));
}
static inline bool rtt_cli_valid_request(const uint8_t *p, unsigned n) {
  if(n<11 || p[0]!=0x18 || !p[1] || p[1]>RTT_CLI_MAX_COMMAND || n!=(unsigned)p[1]+10u) return false;
  for(unsigned i=0;i<p[1];i++) if(p[6+i]<32 || p[6+i]>126) return false;
  return ~rtt_cli_crc_update(0xffffffffu,p+1,5u+p[1]) == rtt_cli_u32(p+6+p[1]);
}
typedef struct {
  uint8_t bytes[RTT_CLI_MAX_REQUEST];
  unsigned used, expected;
} rtt_cli_decoder;
/* Return 1 for a checked complete frame, -1 for an invalid frame, 0 otherwise. */
static inline int rtt_cli_feed(rtt_cli_decoder *d, uint8_t ch) {
  if(!d->used) {
    if(ch==0x18) {d->bytes[0]=ch;d->used=1;}
    return 0;
  }
  d->bytes[d->used++]=ch;
  if(d->used==2) {
    if(!ch || ch>RTT_CLI_MAX_COMMAND) {d->used=0;return -1;}
    d->expected=(unsigned)ch+10u;
  }
  if(d->used!=d->expected) return 0;
  d->used=0;
  return rtt_cli_valid_request(d->bytes,d->expected) ? 1 : -1;
}
#endif
