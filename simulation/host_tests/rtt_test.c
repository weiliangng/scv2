#include "telemetry_rtt.h"
#include "SEGGER_RTT.h"
#include "rtt_cli_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void) {
  assert(~rtt_cli_crc_update(0xffffffffu,"123456789",9)==0xcbf43926u);
  uint8_t packet[RTT_CLI_MAX_REQUEST]={0x18,119,4,3,2,1};
  memset(packet+6,'a',119);
  rtt_cli_put_u32(packet+125,~rtt_cli_crc_update(0xffffffffu,packet+1,124));
  assert(rtt_cli_valid_request(packet,sizeof packet));
  rtt_cli_decoder decoder={0};
  for(unsigned i=0;i<sizeof packet;i++)assert(rtt_cli_feed(&decoder,packet[i])==(i+1==sizeof packet?1:0));
  packet[25]^=1;
  for(unsigned i=0;i<sizeof packet;i++)assert(rtt_cli_feed(&decoder,packet[i])==(i+1==sizeof packet?-1:0));
  assert(!rtt_cli_valid_request(packet,sizeof packet-1));
  packet[1]=255;assert(!rtt_cli_valid_request(packet,sizeof packet));
  assert(rtt_cli_feed(&decoder,0x18)==0);assert(rtt_cli_feed(&decoder,255)==-1);
  puts("CLI: CRC known vector, maximum frame, corruption, truncation and bounds passed");
  unsigned char first[640], extra[288], readback[1024];
  memset(first, 'T', sizeof first);
  memset(extra, 'D', sizeof extra);
  TelemetryRtt_Init();
  assert(SEGGER_RTT_GetAvailWriteSpace(1) == 1023);
  assert(TelemetryRtt_TryWritePair(first, 640, extra, 288));
  assert(g_telemetry_rtt_stats.records_queued == 2);
  /* Missing probe: admission fails immediately and writes no partial record. */
  assert(!TelemetryRtt_TryWritePair(first, 640, extra, 288));
  assert(g_telemetry_rtt_stats.records_dropped == 2);
  assert(SEGGER_RTT_ReadUpBuffer(1, readback, sizeof readback) == 928);
  assert(memcmp(readback, first, 640) == 0);
  assert(memcmp(readback + 640, extra, 288) == 0);
  /* Wrap through the end of the ring and preserve the exact same bytes. */
  assert(TelemetryRtt_TryWritePair(first, 640, extra, 288));
  assert(SEGGER_RTT_ReadUpBuffer(1, readback, sizeof readback) == 928);
  assert(memcmp(readback, first, 640) == 0);
  assert(memcmp(readback + 640, extra, 288) == 0);
  assert(!TelemetryRtt_TryWritePair(first, 640, extra, 289));
  assert(!TelemetryRtt_TryWritePair(first, 640, 0, 1));
  assert(!TelemetryRtt_TryWritePair(0, 640, extra, 1));
  assert(SEGGER_RTT_ReadUpBuffer(1, readback, sizeof readback) == 0);
  assert(TelemetryRtt_TryWritePair(first, 5, 0, 0));
  assert(SEGGER_RTT_ReadUpBuffer(1, readback, sizeof readback) == 5);
  assert(g_telemetry_rtt_stats.bytes_queued == 1861);
  puts("RTT: exact paired bytes, whole-batch drops, wraparound and recovery passed");
  return 0;
}
