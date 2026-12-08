#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "app_diagnostics.h"

/* Wire/storage format is fixed-width; the last doubleword commits a record. */
#define CRASH_JOURNAL_PAGE_BYTES 2048u
#define CRASH_JOURNAL_ENTRY_BYTES 64u
#define CRASH_JOURNAL_SLOTS_PER_PAGE 32u
#define CRASH_JOURNAL_SLOTS 64u
#define CRASH_JOURNAL_COMMIT 0x434A5231u

typedef struct
{
  uint32_t sequence, reset_flags, build_tag;
  app_fault_record_t fault;
  uint32_t reserved[2], crc, commit;
} crash_journal_entry_t;

typedef struct
{
  bool (*read)(uint32_t slot, crash_journal_entry_t *entry);
  bool (*program)(uint32_t slot, uint32_t doubleword, uint64_t value);
  bool (*erase)(uint32_t page);
} crash_journal_io_t;

typedef struct
{
  uint32_t valid, invalid, empty, latest_slot, latest_sequence;
} crash_journal_summary_t;

typedef enum
{
  CRASH_JOURNAL_OK = 0,
  CRASH_JOURNAL_ALREADY_SAVED,
  CRASH_JOURNAL_IO_ERROR,
  CRASH_JOURNAL_BAD_SEQUENCE
} crash_journal_result_t;

void CrashJournal_Scan(const crash_journal_io_t *io, crash_journal_summary_t *summary);
/* Caller supplies a nonzero event sequence, retained before invoking Append.
 * Retrying an already committed identical event never programs or erases. */
crash_journal_result_t CrashJournal_Append(const crash_journal_io_t *io,
                                           const crash_journal_entry_t *entry);
bool CrashJournal_ReadNewest(const crash_journal_io_t *io, uint32_t newest_index,
                             crash_journal_entry_t *entry);
