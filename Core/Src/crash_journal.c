#include "crash_journal.h"
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(crash_journal_entry_t) == CRASH_JOURNAL_ENTRY_BYTES, "Journal layout");
_Static_assert(offsetof(crash_journal_entry_t, crc) == 56u, "Commit doubleword layout");

static uint32_t crc32(const crash_journal_entry_t *entry)
{
  const uint8_t *bytes = (const uint8_t *)entry;
  uint32_t crc = UINT32_MAX;
  for (unsigned i = 0; i < offsetof(crash_journal_entry_t, crc); ++i)
  {
    crc ^= bytes[i];
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc >> 1u) ^ ((crc & 1u) ? 0xedb88320u : 0u);
  }
  return ~crc;
}

static bool valid(const crash_journal_entry_t *entry)
{
  return entry->commit == CRASH_JOURNAL_COMMIT && entry->sequence != 0u &&
         entry->reserved[0] == 0u && entry->reserved[1] == 0u && entry->crc == crc32(entry);
}

static bool erased(const crash_journal_io_t *io, uint32_t slot)
{
  crash_journal_entry_t entry;
  if (!io->read(slot, &entry))
    return false; /* Includes ECC faults: never program an uncertain doubleword. */
  const uint8_t *bytes = (const uint8_t *)&entry;
  for (unsigned i = 0; i < sizeof(entry); ++i)
    if (bytes[i] != 0xffu)
      return false;
  return true;
}

static bool newer(uint32_t a, uint32_t b) { return a != b && (uint32_t)(a - b) < 0x80000000u; }

void CrashJournal_Scan(const crash_journal_io_t *io, crash_journal_summary_t *summary)
{
  *summary = (crash_journal_summary_t){.latest_slot = UINT32_MAX};
  for (uint32_t i = 0; i < CRASH_JOURNAL_SLOTS; ++i)
  {
    crash_journal_entry_t entry;
    if (io->read(i, &entry) && valid(&entry))
    {
      if (!summary->valid || newer(entry.sequence, summary->latest_sequence))
      {
        summary->latest_sequence = entry.sequence;
        summary->latest_slot = i;
      }
      summary->valid++;
    }
    else if (erased(io, i))
      summary->empty++;
    else
      summary->invalid++;
  }
}

static bool page_erased(const crash_journal_io_t *io, uint32_t page)
{
  for (uint32_t i = 0; i < CRASH_JOURNAL_SLOTS_PER_PAGE; ++i)
    if (!erased(io, page * CRASH_JOURNAL_SLOTS_PER_PAGE + i))
      return false;
  return true;
}

crash_journal_result_t CrashJournal_Append(const crash_journal_io_t *io,
                                           const crash_journal_entry_t *incoming)
{
  crash_journal_summary_t summary;
  CrashJournal_Scan(io, &summary);
  crash_journal_entry_t entry = *incoming;
  entry.reserved[0] = entry.reserved[1] = 0u;
  entry.crc = crc32(&entry);
  entry.commit = CRASH_JOURNAL_COMMIT;
  if (!entry.sequence)
    return CRASH_JOURNAL_BAD_SEQUENCE;
  if (summary.valid && !newer(entry.sequence, summary.latest_sequence))
  {
    crash_journal_entry_t previous;
    if (io->read(summary.latest_slot, &previous) && memcmp(&previous, &entry, sizeof(entry)) == 0)
      return CRASH_JOURNAL_ALREADY_SAVED;
    return CRASH_JOURNAL_BAD_SEQUENCE;
  }

  uint32_t slot = CRASH_JOURNAL_SLOTS;
  if (summary.valid)
  {
    const uint32_t end =
        (summary.latest_slot / CRASH_JOURNAL_SLOTS_PER_PAGE + 1u) * CRASH_JOURNAL_SLOTS_PER_PAGE;
    for (uint32_t i = summary.latest_slot + 1u; i < end; ++i)
      if (erased(io, i))
      {
        slot = i;
        break;
      }
  }
  if (slot == CRASH_JOURNAL_SLOTS)
  {
    /* Never erase the page holding the latest committed record. A failed or
     * interrupted erase of the other page is retried and verified in full. */
    const uint32_t page =
        summary.valid ? 1u - summary.latest_slot / CRASH_JOURNAL_SLOTS_PER_PAGE : 0u;
    if (!page_erased(io, page) && (!io->erase(page) || !page_erased(io, page)))
      return CRASH_JOURNAL_IO_ERROR;
    slot = page * CRASH_JOURNAL_SLOTS_PER_PAGE;
  }
  const uint8_t *bytes = (const uint8_t *)&entry;
  const uint32_t end = (slot / CRASH_JOURNAL_SLOTS_PER_PAGE + 1u) * CRASH_JOURNAL_SLOTS_PER_PAGE;
  for (; slot < end; ++slot)
  {
    bool retry_next_slot = false;
    for (uint32_t i = 0; i < sizeof(entry) / 8u; ++i)
    {
      uint64_t value;
      memcpy(&value, bytes + i * 8u, sizeof(value));
      if (!io->program(slot, i, value))
      {
        /* A torn doubleword can read all ones yet have programmed ECC bits.
         * If that first write fails while the slot still appears blank, skip
         * it for this append rather than pinning every future event there. */
        if (!i && erased(io, slot))
          retry_next_slot = true;
        else
          return CRASH_JOURNAL_IO_ERROR;
        break;
      }
    }
    if (retry_next_slot)
    {
      while (slot + 1u < end && !erased(io, slot + 1u))
        slot++;
      continue;
    }
    crash_journal_entry_t verified;
    return io->read(slot, &verified) && memcmp(&entry, &verified, sizeof(entry)) == 0
               ? CRASH_JOURNAL_OK
               : CRASH_JOURNAL_IO_ERROR;
  }
  return CRASH_JOURNAL_IO_ERROR;
}

bool CrashJournal_ReadNewest(const crash_journal_io_t *io, uint32_t newest_index,
                             crash_journal_entry_t *entry)
{
  crash_journal_summary_t summary;
  CrashJournal_Scan(io, &summary);
  if (newest_index >= summary.valid)
    return false;
  for (uint32_t i = 0; i < CRASH_JOURNAL_SLOTS; ++i)
  {
    const uint32_t slot = (summary.latest_slot + CRASH_JOURNAL_SLOTS - i) % CRASH_JOURNAL_SLOTS;
    if (io->read(slot, entry) && valid(entry))
    {
      if (!newest_index)
        return true;
      newest_index--;
    }
  }
  return false;
}
