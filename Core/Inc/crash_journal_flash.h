#pragma once
#include "crash_journal.h"

extern const crash_journal_io_t g_crash_journal_io;
/* Writes are available only to early boot, before ADC/control/RTOS startup. */
void CrashJournalFlash_BeginBoot(void);
void CrashJournalFlash_EndBoot(void);
bool CrashJournalFlash_HandleEccNmi(void);
