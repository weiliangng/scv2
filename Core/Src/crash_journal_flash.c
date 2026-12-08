#include "crash_journal_flash.h"
#include "main.h"

extern uint8_t __crash_log_start, __crash_log_end;
#define JOURNAL_START ((uint32_t)(uintptr_t)&__crash_log_start)
#define JOURNAL_END ((uint32_t)(uintptr_t)&__crash_log_end)
_Static_assert(FLASH_PAGE_SIZE == CRASH_JOURNAL_PAGE_BYTES, "Flash page geometry");

static uint32_t s_boot_write_enabled;
static volatile uint32_t s_read_active, s_read_failed;

static void kick_watchdog(void)
{
  /* Reloading does not start an inactive IWDG. No application health is
   * bypassed: this owner exists only with SWEN low and no control ISR running. */
  IWDG->KR = 0xaaaau;
}

void CrashJournalFlash_BeginBoot(void)
{
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_SWEN_GPIO_Port->BSRR = (uint32_t)GPIO_SWEN_Pin << 16u;
  GPIO_InitTypeDef gpio = {.Pin = GPIO_SWEN_Pin,
                           .Mode = GPIO_MODE_OUTPUT_PP,
                           .Pull = GPIO_NOPULL,
                           .Speed = GPIO_SPEED_FREQ_LOW};
  HAL_GPIO_Init(GPIO_SWEN_GPIO_Port, &gpio);
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  s_boot_write_enabled =
      JOURNAL_END - JOURNAL_START == 4096u && JOURNAL_START % FLASH_PAGE_SIZE == 0u;
  kick_watchdog();
}

void CrashJournalFlash_EndBoot(void)
{
  FLASH->CR |= FLASH_CR_LOCK;
  s_boot_write_enabled = 0u;
}

bool CrashJournalFlash_HandleEccNmi(void)
{
  const uint32_t address = FLASH_BASE + (FLASH->ECCR & FLASH_ECCR_ADDR_ECC);
  if (s_read_active && (FLASH->ECCR & FLASH_ECCR_ECCD) && address >= JOURNAL_START &&
      address < JOURNAL_END)
  {
    s_read_failed = 1u;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ECCD | FLASH_FLAG_ECCC);
    return true;
  }
  return false;
}

static bool read_entry(uint32_t slot, crash_journal_entry_t *entry)
{
  if (slot >= CRASH_JOURNAL_SLOTS)
    return false;
  /* Serialize CLI readers against IRQs; NMI remains enabled for torn-word ECC.
   * This section copies only 64 bytes, never scans the journal or writes flash. */
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  s_read_failed = 0u;
  s_read_active = 1u;
  __DMB();
  const volatile uint32_t *source = (const volatile uint32_t *)(JOURNAL_START + slot * 64u);
  uint32_t *target = (uint32_t *)entry;
  for (unsigned i = 0; i < sizeof(*entry) / sizeof(uint32_t); ++i)
    target[i] = source[i];
  __DSB();
  s_read_active = 0u;
  const bool ok = !s_read_failed;
  if (!primask)
    __enable_irq();
  if (s_boot_write_enabled)
    kick_watchdog();
  return ok;
}

static bool wait_ready(void)
{
  const uint32_t start = DWT->CYCCNT;
  while (FLASH->SR & FLASH_SR_BSY)
    if ((uint32_t)(DWT->CYCCNT - start) > SystemCoreClock / 25u)
      return false;
  return true;
}

static bool unlock(void)
{
  if (!s_boot_write_enabled || (GPIO_SWEN_GPIO_Port->ODR & GPIO_SWEN_Pin) || !wait_ready())
    return false;
  kick_watchdog();
  if (FLASH->CR & FLASH_CR_LOCK)
  {
    FLASH->KEYR = FLASH_KEY1;
    FLASH->KEYR = FLASH_KEY2;
  }
  FLASH->SR = FLASH_FLAG_SR_ERRORS | FLASH_SR_EOP;
  return !(FLASH->CR & FLASH_CR_LOCK);
}

static void flush_data_cache(void)
{
  /* The MCU has one flash bank. Erases/programs run only before control starts. */
  if (FLASH->ACR & FLASH_ACR_DCEN)
  {
    CLEAR_BIT(FLASH->ACR, FLASH_ACR_DCEN);
    SET_BIT(FLASH->ACR, FLASH_ACR_DCRST);
    CLEAR_BIT(FLASH->ACR, FLASH_ACR_DCRST);
    SET_BIT(FLASH->ACR, FLASH_ACR_DCEN);
  }
  __DSB();
  __ISB();
}

static bool program(uint32_t slot, uint32_t doubleword, uint64_t value)
{
  if (slot >= CRASH_JOURNAL_SLOTS || doubleword >= 8u || !unlock())
    return false;
  const uint32_t address = JOURNAL_START + slot * 64u + doubleword * 8u;
  SET_BIT(FLASH->CR, FLASH_CR_PG);
  *(volatile uint32_t *)address = (uint32_t)value;
  __ISB();
  *(volatile uint32_t *)(address + 4u) = (uint32_t)(value >> 32u);
  const bool ready = wait_ready();
  const bool ok = ready && !(FLASH->SR & FLASH_FLAG_SR_ERRORS);
  CLEAR_BIT(FLASH->CR, FLASH_CR_PG);
  flush_data_cache();
  kick_watchdog();
  return ok;
}

static bool erase(uint32_t page)
{
  if (page >= 2u || !unlock())
    return false;
  const uint32_t physical_page = (JOURNAL_START - FLASH_BASE) / FLASH_PAGE_SIZE + page;
  MODIFY_REG(FLASH->CR, FLASH_CR_PNB, physical_page << FLASH_CR_PNB_Pos);
  SET_BIT(FLASH->CR, FLASH_CR_PER);
  SET_BIT(FLASH->CR, FLASH_CR_STRT);
  const bool ready = wait_ready();
  const bool ok = ready && !(FLASH->SR & FLASH_FLAG_SR_ERRORS);
  CLEAR_BIT(FLASH->CR, FLASH_CR_PER | FLASH_CR_PNB);
  flush_data_cache();
  kick_watchdog();
  return ok;
}

const crash_journal_io_t g_crash_journal_io = {read_entry, program, erase};
