#include "scap_adaptive_checkpoint.h"

#include <math.h>
#include <string.h>

enum
{
  PAYLOAD_WORDS = 35u,
  SLOT_WORDS = 39u,
  FIRST_SLOT = 32u
};
#define CHECKPOINT_MAGIC 0x41445031u /* ADP1: format, not raw compiler struct layout */

static uint32_t bits(float value)
{
  uint32_t word;
  memcpy(&word, &value, 4);
  return word;
}
static float value(uint32_t word)
{
  float v;
  memcpy(&v, &word, 4);
  return v;
}
static uint32_t crc_word(uint32_t crc, uint32_t word)
{
  for (unsigned b = 0; b < 32; ++b)
  {
    const uint32_t bit = (crc ^ word) & 1u;
    crc = (crc >> 1) ^ (bit ? 0xedb88320u : 0u);
    word >>= 1;
  }
  return crc;
}
static void encode(const scap_adaptive_core_t *s, const float seed[4],
                   uint32_t words[PAYLOAD_WORDS])
{
  unsigned n = 0;
  for (unsigned i = 0; i < 4; ++i)
    words[n++] = bits(seed[i]);
  for (unsigned i = 0; i < 4; ++i)
    words[n++] = bits(s->theta[i]);
  for (unsigned i = 0; i < 4; ++i)
    words[n++] = bits(s->prior[i]);
  for (unsigned i = 0; i < 4; ++i)
    for (unsigned j = i; j < 4; ++j)
      words[n++] = bits(s->fit.information[i][j]);
  for (unsigned i = 0; i < 4; ++i)
    words[n++] = bits(s->fit.rhs[i]);
  for (unsigned d = 0; d < 2; ++d)
    for (unsigned k = 0; k < 3; ++k)
      words[n++] = bits(s->excitation[d][k]);
  words[n++] = s->windows[0];
  words[n++] = s->windows[1];
  words[n] = s->accepted;
}
static bool decode(scap_adaptive_core_t *s, const float seed[4],
                   const uint32_t words[PAYLOAD_WORDS])
{
  unsigned n = 0;
  for (unsigned i = 0; i < 4; ++i)
    if (bits(seed[i]) != words[n++])
      return false;
  ScapAdaptiveCore_Init(s);
  for (unsigned i = 0; i < 4; ++i)
    s->theta[i] = value(words[n++]);
  for (unsigned i = 0; i < 4; ++i)
    s->prior[i] = value(words[n++]);
  for (unsigned i = 0; i < 4; ++i)
    for (unsigned j = i; j < 4; ++j)
      s->fit.information[i][j] = s->fit.information[j][i] = value(words[n++]);
  for (unsigned i = 0; i < 4; ++i)
    s->fit.rhs[i] = value(words[n++]);
  for (unsigned d = 0; d < 2; ++d)
    for (unsigned k = 0; k < 3; ++k)
      s->excitation[d][k] = value(words[n++]);
  s->windows[0] = words[n++];
  s->windows[1] = words[n++];
  s->accepted = words[n];
  return ScapAdaptiveCore_Validate(s);
}

bool ScapAdaptiveCheckpoint_Load(scap_adaptive_core_t *s, const float seed[4], uint32_t *generation,
                                 scap_checkpoint_read_t read)
{
  uint32_t words[PAYLOAD_WORDS];
  scap_adaptive_core_t candidate;
  uint32_t newest = 0u;
  bool found = false;
  for (unsigned slot = 0; slot < 2; ++slot)
  {
    const uint16_t base = (uint16_t)(FIRST_SLOT + slot * SLOT_WORDS);
    uint32_t commit, seq, stored, crc = 0xffffffffu;
    if (!read(base + 38u, &commit) || commit != CHECKPOINT_MAGIC || !read(base, &seq) || seq == 0u)
      continue;
    crc = crc_word(crc, seq);
    bool good = true;
    for (unsigned i = 0; i < PAYLOAD_WORDS; ++i)
    {
      if (!read((uint16_t)(base + 1u + i), &words[i]))
      {
        good = false;
        break;
      }
      crc = crc_word(crc, words[i]);
    }
    if (!good || !read(base + 36u, &stored) || stored != (crc ^ 0xffffffffu))
      continue;
    uint32_t end;
    if (!read(base + 37u, &end) || end != seq)
      continue;
    if (found && (int32_t)(seq - newest) <= 0)
      continue;
    /* Decode only after CRC and seed checks. The alternate slot remains usable
     * if a power loss interrupted the newest checkpoint. */
    if (decode(&candidate, seed, words))
    {
      *s = candidate;
      newest = seq;
      found = true;
    }
  }
  *generation = newest;
  if (!found)
    ScapAdaptiveCore_Init(s);
  return found;
}

bool ScapAdaptiveCheckpoint_Save(const scap_adaptive_core_t *s, const float seed[4],
                                 uint32_t *generation, scap_checkpoint_write_t write)
{
  if (!ScapAdaptiveCore_Validate(s))
    return false;
  uint32_t words[PAYLOAD_WORDS];
  encode(s, seed, words);
  uint32_t seq = *generation + 1u;
  if (!seq)
    seq = 1u;
  const uint16_t base = (uint16_t)(FIRST_SLOT + (seq & 1u) * SLOT_WORDS);
  uint32_t crc = crc_word(0xffffffffu, seq);
  if (!write(base + 38u, 0u) || !write(base, seq))
    return false;
  for (unsigned i = 0; i < PAYLOAD_WORDS; ++i)
  {
    crc = crc_word(crc, words[i]);
    if (!write((uint16_t)(base + 1u + i), words[i]))
      return false;
  }
  if (!write(base + 36u, crc ^ 0xffffffffu) || !write(base + 37u, seq) ||
      !write(base + 38u, CHECKPOINT_MAGIC))
    return false;
  *generation = seq;
  return true;
}
