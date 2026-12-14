#include "scap_readonly_telemetry.h"
#include "scap_text_writer.h"

#include <limits.h>
#include <math.h>

static int32_t scaled(float v, float scale)
{
  const float n = v * scale;
  /* INT32_MIN is the documented invalid sentinel. Avoid undefined float casts. */
  if (!isfinite(n))
    return INT32_MIN;
  if (n >= 2147483520.0f)
    return INT32_MAX;
  if (n <= -2147483520.0f)
    return -2147483647L;
  return (int32_t)n;
}

typedef scap_text_writer_t writer_t;

static void character(writer_t *w, char c)
{
  if (w->used + 1u < w->size)
    w->text[w->used] = c;
  w->used++;
}

static void decimal(writer_t *w, uint32_t value)
{
  char reverse[10];
  unsigned n = 0;
  do { reverse[n++] = (char)('0' + value % 10u); value /= 10u; } while (value);
  do { character(w, reverse[--n]); } while (n);
}

static void field(writer_t *w, uint32_t value)
{
  character(w, ',');
  decimal(w, value);
}

static void signed_field(writer_t *w, int32_t value)
{
  character(w, ',');
  if (value < 0)
    character(w, '-');
  decimal(w, value < 0 ? 0u - (uint32_t)value : (uint32_t)value);
}

static void hex_word(writer_t *w, uint32_t value)
{
  static const char digits[] = "0123456789ABCDEF";
  for (int shift = 28; shift >= 0; shift -= 4)
    character(w, digits[(value >> shift) & 15u]);
}

/* Shared bounded decimal writer. No printf varargs, heap or float formatters. */
void ScapText_Begin(scap_text_writer_t *w,char *out,size_t size,const char *prefix) {
  w->text=out;w->size=size;w->used=0u;
  while (*prefix) character(w,*prefix++);
}
void ScapText_U32(scap_text_writer_t *w,uint32_t value) { field(w,value); }
void ScapText_I32(scap_text_writer_t *w,int32_t value) { signed_field(w,value); }
size_t ScapText_End(scap_text_writer_t *w) {
  character(w,'\r');character(w,'\n');
  if (w->used>=w->size) { if(w->size)w->text[0]='\0';return 0u; }
  w->text[w->used]='\0';return w->used;
}

size_t ScapReadonly_Format(char *out, size_t size, const scap_adaptive_evidence_t *e,
                           uint32_t now_ms, uint32_t build_tag, const uint32_t uid[3],
                           uint32_t reset_flags)
{
  float mean[2], spread[2];
  unsigned ready = 0u;
  for (unsigned d = 0; d < 2; ++d)
  {
    const float w = e->excitation[d][0];
    mean[d] = w > 0.0f ? e->excitation[d][1] / w : 0.0f;
    const float variance = w > 0.0f ? e->excitation[d][2] / w - mean[d] * mean[d] : 0.0f;
    /* Preserve an invalid moment rather than making NaN look like zero spread. */
    spread[d] = isfinite(variance) ? sqrtf(fmaxf(0.0f, variance)) : NAN;
    if (w > 0.0f && e->windows[d] >= 5u &&
        variance >= e->gain_excitation * e->gain_excitation)
      ready |= 1u << d;
  }
  /* Fixed-width integer writer avoids a second deep printf call chain on the
   * telemetry task. No heap, float printf, or temporary full-core copies. */
  writer_t w = {out, size, 0};
  character(&w, 'D'); character(&w, '1'); field(&w, now_ms);
  character(&w, ','); hex_word(&w, build_tag);
  character(&w, ',');
  for (unsigned i = 0; i < 3; ++i) hex_word(&w, uid[i]);
  character(&w, ','); hex_word(&w, reset_flags);
  field(&w, e->accepted); field(&w, e->rejected);
  field(&w, e->windows[0]); field(&w, e->windows[1]);
  for (unsigned d = 0; d < 2; ++d)
  {
    signed_field(&w, scaled(mean[d], 1e6f));
    signed_field(&w, scaled(spread[d], 1e6f));
  }
  signed_field(&w, scaled(e->gain_excitation, 1e6f));
  field(&w, ready); field(&w, e->rejection);
  signed_field(&w, scaled(e->sigma, 1000.0f));
  signed_field(&w, scaled(e->residual, 1000.0f));
  signed_field(&w, scaled(e->weight, 1e6f));
  field(&w, e->window_ms);
  signed_field(&w, scaled(e->min_on_s, 1e6f));
  signed_field(&w, scaled(e->max_sigma_a, 1e6f));
  character(&w, '\r'); character(&w, '\n');
  if (w.used >= size)
  {
    if (size)
      out[0] = '\0';
    return 0;
  }
  out[w.used] = '\0';
  return w.used;
}
