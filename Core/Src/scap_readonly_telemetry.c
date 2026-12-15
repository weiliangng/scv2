#include "scap_readonly_telemetry.h"
#include "scap_text_writer.h"

#include <limits.h>
#include <math.h>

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

size_t ScapReadonly_Format(char *out,size_t size,uint32_t now_ms,uint32_t build_tag,
                           const uint32_t uid[3],uint32_t reset_flags){
  writer_t w={out,size,0};
  character(&w,'D');character(&w,'2');field(&w,now_ms);
  character(&w,',');hex_word(&w,build_tag);character(&w,',');
  for(unsigned i=0;i<3;i++)hex_word(&w,uid[i]);
  character(&w,',');hex_word(&w,reset_flags);
  return ScapText_End(&w);
}
