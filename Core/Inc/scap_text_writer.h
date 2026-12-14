#ifndef SCAP_TEXT_WRITER_H
#define SCAP_TEXT_WRITER_H
#include <stddef.h>
#include <stdint.h>
typedef struct { char *text; size_t size,used; } scap_text_writer_t;
void ScapText_Begin(scap_text_writer_t*,char*,size_t,const char *prefix);
void ScapText_U32(scap_text_writer_t*,uint32_t);
void ScapText_I32(scap_text_writer_t*,int32_t);
size_t ScapText_End(scap_text_writer_t*);
#endif
