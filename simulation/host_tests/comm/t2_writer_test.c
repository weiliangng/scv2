#include "scap_text_writer.h"
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>
static int old(char *b,size_t n,const uint32_t *v) { return snprintf(b,n,"T2,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d,%u,%u,%u,%u,%u,%ld,%ld,%u,%u,%u,%ld,%ld,%lu,%lu,%lu,%ld,%ld,%ld,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%lu,%ld,%lu,%lu,%lu\r\n",
(unsigned long)(v[0]),(unsigned long)(v[1]),(unsigned long)(v[2]),(unsigned long)(v[3]),(unsigned long)(v[4]),(unsigned)(v[5]),(unsigned)(v[6]),(unsigned)(v[7]),(unsigned)(v[8]),(unsigned)(v[9]),(long)((int32_t)v[10]),(long)((int32_t)v[11]),(long)((int32_t)v[12]),(long)((int32_t)v[13]),(long)((int32_t)v[14]),(long)((int32_t)v[15]),(long)((int32_t)v[16]),(long)((int32_t)v[17]),(unsigned long)(v[18]),(unsigned long)(v[19]),(unsigned long)(v[20]),(unsigned long)(v[21]),(unsigned long)(v[22]),(unsigned long)(v[23]),(unsigned long)(v[24]),(unsigned long)(v[25]),(unsigned long)(v[26]),(unsigned long)(v[27]),(unsigned long)(v[28]),(unsigned)(v[29]),(unsigned)(v[30]),(unsigned)(v[31]),(unsigned)(v[32]),(unsigned)(v[33]),(unsigned)(v[34]),(unsigned)(v[35]),(unsigned)(v[36]),(unsigned long)(v[37]),(unsigned)(v[38]),(unsigned)(v[39]),(unsigned)(v[40]),(unsigned)(v[41]),(unsigned)(v[42]),(unsigned)(v[43]),(unsigned)(v[44]),(unsigned)(v[45]),(unsigned)(v[46]),(unsigned)(v[47]),(unsigned)(v[48]),(unsigned)(v[49]),(unsigned)(v[50]),(unsigned)(v[51]),(unsigned)(v[52]),(unsigned)(v[53]),(unsigned)(v[54]),(int)((int32_t)v[55]),(unsigned)(v[56]),(unsigned)(v[57]),(unsigned)(v[58]),(unsigned)(v[59]),(unsigned)(v[60]),(long)((int32_t)v[61]),(long)((int32_t)v[62]),(unsigned)(v[63]),(unsigned)(v[64]),(unsigned)(v[65]),(long)((int32_t)v[66]),(long)((int32_t)v[67]),(unsigned long)(v[68]),(unsigned long)(v[69]),(unsigned long)(v[70]),(long)((int32_t)v[71]),(long)((int32_t)v[72]),(long)((int32_t)v[73]),(unsigned long)(v[74]),(unsigned long)(v[75]),(unsigned long)(v[76]),(long)((int32_t)v[77]),(long)((int32_t)v[78]),(long)((int32_t)v[79]),(long)((int32_t)v[80]),(long)((int32_t)v[81]),(long)((int32_t)v[82]),(long)((int32_t)v[83]),(long)((int32_t)v[84]),(unsigned long)(v[85]),(unsigned long)(v[86]),(unsigned long)(v[87]),(unsigned long)(v[88]),(long)((int32_t)v[89]),(unsigned long)(v[90]),(unsigned long)(v[91]),(unsigned long)(v[92])); }
static size_t current(char *b,size_t n,const uint32_t *v) { scap_text_writer_t w;ScapText_Begin(&w,b,n,"T2");
ScapText_U32(&w,(uint32_t)v[0]);
ScapText_U32(&w,(uint32_t)v[1]);
ScapText_U32(&w,(uint32_t)v[2]);
ScapText_U32(&w,(uint32_t)v[3]);
ScapText_U32(&w,(uint32_t)v[4]);
ScapText_U32(&w,(uint32_t)v[5]);
ScapText_U32(&w,(uint32_t)v[6]);
ScapText_U32(&w,(uint32_t)v[7]);
ScapText_U32(&w,(uint32_t)v[8]);
ScapText_U32(&w,(uint32_t)v[9]);
ScapText_I32(&w,(int32_t)v[10]);
ScapText_I32(&w,(int32_t)v[11]);
ScapText_I32(&w,(int32_t)v[12]);
ScapText_I32(&w,(int32_t)v[13]);
ScapText_I32(&w,(int32_t)v[14]);
ScapText_I32(&w,(int32_t)v[15]);
ScapText_I32(&w,(int32_t)v[16]);
ScapText_I32(&w,(int32_t)v[17]);
ScapText_U32(&w,(uint32_t)v[18]);
ScapText_U32(&w,(uint32_t)v[19]);
ScapText_U32(&w,(uint32_t)v[20]);
ScapText_U32(&w,(uint32_t)v[21]);
ScapText_U32(&w,(uint32_t)v[22]);
ScapText_U32(&w,(uint32_t)v[23]);
ScapText_U32(&w,(uint32_t)v[24]);
ScapText_U32(&w,(uint32_t)v[25]);
ScapText_U32(&w,(uint32_t)v[26]);
ScapText_U32(&w,(uint32_t)v[27]);
ScapText_U32(&w,(uint32_t)v[28]);
ScapText_U32(&w,(uint32_t)v[29]);
ScapText_U32(&w,(uint32_t)v[30]);
ScapText_U32(&w,(uint32_t)v[31]);
ScapText_U32(&w,(uint32_t)v[32]);
ScapText_U32(&w,(uint32_t)v[33]);
ScapText_U32(&w,(uint32_t)v[34]);
ScapText_U32(&w,(uint32_t)v[35]);
ScapText_U32(&w,(uint32_t)v[36]);
ScapText_U32(&w,(uint32_t)v[37]);
ScapText_U32(&w,(uint32_t)v[38]);
ScapText_U32(&w,(uint32_t)v[39]);
ScapText_U32(&w,(uint32_t)v[40]);
ScapText_U32(&w,(uint32_t)v[41]);
ScapText_U32(&w,(uint32_t)v[42]);
ScapText_U32(&w,(uint32_t)v[43]);
ScapText_U32(&w,(uint32_t)v[44]);
ScapText_U32(&w,(uint32_t)v[45]);
ScapText_U32(&w,(uint32_t)v[46]);
ScapText_U32(&w,(uint32_t)v[47]);
ScapText_U32(&w,(uint32_t)v[48]);
ScapText_U32(&w,(uint32_t)v[49]);
ScapText_U32(&w,(uint32_t)v[50]);
ScapText_U32(&w,(uint32_t)v[51]);
ScapText_U32(&w,(uint32_t)v[52]);
ScapText_U32(&w,(uint32_t)v[53]);
ScapText_U32(&w,(uint32_t)v[54]);
ScapText_I32(&w,(int32_t)v[55]);
ScapText_U32(&w,(uint32_t)v[56]);
ScapText_U32(&w,(uint32_t)v[57]);
ScapText_U32(&w,(uint32_t)v[58]);
ScapText_U32(&w,(uint32_t)v[59]);
ScapText_U32(&w,(uint32_t)v[60]);
ScapText_I32(&w,(int32_t)v[61]);
ScapText_I32(&w,(int32_t)v[62]);
ScapText_U32(&w,(uint32_t)v[63]);
ScapText_U32(&w,(uint32_t)v[64]);
ScapText_U32(&w,(uint32_t)v[65]);
ScapText_I32(&w,(int32_t)v[66]);
ScapText_I32(&w,(int32_t)v[67]);
ScapText_U32(&w,(uint32_t)v[68]);
ScapText_U32(&w,(uint32_t)v[69]);
ScapText_U32(&w,(uint32_t)v[70]);
ScapText_I32(&w,(int32_t)v[71]);
ScapText_I32(&w,(int32_t)v[72]);
ScapText_I32(&w,(int32_t)v[73]);
ScapText_U32(&w,(uint32_t)v[74]);
ScapText_U32(&w,(uint32_t)v[75]);
ScapText_U32(&w,(uint32_t)v[76]);
ScapText_I32(&w,(int32_t)v[77]);
ScapText_I32(&w,(int32_t)v[78]);
ScapText_I32(&w,(int32_t)v[79]);
ScapText_I32(&w,(int32_t)v[80]);
ScapText_I32(&w,(int32_t)v[81]);
ScapText_I32(&w,(int32_t)v[82]);
ScapText_I32(&w,(int32_t)v[83]);
ScapText_I32(&w,(int32_t)v[84]);
ScapText_U32(&w,(uint32_t)v[85]);
ScapText_U32(&w,(uint32_t)v[86]);
ScapText_U32(&w,(uint32_t)v[87]);
ScapText_U32(&w,(uint32_t)v[88]);
ScapText_I32(&w,(int32_t)v[89]);
ScapText_U32(&w,(uint32_t)v[90]);
ScapText_U32(&w,(uint32_t)v[91]);
ScapText_U32(&w,(uint32_t)v[92]);
return ScapText_End(&w); }
int main(void) {
 uint32_t seed=0xAB123456u,v[93];char a[2048],b[2048];
 for(unsigned k=0;k<30000;k++) {
  for(unsigned i=0;i<93;i++) { seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;v[i]=seed; }
  if(k<4)for(unsigned i=0;i<93;i++)v[i]=k==0?0:k==1?0xffffffffu:k==2?0x80000000u:0x7fffffffu;
  int x=old(a,sizeof(a),v);size_t y=current(b,sizeof(b),v);
  assert(x==(int)y && memcmp(a,b,y+1)==0);
  size_t capacity=seed%1100u+1u;
  x=old(a,capacity,v);y=current(b,capacity,v);
  assert((x>0 && (size_t)x<capacity)==(y>0));
  if(y)assert(memcmp(a,b,y+1)==0);else assert(b[0]==0);
 }
 puts("PASS 30000 randomized 93-field T2 records: exact bytes and truncation admission");return 0;
}
