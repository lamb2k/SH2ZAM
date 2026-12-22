/* SPDX-License-Identifier: GPL-2.0-or-later
 * Executed-instruction checks and cycle model for the slot cache requests of
 * sprite-cache-1 and sprite-cache-2 (sprite_cache_experimental.h). Runs the actual
 * big-endian SH-2 object code in Yabause's unmodified interpreter, like
 * harness.c, whose loader and call wrapper it reuses. Flat RAM, no caches or
 * wait states: MODELLED cycles, not Saturn timing. Copyright (c) 2026 SH2ZAM
 * Contributors. This optional model harness is licensed separately from
 * SH2ZAM's MIT core; see LICENSE.
 *
 * usage: sprite_cache_harness model.elf verify-frames > results.json
 * The ELF must contain bridge.o from benchmarks/sprite-cache-model and the
 * library. Before any timing, random request sequences run on the SH-2 and on
 * the host build; every result, slot, remembered word, slot record and counter
 * must agree after every call. Any mismatch exits non-zero. */
#define main sh2_model_main
#include "harness.c"
#undef main
#include "sh2zam/sprite_cache_experimental.h"

static void load_elf_symbols(const char *path) {
 FILE*f=fopen(path,"rb");if(!f){perror(path);exit(2);}
 fseek(f,0,SEEK_END);long length=ftell(f);rewind(f);
 unsigned char*b=malloc((size_t)length);if(!b||fread(b,1,(size_t)length,f)!=(size_t)length)exit(2);fclose(f);
 u32 shoff=be32(b+32);u16 shentsize=be16(b+46),shnum=be16(b+48);
 for(unsigned i=0;i<shnum;i++){
  const unsigned char*sh=b+shoff+(size_t)i*shentsize;
  if(be32(sh+4)!=2)continue; /* SHT_SYMTAB */
  u32 off=be32(sh+16),size=be32(sh+20),link=be32(sh+24);
  const unsigned char*str=b+be32(b+shoff+(size_t)link*shentsize+16);
  for(u32 p=off;p+16<=off+size;p+=16){
   const char*name=(const char*)str+be32(b+p);
   if(!*name||nsymbols>=2048)continue;
   if(strlen(name)>=sizeof symbols[0].name)continue;
   symbols[nsymbols].address=be32(b+p+4);strcpy(symbols[nsymbols++].name,name);
  }
 }
 free(b);
}
static u32 symc(const char *name){char tmp[140];snprintf(tmp,sizeof tmp,"_%s",name);return sym(tmp);}
static struct cost call(const char *name,u32 a,u32 b){char tmp[140];snprintf(tmp,sizeof tmp,"_%s",name);return invoke(tmp,a,b,0,0);}
static void bad(const char *what,uint64_t it){fprintf(stderr,"sprite-cache model mismatch: %s (case %"PRIu64")\n",what,it);exit(3);}
static uint32_t rs=UINT32_C(0x2545f491);
static uint32_t rnd(void){rs^=rs<<13;rs^=rs>>17;rs^=rs<<5;return rs;}

/* ---- the pool on both sides ---- */
enum {MAX=128,GET=0,AT,INDEXED,FIND,ENTRIES};
static const char *const entry[ENTRIES]={"get","get_at","get_indexed","find"};
static sh2z_scache_slot_t hs[MAX];static sh2z_scache_t hc;
static u32 a_slots,a_cache,a_slot,a_where;
static void push(void){
 for(u32 i=0;i<hc.count;i++){const u32 p=a_slots+20*i;wl(&cpu,p,hs[i].key);wl(&cpu,p+4,hs[i].last_use);wl(&cpu,p+8,hs[i].addr);wl(&cpu,p+12,hs[i].bytes);wl(&cpu,p+16,hs[i].state);}
 wl(&cpu,a_cache,a_slots);wl(&cpu,a_cache+4,hc.count);wl(&cpu,a_cache+8,hc.frame);wl(&cpu,a_cache+12,hc.live);
 wl(&cpu,a_cache+16,hc.hits);wl(&cpu,a_cache+20,hc.misses);wl(&cpu,a_cache+24,hc.evictions);wl(&cpu,a_cache+28,hc.refused);
}
static void compare(uint64_t it){
 for(u32 i=0;i<hc.count;i++){const u32 p=a_slots+20*i;if(rl(&cpu,p)!=hs[i].key||rl(&cpu,p+4)!=hs[i].last_use||rl(&cpu,p+8)!=hs[i].addr||rl(&cpu,p+12)!=hs[i].bytes||rl(&cpu,p+16)!=hs[i].state)bad("slot record",it);}
 if(rl(&cpu,a_cache+16)!=hc.hits||rl(&cpu,a_cache+20)!=hc.misses||rl(&cpu,a_cache+24)!=hc.evictions||rl(&cpu,a_cache+28)!=hc.refused)bad("counters",it);
}
/* One request on both sides; the pool must be pushed. */
static struct cost request(int e,u32 key,u32 bytes,uint16_t *where,int *result,uint64_t it){
 uint32_t s=0xABCDu;const uint16_t w0=*where;int r;
 switch(e){
 case GET:r=sh2z_scache_get(&hc,key,bytes,false,&s);break;
 case AT:r=sh2z_scache_get_at(&hc,key,bytes,false,&s,where);break;
 case INDEXED:r=sh2z_scache_get_indexed(&hc,key,bytes,false,&s,where);break;
 default:r=sh2z_scache_find(&hc,key,&s,where)?0:9;break;
 }
 wl(&cpu,a_slot,0xABCDu);ww(&cpu,a_where,w0);
 struct cost k=call(entry[e],key,bytes);
 if(k.result!=(u32)r||rl(&cpu,a_slot)!=s||(e!=GET&&rw(&cpu,a_where)!=*where))bad(entry[e],it);
 *result=r;return k;
}
static uint64_t v_requests;
static void setup(u32 a,u32 b,u32 c){
 const uint32_t sizes[3]={512,1024,2048},counts[3]={a,b,c};
 const u32 n=sh2z_scache_layout(hs,MAX,0,0x40000,sizes,counts,3,0);
 if(!n||!sh2z_scache_init(&hc,hs,n,2))bad("setup",n);
}
static void verify(uint64_t frames){
 static uint16_t index[30*32],own[30];uint32_t cell[30];
 for(int e=AT;e<=INDEXED;e++){
  setup(12,10,8);memset(index,0,sizeof index);memset(own,0,sizeof own);
  for(u32 o=0;o<30;o++)cell[o]=rnd()%32;
  for(uint64_t f=0;f<frames;f++){
   sh2z_scache_frame(&hc);
   for(u32 i=0;i<hc.count;i++)if(hs[i].state==SH2Z_SCACHE_FILLING&&rnd()%2)sh2z_scache_ready(&hc,i);
   push();
   for(u32 q=0;q<4;q++){
    const u32 o=rnd()%30;if(rnd()%4==0)cell[o]=rnd()%32;
    const u32 key=o*32+cell[o],bytes=200+key*97%1700;int r;
    uint16_t *w=e==INDEXED?&index[key]:&own[o];
    request(e,key,bytes,w,&r,f);compare(f);v_requests++;
    if(r==SH2Z_SCACHE_PENDING){uint16_t t=own[o];request(FIND,o*32+(cell[o]+31)%32,0,&t,&r,f);compare(f);v_requests++;}
   }
  }
 }
}

/* ---- cost rows: a full pool, least recently used slot last but one ---- */
static bool first=true;
static void cost_row(const char *name,const char *what,u32 n,u32 at,bool held,uint16_t remembered){
 printf("%s\"%s\":{\"description\":\"%s\",\"slots\":%u,\"entries\":{",first?"":",",name,what,n);first=false;
 bool f=true;
 for(int e=0;e<ENTRIES;e++){
  if(e==FIND&&!held&&remembered)continue;
  setup(n,0,0);hc.frame=100;
  for(u32 i=0;i<n;i++){hs[i].key=1000+i;hs[i].state=SH2Z_SCACHE_READY;hs[i].last_use=50+i%7;}
  hs[at].last_use=1;push();
  uint16_t w=remembered;int r;
  struct cost k=request(e,held?1000+at:5,512,&w,&r,n);compare(n);
  if(r!=(held?SH2Z_SCACHE_HIT:e==FIND?9:SH2Z_SCACHE_MISS))bad("cost row result",n);
  printf("%s\"%s\":{\"cycles\":%u,\"instructions\":%"PRIu64"}",f?"":",",entry[e],k.cycles,k.instructions);f=false;
 }
 printf("}}");
}
int main(int argc,char**argv){
 if(argc<3){fprintf(stderr,"usage: sprite_cache_harness model.elf verify-frames\n");return 2;}
 load_elf_symbols(argv[1]);load_elf(argv[1]);a_slots=symc("slots");a_cache=symc("cache");a_slot=symc("slot");a_where=symc("where");
 cpu.model=SHMT_SH2;cpu.MappedMemoryReadByte=rb;cpu.MappedMemoryReadWord=rw;cpu.MappedMemoryReadLong=rl;cpu.MappedMemoryWriteByte=wb;cpu.MappedMemoryWriteWord=ww;cpu.MappedMemoryWriteLong=wl;
 for(unsigned i=0;i<65536;i++)cpu.opcodes[i]=decode(SHMT_SH2,(u16)i);for(unsigned i=0;i<256;i++)cpu.fetchlist[i]=fetch;
 verify(strtoull(argv[2],0,10));
 printf("{\"schema\":1,\"kind\":\"Yabause isolated SH2 interpreter flat-RAM model, not Saturn timing\",");
 printf("\"verified\":{\"requests\":%"PRIu64",\"entries\":\"get_at, get_indexed and find against the host build: result, slot, remembered word, every slot record and counter after every call\"},\"rows\":{",v_requests);
 static const u32 n[2]={32,96};char name[64];
 for(int i=0;i<2;i++){
  snprintf(name,sizeof name,"hit_middle_n%u",n[i]);cost_row(name,"key held by the middle slot, remembered word right",n[i],n[i]/2,true,(uint16_t)(n[i]/2+1));
  snprintf(name,sizeof name,"miss_n%u",n[i]);cost_row(name,"key not held, no remembered word: a slot is claimed (find: false)",n[i],n[i]/2,false,0);
  snprintf(name,sizeof name,"stale_n%u",n[i]);cost_row(name,"key not held, remembered word names a slot reused since: a slot is claimed",n[i],n[i]/2,false,3);
 }
 printf("}}\n");
 return 0;
}
