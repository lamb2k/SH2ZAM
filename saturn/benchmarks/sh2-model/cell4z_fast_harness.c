/* SPDX-License-Identifier: GPL-2.0-or-later
 * Executed-instruction checks and cycle model for the cell4z-fast-1 decoder
 * (cell4z_fast_experimental.h). Runs the actual big-endian SH-2 object code in
 * Yabause's unmodified interpreter, like harness.c, whose loader and call
 * wrapper it reuses. Flat RAM, no caches or wait states: MODELLED cycles, not
 * Saturn timing. Copyright (c) 2026 SH2ZAM Contributors. This optional model
 * harness is licensed separately from SH2ZAM's MIT core; see LICENSE.
 *
 * usage: cell4z_fast_harness model.elf verify-cells > results.json
 * The ELF must contain bridge.o from benchmarks/cell4z-fast-model and the
 * library. Before any timing, generated cells are decoded by the SH-2 fast
 * and base decoders and by the host build, and compared with the pixels that
 * were encoded; damaged, cut and random streams must end alike everywhere,
 * and no stream read may pass the readable bytes. Any mismatch exits non-zero. */
#define main sh2_model_main
#include "harness.c"
#undef main
#include "../../tests/cell4z_fixture.h"
#include "sh2zam/cell4z_fast_experimental.h"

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
static struct cost call(const char *name,u32 a,u32 b,u32 c){char tmp[140];snprintf(tmp,sizeof tmp,"_%s",name);return invoke(tmp,a,b,c,0);}

static void bad(const char *what,uint64_t it){fprintf(stderr,"cell4z-fast model mismatch: %s (case %"PRIu64")\n",what,it);exit(3);}
static void put_bytes(const char *s,const uint8_t *b,u32 n){const u32 at=symc(s);for(u32 i=0;i<n;i++)wb(&cpu,at+i,b[i]);}

/* Reads of the stream buffer: the highest address touched. */
enum {STREAM=8192,OUT=1024,WORDS=C4_WMAX*C4_HMAX/4};
static u32 stream_at,stream_top;
static void seen(u32 a,u32 n){if(a>=stream_at&&a<stream_at+STREAM&&a+n>stream_top)stream_top=a+n;}
static u8 rb_w(SH2_struct*s,u32 a){seen(a,1);return rb(s,a);}
static u16 rw_w(SH2_struct*s,u32 a){seen(a,2);return rw(s,a);}
static u32 rl_w(SH2_struct*s,u32 a){seen(a,4);return rl(s,a);}

static c4_codes_t codes;
static uint8_t h_arena[16384],h_scratch[SH2Z_CELL4Z_FAST_SCRATCH],h_fast[SH2Z_CELL4Z_FAST_BYTES] __attribute__((aligned(4)));
static sh2z_cell4z_tables_t h_tables;
static struct cost k_base,k_fast;
static void new_codes(unsigned kind){
 if(!c4_codes(&codes,kind,60))bad("codes",kind);
 if(!sh2z_cell4z_build(h_arena,sizeof h_arena,&codes.len[0][0],&h_tables)||!sh2z_cell4z_fast_build(h_fast,h_scratch,&codes.len[0][0],h_arena,&h_tables))bad("host tables",kind);
 put_bytes("len",&codes.len[0][0],sizeof codes.len);
 k_base=call("build_base",0,0,0);k_fast=call("build_fast",0,0,0);
 if(!k_base.result||k_fast.result!=1)bad("SH-2 tables",kind);
}

struct cell {uint32_t w,h,readable;size_t bits;uint8_t px[C4_WMAX*C4_HMAX],s[STREAM];};
static void make_cell(struct cell *c,unsigned kind,u32 w,u32 h){
 c->w=w;c->h=h;c4_pixels(c->px,w,h,kind);
 for(unsigned i=0;i<STREAM;i++)c->s[i]=(uint8_t)c4_rnd();
 static uint8_t e[STREAM];c->bits=c4_encode(e,sizeof e,&codes,c->px,w,h);if(!c->bits)bad("encode",kind);
 const u32 own=(u32)((c->bits+15)/16*2);memcpy(c->s,e,own);c->readable=own+SH2Z_CELL4Z_SLACK(w,h_tables.lmax);
 if(c->readable>STREAM)bad("stream size",kind);
}
static struct cost decode_on(const char *name,const struct cell *c,uint16_t *o,uint64_t it){
 const u32 at=symc("out");for(u32 i=0;i<OUT;i++)ww(&cpu,at+2*i,0xBEEF);
 stream_top=0;struct cost k=call(name,c->w,c->h,c->readable);
 if(stream_top>stream_at+c->readable)bad("read past the readable bytes",it);
 for(u32 i=0;i<=WORDS;i++)o[i]=rw(&cpu,at+2*i);
 return k;
}
static uint64_t v_cells,v_pixels,v_hostile,v_refused;
static void verify_cell(const struct cell *c,bool valid,uint64_t it){
 static uint16_t f[WORDS+1],b[WORDS+1],h[WORDS+1];size_t hb=0;
 put_bytes("stream",c->s,STREAM);
 for(u32 i=0;i<=WORDS;i++)h[i]=0xBEEF;
 const bool hr=sh2z_cell4z_fast_decode(h,c->w,c->h,c->s,c->readable,h_arena,&h_tables,h_fast,&hb);
 struct cost kf=decode_on("fast_decode",c,f,it);const u32 fb=rl(&cpu,symc("bits"));
 struct cost kb=decode_on("base_decode",c,b,it);const u32 bb=rl(&cpu,symc("bits"));
 if(kf.result!=(u32)hr||kb.result!=(u32)hr)bad("return value",it);
 if(valid&&!hr)bad("valid stream refused",it);
 if(hr&&(memcmp(f,b,sizeof f)||memcmp(f,h,sizeof f)||fb!=bb||fb!=(u32)hb))bad("words or bits",it);
 if(valid){
  if(hb!=c->bits||f[c->w*c->h/4]!=0xBEEF)bad("length",it);
  for(u32 p=0;p<c->w*c->h;p++)if(((f[p>>2]>>(12-4*(p&3)))&15)!=c->px[p])bad("pixels",it);
  v_cells++;v_pixels+=c->w*c->h;
 }else{v_hostile++;v_refused+=!hr;}
}
static void verify(uint64_t cells){
 static struct cell c;
 for(unsigned kind=0;kind<C4_KINDS;kind++){
  new_codes(kind);
  for(uint64_t it=0;it<cells;it++){
   make_cell(&c,it%3?kind:(unsigned)(it/3)%C4_KINDS,8*(1+c4_rnd()%8),1+c4_rnd()%48);
   verify_cell(&c,true,it);
   const u32 full=c.readable,own=(u32)((c.bits+15)/16*2);
   c.readable=2+2*(c4_rnd()%(full/2));verify_cell(&c,false,it);c.readable=full;
   c.s[c4_rnd()%own]^=(uint8_t)(1u<<(c4_rnd()&7));verify_cell(&c,false,it);
   for(unsigned i=0;i<full;i++)c.s[i]=(uint8_t)c4_rnd();verify_cell(&c,false,it);
  }
 }
}

/* ---- cost rows: 32 generated cells of 64 x 48 pixels per kind ---- */
struct row {const char *name,*description;unsigned kind;};
static const struct row rows[]={
 {"blob","opaque banded shape on a transparent ground",0},
 {"flat","long flat areas, short codes",1},
 {"noise","uniform random pixels, long codes (worst case)",2},
 {"sparse","single pixels between short transparent gaps",3},
};
enum {CELLS=32};
static void cost_row(const struct row *r,bool first){
 static struct cell c;static const char *const names[2]={"fast_decode","base_decode"};static uint16_t o[WORDS+1];
 uint64_t cyc[2]={0},ins[2]={0},bits=0;u32 lo[2]={UINT32_MAX,UINT32_MAX},hi[2]={0};
 c4_rng=UINT32_C(0x9e3779b9)+r->kind;new_codes(r->kind);
 for(unsigned i=0;i<CELLS;i++){
  make_cell(&c,r->kind,C4_WMAX,C4_HMAX);verify_cell(&c,true,i);bits+=c.bits;
  for(int e=0;e<2;e++){struct cost k=decode_on(names[e],&c,o,i);cyc[e]+=k.cycles;ins[e]+=k.instructions;if(k.cycles<lo[e])lo[e]=k.cycles;if(k.cycles>hi[e])hi[e]=k.cycles;}
 }
 const double px=(double)CELLS*C4_WMAX*C4_HMAX;
 printf("%s\"%s\":{\"description\":\"%s\",\"cells\":%d,\"pixelsPerCell\":%d,\"bitsPerPixel\":%.3f,\"buildBaseCycles\":%u,\"buildFastCycles\":%u,\"entries\":{",first?"":",",r->name,r->description,CELLS,C4_WMAX*C4_HMAX,(double)bits/px,k_base.cycles,k_fast.cycles);
 for(int e=0;e<2;e++)printf("%s\"%s\":{\"cyclesPerPixel\":%.2f,\"instructionsPerPixel\":%.2f,\"minCellCycles\":%u,\"maxCellCycles\":%u}",e?",":"",names[e],(double)cyc[e]/px,(double)ins[e]/px,lo[e],hi[e]);
 printf("}}");
}

int main(int argc,char**argv){
 if(argc<3){fprintf(stderr,"usage: cell4z_fast_harness model.elf verify-cells\n");return 2;}
 load_elf_symbols(argv[1]);load_elf(argv[1]);stream_at=symc("stream");
 cpu.model=SHMT_SH2;cpu.MappedMemoryReadByte=rb_w;cpu.MappedMemoryReadWord=rw_w;cpu.MappedMemoryReadLong=rl_w;cpu.MappedMemoryWriteByte=wb;cpu.MappedMemoryWriteWord=ww;cpu.MappedMemoryWriteLong=wl;
 for(unsigned i=0;i<65536;i++)cpu.opcodes[i]=decode(SHMT_SH2,(u16)i);for(unsigned i=0;i<256;i++)cpu.fetchlist[i]=fetch;
 verify(strtoull(argv[2],0,10));
 if(!v_refused||v_refused==v_hostile)bad("hostile streams all ended one way",0);
 printf("{\"schema\":1,\"kind\":\"Yabause isolated SH2 interpreter flat-RAM model, not Saturn timing\",");
 printf("\"verified\":{\"cells\":%"PRIu64",\"pixels\":%"PRIu64",\"hostileStreams\":%"PRIu64",\"hostileRefused\":%"PRIu64",\"entries\":\"fast_decode and base_decode against the encoded pixels and the host build: every word, bits_used, the return value, nothing written past the cell, no stream read past the readable bytes\"},",v_cells,v_pixels,v_hostile,v_refused);
 printf("\"rows\":{");
 for(size_t i=0;i<sizeof rows/sizeof rows[0];i++)cost_row(&rows[i],i==0);
 printf("}}\n");
 return 0;
}
