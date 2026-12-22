/* SPDX-License-Identifier: GPL-2.0-or-later
 * Executed-instruction checks and cycle model for rbg-plane-1
 * (rbg_plane_experimental.h). Runs the actual big-endian SH-2 object code in
 * Yabause's unmodified interpreter, like harness.c, whose loader, call wrapper
 * and divider model it reuses. Flat RAM, no caches or wait states: MODELLED
 * cycles, not Saturn timing. Copyright (c) 2026 SH2ZAM Contributors. This
 * optional model harness is licensed separately from SH2ZAM's MIT core; see
 * LICENSE.
 *
 * usage: rbg_plane_harness model.elf verify-cases > results.json
 * The ELF must contain bridge.o from benchmarks/rbg-plane-model and the
 * library. Before any timing, random planes, polygons and coefficient entries
 * run on the SH-2 and on the host build, which must agree bit for bit; the
 * host build is checked against independent references by
 * tests/test_rbg_plane.c. Any mismatch exits non-zero. */
#define main sh2_model_main
#include "harness.c"
#undef main
#include <math.h>
#include "sh2zam/rbg_plane_experimental.h"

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
static void bad(const char *what,uint64_t it){fprintf(stderr,"rbg-plane model mismatch: %s (case %"PRIu64")\n",what,it);exit(3);}
static uint32_t rs=UINT32_C(0x2545f491);
static uint32_t rnd(void){rs^=rs<<13;rs^=rs>>17;rs^=rs<<5;return rs;}
static double range(double a,double b){return a+(b-a)*(rnd()/4294967296.0);}
static void put(const char *s,const int32_t *v,u32 n){const u32 a=symc(s);for(u32 i=0;i<n;i++)wl(&cpu,a+4*i,(u32)v[i]);}

struct plane {sh2z_rbg_view_t v;int32_t at[3][3],uv[3][2];uint16_t period[2];};
static void make_plane(struct plane *p){
 p->v.width=320;p->v.height=224;p->v.focal[0]=(int32_t)(range(150,400)*65536);p->v.focal[1]=p->v.focal[0];
 p->v.center[0]=160*65536;p->v.center[1]=(int32_t)(range(80,140)*65536);
 p->period[0]=(uint16_t)(64u<<rnd()%4);p->period[1]=(uint16_t)(64u<<rnd()%4);
 const double h=range(20,200)*(rnd()&1?1:-1),yaw=range(0,6.28),pitch=range(0,.8)*(h>0?1:-1),roll=range(-.4,.4),size=range(150,500);
 for(int i=0;i<3;i++){
  const double x=size*(i==1),z=size*(i==2),x1=x*cos(yaw)-z*sin(yaw),z1=x*sin(yaw)+z*cos(yaw),y2=-h*cos(pitch)+z1*sin(pitch),z2=z1*cos(pitch)+h*sin(pitch);
  const double w[3]={x1*cos(roll)-y2*sin(roll),x1*sin(roll)+y2*cos(roll),z2};
  for(int j=0;j<3;j++)p->at[i][j]=(int32_t)lrint(w[j]*4096);
  p->uv[i][0]=(int32_t)(size*8*(i==1));p->uv[i][1]=(int32_t)(size*8*(i==2));
 }
}
static struct cost run_plane(const struct plane *p,bool *made,uint64_t it){
 const u32 v=symc("view"),t=symc("table");
 for(u32 i=0;i<2;i++){wl(&cpu,v+4*i,(u32)p->v.focal[i]);wl(&cpu,v+8+4*i,(u32)p->v.center[i]);ww(&cpu,symc("period")+2*i,p->period[i]);}
 ww(&cpu,v+16,p->v.width);ww(&cpu,v+18,p->v.height);put("at",&p->at[0][0],9);put("uv",&p->uv[0][0],6);
 sh2z_rbg_table_t h;uint32_t r[2]={0,0};memset(&h,0,sizeof h);*made=sh2z_rbg_plane(&h,&p->v,p->at,p->uv,p->period,r);
 struct cost k=call("plane",0,0);if(k.result!=(u32)*made)bad("plane return",it);
 if(*made){
  int32_t w[24];memcpy(w,&h,sizeof w);
  for(u32 i=0;i<24;i++)if((i<13||i>16)&&rl(&cpu,t+4*i)!=(u32)w[i])bad("plane table",it);
  for(u32 i=0;i<3;i++)if(rw(&cpu,t+0x34+2*i)||rw(&cpu,t+0x3c+2*i))bad("plane pivot",it);
  if(rl(&cpu,symc("index_range"))!=r[0]||rl(&cpu,symc("index_range")+4)!=r[1])bad("plane entries",it);
 }
 return k;
}
struct poly {int32_t xy[10][2],clip[4];uint32_t n,h;};
static void make_poly(struct poly *p,uint32_t n,double lo,double hi){
 const double r=range(lo,hi),cx=range(40,280),cy=range(30,190),g=range(0,6.28);p->n=n;p->h=224;
 for(uint32_t i=0;i<n;i++){p->xy[i][0]=(int32_t)lrint((cx+1.4*r*cos(g+6.2831853*i/n))*65536);p->xy[i][1]=(int32_t)lrint((cy+r*sin(g+6.2831853*i/n))*65536);}
 p->clip[0]=0;p->clip[1]=0;p->clip[2]=320;p->clip[3]=224;
}
static struct cost run_window(const char *name,const struct poly *p,bool exact,uint64_t it){
 uint16_t h[256][2];uint32_t v=0;if(!sh2z_rbg_window(h,p->h,p->clip,p->xy,p->n,&v))bad("host window",it);
 put("xy",&p->xy[0][0],2*p->n);put("clip",p->clip,4);
 struct cost k=call(name,p->n,p->h);if(k.result!=1)bad("window return",it);
 const u32 o=symc("out");
 for(u32 y=0;y<p->h;y++)for(u32 j=0;j<2;j++){const int d=(int)rw(&cpu,o+4*y+2*j)-(int)h[y][j];if(exact?d!=0:(h[y][0]<h[y][1]&&abs(d)>2&&rw(&cpu,o+4*y)<rw(&cpu,o+4*y+2)))bad(name,it);}
 if(exact&&rl(&cpu,symc("visible"))!=v)bad("visible lines",it);
 return k;
}
static uint64_t v_planes,v_refused,v_windows;
static void verify(uint64_t n){
 for(uint64_t i=0;i<n;i++){
  struct plane p;bool made;make_plane(&p);if(i%5==4){p.at[2][0]=(int32_t)rnd();p.at[1][2]=(int32_t)rnd();p.uv[0][0]=(int32_t)(rnd()%65536)-32768;}
  if(i%25==3)p.v.focal[1]=15*65536;
  run_plane(&p,&made,i);if(made)v_planes++;else v_refused++;
  struct poly q;make_poly(&q,3+rnd()%8,1,i%3?200:9000);q.clip[0]=(int32_t)(rnd()%60);q.clip[1]=(int32_t)(rnd()%60);q.clip[2]-=(int32_t)(rnd()%60);q.clip[3]-=(int32_t)(rnd()%60);
  run_window("window",&q,true,i);run_window("window_divu",&q,true,i);v_windows+=2;
 }
 for(uint32_t i=0;i<=SH2Z_RBG_COEFFICIENTS;i+=7)if(call("coefficient",i,0).result!=sh2z_rbg_coefficient(i))bad("coefficient",i);
}

enum {CASES=64};
struct stat {double cycles,instructions;u32 lo,hi;};
static void add(struct stat *s,struct cost k,unsigned i){if(!i){memset(s,0,sizeof *s);s->lo=UINT32_MAX;}s->cycles+=k.cycles;s->instructions+=(double)k.instructions;if(k.cycles<s->lo)s->lo=k.cycles;if(k.cycles>s->hi)s->hi=k.cycles;}
static void show(const char *name,struct stat s,unsigned n){printf("\"%s\":{\"meanCycles\":%.1f,\"meanInstructions\":%.1f,\"minCycles\":%u,\"maxCycles\":%u}",name,s.cycles/n,s.instructions/n,s.lo,s.hi);}
int main(int argc,char**argv){
 if(argc<3){fprintf(stderr,"usage: rbg_plane_harness model.elf verify-cases\n");return 2;}
 load_elf_symbols(argv[1]);load_elf(argv[1]);
 cpu.model=SHMT_SH2;cpu.MappedMemoryReadByte=rb;cpu.MappedMemoryReadWord=rw;cpu.MappedMemoryReadLong=rl;cpu.MappedMemoryWriteByte=wb;cpu.MappedMemoryWriteWord=ww;cpu.MappedMemoryWriteLong=wl;
 for(unsigned i=0;i<65536;i++)cpu.opcodes[i]=decode(SHMT_SH2,(u16)i);for(unsigned i=0;i<256;i++)cpu.fetchlist[i]=fetch;
 verify(strtoull(argv[2],0,10));
 if(!v_planes||!v_refused)bad("planes all ended one way",0);
 printf("{\"schema\":1,\"kind\":\"Yabause isolated SH2 interpreter flat-RAM model, not Saturn timing\",");
 printf("\"verified\":{\"planes\":%"PRIu64",\"planesRefused\":%"PRIu64",\"windows\":%"PRIu64",\"entries\":\"plane, window, window_divu and every seventh coefficient against the host build, bit for bit\"},\"rows\":{",v_planes,v_refused,v_windows);
 struct stat s;
 for(unsigned i=0;i<CASES;i++){struct plane p;bool made;struct cost k;do{make_plane(&p);k=run_plane(&p,&made,i);}while(!made);add(&s,k,i);}
 printf("\"plane\":{\"description\":\"one camera and plane, 320 x 224\",\"entries\":{");show("plane",s,CASES);printf("}}");
 static const struct {const char *name,*what;uint32_t n;double lo,hi;} rows[]={
  {"window_quad_large","4 vertices, most of the screen, 224 lines",4,150,400},
  {"window_quad_small","4 vertices, radius 10 to 40 lines, 224 lines",4,10,40},
  {"window_hexagon","6 vertices, radius 60 to 200 lines, 224 lines",6,60,200}};
 static const char *const w[3]={"window","window_divu","window_plain"};
 for(int r=0;r<3;r++){
  struct stat t[3];
  for(unsigned i=0;i<CASES;i++){struct poly q;make_poly(&q,rows[r].n,rows[r].lo,rows[r].hi);for(int e=0;e<3;e++)add(&t[e],run_window(w[e],&q,e<2,i),i);}
  printf(",\"%s\":{\"description\":\"%s\",\"entries\":{",rows[r].name,rows[r].what);
  for(int e=0;e<3;e++){if(e)putchar(',');show(w[e],t[e],CASES);}
  printf("}}");
 }
 printf("}}\n");
 return 0;
}
