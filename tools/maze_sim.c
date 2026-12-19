/* Host simulator for maze_solver.c: random grid mazes (with loops), timing noise.
 * Build (from the workspace folder, on your Mac):
 *   gcc -O2 -DMZ_HOST_DEBUG -Iinclude tools/maze_sim.c source/maze_solver.c -lm -o maze_sim
 * Run:  ./maze_sim <noise e.g. 0.03> <extra loop edges e.g. 6>
 *       ./maze_sim 0.03 6 <seed>    (verbose trace of one maze)
 */
#define SP 1000.0
#include "maze_solver.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* grid W x H, edges between neighbours. dir 0=N(+y) 1=E 2=S 3=W */
#define W 7
#define H 7
static int edge[W][H][4];
static const int DX[4]={0,1,0,-1}, DY[4]={1,0,-1,0};
static int inb(int x,int y){return x>=0&&y>=0&&x<W&&y<H;}
static void link(int x,int y,int d){int nx=x+DX[d],ny=y+DY[d];edge[x][y][d]=1;edge[nx][ny][(d+2)%4]=1;}
static int deg(int x,int y){int c=0;for(int d=0;d<4;d++)c+=edge[x][y][d];return c;}
static double unitMs[W][H][4];
static double noise;
static double rnd(){return rand()/(double)RAND_MAX;}
static int goalx,goaly;
/* is (x,y) a "junction event" when arriving heading h? straight-through with deg 2 is not */
static int isEvent(int x,int y,int h){ if(x==goalx&&y==goaly) return 1; int d=deg(x,y); if(d==2&&edge[x][y][h]) return 0; return 1;}
/* true shortest time incl turn cost via brute Dijkstra on (cell,heading) */
#define TC 350
static double trueBest(int sx,int sy){
  static double dist[W][H][4]; static int done[W][H][4];
  for(int x=0;x<W;x++)for(int y=0;y<H;y++)for(int d=0;d<4;d++){dist[x][y][d]=1e18;done[x][y][d]=0;}
  dist[sx][sy][0]=0;
  for(;;){double b=1e18;int bx=-1,by=0,bd=0;
    for(int x=0;x<W;x++)for(int y=0;y<H;y++)for(int d=0;d<4;d++) if(!done[x][y][d]&&dist[x][y][d]<b){b=dist[x][y][d];bx=x;by=y;bd=d;}
    if(bx<0) return -1; done[bx][by][bd]=1;
    if(bx==goalx&&by==goaly) return b;
    for(int d=0;d<4;d++){ if(!edge[bx][by][d]) continue; if(((d+2)%4)==bd && !(bx==sx&&by==sy)) continue;
      double tc = (d==bd)?0:TC; if(bx==sx&&by==sy) tc=0;
      /* turn cost only at event nodes (corners/junctions) - straight-through nodes have no turn */
      int nx=bx+DX[d],ny=by+DY[d]; double nd=b+unitMs[bx][by][d]+tc;
      if(nd<dist[nx][ny][d]) dist[nx][ny][d]=nd; }
  }
}
double g_ratio_sum=0; int g_ratio_n=0;
int run(int seed,int loops,int verbose){
  srand(seed); memset(edge,0,sizeof edge);
  /* random spanning tree (DFS) */
  static int vis[W][H]; memset(vis,0,sizeof vis);
  int stx[W*H],sty[W*H],sp=0; stx[sp]=W/2;sty[sp]=0;sp++;vis[W/2][0]=1;
  while(sp){int x=stx[sp-1],y=sty[sp-1];int ds[4],n=0;for(int d=0;d<4;d++){int nx=x+DX[d],ny=y+DY[d];if(inb(nx,ny)&&!vis[nx][ny]&&!(y==0&&d==2))ds[n++]=d;}
    if(!n){sp--;continue;} int d=ds[rand()%n]; link(x,y,d); vis[x+DX[d]][y+DY[d]]=1; stx[sp]=x+DX[d];sty[sp]=y+DY[d];sp++;}
  for(int i=0;i<loops;i++){int x=rand()%W,y=1+rand()%(H-1),d=rand()%4;int nx=x+DX[d],ny=y+DY[d];if(inb(nx,ny)&&ny>=1)link(x,y,d);}
  /* start: below cell (W/2,0): make start cell (W/2,-) -> we start AT (W/2,0) heading N? Use start at (W/2,0) with only exit N for simplicity */
  int sx=W/2,sy=0; for(int d=1;d<4;d++){ if(edge[sx][sy][d]){ edge[sx][sy][d]=0; int nx=sx+DX[d],ny=sy+DY[d]; edge[nx][ny][(d+2)%4]=0; } }
  if(!edge[sx][sy][0]) link(sx,sy,0);
  /* reconnect anything orphaned: re-run reachability; just skip seed if goal unreachable later */
  double cw[W],rh[H]; for(int i=0;i<W;i++)cw[i]=SP*(0.9+0.2*rnd()); for(int i=0;i<H;i++)rh[i]=SP*(0.9+0.2*rnd());
  for(int x=0;x<W;x++)for(int y=0;y<H;y++){ unitMs[x][y][0]=rh[y]; unitMs[x][y][2]=y>0?rh[y-1]:0; unitMs[x][y][1]=cw[x]; unitMs[x][y][3]=x>0?cw[x-1]:0; }
  /* goal: farthest-ish leaf */
  goalx=-1; for(int t=0;t<200;t++){int x=rand()%W,y=2+rand()%(H-2); if(deg(x,y)==1){goalx=x;goaly=y;break;}}
  if(goalx<0) return 2;
  double best=trueBest(sx,sy); if(best<0) return 2;
  /* explore */
  Solver_Start(); int x=sx,y=sy,h=0; int steps=0; char act='S'; double totalTime=0;
  while(steps++<2000){
    double seg=0; /* drive until event */
    do{ seg+=unitMs[x][y][h]; int nx=x+DX[h],ny=y+DY[h]; x=nx;y=ny; } while(!isEvent(x,y,h));
    double meas=seg*(1+noise*(2*rnd()-1)); totalTime+=meas;
    int goal=(x==goalx&&y==goaly); uint8_t rel=0;
    if(!goal){ if(edge[x][y][(h+3)%4])rel|=MZ_EXIT_L; if(edge[x][y][h])rel|=MZ_EXIT_S; if(edge[x][y][(h+1)%4])rel|=MZ_EXIT_R; }
    act=Solver_OnJunction((uint32_t)meas,rel,goal); if(verbose) printf("  at (%d,%d) h=%d rel=%x goal=%d -> %c nodes=%d\n",x,y,h,rel,goal,act,Solver_NodeCount());
    if(act=='G') break; if(goal && act=='B'){ h=(h+2)%4; continue; } if(act=='X'){ if(verbose){printf("seed %d: X\n",seed); void Solver_Dump(void); Solver_Dump();} return 1;}
    int nh = act=='L'?(h+3)%4: act=='R'?(h+1)%4: act=='B'?(h+2)%4:h;
    if(!edge[x][y][nh]){ if(verbose)printf("seed %d: invalid action %c\n",seed,act); return 1;}
    h=nh;
  }
  if(act!='G'){ if(verbose)printf("seed %d: no goal in 2000 steps\n",seed); return 1;}
  mz_plan_t p; if(!Solver_Plan(&p)) {printf("seed %d plan fail\n",seed);return 1;}
  /* replay plan on true maze & time it (true lengths + turn cost) */
  x=sx;y=sy;h=0; double t=0;
  for(int i=0;i<p.n;i++){
    double seg=0; do{ seg+=unitMs[x][y][h]; x+=DX[h];y+=DY[h]; } while(!isEvent(x,y,h));
    t+=seg; char a=p.leg[i].act;
    if(a=='G'){ if(!(x==goalx&&y==goaly)){printf("seed %d: replay ended off goal\n",seed);return 1;} break;}
    if(x==goalx&&y==goaly){printf("seed %d: replay hit goal early\n",seed);return 1;}
    int nh = a=='L'?(h+3)%4: a=='R'?(h+1)%4:h; if(!edge[x][y][nh]){printf("seed %d: replay invalid %c leg %d\n",seed,a,i);return 1;}
    if(a!='S') t+=TC; h=nh;
  }
  if(verbose) printf("seed %d nodes=%d legs=%d explore=%.0f plan=%.0f optimal=%.0f %s\n",seed,Solver_NodeCount(),p.n,totalTime,t,best, t>best*1.001?"SUBOPT":"");
  extern double g_ratio_sum; extern int g_ratio_n; g_ratio_sum+=t/best; g_ratio_n++; return t>best*1.001 ? 3 : 0;
}
int main(int argc,char**argv){ if(argc>3){noise=atof(argv[1]);run(atoi(argv[3]),atoi(argv[2]),1);return 0;}
  int res[4]={0}; noise=atof(argv[1]); int loops=atoi(argv[2]);
  for(int s=1;s<=500;s++) {int r=run(s,loops,0); if(r==1){ printf("FAIL seed %d\n",s);} res[r]++;}
  printf("avg plan/optimal=%.3f  ",g_ratio_sum/g_ratio_n); printf("noise=%.2f loops=%d  ok=%d fail=%d skipped=%d suboptimal=%d\n",noise,loops,res[0],res[1],res[2],res[3]);
}
