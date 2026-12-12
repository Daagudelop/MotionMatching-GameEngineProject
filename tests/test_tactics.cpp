// Pruebas sin GPU de la lógica táctica. Compilar desde la raíz del proyecto:
// g++ -std=c++17 -I src tests/test_tactics.cpp src/tactics/tactics_grid.cpp src/tactics/tactics_game.cpp src/lve_camera.cpp -o test_tactics
#include "tactics/tactics_game.hpp"
#include "tactics/tactics_picking.hpp"
#include "lve_camera.hpp"
#include <cstdio>
#include <cmath>
using namespace lve; using namespace lve::tactics;
static int fails=0;
static void check(bool c,const char* msg){ if(!c){ printf("FALLA: %s\n",msg); fails++; } else printf("ok: %s\n",msg); }
#define CHECK(...) check(__VA_ARGS__)

int main(){
  Grid g(8,8,1.5f);
  GridPos c; CHECK(g.worldToCell(g.cellCenter({3,5}),c) && c==GridPos{3,5},"cellCenter <-> worldToCell");
  CHECK(!g.worldToCell({100,0,0},c),"fuera de la cuadricula");
  float cost=0; auto p=g.findPath({0,0},{3,0},nullptr,&cost);
  CHECK(p.size()==4 && std::fabs(cost-3.f)<1e-4,"camino recto de 3 casillas cuesta 3");
  p=g.findPath({0,0},{3,3},nullptr,&cost);
  CHECK(p.size()==4 && std::fabs(cost-3*1.41421356f)<1e-3,"diagonal pura");
  for(int z=0;z<7;z++) g.setBlocked({3,z},true);
  p=g.findPath({0,0},{6,0},nullptr,&cost);
  bool through=false; for(auto&q:p) if(q.x==3&&q.z==7) through=true;
  CHECK(!p.empty() && through,"rodea la pared por el hueco");
  g.setBlocked({3,7},true);
  CHECK(g.findPath({0,0},{6,0}).empty(),"sin camino si todo esta bloqueado");
  g.setBlocked({3,7},false);
  Grid h(4,4,1.f); h.setBlocked({1,0},true); h.setBlocked({0,1},true);
  CHECK(h.findPath({0,0},{1,1}).empty(),"no corta esquinas en diagonal");
  auto cm=h.costMap({0,0},10); CHECK(cm[h.index({1,1})]>=kUnreachable,"costMap respeta esquinas");
  Grid k(10,10,1.f); auto cmk=k.costMap({0,0},3.f);
  CHECK(cmk[k.index({3,0})]==3.f && cmk[k.index({4,0})]>=kUnreachable,"costMap respeta el maximo");

  TacticsGame game(8,8,1.5f);
  int a=game.addUnit(0,{1,6},"A",6.f); int b=game.addUnit(0,{2,6},"B",6.f); game.addUnit(1,{5,1},"Enemigo",6.f);
  CHECK(!game.select(2),"no se puede seleccionar al enemigo");
  CHECK(game.select(a) && game.selected()==a,"selecciona unidad propia");
  CHECK(game.zoneOf({1,3})==Zone::Blue,"3 casillas = zona azul");
  CHECK(game.zoneOf({1,0})==Zone::Blue,"6 casillas = zona azul");
  CHECK(game.zoneOf({6,6})==Zone::Blue || game.zoneOf({6,6})==Zone::Yellow,"zona definida");
  CHECK(game.zoneOf({7,0})==Zone::Yellow,"mas de 6 casillas = zona amarilla (carrera)");
  CHECK(game.zoneOf({1,6})==Zone::None,"su propia casilla no es destino");
  CHECK(game.zoneOf({2,6})==Zone::None,"casilla ocupada por aliado no es destino");
  auto plan=game.planMove({1,3});
  CHECK(plan.valid && plan.apCost==1 && plan.path.front()==GridPos{1,6} && plan.path.back()==GridPos{1,3},"plan azul cuesta 1 PA");
  CHECK(game.commitMove(plan) && game.unit(a)->ap==1 && game.unit(a)->cell==GridPos{1,3},"mover gasta 1 PA y cambia de casilla");
  CHECK(game.zoneOf({1,0})==Zone::Blue && game.zoneOf({7,7})==Zone::None,"con 1 PA solo queda la zona azul (sin carrera)");
  plan=game.planMove({1,0}); CHECK(plan.valid && game.commitMove(plan) && game.unit(a)->ap==0,"segundo movimiento deja 0 PA");
  CHECK(game.zoneOf({1,1})==Zone::None && !game.planMove({1,1}).valid,"sin PA no hay movimiento");
  game.select(b); plan=game.planMove({7,0});
  CHECK(plan.valid && plan.zone==Zone::Yellow && plan.apCost==2,"la carrera gasta los 2 PA");
  CHECK(game.commitMove(plan) && game.unit(b)->ap==0,"tras correr quedan 0 PA");
  game.endTurn(); CHECK(game.turn()==2 && game.unit(a)->ap==2 && game.unit(b)->ap==2,"fin de turno repone los PA");
  TacticsGame g2(8,8,1.5f); g2.addUnit(0,{1,6},"A"); int ub=g2.addUnit(0,{2,6},"B");
  g2.select(ub); plan=g2.planMove({0,6});
  bool crossesA=false; for(auto&q:plan.path) if(q==GridPos{1,6}) crossesA=true;
  CHECK(plan.valid && !crossesA && plan.cost>2.f,"no atraviesa a otras unidades (rodea a A)");
  game.selectNext(); CHECK(game.selected()==a || game.selected()==b,"TAB cambia de unidad propia");

  LveCamera cam; float fov=glm::radians(50.f); int W=1280,H=720;
  cam.setPerspectiveProjection(fov,float(W)/H,0.1f,100.f);
  glm::vec3 pos(2.f,-5.f,-4.f), target(0.5f,0.5f,0.f);
  cam.setViewTarget(pos,target);
  float maxErr=0; int n=0;
  for(float gx=-5;gx<=5;gx+=2.5f) for(float gz=-5;gz<=5;gz+=2.5f){
    glm::vec3 gp(gx,0.f,gz); glm::vec3 lp=gameToLve(gp);
    glm::vec4 clip=cam.getProjection()*cam.getView()*glm::vec4(lp,1.f);
    if(clip.w<=0) continue;
    glm::vec3 ndc=glm::vec3(clip)/clip.w;
    if(std::fabs(ndc.x)>1||std::fabs(ndc.y)>1) continue;
    double mx=(ndc.x*0.5+0.5)*W, my=(ndc.y*0.5+0.5)*H;
    glm::vec3 back; bool ok=cursorToGround(mx,my,W,H,fov,cam.getInverseView(),back);
    if(!ok){ maxErr=99; break; }
    maxErr=std::fmax(maxErr,glm::length(back-gp)); n++;
  }
  printf("puntos probados: %d, error maximo: %.6f m\n",n,maxErr);
  CHECK(n>=6 && maxErr<1e-3,"el mouse recupera el punto exacto del suelo (proyeccion real de LveCamera)");
  CHECK(glm::length(lveToGame(gameToLve({1.2f,0.7f,-3.f}))-glm::vec3(1.2f,0.7f,-3.f))<1e-5,"gameToLve/lveToGame son inversas");
  printf("\n%s (%d fallos)\n",fails?"HAY FALLOS":"TODO OK",fails);
  return fails?1:0;
}
