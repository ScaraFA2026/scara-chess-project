#include "scara_chess_game/motion_plan.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace scara;
void check(bool value,const char *message) { if(!value) throw std::runtime_error(message); }
template<class F> void rejects(F f) {
  try { f(); } catch (const std::exception &) { return; }
  throw std::runtime_error("expected calibration refusal");
}
int main(int argc, char **argv) {
  if (argc!=2) return 2;
  auto config=YAML::LoadFile(argv[1]);
  config["depth_mm"]["p"]=YAML::Null;
  config["drop_slots"][0]=YAML::Null;
  Calibration production(YAML::Clone(config));
  Board board{{"a2",'p'},{"b1",'R'},{"e8",'k'},{"h8",'r'},{"e4",'p'},{"d4",'P'}};
  rejects([&]{production.plan(board,"a2a1","","","",{});});
  config["depth_mm"]["p"]=117.5; // Historical pawn measurement for this fixture only.
  Calibration pawn_only(config);
  auto pawn=pawn_only.plan(board,"a2a1","","","",{});
  check(pawn.transfers.size()==1 && pawn.transfers[0][2]==117.5f,"pawn depth");
  const auto &m=pawn.transfers[0];
  check(std::abs(m[6]-360*((m[3]-m[0])+(m[4]-m[1])))<1e-4f,"wrist sign");
  check(encode_batch(pawn.transfers,0).size()==28,"single transfer bytes");
  rejects([&]{production.plan(board,"a2b1q","b1","","",{});});
  // Synthetic fixtures only; these coordinates are never deployed as tuning.
  for (auto piece: {"q","r","b","n","k"}) config["depth_mm"][piece]=109.0;
  for(size_t i=0;i<20;++i) config["drop_slots"][i]=YAML::Load("[0.11, -0.1, 102]");
  config["promotion_reserves"]["q"][0]=YAML::Load("[0.15, 0.02, 110]");
  Calibration tuned(config);
  Inventory stock; stock.used_drop=4;
  auto promotion=tuned.plan(board,"a2b1q","b1","","",stock);
  check(promotion.transfers.size()==3 && promotion.after.used_drop==6 && stock.used_drop==4,"capture-promotion reservation");
  check(promotion.after.used_reserve.at('q')==1 && promotion.transfers[2][2]==110,"reserve depth");
  check(encode_batch(promotion.transfers,0).size()==56 && encode_batch(promotion.transfers,2).size()==28,"two commands for three transfers");
  check(tuned.plan(board,"e8g8","","h8","f8",{}).transfers.size()==2,"castle");
  auto ep=tuned.plan(board,"e4d3","d4","","",{});
  check(ep.transfers.size()==2 && ep.after.used_drop==1,"en passant");
  stock.used_drop=19; rejects([&]{tuned.plan(board,"a2b1q","b1","","",stock);});
  check(stock.used_drop==19,"partial tray reservation leaked");
  stock.used_drop=20; rejects([&]{tuned.plan(board,"e4d3","d4","","",stock);});
  std::cout<<"calibrated moves, special moves, inventory and CAN batches passed\n";
}
