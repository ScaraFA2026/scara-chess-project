#include "scara_chess_game/motion_plan.hpp"
#include <cctype>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace scara;
void check(bool value,const char *message) { if(!value) throw std::runtime_error(message); }
template<class F> void rejects(F f) {
  try { f(); } catch (const std::exception &) { return; }
  throw std::runtime_error("expected calibration refusal");
}
void capture_box_checks(const YAML::Node &game_config) {
  const Calibration game(game_config);
  const auto slots=game_config["drop_slots"];
  check(slots.size()==22,"production tray needs T2 through T23");
  for (size_t i=0; i<slots.size(); ++i) {
    Inventory stock;
    stock.used_drop=i;
    for (char victim : std::string("PNBRQ")) {
      const auto plan=game.plan({{"c3",'b'},{"d4",victim}},"c3d4","d4","","",stock);
      const auto &drop=plan.transfers.at(0);
      const std::string kind(1, static_cast<char>(std::tolower(victim)));
      const float depth=game_config["depth_mm"][kind].as<float>();
      check(drop[2]==depth && drop[5]==depth,"tray release must use captured piece depth");
      check(drop[3]==slots[i][0].as<float>() && drop[4]==slots[i][1].as<float>(),
            "release must use the next capture slot coordinates");
    }
  }

  const Board quiet{{"a2",'p'}};
  const auto first=game.plan(quiet,"a2a1q","","","",{});
  const auto &pickup=first.transfers.at(1);
  const auto black=game_config["queen_positions"]["T1"];
  const auto white=game_config["queen_positions"]["T24"];
  check(pickup[0]==black[0].as<float>() && pickup[1]==black[1].as<float>() &&
        pickup[2]==game_config["depth_mm"]["q"].as<float>(), "Black queen must come from T1");
  for (const auto &drop : slots) {
    for (const auto &reserve : {black, white})
      check(drop[0].as<float>()!=reserve[0].as<float>() || drop[1].as<float>()!=reserve[1].as<float>(),
            "cannot drop captures on a promotion reserve");
  }
  const auto second=game.plan(quiet,"a2a1q","","","",first.after);
  check(second.transfers.size()==1 && second.after.proxy_queens.count("a1"),"second promotion uses a pawn");
  auto config=YAML::Clone(game_config);
  config["promotion_reserves"]["q"]=YAML::Load("[[0.1, 0.1, null]]");
  const Board promotion{{"a2",'p'},{"b1",'R'}};
  rejects([&]{Calibration(config).plan(promotion,"a2b1q","b1","","",{});});
  config["promotion_reserves"]["q"][0][2]=100;
  const auto plan=Calibration(config).plan(promotion,"a2b1q","b1","","",{});
  check(plan.transfers.at(1)[5]==config["depth_mm"]["p"].as<float>(),
        "discarded promoting pawn uses pawn depth in its capture slot");
  check(plan.transfers.at(2)[2]==100,"replacement queen uses reserve pickup depth");
}
void proxy_checks(const YAML::Node &tuned_config, const Board &before) {
  auto config = YAML::Clone(tuned_config);
  config["promotion_reserves"]["q"] = YAML::Load("[]");
  config["depth_mm"]["q"] = YAML::Null; // A pawn body never requires queen contact calibration.
  Calibration no_queens(config);
  Inventory stock;
  const auto quiet = no_queens.plan(before,"a2a1q","","","",stock);
  check(quiet.transfers.size()==1 && quiet.after.used_drop==0 && quiet.after.used_reserve.empty(),
        "quiet proxy promotion should only move the physical pawn");
  check(quiet.transfers[0][2]==117.5f && quiet.transfers[0][5]==117.5f, "promotion uses pawn depths");
  check(quiet.after.proxy_queens==std::set<std::string>{"a1"} && stock.proxy_queens.empty(),
        "mark destination only in staged inventory");

  auto capture = no_queens.plan(before,"a2b1q","b1","","",stock);
  check(capture.transfers.size()==2 && capture.after.used_drop==1 && capture.after.used_reserve.empty(),
        "proxy capture-promotion tray and reserve usage");
  check(capture.transfers[0][2]==109 && capture.transfers[0][5]==102 &&
        capture.transfers[1][2]==117.5f && capture.transfers[1][5]==117.5f,
        "captured rook goes to tray before pawn takes its square");
  const std::string fen = "7q/8/8/8/8/8/3N4/1q6 w - - 0 2";
  check(physical_placement(fen,capture.after.proxy_queens)=="7q/8/8/8/8/8/3N4/1p6",
        "vision sees the proxy as a black pawn and the real queen as a queen");
  check(physical_placement(fen,{"b1","h8"})=="7p/8/8/8/8/8/3N4/1p6","two proxies");
  rejects([&]{physical_placement(fen,{"d2"});});
  rejects([&]{physical_placement(fen,{"a4"});});

  const auto queens = board_from_fen(fen);
  auto moved = no_queens.plan(queens,"b1e4","","","",capture.after);
  check(moved.after.proxy_queens==std::set<std::string>{"e4"} && moved.transfers[0][2]==117.5f &&
        moved.transfers[0][5]==117.5f, "diagonal queen move tracks the pawn body");
  // A later queen capture carries the same pawn body and discards the victim.
  Board again{{"e4",'q'},{"e1",'N'}};
  auto takes = no_queens.plan(again,"e4e1","e1","","",moved.after);
  check(takes.transfers.size()==2 && takes.after.used_drop==2 &&
        takes.transfers.back()[2]==117.5f && takes.transfers.back()[5]==117.5f &&
        takes.after.proxy_queens==std::set<std::string>{"e1"}, "proxy queen capture");
  stock.used_drop = 22;
  rejects([&]{no_queens.plan(before,"a2b1q","b1","","",stock);});
  check(stock.used_drop==22 && stock.proxy_queens.empty(), "failed move leaked proxy");
  check(no_queens.plan(before,"a2a1q","","","",stock).after.used_drop==22,
        "a full tray does not prevent quiet pawn-as-queen promotion");

  const Calibration one_queen(YAML::Clone(tuned_config));
  const auto real = one_queen.plan(before,"a2a1q","","","",{});
  check(real.transfers.size()==2 && real.after.used_drop==1 && real.after.used_reserve.at('q')==1 &&
        real.after.proxy_queens.empty(),"first promotion uses loaded physical queen");
  const auto second = one_queen.plan(before,"a2b1q","b1","","",real.after);
  check(second.transfers.size()==2 && second.after.used_drop==2 && second.after.used_reserve.at('q')==1 &&
        second.after.proxy_queens==std::set<std::string>{"b1"},"exhausted queen stock uses pawn");
  config["promotion_reserves"]["q"] = YAML::Load("[null]");
  config["depth_mm"]["q"] = 109;
  const Calibration unmeasured(config);
  rejects([&]{unmeasured.plan(before,"a2a1q","","","",{});});
}
int main(int argc, char **argv) {
  if (argc!=2) return 2;
  auto config=YAML::LoadFile(argv[1]);
  capture_box_checks(config);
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
  for(size_t i=0;i<22;++i) config["drop_slots"][i]=YAML::Load("[0.11, -0.1, 102]");
  config["promotion_reserves"]["q"]=YAML::Load("[[0.15, 0.02, 110]]");
  Calibration tuned(config);
  Inventory stock; stock.used_drop=4;
  auto promotion=tuned.plan(board,"a2b1q","b1","","",stock);
  check(promotion.transfers.size()==3 && promotion.after.used_drop==6 && stock.used_drop==4,"capture-promotion reservation");
  check(promotion.after.used_reserve.at('q')==1 && promotion.transfers[2][2]==110,"reserve depth");
  check(encode_batch(promotion.transfers,0).size()==56 && encode_batch(promotion.transfers,2).size()==28,"two commands for three transfers");
  check(tuned.plan(board,"e8g8","","h8","f8",{}).transfers.size()==2,"castle");
  auto ep=tuned.plan(board,"e4d3","d4","","",{});
  check(ep.transfers.size()==2 && ep.after.used_drop==1,"en passant");
  stock.used_drop=21;
  check(tuned.plan(board,"e4d3","d4","","",stock).after.used_drop==22,"final capture slot");
  rejects([&]{tuned.plan(board,"a2b1q","b1","","",stock);});
  check(stock.used_drop==21,"partial tray reservation leaked");
  stock.used_drop=22; rejects([&]{tuned.plan(board,"e4d3","d4","","",stock);});
  proxy_checks(config,board);
  std::cout<<"calibrated moves, special moves, physical and pawn-shaped queens, inventory and CAN batches passed\n";
}
