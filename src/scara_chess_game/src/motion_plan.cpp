#include "scara_chess_game/motion_plan.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

namespace scara {
namespace {
template<class Visitor>
void visit_pieces(const std::string &fen, Visitor visit) {
  int rank = 8, file = 0;
  for (size_t i=0; i<fen.size() && fen[i]!=' '; ++i) {
    const char c = fen[i];
    if (c == '/' && file == 8 && rank > 1) { --rank; file = 0; continue; }
    if (c >= '1' && c <= '8') file += c - '0';
    else if (file < 8 && std::string("prnbqkPRNBQK").find(c) != std::string::npos) {
      std::string square{static_cast<char>('a' + file++), static_cast<char>('0' + rank)};
      visit(square, c, i);
    } else throw std::invalid_argument("invalid piece placement");
    if (file > 8) throw std::invalid_argument("invalid rank width");
  }
  if (rank != 1 || file != 8) throw std::invalid_argument("incomplete board");
}
}

Board board_from_fen(const std::string &fen) {
  Board board;
  visit_pieces(fen, [&](const std::string &square, char piece, size_t) {
    board.emplace(square,piece);
  });
  return board;
}

std::string physical_placement(const std::string &logical_fen, const std::set<std::string> &proxy_queens) {
  auto raw = logical_fen.substr(0,logical_fen.find(' '));
  size_t found = 0;
  visit_pieces(logical_fen, [&](const std::string &square, char piece, size_t i) {
    if (!proxy_queens.count(square)) return;
    if (piece!='q') throw std::invalid_argument("expected a black proxy queen on "+square);
    raw[i]='p';
    ++found;
  });
  if (found!=proxy_queens.size()) throw std::invalid_argument("proxy queen on an empty or invalid square");
  return raw;
}

namespace {
float number(const YAML::Node &n, const std::string &label) {
  if (!n.IsScalar()) throw std::runtime_error("missing calibration: " + label);
  float value = n.as<float>();
  if (!std::isfinite(value)) throw std::runtime_error("nonfinite calibration: " + label);
  return value;
}
Pose pose(float j0, float j1, float depth) {
  if (std::abs(j0)>1.f || std::abs(j1)>1.f) throw std::runtime_error("joint outside firmware range");
  if (depth <= 0 || depth > 200) throw std::runtime_error("depth outside (0, 200] mm");
  return {j0, j1, depth};
}
Transfer transfer(Pose a, Pose b) {
  // Positive QDD rotation is CW and positive tool rotation is CCW.
  const float rotation = 360.f * ((b.j0-a.j0) + (b.j1-a.j1));
  if (std::abs(rotation)>720.f) throw std::runtime_error("wrist outside firmware range");
  return {a.j0, a.j1, a.depth, b.j0, b.j1, b.depth, rotation};
}
}
Calibration::Calibration(YAML::Node config) : config_(std::move(config)) {
  const auto squares = config_["squares"];
  if (!squares.IsMap() || squares.size() != 64) throw std::runtime_error("expected 64 board squares");
  for (char f = 'a'; f <= 'h'; ++f) for (char r = '1'; r <= '8'; ++r) {
    const std::string name{f,r};
    const auto xy = squares[name];
    if (!xy.IsSequence() || xy.size()!=2) throw std::runtime_error("invalid square " + name);
    number(xy[0], name); number(xy[1], name);
  }
}
Pose Calibration::square(const std::string &name, char piece) const {
  const auto xy = config_["squares"][name];
  const std::string kind(1, static_cast<char>(std::tolower(piece)));
  return pose(number(xy[0],name), number(xy[1],name), number(config_["depth_mm"][kind],kind+" depth"));
}
Pose Calibration::slot(const YAML::Node &slots, size_t index, const std::string &label, float piece_depth) const {
  if (!slots.IsSequence() || index >= slots.size())
    throw std::runtime_error(label + " exhausted or unconfigured");
  const auto p = slots[index];
  if (!p.IsSequence() || p.size()!=3)
    throw std::runtime_error("unmeasured " + label + " #" + std::to_string(index+1));
  const auto depth = p[2];
  const float z = depth.IsScalar() && depth.Scalar()=="piece" ? piece_depth : number(depth,label);
  return pose(number(p[0],label), number(p[1],label), z);
}
Plan Calibration::plan(const Board &before, const std::string &uci, const std::string &captured,
                       const std::string &rook_from, const std::string &rook_to, const Inventory &inventory) const {
  if (uci.size()!=4 && uci.size()!=5) throw std::runtime_error("invalid robot UCI move");
  Plan result{{}, inventory};
  const auto from = uci.substr(0,2), to = uci.substr(2,2);
  const char mover = before.at(from);
  if (!std::islower(mover)) throw std::runtime_error("expected a black mover");
  for (const auto &s : inventory.proxy_queens) {
    if (before.at(s)!='q') throw std::invalid_argument("expected a black proxy queen on "+s);
  }
  auto move_on_board = [&](char body) {
    result.transfers.push_back(transfer(square(from,body),square(to,body)));
  };
  auto discard = [&](const std::string &s) {
    char p = before.at(s);
    const auto slots = config_["drop_slots"];
    auto &index = result.after.used_drop;
    const auto pickup = square(s,p);
    const auto target = slot(slots, index, "tray", pickup.depth);
    result.transfers.push_back(transfer(pickup,target));
    ++index;
  };
  if (!captured.empty()) discard(captured); // Includes en passant's separate square.
  if (uci.size()==5) {
    if (mover!='p') throw std::invalid_argument("expected a black pawn to promote");
    const char type = uci.back();
    if (type!='q') throw std::invalid_argument("only queen promotion is supported");
    const auto reserves = config_["promotion_reserves"][std::string(1,type)];
    const auto used = inventory.used_reserve.find(type);
    const size_t index = used==inventory.used_reserve.end() ? 0 : used->second;
    if (reserves.IsSequence() && index==reserves.size()) {
      move_on_board('p');
      result.after.proxy_queens.insert(to);
    } else {
      const auto destination = square(to,type);
      const auto reserve = slot(reserves, index, std::string(1,type)+" reserve", destination.depth);
      discard(from);
      result.transfers.push_back(transfer(reserve,destination));
      result.after.used_reserve[type]=index+1;
    }
  } else {
    if (result.after.proxy_queens.erase(from)) {
      move_on_board('p');
      result.after.proxy_queens.insert(to);
    } else {
      move_on_board(mover);
    }
    if (!rook_from.empty())
      result.transfers.push_back(transfer(square(rook_from,'r'),square(rook_to,'r')));
  }
  return result; // All slots resolve before the first byte is sent.
}
std::vector<uint8_t> encode_batch(const std::vector<Transfer> &moves, size_t first) {
  static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559);
  if (first >= moves.size()) throw std::out_of_range("empty MOVE");
  std::vector<uint8_t> data;
  for (size_t i=first; i<std::min(first+2,moves.size()); ++i) {
    for (float f : moves[i]) {
      uint32_t bits; std::memcpy(&bits,&f,sizeof(bits));
      for (unsigned s=0; s<32; s+=8) data.push_back(static_cast<uint8_t>(bits>>s));
    }
  }
  return data; // The CAN bridge adds the 4 padding bytes for a paired MOVE.
}
} // namespace scara
