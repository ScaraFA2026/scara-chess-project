#pragma once
#include <array>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace scara {
using Board = std::map<std::string, char>;
Board board_from_fen(const std::string &fen);
std::string physical_placement(const std::string &logical_fen, const std::set<std::string> &proxy_queens);
struct Pose { float j0, j1, depth; };
using Transfer = std::array<float, 7>;
struct Inventory {
  size_t used_drop = 0;
  std::map<char, size_t> used_reserve;
  std::set<std::string> proxy_queens; // Black queens represented by physical pawns.
};
struct Plan {
  std::vector<Transfer> transfers;
  Inventory after;
};
class Calibration {
public:
  explicit Calibration(YAML::Node config);
  Plan plan(const Board &before, const std::string &uci, const std::string &captured,
            const std::string &rook_from, const std::string &rook_to, const Inventory &inventory) const;
private:
  YAML::Node config_;
  Pose square(const std::string &name, char piece) const;
  Pose slot(const YAML::Node &slots, size_t index, const std::string &label, float piece_depth) const;
};
std::vector<uint8_t> encode_batch(const std::vector<Transfer> &moves, size_t first);
} // namespace scara
