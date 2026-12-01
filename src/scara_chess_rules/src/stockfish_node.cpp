#include "scara_chess_rules/chess_rules.hpp"
#include "scara_chess_rules/stockfish.hpp"
#include "scara_chess_interfaces/msg/engine_request.hpp"
#include "scara_chess_interfaces/msg/engine_result.hpp"
#include "rclcpp/rclcpp.hpp"

#include <cstdlib>
#include <memory>

namespace rules = scara_chess_rules;
using scara_chess_interfaces::msg::EngineRequest;
using scara_chess_interfaces::msg::EngineResult;

std::string stockfish_executable() {
    if (access("/usr/games/stockfish", X_OK) == 0) return "/usr/games/stockfish";
    if (const char* home = std::getenv("HOME")) {
        auto local = std::string(home) + "/.local/opt/stockfish/usr/games/stockfish";
        if (access(local.c_str(), X_OK) == 0) return local;
    }
    return "stockfish";
}

class StockfishNode : public rclcpp::Node {
public:
    StockfishNode() : Node("stockfish_node") {
        declare_parameter("engine_path", stockfish_executable());
        declare_parameter("movetime_ms", 500);
        result_ = create_publisher<EngineResult>("chess/engine/result", 10);
        request_ = create_subscription<EngineRequest>("chess/engine/request", 10,
            [this](EngineRequest::ConstSharedPtr m) { choose(*m); });
    }

private:
    void choose(const EngineRequest& request) {
        EngineResult answer;
        answer.id = request.id;
        try {
            const auto board = rules::replay(request.history);
            answer.fen = board.getFen();
            answer.outcome = rules::outcome(board);
            if (answer.outcome == rules::ongoing) {
                if (board.sideToMove() != chess::Color::BLACK)
                    throw std::invalid_argument("Stockfish was requested on White's turn");
                const auto time = get_parameter("movetime_ms").as_int();
                if (time < 1 || time > 60000) throw std::invalid_argument("movetime_ms must be 1..60000");
                rules::Stockfish engine(get_parameter("engine_path").as_string());
                std::vector<std::string> candidates;
                for (auto move : rules::game_moves(board)) candidates.push_back(chess::uci::moveToUci(move));
                const auto uci = engine.bestmove(request.history, request.elo, static_cast<int>(time), candidates);
                const auto move = rules::describe(board, rules::legal_uci(board, uci));
                answer.uci = move.uci;
                answer.fen = move.fen;
                answer.outcome = move.result;
                answer.captured_square = move.captured_square;
                answer.rook_from = move.rook_from;
                answer.rook_to = move.rook_to;
            }
        } catch (const std::exception& e) {
            answer.error = e.what();
            RCLCPP_ERROR(get_logger(), "Engine request %u: %s", request.id, e.what());
        }
        result_->publish(answer);
    }
    rclcpp::Subscription<EngineRequest>::SharedPtr request_;
    rclcpp::Publisher<EngineResult>::SharedPtr result_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<StockfishNode>());
    rclcpp::shutdown();
}
