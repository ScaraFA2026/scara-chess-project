#include "scara_chess_rules/chess_rules.hpp"
#include "scara_chess_interfaces/msg/observation.hpp"
#include "scara_chess_interfaces/msg/rules_request.hpp"
#include "scara_chess_interfaces/msg/rules_result.hpp"
#include "rclcpp/rclcpp.hpp"

#include <map>
#include <memory>

namespace rules = scara_chess_rules;
using scara_chess_interfaces::msg::Observation;
using scara_chess_interfaces::msg::RulesRequest;
using scara_chess_interfaces::msg::RulesResult;

class IllegalMoveNode : public rclcpp::Node {
public:
    IllegalMoveNode() : Node("illegal_move_node") {
        result_ = create_publisher<RulesResult>("chess/rules/result", 10);
        const auto qos = rclcpp::QoS(1).reliable().transient_local();
        before_ = create_subscription<Observation>("chess/before", qos,
            [this](Observation::ConstSharedPtr m) {
                pending_[m->id].before = m;
                process(m->id);
            });
        after_ = create_subscription<Observation>("chess/after", qos,
            [this](Observation::ConstSharedPtr m) {
                pending_[m->id].after = m;
                process(m->id);
            });
        request_ = create_subscription<RulesRequest>("chess/rules/request", 10,
            [this](RulesRequest::ConstSharedPtr m) {
                pending_[m->id].request = m;
                process(m->id);
            });
    }

private:
    struct Snapshot {
        RulesRequest::ConstSharedPtr request;
        Observation::ConstSharedPtr before;
        Observation::ConstSharedPtr after;
    };

    void process(uint32_t id) {
        auto& s = pending_.at(id);
        if (s.request && s.after && (s.request->initial || s.before)) {
            RulesResult answer;
            answer.id = id;
            answer.initial = s.request->initial;
            try {
                if (!s.after->error.empty()) throw std::runtime_error(s.after->error);
                if (!answer.initial && !s.before->error.empty()) throw std::runtime_error(s.before->error);
                auto board = rules::replay(s.request->history);
                if (answer.initial) {
                    answer.legal = s.request->history.empty() && s.request->black_proxy_queens.empty() &&
                                   s.after->placement == rules::placement(board);
                } else if (rules::outcome(board) == rules::ongoing) {
                    const auto move = rules::white_move(board, s.before->placement, s.after->placement,
                                                        s.request->black_proxy_queens);
                    if (move) {
                        answer.uci = chess::uci::moveToUci(*move);
                        board.makeMove<true>(*move);
                        answer.legal = true;
                    }
                }
                answer.fen = board.getFen();
                answer.outcome = rules::outcome(board);
            } catch (const std::exception& e) {
                answer.error = e.what();
                RCLCPP_ERROR(get_logger(), "Rules request %u: %s", id, e.what());
            }
            result_->publish(answer);
            pending_.erase(id);
        }
        // The orchestrator issues one check at a time. Bound unmatched samples
        // left behind by a stopped publisher, also allowing future requests.
        while (pending_.size() > 16) pending_.erase(pending_.begin());
    }

    std::map<uint32_t, Snapshot> pending_;
    rclcpp::Subscription<Observation>::SharedPtr before_, after_;
    rclcpp::Subscription<RulesRequest>::SharedPtr request_;
    rclcpp::Publisher<RulesResult>::SharedPtr result_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<IllegalMoveNode>());
    rclcpp::shutdown();
}
