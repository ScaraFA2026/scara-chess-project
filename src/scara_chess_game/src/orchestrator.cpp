#include "scara_chess_game/motion_plan.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <scara_chess_interfaces/msg/engine_request.hpp>
#include <scara_chess_interfaces/msg/engine_result.hpp>
#include <scara_chess_interfaces/msg/observation.hpp>
#include <scara_chess_interfaces/msg/review_request.hpp>
#include <scara_chess_interfaces/msg/pcb_message.hpp>
#include <scara_chess_interfaces/msg/rules_request.hpp>
#include <scara_chess_interfaces/msg/rules_result.hpp>
#include <scara_chess_interfaces/msg/vision_request.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <deque>
#include <functional>
#include <optional>
#include <random>

using namespace std::chrono_literals;
namespace msg = scara_chess_interfaces::msg;
namespace {
enum Command : uint8_t { Connect=1, BoardLocked, UserTurn, Illegal, BadSetup, Move, GameOver, Fault, Metrics, NewGame };
enum Event : uint8_t { Setup=1, EndTurn, Done, DeviceFault, NewGameButton };
enum class Phase { Starting, Locking, WaitForBoard, SetupButton, SetupCapture, SetupCheck, WhiteButton,
                   WhiteCapture, WhiteCheck, Thinking, Motion, Verify, VerifyButton, Finished, Stopped };
uint16_t u16(const std::vector<uint8_t> &v) {
  return static_cast<uint16_t>(v.at(0) | (v.at(1) << 8));
}
std::string placement(const std::string &fen) { return fen.substr(0,fen.find(' ')); }
}

class Orchestrator : public rclcpp::Node {
  template<class T> using Pub = typename rclcpp::Publisher<T>::SharedPtr;
  using Pcb = msg::PcbMessage;
  Phase phase_ = Phase::Starting;
  bool board_locked_ = false;
  Pub<Pcb> command_;
  Pub<msg::VisionRequest> vision_;
  Pub<msg::Observation> before_, after_;
  Pub<msg::ReviewRequest> review_;
  Pub<msg::RulesRequest> rules_;
  Pub<msg::EngineRequest> engine_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr startup_;
  std::chrono::steady_clock::time_point next_lock_attempt_;
  std::unique_ptr<scara::Calibration> calibration_;
  std::string calibration_error_;
  uint32_t request_id_ = 0;
  uint16_t sequence_ = static_cast<uint16_t>(std::random_device{}());
  uint16_t elo_ = 1500, move_sequence_ = 0;
  std::optional<Pcb> pending_;
  std::function<void()> on_accept_;
  std::deque<Pcb> early_;
  std::vector<std::string> history_;
  std::string fen_, baseline_, physical_;
  std::array<uint8_t,10> captures_{};
  msg::EngineResult black_;
  scara::Inventory inventory_;
  scara::Plan plan_;
  size_t batch_start_ = 0;

  template<class T, class F> void listen(const std::string &topic, F callback) {
    subs_.push_back(create_subscription<T>(topic,10,
      [this,callback](typename T::ConstSharedPtr value) {
        try { (this->*callback)(*value); }
        catch (const std::exception &error) { stop(9,error.what()); }
      }));
  }
  void send(uint8_t opcode, std::vector<uint8_t> data, std::function<void()> accepted={}) {
    if (pending_) throw std::logic_error("overlapping PCB commands");
    Pcb m;
    m.seq=++sequence_; m.opcode=opcode; m.data=std::move(data);
    pending_=m; on_accept_=std::move(accepted); command_->publish(m);
    if (opcode==Move) move_sequence_=m.seq;
  }
  void stop(uint8_t code, const std::string &reason, bool notify=true) {
    RCLCPP_ERROR(get_logger(),"Game stopped (%u): %s",code,reason.c_str());
    phase_=Phase::Stopped;
    pending_.reset(); on_accept_={}; early_.clear();
    if (notify) send(Fault,{code});
  }
  void ack(const Pcb &a) {
    if (!pending_ || a.seq!=pending_->seq || a.opcode!=pending_->opcode || a.data.size()!=1) return;
    const uint8_t op=a.opcode, status=a.data[0];
    auto accept=std::move(on_accept_);
    pending_.reset();
    if (status!=0) {
      if (op==Connect && status==255) {
        RCLCPP_WARN(get_logger(),"No PCB handshake ACK; waiting for connection");
        early_.clear(); return;
      }
      stop(status==255?2:9,"PCB command "+std::to_string(op)+" ACK status "+std::to_string(status),op!=Fault);
      return;
    }
    if (accept) accept();
    while (!pending_ && !early_.empty()) {
      auto e=early_.front(); early_.pop_front(); event(e);
    }
  }
  void capture(Phase p) {
    phase_=p;
    msg::VisionRequest req;
    req.id=++request_id_; req.lock=p==Phase::Locking;
    vision_->publish(req);
  }
  void event(const Pcb &e) {
    if (e.opcode==DeviceFault && e.data.size()==1) {
      stop(e.data[0],"fault reported by STM32",false); return;
    }
    if (e.opcode==NewGameButton && e.data.empty() && board_locked_) {
      // The idle PCB gated motion when the encoder was pressed. Ignore results
      // and acknowledgments still in flight from the previous game.
      ++request_id_;
      pending_.reset(); on_accept_={}; early_.clear();
      history_.clear(); fen_.clear(); baseline_.clear(); physical_.clear();
      captures_={}; inventory_={}; plan_={}; black_=msg::EngineResult();
      move_sequence_=0; batch_start_=0;
      phase_=Phase::SetupButton;
      send(NewGame,{});
      return;
    }
    if (phase_==Phase::Stopped || phase_==Phase::Finished) return;
    // Events and command ACKs use separate ROS topics and may arrive out of order.
    if (pending_) {
      if (early_.size()<8) early_.push_back(e);
      return;
    }
    if (e.opcode==Setup && e.data.size()==2 && phase_==Phase::SetupButton) {
      elo_=u16(e.data); capture(Phase::SetupCapture);
    } else if (e.opcode==EndTurn && e.data.empty() && phase_==Phase::WhiteButton) {
      capture(Phase::WhiteCapture);
    } else if (e.opcode==EndTurn && e.data.empty() && phase_==Phase::VerifyButton) {
      capture(Phase::Verify);
    } else if (e.opcode==Done && e.data.size()==2 && phase_==Phase::Motion && u16(e.data)==move_sequence_) {
      batch_start_+=2;
      if (batch_start_<plan_.transfers.size()) command_batch();
      else capture(Phase::Verify);
    }
  }
  void request_review(uint32_t id, const std::string &reason, const std::string &expected) {
    msg::ReviewRequest request;
    request.id=id; request.reason=reason; request.expected_placement=expected;
    review_->publish(request);
  }
  void observation(const msg::Observation &o) {
    if (o.id!=request_id_) return;
    if (phase_!=Phase::Locking && phase_!=Phase::SetupCapture &&
        phase_!=Phase::WhiteCapture && phase_!=Phase::Verify) return;
    if (phase_==Phase::Locking && o.retryable_lock) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for board: %s", o.error.c_str());
      phase_=Phase::WaitForBoard;
      next_lock_attempt_=std::chrono::steady_clock::now()+1s;
      return;
    }
    if (!o.error.empty()) { stop(6,o.error); return; }
    if (phase_==Phase::Locking) {
      board_locked_=true;
      phase_=Phase::SetupButton; send(BoardLocked,{}); return;
    }
    physical_=placement(o.placement);
    if (phase_==Phase::Verify) {
      const auto expected=scara::physical_placement(black_.fen,plan_.after.proxy_queens);
      if (physical_!=expected) {
        request_review(o.id,"position_mismatch",expected);
        RCLCPP_WARN(get_logger(),"Position mismatch after %s. Expected %s, saw %s. Press Button 1 to recheck.",
                    black_.uci.c_str(),expected.c_str(),physical_.c_str());
        phase_=Phase::VerifyButton;
        send(Fault,{10});
        return;
      }
      inventory_=plan_.after;
      count_captures(fen_,black_.fen,true);
      history_.push_back(black_.uci); fen_=black_.fen; baseline_=physical_;
      publish_position(black_.outcome); return;
    }
    const bool initial=phase_==Phase::SetupCapture;
    phase_=initial?Phase::SetupCheck:Phase::WhiteCheck;
    if (!initial) {
      msg::Observation b; b.id=o.id; b.placement=baseline_; before_->publish(b);
    }
    after_->publish(o);
    msg::RulesRequest r; r.id=o.id; r.initial=initial; r.history=history_;
    r.black_proxy_queens.assign(inventory_.proxy_queens.begin(),inventory_.proxy_queens.end());
    rules_->publish(r);
  }
  void count_captures(const std::string &old_fen, const std::string &new_fen, bool by_black) {
    auto old_board=scara::board_from_fen(old_fen), new_board=scara::board_from_fen(new_fen);
    const std::string pieces=by_black?"PNBRQ":"pnbrq";
    for (size_t i=0; i<pieces.size(); ++i) {
      auto matches=[&](const auto &p){return p.second==pieces[i];};
      auto lost=std::count_if(old_board.begin(),old_board.end(),matches)-
                std::count_if(new_board.begin(),new_board.end(),matches);
      captures_[i+(by_black?0:5)]+=static_cast<uint8_t>(std::max<decltype(lost)>(0,lost));
    }
  }
  std::vector<uint8_t> metrics() const {
    std::vector<uint8_t> data(captures_.begin(),captures_.end());
    auto fullmove=history_.size()/2+1;
    data.push_back(static_cast<uint8_t>(fullmove)); data.push_back(static_cast<uint8_t>(fullmove>>8));
    if (!inventory_.proxy_queens.empty()) {
      std::array<uint8_t,8> ranks{};
      for (const auto &square : inventory_.proxy_queens)
        ranks.at(square[1]-'1') |= static_cast<uint8_t>(1U << (square[0]-'a'));
      data.insert(data.end(),ranks.begin(),ranks.end());
    }
    return data;
  }
  void finish(uint8_t outcome) { phase_=Phase::Finished; send(GameOver,{outcome}); }
  void publish_position(uint8_t outcome) {
    send(Metrics,metrics(),[this,outcome](){
      if (outcome) finish(outcome);
      else { phase_=Phase::WhiteButton; send(UserTurn,{}); }
    });
  }
  void rules_result(const msg::RulesResult &r) {
    bool initial=phase_==Phase::SetupCheck;
    if ((!initial && phase_!=Phase::WhiteCheck) || r.id!=request_id_ || r.initial!=initial) return;
    if (!r.error.empty()) { stop(9,r.error); return; }
    if (!r.legal) {
      request_review(r.id,initial ? "incorrect_setup" : "unmatched_white_move",
                     initial ? "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR" : "");
      RCLCPP_INFO(get_logger(), "%s", initial ? "Incorrect starting setup" : "No legal White move matches the board");
      phase_=initial?Phase::SetupButton:Phase::WhiteButton;
      send(initial?BadSetup:Illegal,{}); return;
    }
    // Only White's destination can capture a Black queen. Commit its removal
    // after the accepted logical position also matches the raw camera board.
    auto remaining=inventory_.proxy_queens;
    if (!initial) remaining.erase(r.uci.substr(2,2));
    if (scara::physical_placement(r.fen,remaining)!=physical_) {
      stop(9,"rules and observation disagree"); return;
    }
    inventory_.proxy_queens=std::move(remaining);
    if (initial) {
      fen_=r.fen; baseline_=physical_; publish_position(r.outcome); return;
    }
    count_captures(fen_,r.fen,false); history_.push_back(r.uci); fen_=r.fen;
    if (r.outcome) { publish_position(r.outcome); return; }
    phase_=Phase::Thinking;
    send(Metrics,metrics(),[this](){
      msg::EngineRequest req; req.id=++request_id_; req.elo=elo_; req.history=history_; engine_->publish(req);
    });
  }
  void command_batch() {
    phase_=Phase::Motion;
    send(Move,scara::encode_batch(plan_.transfers,batch_start_));
  }
  void engine_result(const msg::EngineResult &e) {
    if (phase_!=Phase::Thinking || pending_ || e.id!=request_id_) return;
    if (!e.error.empty()) { stop(7,e.error); return; }
    if (e.uci.empty()) {
      if (e.outcome) finish(e.outcome); else stop(7,"engine returned no move");
      return;
    }
    try { plan_=calibration_->plan(scara::board_from_fen(fen_),e.uci,e.captured_square,e.rook_from,e.rook_to,inventory_); }
    catch (const std::exception &err) { stop(8,err.what()); return; }
    black_=e; batch_start_=0; command_batch();
  }
public:
  Orchestrator() : Node("orchestrator_node") {
    const auto default_file=ament_index_cpp::get_package_share_directory("scara_chess_game")+"/config/arm.yaml";
    const auto path=declare_parameter<std::string>("arm_config",default_file);
    try { calibration_=std::make_unique<scara::Calibration>(YAML::LoadFile(path)); }
    catch (const std::exception &e) { calibration_error_=e.what(); }
    command_=create_publisher<Pcb>("chess/pcb/command",10);
    vision_=create_publisher<msg::VisionRequest>("chess/vision/request",10);
    review_=create_publisher<msg::ReviewRequest>("chess/vision/review",10);
    const auto latched=rclcpp::QoS(1).reliable().transient_local();
    before_=create_publisher<msg::Observation>("chess/before",latched);
    after_=create_publisher<msg::Observation>("chess/after",latched);
    rules_=create_publisher<msg::RulesRequest>("chess/rules/request",10);
    engine_=create_publisher<msg::EngineRequest>("chess/engine/request",10);
    listen<Pcb>("chess/pcb/event",&Orchestrator::event);
    listen<Pcb>("chess/pcb/ack",&Orchestrator::ack);
    listen<msg::Observation>("chess/vision/result",&Orchestrator::observation);
    listen<msg::RulesResult>("chess/rules/result",&Orchestrator::rules_result);
    listen<msg::EngineResult>("chess/engine/result",&Orchestrator::engine_result);
    startup_=create_wall_timer(500ms,[this](){
      if (phase_==Phase::WaitForBoard && std::chrono::steady_clock::now()>=next_lock_attempt_) {
        capture(Phase::Locking);
        return;
      }
      if (phase_!=Phase::Starting || pending_) return;
      if (!command_->get_subscription_count() || !vision_->get_subscription_count() ||
          !engine_->get_subscription_count() || !rules_->get_subscription_count() ||
          !before_->get_subscription_count() || !after_->get_subscription_count()) return;
      for (const auto &s:subs_) if (!s->get_publisher_count()) return;
      send(Connect,{},[this](){
        if (!calibration_) stop(8,calibration_error_);
        else capture(Phase::Locking);
      });
    });
  }
};
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<Orchestrator>());
  rclcpp::shutdown();
}
