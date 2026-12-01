#pragma once

#include <cerrno>
#include <chrono>
#include <cstring>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

extern char** environ;

namespace scara_chess_rules {

// One UCI session per robot turn. The socket supplies stdin/stdout without a
// shell, handles an engine exit without SIGPIPE, and keeps stderr in the ROS log.
class Stockfish {
public:
    explicit Stockfish(const std::string& executable) {
        int sockets[2];
        if (::socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) != 0) fail(errno, "socketpair");
        posix_spawn_file_actions_t actions;
        int error = posix_spawn_file_actions_init(&actions);
        if (!error) {
            error = posix_spawn_file_actions_addclose(&actions, sockets[0]);
            if (!error) error = posix_spawn_file_actions_adddup2(&actions, sockets[1], STDIN_FILENO);
            if (!error) error = posix_spawn_file_actions_adddup2(&actions, sockets[1], STDOUT_FILENO);
            if (!error) error = posix_spawn_file_actions_addclose(&actions, sockets[1]);
            char* argv[] = {const_cast<char*>(executable.c_str()), nullptr};
            if (!error) error = posix_spawnp(&pid_, executable.c_str(), &actions, nullptr, argv, environ);
            posix_spawn_file_actions_destroy(&actions);
        }
        close(sockets[1]);
        if (error) {
            close(sockets[0]);
            fail(error, "launch " + executable);
        }
        fd_ = sockets[0];
    }
    Stockfish(const Stockfish&) = delete;
    Stockfish& operator=(const Stockfish&) = delete;

    ~Stockfish() {
        close(fd_);
        // An errored UCI session can still be searching. Always reap the child.
        kill(pid_, SIGKILL);
        while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
    }

    std::string bestmove(const std::vector<std::string>& history, int elo, int movetime_ms,
                         const std::vector<std::string>& search_moves) {
        send_line("uci");
        int minimum = -1, maximum = -1;
        bool limit_strength = false;
        auto deadline = Clock::now() + std::chrono::seconds(15);
        for (;;) {
            auto s = line(deadline);
            if (s == "uciok") break;
            if (s.find("option name UCI_LimitStrength type check") == 0) limit_strength = true;
            if (s.find("option name UCI_Elo type spin") == 0) {
                std::istringstream fields(s);
                for (std::string word; fields >> word;) {
                    if (word == "min") fields >> minimum;
                    if (word == "max") fields >> maximum;
                }
            }
        }
        if (!limit_strength || minimum < 0 || maximum < minimum)
            throw std::runtime_error("Engine lacks the Stockfish UCI Elo options");
        if (elo < minimum || elo > maximum)
            throw std::runtime_error("Engine Elo range is " + std::to_string(minimum) + "-" +
                                     std::to_string(maximum));
        send_line("setoption name UCI_LimitStrength value true");
        send_line("setoption name UCI_Elo value " + std::to_string(elo));
        send_line("ucinewgame");
        send_line("isready");
        while (line(deadline) != "readyok") {}
        std::string position = "position startpos";
        if (!history.empty()) position += " moves";
        for (const auto& move : history) position += " " + move;
        send_line(position);
        std::string go = "go movetime " + std::to_string(movetime_ms) + " searchmoves";
        for (const auto& move : search_moves) go += " " + move;
        send_line(go);
        deadline = Clock::now() + std::chrono::milliseconds(movetime_ms) + std::chrono::seconds(15);
        for (;;) {
            const std::string reply = line(deadline);
            if (reply.find("bestmove ") == 0) {
                std::istringstream words(reply.substr(9));
                std::string move;
                words >> move;
                return move;
            }
        }
    }

private:
    using Clock = std::chrono::steady_clock;
    [[noreturn]] static void fail(int error, const std::string& operation) {
        throw std::system_error(error, std::generic_category(), operation);
    }
    void send_line(std::string command) {
        command += '\n';
        size_t offset = 0;
        while (offset < command.size()) {
            const auto n = send(fd_, command.data() + offset, command.size() - offset, MSG_NOSIGNAL);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) fail(n ? errno : EPIPE, "Stockfish write");
            offset += static_cast<size_t>(n);
        }
    }
    std::string line(Clock::time_point deadline) {
        for (;;) {
            auto newline = received_.find('\n');
            if (newline != std::string::npos) {
                auto result = received_.substr(0, newline);
                received_.erase(0, newline + 1);
                if (!result.empty() && result.back() == '\r') result.pop_back();
                return result;
            }
            auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
            if (ms <= 0) throw std::runtime_error("Stockfish UCI reply timed out");
            struct pollfd pfd { fd_, POLLIN, 0 };
            int status = poll(&pfd, 1, static_cast<int>(ms));
            if (status < 0 && errno == EINTR) continue;
            if (status < 0) fail(errno, "Stockfish poll");
            if (status == 0) throw std::runtime_error("Stockfish UCI reply timed out");
            char chunk[4096];
            auto n = recv(fd_, chunk, sizeof(chunk), 0);
            if (n < 0 && errno == EINTR) continue;
            if (n < 0) fail(errno, "Stockfish read");
            if (n == 0) throw std::runtime_error("Stockfish exited before returning its move");
            received_.append(chunk, static_cast<size_t>(n));
            if (received_.size() > 65536) throw std::runtime_error("Invalid Stockfish response");
        }
    }
    int fd_ = -1;
    pid_t pid_ = -1;
    std::string received_;
};

}  // namespace scara_chess_rules
