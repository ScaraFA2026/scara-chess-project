#include "scara_chess_rules/chess_rules.hpp"
#include "scara_chess_rules/stockfish.hpp"

#include <iostream>

namespace rules = scara_chess_rules;

void check(bool condition, const char* failure) {
    if (!condition) throw std::runtime_error(failure);
}

void recognize(const char* fen, const std::string& uci) {
    const chess::Board board(fen);
    auto after = board;
    after.makeMove<true>(rules::legal_uci(board, uci));
    const auto result = rules::white_move(board, rules::placement(board), rules::placement(after));
    check(result && chess::uci::moveToUci(*result) == uci, "Failed to match legal observed move");
}

int main(int argc, char** argv) {
    try {
        recognize(chess::constants::STARTPOS, "e2e4");
        recognize("4k3/8/8/8/3p4/2P5/8/4K3 w - - 0 1", "c3d4");
        recognize("4k3/8/8/3pP3/8/8/8/4K3 w - d6 0 2", "e5d6");
        recognize("4k3/8/8/8/8/8/8/R3K2R w KQ - 0 1", "e1c1");
        for (char piece : std::string("qrbn"))
            recognize("1r2k3/P7/8/8/8/8/8/4K3 w - - 0 1", std::string("a7b8") + piece);

        const chess::Board start;
        const auto before = rules::placement(start);
        check(!rules::white_move(start, before, before), "Unchanged board accepted");
        check(!rules::white_move(start, before, "rnbqkbnr/ppppPppp/8/8/8/8/PPPP1PPP/RNBQKBNR"),
              "Illegal five-square pawn move accepted");
        auto next = rules::replay({"e2e4"});
        check(!rules::white_move(start, "bad baseline", rules::placement(next)), "Stale baseline accepted");
        check(!rules::white_move(next, rules::placement(next), before), "White may not move on Black's turn");
        const chess::Board pinned("k3r3/8/8/8/8/8/4R3/4K3 w - - 0 1");
        check(!rules::white_move(pinned, rules::placement(pinned), "k3r3/8/8/8/8/8/3R4/4K3"),
              "Pinned rook exposing king accepted");
        const chess::Board black_ep("4k3/8/8/8/3Pp3/8/8/4K3 b - d3 0 2");
        auto ep = rules::describe(black_ep, rules::legal_uci(black_ep, "e4d3"));
        check(ep.captured_square == "d4", "En passant removed from wrong square");
        const chess::Board castle("r3k2r/8/8/8/8/8/8/4K3 b kq - 0 1");
        auto king = rules::describe(castle, rules::legal_uci(castle, "e8g8"));
        check(king.rook_from == "h8" && king.rook_to == "f8" && king.captured_square.empty(),
              "King-side castling transfer incorrect");
        auto queen = rules::describe(castle, rules::legal_uci(castle, "e8c8"));
        check(queen.rook_from == "a8" && queen.rook_to == "d8", "Queen-side castling transfer incorrect");
        check(rules::outcome(rules::replay({"f2f3","e7e5","g2g4","d8h4"})) == rules::black_win,
              "Black mating move unrecognized");
        check(rules::outcome(chess::Board("7k/5Q2/6K1/8/8/8/8/8 b - - 0 1")) == rules::draw,
              "Stalemate unrecognized");
        check(rules::outcome(chess::Board("7k/8/8/8/8/4B3/3B4/K1B5 w - - 0 1")) == rules::draw,
              "Three same-color bishops should draw");
        check(rules::outcome(chess::Board("7k/8/8/8/8/4b3/3B4/K1B5 w - - 0 1")) == rules::draw,
              "Same-color bishops belonging to different players should draw");
        check(rules::outcome(chess::Board("7k/8/8/8/8/5B2/3B4/K1B5 w - - 0 1")) == rules::ongoing,
              "Bishops on both colors can mate");
        check(rules::outcome(chess::Board("7k/8/8/8/p7/4b3/3B4/K1B5 w - - 0 1")) == rules::ongoing,
              "An additional pawn allows the game to continue");
        std::vector<std::string> history;
        for (int i=0; i<4; ++i) {
            history.insert(history.end(), {"g1f3","g8f6","f3g1","f6g8"});
            check(rules::outcome(rules::replay(history)) == (i < 3 ? rules::ongoing : rules::draw),
                  "Incorrect automatic fivefold repetition");
        }
        if (argc == 2) {
            rules::Stockfish engine(argv[1]);
            const auto uci = engine.bestmove({"e2e4"}, 1550, 120);
            rules::legal_uci(next, uci);
            std::cout << "Stockfish played " << uci << " after e2e4\n";
        }
        std::cout << "Chess rules checks passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
