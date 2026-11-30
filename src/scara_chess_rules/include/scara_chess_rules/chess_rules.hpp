#pragma once

#include "chess.hpp"

#include <optional>
#include <vector>
#include <stdexcept>
#include <string>

namespace scara_chess_rules {

inline std::string placement(const chess::Board& board) {
    const std::string fen = board.getFen();
    return fen.substr(0, fen.find(' '));
}

// History always starts from the orthodox initial position. Never infer castling,
// en passant, move counters, or the side to play from a camera observation.
inline chess::Move legal_uci(const chess::Board& board, const std::string& uci) {
    chess::Movelist moves;
    chess::movegen::legalmoves(moves, board);
    for (auto move : moves) {
        if (chess::uci::moveToUci(move) == uci) return move;
    }
    throw std::invalid_argument("Illegal UCI move: " + uci);
}

inline chess::Board replay(const std::vector<std::string>& history) {
    chess::Board board;
    for (const auto& uci : history) board.makeMove<true>(legal_uci(board, uci));
    return board;
}

// Return a move only when an entire camera observation matches one legal
// successor. Wrong-piece moves, unchanged boards, and partial compound moves
// cannot be accepted just because two particular squares changed.
inline std::optional<chess::Move> white_move(const chess::Board& board,
                                            const std::string& before,
                                            const std::string& after) {
    if (board.sideToMove() != chess::Color::WHITE || before != placement(board)) return {};
    chess::Board candidate = board;
    chess::Movelist moves;
    chess::movegen::legalmoves(moves, board);
    for (auto move : moves) {
        candidate.makeMove<true>(move);
        if (placement(candidate) == after) return move;
        candidate.unmakeMove(move);
    }
    return {};
}

enum Outcome : uint8_t { ongoing, white_win, black_win, draw };

// Underpromotion can leave three or more bishops on the same square color.
// The upstream material check covers positions with at most four pieces.
inline bool insufficient_material(const chess::Board& board) {
    if (board.isInsufficientMaterial()) return true;
    auto bishops = board.pieces(chess::PieceType::BISHOP);
    if (bishops.count() < 3 || board.occ() != (board.pieces(chess::PieceType::KING) | bishops))
        return false;
    const chess::Square first = bishops.pop();
    while (bishops) {
        if (!chess::Square::same_color(first, bishops.pop())) return false;
    }
    return true;
}

inline Outcome outcome(const chess::Board& board) {
    if (!chess::movegen::anylegalmoves(board)) {
        if (!board.inCheck()) return draw;
        return board.sideToMove() == chess::Color::WHITE ? black_win : white_win;
    }
    if (insufficient_material(board) || board.isRepetition(4) || board.halfMoveClock() >= 150)
        return draw;
    return ongoing;
}

struct MoveDetails {
    std::string uci;
    std::string captured_square;
    std::string rook_from;
    std::string rook_to;
    std::string fen;
    Outcome result = ongoing;
};

inline MoveDetails describe(chess::Board board, chess::Move move) {
    MoveDetails d;
    d.uci = chess::uci::moveToUci(move);
    if (board.isCapture(move)) {
        const auto captured = move.typeOf() == chess::Move::ENPASSANT
                              ? chess::Square(move.to().file(), move.from().rank()) : move.to();
        d.captured_square = std::string(captured);
    }
    if (move.typeOf() == chess::Move::CASTLING) {
        d.rook_from = std::string(move.to()); // chess-library encodes castle as king-to-rook.
        d.rook_to = std::string(1, d.uci[2] == 'g' ? 'f' : 'd') + d.uci[3];
    }
    board.makeMove<true>(move);
    d.fen = board.getFen();
    d.result = outcome(board);
    return d;
}

}  // namespace scara_chess_rules
