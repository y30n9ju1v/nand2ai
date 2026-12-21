/* tetris_core.h — Pure freestanding Tetris engine for nand2ai OS & host tests */
#ifndef TETRIS_CORE_H
#define TETRIS_CORE_H

#include <stdint.h>

#define BOARD_W 10
#define BOARD_H 20
#define PIECE_COUNT 7

typedef struct {
    int8_t dx;
    int8_t dy;
} t_cell_t;

typedef struct {
    int kind;   /* 0..6: I, O, T, S, Z, J, L */
    int rot;    /* 0..3 */
    int x;      /* anchor column */
    int y;      /* anchor row */
} t_piece_t;

typedef struct {
    uint8_t board[BOARD_H][BOARD_W];  /* 0=empty, 1..7=color id */
    t_piece_t cur;
    int next_kind;
    uint32_t rng;
    uint32_t score;
    uint32_t lines;
    uint32_t level;
    int game_over;
} t_game_t;

static const t_cell_t TETRIS_SHAPES[PIECE_COUNT][4] = {
    { {-1, 0}, {0, 0}, {1, 0}, {2, 0} },  /* I */
    { { 0, 0}, {1, 0}, {0, 1}, {1, 1} },  /* O */
    { {-1, 0}, {0, 0}, {1, 0}, {0, 1} },  /* T */
    { { 0, 0}, {1, 0}, {-1, 1}, {0, 1} }, /* S */
    { {-1, 0}, {0, 0}, {0, 1}, {1, 1} },  /* Z */
    { {-1, 0}, {0, 0}, {1, 0}, {1, 1} },  /* J */
    { {-1, 0}, {0, 0}, {1, 0}, {-1, 1} }, /* L */
};

static inline uint32_t tetris_next_rand(t_game_t *g) {
    /* Minimal xorshift32 (no libc rand, no RV32M multiplication needed) */
    uint32_t x = g->rng ? g->rng : 0x12345678u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    g->rng = x;
    return x;
}

static inline int tetris_mod7(uint32_t v) {
    /* Avoid % operator if compiled strictly for bare RV32I without M extension */
    uint32_t q = v;
    while (q >= 7u) {
        if (q >= 7000u) q -= 7000u;
        else if (q >= 700u) q -= 700u;
        else if (q >= 70u) q -= 70u;
        else q -= 7u;
    }
    return (int)q;
}

static inline void tetris_cell_pos(t_piece_t p, int idx, int *ox, int *oy) {
    int lx = TETRIS_SHAPES[p.kind][idx].dx;
    int ly = TETRIS_SHAPES[p.kind][idx].dy;
    int rx = lx, ry = ly;
    if (p.kind != 1) {  /* O-piece does not rotate */
        int r = p.rot & 3;
        if (r == 1)      { rx = -ly; ry =  lx; }
        else if (r == 2) { rx = -lx; ry = -ly; }
        else if (r == 3) { rx =  ly; ry = -lx; }
    }
    *ox = p.x + rx;
    *oy = p.y + ry;
}

static inline int tetris_can_place(const t_game_t *g, t_piece_t p) {
    for (int i = 0; i < 4; i++) {
        int x = 0, y = 0;
        tetris_cell_pos(p, i, &x, &y);
        if (x < 0 || x >= BOARD_W || y < 0 || y >= BOARD_H) return 0;
        if (g->board[y][x] != 0) return 0;
    }
    return 1;
}

static inline int tetris_row_full(const uint8_t row[BOARD_W]) {
    for (int x = 0; x < BOARD_W; x++) {
        if (row[x] == 0) return 0;
    }
    return 1;
}

static inline uint32_t tetris_clear_full_lines(t_game_t *g) {
    uint32_t cleared = 0;
    int dst = BOARD_H - 1;
    for (int src = BOARD_H - 1; src >= 0; src--) {
        if (tetris_row_full(g->board[src])) {
            cleared++;
        } else {
            if (dst != src) {
                for (int x = 0; x < BOARD_W; x++) {
                    g->board[dst][x] = g->board[src][x];
                }
            }
            dst--;
        }
    }
    while (dst >= 0) {
        for (int x = 0; x < BOARD_W; x++) g->board[dst][x] = 0;
        dst--;
    }
    return cleared;
}

static inline void tetris_spawn(t_game_t *g) {
    g->cur.kind = g->next_kind;
    g->cur.rot = 0;
    g->cur.x = 4;
    g->cur.y = 0;
    g->next_kind = tetris_mod7(tetris_next_rand(g) & 0x0FFFu);
    if (!tetris_can_place(g, g->cur)) {
        g->game_over = 1;
    }
}

static inline void tetris_init(t_game_t *g, uint32_t seed) {
    for (int y = 0; y < BOARD_H; y++) {
        for (int x = 0; x < BOARD_W; x++) g->board[y][x] = 0;
    }
    g->rng = seed ? seed : 0xA5A55A5Au;
    g->score = 0;
    g->lines = 0;
    g->level = 1;
    g->game_over = 0;
    g->next_kind = tetris_mod7(tetris_next_rand(g) & 0x0FFFu);
    tetris_spawn(g);
}

static inline int tetris_try_move(t_game_t *g, int dx, int dy) {
    if (g->game_over) return 0;
    t_piece_t cand = g->cur;
    cand.x += dx;
    cand.y += dy;
    if (!tetris_can_place(g, cand)) return 0;
    g->cur = cand;
    return 1;
}

static inline int tetris_try_rotate(t_game_t *g) {
    if (g->game_over) return 0;
    t_piece_t cand = g->cur;
    cand.rot = (cand.rot + 1) & 3;
    if (!tetris_can_place(g, cand)) return 0;
    g->cur = cand;
    return 1;
}

static inline uint32_t tetris_lock_piece(t_game_t *g) {
    uint8_t color = (uint8_t)(g->cur.kind + 1);
    for (int i = 0; i < 4; i++) {
        int x = 0, y = 0;
        tetris_cell_pos(g->cur, i, &x, &y);
        if (x >= 0 && x < BOARD_W && y >= 0 && y < BOARD_H) {
            g->board[y][x] = color;
        }
    }
    uint32_t cleared = tetris_clear_full_lines(g);
    static const uint32_t SCORE_TABLE[5] = { 0, 100, 300, 500, 800 };
    if (cleared <= 4) g->score += SCORE_TABLE[cleared];
    g->lines += cleared;
    g->level = 1u + (g->lines >> 3);  /* Level up every 8 lines (no div) */
    tetris_spawn(g);
    return cleared;
}

static inline uint32_t tetris_tick_gravity(t_game_t *g) {
    if (g->game_over) return 0;
    if (tetris_try_move(g, 0, 1)) return 0;
    return tetris_lock_piece(g);
}

static inline uint32_t tetris_hard_drop(t_game_t *g) {
    if (g->game_over) return 0;
    while (tetris_try_move(g, 0, 1)) {}
    return tetris_lock_piece(g);
}

#endif
