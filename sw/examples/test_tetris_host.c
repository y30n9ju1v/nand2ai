/* test_tetris_host.c — Host unit tests for tetris_core.h invariants */
#include <assert.h>
#include <stdio.h>
#include "tetris_core.h"

static void test_init_and_bounds(void) {
    t_game_t g;
    tetris_init(&g, 42u);
    assert(!g.game_over);
    assert(tetris_can_place(&g, g.cur));

    /* Moving left past wall must fail cleanly */
    for (int i = 0; i < 20; i++) tetris_try_move(&g, -1, 0);
    assert(tetris_can_place(&g, g.cur));
    for (int i = 0; i < 4; i++) {
        int x = 0, y = 0;
        tetris_cell_pos(g.cur, i, &x, &y);
        assert(x >= 0 && x < BOARD_W && y >= 0 && y < BOARD_H);
    }

    /* Moving right past wall must fail cleanly */
    for (int i = 0; i < 20; i++) tetris_try_move(&g, 1, 0);
    assert(tetris_can_place(&g, g.cur));
}

static void test_clear_full_lines_preserves_height_and_leaves_none_full(void) {
    t_game_t g;
    tetris_init(&g, 7u);
    /* Fill bottom 2 rows completely and put 1 marker cell on row 17 */
    for (int x = 0; x < BOARD_W; x++) {
        g.board[BOARD_H - 1][x] = 1;
        g.board[BOARD_H - 2][x] = 2;
    }
    g.board[BOARD_H - 3][3] = 5;

    uint32_t cleared = tetris_clear_full_lines(&g);
    assert(cleared == 2u);
    assert(g.board[BOARD_H - 1][3] == 5);
    assert(g.board[BOARD_H - 3][3] == 0);
    for (int y = 0; y < BOARD_H; y++) {
        assert(!tetris_row_full(g.board[y]));
    }
}

static void test_rotation_and_hard_drop_score(void) {
    t_game_t g;
    tetris_init(&g, 99u);
    g.cur.kind = 2;  /* T-piece */
    g.cur.rot = 0;
    g.cur.x = 4;
    g.cur.y = 4;
    assert(tetris_try_rotate(&g));
    assert(g.cur.rot == 1);
    assert(tetris_can_place(&g, g.cur));

    /* Fill bottom row except 1 cell directly under a vertical I-piece */
    for (int x = 0; x < BOARD_W; x++) g.board[BOARD_H - 1][x] = 3;
    g.board[BOARD_H - 1][4] = 0;
    g.cur.kind = 0;  /* I-piece */
    g.cur.rot = 1;   /* vertical */
    g.cur.x = 4;
    g.cur.y = 0;
    uint32_t cleared = tetris_hard_drop(&g);
    assert(cleared == 1u);
    assert(g.score == 100u);
    assert(g.lines == 1u);
    assert(!tetris_row_full(g.board[BOARD_H - 1]));
}

static void test_game_over_when_spawn_blocked(void) {
    t_game_t g;
    tetris_init(&g, 123u);
    for (int x = 0; x < BOARD_W; x++) {
        g.board[0][x] = 4;
        g.board[1][x] = 4;
    }
    tetris_spawn(&g);
    assert(g.game_over == 1);
    assert(tetris_try_move(&g, 0, 1) == 0);
    assert(tetris_try_rotate(&g) == 0);
}

int main(void) {
    test_init_and_bounds();
    test_clear_full_lines_preserves_height_and_leaves_none_full();
    test_rotation_and_hard_drop_score();
    test_game_over_when_spawn_blocked();
    printf("ALL 4 TETRIS HOST TESTS PASSED\n");
    return 0;
}
