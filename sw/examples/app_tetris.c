/* app_tetris.c — Double-buffered HDMI Tetris on nand2ai OS (160x90 viewport) */
#include "libn2ai.h"
#include "tetris_core.h"

#define FB_W      160
#define VIEW_H     90   /* 1280x720 with scaleShift=3 (8x8 repeat) */
#define CELL_PX     4   /* 10*4=40w, 20*4=80h inside 160x90 */
#define BOARD_X    24
#define BOARD_Y     5

static const uint32_t PIECE_COLORS[8] = {
    0x00101820u,  /* 0: empty */
    0x0006B6D4u,  /* 1: I (cyan) */
    0x00EAB308u,  /* 2: O (yellow) */
    0x008B5CF6u,  /* 3: T (purple) */
    0x0010B981u,  /* 4: S (green) */
    0x00EF4444u,  /* 5: Z (red) */
    0x003B82F6u,  /* 6: J (blue) */
    0x00F97316u,  /* 7: L (orange) */
};

static void fill_rect(uint32_t *fb, int x0, int y0, int w, int h, uint32_t rgb) {
    for (int y = y0; y < y0 + h; y++) {
        if (y < 0 || y >= VIEW_H) continue;
        for (int x = x0; x < x0 + w; x++) {
            if (x < 0 || x >= FB_W) continue;
            fb[y * FB_W + x] = rgb;
        }
    }
}

static void render_frame(uint32_t *fb, const t_game_t *g) {
    fill_rect(fb, 0, 0, FB_W, VIEW_H, 0x000B1120u);
    fill_rect(fb, BOARD_X - 1, BOARD_Y - 1,
              BOARD_W * CELL_PX + 2, BOARD_H * CELL_PX + 2, 0x00475569u);

    for (int y = 0; y < BOARD_H; y++) {
        for (int x = 0; x < BOARD_W; x++) {
            uint8_t id = g->board[y][x];
            fill_rect(fb, BOARD_X + x * CELL_PX, BOARD_Y + y * CELL_PX,
                      CELL_PX, CELL_PX, PIECE_COLORS[id & 7]);
        }
    }

    if (!g->game_over) {
        uint32_t color = PIECE_COLORS[(g->cur.kind + 1) & 7];
        for (int i = 0; i < 4; i++) {
            int cx = 0, cy = 0;
            tetris_cell_pos(g->cur, i, &cx, &cy);
            if (cx >= 0 && cx < BOARD_W && cy >= 0 && cy < BOARD_H) {
                fill_rect(fb, BOARD_X + cx * CELL_PX, BOARD_Y + cy * CELL_PX,
                          CELL_PX, CELL_PX, color);
            }
        }
    }

    /* NEXT piece preview box at right sidebar (x = 84, y = 16) */
    fill_rect(fb, 80, 12, 24, 18, 0x001E293Bu);
    t_piece_t preview = { .kind = g->next_kind, .rot = 0, .x = 2, .y = 1 };
    uint32_t nc = PIECE_COLORS[(g->next_kind + 1) & 7];
    for (int i = 0; i < 4; i++) {
        int px = 0, py = 0;
        tetris_cell_pos(preview, i, &px, &py);
        fill_rect(fb, 82 + px * CELL_PX, 16 + py * CELL_PX, CELL_PX, CELL_PX, nc);
    }
}

int main(void) {
    t_game_t game;
    tetris_init(&game, 0x20261221u);

    uint32_t back_addr = sys_vsync_swap();
    uint32_t tick = 0;
    uint32_t drop_period = 20;

    for (;;) {
        int32_t ch = sys_getc();
        if (ch >= 0) {
            if (ch == 'q') break;
            else if (ch == 'a' || ch == 'h') tetris_try_move(&game, -1, 0);
            else if (ch == 'd' || ch == 'l') tetris_try_move(&game,  1, 0);
            else if (ch == 's' || ch == 'j') tetris_try_move(&game,  0, 1);
            else if (ch == 'w' || ch == 'k') tetris_try_rotate(&game);
            else if (ch == ' ')              tetris_hard_drop(&game);
            else if (ch == 'r' && game.game_over) tetris_init(&game, tick ^ 0x5A5Au);
        }

        tick++;
        drop_period = (game.level < 16u) ? (22u - game.level) : 6u;
        if (tick >= drop_period) {
            tick = 0;
            tetris_tick_gravity(&game);
        }

        render_frame((uint32_t *)(uintptr_t)back_addr, &game);
        back_addr = sys_vsync_swap();   /* Atomic swap only at vsync blank */
    }
    return 0;
}
