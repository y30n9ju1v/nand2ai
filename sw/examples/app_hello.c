/* app_hello.c — Minimal U-mode console greeting & keyboard echo app */
#include "libn2ai.h"

static uint32_t str_len(const char *s) {
    uint32_t n = 0;
    while (s[n] != '\0') n++;
    return n;
}

static void puts_os(const char *s) {
    sys_write(s, str_len(s));
}

int main(void) {
    sys_clear();
    puts_os("Hello, nand2ai OS!\n");
    puts_os("Type any key (q to quit): ");

    for (;;) {
        int32_t ch = sys_getc();
        if (ch < 0) continue;
        char c = (char)ch;
        if (c == 'q') break;
        sys_write(&c, 1);
    }

    puts_os("\nBye.\n");
    return 0;
}
