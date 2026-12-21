CC     ?= cc
CFLAGS ?= -std=c99 -O2 -Wall -Wextra -Werror

.PHONY: test-host clean

test-host: test_rover_host
	./test_rover_host

test_rover_host: test_rover_host.c rover_control.h
	$(CC) $(CFLAGS) test_rover_host.c -o test_rover_host

clean:
	rm -f test_rover_host
