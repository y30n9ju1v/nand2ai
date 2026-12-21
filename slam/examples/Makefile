CC     ?= cc
CFLAGS ?= -std=c99 -O2 -Wall -Wextra -Werror

.PHONY: test-host test-py clean

test-host:
	$(CC) $(CFLAGS) test_slam_host.c -o /tmp/test_slam_host
	/tmp/test_slam_host
	rm -f /tmp/test_slam_host

test-py:
	python3 -m unittest discover -s . -p "test_*.py" -v

clean:
	rm -f /tmp/test_slam_host test_slam_host
