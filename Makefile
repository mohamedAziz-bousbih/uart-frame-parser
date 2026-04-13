CC     = gcc
CFLAGS = -Wall -Wextra -pedantic -std=c99 -I include

SRC    = src/uart_frame.c
TEST   = test/test_uart_frame.c

.PHONY: all test clean

all: test

test: $(SRC) $(TEST)
	$(CC) $(CFLAGS) $(SRC) $(TEST) -o test_uart
	./test_uart

clean:
	rm -f test_uart test_uart.exe
