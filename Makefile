# Builds the three simulators and the dose-response variants (failure probability Q fixed at compile time).
CC ?= gcc
CFLAGS ?= -O3 -march=native -Wno-misleading-indentation
Q_VALUES = 0.1 0.2 0.4 0.8

all: bin/road2 bin/road3 bin/merge bin/ring $(foreach q,$(Q_VALUES),bin/ring_q$(q) bin/merge_q$(q))

bin:
	mkdir -p bin
bin/road2: src/road2.c | bin
	$(CC) $(CFLAGS) -o $@ $< -lm
bin/road3: src/road3.c | bin
	$(CC) $(CFLAGS) -D_GNU_SOURCE -o $@ $< -lm
bin/merge: src/merge.c | bin
	$(CC) $(CFLAGS) -o $@ $< -lm
bin/ring: src/ring.c | bin
	$(CC) $(CFLAGS) -o $@ $< -lm
bin/ring_q%: src/ring.c | bin
	$(CC) $(CFLAGS) -DQ=$* -o $@ $< -lm
bin/merge_q%: src/merge.c | bin
	$(CC) $(CFLAGS) -DQ=$* -o $@ $< -lm

clean:
	rm -rf bin
.PHONY: all clean
