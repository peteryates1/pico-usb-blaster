# health.c on the build machine, with stand-ins for the hardware (stub/).
CFLAGS = -std=gnu11 -g -O1 -Wall -Wextra -Wno-unused-parameter -Istub -I../src -DWATCHDOG_MS=8000 -fsanitize=address,undefined
check: test_health same
	./test_health
test_health: test_health.c ../src/health.c ../src/health.h $(wildcard stub/*.h stub/*/*.h)
	$(CC) $(CFLAGS) -o $@ test_health.c ../src/health.c
# health.c, health.h, probe.py and test_health.c are one text in two repositories. If the
# other one is beside this one, they have to be the same.
OTHER = ../../pico-dirtyJtag
same:
	@if [ -d $(OTHER) ]; then for p in ../src/health.c:health.c ../src/health.h:health.h ../probe.py:probe.py test_health.c:test/test_health.c; do cmp $${p%:*} $(OTHER)/$${p#*:} || exit 1; done; echo "the same as in $(OTHER)"; else echo "no $(OTHER) here to compare with"; fi
clean:
	rm -f test_health
.PHONY: check clean same
