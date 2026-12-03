CC      = gcc
MAVLINK ?= c_library_v2
CFLAGS  = -Wall -Wextra -O2 -I ../include -I $(MAVLINK) -Wno-address-of-packed-member
LDLIBS  = -lm

# Tests against a fake PX4 (no SITL needed)
test_manager: test_manager.c ../src/mission_manager.c transport_sim.c
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

test: test_manager
	./test_manager

# Real logic against PX4 SITL over UDP 14540 (Linux / WSL)
mission_manager_sitl: main_manager_pc.c ../src/mission_manager.c transport_udp.c
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

sitl: mission_manager_sitl

clean:
	rm -f test_manager mission_manager_sitl

.PHONY: test sitl clean
