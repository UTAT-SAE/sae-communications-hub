# pc_test: test the mission manager on a laptop

These files are **not** built by PlatformIO. They let you run `src/mission_manager.c` on a laptop:

| File | What it's for |
|---|---|
| `test_manager.c` + `transport_sim.c` + `sim.h` | Tests against a fake PX4 (no drone, no SITL). Runs in under a second. |
| `main_manager_pc.c` + `transport_udp.c` | Runs the real logic against PX4 SITL over UDP port 14540 (Linux / WSL). |

## Setup (once)
Clone the MAVLink C library into this folder (it's gitignored):
```bash
cd pc_test
git clone https://github.com/mavlink/c_library_v2
```

## Run the tests
```bash
make test
```
Scenarios checked:
- Normal mission: arms only after the 30 s delay, arms exactly twice, lands 10 m ahead of the nose, then back at the start
- Lost `MISSION_COUNT`: the upload retries and still works
- Crash right after takeoff: never arms again
- Flight 1 lands 3 m out (didn't finish the first half): never arms for flight 2
- No GPS fix: never arms

## Run against PX4 SITL
```bash
make sitl
./mission_manager_sitl
```
