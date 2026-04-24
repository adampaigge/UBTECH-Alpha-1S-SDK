# Contributing to alpha1s-ros

Thanks for considering a contribution. This project exists because UBTECH won't
publish an open API, so everything here is community reverse-engineering.

## What we need most

1. **Measured link dimensions** — if you have callipers and an Alpha 1S, measuring
   actual limb segment lengths would massively improve the URDF and sim-to-real
   transfer. See `ros2_ws/src/alpha1s_ros2/urdf/alpha1s.urdf`.

2. **Servo axis verification** — the mapping of servo IDs to joint axes is our best
   guess from the manual. Testing on real hardware and correcting any swapped axes
   is extremely valuable.

3. **Protocol edge cases** — the PDF spec is sparse. If you discover undocumented
   commands, timing constraints, or firmware version differences, please open an issue.

4. **Isaac Lab tuning** — PD gains, reward shaping, domain randomisation params.

5. **3D meshes** — replacing the box primitives in the URDF with actual mesh files
   (STL/DAE) would make RViz and sim much more useful.

## Development setup

```bash
# Option A: Docker
docker build -t alpha1s-dev .
docker run -it --net=host --privileged alpha1s-dev

# Option B: Local
sudo apt install libbluetooth-dev
pip install -e ".[all]"
pip install pytest ruff

# Run tests
pytest tests/ -v

# Lint
ruff check alpha1s_sdk/ tests/
```

## Pull request checklist

- [ ] `pytest tests/ -v` passes (43 tests)
- [ ] `ruff check` clean
- [ ] If you changed protocol.py, did you verify against the PDF spec?
- [ ] If you changed the URDF, does `check_urdf alpha1s.urdf` pass?
- [ ] If you added a new command, add a test in `tests/test_protocol.py`

## Protocol resources

- [Alpha1 BT Protocol PDF](https://github.com/alpha-hacks/alpha-bluetooth/blob/develop/Alpha1%20Series%20Bluetooth%20communication%20protocol565212.pdf)
- [alpha-hacks/alpha-bluetooth](https://github.com/alpha-hacks/alpha-bluetooth)
- [Super169/RobotControl](https://github.com/Super169/RobotControl) — ESP8266 implementation
- [Synthiam Alpha 1 BT plugin](https://synthiam.com/Support/Skills/Movement-Panels/UBTech-Alpha-1-Bluetooth?id=19020) — another implementation with notes on version differences
- [Hackaday: Cracking comms for cheap Chinese servos](https://hackaday.io/project/177800) — UBT-12HC servo protocol analysis

## Code of conduct

Be decent. This is a small project. We're all here because we think cheap humanoid
robots should be hackable.
