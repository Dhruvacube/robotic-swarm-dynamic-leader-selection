# Trust-Aware Dynamic Coordinator Selection & Formation Control for Robotic Swarms

An aerospace- and field-robotics research framework implementing **Trust-Aware Link-Adaptive (TALA) Dynamic Leader Selection** and **3-D UAV / 2-D UGV Master-Slave Formation Control** over lossy, time-varying wireless graphs $\mathcal{G}(t) = (\mathcal{V}, \mathcal{E}(t))$.

This repository contains both the preliminary **IEEE SPACE 2026** conference artefacts and the substantially extended **IEEE Transactions on Aerospace and Electronic Systems (T-AES)** journal implementation, analytical proofs, Monte Carlo benchmark suite, and dual-transport **ESP32 (ESP-NOW + nRF24L01+)** embedded firmware.

---

## Key Capabilities & Upgrades

| Capability | Original Baseline | SPACE 2026 Conference | **T-AES Extended Framework (Current)** |
|---|:---:|:---:|:---:|
| **Spatial Kinematics** | Static Simulink | 2-D Random Walk | **3-D UAV & 2-D UGV Closed-Loop V-Echelon Formation + Obstacle Avoidance** |
| **Wireless Graph $\mathcal{G}(t)$** | Ideal | Omniscient Global View | **Log-Distance Path Loss + Shadowing + 2-Hop Gossip + Partition Merge** |
| **Eligibility Scoring** | Equal Sensor Sum | 3-Factor Static MCDM | **4-Factor Adaptive MCDM (Sensors + Centroid + LiPo Curve + RF Link)** |
| **Anti-Flapping $\tau$** | None | Empirical ($\tau = 0.08$) | **Closed-Form Analytical $\tau^*(\sigma_s, \sigma_\ell, \alpha, \delta, N)$** |
| **Consensus & Partitions** | None | Single-View Quorum | **Local Peer-Table Quorum + Majority-Backed Split-Brain Merge** |
| **Adversarial / Fault Resilience** | None | Crash Timeout Only | **Byzantine / Stuck-High Reputation Trust Quarantine + Crash Failover** |
| **ESP32 Firmware** | Basic GPIO | 6-Node nRF24 (Stub Proximity) | **16-Node Dual ESP-NOW + nRF24, CRC-8 Ring Queue, NMEA GNSS + Odometry, PCA9685 PD Control** |

---

## Repository Structure

```text
robotic-swarm-dynamic-leader-selection/
|-- paper/
|   |-- main.tex                 # Original IEEE SPACE 2026 conference paper (preserved for overlap verification)
|   |-- main_taes.tex            # Extended IEEE T-AES journal manuscript (<20% lexical overlap)
|   |-- references.bib           # SPACE 2026 bibliography
|   |-- references_taes.bib      # Expanded IEEE T-AES bibliography
|   |-- cover_letter_taes.md     # Ready-to-submit IEEE T-AES cover letter template
|   |-- check_overlap.py         # Automated 4/5/7-gram shingle overlap verifier (<= 30% rule)
|   +-- taes_results.json        # Exact numerical metrics from Monte Carlo experiments
|
|-- py_src/                      # Python 3-D UAV / 2-D UGV Swarm Simulator & Benchmark Suite
|   |-- swarm_config.py          # Dataclass configurations (3-D formation, RF channel, trust, LiPo)
|   |-- channel.py               # NetworkX wireless graph G(t), path-loss PRR, multi-hop gossip, lambda_2(L)
|   |-- robot.py                 # Local peer table, 3-D/2-D V-wedge kinematics, Byzantine trust, LiPo sag
|   |-- leader_election.py       # Decentralized TALA engine, analytical tau* bound, 4 baselines & ablations
|   |-- swarm.py                 # Swarm orchestrator, dynamic fault/attack injection, regret/agreement logs
|   |-- simulation.py            # Simulation driver & baseline factory (Simple Max, Bully, Raft-Lite, TOPSIS)
|   |-- visualizer.py            # 7-panel dark-mode telemetry dashboards
|   |-- taes_benchmarks.py       # Full Monte Carlo suite generating publication PDFs/PNGs in images/taes/
|   |-- main.py                  # CLI entry point
|   +-- tests/
|       +-- test_swarm.py        # Automated unit & integration test suite
|
|-- pio_src/                     # PlatformIO ESP32 Embedded Firmware
|   |-- include/SwarmConfig.h    # Pinout, dual-radio mode, kinematics, and TALA tuning constants
|   |-- src/main.cpp             # Non-blocking 20 Hz sensor/odometry/PD formation & 2 Hz election loop
|   |-- lib/LeaderElection/      # 4-factor adaptive MCDM, analytical tau*, vote tallying, trust filter
|   |-- lib/SensorManager/       # MPU6050 Madgwick AHRS, HC-SR04, IR, NMEA GPS + encoder dead-reckoning
|   |-- lib/SwarmComm/           # Dual ESP-NOW + nRF24L01+ with 16-slot RX ring buffer & CRC-8
|   |-- lib/MotorControl/        # PCA9685 12-bit PWM differential drive & PD heading controller
|   +-- platformio.ini           # Build configuration for ESP32-DOIT-DevKit-V1
|
|-- images/                      # Simulation dashboards & IEEE T-AES vector/raster figures (images/taes/)
+-- simulation/simulation.slx    # MATLAB/Simulink reference model
```

---

## Quick Start — Python Simulator & T-AES Benchmarks

```bash
cd py_src
pip install -r requirements.txt

# 1. Run automated unit tests
python -m unittest discover -s tests -v

# 2. Run 3-D UAV swarm simulation Scenarios
python main.py --scenario normal --dim 3
python main.py --scenario fault --dim 3 --no-show
python main.py --scenario partition --robots 8 --no-show
python main.py --scenario compare --robots 8 --no-show

# 3. Run full Monte Carlo T-AES benchmark suite & regenerate all paper figures
python taes_benchmarks.py

# 4. Verify <= 30% lexical overlap between SPACE 2026 and T-AES manuscripts
python ../paper/check_overlap.py
```

---

## ESP32 Firmware Build & Flash (PlatformIO)

```bash
cd pio_src

# Compile firmware
pio run

# Flash specific robot IDs without editing SwarmConfig.h
pio run -t upload --build-flags "-DMY_ROBOT_ID=0 -DSWARM_SIZE=6"
pio run -t upload --build-flags "-DMY_ROBOT_ID=1 -DSWARM_SIZE=6"

# Stream structured 115200-baud CSV hardware-in-the-loop telemetry
pio device monitor
```

---

## Citation

If you build upon this repository, please cite our IEEE SPACE 2026 paper and extended IEEE T-AES manuscript.
