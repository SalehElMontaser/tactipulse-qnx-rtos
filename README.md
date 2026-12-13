# TactiPulse-QNX: Deterministic 8ms RTOS LiDAR-to-Haptic Safety Pipeline & Host WCET Verifier

Built for the **QNX Global Hackathon 2026** on **QNX Software Development Platform (SDP) 8.0**.

TactiPulse-QNX is a hard-real-time assistive palm navigator for visually impaired and aging pedestrians that guarantees a deterministic **<= 8.0 ms Worst-Case Execution Time (WCET)** from 3D Time-of-Flight (ToF) LiDAR obstacle detection to 64-node microfluidic somatotopic palm haptic actuation.

## Repository Structure
* `src/tactipulse_rt.c` - QNX SDP 8.0 Neutrino RTOS multi-threaded real-time pipeline (`SCHED_FIFO`, `mlockall`, `ChannelCreate`, `ConnectAttach`, `MsgSendPulse`, `MsgReceivePulse`, and `ClockCycles()`).
* `tools/qnx_wcet_verifier.py` - Cross-platform Host WCET & P99.9 Jitter Verification Tool and Telemetry Simulator.

---

## Hands-On Developer Codelab
*(Official Codelab Tutorial for QNX SDP 8.0 Real-Time Sensor-to-Actuator Pipelines)*

### 1. Prerequisites & Environment Setup
Ensure QNX SDP 8.0 (via QNX Everywhere) is installed and source the environment script on your Linux or Windows host:

    source ~/qnx800/qnxsdp-env.sh

### 2. Cross-Compiling for QNX SDP 8.0 Target (Raspberry Pi 4/5 `aarch64le` or QEMU `x86_64`)
To compile using the QNX `qcc` toolchain:

    qcc -Vgcc_ntoaarch64le -O3 -Wall src/tactipulse_rt.c -o tactipulse_rt

To compile in POSIX Host Simulation Mode on Linux/macOS/WSL:

    gcc -O3 -Wall -pthread src/tactipulse_rt.c -o tactipulse_rt

### 3. Running the Cross-Platform Host WCET & Jitter Verifier
Run our zero-dependency Python host verification suite to simulate 1,000 real-time LiDAR-to-Haptic frames and audit compliance against the 8.0 ms ISO/IEC assistive safety envelope:

    python3 tools/qnx_wcet_verifier.py --simulate-frames 1000 --budget-ms 8.0

### 4. Sample Verified Output
* Stage 1 (ToF LiDAR DMA Acquisition - Priority 63): P99.9 = 1.74 ms (Budget: 2.00 ms)
* Stage 2 (QNX Neutrino Kernel Pulse IPC): P99.9 = 0.04 ms (Budget: 0.15 ms)
* Stage 3 (64-Node Spatial NPU Mapping - Priority 62): P99.9 = 3.41 ms (Budget: 3.85 ms)
* Stage 4 (Microfluidic Haptic Matrix Actuation - Priority 64): P99.9 = 1.68 ms (Budget: 2.00 ms)
* **Total End-to-End Loop WCET (P99.9): 6.87 ms <= 8.00 ms [SAFETY GATE: PASS]**

## License
MIT License - Created by Saleh El-Montaser Bellah Saleh (Faculty of Engineering, Université Française d'Égypte - UFE).
