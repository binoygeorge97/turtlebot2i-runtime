# Architecture

This is a short version of the full design. It covers what the finished
runtime will look like and how phase 1 fits into it.

## Goal

A single C++20 process on the TurtleBot 2i's Intel NUC owns every device:
the Kobuki base, the ArbotiX-M arm controller and the cameras. There is no
ROS, no DDS and no heap allocation after start-up. Sensor data moves between
threads through fixed, preallocated buffers. Safety stops happen inside the
control thread on the same tick that reports the event.

## Threads (target layout on the 4-core NUC)

| Thread | Core | Scheduling | Wakes on | Status |
| --- | --- | --- | --- | --- |
| Control (base tick, arm loop, safety) | 1 | SCHED_FIFO 80 | Kobuki / ArbotiX bytes | Base: done in phase 1 |
| Camera (D435 via V4L2 mmap) | 2 | SCHED_FIFO 50 | Frame ready | Phase 3 |
| Inference and planner | 3 | SCHED_OTHER | New frame | Phase 4 |
| Watchdog | 0 | SCHED_FIFO 90 | 10 ms timer | Planned |
| Logger, teleop | 0 | SCHED_OTHER | Timer, keyboard | Teleop: done |

Kernel settings for the robot are PREEMPT_RT (in mainline Linux since 6.12)
and `isolcpus=1-3 nohz_full=1-3 rcu_nocbs=1-3`. The USB interrupt thread is
pinned near the control core, the CPU governor is set to `performance`, and
C-states are kept shallow.

## Buffers

| Primitive | File | Used for |
| --- | --- | --- |
| `SpscRing<T, N>` | `src/core/spsc_ring.hpp` | Log records, raw byte streams |
| `Mailbox<T>` | `src/core/mailbox.hpp` | Newest motion command, newest frame index, newest detections |
| `SeqLock<T>` | `src/core/seqlock.hpp` | Robot state snapshot per tick |
| Frame pool (planned) | `src/core/` | V4L2 mmap buffers handed out by index, returned to the kernel when the last reader releases them |

## Roadmap

1. **Phase 0, bring-up.** Identify the NUC (`lscpu`), install a PREEMPT_RT
   kernel, and record a `cyclictest` baseline.
2. **Phase 1, Kobuki and safety (this commit).** Serial driver, control
   tick, safety latching, keyboard teleop and latency histograms. Done when
   the robot drives and every safety trigger has been tested on it.
3. **Phase 2, odometry and replay.** Encoder plus gyro odometry, a binary
   log, deterministic replay, and the fake Kobuki running in CI.
4. **Phase 3, D435 zero-copy capture.** V4L2 mmap, a frame pool, and an
   obstacle slow-down from depth.
5. **Phase 4, inference.** Benchmark OpenVINO and ONNX Runtime on the
   J3455, then build the detection pipeline and measure latency from camera
   to decision.
6. **Phase 5, arm.** Custom ArbotiX-M firmware, Dynamixel AX-12A control and
   joint limits.
7. **Phase 6, integration.** A perception-driven demo, with Astra or SR300
   as a second camera.

## Kobuki protocol reference

<https://kobuki.readthedocs.io/en/devel/protocol.html>
