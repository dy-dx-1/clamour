# CLAMOUR

**Collaborative Localization Adapted from Modular Onboard UWB Ranger**

CLAMOUR is a collaborative localization system designed to power self-localizing audioguides for the [Chambord Castle Museum](https://www.chambord.org/en/discovering/the-castle-visit/) exhibition. Based on a visitor's real-time position within the castle, the audioguide dynamically generates adaptive music.

An initial prototype was developed in 2018. Further details on the prototype and underlying research are available in the [arXiv paper (1905.03247)](https://arxiv.org/abs/1905.03247).

This project is a joint collaboration by the following laboratories:

* **MIST Lab** – Polytechnique Montréal
* **NXI Gestatio** – UQAM
* **INIT Robots** – ÉTS

---

## Table of Contents

* [Overview & Key Concepts](#overview--key-concepts)
* [System Architecture](#system-architecture)
  * [Localization Process (Estimator)](#localization-process-estimator)
  * [Sound Playing Process](#sound-playing-process)
  * [TDMA Communication Cycle](#tdma-communication-cycle)

---

## Overview & Key Concepts

The primary objective of CLAMOUR is to achieve **collaborative localization and tracking with minimal fixed infrastructure**.

**UWB (Ultra-WideBand):**
UWB is a radio technology used here to measure distances between devices. These measurements are then used to estimate positions.

**Anchor:**
An anchor is a fixed reference point whose position is known. A device can measure its distance to an anchor to obtain information about its location.

**Tag:**
A UWB device that the system aims to localize. It can also communicate with neighboring tags and contribute to their localization.

**Pose:**
A container representing a tag's spatial and angular state at a given instant. `Pose` contains the spatial coordinates (`x`, `y`, `z`) in centimetres and Euler angles (`heading`, `roll`, `pitch`) in degrees. It can also store the `3x3` spatial covariance matrix of the tag in $\text{cm}^2$ if needed.

**TDMA (Time-Division Multiple Access):**
A channel access method where time is divided into discrete slots. Each tag transmits only during its assigned slot to prevent radio collisions with neighboring devices.

---

## System Architecture

At runtime, each tag continuously executes **three main processes in parallel**: **Localization (Estimator)**, **TDMA**, and **Sound Playing**. The diagram below illustrates how these processes interact and exchange data.

```mermaid
flowchart LR
    subgraph COL_LEFT [" "]
        direction TB
        START(["start<br/>config.py"])
        EST["<b>State Estimation (EKF / FG)</b><br/>Fuse ranges, clock/delay, topology &amp; other<br/>sensor data (pedometer/IMU) if available"]
        STATE[["state<br/>(pose)"]]
        SND["<b>Sound (secondary)</b><br/>Play sound according to<br/>position / state"]

        START --> EST
        EST --> STATE
        STATE --> SND
    end

    subgraph COL_RIGHT [" "]
        direction TB
        SPACER_TOP[" "]
        TDMA["<b>TDMA</b><br/>TDMA cycle; take ranges<br/>&amp; update topology in Task"]
        SPACER_BOT[" "]

        SPACER_TOP ~~~ TDMA ~~~ SPACER_BOT
    end

    START --> TDMA
    TDMA -->|"topology + ranges"| EST
    EST -->|"state / feedback"| TDMA

    EST -. "loop" .-> EST
    TDMA -. "loop" .-> TDMA
    SND -. "loop" .-> SND

    style COL_LEFT fill:none,stroke:none
    style COL_RIGHT fill:none,stroke:none
    style SPACER_TOP fill:none,stroke:none,color:transparent
    style SPACER_BOT fill:none,stroke:none,color:transparent
    style SND stroke-dasharray: 4 4
```

---

## Localization Process (Estimator)

The localization process runs continuously as an estimator (such as a factor graph or Extended Kalman Filter (EKF)) that fuses spatial and temporal observations over time. It consumes outputs produced during the TDMA cycle:

* Measured distances between the tag and fixed anchors
* Measured distances between the tag and neighboring tags
* Logical clock and delay estimates
* Known network topology (and surrounding changes)

From these inputs, the estimator produces continuously updated position estimates for the tag (along with collaborative state information).

## Sound Playing Process

The sound playing process runs concurrently with localization and TDMA. Its role is straightforward: it consumes position estimates from the localization estimator and generates sounds depending on the result.

## TDMA Communication Cycle

Each node operates as a state machine structured around a synchronized TDMA cycle:

* **Step 1 - Initialization:** Starts the program
* **Step 2 - Synchronization:** Converges logical clocks
* **Step 3 - Scheduling:** Assigns slots
* **Step 4 - Listen:** Listens and manages states
* **Step 5 - Task:** Measures distances

```mermaid
stateDiagram-v2
    [*] --> Initialization
    Initialization --> Synchronization : Neighbors detected & state initialized
    Synchronization --> Scheduling : Logical clocks converged
    Scheduling --> Listen : Planning window finished
    Scheduling --> Synchronization : Scheduling error
    Listen --> Listen : Active cycle (other tag's slot)
    Listen --> Task : Active cycle (own slot)
    Listen --> Synchronization : Cycle ended or re-sync needed
    Task --> Listen : Ranging
```

**Why TDMA is essential in CLAMOUR:**
TDMA coordinates wireless communication across tags and anchors sharing the same radio channel. By dividing time into synchronized cycles and assigning dedicated `SEND` and `RECEIVE` slots, TDMA prevents packet collisions, ensures reliable distance measurements, manages neighbor discovery and topology updates, and keeps logical clocks aligned so the state estimator receives consistent, timely data.

**Step 1 - Initialization:**

The device first waits for a random delay, then attempts to detect other tags around itself. It then updates its state and switches to the next state.

**Step 2 - Synchronization:**

This state prepares the tag for synchronization by converging the logical clocks of the tags so that they can coordinate their transmissions. Each tag exchanges `Sync` messages to align its logical clock within a 15 ms threshold. Each tag computes the clock offset against received neighbor timestamps plus a small delay. Then, depending on the offset magnitude, the tag either applies a direct offset correction or uses collaborative offset compensation over recent neighbor offsets. Once preparation is complete, the device switches to the `Scheduling` state.

**Step 3 - Scheduling:**

This state assigns slots for each tag using the temporal information (such as its logical clock, synchronization timestamp, and the duration of the scheduling window computed from discovered neighbors) prepared during the synchronization state. When the planning window is finished, it switches to the `Listen` state. If a scheduling error is returned, it switches to the `Synchronization` state.

**Step 4 - Listen:**

This state can be divided into four different outcomes. If re-synchronization is needed, the device switches to the `Synchronization` state. If the TDMA cycle is over, it also switches to the `Synchronization` state. If the device is within an active cycle and the current slot is owned by the device, it switches to the `Task` state. Finally, if it is within an active cycle but the current slot is not owned by the device, it stays in the `Listen` state.

**Step 5 - Task:**

This state starts by periodically discovering other devices and cleaning up obsolete neighbor entries via a garbage collector, which removes neighbors whose timestamp is older than 20 seconds. After other tags have been discovered, the program starts measuring distances between devices and transmits the results. If the surroundings have changed, the device sends a message to the other devices about the change and then updates the logical clock and delay with surrounding devices. The estimator receives:

* The measured distances between the device and the anchors
* The measured distances between the device and the other tags
* The logical clock and delay
* The known topology of the network

---