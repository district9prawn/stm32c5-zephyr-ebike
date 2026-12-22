# CAN-FD Shell & OpenCyphal Integration Test Plan

- **Target:** WeAct Studio STM32C552CET6 Core Board running `app/` (Zephyr 4.5.99, `libcanard` v4, `o1heap`).
- **Host:** Linux laptop + CANable 2.0 Pro USB-to-CAN-FD dongle.

---

## 1. Quick Answers: Wiring, Hardware & Yakut

### Can I wire STM32C5 `CAN_RX`/`CAN_TX` directly to the CANable 2.0 Pro PCB without a transceiver?

**No — do not cross-wire `PB9 (FDCAN1_TX) -> CANable RX` and `PB8 (FDCAN1_RX) <- CANable TX` like UART.**

1. **CAN protocol requires self-monitoring (bit echo):** Every transmitting CAN/CAN-FD controller must see its own transmitted bits echoed back on its own `RX` pin bit-by-bit (for SOF, arbitration, data, CRC, and ACK). Cross-wiring `TX -> RX` prevents a node from seeing its own dominant `0` bits, immediately triggering a Bit Error on the first dominant bit and driving the controller into Error Passive / Bus-Off.
2. **Push-pull pin contention on the CANable 2.0 Pro PCB:** The CANable 2.0 Pro already has an on-board isolated CAN transceiver whose `RXD` output actively drives its STM32G431 `FDCAN_RX` pin (push-pull high at idle). Tying STM32C5 `PB9` directly to that net creates a push-pull short that can damage either MCU or the transceiver.
3. **Why the "2-diode + pull-up wired-AND" bench hack won't work here either:** Even with two fast diodes (e.g., 1N4148) and a pull-up resistor, you would still have to desolder/lift the CANable's transceiver from `FDCAN_RX`, and a passive pull-up wired-AND bus has slow rising edges that cannot run CAN-FD data phase at 2–8 Mbps (it is only viable for slow classical CAN at ~125–250 kbps).

> **What works right now with zero extra hardware:** **Phase 0** below runs the full FDCAN1 (1 Mbps / 8 Mbps) + Libcanard + O1Heap + CAN-FD Shell Service 200 stack in hardware external loopback on the STM32C552 alone.

### What additional hardware do I need?

You already have the STM32C552 core board, J-Link SWD probe, CANable 2.0 Pro, and Linux laptop. You only need:

1. **1× 3.3 V-compatible CAN-FD transceiver breakout board (mandatory):**
   - `PB8` (`FDCAN1_RX`) and `PB9` (`FDCAN1_TX`) are 3.3 V logic pins; the CANable 2.0 Pro already has its own transceiver and speaks differential `CANH`/`CANL`.
   - **Recommended for up to 8 Mbps:**
     - **TI TCAN3404** — true 3.3 V single-supply, rated to 8 Mbps (simplest wiring: only needs 3.3 V + GND).
     - **TI TCAN1044V** or **Microchip MCP2562FD** — rated to 8 Mbps; requires 5 V on `VDD`/`VCC` (available from USB VBUS on the core board) and **3.3 V on `VIO`** for 3.3 V MCU logic.
   - **Acceptable for up to 4–5 Mbps:** **NXP TJA1051T/3** or **TI TCAN332 / TCAN334** (3.3 V logic, CAN-FD rated to 5 Mbps; may fail or drop frames at 8 Mbps).
   - **Avoid:** `SN65HVD230` (classical CAN 1 Mbps only — not CAN-FD loop-delay rated) and `MCP2551` / `TJA1050` (5 V-only logic, classical CAN only).
2. **Bus termination (2× 120 Ω):** Enable the CANable 2.0 Pro's on-board 120 Ω termination switch/jumper, and ensure a 120 Ω resistor is present across `CANH`/`CANL` at the STM32C5 transceiver breakout end (~60 Ω measured across `CANH`–`CANL` with power off).
3. **Wiring:** Short (< 30 cm) twisted pair for `CANH` and `CANL`, plus a **common `GND` wire** connecting the STM32C5 transceiver `GND` to the CANable 2.0 Pro's isolated `CAN_GND` terminal (important because the Pro is galvanically isolated).
4. **No second CAN MCU/node is needed:** The CANable 2.0 Pro acts as the second active node on the bus (ACKing frames and running host tools).
5. **Optional but recommended:** A 3.3 V USB-UART adapter on `PA9`/`PA10` (`USART1`, 115200 baud) to capture `printf()` boot logs (`zephyr,console = &usart1`, while `zephyr,shell-uart` is USB CDC ACM on `PA11`/`PA12`).

### Do I need Yakut?

- **Yes — for OpenCyphal diagnostics:** `yakut monitor`, `yakut sub`, and `yakut pub` are the right tools to verify Node 42's 1 Hz `uavcan.node.Heartbeat.1.0`, inspect bus health/transfers, and inject single/multi-frame CAN-FD messages.
  - **Transport caveat:** PyCyphal/Yakut's `slcan:` backend is **Classic-CAN only (MTU 8)**. To run Yakut on a **CAN-FD (MTU 64)** bus, flash CAN-FD-capable **candleLight (`gs_usb`)** firmware on the CANable 2.0 Pro so Linux exposes a native SocketCAN `can0` interface (Linux kernel 6.0+).
  - **Expected limitation in `yakut monitor`:** `uavcan.node.GetInfo.1.0` (Service 430), `uavcan.node.port.List.1.0` (Subject 7510), and `uavcan.register.*` are not yet implemented in `app/src/cyphal_can.c`, so `yakut monitor` will show Node 42's Heartbeat, uptime, health, and mode, while showing info/name as unavailable. That is expected.
- **No — not for testing the custom CAN-FD shell (Service-ID 200):**
  - `app/src/cyphal_shell.c` implements an unregulated raw-byte streaming protocol where **one** Service-ID 200 request triggers **multiple independent single-frame `CanardTransferKindResponse` transfers** with incrementing `resp_tid`.
  - Standard Cyphal v1.0 `yakut call` expects a single DSDL-typed response whose transfer-ID matches the request's transfer-ID, so `yakut call` will not reassemble multi-chunk shell output even if you wrote a custom DSDL file.
  - Instead, drive Service-ID 200 with the small `python-can` script in §5 (`.venv` already has `python-can 4.6.1` and `pyserial 3.5` installed).

---

## 2. System Under Test

| Item | Configuration | Source |
| --- | --- | --- |
| CAN controller | `FDCAN1`, Zephyr device `can@4000a400` | `boards/weact/weact_stm32c552_core/weact_stm32c552_core.dts` |
| MCU CAN pins | `PB8 = FDCAN1_RX`, `PB9 = FDCAN1_TX` (3.3 V logic) | Board DTS pinctrl |
| Kernel clock | `clk_psik = 96 MHz` (exact 0.0% error at 1M, 2M, 4M, 8M; 5M is 19.2 TQ non-integer) | Board DTS |
| Default bitrates | `1,000,000` bps arbitration / `8,000,000` bps data (FD+BRS) | `app/src/cyphal_can.h` |
| Boot mode | `CYPHAL_CAN_DEFAULT_LOOPBACK = true` (`FD + External Loopback`, ignores RX & ACK) | `app/src/cyphal_can.h` |
| Local Node-ID | `42` (loopback test client uses `127`) | `app/src/cyphal_can.h` |
| Subscribed subjects | `7509` (`uavcan.node.Heartbeat.1.0`, 1 Hz), `1000` (test, 256 B extent), `1001` (`cyphal send`, 256 B extent) | `app/src/cyphal_can.c` |
| CAN-FD Shell service | Unregulated Service-ID `200`, priority 7 (`CanardPriorityOptional`), max 63 B payload/frame | `app/src/cyphal_shell.c` |
| Shell request format | Raw ASCII command string (`<= 63 B`, trailing `\0`/`\r`/`\n` stripped), single-frame | `app/src/cyphal_shell.c` |
| Shell response format | `[0]=req_tid`, `[1]=flags` (`BUSY=1`, `EOF=2`, `TRUNCATED=4`), `[2]=seq`, `[3]=int8 ret_code`, `[4..62]=ASCII text (<= 59 B)` | `app/src/cyphal_shell.c` |
| Consoles | USB CDC ACM shell (`"STM32C552 eBike Shell"`, DTR required) on `PA11`/`PA12`; `printf()` console on `USART1` (`PA9`/`PA10` @ 115200) | `app/app.overlay`, board DTS |

---

## 3. CANable 2.0 Pro Firmware & Bitrate Caveats

1. **Inspect the transceiver IC on your CANable 2.0 Pro PCB first:** Many isolated CANable 2.0 Pro variants use an isolated CAN transceiver (e.g., ISO1042, ADM3055, or digital isolator + TJA1051T/3) rated up to **5 Mbps** (older ADM3053 clones are **1 Mbps** classic CAN only). Loop delay across galvanic isolation often prevents reliable **8 Mbps** operation.
2. **Check which firmware is currently flashed:**
   - Enumerates as `/dev/ttyACM*` → **`slcan`** firmware. Stock CANable 2.0 `slcan` supports CAN-FD at **2 Mbps (`Y2`) / 5 Mbps (`Y5`)** data phase (not 8 Mbps), and does **not** work with Yakut in CAN-FD mode.
   - Enumerates as `can0` in `ip link` → **`candleLight` (`gs_usb`)** firmware. Verify it is a **CAN-FD-enabled** build (2021 stock candleLight builds were Classic-CAN only) and that your Linux kernel is **6.0+** (`gs_usb` CAN-FD support):
     ```bash
     ip -details link show can0
     ```
3. **Recommended bitrate progression:**
   - Start at **1 Mbps / 2 Mbps** (exact divider on 96 MHz STM32C552 `clk_psik`, supported by both `slcan` `Y2` and `gs_usb`, and well within isolated transceiver loop-delay margins).
   - Step up to **1 Mbps / 4 Mbps** (exact divider on 96 MHz `clk_psik`, within 5 Mbps transceiver rating).
   - Attempt **1 Mbps / 8 Mbps** only if both transceivers and the CANable firmware support 8 Mbps data phase.

---

## 4. Host Software Setup

The workspace `.venv` already includes `python-can 4.6.1` and `pyserial 3.5`. Install `pycyphal`, `yakut`, and the standard DSDL definitions when ready for Phase B:

```bash
source /home/glai/github/stm32c5-zephyr-ebike/.venv/bin/activate
pip install pycyphal yakut

# Standard OpenCyphal DSDL types (not bundled with yakut)
mkdir -p ~/.cyphal
git clone https://github.com/OpenCyphal/public_regulated_data_types ~/.cyphal/public_regulated_data_types
export CYPHAL_PATH="$HOME/.cyphal"

# Linux SocketCAN utilities (for gs_usb / candleLight firmware)
sudo apt install iproute2 can-utils
```

---

## 5. OpenCyphal/CAN Wire Reference

All frames use **29-bit extended IDs**, **CAN-FD (`FDF`)**, and **Bit Rate Switch (`BRS`)**.

- **Message ID:** `(prio << 26) | ((subject_id | 0x6000) << 8) | src_node_id`
- **Service ID:** `(prio << 26) | (1 << 25) | (req << 24) | (service_id << 14) | (dst_node_id << 7) | src_node_id`

| Transfer | 29-bit CAN ID | Notes |
| --- | --- | --- |
| Heartbeat from node 42 | `0x107D552A` | Priority 4, 8 B frame: `uptime_u32_le`, `health`, `mode`, `vendor`, `tail` |
| Heartbeat from node 127 | `0x107D557F` | Priority 4, host-to-board RX test |
| Subject 1000 from node 127 | `0x1063E87F` | Priority 4, loopback/multi-frame test subject |
| Subject 1001 from node 42 | `0x1063E92A` | Priority 4, published by `cyphal send <msg>` |
| Shell request `127 -> 42` (svc 200) | `0x1F32157F` | Priority 7 (`0x1332157F` for prio 4 also accepted by HW filter) |
| Shell response `42 -> 127` (svc 200) | `0x1E323FAA` | Priority 7; 4 B header + `<= 59 B` text + zero-pad + `tail` |
| Shell request `127 -> 43` (svc 200) | `0x1F3215FF` | Wrong destination node — must be dropped by FDCAN1 HW filter |

**CAN-FD single-frame padding & tail byte rule (important!):**
- Valid CAN-FD frame lengths are `0..8, 12, 16, 20, 24, 32, 48, 64`.
- The tail byte (`SOT=0x80 | EOT=0x40 | TOGGLE=0x20 | tid(0..31)`, so single-frame `tid=0` is `0xE0`) is **always the final byte** of the rounded-up frame, with `0x00` padding inserted **between** the payload and the tail byte.
- Example: `"cyphal status"` (13 B) + 1 B tail = 14 B → rounds up to **16 B (DLC `0xA`)** with 2 `0x00` pad bytes before `0xE0`.
- Example: `"help"` (4 B) + 1 B tail = 5 B (valid DLC 5, no padding): `68 65 6C 70 E0`.
  - Raw `can-utils` test over SocketCAN: `cansend can0 1F32157F##168656C70E0` (`##1` = CAN-FD + BRS).

**Multi-frame rule (> 63 B payload):**
- 63 B payload + 1 B tail per 64 B frame; toggle bit starts at `1` (`0x20`) and alternates each frame (`0xA0|tid`, `0x00|tid`, `0x60|tid`, `0x40|tid`, ...).
- Zero-padding (if needed to reach a valid DLC) + big-endian **CRC-16/CCITT-FALSE** (`init=0xFFFF`, `poly=0x1021`, over payload + padding) is appended right before the last frame's tail byte.

---

## 6. Phase 0 — Baseline Loopback Verification (No Transceiver Needed)

Run this right now before ordering or wiring a transceiver.

1. Build and flash per `AGENTS.md`:
   ```bash
   source /home/glai/github/stm32c5-zephyr-ebike/.venv/bin/activate
   export PATH="/opt/SEGGER/JLink_Linux_V1014_x86_64:$PATH"
   west build && west flash
   ```
2. Open the USB CDC ACM shell (must assert DTR — use `tio`, `picocom`, or `minicom`, not `cat`):
   ```bash
   tio /dev/serial/by-id/*STM32C552_eBike_Shell*
   ```
3. *(Optional, if USB-UART attached to PA9/PA10 @ 115200)* Confirm boot log shows:
   - `CYPHAL: FDCAN1 ready | clk=96 MHz | arb=1000000 | data=8000000 | mode=FD+EXT_LOOPBACK | node_id=42`
   - Both boot self-tests (`Loopback self-test PASSED` and `Shell self-test PASSED`).
   - 1 Hz line shows `hb:N/N` incrementing in lockstep with `err:0`.
4. In the USB shell, run:
   ```text
   cyphal status
   cyphal test
   cyphal shell_test
   can show can@4000a400
   ```

**Pass criteria:** `cyphal test` (5 cases including O1Heap leak check) and `cyphal shell_test` (4 cases including HW filter reject, multi-chunk stream, mid-stream `busy` rejection, RT preemption, and IDLE recovery) both report `PASSED`; `Bus State: ERROR_ACTIVE (TEC=0, REC=0)`; `O1Heap: oom=0, ok=yes`.

---

## 7. Phase A — Real CAN-FD Bus & Shell Service 200 Tests (1M / 2M or 1M / 4M)

### A1. Wire up & switch board out of loopback at runtime (no code changes)

1. Connect the STM32C552 transceiver breakout (`PB9 -> TXD`, `PB8 <- RXD`, `3V3`/`5V`, `GND`) to the CANable 2.0 Pro (`CANH <-> CANH`, `CANL <-> CANL`, `GND <-> CAN_GND`) with 120 Ω termination on both ends.
2. **Start the CANable interface on the laptop first** (see A2) so there is an active node to ACK frames as soon as the board leaves loopback.
3. In the STM32C552 USB shell, switch `FDCAN1` to normal CAN-FD mode at `1M / 2M` (all Libcanard RX filters remain installed across `stop`/`start`):
   ```text
   can stop can@4000a400
   can bitrate can@4000a400 1000000
   can dbitrate can@4000a400 2000000
   can mode can@4000a400 fd
   can start can@4000a400
   can show can@4000a400
   ```
   *(Use `4000000` for 4 Mbps once 2 Mbps is clean.)*

> **Expected runtime-override artifacts (not bugs):**
> - `cyphal status` prints the boot-time constants (`External Loopback`, `8000000 bps`); trust `can show can@4000a400` for live mode/bitrates.
> - Because `cyphal_loopback_enabled` stays `true` until you eventually set `CYPHAL_CAN_DEFAULT_LOOPBACK false` and rebuild, any Heartbeat received from the host will increment `Heartbeat verify_err` (the loopback verifier expects the board's own payload/TID).

### A2. Bring up the CANable 2.0 Pro on Linux

- **If running CAN-FD `candleLight` (`gs_usb`):**
  ```bash
  sudo ip link set can0 down
  sudo ip link set can0 type can bitrate 1000000 dbitrate 2000000 fd on
  sudo ip link set can0 up
  candump can0
  ```
- **If running stock `slcan` (`/dev/ttyACM0`):** keep a `python-can` session open so the adapter stays online and ACKs frames:
  ```python
  import can
  bus = can.Bus(interface="slcan", channel="/dev/ttyACM0",
                bitrate=1_000_000, data_bitrate=2_000_000)
  ```

### A3. Reference Python Client for CAN-FD Shell Service 200

Save locally (outside the repo, e.g., `/tmp/cyphal_shell_client.py`) and run with `.venv/bin/python`:

```python
import time
import can

CANFD_LENS = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)
SVC_SHELL = 200
TARGET_NODE = 42
LOCAL_NODE = 127

FLAG_BUSY = 1 << 0
FLAG_EOF = 1 << 1
FLAG_TRUNCATED = 1 << 2

def svc_can_id(prio, req, svc, dst, src):
    return (prio << 26) | (1 << 25) | ((1 if req else 0) << 24) | (svc << 14) | (dst << 7) | src

def encode_single_frame(payload: bytes, tid: int) -> bytes:
    total = next(n for n in CANFD_LENS if n >= len(payload) + 1)
    pad = b"\x00" * (total - len(payload) - 1)
    tail = 0xE0 | (tid & 0x1F)
    return payload + pad + bytes([tail])

def run_cmd(bus: can.BusABC, cmd: str, tid: int, dst: int = TARGET_NODE, timeout: float = 2.0):
    req_id = svc_can_id(7, True, SVC_SHELL, dst, LOCAL_NODE)
    resp_id = svc_can_id(7, False, SVC_SHELL, LOCAL_NODE, dst)
    bus.send(can.Message(
        arbitration_id=req_id,
        is_extended_id=True,
        is_fd=True,
        bitrate_switch=True,
        data=encode_single_frame(cmd.encode("ascii"), tid),
    ))

    chunks = []
    expected_seq = 0
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = bus.recv(timeout=max(0.01, deadline - time.monotonic()))
        if not msg or not msg.is_extended_id or msg.arbitration_id != resp_id:
            continue
        payload = bytes(msg.data[:-1])  # strip Cyphal tail byte
        if len(payload) < 4:
            continue
        rx_req_tid, flags, seq = payload[0], payload[1], payload[2]
        ret_code = int.from_bytes(payload[3:4], "little", signed=True)
        text = payload[4:].rstrip(b"\x00").decode("ascii", errors="replace")
        if rx_req_tid != (tid & 0x1F):
            continue
        if flags & FLAG_BUSY:
            return ret_code, flags, text
        assert seq == expected_seq, f"seq gap: got {seq}, expected {expected_seq}"
        expected_seq += 1
        chunks.append(text)
        if flags & FLAG_EOF:
            return ret_code, flags, "".join(chunks)
    raise TimeoutError(f"No EOF for cmd={cmd!r} tid={tid}")

if __name__ == "__main__":
    # Switch between SocketCAN (candleLight FD) and slcan:
    bus = can.Bus(interface="socketcan", channel="can0", fd=True)
    # bus = can.Bus(interface="slcan", channel="/dev/ttyACM0", bitrate=1_000_000, data_bitrate=2_000_000)
    with bus:
        for tid, cmd in enumerate(["cyphal status", "help", "cyphal send hello_from_host"]):
            rc, flags, out = run_cmd(bus, cmd, tid)
            print(f"=== [{cmd}] rc={rc} flags=0x{flags:02x} ===\n{out}")
```

### A4. Phase A Test Matrix

| ID | Test Case | Action | Pass Criteria |
| --- | --- | --- | --- |
| A1 | Board → Host Heartbeat | Monitor `can0` / `python-can` recv loop | 1 frame/s, ID `0x107D552A`, `FD+BRS`, 8 B, `uptime` increments +1/s, `health=0`, `mode=0`, `vendor=0`, tail TID cycles `0..31` |
| A2 | Host → Board Heartbeat | Send ID `0x107D557F`, data `01 00 00 00 00 00 00 E0` (`FD+BRS`) | `cyphal status` shows `RX IRQs` +1, `Transfers rx_ok` +1, `Heartbeat rx` +1, `rx_err=0` |
| A3 | Shell single/multi-chunk round-trip | Send `"cyphal status"` and `"help"` via A3 client (`0x1F32157F`) | Reassembled text matches USB shell output; `seq` contiguous `0..N`; final chunk has `EOF` (`0x02`) and `ret_code=0`; `cmds` increments in `cyphal status` |
| A4 | Mid-stream `busy` rejection | Send `"help"` (`tid=10`), then immediately send 2 commands (`tid=11`, `tid=12`) without waiting for `EOF` | `"help"` completes cleanly; spam requests get 1–2 `"busy\n"` replies (`flags=0x03`, `ret_code=-16`); `busy_drop` +2; shell returns to `IDLE` and accepts next command |
| A5 | HW node-ID filter rejection | Send shell request addressed to Node `43` (`0x1F3215FF`) | **Zero** `RX IRQs` delta on STM32C552; no response transmitted |
| A6 | Multi-frame RX (150 B) | Send 3× 64 B CAN-FD frames on Subject `1000` (`0x1063E87F`, tails `A0`, `00`, `60` + CRC-16/CCITT-FALSE) | `Transfers rx_ok` +1, `rx_err=0`, O1Heap `alloc` returns to baseline |
| A7 | Board → Host `cyphal send` | Run `cyphal send hello_bus` (via USB shell or via CAN-FD shell!) | Host receives ID `0x1063E92A` (`FD+BRS`) containing `hello_bus` + zero-pad + tail byte |
| A8 | 60 s stability soak | Let 1 Hz heartbeats + periodic shell commands run for 60 s | `Bus State: ERROR_ACTIVE`, `TEC=0`, `REC=0`, all `HW CAN Stats` (`bit/stuff/crc/form/ack/rx_ovr`) = `0`, `msgq_drops=0`, `O1Heap oom=0, ok=yes` |
| A9 | Bus-off auto-recovery | Briefly short `CANH` to `CANL` while heartbeats run, then release | Controller enters `BUS_OFF` and auto-recovers to `ERROR_ACTIVE`; `TEC`/`REC` return to `0`; heartbeats resume |

---

## 8. Phase B — OpenCyphal Diagnostics with Yakut & High-Speed (4M / 8M) Soak

**Prerequisites:**
- CANable 2.0 Pro running CAN-FD-capable **`candleLight` (`gs_usb`)** firmware on Linux kernel 6.0+.
- Set matching bitrates on both ends (`1M / 4M` first, then `1M / 8M` if both transceivers and adapter support 8 Mbps):
  ```bash
  # Host
  sudo ip link set can0 down
  sudo ip link set can0 type can bitrate 1000000 dbitrate 8000000 fd on
  sudo ip link set can0 up
  ```
  ```text
  # Board USB shell (skip if rebooting with CYPHAL_CAN_DEFAULT_LOOPBACK=false later)
  can stop can@4000a400
  can dbitrate can@4000a400 8000000
  can start can@4000a400
  ```

### B1. Yakut OpenCyphal Diagnostics

```bash
source /home/glai/github/stm32c5-zephyr-ebike/.venv/bin/activate
export CYPHAL_PATH="$HOME/.cyphal"
export UAVCAN__CAN__IFACE='socketcan:can0'
export UAVCAN__CAN__MTU=64
export UAVCAN__NODE__ID=127
```

1. **Live bus & node monitor:**
   ```bash
   yakut monitor
   ```
   - **Pass:** Node `42` appears online at 1 Hz with incrementing uptime, Health `NOMINAL`, Mode `OPERATIONAL`, zero transport/framing errors. *(Node name/GetInfo showing unavailable is expected until `uavcan.node.GetInfo.1.0` is implemented.)*
2. **Decode heartbeats directly:**
   ```bash
   yakut sub 7509:uavcan.node.Heartbeat.1.0
   ```
   - **Pass:** Clean YAML heartbeat records once per second matching the board's uptime.
3. **Host → Board single- and multi-frame CAN-FD publishing (Subject `1001`, 256 B extent):**
   ```bash
   # Single-frame CAN-FD
   yakut pub -N 3 1001:uavcan.primitive.String.1.0 '{value: "hello from yakut"}'

   # Multi-frame CAN-FD (> 63 B payload -> spans multiple 64 B frames with CRC-16)
   yakut pub -N 3 1001:uavcan.primitive.String.1.0 '{value: "0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ_multiframe_test_payload_over_64_bytes"}'
   ```
   - **Pass:** `cyphal status` increments `Transfers rx_ok` by 3 for each command, `rx_err=0`, `O1Heap alloc` returns to baseline with `oom=0`, `ok=yes`.
4. **Concurrent load test (Yakut + CAN-FD Shell):**
   - Keep `yakut monitor` running in Terminal 1.
   - Run the §7 A3 Python shell client in Terminal 2 (`"help"`, `"cyphal status"` in a loop).
   - **Pass:** Heartbeats remain steady at 1 Hz in `yakut monitor` (RT queue preempts shell chunks; `max_hw=1` in `cyphal status`), zero shell frame expirations (`exp=0`, `fail=0`), zero HW CAN errors.

### B2. 8 Mbps Integrity Soak (10 Minutes)

Run 10 minutes of 1 Hz heartbeats + periodic `"help"` / `"cyphal status"` shell requests + Yakut multi-frame publishes at `1M / 8M`:
- **Pass:** `TEC=0`, `REC=0`, all Zephyr `HW CAN Stats` (`bit`, `bit0`, `bit1`, `stuff`, `crc`, `form`, `ack`, `rx_ovr`) remain `0`, `O1Heap alloc` is flat between commands (`oom=0`, `ok=yes`).
- **If errors appear only at 8 Mbps (but 2M / 4M are clean):** Check CANable 2.0 Pro's transceiver loop-delay rating (needs `<= ~120 ns` for 8 Mbps), shorten twisted pair and eliminate stubs, verify 60 Ω bus termination, and check `FDCAN1->PSR` (`TDCV` field) via J-Link.

---

## 9. Diagnostics & Debugging Quick Reference

- **Board USB shell:**
  - `cyphal status` — IRQ counts, bus state, `TEC`/`REC`, Libcanard transfer stats, shell state (`IDLE`/`BUSY`, `cmds`, `busy_drop`, `chunks`, `max_hw <= 1`), O1Heap diagnostics, and Zephyr HW CAN error counters.
  - `can show can@4000a400` — live bitrates, timing, mode, and capabilities.
  - `can dump can@4000a400` — temporary catch-all raw CAN-FD sniffer on the board (`Ctrl+C` exits).
- **J-Link register inspection (`JLinkExe -device STM32C552CE -if SWD -speed 4000 -autoconnect 1`):**
  - `mem32 4000a418 1` → `FDCAN1->CCCR` (`bit 7 = TEST`, `bit 8 = FDOE`, `bit 9 = BRSE`; loopback is off when `TEST = 0`).
  - `mem32 4000a440 1` → `FDCAN1->ECR` (`TEC` in bits `[7:0]`, `REC` in bits `[14:8]`).
  - `mem32 4000a444 1` → `FDCAN1->PSR` (`LEC`/`DLEC` last error codes, `TDCV` transmitter delay compensation value).
- **Counter triage:**
  - `tx_exp` rising → TX frames timing out in Libcanard queue (bus stopped or no second node ACKing).
  - `ack` errors rising / `TEC = 128` (`ERROR_PASSIVE`) → CANable interface is down, wrong bitrate, missing transceiver, or swapped `CANH`/`CANL`.
  - `crc` / `bit` / `stuff` errors only in data phase → data bitrate too high for transceiver loop delay or missing 120 Ω termination.
  - `rx_err` rising → malformed Cyphal frame (wrong CAN-FD DLC padding before tail byte or bad multi-frame CRC).
  - `msgq_drops` rising → RX ISR outrunning `cyphal_can` worker thread.

---

## 10. Exit Criteria

- **Phase 0:** `cyphal test` and `cyphal shell_test` pass; `TEC=REC=0`, `O1Heap ok=yes`.
- **Phase A (1M / 2M–4M):** A1–A9 all pass over physical CAN-FD transceivers with zero HW CAN errors.
- **Phase B (Yakut + 4M/8M):** `yakut monitor` shows Node 42 healthy at 1 Hz; single- and multi-frame transfers pass cleanly alongside live CAN-FD shell streaming; 10-minute soak finishes with zero HW errors and zero O1Heap growth.
