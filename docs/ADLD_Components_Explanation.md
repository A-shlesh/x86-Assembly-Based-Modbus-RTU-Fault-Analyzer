# ADLD & CO Components Used in the Modbus RTU Fault Analyzer (8086)

**Course:** Applied Digital Logic Design and Computer Organization (`CS234AI`)  
**Source File:** [src/modbus.asm](../src/modbus.asm)  

---

## 1. Hardware vs. Software Perspective

This project connects **Applied Digital Logic Design (ADLD)** and **Computer Organization (CO)** in two complementary ways:

1. **8086 CPU Hardware Components (Physical):** On an 8086, every instruction uses these hardware blocks (we run it in an emulator, DOSBox)—the **ALU**, **General/Index/Segment Registers**, **Flag Register**, **Instruction Queue**, **Address Adder**, and the **Time-Multiplexed Bus (`AD0–AD15`)**.
2. **ADLD Logic Blocks Implemented in Software:** Because this is an 8086 software project (no external discrete logic ICs), combinational and sequential blocks from the syllabus—**Multiplexers (MUX), Decoders, Priority Encoders, Magnitude Comparators, Shift Registers (LFSR), Counters, Flip-Flop Status Flags, and Finite State Machines (FSM)**—are done by 8086 assembly procedures that **work like** those blocks.

---

## 2. Multiplexers (MUX) — *How & Why*

A **Multiplexer** selects **one of many inputs** based on a **selector signal**.

### A. In 8086 Hardware
- **Time-Multiplexed Address/Data Bus (`AD0–AD15`):** On the 8086 chip, the same 16 pins carry the lower 16 address bits (`A0–A15` during T1) and then the 16-bit data (`D0–D15` during T2–T4), to reduce the pin count. The upper 4 address bits use separate pins (`A16–A19`, shared with status signals), giving 20 address lines and 1 MB of memory. The **ALE (Address Latch Enable)** signal drives an external **74LS373 latch** to hold the address while the bus switches to data. Every read from `trace_t1`..`trace_t8` or `file_buf` uses this multiplexed bus cycle.
- **Internal ALU Input Selection:** Instruction addressing modes (`[SI]`, `[BX+SI]`, `[DI-2]`, immediate) internally multiplex which register or memory operand enters the ALU.

### B. In Our Assembly Software ([src/modbus.asm](../src/modbus.asm))

| MUX Pattern | Selector Input | Data Inputs | Where in Code | Why Used |
|---|---|---|---|---|
| **2:1 String MUX** | `ZF` from `CMP AX, 0CDC5h` | `msg_crc_ok` vs `msg_crc_bad` | `INIT` | Chooses `PASS` or `FAIL` banner cleanly with one `PRINT_STR` call. |
| **2:1 Direction MUX** | `BH` (`0` = Master, `1` = Slave) | `msg_master` (`" (M): "`) vs `msg_slave` (`" (S): "`) | `UPDATE_COUNT` | Formats Master/Slave direction dynamically without duplicating print logic. |
| **8:1 / N:1 String MUX** | `CL` (`0..7`) | Back-to-back `$`-terminated strings (`class_names`, `total_names`, `test_titles`) | `PRINT_NTH` | Acts as a multi-input text MUX—skips `CL` strings and routes the selected string to `INT 21h AH=09h`, avoiding assembler-dependent `DW OFFSET` pointer tables. |
| **Trace Source MUX** | User menu key (`'1'..'8'` vs `'F'`) | Embedded `.DATA` traces (`trace_t1`..`trace_t8`) vs external `file_buf` (`TRACE.BIN`) | `MAIN` (`START_TEST` vs `LOAD_FILE`) | Feeds one shared analyzer pipeline (`RESET_STATE` → `NEXT_REC`) regardless of where bytes came from. |
| **8:1 Colour MUX** | `BL` (`0..7`) | `class_colors` (green, yellow or red for each result) | `PRINT_COLOR` | Picks the text colour for the result when colours are on (`C` key). |

---

## 3. Registers, Shift Registers & Memory Buffers — *How & Why*

### A. 8086 Hardware Registers Used

| Register(s) | Category | Role in [src/modbus.asm](../src/modbus.asm) | Why Chosen |
|---|---|---|---|
| **`AX` (`AH`, `AL`)** | 16-bit Accumulator | Holds the running **16-bit CRC** in `CRC16`; holds byte/direction in `READ_EVENT`; holds quotient/remainder in `PRINT_NUM`; holds DOS function codes (`AH=01h/02h/09h/3Dh/3Fh/3Eh/4Ch`). | `DIV` and `INT 21h` always use it, and it suits `XOR AL, [SI]` / `SHR AX, 1` in the CRC. |
| **`BX` (`BH`, `BL`)** | Base Register | `BL` counts **8 bits/byte** in `CRC16`; `BX` holds base address `OFFSET frame_buf` for `[BX+SI]` in `DECODE_FUNC`; holds `10` divisor in `PRINT_NUM`; holds DOS file handle in `LOAD_FILE`; `BL`/`BH` pass class/direction to `UPDATE_COUNT`. | The base register for data in `DS`, so `[BX+SI]` works. (`BP` can also be a base, but it uses the stack segment by default.) |
| **`CX` (`CH`, `CL`)** | Count Register | Byte count for `CRC16` (`LOOP CRC_BYTE`); clears 8 words in `CLEAR_COUNTS`; counts pushed digits in `PRINT_NUM`; `CL` selects string index in `PRINT_NTH` and trace index in `FIND_TRACE`. | `LOOP` always uses it: it subtracts 1 from `CX` and jumps if `CX` is not zero. |
| **`DX`** | Data Register | Holds inter-byte gap ticks in `READ_EVENT`, `FRAME_PARSER`, `CHECK_TIMING`; holds string/buffer offset (`DS:DX`) for `INT 21h`; holds upper dividend word (`0`) before `DIV BX`. | Required by `INT 21h` I/O calls and 16-bit `DIV`. |
| **`SI`** | Source Index | Walks 4-byte trace records (`ADD SI, 4`) in `READ_EVENT` and `FIND_TRACE`; scans frame bytes in `CRC16`; walks `$`-strings in `PRINT_NTH`; acts as byte offset `1`/`2` in `MOV AL, [BX+SI]`. | Designed for memory source indexing (`[SI]`, `[SI+1]`, `[BX+SI]`). |
| **`DI`** | Destination Index | Indexes `frame_buf[DI]` when writing incoming bytes in `FRAME_PARSER`; points to end of frame (`[DI-2]`) for CRC check; indexes `counts[]` in `CLEAR_COUNTS` and `UPDATE_COUNT`. | Designed for destination buffer indexing. |
| **`SP`** | Stack Pointer | Managed automatically by `CALL`, `RET`, `PUSH`, `POP` across `.STACK 200h`. | Preserves caller registers across nested subroutine calls (e.g., `MATCH_REPLY` → `UPDATE_COUNT` → `PRINT_NUM`). |
| **`CS`, `DS`, `SS`** | Segment Registers | Separate 64 KB segments for `.CODE`, `.DATA`, and `.STACK`. | Keeps code, data and stack apart. |
| **`IP`** | Instruction Pointer | Points to the next instruction; changed by jumps, `CALL` and `RET`. | Every program uses it automatically. |
| **`BP`, `ES`** | Base Pointer, Extra Segment | Not used by our code. | We did not need them. Together with the registers above, that makes all **14 registers**. |
| **Flags (`CF`, `ZF`)** | Status Register | `CF` captures the shifted-out LSB in `CRC16` (`SHR AX, 1`) and signals end-of-trace (`STC`/`CLC`) or DOS file errors (`JC LF_ERR`). `ZF` controls equality branches (`JE`/`JNE`/`JZ`). | Eliminates extra boolean variables for bit shifts and error flags. |

### B. 16-Bit Shift Register / LFSR (`CRC16`)
In digital hardware, Modbus CRC-16 is built using a **16-bit Linear Feedback Shift Register (LFSR)** with D flip-flops and XOR taps for the reversed polynomial `0xA001` (`x^16 + x^15 + x^2 + 1`).

In `CRC16`:
1. **`MOV AX, 0FFFFh`** initializes all 16 flip-flops to `1`.
2. **`XOR AL, [SI]`** loads/mixes the next byte into the low 8 stages.
3. **`SHR AX, 1`** shifts the 16-bit register right by 1 bit; bit 0 drops into **Carry Flag (`CF`)**.
4. **`JNC CRC_NOXOR` / `XOR AX, 0A001h`** applies the XOR feedback taps **only when `CF = 1`**, matching the hardware feedback gate.

`MAIN` skips the CRC check when the length check (`CHECK_LENGTH`) has already failed, because a frame that is too short has no usable CRC.

### C. Flip-Flop Status Flags & RAM Buffers (`.DATA`)
- **1-bit State / Latch Flags:** `color_on` (colours on or off), `p_mode`, `bad_gap`, `pend_flag`, `end_flag`, `f_malformed`, `f_crc`, `f_timeout`, `f_late`, `f_exception`, `f_unmatched` behave like **1-bit D flip-flops** latching test results until the next frame resets them.
- **Data Segment RAM Buffers:** `frame_buf` (`256` bytes) holds the active Modbus frame; `file_buf` (`4096` bytes) holds up to `1023` records loaded from `TRACE.BIN`.

---

## 4. Magnitude Comparators — *How & Why*

A **Magnitude Comparator** determines whether `A < B`, `A = B`, or `A > B`. In 8086 assembly, `CMP A, B` subtracts `B` from `A` inside the ALU and updates `CF`/`ZF`, followed by unsigned branch instructions (`JB`, `JBE`, `JE`, `JA`, `JAE`).

| Procedure | Values Compared | Condition & Meaning |
|---|---|---|
| **`FRAME_PARSER`** | `ev_gap` (`DX`) vs `3`, `6`, `7` | `≤ 3` same frame; `4–6` bad gap; `≥ 7` new frame |
| **`FRAME_PARSER`** | `frame_len` (`DI`) vs `256` | `DI ≥ 256` prevents buffer overflow while still counting total length |
| **`CHECK_LENGTH`** | `frame_len` vs `4` and `256` | `< 4` or `> 256` sets `f_malformed = 1` |
| **`CHECK_TIMING`** | `first_gap` (`DX`) vs `1745` (`TIMEOUT_TICKS`), `175` (`LATE_TICKS`) | `> 1745` → timeout; `176..1745` → late reply; `≤ 175` → on time |
| **`MAIN`** | Computed CRC (`AX`) vs `[DI-2]` | Inequality sets `f_crc = 1` |
| **`MATCH_REPLY`** | `frame_buf[0]` vs `pend_addr`, masked `frame_buf[1]` vs `pend_func` | Mismatch sets `f_unmatched = 1` |

**Why:** Modbus RTU defines frame boundaries by silence (`1.5` and `3.5` character times) and frame size (`4–256` bytes). The late (`175`) and timeout (`1745`) limits are **our own choice**, about 100 ms and 1 second at 9600 baud. All of these are unsigned comparisons.

---

## 5. Decoders & Priority Encoder — *How & Why*

### A. Decoders
A **Decoder** converts an N-bit input code into one specific active output/path:

1. **Menu Command Decoder (`MAIN`):** Decodes the ASCII key in `AL` (`'Q'/'q'`, `'A'/'a'`, `'F'/'f'`, `'C'/'c'`, `'1'..'8'`) into the matching execution routine, ignoring invalid keys.
2. **Modbus Function-Code Decoder (`DECODE_FUNC`):**
   - Reads `frame_buf[1]` via based-indexed addressing (`MOV BX, OFFSET frame_buf`, `MOV SI, 1`, `MOV AL, [BX+SI]`).
   - Tests bit 7 (`TEST AL, 80h`) to separate normal requests/replies (`03h`, `06h`) from exception replies (`83h`, `86h`, masking off bit 7 via `AND AL, 7Fh`).
   - Decodes the expected packet length (`5` for exceptions, `8` for `03` request / `06` request & reply, `5 + byte_count` for `03` reply) and sets `f_malformed = 1` if unsupported or length mismatches.
3. **Counter Address Decoder (`UPDATE_COUNT`):** Converts a 3-bit class code `BL` (`0..7`) into a byte offset (`SHL AX, 1`) to increment the corresponding 16-bit word inside `counts[0..7]`.

### B. 8-to-3 Priority Encoder (`CLASSIFY_ERROR`)
In digital logic, a **Priority Encoder** (like IC 74148) accepts multiple active request inputs and outputs the binary code of the **highest-priority active line**.

A single bad Modbus frame can fail multiple checks at once (for example, a frame cut by a bad gap will usually fail the length check too). `CLASSIFY_ERROR` works like an **8-to-3 priority encoder** so each frame gets **one** deterministic verdict (`0..7`), checking highest-priority flags first:

```text
Priority 1 (Highest): bad_gap = 1      -> CLS_TIMING    (1)
Priority 2:           f_malformed = 1  -> CLS_MALFORMED (2)
Priority 3:           f_crc = 1        -> CLS_CRC       (3)
Priority 4:           f_timeout = 1    -> CLS_TIMEOUT   (4)
Priority 5:           f_exception = 1  -> CLS_EXCEPTION (5)
Priority 6:           f_unmatched = 1  -> CLS_UNMATCHED (6)
Priority 7:           f_late = 1       -> CLS_LATE      (7)
Default (none set):                    -> CLS_OK        (0)
```

---

## 6. Counters & Synchronous Sequential Network (FSM) — *How & Why*

### A. Counters
- **Event / Up-Counters (`INC`):** `frame_no` (frame sequence number), `frame_len` (bytes in current frame), `total_frames`, and `counts[0..7]` (per-fault tallies).
- **Modulo-8 Bit Counter (`BL` in `CRC16`):** Initializes `BL = 8`, decrements with `DEC BL`, and loops with `JNZ CRC_BIT` for 8 clock-like bit shifts per byte.
- **Down-Counters (`CX` + `LOOP`):** Used in `CLEAR_COUNTS` (`CX = 8`), `CRC16` (`CX = byte_count`), and `PRINT_NUM` (`CX = pushed decimal digits`).

### B. Finite State Machine (`FRAME_PARSER`)
In Unit III, **Synchronous Sequential Networks** store state in flip-flops and transition on each input event. `FRAME_PARSER` is a 2-state FSM driven by `p_mode` (state flip-flop) and `ev_gap` (input):

```mermaid
stateDiagram-v2
    [*] --> Collecting : "p_mode = 0"
    Collecting --> Collecting : "gap 0..3 (append byte) OR frame_len == 0 (start frame)"
    Collecting --> Collecting : "gap 7+ (close frame, AL=1, reprocess byte)"
    Collecting --> Ignoring : "gap 4..6 (bad_gap=1, close as timing error, AL=2)"
    Ignoring --> Ignoring : "gap < 7 (drop byte, AL=0)"
    Ignoring --> Collecting : "gap 7+ (p_mode=0, start new frame)"
```

**Why:** If a 4–6 tick glitch breaks a frame mid-transmission, the remaining corrupted tail bytes must not accidentally form a fake valid frame. Switching to `Ignoring` (`p_mode = 1`) until a clean `7+` tick inter-frame silence guarantees clean resynchronization.

Additionally, `pend_flag` (`0` = idle, `1` = waiting for slave reply) acts as a second 1-bit state machine across frames in `MAIN` and `MATCH_REPLY`.

---

## 7. ALU Operations, Addressing Modes, Stack & Software Interrupts

### A. ALU Arithmetic & Division
- **Modulo-2 Polynomial Division (`CRC16`):** `XOR` and `SHR` execute bitwise arithmetic without carries.
- **Binary-to-Decimal Conversion (`PRINT_NUM`):** Repeatedly divides `AX` by `10` (`MOV BX, 10`, `DIV BX`), pushing remainders (`DX`) onto the stack and popping them in reverse order as ASCII digits (`ADD DL, '0'`).
- **Bitwise Masking & Shifts:** `TEST AL, 80h` (check exception bit), `AND AL, 7Fh` (strip exception bit), `AND AX, 0FFFCh` (align byte count to 4-byte record boundary in `LOAD_FILE`), `SHL AX, 1` (multiply class index by 2).

### B. 8086 Addressing Modes We Use (Unit IV)

| Addressing Mode | Example in [src/modbus.asm](../src/modbus.asm) | Purpose |
|---|---|---|
| **Immediate** | `MOV AX, 0FFFFh`, `MOV BX, 10` | Constants, polynomial, divisor |
| **Register** | `MOV BL, AL`, `MOV BX, AX` | Fast register-to-register transfers |
| **Direct** | `MOV frame_len, 0`, `INC total_frames` | Accessing `.DATA` state variables |
| **Register Indirect** | `MOV AL, [SI]`, `XOR AL, [SI]` | Walking trace records and CRC buffer |
| **Register Relative** | `MOV AH, [SI+1]`, `MOV DX, [SI+2]`, `CMP AX, [DI-2]` | Reading fields inside a 4-byte record or trailing 2-byte CRC |
| **Indexed** | `MOV frame_buf[DI], AL` | Writing incoming byte at buffer index `DI` |
| **Based-Indexed** | `MOV AL, [BX+SI]`, `MOV BL, [BX+SI]` | Reading function code (`SI=1`) and byte count (`SI=2`) in `DECODE_FUNC` |
| **Stack** | `PUSH AX`, `POP SI`, `CALL`, `RET` | Register preservation & nested subroutines |

### C. Software Interrupts (Unit V)
The program calls DOS and BIOS services with `INT`. These are **software interrupts**: our program asks for the service. It is not interrupt-driven I/O, where a device interrupts the CPU.

User and file I/O uses **`INT 21h` (DOS)**:
- `AH = 01h`: Read menu key from keyboard (with echo).
- `AH = 02h` / `AH = 09h`: Print single character / `$`-terminated string to screen.
- `AX = 3D00h`, `AH = 3Fh`, `AH = 3Eh`: Open, read, and close external `TRACE.BIN`.
- `AX = 4C00h`: Terminate cleanly to DOS.

Colours use **`INT 10h` (BIOS video)**:
- `AH = 09h`: In `PRINT_COLOR`, writes a character with a colour.

---

## 8. Quick Viva Summary

> **If asked: *"Where are MUX, Registers, Comparators, Decoders, and FSMs in your 8086 project?"***
> - **Hardware level:** 8086 uses `AD0–AD15` time-multiplexed bus (`ALE` + `74LS373`), 16-bit registers (`AX–DX`, `SI`, `DI`, `SP`), segments (`CS`, `DS`, `SS`), `ALU`, and flags (`CF`, `ZF`).
> - **Software level:**
>   - **MUX:** `PRINT_NTH` (N:1 string MUX), `UPDATE_COUNT` (2:1 `(M)`/`(S)` MUX), `INIT` (2:1 `PASS`/`FAIL` MUX).
>   - **Shift Register:** `CRC16` (`AX` shifted via `SHR AX, 1` with `CF`-gated `XOR AX, 0A001h`).
>   - **Comparators:** `FRAME_PARSER` (`3`, `6`, `7`), `CHECK_LENGTH` (`4`, `256`), `CHECK_TIMING` (`175`, `1745`).
>   - **Decoder & Priority Encoder:** `DECODE_FUNC` (function + length decoder) and `CLASSIFY_ERROR` (8-to-3 priority encoder).
>   - **FSM & Counters:** `FRAME_PARSER` (`p_mode` 2-state FSM) and `frame_no`, `frame_len`, `counts[]`, `CX`/`BL` counters.
