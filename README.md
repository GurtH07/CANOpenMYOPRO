# ESP32 + Maxon EPOS4 CANopen Controller

Interactive CANopen (CiA 301 / CiA 402) motor controller running on an **ESP32** using **ESP-IDF v6.1** (`esp_twai.h`) and an **Adafruit CAN Pal** transceiver (`TJA1051T/3`) to control a **Maxon EPOS4 Compact 50/5 CAN** drive.

## Project Origin & Credits
- **Project Scaffolding & CANopen/DS402 Client:** Based on the [ESP++ (`espp`)](https://github.com) CANopen component example (`espp::CanopenClient` and `espp::Ds402Drive`).
- **ESP-IDF v6.1 TWAI Integration, Mechanical Scaling & Serial CLI:** Built with AI assistance (Google Gemini) for `esp_twai.h` and Maxon EPOS4 profile position/velocity control. (AI assistance also used in generation of README document)

---

## Hardware Wiring

| ESP32 Pin | Adafruit CAN Pal | Maxon EPOS4 (`X11`) | Notes |
| :--- | :--- | :--- | :--- |
| **`3V3`** | **`Vcc`** | — | Uses CAN Pal's built-in 5V charge pump |
| **`GND`** | **`GND`** | **Pin 3 (`GND`)** | Shared common ground |
| **`D25` (GPIO 25)** | **`TX`** | — | CAN Transmit |
| **`D26` (GPIO 26)** | **`RX`** | — | CAN Receive |
| — | **`H`** | **Pin 1 (`CAN high`)** | Differential CAN High |
| — | **`L`** | **Pin 2 (`CAN low`)** | Differential CAN Low |
| — | **`SLNT`** | — | Leave unconnected (Normal mode) |

### Bus Termination & EPOS4 DIP Switches (`SW1`)
- **Termination:** Set the Adafruit CAN Pal onboard termination switch to **`ON`** and EPOS4 `SW1` Switch 7 to **`ON`** (`~60 Ω` across `H` and `L`).
- **EPOS4 `SW1` Configuration:**
  - **Switch 1:** `ON` (`Node-ID = 1`)
  - **Switches 2–5:** `OFF`
  - **Switch 6:** `OFF` (Fixed bitrate = `250 kbit/s` via object `0x2001 = 3`)
  - **Switch 7:** `ON` (`120 Ω` termination enabled)
  - **Switch 8:** `OFF` (Standard logic input level)

---

## Prerequisites & Setup
1. **ESP-IDF v6.1 (or v6.0+):** Install via the Espressif ESP-IDF Windows Installer (required for `esp_twai.h`).
2. **USB Serial Driver:** Install Silicon Labs CP210x or WCH CH340 VCP drivers if the ESP32 COM port does not appear in Device Manager.
3. **VS Code (Optional):** Install the **Espressif IDF** extension (`espressif.esp-idf-extension`) if building from VS Code instead of PowerShell.
4. **Managed Components:** `espp__canopen` and `espp__logger` are automatically downloaded by the ESP-IDF Component Manager from `main/idf_component.yml` on first build.

---

## Build, Flash & Run
Open the **ESP-IDF v6.1 PowerShell** terminal, navigate to the project folder, and run (replacing `COM5` with your ESP32's COM port):

```powershell
idf.py -p COM5 flash monitor
```

### Interactive Serial Commands
Once connected, type commands at the `>` prompt and press **Enter**:
- `v <rpm>` — Spin at velocity in rpm (e.g., `v 1500` or `v -1000`, `v 0` to stop)
- `a <deg>` — Move relative angle in degrees (e.g., `a 90` or `a -180`)
- `p <deg>` — Move to absolute angle in degrees (e.g., `p 0`)
- `s` — Stop and disable motor
- `e` — Re-enable motor

### Mechanical Ratios (`main/canopen_example.cpp`)
- `GEARBOX_RATIO = 15.625` (`125/8` Maxon planetary gearhead)
- `MOTOR_PULLEY_TEETH = 36.0`
- `SHAFT_PULLEY_TEETH = 36.0` *(Update to match the driven shaft pulley tooth count once the belt is installed)*
