# CSSE4011 Miniproject — Localisation with Data Fusion

A Zephyr RTOS firmware project implementing BLE-based indoor localisation using iBeacon data fusion. The system operates in two roles: a **Base Node** that scans for and manages iBeacon advertisements, and a **Mobile Node** that reports RSSI measurements for position estimation.

## Requirements

- [Zephyr RTOS SDK]
- `west`
- Seeed XIAO BLE Sense (nRF52840) × 2 — mobile node & base node
- M5Stack Core2 (ESP32) × 1 — display

---

## Building & Flashing

### Mobile Node — XIAO BLE Sense (nRF52840)

```bash
# Build
west build -p -b xiao_ble/nrf52840/sense -s mini_project_mobile_node -d mini_project_mobile_node/build

# Flash (UF2 bootloader — double-tap reset to enter bootloader mode first)
west flash --runner uf2 -d mini_project_mobile_node/build
```

### Base Node — XIAO BLE Sense (nRF52840)

```bash
# Build
west build -p -b xiao_ble/nrf52840/sense -s mini_project_base_node -d mini_project_base_node/build

# Flash (UF2 bootloader — double-tap reset to enter bootloader mode first)
west flash --runner uf2 -d mini_project_base_node/build
```

### M5Stack Core2 — ESP32

```bash
# Build
west build -p always -b m5stack_core2/esp32/procpu mini_project_m5core2

# Flash (adjust --esp-device to match your serial port)
west flash --esp-device /dev/cu.usbserial-54780266041 --esp-baud-rate 115200
```

---

## Shell Command Reference

### `ibeacon` Commands

Manage the set of active iBeacon nodes tracked by the base station. Each iBeacon is identified by a single letter **A–M** (13 beacons maximum), corresponding to a fixed entry in the static metadata table.

#### `ibeacon add <ID>`

Adds an iBeacon to the active tracking list.

```
uart:~$ ibeacon add A
Added ibeacon A
```

| Argument | Description |
|----------|-------------|
| `<ID>` | Single letter A–M identifying the iBeacon to add |

- Returns a warning if the iBeacon is already active.
- Thread-safe: protected by `ibeacon_state_mutex`.

---

#### `ibeacon remove <ID>`

Removes an iBeacon from the active tracking list.

```
uart:~$ ibeacon remove A
Removed ibeacon A
```

| Argument | Description |
|----------|-------------|
| `<ID>` | Single letter A–M identifying the iBeacon to remove |

- Prints an error if the specified iBeacon is not currently active.

---

#### `ibeacon view <ID> | -a`

Displays metadata for a specific iBeacon or all active iBeacons.

```
# View a single iBeacon
uart:~$ ibeacon view A
Viewing ibeacon node A details:
BLE Name: Beacon_A
BLE MAC address: AA:BB:CC:DD:EE:FF
BLE major number: 1
BLE minor number: 0
Fixed x coordinate: 1.500000
Fixed y coordinate: 2.000000
Left neighbour BLE name: NONE
Right neighbour BLE name: Beacon_B

# View all active iBeacons
uart:~$ ibeacon view -a
BLE Name: Beacon_A
...
________________________________
BLE Name: Beacon_B
...
________________________________
```

| Argument | Description |
|----------|-------------|
| `<ID>` | Single letter A–M to view a specific iBeacon |
| `-a` | View all currently active iBeacons |

---

### `base` Commands

Control the operating mode of the base node. The base node can operate in three mutually exclusive modes.

#### `base <sniff|localise|idle>`

```
uart:~$ base sniff
Switching to sniffer mode...

uart:~$ base localise
Switching to localise mode...

uart:~$ base idle
Switching to idle mode...
```

| Mode | Description |
|------|-------------|
| `sniff` | Activates raw BLE advertisement scanning (sniffer mode). Stops any active scan and re-initialises the BLE scanner. |
| `localise` | Activates localisation mode. Connects to the mobile node via BLE NUS (Nordic UART Service) and begins receiving RSSI data for position fusion. |
| `idle` | Stops all active scanning. Both sniffer and localisation semaphores are cleared. |

> **Note:** Switching modes automatically stops any active BLE scan before re-initialising.

---

### `nus` Commands

Control the Nordic UART Service (NUS) BLE central connection between the base node and the mobile node. These commands are available when the base is in `localise` mode.

#### `nus send <string>`

Sends a string message to the connected peripheral over NUS.

```
uart:~$ nus send hello
Sent 5 bytes
```

| Argument | Description |
|----------|-------------|
| `<string>` | The message string to transmit to the peripheral |

- Reports the number of bytes sent on success.
- Prints an error code on failure.

---

#### `nus status`

Displays the current NUS connection status.

```
# When connected
uart:~$ nus status
Connected to AA:BB:CC:DD:EE:FF
  NUS TX subscribed: yes
  NUS RX handle:     discovered
  MTU:               247

# When disconnected
uart:~$ nus status
Not connected (scanning)
```

Reported fields:

| Field | Description |
|-------|-------------|
| Connected address | BLE address of the connected peripheral |
| NUS TX subscribed | Whether the central has subscribed to TX notifications |
| NUS RX handle | Whether the RX characteristic has been discovered |
| MTU | Current ATT MTU negotiated for the connection |

---

## Typical Usage Workflow

1. **Flash** the base firmware to one board and the mobile firmware to another.

2. **Add** the iBeacons you want to track:
   ```
   uart:~$ ibeacon add A
   uart:~$ ibeacon add B
   uart:~$ ibeacon add C
   ```

3. **Verify** their metadata:
   ```
   uart:~$ ibeacon view -a
   ```

4. **Switch** the base node into localise mode to connect to the mobile node:
   ```
   uart:~$ base localise
   ```

5. **Check** that the NUS connection is established:
   ```
   uart:~$ nus status
   ```

6. The base node will now receive RSSI packets from the mobile node and perform data fusion to estimate position.

7. To debug raw BLE advertisements, switch to sniffer mode:
   ```
   uart:~$ base sniff
   ```

8. To pause all BLE activity:
   ```
   uart:~$ base idle
   ```