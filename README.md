# NIX labs NIX+ Module Firmware

This repository contains the ESPHome firmware and custom components for the **NIX labs NIX+ WiFi Module**, an ESP32-C3 based network bridge connecting NIX labs Nixie clocks (**NIX4** and **NIX6**) to Home Assistant, ESPHome, and internet time sync.

## Documentation

For setup guides, web interface operation, Home Assistant integration, and advanced customisation:

- **[NIX+ User Documentation](https://docs.nixlabs.com.au/nixplus)**

## Supported Clocks

The NIX+ module automatically identifies the attached base clock CPU (PIC32) and its digit configuration:

- **NIX4 / NIX4-B**: 4-digit Nixie Clock
- **NIX6 / NIX6-B**: 6-digit Nixie Clock

## Repository Structure

- **[nix_plus.yaml](nix_plus.yaml)**: Main entry point for standard users and Home Assistant ESPHome Dashboard adoption (pulls remote packages from GitHub).
- **[nix_plus_factory.yaml](nix_plus_factory.yaml)**: Entry point for factory releases and local development (uses local packages, offline Web UI assets, and Improv provisioning).
- **[packages/](packages/)**: Modular ESPHome YAML configuration blocks:
  - [`nix_plus_core.yaml`](packages/nix_plus_core.yaml): ESP32-C3 board definitions (`esp32-c3-devkitm-1` / `esp-idf`), fallback AP hotspot, Web UI sorting groups, UART bus (`GPIO0` TX / `GPIO1` RX @ `115200` baud), and system buttons.
  - [`nix_plus_update.yaml`](packages/nix_plus_update.yaml): Managed HTTP OTA updates from `https://assets.nixlabs.com.au/nix_plus/firmware/manifest.json` (used by factory builds).
  - [`nix_plus_time.yaml`](packages/nix_plus_time.yaml): SNTP internet time synchronisation, base clock RTCC synchronisation, manual time setting, and IP geolocation auto-timezone detection.
  - [`nix_plus_clock.yaml`](packages/nix_plus_clock.yaml): Universal `nix_plus` component, Nixie tube display power/brightness, RGB backlight colour selection and autonomous hardware cycle effects, sensors (`Ambient Light`, `Temperature`, `Night Mode`, `Clock Model`), `Auto Brightness` switch, and buzzer control.
  - [`nix_plus_inputs.yaml`](packages/nix_plus_inputs.yaml): Timer controls (duration, start/pause/resume/stop) and display override controls (number display, date/temperature screen switching).
- **[components/nix_plus/](components/nix_plus/)**: Custom C++ ESPHome component (`__init__.py`, `nix_plus.h`, `nix_plus.cpp`) driving bidirectional serial communication with the base clock PIC32.
- **[components/improv_serial/](components/improv_serial/)**: Improv Serial provisioning component over UART.
- **[static/](static/)**: Custom Web UI JavaScript (`www.js`), background assets, and timezone JSON files embedded in factory builds for offline operation.

## Extending & Customising the Firmware

You can customise your NIX+ module by adopting it into your own ESPHome Dashboard or by building from local source.

### Core Settings (`substitutions`)

Modify the `substitutions` block at the top of [`nix_plus.yaml`](nix_plus.yaml):

- `name`: Network hostname (default `"nix-plus"`).
- `friendly_name`: Display name in Home Assistant and the Web UI (default `"NIX labs NIX+"`).
- `time_zone`: Fallback POSIX timezone string used if IP geolocation auto-detection fails (default `"AEST-10"`).

### Customising Packages

[`nix_plus.yaml`](nix_plus.yaml) imports the modular files from [`packages/`](packages/) directly from GitHub. To extend the firmware:

- **Add your own entities or automations** in your adopted ESPHome YAML alongside the remote packages. You can call methods on `id(nix_clock)` from lambdas—such as `display_value(val, duration)`, `clear_display_override()`, `show_date_screen()`, `show_temperature_screen()`, `start_timer(h, m, s)`, `pause_timer()`, `resume_timer()`, `stop_timer()`, and `beep(count)` (see [`packages/nix_plus_clock.yaml`](packages/nix_plus_clock.yaml) and [`packages/nix_plus_inputs.yaml`](packages/nix_plus_inputs.yaml) for examples).
- **Modify built-in behaviour** by cloning this repository and switching to local `!include` paths (as in [`nix_plus_factory.yaml`](nix_plus_factory.yaml)) so you can edit individual files under `packages/` or `components/nix_plus/`.

## Hardware & Pin Configuration

| Function | Pin | Notes |
| :--- | :--- | :--- |
| **UART TX** | `GPIO0` | Connected to PIC32 RX @ `115200` baud |
| **UART RX** | `GPIO1` | Connected to PIC32 TX @ `115200` baud |
| **Debug Logger** | `UART0` (`GPIO21`/`GPIO20`) | Standard USB-Serial debug output |

*Note: Hardware uses a custom ESP32-C3 board (configured in ESPHome using the `esp32-c3-devkitm-1` board profile with the `esp-idf` framework). Further hardware details will be added in a future update.*

## License

This project is licensed under the **GNU General Public License v3.0 (GPLv3)**.

You are free to use, modify, and distribute the code and precompiled firmware. Any distributed derivative works (including compiled binaries) must also be released under the GPLv3.
