# DGPS RTK Surveying Rover Project Specification

**For Cursor AI Development**  
**Author**: Rajanand J (Project Lead)  
**Date**: July 2026  
**Hardware**: ZED-F9P + ESP32 + BNO055 + NTRIP (Survey of India CORS)  
**Goal**: High-accuracy (cm-level) custom surveying rover for high-demand field use.

## Project Overview
Build a professional-grade RTK rover for precise point capture. Focus on **fixed RTK solution**, quality control, tilt compensation via IMU, and full data logging for surveying workflows.

**Key Deliverables**:
- Real-time NTRIP client with VRS support.
- Continuous monitoring of RTK status and metrics.
- Triggered point capture with occupation averaging and QC gates.
- IMU-based pole tilt compensation.
- Comprehensive logging (summary + raw for PPK).
- Configurable via ESP32 (persistent ZED-F9P settings).
- Export friendly for post-processing and GIS.

**Target Accuracy**: 1-2 cm horiz / 2-3 cm vert (fixed RTK, good conditions) with tilt support.

## Hardware Setup
- **GNSS**: u-blox ZED-F9P + high-quality multi-band antenna on 2m surveying pole (precise ARP-to-tip measurement required).
- **Controller**: ESP32 (UART to ZED-F9P, WiFi/Cellular, SD card, optional display/BLE/button).
- **IMU**: BNO055 (rigid mount, calibrated lever arms to antenna and pole tip).
- **Power**: Stable supply with monitoring.
- **Accessories**: Bubble level (backup), SD card for logging.

**Site Best Practices**:
- Clear sky view, minimal multipath.
- Precise centering and HI (antenna height) measurement for every point.

## ZED-F9P Configuration (UBX Protocol)
Use `UBX-CFG-VALSET` (persist to flash/BBR). Initial setup via u-center recommended.

### Core Settings
- **Firmware**: Latest HPG 1.30+.
- **GNSS**: Enable all constellations (GPS L1/L2, GLONASS L1/L2, Galileo E1/E5b, BeiDou B1/B2, QZSS).
- **Dynamic Model**: `CFG-NAVSPG-DYNMODEL = 0` (Portable). Enable static hold for occupations (`CFG-MOT-*`).
- **RTK Mode**: `CFG-NAVHPG-DGNSSMODE` prefer fixed attempts.
- **Correction Age**: Default ~60s (`CFG-NAVSPG-CONSTR_DGNSSTO`).

### Output Messages (1-5 Hz)
- `UBX-NAV-PVT`: Position, velocity, time, **carrSoln** (2 = Fixed), DOP, numSV, diff age, flags.
- Raw data: `UBX-RXM-RAWX` + `SFRBX` for PPK.
- NMEA: GGA (mandatory for VRS), RMC/VTG as needed.

**RTK Status**:
- `carrSoln == 2`: Fixed (record only these for high accuracy).
- `carrSoln == 1`: Float (warning).
- NMEA GGA quality 4 = Fixed, 5 = Float.

**ESP32 Responsibility**: Send configs on boot, parse PVT stream continuously.

## NTRIP Client Requirements
- **Provider**: Survey of India CORS (primary) — register at https://cors.surveyofindia.gov.in. Use VRS mountpoint for best performance (~3cm claimed accuracy).
- **Protocol**:
  - HTTP connection to caster with auth.
  - Send periodic GGA with current approx. position.
  - Receive and forward RTCM 3.x messages (MSM4/7 priority + 1005/1006 base pos + GLONASS biases).
- **Robustness**: Auto-reconnect, timeout handling, age monitoring, fallback to single base if available.

## Point Capture Workflow
1. **Initialization**: Connect NTRIP → Achieve Fixed RTK.
2. **Positioning**: Pole tip on mark → Measure/record HI → Level (or use tilt).
3. **Tilt Compensation (BNO055)**:
   - Read quaternion/Euler angles.
   - Compute 3D lever arm correction from antenna phase center to pole tip.
   - Output both raw antenna position and compensated ground position + tilt metadata.
4. **Observation**: Hold steady for configurable occupation time (5-30s default). Average positions, compute stats.
5. **Quality Gate**:
   - carrSoln == 2
   - numSV >= 12, PDOP < 2.5, correction age < 10s
   - Stable metrics during occupation
6. **Record**:
   - Point ID, GPS timestamp
   - Lat/Lon/Height (WGS84/ITRF), compensated coords
   - Full quality metadata + IMU data + HI
   - Optional: photo link or raw UBX

**UI Trigger**: Physical button or web/BLE command. Auto-log only on pass.

## Data Logging & Export
- **SD Card**: 
  - Summary CSV/JSON per session (points + metadata).
  - Binary UBX raw logs for post-processing.
- **Formats**: GeoJSON, CSV for GIS; prepare for RINEX conversion.
- **Post-Processing**: Support RTKLIB PPK (use SoI RINEX downloads). Datum transforms (ITRF → UTM/local).

## Firmware Architecture (ESP32)
**Recommended Structure**:
- `main.cpp` / setup: Config ZED, connect NTRIP, init IMU/SD.
- Modules:
  - `ubx_comm`: Parsing, config, PVT callback.
  - `ntrip`: Client implementation.
  - `imu_handler`: BNO055 + tilt math.
  - `survey_logic`: State machine, QC, averaging.
  - `data_logger`: File handling.
  - `web_ui` (optional): AsyncWebServer for config/monitoring.
- **Libraries**: ESP32 Arduino or IDF, Wire, SD, WiFi, HTTPClient.

**Key Functions to Implement**:
- `getCurrentQuality()` → returns struct with carrSoln, DOP etc.
- `computeTiltCompensatedPoint()` → vector math.
- `capturePoint()` → guarded by QC.

## Testing Plan
1. Lab: u-center + simulated NTRIP → verify Fixed + parsing.
2. Baseline: Measure known distances/points.
3. Tilt validation: Compare level vs tilted shots.
4. Field: Repeatability, SoI benchmark ties, edge cases (trees, reconnections).
5. PPK cross-check.

## Risks & Mitigations
- Multipath: Antenna choice + site selection.
- NTRIP reliability: Robust client + offline logging fallback.
- IMU accuracy: Factory + field calibration routines.
- Datum: Document transforms clearly.

## References
- u-blox ZED-F9P Integration Manual (UBX-18010802).
- Survey of India CORS documentation.
- RTKLIB docs.
- Standard RTK surveying procedures (occupation, HI measurement, redundancy).

---

**Usage in Cursor**: Paste sections into files as needed. Ask for specific code generation (e.g., "Implement NTRIP client with VRS GGA", "Tilt compensation function", or full project scaffold).

Update this doc as project evolves. For questions or expansions (diagrams, code snippets, .docx version), provide details.