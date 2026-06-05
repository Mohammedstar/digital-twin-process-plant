# Three-Phase Separator Process Digital Twin

[![Standard](https://img.shields.io/badge/Standard-ISA--5.1%20%7C%20OPC--UA-blue.svg)](#standards-and-compliance)
[![Process Control](https://img.shields.io/badge/Control-Closed--Loop%20PID-orange.svg)](#pid-control-loops)

A high-fidelity process simulation and **Digital Twin of a Horizontal Three-Phase Separator Vessel** (Oil, Water, and Gas). 

This project simulates the real-time fluid dynamics inside a separator vessel, executes closed-loop PID control for interface levels and operating pressure, and runs an embedded HTTP SCADA Gateway to stream live data tags.

---

## 🏗️ System Diagram (P&ID representation)

```
                       Inflow Feed (Mixed Fluid)
                                 │
                                 ▼
                     ┌───────────────────────┐             Gas Outlet (Pressure Control Valve)
                     │     Gas Headspace     ├────────────► [ PV-103 ]
                     ├───────────────────────┤
                     │                       │             Oil Outlet (Level Control Valve)
                     │       Oil Phase       ├────────────► [ LV-101 ]
                     ├───────────────────────┤
                     │                       │             Water Outlet (Level Control Valve)
                     │      Water Phase      ├────────────► [ LV-102 ]
                     └───────────────────────┘
```

---

## 📈 Process Physics & PID Control Loops

A three-phase separator uses gravity to settle immiscible liquids (oil and water) and flash off light hydrocarbons (gas). The vessel operates under 3 independent control loops:

### 1. Water Interface Level Control (LV-102)
Maintains the heavy liquid (water) at a low setpoint to prevent water carryover into the oil outlet:
$$\text{Output}_{LV-102} = K_p \cdot e(t) + K_i \int e(t)dt + K_d \frac{de(t)}{dt}$$
- **Setpoint ($SP$):** $0.6$ meters.
- **Process Variable ($PV$):** Water interface level.
- **Manipulated Variable ($MV$):** Water Dump Valve opening (%).

### 2. Oil Level Control (LV-101)
Maintains the total liquid level to maximize retention time for gas separation:
- **Setpoint ($SP$):** $1.2$ meters.
- **Process Variable ($PV$):** Total liquid level.
- **Manipulated Variable ($MV$):** Oil Dump Valve opening (%).

### 3. Gas Pressure Control (PV-103)
Operates as a gas backpressure controller, holding pressure steady inside the vessel to stabilize vapor-liquid equilibrium (VLE):
- **Setpoint ($SP$):** $15.0$ bar.
- **Process Variable ($PV$):** Vessel pressure.
- **Manipulated Variable ($MV$):** Gas backpressure valve opening (%).

---

## 🚀 Key Features

- **Multi-Phase Process Simulator:** Implements dynamic fluid height ($dh/dt$) and gas pressure integration equations based on real inlet feed compositions.
- **Independent PID Control Loops:** High-precision tuning using anti-windup clamping to prevent valve saturation.
- **Live SCADA Gateway:** A lightweight, non-blocking HTTP tag server serves real-time industrial data (JSON format) simulating an OPC-UA gateway interface.

---

## 💻 Installation & Usage

### 1. Running the Simulation
Execute the simulator script:
```bash
python src/digital_twin.py
```

It will run the physical simulation loops, print process parameters, and start the local SCADA gateway server at `http://localhost:5020/tags`.

### 2. SCADA Tag Read (REST Gateway)
While the simulation is running, query the live telemetry tags from another shell, web browser, or custom dashboard:
```bash
curl http://localhost:5020/tags
```

**JSON Output Example:**
```json
{
    "vessel_pressure_bar": 15.02,
    "oil_level_meters": 1.21,
    "water_level_meters": 0.59,
    "inflow_rate_m3h": 302.4,
    "oil_outflow_rate_m3h": 151.2,
    "water_outflow_rate_m3h": 90.7,
    "gas_outflow_rate_m3h": 60.5,
    "oil_valve_position_pct": 60.48,
    "water_valve_position_pct": 36.29,
    "gas_valve_position_pct": 40.05,
    "oil_level_setpoint_m": 1.2,
    "water_level_setpoint_m": 0.6,
    "pressure_setpoint_bar": 15.0
}
```

---

## 🛡️ Standards and Compliance

- **ISA-5.1 (Instrumentation Symbols and Identification):** Follows standard industrial nomenclature for process tags (e.g., LV-101, PV-103).
- **OPC Unified Architecture (OPC UA):** Data structure maps directly to OPC-UA address space node models (Folders: `ProcessTelemetry`, `ControlValves`, `Setpoints`).
- **ISA-75 (Control Valve Sizing Equations):** The simulator incorporates valve throttling curves relative to differential pressure and valve coefficient factors ($C_v$).
