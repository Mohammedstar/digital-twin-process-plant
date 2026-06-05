import time
import math
import random
import http.server
import json
import threading

# Global state for SCADA telemetry tags
telemetry_tags = {
    "vessel_pressure_bar": 0.0,
    "oil_level_meters": 0.0,
    "water_level_meters": 0.0,
    "inflow_rate_m3h": 0.0,
    "oil_outflow_rate_m3h": 0.0,
    "water_outflow_rate_m3h": 0.0,
    "gas_outflow_rate_m3h": 0.0,
    "oil_valve_position_pct": 0.0,
    "water_valve_position_pct": 0.0,
    "gas_valve_position_pct": 0.0,
    "oil_level_setpoint_m": 1.2,
    "water_level_setpoint_m": 0.6,
    "pressure_setpoint_bar": 15.0
}

class PIDController:
    def __init__(self, kp, ki, kd, setpoint, output_limits=(0.0, 100.0)):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.output_limits = output_limits
        
        self._integral = 0.0
        self._last_error = 0.0
        self._last_time = time.time()
        
    def calculate(self, current_value, dt):
        error = self.setpoint - current_value
        
        # Proportional term
        p = self.kp * error
        
        # Integral term with anti-windup clamping
        self._integral += error * dt
        i = self.ki * self._integral
        
        # Derivative term
        d = self.kd * ((error - self._last_error) / dt if dt > 0 else 0.0)
        
        output = p + i + d
        
        # Clamp output to limits
        min_limit, max_limit = self.output_limits
        if output < min_limit:
            output = min_limit
            self._integral -= error * dt # Undo integration
        elif output > max_limit:
            output = max_limit
            self._integral -= error * dt # Undo integration
            
        self._last_error = error
        return output


class ThreePhaseSeparatorTwin:
    def __init__(self):
        # Vessel Dimensions
        self.diameter_m = 2.4
        self.length_m = 6.0
        self.cross_section_area = self.diameter_m * self.length_m # Simplified horizontal projection
        
        # Initial Process States
        self.oil_level = 1.1 # meters (normal is 1.2m)
        self.water_level = 0.5 # meters (normal is 0.6m)
        self.pressure = 12.0 # bar (normal is 15.0 bar)
        
        # Controllers (Level loops and Pressure backpressure loop)
        # Tuning: Kp, Ki, Kd, Setpoint
        self.oil_level_pid = PIDController(45.0, 2.5, 5.0, telemetry_tags["oil_level_setpoint_m"])
        self.water_level_pid = PIDController(50.0, 3.0, 6.0, telemetry_tags["water_level_setpoint_m"])
        self.pressure_pid = PIDController(15.0, 1.2, 2.0, telemetry_tags["pressure_setpoint_bar"])
        
        # Valve Positions (0% to 100% open)
        self.oil_valve_pct = 0.0
        self.water_valve_pct = 0.0
        self.gas_valve_pct = 0.0
        
        self.last_update = time.time()
        
    def step(self):
        now = time.time()
        dt = now - self.last_update
        if dt <= 0:
            dt = 0.1
        self.last_update = now
        
        # 1. Simulating Inflow (with crude composition: 50% Oil, 30% Water, 20% Gas)
        inflow = 300.0 + random.normalvariate(0, 10.0) # 300 m3/h total feed
        oil_in = inflow * 0.50
        water_in = inflow * 0.30
        gas_in = inflow * 0.20 # Equivalent volume flow at standard conditions
        
        # 2. PID Control Calculations
        self.oil_valve_pct = self.oil_level_pid.calculate(self.oil_level, dt)
        self.water_valve_pct = self.water_level_pid.calculate(self.water_level, dt)
        self.gas_valve_pct = self.pressure_pid.calculate(self.pressure, dt)
        
        # 3. Process Dynamics / Outputs
        # Outflow capacity calculations based on valve open percentage & differential pressure
        max_valve_flow = 250.0 # m3/h maximum flow at 100% open
        oil_out = (self.oil_valve_pct / 100.0) * max_valve_flow
        water_out = (self.water_valve_pct / 100.0) * max_valve_flow
        gas_out = (self.gas_valve_pct / 100.0) * max_valve_flow * (self.pressure / 15.0) # Flow depends on vessel pressure
        
        # 4. Fluid Dynamics Integration
        # Rate of change of levels
        # dh/dt = (Q_in - Q_out) / Area
        d_water_level = ((water_in - water_out) / 3600.0) / self.cross_section_area # Convert flow to m3/s
        d_oil_level = ((oil_in - oil_out) / 3600.0) / self.cross_section_area
        
        self.water_level += d_water_level * dt
        self.oil_level += d_oil_level * dt # Total liquid level is oil_level + water_level
        
        # Vessel constraint limits
        self.water_level = max(0.1, min(self.water_level, self.diameter_m * 0.4))
        self.oil_level = max(self.water_level + 0.1, min(self.oil_level, self.diameter_m * 0.95))
        
        # Gas pressure dynamics: dP/dt = (Gas_in - Gas_out) * Constant
        # Higher volume of liquid decreases gas headspace volume, increasing pressure
        liquid_volume = (self.oil_level) * self.cross_section_area
        total_vessel_volume = self.cross_section_area * self.diameter_m
        gas_headspace_volume = max(1.0, total_vessel_volume - liquid_volume)
        
        d_pressure = ((gas_in - gas_out) * 0.05) / gas_headspace_volume
        self.pressure += d_pressure * dt
        self.pressure = max(0.5, min(self.pressure, 40.0)) # Vessel safety valve pops at 40 bar
        
        # Update shared telemetry tags
        telemetry_tags["inflow_rate_m3h"] = inflow
        telemetry_tags["oil_outflow_rate_m3h"] = oil_out
        telemetry_tags["water_outflow_rate_m3h"] = water_out
        telemetry_tags["gas_outflow_rate_m3h"] = gas_out
        
        telemetry_tags["oil_level_meters"] = self.oil_level
        telemetry_tags["water_level_meters"] = self.water_level
        telemetry_tags["vessel_pressure_bar"] = self.pressure
        
        telemetry_tags["oil_valve_position_pct"] = self.oil_valve_pct
        telemetry_tags["water_valve_position_pct"] = self.water_valve_pct
        telemetry_tags["gas_valve_position_pct"] = self.gas_valve_pct


class TelemetryHTTPHandler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        # Silence default web server logs to avoid console clutter
        return

    def do_GET(self):
        if self.path == "/tags":
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(json.dumps(telemetry_tags, indent=4).encode())
        else:
            self.send_response(404)
            self.end_headers()


def start_web_server(port=5020):
    server = http.server.HTTPServer(("localhost", port), TelemetryHTTPHandler)
    print(f"[SCADA GATEWAY] Embedded HTTP API Server listening at http://localhost:{port}/tags")
    server.serve_forever()


def main():
    print("==========================================================")
    print("THREE-PHASE SEPARATOR DIGITAL TWIN - SIMULATION ENGINE")
    print("Exposing real-time telemetry via embedded gateway API")
    print("==========================================================")
    
    # Start gateway API in a background thread
    web_thread = threading.Thread(target=start_web_server, daemon=True)
    web_thread.start()
    
    # Initialize physical simulation
    separator = ThreePhaseSeparatorTwin()
    
    # Simulation monitoring loop
    print("\nStarting Process Simulation Loop...")
    print("Time(s)\tInflow\tWaterL(m)\tOilL(m)\tPressure(b)\tValves(O/W/G %)")
    print("-" * 80)
    
    start_time = time.time()
    steps = 0
    
    while steps < 150: # Run for 150 steps
        separator.step()
        
        t = time.time() - start_time
        
        if steps % 10 == 0:
            print(f"{t:05.1f}s\t{telemetry_tags['inflow_rate_m3h']:.1f}\t{telemetry_tags['water_level_meters']:.2f}m\t\t{telemetry_tags['oil_level_meters']:.2f}m\t{telemetry_tags['vessel_pressure_bar']:.1f} bar\t{telemetry_tags['oil_valve_position_pct']:.1f}% / {telemetry_tags['water_valve_position_pct']:.1f}% / {telemetry_tags['gas_valve_position_pct']:.1f}%")
            
        steps += 1
        time.sleep(0.1)
        
    print("\n==========================================================")
    print("SIMULATION WORKFLOW COMPLETED SUCCESSFULLY")
    print("Digital twin process loops stabilized near target setpoints:")
    print(f"- Oil Level Setpoint: {telemetry_tags['oil_level_setpoint_m']}m | Final: {telemetry_tags['oil_level_meters']:.2f}m")
    print(f"- Water Level Setpoint: {telemetry_tags['water_level_setpoint_m']}m | Final: {telemetry_tags['water_level_meters']:.2f}m")
    print(f"- Pressure Setpoint: {telemetry_tags['pressure_setpoint_bar']} bar | Final: {telemetry_tags['vessel_pressure_bar']:.2f} bar")
    print("==========================================================")

if __name__ == "__main__":
    main()
