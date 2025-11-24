# AI-Based Traffic Optimization - SUMO Simulation

This version integrates with SUMO (Simulation of Urban MObility) for realistic traffic simulation with AI-driven signal control.

## Features

- **Real SUMO Integration**: Uses TraCI to control traffic lights in a live SUMO simulation
- **Priority-Based Control**: Highway > Connector > City > Village road priorities
- **Emergency Detection**: Automatic detection of emergency vehicles via vehicle type
- **Tram Priority**: Trams get high priority and rarely stop
- **Reinforcement Learning**: Q-learning agent optimizes signal timing
- **Safety Systems**: TTC-based alerts for reckless drivers
- **Sensor Fusion**: Audio (siren detection), LiDAR (vehicle tracking), pedestrian pressure sensors

## Prerequisites

1. **SUMO** installed and accessible via command line
   - Download from: https://www.eclipse.org/sumo/
   - Ensure `sumo` and `sumo-gui` are in your PATH
   - Verify: `sumo --version`

2. **Python Dependencies**:
   ```bash
   pip install numpy
   ```
   The `traci` module comes with SUMO installation.

## Quick Start

1. **Generate SUMO Network** (if not already done):
   ```bash
   cd sumo_network
   netconvert -n intersection.nod.xml -e intersection.edg.xml -x intersection.con.xml -o intersection.net.xml
   ```

2. **Run Simulation**:
   ```bash
   python run_sumo_simulation.py --steps 200 --use-gui
   ```

   For headless mode (faster):
   ```bash
   python run_sumo_simulation.py --steps 200
   ```

## Configuration

### Lane Priority Mapping

The system maps SUMO lane IDs to priority levels. Default mapping:
- `north_in_0`, `north_in_1`: HIGHWAY (highest priority)
- `east_in_0`, `east_in_1`: CONNECTOR
- `south_in_0`, `south_in_1`: CITY (with tram support)
- `west_in_0`: CITY

Override via `--lane-priority-map`:
```bash
--lane-priority-map "lane1:HIGHWAY,lane2:CITY,lane3:VILLAGE"
```

### Signal Phase Mapping

Map lanes to traffic light phases via `--phase-map`:
```bash
--phase-map "intersection_id:lane_id:phase_index,intersection_id:lane_id:phase_index"
```

### Custom Network

To use your own SUMO network:

1. Create network files (`.nod.xml`, `.edg.xml`, `.con.xml`)
2. Generate `.net.xml` with `netconvert`
3. Create routes file (`.rou.xml`)
4. Create `.sumocfg` configuration
5. Create `lane_config.json` mapping your lanes to priorities
6. Run with:
   ```bash
   python run_sumo_simulation.py \
     --sumo-config path/to/your.sumocfg \
     --lane-config path/to/lane_config.json \
     --lane-priority-map "your_lane1:HIGHWAY,your_lane2:CITY"
   ```

## How It Works

1. **SUMO Simulation**: SUMO runs the microscopic traffic simulation
2. **TraCI Bridge**: Python connects via TraCI to read vehicle counts, speeds, etc.
3. **AI Controller**: 
   - Reads current lane states (vehicle count, density, emergency vehicles)
   - RL agent selects optimal lane based on learned policy
   - Priority logic overrides for emergencies/trams
   - Calculates green time using formula: `T_green = (C_v × W) / F`
4. **Signal Control**: Commands sent back to SUMO via `traci.trafficlight.setPhase()`

## Output

The simulation prints:
- Per-step decisions (lane selected, green time, delay, alerts)
- Sensor readings (siren detection, pedestrian safe time, TTC)
- Summary metrics (average delay, stops, fuel consumption, alert rate)

## Comparison with Python-Based Solution

| Feature | Python-Based | SUMO-Based |
|---------|-------------|------------|
| Traffic Data | Random/Synthetic | Real SUMO simulation |
| Vehicle Behavior | Simplified | Realistic car-following |
| Network | Abstract lanes | Real road network |
| Visualization | Text output | SUMO GUI (optional) |
| Use Case | Algorithm testing | Realistic validation |

Both solutions use the same AI/control logic; only the data source differs.

## Troubleshooting

**"traci module not found"**:
- Ensure SUMO is installed and Python can find it
- Check SUMO installation path includes Python bindings
- On Windows, may need to add SUMO to PYTHONPATH

**"No controlled lanes found"**:
- Verify traffic light exists in SUMO network at specified intersection ID
- Check `lane_config.json` matches actual lane IDs in network
- Use `sumo-gui` to inspect network and lane IDs

**Simulation runs but no vehicles**:
- Check routes file has valid flows
- Verify vehicle types are defined
- Check simulation time range (begin/end in sumocfg)

## Extending

- Add more intersections by extending `lane_config.json`
- Customize vehicle types in `routes.rou.xml`
- Modify priority logic in `control/priority.py`
- Adjust RL parameters in `control/rl_agent.py`

