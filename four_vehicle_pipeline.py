import json
import os
import time
from time import sleep

from beamngpy import BeamNGpy, Scenario, Vehicle, set_up_simple_logging
from beamngpy.sensors import AdvancedIMU, Lidar, Radar

# CONFIG
BEAMNG_HOME = r"D:\BeamNG.tech.v0.37.6.0\BeamNG.tech.v0.37.6.0"
MAP_NAME = "west_coast_usa"
SCENARIO_NAME = "multi_vehicle_sensor_recording"

START_POS = (-717.121, 101, 118.675)
START_ROT = (0, 0, 0.3826834, 0.9238795)

NUM_CARS = 4
SPAWN_DELAY = 10.0 # seconds between each car spawn
TOTAL_DURATION = 120.0 # seconds from first spawn
SENSOR_POLL_DT = 0.1 # polling rate (10 Hz)

OUTPUT_DIR = "output"

# MAIN
def main():
    set_up_simple_logging()
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    beamng = BeamNGpy(
        host="localhost",
        port=25252,
        home=BEAMNG_HOME
    )
    bng = beamng.open(launch=True)

    scenario = Scenario(
        MAP_NAME,
        SCENARIO_NAME,
        description="4 vehicles with IMU, LiDAR, and Radar logging"
    )

    vehicles = []
    sensors = []

    # Create vehicles (do NOT start sensors yet)
    for i in range(NUM_CARS):
        v = Vehicle(
            vid=f"car_{i}",
            model="etk800",
            license=f"C{i}",
            color="Red"
        )
        scenario.add_vehicle(v, pos=START_POS, rot_quat=START_ROT)
        vehicles.append(v)

    scenario.make(bng)

    bng.settings.set_deterministic(60)
    bng.scenario.load(scenario)
    bng.ui.hide_hud()
    bng.scenario.start()

    start_time = time.time()

    # Spawn vehicles + attach sensors with delay
    for i, vehicle in enumerate(vehicles):
        now = time.time()
        elapsed = now - start_time
        target = i * SPAWN_DELAY

        if elapsed < target:
            sleep(target - elapsed)

        print(f"[INFO] Spawning vehicle {vehicle.vid} at t={time.time() - start_time:.1f}s")

        vehicle.ai.set_mode("traffic")

        car_dir = os.path.join(OUTPUT_DIR, vehicle.vid)
        os.makedirs(car_dir, exist_ok=True)

        # -------- IMU --------
        imu = AdvancedIMU(
            f"imu_{i}",
            bng,
            vehicle,
            pos=(0, 0, 5),
            dir=(0, -1, 0),
            up=(0, 0, 1),
            gfx_update_time=0.001,
            physics_update_time=0.001,
            smoother_strength=3.0,
            is_using_gravity=False,
            is_visualised=False
        )

        # -------- LiDAR --------
        lidar = Lidar(
            f"lidar_{i}",
            bng,
            vehicle,
            requested_update_time=0.05,
            is_using_shared_memory=True,
            is_360_mode=True
        )

        # -------- Radar --------
        radar = Radar(
            f"radar_{i}",
            bng,
            vehicle,
            requested_update_time=0.05,
            pos=(0, 0, 1.7),
            dir=(0, -1, 0),
            up=(0, 0, 1),
            size=(200, 200),
            field_of_view_y=70,
            near_far_planes=(0.1, 100.0)
        )

        sensors.append({
            "vehicle": vehicle,
            "imu": imu,
            "lidar": lidar,
            "radar": radar,
            "data": {
                "imu": [],
                "lidar": [],
                "radar": []
            }
        })

    # Sensor logging loop
    print("[INFO] Beginning sensor recording")
    while True:
        t = time.time() - start_time
        if t >= TOTAL_DURATION:
            break

        for s in sensors:
            s["data"]["imu"].append(s["imu"].poll())
            s["data"]["lidar"].append(s["lidar"].poll())
            s["data"]["radar"].append(s["radar"].poll())

        sleep(SENSOR_POLL_DT)

    # Save data
    print("[INFO] Saving sensor data")
    for s in sensors:
        car_dir = os.path.join(OUTPUT_DIR, s["vehicle"].vid)

        with open(os.path.join(car_dir, "imu.json"), "w") as f:
            json.dump(s["data"]["imu"], f)

        with open(os.path.join(car_dir, "lidar.json"), "w") as f:
            json.dump(s["data"]["lidar"], f)

        with open(os.path.join(car_dir, "radar.json"), "w") as f:
            json.dump(s["data"]["radar"], f)

        s["imu"].remove()
        s["lidar"].remove()
        s["radar"].remove()
        s["vehicle"].ai.set_mode("disabled")

    bng.ui.show_hud()
    bng.disconnect()
    print("[DONE] Recording complete")


if __name__ == "__main__":
    main()