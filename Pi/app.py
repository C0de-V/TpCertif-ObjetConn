import asyncio
import math
import random
import threading
import time
from flask import Flask, render_template, request
from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError

app = Flask(__name__)

# --- BLE ---
DEVICE_NAME = "LanderESP32"
TEL_UUID    = "563a715c-d3c5-4817-9e6d-ee6aec89e222"
CTRL_UUID   = "563a715c-d3c5-4817-9e6d-ee6aec89e223"

ZONE_X_MAX = 100.0
ZONE_Y_MAX = 150.0
RESET_DELAY_SEC = 15.0


# --- SIMULATION 2D ---
class MissionManager:
    def __init__(self):
        self.ble_connected = False
        self.roll = 0
        self.btn = 0

        self.config = {
            "gravity": 1.62,
            "v_up_max": 15.0,
            "v_down_max": 25.0,
            "v_lat_max": 20.0,
            "fuel_init": 100.0,
            "alt_init": 85.0,
            "v_landing_max": 3.5,
            "lat_damping": 0.15
        }

        self.state = "WAIT"
        self.x = 0.0
        self.y = 85.0
        self.vx = 0.0
        self.vy = 0.0
        self.fuel = 100.0
        self.target_x = 0.0
        self.score = None
        self.fail_reason = ""
        self.end_time = None
        self.trajectory = []
        self.history = []

    def start_mission(self, new_cfg):
        for key in self.config:
            if key in new_cfg:
                self.config[key] = float(new_cfg[key])

        self.config["fuel_init"] = max(0.0, min(100.0, self.config["fuel_init"]))
        self.x = 0.0
        self.y = max(10.0, min(ZONE_Y_MAX - 10.0, self.config["alt_init"]))
        self.vx = 0.0
        self.vy = 0.0
        self.fuel = self.config["fuel_init"]
        self.target_x = float(random.randint(-60, 60))
        self.score = None
        self.fail_reason = ""
        self.end_time = None
        self.trajectory = [[self.x, self.y]]
        self.state = "FLY"

    def abort_mission(self):
        if self.state == "FLY":
            self.state = "STOP"
            self.end_time = time.time()
            self.fail_reason = "Mission abandonnée par l'opérateur"
            self.record_history("Abandon", None)

    def record_history(self, result_label, score_val):
        self.history.insert(0, {
            "id": len(self.history) + 1,
            "result": result_label,
            "score": score_val,
            "gravity": self.config["gravity"],
            "alt_init": self.config["alt_init"],
            "reason": self.fail_reason
        })

    def step(self, dt):
        if self.state in ("PASS", "FAIL", "STOP"):
            if self.end_time is not None and (time.time() - self.end_time) >= RESET_DELAY_SEC:
                self.state = "WAIT"
                self.end_time = None
            return

        if self.state != "FLY":
            return

        g = self.config["gravity"]
        max_thrust = g * 2.6
        burn_rate = 6.0

        thrust = 0.0
        if self.btn == 1 and self.fuel > 0.0:
            thrust = max_thrust
            self.fuel = max(0.0, self.fuel - burn_rate * dt)

        rad = math.radians(self.roll)
        ax = thrust * math.sin(rad)
        ay = -g + thrust * math.cos(rad)

        self.vx += ax * dt
        self.vy += ay * dt

        damping = max(0.0, 1.0 - self.config["lat_damping"] * dt)
        self.vx *= damping

        self.vy = max(-self.config["v_down_max"], min(self.config["v_up_max"], self.vy))
        self.vx = max(-self.config["v_lat_max"], min(self.config["v_lat_max"], self.vx))

        self.x += self.vx * dt
        self.y += self.vy * dt

        if len(self.trajectory) == 0 or math.hypot(self.x - self.trajectory[-1][0], self.y - self.trajectory[-1][1]) >= 0.5:
            self.trajectory.append([round(self.x, 2), round(self.y, 2)])

        if abs(self.x) > ZONE_X_MAX or self.y > ZONE_Y_MAX:
            self.state = "FAIL"
            self.end_time = time.time()
            self.fail_reason = "Sortie de la zone d'opération"
            self.record_history("Échec", None)
            return

        if self.y <= 0.0:
            self.y = 0.0
            self.trajectory.append([round(self.x, 2), 0.0])
            v_seuil = self.config["v_landing_max"]

            if abs(self.vy) <= v_seuil and abs(self.vx) <= v_seuil and abs(self.roll) <= 15:
                self.state = "PASS"
                self.end_time = time.time()
                self.score = round(abs(self.x - self.target_x), 1)
                self.fail_reason = "Atterrissage réussi"
                self.record_history("Succès", self.score)
            else:
                self.state = "FAIL"
                self.end_time = time.time()
                self.fail_reason = f"Vitesse excessive (Vy={abs(self.vy):.1f} m/s)"
                self.record_history("Échec", None)

    def telemetry_csv(self):
        dx = int(round(self.x - self.target_x))
        fuel_pct = max(0, min(100, int(round(self.fuel))))
        v_seuil = self.config["v_landing_max"]

        warn = 0
        if self.state == "FLY":
            if abs(self.vy) > 15.0 or (self.y < 30.0 and (abs(self.vy) > v_seuil or abs(self.vx) > v_seuil)):
                warn = 1

        edge = 0
        if self.state == "FLY":
            if self.y > 130.0:
                edge = 3
            elif self.x < -80.0:
                edge = 1
            elif self.x > 80.0:
                edge = 2
        elif self.state == "FAIL":
            if self.y > ZONE_Y_MAX:
                edge = 3
            elif self.x < -ZONE_X_MAX:
                edge = 1
            elif self.x > ZONE_X_MAX:
                edge = 2

        return (
            f"{self.state},"
            f"{int(round(self.y))},"
            f"{int(round(self.vy))},"
            f"{int(round(self.vx))},"
            f"{dx},"
            f"{fuel_pct},"
            f"{warn},"
            f"{edge}"
        )


sim = MissionManager()


# --- ROUTES FLASK ---
@app.route("/")
def index():
    return render_template("index.html")


@app.route("/api/state")
def get_state():
    return {
        "ble_connected": sim.ble_connected,
        "state": sim.state,
        "x": round(sim.x, 1),
        "y": round(sim.y, 1),
        "vx": round(sim.vx, 1),
        "vy": round(sim.vy, 1),
        "roll": sim.roll,
        "btn": sim.btn,
        "fuel": round(sim.fuel, 1),
        "target_x": sim.target_x,
        "score": sim.score,
        "reason": sim.fail_reason,
        "config": sim.config,
        "trajectory": sim.trajectory,
        "history": sim.history
    }


@app.route("/api/start", methods=["POST"])
def api_start():
    data = request.get_json(silent=True) or {}
    sim.start_mission(data)
    return {"ok": True}


@app.route("/api/abort", methods=["POST"])
def api_abort():
    sim.abort_mission()
    return {"ok": True}


# --- BOUCLE BLE ---
def on_ctrl_notify(characteristic, data):
    try:
        roll_str, btn_str = data.decode("utf-8").strip().split(",")
        sim.roll = int(roll_str)
        sim.btn = int(btn_str)
    except (ValueError, IndexError):
        pass


async def ble_loop():
    while True:
        print(f"Scanning for {DEVICE_NAME}...")
        device = await BleakScanner.find_device_by_filter(
            lambda d, adv: (d.name == DEVICE_NAME or adv.local_name == DEVICE_NAME),
            timeout=10.0,
        )

        if device is None:
            print("ESP32 non trouvé, nouvelle tentative...")
            await asyncio.sleep(2.0)
            continue

        try:
            async with BleakClient(device) as client:
                sim.ble_connected = True
                print(f"Connecté à {device.name} [{device.address}]")
                await client.start_notify(CTRL_UUID, on_ctrl_notify)

                last_t = time.time()
                while client.is_connected:
                    now = time.time()
                    dt = min(0.1, now - last_t)
                    last_t = now

                    sim.step(dt)
                    payload = sim.telemetry_csv()
                    await client.write_gatt_char(TEL_UUID, payload.encode("utf-8"), response=True)
                    await asyncio.sleep(0.05)

        except (BleakError, OSError, asyncio.TimeoutError) as err:
            print(f"Erreur BLE : {err}")
        finally:
            sim.ble_connected = False
            await asyncio.sleep(1.0)


def start_ble_thread():
    asyncio.run(ble_loop())


# --- LANCEMENT ---
if __name__ == "__main__":
    threading.Thread(target=start_ble_thread, daemon=True).start()
    app.run(debug=True, use_reloader=False, host="0.0.0.0", port=5000)