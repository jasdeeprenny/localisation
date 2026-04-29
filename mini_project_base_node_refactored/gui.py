import sys
import serial
import json
import tkinter as tk
import socket
from influxdb_client import InfluxDBClient, Point
from influxdb_client.client.write_api import SYNCHRONOUS
from tkinter import ttk

SCALE = 1000000.0
M5_SCALE = 1000
GRID_W_M = 3.4
GRID_H_M = 8.3
PX_PER_M = 80
GRID_MARGIN_PX = 20

ENABLE_DASHBOARD = True

CORE2_IP = "172.20.10.13"
CORE2_PORT = 5005
ENABLE_M5 = True

INFLUX_URL = "http://localhost:8086"
INFLUX_TOKEN = "csse4011-token"
INFLUX_ORG = "csse4011"
INFLUX_BUCKET = "localisation"

class DashboardClient:
    def __init__(self, enabled=True):
        self.enabled = enabled

        if not self.enabled:
            return

        self.client = InfluxDBClient(
            url=INFLUX_URL,
            token=INFLUX_TOKEN,
            org=INFLUX_ORG
        )
        self.write_api = self.client.write_api(write_options=SYNCHRONOUS)

    def send(self, data, x_m, y_m):
        if not self.enabled:
            return

        try:
            p = (
                Point("localisation")
                .field("x", float(x_m))
                .field("y", float(y_m))
            )

            if "timestamp" in data:
                p = p.field("timestamp_ms", int(data["timestamp"]))

            if "avg_velocity" in data:
                p = p.field("avg_velocity", float(data["avg_velocity"]) / SCALE)

            if "total_distance" in data:
                p = p.field("distance", float(data["total_distance"]) / SCALE)

            self.write_api.write(
                bucket=INFLUX_BUCKET,
                org=INFLUX_ORG,
                record=p
            )

            if "beacons" in data:
                for beacon in data["beacons"]:
                    name = str(beacon.get("name", "unknown"))
                    rssi = beacon.get("rssi")

                    if rssi is None:
                        continue

                    bp = (
                        Point("ibeacon_rssi")
                        .tag("name", name)
                        .field("rssi", int(rssi))
                    )

                    self.write_api.write(
                        bucket=INFLUX_BUCKET,
                        org=INFLUX_ORG,
                        record=bp
                    )

        except Exception as e:
            print("InfluxDB write error:", e)

class M5Client:
    def __init__(self, ip, port, enabled=True):
        self.enabled = enabled
        self.addr = (ip, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send_location(self, x_m, y_m, x_kal, y_kal):
        if not self.enabled:
            return

        payload = json.dumps({
            "x": int(x_m * M5_SCALE),
            "y": int(y_m * M5_SCALE),
            "x_k": int(x_kal * M5_SCALE),
            "y_k": int(y_kal * M5_SCALE)
        })

        try:
            # print(payload)
            self.sock.sendto(payload.encode(), self.addr)
        except OSError as e:
            print("M5 send error:", e)
    
    def send_sniffer(self, name, mac, major, minor, rssi):
        if not self.enabled:
            return
        
        payload = json.dumps({
            "name": name,
            "mac_addr": mac,
            "major": major,
            "minor": minor,
            "rssi": rssi
        })

        try:
            self.sock.sendto(payload.encode(), self.addr)
        except OSError as e:
            print("M5 sniffer send error:", e)

class GUI:
    def __init__(self, root, serial_port, m5_client=None, dashboard=None):
        self.root = root
        self.serial_port = serial_port
        self.ser = None
        self.connect_serial()
        self.m5 = m5_client
        self.dashboard = dashboard

        self.grid_w_px = int(GRID_H_M * PX_PER_M)
        self.grid_h_px = int(GRID_W_M * PX_PER_M)

        self.canvas_w = self.grid_w_px + 2 * GRID_MARGIN_PX
        self.canvas_h = self.grid_h_px + 2 * GRID_MARGIN_PX

        self.root.title("Localisation Viewer")

        main_frame = tk.Frame(root)
        main_frame.pack(padx=10, pady=10)

        info = tk.Frame(main_frame)
        info.grid(row=0, column=0, sticky="w", padx=12)

        self.timestamp_label = tk.Label(info, text="Timestamp: -")
        self.timestamp_label.pack(anchor="w")

        self.coord_label = tk.Label(info, text="x = - m    y = - m")
        self.coord_label.pack(anchor="w")

        self.canvas = tk.Canvas(
            main_frame,
            width=self.canvas_w,
            height=self.canvas_h,
            bg="#1e1e1e"
        )
        self.canvas.grid(row=1, column=0, rowspan=4)

        self.draw_grid()
        self.draw_nodes()

        self.dot_radius = 6
        self.dot = self.canvas.create_oval(
            0, 0, 0, 0,
            fill="yellow",
            outline="yellow"
        )

        self.kalman_dot_radius = 6
        self.kalman_dot = self.canvas.create_oval(
            0, 0, 0, 0,
            fill="red",
            outline="red"
        )

        self.sniffer_label = tk.Label(info, text="Sniffer mode beacons:")
        self.sniffer_label.pack(anchor="w", pady=(10, 0))

        self.sniffer_table = ttk.Treeview(
            info,
            columns=("name", "mac", "major", "minor", "rssi"),
            show="headings",
            height=13
        )

        self.sniffer_table.heading("name", text="Name")
        self.sniffer_table.heading("mac", text="MAC")
        self.sniffer_table.heading("major", text="Major")
        self.sniffer_table.heading("minor", text="Minor")
        self.sniffer_table.heading("rssi", text="RSSI")

        self.sniffer_table.column("name", width=70)
        self.sniffer_table.column("mac", width=140)
        self.sniffer_table.column("major", width=70)
        self.sniffer_table.column("minor", width=70)
        self.sniffer_table.column("rssi", width=70)

        self.sniffer_table.pack(anchor="w", pady=5)

        self.sniffer_rows = {}

    def draw_grid(self):
        step_px = int(0.5 * PX_PER_M)

        left = GRID_MARGIN_PX
        top = GRID_MARGIN_PX
        right = GRID_MARGIN_PX + self.grid_w_px
        bottom = GRID_MARGIN_PX + self.grid_h_px

        for x in range(left, right + 1, step_px):
            self.canvas.create_line(x, top, x, bottom, fill="#444444")

        for y in range(top, bottom + 1, step_px):
            self.canvas.create_line(left, y, right, y, fill="#444444")

        self.canvas.create_rectangle(
            left, top, right, bottom,
            outline="#cccccc",
            width=2
        )

    def draw_nodes(self):
        node_r = 5

        nodes = []
 
        for i in range(5):
            y = i * (GRID_H_M / 4)
            nodes.append((0, y))
            nodes.append((GRID_W_M, y))

        for i in range(3):
            x = i * (GRID_W_M / 2)
            nodes.append((x, 0))
            nodes.append((x, GRID_H_M))
        
        nodes.append((GRID_W_M / 2, GRID_H_M / 2))

        for x_m, y_m in nodes:
            x_px, y_px = self.to_canvas_coords(x_m, y_m)
            self.canvas.create_oval(
                x_px - node_r,
                y_px - node_r,
                x_px + node_r,
                y_px + node_r,
                fill="blue",
                outline="blue"
            )

        x_px, y_px = self.to_canvas_coords(0.2, 0.2)
        self.canvas.create_text(
            x_px,
            y_px,
            text="A",
            fill="yellow",
            font=("Arial", 12, "bold")
        )

    def to_canvas_coords(self, x_m, y_m):
        x_px = GRID_MARGIN_PX + (y_m * PX_PER_M)
        y_px = GRID_MARGIN_PX + self.grid_h_px - (x_m * PX_PER_M)
        return x_px, y_px

    def update_dot(self, x_m, y_m):
        x_px, y_px = self.to_canvas_coords(x_m, y_m)

        self.canvas.coords(
            self.dot,
            x_px - self.dot_radius,
            y_px - self.dot_radius,
            x_px + self.dot_radius,
            y_px + self.dot_radius,
        )

    def update_kalman_dot(self, x_m, y_m):
        x_px, y_px = self.to_canvas_coords(x_m, y_m)

        self.canvas.coords(
            self.kalman_dot,
            x_px - self.kalman_dot_radius,
            y_px - self.kalman_dot_radius,
            x_px + self.kalman_dot_radius,
            y_px + self.kalman_dot_radius,
        )

    def handle_location(self, data):
        x = data["x_est"] / SCALE
        y = data["y_est"] / SCALE
        x_kal = data["x_kal"] / SCALE
        y_kal = data["y_kal"] / SCALE

        timestamp_ms = data["timestamp"]

        self.timestamp_label.config(
            text=f"Timestamp: {timestamp_ms / 1000.0:.2f} s"
        )
        self.coord_label.config(
            text=f"LS: x={x:.3f}, y={y:.3f} | KF: x={x_kal:.3f}, y={y_kal:.3f}"
        )

        x_clamped = max(0.0, min(GRID_W_M, x))
        y_clamped = max(0.0, min(GRID_H_M, y))

        self.update_dot(x_clamped, y_clamped)

        x_kal_clamped = max(0.0, min(GRID_W_M, x_kal))
        y_kal_clamped = max(0.0, min(GRID_H_M, y_kal))

        self.update_kalman_dot(x_kal_clamped, y_kal_clamped)

        if self.m5:
            self.m5.send_location(x_clamped, y_clamped, x_kal_clamped, y_kal_clamped)
        
        if self.dashboard:
            self.dashboard.send(data, x_kal_clamped, y_kal_clamped)

    def handle_sniffer(self, data):
        name = data.get("name", "unknown")
        mac = data.get("mac_addr", "-")
        major = data.get("major", "-")
        minor = data.get("minor", "-")
        rssi = data.get("rssi", "-")

        values = (name, mac, major, minor, rssi)

        if name in self.sniffer_rows:
            self.sniffer_table.item(self.sniffer_rows[name], values=values)
        else:
            row_id = self.sniffer_table.insert("", "end", values=values)
            self.sniffer_rows[name] = row_id
        
        if self.m5:
            self.m5.send_sniffer(name, mac, major, minor, rssi)
            
    def connect_serial(self):
        try:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass

            self.ser = serial.Serial(self.serial_port, 115200, timeout=0.1)
            print("Serial connected:", self.serial_port)

        except serial.SerialException as e:
            print("Serial reconnect failed:", e)
            self.ser = None

    def poll_serial(self):
        if self.ser is None or not self.ser.is_open:
            self.connect_serial()
            self.root.after(1000, self.poll_serial)
            return

        try:
            line = self.ser.readline().decode(errors="ignore").strip()

            if line.startswith("{"):
                try:
                    data = json.loads(line)

                    if data.get("type") == "sniffer":
                        self.handle_sniffer(data)
                    else:
                        self.handle_location(data)

                except (json.JSONDecodeError, KeyError) as e:
                    print("Ignored invalid JSON:", line, e)

        except (serial.SerialException, OSError) as e:
            print("Serial error:", e)

            try:
                self.ser.close()
            except Exception:
                pass

            self.ser = None

        self.root.after(50, self.poll_serial)

if __name__ == "__main__":
    port = sys.argv[1]

    root = tk.Tk()

    m5_client = M5Client(CORE2_IP, CORE2_PORT, ENABLE_M5)
    dashboard = DashboardClient(ENABLE_DASHBOARD)
    app = GUI(root, port, m5_client, dashboard)

    app.poll_serial()
    root.mainloop()

# import socket
# import json
# import time
# import math

# CORE2_IP = "172.20.10.13"
# CORE2_PORT = 5005

# sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# t = 0.0

# while True:
#     # 30 seconds of XYZ packets
#     xyz_start = time.time()
#     while time.time() - xyz_start < 30:
#         x_m = 1.7 + math.cos(t) * 1.5   # about 0.2 m to 3.2 m // Change these to actual xyz
#         y_m = 3.5 + math.sin(t) * 3.0   # about 0.5 m to 6.5 m
#         z_m = math.sin(t * 2) * 1.0     # about -1.0 m to 1.0 m

#         payload = json.dumps({
#             "x": int(x_m * 1000),
#             "y": int(y_m * 1000),
#             "z": int(z_m * 1000)
#         })

#         sock.sendto(payload.encode(), (CORE2_IP, CORE2_PORT))
#         print(f"XYZ Sent: {payload}")

#         t += 0.05
#         time.sleep(0.05)

#     # 30 seconds of sniffer packets
#     sniffer_start = time.time()
#     sniffer_count = 0
#     while time.time() - sniffer_start < 30
#         payload = (
#             f"SNIFFER TEST packet={sniffer_count} "
#             f"src=python_demo rssi={-40 - (sniffer_count % 20)} "
#             f"ch={37 + (sniffer_count % 3)}"
#         )

#         sock.sendto(payload.encode(), (CORE2_IP, CORE2_PORT))
#         print(f"Sniffer Sent: {payload}")

#         sniffer_count += 1
#         time.sleep(0.2)