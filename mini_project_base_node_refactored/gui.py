import sys
import serial
import json
import tkinter as tk

SCALE = 1000000.0
GRID_W_M = 3.2
GRID_H_M = 8.5
PX_PER_M = 80

CANVAS_W = int(GRID_W_M * PX_PER_M)
CANVAS_H = int(GRID_H_M * PX_PER_M)

port = sys.argv[1]
ser = serial.Serial(port, 115200, timeout = 0.1)

root = tk.Tk()
root.title("Localisation Viewer")

main_frame = tk.Frame(root)
main_frame.pack(padx=10, pady=10)

canvas = tk.Canvas(main_frame, width = CANVAS_W, height = CANVAS_H, bg = "#1e1e1e")
canvas.grid(row = 1, column = 0, rowspan = 4)

info = tk.Frame(main_frame)
info.grid(row = 0, column = 0, sticky = "w", padx = 12)

timestamp_label = tk.Label(info, text="Timestamp: -")
timestamp_label.pack(anchor="w")

coord_label = tk.Label(info, text="x = - m    y = - m")
coord_label.pack(anchor="w")

step_m = 0.5
step_px = int(step_m * PX_PER_M)

for x in range(0, CANVAS_W + 1, step_px):
    canvas.create_line(x, 0, x, CANVAS_H, fill="#444444")

for y in range(0, CANVAS_H + 1, step_px):
    canvas.create_line(0, y, CANVAS_W, y, fill="#444444")

canvas.create_rectangle(1, 1, CANVAS_W - 1, CANVAS_H - 1, outline="#cccccc", width=2)

dot_radius = 6
dot = canvas.create_oval(0, 0, 0, 0, fill="yellow", outline="yellow")

def to_canvas_coords(x_m, y_m):
    x_px = CANVAS_W - x_m * PX_PER_M
    y_px = CANVAS_H - y_m * PX_PER_M
    return x_px, y_px

def update_dot(x_m, y_m):
    x_px, y_px = to_canvas_coords(x_m, y_m)
    canvas.coords(
        dot,
        x_px - dot_radius,
        y_px - dot_radius,
        x_px + dot_radius,
        y_px + dot_radius
    )

def poll_serial():
    try:
        line = ser.readline().decode().strip()
        if line:
            if line.startswith("{"):
                try:
                    data = json.loads(line)

                    x = data["x_est"] / SCALE
                    y = data["y_est"] / SCALE
                    timestamp_ms = data["timestamp"]

                    timestamp_label.config(text=f"Timestamp: {timestamp_ms / 1000.0:.2f} s")
                    coord_label.config(text=f"x = {x:.3f} m    y = {y:.3f} m")
                    

                    # Clamp to grid bounds
                    x = max(0.0, min(GRID_W_M, x))
                    y = max(0.0, min(GRID_H_M, y))

                    update_dot(x, y)

                except json.JSONDecodeError:
                    pass
    except Exception as e:
        print("Serial error:", e)

    root.after(50, poll_serial)

poll_serial()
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
#     while time.time() - sniffer_start < 30:
#         payload = (
#             f"SNIFFER TEST packet={sniffer_count} "
#             f"src=python_demo rssi={-40 - (sniffer_count % 20)} "
#             f"ch={37 + (sniffer_count % 3)}"
#         )

#         sock.sendto(payload.encode(), (CORE2_IP, CORE2_PORT))
#         print(f"Sniffer Sent: {payload}")

#         sniffer_count += 1
#         time.sleep(0.2)