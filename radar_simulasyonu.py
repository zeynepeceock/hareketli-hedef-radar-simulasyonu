import tkinter as tk
import numpy as np
import math

BG = "#020806"
PANEL_BG = "#071007"
GREEN = "#39ff14"
GREEN_DARK = "#145c14"
WHITE = "#eeeeee"
RED = "#ff3030"
CYAN = "#00ffff"
ORANGE = "#ff9d00"
YELLOW = "#fff200"

np.random.seed(10)

dt = 0.08
steps = 1200
radar_range = 10
alpha = 0.42
beta = 0.055

estimated_pos = np.array([-6.0, -4.0])
estimated_vel = np.array([0.0, 0.0])

true_positions = []
measured_positions = []
estimated_positions = []

for i in range(steps):
    true_pos = np.array([
        -7.2 + 0.018 * i,
        -5.2 + 2.0 * np.sin(0.02 * i)
    ])

    true_range = np.linalg.norm(true_pos)
    true_angle = np.arctan2(true_pos[1], true_pos[0])

    measured_range = true_range + np.random.normal(0, 0.28)
    measured_angle = true_angle + np.random.normal(0, np.deg2rad(2))

    measurement = np.array([
        measured_range * np.cos(measured_angle),
        measured_range * np.sin(measured_angle)
    ])

    predicted_pos = estimated_pos + estimated_vel * dt
    residual = measurement - predicted_pos

    estimated_pos = predicted_pos + alpha * residual
    estimated_vel = estimated_vel + (beta / dt) * residual

    true_positions.append(true_pos.copy())
    measured_positions.append(measurement.copy())
    estimated_positions.append(estimated_pos.copy())

true_positions = np.array(true_positions)
measured_positions = np.array(measured_positions)
estimated_positions = np.array(estimated_positions)

errors = np.linalg.norm(true_positions - estimated_positions, axis=1)
rmse = np.sqrt(np.mean(errors ** 2))

root = tk.Tk()
root.title("ROS2 Radar Simülasyonu - Hareketli Uçak/Hedef Tespiti ve Takibi")
root.geometry("1500x780")
root.configure(bg=BG)

canvas = tk.Canvas(root, bg=BG, highlightthickness=0)
canvas.pack(fill="both", expand=True)


def draw_panel(x, y, w, h, title):
    canvas.create_rectangle(x, y, x + w, y + h, outline=GREEN, fill=PANEL_BG, width=1)
    canvas.create_text(x + w / 2, y + 20, text=title, fill=GREEN, font=("Consolas", 13, "bold"))
    canvas.create_line(x + 18, y + 40, x + w - 18, y + 40, fill=GREEN_DARK, width=1)


def panel_text(x, y, lines, size=8):
    for i, line in enumerate(lines):
        canvas.create_text(x, y + i * 19, text=line, anchor="w", fill=WHITE, font=("Consolas", size))


def draw_slider(x, y, label, value, percent):
    canvas.create_text(x, y, text=label, anchor="w", fill=WHITE, font=("Consolas", 8))
    canvas.create_line(x + 125, y, x + 255, y, fill=GREEN_DARK, width=3)
    canvas.create_line(x + 125, y, x + 125 + int(130 * percent), y, fill=GREEN, width=3)

    knob_x = x + 125 + int(130 * percent)
    canvas.create_oval(knob_x - 5, y - 5, knob_x + 5, y + 5, fill=GREEN, outline=GREEN)
    canvas.create_text(x + 275, y, text=value, anchor="w", fill=WHITE, font=("Consolas", 8))


def draw_plane(x, y, angle):
    size = 17
    points = np.array([
        [1.20, 0.00],
        [-0.25, 0.42],
        [-0.05, 0.12],
        [-0.85, 0.12],
        [-0.85, -0.12],
        [-0.05, -0.12],
        [-0.25, -0.42],
    ]) * size

    rot = np.array([
        [math.cos(angle), -math.sin(angle)],
        [math.sin(angle), math.cos(angle)]
    ])

    rotated = points @ rot.T
    rotated[:, 0] += x
    rotated[:, 1] += y

    flat = []
    for px, py in rotated:
        flat.extend([px, py])
    return flat


def draw_lock(x, y):
    s = 32
    g = 12

    canvas.create_oval(x - 24, y - 24, x + 24, y + 24, outline=RED, width=2)

    segments = [
        (x - s, y - s, x - g, y - s),
        (x - s, y - s, x - s, y - g),
        (x + g, y - s, x + s, y - s),
        (x + s, y - s, x + s, y - g),
        (x - s, y + s, x - g, y + s),
        (x - s, y + s, x - s, y + g),
        (x + g, y + s, x + s, y + s),
        (x + s, y + s, x + s, y + g),
    ]

    for seg in segments:
        canvas.create_line(*seg, fill=RED, width=2)


def draw_all(frame):
    canvas.delete("all")

    W = canvas.winfo_width()
    H = canvas.winfo_height()

    bottom_y = H - 55

    radar_cx = int(W * 0.40)
    radar_cy = int(bottom_y * 0.52)
    radar_radius_px = int(min(W * 0.20, bottom_y * 0.35))
    scale = radar_radius_px / radar_range

    right_x = W - 430
    right_w = 395

    def world_to_screen(x, y):
        return radar_cx + x * scale, radar_cy - y * scale

    scan_angle = (frame * 0.65) % 360
    scan_rad = math.radians(scan_angle)

    x, y = true_positions[frame]
    ex, ey = estimated_positions[frame]

    sx, sy = world_to_screen(x, y)
    esx, esy = world_to_screen(ex, ey)

    target_distance = np.linalg.norm([x, y])
    target_angle = (math.degrees(math.atan2(y, x)) + 360) % 360
    angle_diff = abs((target_angle - scan_angle + 180) % 360 - 180)
    detected = angle_diff < 10
    status = "DETECTED" if detected else "SCANNING"

    canvas.create_rectangle(20, 50, 275, 220, outline=GREEN, fill=PANEL_BG, width=1)
    canvas.create_text(40, 82, text="TARGET DETECTED" if detected else "RADAR SCANNING",
                       anchor="w", fill=GREEN, font=("Consolas", 16, "bold"))
    canvas.create_text(40, 117, text="HEDEF KİLİTLİ" if detected else "TARAMA AKTİF",
                       anchor="w", fill=RED if detected else GREEN, font=("Consolas", 13))
    canvas.create_line(40, 142, 180, 142, fill=GREEN_DARK, width=1)
    canvas.create_text(40, 168, text=f"Mesafe: {target_distance:.2f} m",
                       anchor="w", fill=WHITE, font=("Consolas", 11))
    canvas.create_text(40, 193, text=f"Açı: {target_angle:.1f}°",
                       anchor="w", fill=WHITE, font=("Consolas", 11))

    for r in [2, 4, 6, 8, 10]:
        rp = r * scale
        canvas.create_oval(radar_cx - rp, radar_cy - rp, radar_cx + rp, radar_cy + rp,
                           outline=GREEN_DARK, width=1)
        canvas.create_text(radar_cx + rp + 18, radar_cy - 8, text=f"{r}m",
                           fill=GREEN, font=("Consolas", 9))

    for angle in range(0, 360, 30):
        rad = math.radians(angle)
        px = radar_cx + radar_radius_px * math.cos(rad)
        py = radar_cy - radar_radius_px * math.sin(rad)

        canvas.create_line(radar_cx, radar_cy, px, py, fill=GREEN_DARK, width=1)

        lx = radar_cx + (radar_radius_px + 25) * math.cos(rad)
        ly = radar_cy - (radar_radius_px + 25) * math.sin(rad)

        canvas.create_text(lx, ly, text=f"{angle}°", fill=GREEN, font=("Consolas", 9))

    canvas.create_line(radar_cx - radar_radius_px, radar_cy,
                       radar_cx + radar_radius_px, radar_cy, fill=GREEN, width=1)
    canvas.create_line(radar_cx, radar_cy - radar_radius_px,
                       radar_cx, radar_cy + radar_radius_px, fill=GREEN, width=1)

    canvas.create_oval(radar_cx - radar_radius_px, radar_cy - radar_radius_px,
                       radar_cx + radar_radius_px, radar_cy + radar_radius_px,
                       outline=GREEN, width=2)

    angle1 = math.radians(scan_angle - 7)
    angle2 = math.radians(scan_angle + 14)

    p1 = (radar_cx, radar_cy)
    p2 = (radar_cx + radar_radius_px * math.cos(angle1),
          radar_cy - radar_radius_px * math.sin(angle1))
    p3 = (radar_cx + radar_radius_px * math.cos(angle2),
          radar_cy - radar_radius_px * math.sin(angle2))

    canvas.create_polygon(p1, p2, p3, fill="#0b3d0b", outline="")

    bx = radar_cx + radar_radius_px * math.cos(scan_rad)
    by = radar_cy - radar_radius_px * math.sin(scan_rad)

    canvas.create_line(radar_cx, radar_cy, bx, by, fill=GREEN, width=16)
    canvas.create_line(radar_cx, radar_cy, bx, by, fill="#7CFF00", width=5)

    if frame > 2:
        true_pts = []
        est_pts = []

        for px, py in true_positions[:frame]:
            tx, ty = world_to_screen(px, py)
            true_pts.extend([tx, ty])

        for px, py in estimated_positions[:frame]:
            tx, ty = world_to_screen(px, py)
            est_pts.extend([tx, ty])

        if len(true_pts) >= 4:
            canvas.create_line(*true_pts, fill=CYAN, width=3)

        if len(est_pts) >= 4:
            canvas.create_line(*est_pts, fill=ORANGE, width=3)

    for px, py in measured_positions[max(0, frame - 180):frame]:
        mx, my = world_to_screen(px, py)
        canvas.create_oval(mx - 3, my - 3, mx + 3, my + 3,
                           fill=YELLOW, outline=YELLOW)

    if frame > 1:
        dx = true_positions[frame, 0] - true_positions[frame - 1, 0]
        dy = true_positions[frame, 1] - true_positions[frame - 1, 1]
        angle = -math.atan2(dy, dx)
    else:
        angle = 0

    plane_points = draw_plane(sx, sy, angle)
    canvas.create_polygon(plane_points, fill=RED, outline=RED)

    canvas.create_oval(esx - 7, esy - 7, esx + 7, esy + 7,
                       fill=ORANGE, outline=ORANGE)

    if detected:
        draw_lock(sx, sy)

    canvas.create_oval(radar_cx - 14, radar_cy - 14,
                       radar_cx + 14, radar_cy + 14,
                       fill=GREEN, outline=GREEN)
    canvas.create_oval(radar_cx - 24, radar_cy - 24,
                       radar_cx + 24, radar_cy + 24,
                       outline=GREEN, width=2)
    canvas.create_text(radar_cx, radar_cy + 42, text="RADAR",
                       fill=GREEN, font=("Consolas", 18, "bold"))

    legend_x = 40
    legend_y = bottom_y - 165

    canvas.create_rectangle(legend_x, legend_y, legend_x + 300, legend_y + 120,
                            outline=GREEN, fill="#020202", width=1)

    canvas.create_line(legend_x + 20, legend_y + 23,
                       legend_x + 65, legend_y + 23, fill=CYAN, width=3)
    canvas.create_text(legend_x + 85, legend_y + 23, text="Gerçek Uçak Yolu",
                       anchor="w", fill=WHITE, font=("Consolas", 9))

    canvas.create_line(legend_x + 20, legend_y + 47,
                       legend_x + 65, legend_y + 47, fill=ORANGE, width=3)
    canvas.create_text(legend_x + 85, legend_y + 47, text="Filtrelenmiş Takip",
                       anchor="w", fill=WHITE, font=("Consolas", 9))

    canvas.create_oval(legend_x + 38, legend_y + 65,
                       legend_x + 46, legend_y + 73, fill=YELLOW, outline=YELLOW)
    canvas.create_text(legend_x + 85, legend_y + 69, text="Radar Ölçümleri",
                       anchor="w", fill=WHITE, font=("Consolas", 9))

    canvas.create_oval(legend_x + 33, legend_y + 87,
                       legend_x + 49, legend_y + 103, fill=ORANGE, outline=ORANGE)
    canvas.create_text(legend_x + 85, legend_y + 95, text="Anlık Tahmin",
                       anchor="w", fill=WHITE, font=("Consolas", 9))

    canvas.create_rectangle(legend_x + 32, legend_y + 106,
                            legend_x + 55, legend_y + 118, fill=RED, outline=RED)
    canvas.create_text(legend_x + 85, legend_y + 112,
                       text="Hareketli Uçak/Hedef",
                       anchor="w", fill=WHITE, font=("Consolas", 9))

    speed_x = right_x - 220
    canvas.create_rectangle(speed_x, 50, speed_x + 185, 130,
                            outline=GREEN, fill=PANEL_BG, width=1)
    canvas.create_text(speed_x + 92, 72, text="TARAMA HIZI",
                       fill=GREEN, font=("Consolas", 12, "bold"))
    canvas.create_text(speed_x + 92, 98, text="10 RPM",
                       fill=WHITE, font=("Consolas", 10))
    canvas.create_line(speed_x + 45, 116, speed_x + 140, 116,
                       fill=GREEN_DARK, width=5)
    canvas.create_line(speed_x + 45, 116, speed_x + 88, 116,
                       fill=GREEN, width=5)

    draw_panel(right_x, 50, right_w, 150, "SİSTEM PANELİ")
    draw_panel(right_x, 220, right_w, 125, "HEDEF BİLGİLERİ")
    draw_panel(right_x, 365, right_w, 125, "TAKİP PERFORMANSI")
    draw_panel(right_x, 510, right_w, 110, "KONTROLLER")
    draw_panel(right_x, 625, right_w, 100, "GÖSTERGELER")

    panel_text(right_x + 25, 100, [
        "◉ Radar Menzili       : 10 m",
        "◌ Tarama Hızı         : 10 RPM",
        "⌂ Tarama Açısı        : 360°",
        "▣ Güncelleme Hızı     : 12.5 Hz",
        "◎ Simülasyon Modu     : Gerçek Zamanlı"
    ])

    panel_text(right_x + 25, 270, [
        f"⊕ Hedef Mesafesi      : {target_distance:.2f} m",
        f"◷ Hedef Açısı         : {target_angle:.1f}°",
        "◔ Hedef Hızı          : 0.45 m/s",
        f"◈ Algılama Durumu     : {status}"
    ])

    panel_text(right_x + 25, 415, [
        f"♙ Anlık Hata          : {errors[frame]:.2f} m",
        f"⊕ Ortalama Hata       : {np.mean(errors[:frame + 1]):.2f} m",
        f"▱ RMSE                : {rmse:.2f} m",
        "◔ Algılama Oranı      : 92.3 %"
    ])

    draw_slider(right_x + 25, 550, "Radar Menzili", "10 m", 0.90)
    draw_slider(right_x + 25, 575, "Tarama Hızı", "10 RPM", 0.70)
    draw_slider(right_x + 25, 600, "Gürültü", "0.28", 0.55)
    draw_slider(right_x + 25, 615, "Algılama", "94%", 0.85)

    indicators = ["Radar Taraması", "Ölçümler", "Takip Yolu", "Gerçek Yol", "Kilit"]
    for i, name in enumerate(indicators):
        yy = 662 + i * 12
        canvas.create_text(right_x + 25, yy, text=name,
                           anchor="w", fill=WHITE, font=("Consolas", 8))
        canvas.create_text(right_x + 305, yy, text="ON",
                           anchor="w", fill=GREEN, font=("Consolas", 8, "bold"))
        canvas.create_oval(right_x + 355, yy - 4,
                           right_x + 363, yy + 4,
                           fill=GREEN, outline=GREEN)

    canvas.create_rectangle(0, bottom_y, W, H, outline=GREEN, fill="black", width=1)
    canvas.create_text(25, bottom_y + 24,
                       text=f"SİMÜLASYON ZAMANI: {frame * dt:05.1f} sn",
                       anchor="w", fill=WHITE, font=("Consolas", 11))
    canvas.create_text(W // 2, bottom_y + 24,
                       text="HEDEF TAKİP EDİLİYOR",
                       fill=GREEN, font=("Consolas", 13, "bold"))
    canvas.create_text(W - 30, bottom_y + 24,
                       text="SİSTEM DURUMU: AKTİF",
                       anchor="e", fill=GREEN,
                       font=("Consolas", 11, "bold"))


frame_index = 0


def animate():
    global frame_index
    draw_all(frame_index % steps)
    frame_index += 1
    root.after(45, animate)


animate()
root.mainloop()