#!/usr/bin/env python3
"""
Web-GCS Backend Sunucusu (V5 - PX4-SITL & Gazebo MAVLink Uyumlu)
-----------------------------------------------------------------
Port: 8080
MAVLink: udpin:0.0.0.0:14540 (PX4 Offboard/API portu, QGC 14550 ile çakışmaz)
         14540 meşgulse yedek olarak 14550 portunu dener.
"""

import json
import math
import os
import subprocess
import threading
import time
from http.server import HTTPServer, SimpleHTTPRequestHandler
from socketserver import ThreadingMixIn

try:
    from pymavlink import mavutil
    PYMAVLINK_AVAILABLE = True
except ImportError:
    mavutil = None
    PYMAVLINK_AVAILABLE = False

# PX4 Custom Mode sabitleri
PX4_MAIN_MODE_AUTO = 4
PX4_SUB_MODE_AUTO_LOITER = 3
PX4_SUB_MODE_AUTO_MISSION = 4
PX4_SUB_MODE_AUTO_RTL = 5
PX4_SUB_MODE_AUTO_LAND = 6

# Varsayılan Başlangıç Konumu (Chobani Stadyumu, Kadıköy / İstanbul)
RUNWAY_LAT = 40.9875
RUNWAY_LON = 29.0367

mav_conn = None
mav_lock = threading.Lock()
mission_uploading = False
last_mav_time = 0.0
gazebo_proc = None
gazebo_launching = False
pending_mission = None
PX4_DIR = os.environ.get("PX4_DIR", os.path.expanduser("~/PX4-Autopilot"))

latest_telemetry = {
    "lat": RUNWAY_LAT,
    "lon": RUNWAY_LON,
    "alt": 0.0,
    "speed": 0.0,
    "heading": 90.0,
    "mode": "GAZEBO BEKLENİYOR",
    "armed": False,
    "connected": False,
    "current_wp": 0,
    "flight_speed": 12.0,
    "min_speed": 1.0,
    "max_speed": 12.0,
    "speed_source": "VARSAYILAN",
    "home_lat": RUNWAY_LAT,
    "home_lon": RUNWAY_LON,
}

px4_params = {}
px4_params_requested = False
vehicle_mav_type = None
landing_in_progress = False
land_target_coords = None
land_seq_index = None
vehicle_has_climbed = False
on_ground_since = None
last_land_cmd_time = 0.0
disarm_attempts = 0

mission_data = {
    "waypoints": [],
    "current_index": 0,
    "active": False,
    "flight_speed": 12.0,
    "default_alt": 25.0,
}


def is_gazebo_connected():
    return (
        PYMAVLINK_AVAILABLE
        and mav_conn is not None
        and (time.time() - last_mav_time) < 3.5
        and mav_conn.target_system > 0
    )


def set_px4_mode(main_mode, sub_mode=0):
    if not is_gazebo_connected():
        return False, "Gazebo/PX4 bağlantısı yok."
    with mav_lock:
        mav_conn.mav.command_long_send(
            mav_conn.target_system,
            mav_conn.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            main_mode,
            sub_mode,
            0, 0, 0, 0,
        )
    return True, "Mod komutu gönderildi."


def arm_vehicle(arm=True, force=False):
    if not is_gazebo_connected():
        return False, "Gazebo/PX4 bağlantısı yok."
    with mav_lock:
        mav_conn.mav.command_long_send(
            mav_conn.target_system,
            mav_conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1 if arm else 0,
            21196 if (not arm and force) else 0,
            0, 0, 0, 0, 0,
        )
    return True, "Arm komutu gönderildi."


def send_mavlink_mission(waypoints, default_alt=25.0):
    """
    Görevi PX4 MAVLink Mission Protocol (MISSION_COUNT -> MISSION_REQUEST_INT ->
    MISSION_ITEM_INT -> MISSION_ACK) ile PX4-SITL'e yükler, arm eder ve AUTO.MISSION başlatır.
    """
    global mission_uploading, landing_in_progress, land_target_coords, land_seq_index, vehicle_has_climbed, on_ground_since

    if not is_gazebo_connected():
        return False, "Gazebo/PX4 bağlantısı yok (14540/14550)."

    # İlk nokta için TAKEOFF + tüm noktalar için NAV_WAYPOINT oluştur
    items = []
    first_alt = min(50.0, max(1.0, float(waypoints[0].get("alt", default_alt))))
    if not latest_telemetry.get("armed", False) or latest_telemetry.get("alt", 0.0) < 2.0:
        items.append({
            "cmd": mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            "lat": latest_telemetry["lat"],
            "lon": latest_telemetry["lon"],
            "alt": first_alt,
        })

    landing_in_progress = False
    land_target_coords = None
    land_seq_index = None
    vehicle_has_climbed = False
    on_ground_since = None
    disarm_attempts = 0

    for wp in waypoints:
        if wp.get("action") == "rtl":
            land_seq_index = len(items)
            landing_in_progress = True
            land_target_coords = None
            items.append({
                "cmd": mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
                "lat": 0.0,
                "lon": 0.0,
                "alt": 0.0,
            })
        elif wp.get("action") == "land":
            land_seq_index = len(items)
            landing_in_progress = True
            land_target_coords = (float(wp["lat"]), float(wp["lon"]))
            items.append({
                "cmd": mavutil.mavlink.MAV_CMD_NAV_LAND,
                "lat": float(wp["lat"]),
                "lon": float(wp["lon"]),
                "alt": 0.0,
            })
        else:
            items.append({
                "cmd": mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                "lat": float(wp["lat"]),
                "lon": float(wp["lon"]),
                "alt": min(50.0, max(0.0, float(wp.get("alt", default_alt)))),
            })

    print(f"[Mission] Yükleniyor: home=({latest_telemetry['lat']:.6f}, {latest_telemetry['lon']:.6f}), items={len(items)}, wp0=({waypoints[0]['lat']:.6f}, {waypoints[0]['lon']:.6f})")

    mission_uploading = True
    try:
        with mav_lock:
            # Eski görevi temizle ve CLEAR ACK'ini bekle
            mav_conn.mav.mission_clear_all_send(
                mav_conn.target_system,
                mav_conn.target_component,
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
            )
            mav_conn.recv_match(type=["MISSION_ACK"], blocking=True, timeout=1.0)

            # Yeni görev sayısını bildir
            mav_conn.mav.mission_count_send(
                mav_conn.target_system,
                mav_conn.target_component,
                len(items),
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
            )

            sent_seqs = set()
            deadline = time.time() + 10.0
            while time.time() < deadline:
                msg = mav_conn.recv_match(
                    type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                    blocking=True,
                    timeout=1.5,
                )
                if msg is None:
                    continue

                mtype = msg.get_type()
                if mtype in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
                    seq = msg.seq
                    if 0 <= seq < len(items):
                        item = items[seq]
                        frame = (
                            mavutil.mavlink.MAV_FRAME_MISSION
                            if item["cmd"] == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH
                            else mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
                        )
                        mav_conn.mav.mission_item_int_send(
                            mav_conn.target_system,
                            mav_conn.target_component,
                            seq,
                            frame,
                            item["cmd"],
                            1 if seq == 0 else 0,  # current
                            1,                     # autocontinue
                            0, 0, 0, 0,            # param1-4
                            int(item["lat"] * 1e7),
                            int(item["lon"] * 1e7),
                            float(item["alt"]),
                            mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                        )
                        sent_seqs.add(seq)
                elif mtype == "MISSION_ACK":
                    if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                        return False, f"PX4 görevi reddetti (ACK={msg.type})."
                    if len(sent_seqs) >= len(items):
                        break
            else:
                return False, f"PX4 görev yükleme zaman aşımı ({len(sent_seqs)}/{len(items)})."
    except Exception as e:
        return False, f"Görev yükleme hatası: {e}"
    finally:
        mission_uploading = False

    time.sleep(0.5)

    # Önce ARM et, ardından AUTO.MISSION + MISSION_START gönder
    arm_vehicle(True)
    time.sleep(0.5)
    set_px4_mode(PX4_MAIN_MODE_AUTO, PX4_SUB_MODE_AUTO_MISSION)
    with mav_lock:
        mav_conn.mav.command_long_send(
            mav_conn.target_system,
            mav_conn.target_component,
            mavutil.mavlink.MAV_CMD_MISSION_START,
            0,
            0, 0, 0, 0, 0, 0, 0,
        )
    apply_px4_speed(mission_data.get("flight_speed", 12.0))
    apply_px4_altitude_limits(first_alt)
    return True, f"{len(waypoints)} noktalı görev PX4/Gazebo'ya yüklendi ve başlatıldı!"


def apply_px4_speed(speed):
    """PX4 görev seyir hızını (MPC_XY_CRUISE), maksimum yatay hızı (MPC_XY_VEL_MAX) ve anlık hızı ayarlar."""
    if not is_gazebo_connected():
        return
    with mav_lock:
        for param_name in (b"MPC_XY_VEL_MAX", b"MPC_XY_CRUISE"):
            mav_conn.mav.param_set_send(
                mav_conn.target_system,
                mav_conn.target_component,
                param_name,
                float(speed),
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )
        mav_conn.mav.command_long_send(
            mav_conn.target_system,
            mav_conn.target_component,
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            0,
            1,             # groundspeed
            float(speed),  # m/s
            -1,            # throttle (değişiklik yok)
            0, 0, 0, 0,
        )


def apply_px4_altitude_limits(alt):
    """PX4 kalkış (MIS_TAKEOFF_ALT) ve RTL dönüş (RTL_RETURN_ALT) irtifasını kullanıcı sınırına eşitler."""
    if not is_gazebo_connected():
        return
    clamped = min(50.0, max(1.0, float(alt)))
    with mav_lock:
        for param_name in (b"MIS_TAKEOFF_ALT", b"RTL_RETURN_ALT"):
            mav_conn.mav.param_set_send(
                mav_conn.target_system,
                mav_conn.target_component,
                param_name,
                clamped,
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )


def decode_px4_mode(custom_mode):
    main_mode = (custom_mode >> 16) & 0xFF
    sub_mode = (custom_mode >> 24) & 0xFF
    modes = {
        (1, 0): "MANUAL",
        (2, 0): "ALTCTL",
        (3, 0): "POSCTL",
        (4, 2): "AUTO.TAKEOFF",
        (4, 3): "AUTO.LOITER",
        (4, 4): "AUTO.MISSION",
        (4, 5): "AUTO.RTL",
        (4, 6): "AUTO.LAND",
        (6, 0): "OFFBOARD",
    }
    return modes.get((main_mode, sub_mode), f"PX4 ({main_mode}.{sub_mode})")


def connect_mavlink():
    global mav_conn
    if not PYMAVLINK_AVAILABLE:
        return None
    for port in (14540, 14550):
        try:
            conn = mavutil.mavlink_connection(f"udpin:0.0.0.0:{port}")
            print(f"[MAVLink] Dinleniyor: udpin:0.0.0.0:{port}")
            return conn
        except Exception as e:
            print(f"[MAVLink] {port} portu açılamadı: {e}")
    return None


def request_px4_speed_params():
    """PX4'ten aracın gerçek hız limit parametrelerini ister."""
    if mav_conn is None or mav_conn.target_system <= 0:
        return
    for name in (b"MPC_XY_VEL_MAX", b"MPC_XY_CRUISE", b"FW_AIRSPD_MAX", b"FW_AIRSPD_MIN", b"FW_AIRSPD_TRIM"):
        mav_conn.mav.param_request_read_send(
            mav_conn.target_system,
            mav_conn.target_component,
            name,
            -1,
        )


def update_speed_limits_from_px4():
    """Alınan PX4 parametrelerine göre aktif hız alt/üst limitlerini günceller."""
    is_fw = vehicle_mav_type == mavutil.mavlink.MAV_TYPE_FIXED_WING
    if is_fw and "FW_AIRSPD_MAX" in px4_params:
        max_spd = max(1.0, round(float(px4_params["FW_AIRSPD_MAX"]), 1))
        min_spd = max(1.0, round(float(px4_params.get("FW_AIRSPD_MIN", 1.0)), 1))
        if min_spd > max_spd:
            min_spd = 1.0
        latest_telemetry["min_speed"] = min_spd
        latest_telemetry["max_speed"] = max_spd
        latest_telemetry["speed_source"] = "PX4 (Sabit Kanat)"
    elif "MPC_XY_VEL_MAX" in px4_params:
        latest_telemetry["min_speed"] = 1.0
        latest_telemetry["max_speed"] = 12.0
        latest_telemetry["speed_source"] = "PX4 (Multirotor)"
    else:
        return

    # Seçili uçuş hızını PX4 sınırları içinde tut
    clamped = min(max(mission_data["flight_speed"], latest_telemetry["min_speed"]), latest_telemetry["max_speed"])
    mission_data["flight_speed"] = clamped
    latest_telemetry["flight_speed"] = clamped


def navigation_and_telemetry_loop():
    """Gazebo/PX4 bağlıyken gerçek MAVLink telemetrisini okur; değilse offline simülasyon yapar."""
    global latest_telemetry, mission_data, mav_conn, last_mav_time, px4_params_requested, vehicle_mav_type
    global landing_in_progress, vehicle_has_climbed, on_ground_since, last_land_cmd_time, disarm_attempts

    mav_conn = connect_mavlink()
    last_tick = time.time()

    while True:
        now = time.time()
        dt = min(0.1, max(0.01, now - last_tick))
        last_tick = now

        # 1. Gazebo / PX4 MAVLink Okuma
        if mav_conn is not None and not mission_uploading:
            with mav_lock:
                for _ in range(10):
                    try:
                        msg = mav_conn.recv_match(
                            type=["HEARTBEAT", "GLOBAL_POSITION_INT", "MISSION_CURRENT", "STATUSTEXT", "COMMAND_ACK", "PARAM_VALUE"],
                            blocking=False,
                        )
                    except Exception:
                        msg = None
                    if msg is None:
                        break

                    mtype = msg.get_type()
                    if mtype == "STATUSTEXT":
                        print(f"[PX4] {msg.text}")
                    elif mtype == "COMMAND_ACK":
                        print(f"[ACK] cmd={msg.command}, result={msg.result}")
                    elif mtype == "PARAM_VALUE":
                        pid = msg.param_id
                        if isinstance(pid, bytes):
                            pid = pid.decode("utf-8", errors="ignore")
                        pid = pid.rstrip("\x00")
                        px4_params[pid] = float(msg.param_value)
                        update_speed_limits_from_px4()
                    # GCS heartbeat'lerini (ör. QGC) yoksay, sadece araç mesajlarını al
                    elif mtype == "HEARTBEAT":
                        if msg.type == mavutil.mavlink.MAV_TYPE_GCS:
                            continue
                        vehicle_mav_type = msg.type
                        mav_conn.target_system = msg.get_srcSystem()
                        mav_conn.target_component = msg.get_srcComponent()
                        last_mav_time = now
                        latest_telemetry["connected"] = True
                        latest_telemetry["armed"] = bool(
                            msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                        )
                        latest_telemetry["mode"] = decode_px4_mode(msg.custom_mode)
                        if not px4_params_requested:
                            request_px4_speed_params()
                            px4_params_requested = True
                    elif mtype == "GLOBAL_POSITION_INT":
                        last_mav_time = now
                        latest_telemetry["connected"] = True
                        latest_telemetry["lat"] = msg.lat / 1e7
                        latest_telemetry["lon"] = msg.lon / 1e7
                        rel_alt = msg.relative_alt / 1000.0
                        if not latest_telemetry.get("armed", False) and abs(rel_alt) < 0.4:
                            rel_alt = 0.0
                        latest_telemetry["alt"] = rel_alt
                        if msg.hdg != 65535:
                            latest_telemetry["heading"] = msg.hdg / 100.0
                        latest_telemetry["speed"] = math.hypot(msg.vx, msg.vy) / 100.0
                    elif mtype == "MISSION_CURRENT":
                        latest_telemetry["current_wp"] = msg.seq + 1

        connected = is_gazebo_connected()
        latest_telemetry["connected"] = connected
        if not connected and px4_params_requested:
            px4_params_requested = False
            px4_params.clear()
            latest_telemetry["min_speed"] = 1.0
            latest_telemetry["max_speed"] = 12.0
            latest_telemetry["speed_source"] = "VARSAYILAN"

        # 1b. Gazebo/PX4 İniş ve Motor Durdurma (Disarm) Takibi
        if connected:
            if latest_telemetry["alt"] >= 2.0:
                vehicle_has_climbed = True

            if not latest_telemetry["armed"]:
                if vehicle_has_climbed and landing_in_progress:
                    landing_in_progress = False
                    on_ground_since = None
            elif landing_in_progress and vehicle_has_climbed:
                at_land_wp = land_seq_index is not None and latest_telemetry["current_wp"] >= (land_seq_index + 1)
                if land_target_coords is not None and at_land_wp and latest_telemetry["mode"] != "AUTO.LAND":
                    d_lat_m = (land_target_coords[0] - latest_telemetry["lat"]) * 111320.0
                    d_lon_m = (land_target_coords[1] - latest_telemetry["lon"]) * (111320.0 * math.cos(math.radians(latest_telemetry["lat"])))
                    if math.hypot(d_lat_m, d_lon_m) < 6.0 and (now - last_land_cmd_time) > 2.0:
                        set_px4_mode(PX4_MAIN_MODE_AUTO, PX4_SUB_MODE_AUTO_LAND)
                        last_land_cmd_time = now

                if (latest_telemetry["mode"] in ("AUTO.LAND", "AUTO.RTL", "AUTO.LOITER") or at_land_wp):
                    if latest_telemetry["alt"] <= 0.8 and latest_telemetry["speed"] <= 0.4:
                        if on_ground_since is None:
                            on_ground_since = now
                        elif (now - on_ground_since) >= 1.5:
                            arm_vehicle(False, force=(disarm_attempts >= 1))
                            disarm_attempts += 1
                            on_ground_since = now
                    else:
                        on_ground_since = None
                        disarm_attempts = 0

        # 2. Offline Simülasyon (Sadece Gazebo bağlı değilse çalışır)
        if not connected:
            if mission_data["active"] and mission_data["waypoints"]:
                wps = mission_data["waypoints"]
                idx = mission_data["current_index"]

                if idx < len(wps):
                    target_wp = wps[idx]
                    latest_telemetry["current_wp"] = idx + 1
                    latest_telemetry["mode"] = f"OFFLINE GÖREV (WP {idx + 1}/{len(wps)})"
                    latest_telemetry["armed"] = True
                    latest_telemetry["speed"] = mission_data["flight_speed"]

                    cur_lat = latest_telemetry["lat"]
                    cur_lon = latest_telemetry["lon"]
                    if target_wp.get("action") == "rtl":
                        tar_lat = latest_telemetry.get("home_lat", RUNWAY_LAT)
                        tar_lon = latest_telemetry.get("home_lon", RUNWAY_LON)
                        latest_telemetry["mode"] = "OFFLINE RTL (PİSTE DÖNÜŞ)"
                        latest_telemetry["alt"] = max(0.0, latest_telemetry["alt"] - 4.0 * dt)
                    elif target_wp.get("action") == "land":
                        tar_lat = target_wp["lat"]
                        tar_lon = target_wp["lon"]
                        latest_telemetry["mode"] = f"OFFLINE İNİŞ (WP {idx + 1}/{len(wps)})"
                        latest_telemetry["alt"] = max(0.0, latest_telemetry["alt"] - 4.0 * dt)
                    else:
                        latest_telemetry["alt"] = mission_data["default_alt"]
                        tar_lat = target_wp["lat"]
                        tar_lon = target_wp["lon"]

                    d_lat = tar_lat - cur_lat
                    d_lon = tar_lon - cur_lon
                    dy = d_lat * 111320.0
                    dx = d_lon * (111320.0 * math.cos(math.radians(cur_lat)))
                    total_distance = math.hypot(dx, dy)

                    target_heading = math.degrees(math.atan2(dx, dy)) % 360
                    heading_err = (target_heading - latest_telemetry["heading"] + 180) % 360 - 180
                    turn_rate = 90.0 * dt
                    actual_turn = max(-turn_rate, min(turn_rate, heading_err))
                    latest_telemetry["heading"] = (latest_telemetry["heading"] + actual_turn) % 360

                    step_meters = mission_data["flight_speed"] * dt
                    if total_distance <= max(step_meters * 1.5, 3.0):
                        latest_telemetry["lat"] = tar_lat
                        latest_telemetry["lon"] = tar_lon
                        mission_data["current_index"] += 1
                        if mission_data["current_index"] >= len(wps):
                            mission_data["active"] = False
                            latest_telemetry["speed"] = 0.0
                            if target_wp.get("action") == "rtl":
                                latest_telemetry["alt"] = 0.0
                                latest_telemetry["armed"] = False
                                latest_telemetry["mode"] = "PISTTE (RTL TAMAMLANDI)"
                            elif target_wp.get("action") == "land":
                                latest_telemetry["alt"] = 0.0
                                latest_telemetry["armed"] = False
                                latest_telemetry["mode"] = "İNİŞ YAPILDI (LAND)"
                            else:
                                latest_telemetry["mode"] = "GÖREV TAMAMLANDI (DURDU)"
                    else:
                        move_fraction = step_meters / total_distance
                        latest_telemetry["lat"] += d_lat * move_fraction
                        latest_telemetry["lon"] += d_lon * move_fraction
                else:
                    mission_data["active"] = False
                    latest_telemetry["speed"] = 0.0
                    latest_telemetry["mode"] = "GÖREV BİTTİ"
            else:
                latest_telemetry["speed"] = 0.0
                if not gazebo_launching and not latest_telemetry["mode"].startswith(("DURDURULDU", "PISTTE", "GAZEBO")):
                    latest_telemetry["mode"] = "GAZEBO BEKLENİYOR (OFFLINE)"

        time.sleep(0.035)


def launch_gazebo():
    """Eski Gazebo/PX4 süreçlerini temizleyip PX4-SITL + Gazebo Classic simülasyonunu başlatır."""
    global gazebo_proc, gazebo_launching

    if gazebo_launching and gazebo_proc is not None and gazebo_proc.poll() is None:
        return True, "Gazebo zaten başlatılıyor."

    if not os.path.isdir(PX4_DIR):
        return False, f"PX4-Autopilot dizini bulunamadı: {PX4_DIR}"

    # iris_fpv_cam airframe linki yoksa otomatik oluştur
    airframes_dir = os.path.join(PX4_DIR, "build/px4_sitl_default/rootfs/etc/init.d-posix/airframes")
    fpv_link = os.path.join(airframes_dir, "10015_gazebo-classic_iris_fpv_cam")
    if os.path.isdir(airframes_dir) and not os.path.exists(fpv_link):
        try:
            os.symlink("10015_gazebo-classic_iris", fpv_link)
        except Exception:
            pass

    # Eski/takılı kalmış gzserver, gzclient ve px4 süreçlerini temizle (port 11345/4560 çakışmasını önler)
    subprocess.run(["pkill", "-9", "-f", "gzserver"], stderr=subprocess.DEVNULL)
    subprocess.run(["pkill", "-9", "-f", "gzclient"], stderr=subprocess.DEVNULL)
    subprocess.run(["pkill", "-9", "-x", "px4"], stderr=subprocess.DEVNULL)
    time.sleep(1.0)

    env = os.environ.copy()
    if not env.get("DISPLAY"):
        env["DISPLAY"] = ":0"
    env.setdefault("QT_X11_NO_MITSHM", "1")
    env["PX4_HOME_LAT"] = str(latest_telemetry["lat"])
    env["PX4_HOME_LON"] = str(latest_telemetry["lon"])
    env["PX4_HOME_ALT"] = "0.0"
    env["PX4_SIM_WORLD"] = "baylands"

    try:
        log_file = open("/tmp/px4_gazebo.log", "w")
        sitl_cwd = os.path.join(PX4_DIR, "build/px4_sitl_default/src/modules/simulation/simulator_mavlink")
        os.makedirs(sitl_cwd, exist_ok=True)
        gazebo_proc = subprocess.Popen(
            [
                "bash",
                os.path.join(PX4_DIR, "Tools/simulation/gazebo-classic/sitl_run.sh"),
                os.path.join(PX4_DIR, "build/px4_sitl_default/bin/px4"),
                "none",
                "iris_fpv_cam",
                "baylands",
                PX4_DIR,
                os.path.join(PX4_DIR, "build/px4_sitl_default"),
            ],
            cwd=sitl_cwd,
            env=env,
            stdout=log_file,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        gazebo_launching = True
        latest_telemetry["mode"] = "GAZEBO BAŞLATILIYOR..."
        print(f"[Gazebo] Başlatıldı (PID={gazebo_proc.pid}, DISPLAY={env['DISPLAY']})")
        return True, "Gazebo başlatılıyor..."
    except Exception as e:
        gazebo_launching = False
        return False, f"Gazebo başlatılamadı: {e}"


def launch_and_run_mission(waypoints, default_alt=25.0):
    """Gazebo bağlı değilse başlatır, bağlanınca görevi PX4'e yükleyip uçuşu başlatır."""
    global gazebo_launching, pending_mission

    # İlk waypoint mevcut konumdan çok uzaksa (>5 km), başlangıcı waypoint yakınında ayarla
    wp0_lat = float(waypoints[0]["lat"])
    wp0_lon = float(waypoints[0]["lon"])
    dist_deg = math.hypot(wp0_lat - latest_telemetry["lat"], wp0_lon - latest_telemetry["lon"])

    if is_gazebo_connected():
        # gzclient penceresi kapatılmışsa tekrar aç
        if subprocess.run(["pgrep", "-x", "gzclient"], stdout=subprocess.DEVNULL).returncode != 0:
            env = os.environ.copy()
            env.setdefault("DISPLAY", ":0")
            env.setdefault("QT_X11_NO_MITSHM", "1")
            subprocess.Popen(["gzclient"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        if dist_deg > 0.05:  # ~5 km'den uzaksa yeniden konumlandır
            print(f"[Mission] Uyarı: Hedef Gazebo konumundan çok uzak (dist_deg={dist_deg:.2f}). Gazebo yeni konumda yeniden başlatılıyor...")
        else:
            return send_mavlink_mission(waypoints, default_alt)

    if dist_deg > 0.05:
        latest_telemetry["lat"] = wp0_lat
        latest_telemetry["lon"] = wp0_lon

    pending_mission = (waypoints, default_alt)
    if gazebo_launching:
        return True, "Gazebo zaten açılıyor; bağlanınca yeni rota otomatik başlayacak."

    ok, msg = launch_gazebo()
    if not ok:
        pending_mission = None
        return False, msg

    def _wait_and_fly():
        global gazebo_launching, pending_mission
        deadline = time.time() + 90.0
        while time.time() < deadline:
            if is_gazebo_connected():
                # EKF / GPS home oturması için bekle
                time.sleep(5.0)
                if pending_mission:
                    wps, alt = pending_mission
                    pending_mission = None
                    ok_m, msg_m = send_mavlink_mission(wps, alt)
                    print(f"[Mission] {ok_m}: {msg_m}")
                gazebo_launching = False
                return
            time.sleep(0.5)
        gazebo_launching = False
        pending_mission = None
        latest_telemetry["mode"] = "GAZEBO BAĞLANTI ZAMAN AŞIMI"
        print("[Gazebo] 90 saniye içinde MAVLink bağlantısı kurulamadı.")

    threading.Thread(target=_wait_and_fly, daemon=True).start()
    return True, "Gazebo açılıyor! Bağlantı kurulunca görev otomatik başlayacak."


def execute_command(action, params):
    global latest_telemetry, mission_data, RUNWAY_LAT, RUNWAY_LON

    if action == "stop":
        mission_data["active"] = False
        if is_gazebo_connected():
            set_px4_mode(PX4_MAIN_MODE_AUTO, PX4_SUB_MODE_AUTO_LOITER)
            return True, "PX4 LOITER (Bekleme) moduna alındı."
        latest_telemetry["speed"] = 0.0
        latest_telemetry["mode"] = "DURDURULDU"
        return True, "Uçak anında durduruldu (Offline)."

    elif action == "clear_mission":
        mission_data["active"] = False
        mission_data["waypoints"] = []
        mission_data["current_index"] = 0
        latest_telemetry["current_wp"] = 0
        if is_gazebo_connected():
            with mav_lock:
                mav_conn.mav.mission_clear_all_send(
                    mav_conn.target_system,
                    mav_conn.target_component,
                    mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
                )
            return True, "PX4 görevi temizlendi."
        latest_telemetry["speed"] = 0.0
        latest_telemetry["mode"] = "HAZIR (HAREKETSİZ)"
        return True, "Rota temizlendi."

    elif action == "reset":
        mission_data["active"] = False
        mission_data["waypoints"] = []
        mission_data["current_index"] = 0
        if is_gazebo_connected():
            set_px4_mode(PX4_MAIN_MODE_AUTO, PX4_SUB_MODE_AUTO_RTL)
            return True, "PX4 Eve Dönüş (RTL) moduna alındı."
        latest_telemetry["lat"] = RUNWAY_LAT
        latest_telemetry["lon"] = RUNWAY_LON
        latest_telemetry["alt"] = 0.0
        latest_telemetry["speed"] = 0.0
        latest_telemetry["mode"] = "PISTTE (BEKLİYOR)"
        return True, "Simülasyon sıfırlandı."

    elif action == "set_position":
        lat = float(params.get("lat", RUNWAY_LAT))
        lon = float(params.get("lon", RUNWAY_LON))
        RUNWAY_LAT = lat
        RUNWAY_LON = lon
        mission_data["active"] = False
        if is_gazebo_connected():
            ok, msg = send_mavlink_mission([{"lat": lat, "lon": lon, "alt": mission_data["default_alt"]}])
            return ok, msg
        latest_telemetry["lat"] = lat
        latest_telemetry["lon"] = lon
        latest_telemetry["home_lat"] = lat
        latest_telemetry["home_lon"] = lon
        latest_telemetry["speed"] = 0.0
        latest_telemetry["alt"] = 0.0
        latest_telemetry["mode"] = "PISTTE (BEKLİYOR)"
        latest_telemetry["current_wp"] = 0
        return True, "Uçak seçilen konuma yerleştirildi (Offline)."

    elif action == "start_mission":
        wps = mission_data.get("waypoints", [])
        if not wps:
            return False, "Görev için yol noktası (waypoint) bulunamadı."
        return launch_and_run_mission(wps, mission_data.get("default_alt", 25.0))

    elif action == "set_speed":
        try:
            speed = float(params.get("speed"))
            min_spd = float(latest_telemetry.get("min_speed", 1.0))
            max_spd = float(latest_telemetry.get("max_speed", 12.0))
            if speed < min_spd or speed > max_spd:
                return False, f"Hız Gazebo/PX4 limitleri ({min_spd}–{max_spd} m/s) içinde olmalıdır."
            mission_data["flight_speed"] = speed
            latest_telemetry["flight_speed"] = speed
            if is_gazebo_connected():
                apply_px4_speed(speed)
                return True, f"PX4 seyir hızı {speed} m/s olarak ayarlandı."
            return True, f"Hız {speed} m/s olarak ayarlandı."
        except Exception:
            return False, "Geçersiz hız değeri."

    elif action == "set_altitude":
        try:
            alt = float(params.get("altitude"))
            if alt < 0 or alt > 50:
                return False, "İrtifa 0 ile 50 metre arasında olmalıdır."
            mission_data["default_alt"] = alt
            if is_gazebo_connected():
                apply_px4_altitude_limits(alt)
            return True, f"İrtifa {alt} metre olarak ayarlandı."
        except Exception:
            return False, "Geçersiz irtifa değeri."

    return True, "Komut alındı."


latest_jpeg_frame = None
latest_jpeg_time = 0.0
camera_lock = threading.Lock()


def camera_reader_loop():
    """Gazebo iris_fpv_cam UDP:5600 H.264 akışını GStreamer ile JPEG karelere dönüştürür."""
    global latest_jpeg_frame, latest_jpeg_time

    cmd = [
        "gst-launch-1.0", "-q",
        "udpsrc", "port=5600",
        "caps=application/x-rtp, media=(string)video, clock-rate=(int)90000, encoding-name=(string)H264",
        "!", "rtph264depay",
        "!", "avdec_h264",
        "!", "videoconvert",
        "!", "jpegenc", "quality=75",
        "!", "fdsink", "fd=1",
    ]
    while True:
        proc = None
        try:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            buf = bytearray()
            while True:
                chunk = proc.stdout.read(8192)
                if not chunk:
                    break
                buf.extend(chunk)
                while True:
                    start = buf.find(b"\xff\xd8")
                    if start == -1:
                        if len(buf) > 65536:
                            buf.clear()
                        break
                    end = buf.find(b"\xff\xd9", start + 2)
                    if end == -1:
                        if start > 0:
                            del buf[:start]
                        break
                    frame = bytes(buf[start : end + 2])
                    del buf[: end + 2]
                    with camera_lock:
                        latest_jpeg_frame = frame
                        latest_jpeg_time = time.time()
        except Exception:
            pass
        finally:
            if proc is not None:
                try:
                    proc.terminate()
                except Exception:
                    pass
        time.sleep(2.0)


class GCSRequestHandler(SimpleHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith("/api/telemetry"):
            telem = dict(latest_telemetry)
            telem["camera_active"] = (time.time() - latest_jpeg_time) < 2.5
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            self.end_headers()
            self.wfile.write(json.dumps(telem).encode("utf-8"))
            return
        elif self.path.startswith("/api/camera"):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            last_sent = None
            try:
                while True:
                    with camera_lock:
                        frame = latest_jpeg_frame
                    if frame is not None and frame is not last_sent:
                        last_sent = frame
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n")
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                        self.wfile.flush()
                    time.sleep(0.05)
            except Exception:
                return
        elif self.path == "/" or self.path == "/index.html":
            self.path = "/index.html"
        return super().do_GET()

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        post_data = self.rfile.read(length)

        if self.path == "/api/mission":
            try:
                req = json.loads(post_data.decode("utf-8"))
                wps = req.get("waypoints", [])
                if not wps:
                    res = {"status": "error", "message": "Nokta listesi boş!"}
                else:
                    mission_data["waypoints"] = wps
                    mission_data["current_index"] = 0
                    ok, msg = launch_and_run_mission(wps, mission_data["default_alt"])
                    res = {"status": "ok" if ok else "error", "message": msg}
            except Exception as e:
                res = {"status": "error", "message": str(e)}

            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(json.dumps(res).encode("utf-8"))
            return

        elif self.path == "/api/command":
            try:
                req = json.loads(post_data.decode("utf-8"))
                action = req.get("action")
                params = {k: v for k, v in req.items() if k != "action"}
                success, msg = execute_command(action, params)
                res = {"status": "ok" if success else "error", "message": msg}
            except Exception as e:
                res = {"status": "error", "message": str(e)}

            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(json.dumps(res).encode("utf-8"))
            return

        self.send_response(404)
        self.send_header("Content-Type", "application/json")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(json.dumps({"status": "error", "message": f"Bilinmeyen endpoint: {self.path}"}).encode("utf-8"))

    def log_message(self, format, *args):
        return


class ThreadedServer(ThreadingMixIn, HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def run_server():
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    port = 8080
    server = ThreadedServer(("0.0.0.0", port), GCSRequestHandler)
    print("=" * 60)
    print(f"Web-GCS Sunucusu Açıldı: http://localhost:{port}")
    print("=" * 60)

    t = threading.Thread(target=navigation_and_telemetry_loop, daemon=True)
    t.start()
    cam_t = threading.Thread(target=camera_reader_loop, daemon=True)
    cam_t.start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        server.server_close()


if __name__ == "__main__":
    run_server()
