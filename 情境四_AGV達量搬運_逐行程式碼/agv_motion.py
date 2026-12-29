"""沿用原 iw.hub 與路線，以三維運動學執行移動、裝卸及交接後才送完成回報。"""
import math
import numpy as np
from arm_motion import SceneObject


def rotation(yaw):
    a = math.radians(yaw)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


class CargoGroup:
    def __init__(self, stage, bin_id, cube_ids):
        self.box = SceneObject(stage, "/World/Bins/" + bin_id)
        self.cubes = {cid: SceneObject(stage, "/World/Cubes/" + cid) for cid in cube_ids}
        origin, yaw = self.box.position(), self.box.yaw()
        self.offsets = {cid: rotation(yaw).T @ (obj.position() - origin) for cid, obj in self.cubes.items()}

    def place(self, position, yaw):
        self.box.set_position(position); self.box.set_yaw(yaw)
        transform = rotation(yaw)
        for cid, obj in self.cubes.items():
            obj.set_position(np.asarray(position) + transform @ self.offsets[cid])
            obj.set_yaw(yaw)


class AgvMotion:
    def __init__(self, session, stage):
        self.session, self.stage = session, stage
        self.vehicles = {v["id"]: SceneObject(stage, "/World/AGVs/" + v["id"]) for v in session.config.get("agvs", [])}
        self.specs = {v["id"]: v for v in session.config.get("agvs", [])}
        self.stations = {s["id"]: s for s in session.config.get("stations", [])}
        self.groups = {}
        self.loaded = {}
        self.active = None
        self.stop_waiting = []
        self.unloaded_counts = {}

    def _dock(self, agv_id, station_id):
        station = self.stations[station_id]
        docks = station["docks"]
        original = self.specs[agv_id]
        if original["station_id"] == station_id:
            dock = next(d for d in docks if d["id"] == original["dock_id"])
        else:
            occupied = []
            for other_id, obj in self.vehicles.items():
                if other_id == agv_id:
                    continue
                for candidate in docks:
                    xy = np.asarray(station["center_xy_m"]) + candidate["offset_xy_m"]
                    if np.linalg.norm(obj.position()[:2] - xy) < .3:
                        occupied.append(candidate["id"])
            dock = next((d for d in docks if d["id"] not in occupied), None)
            if dock is None:
                raise ValueError(f"STATION_DOCKS_OCCUPIED: {station_id}")
        xy = np.asarray(station["center_xy_m"]) + dock["offset_xy_m"]
        return np.r_[xy, 0], float(dock["yaw_deg"])

    def actual_station(self, agv_id):
        position = self.vehicles[agv_id].position()
        for station_id, station in self.stations.items():
            for dock in station["docks"]:
                xy = np.asarray(station["center_xy_m"]) + dock["offset_xy_m"]
                if np.linalg.norm(position[:2] - xy) <= .08:
                    return station_id
        return None

    def _deck(self, agv_id):
        obj = self.vehicles[agv_id]
        spec = self.session.config["assets"][self.specs[agv_id]["type"]]
        deck = spec["cargo_deck"]
        offset = np.array([*deck["load_xy_m"], deck["top_z_m"] + .01])
        return obj.position() + rotation(obj.yaw()) @ offset, obj.yaw()

    def _unload_target(self, station_id, bin_id):
        station = self.stations[station_id]
        pad = station.get("receiving_surface")
        if pad:
            width, depth = pad["size_xy_m"]
            bw, bd = self.session.config["bin_size_xy_m"]
            columns, rows = max(1, int(width / (bw + .01))), max(1, int(depth / (bd + .01)))
            index = self.unloaded_counts.get(station_id, 0)
            if index >= columns * rows:
                raise ValueError("RECEIVING_SURFACE_FULL")
            center = np.asarray(station["center_xy_m"]) + pad["offset_xy_m"]
            xy = center + [(index % columns - (columns - 1) / 2) * (bw + .01),
                           (index // columns - (rows - 1) / 2) * (bd + .01)]
            return np.r_[xy, pad["top_z_m"] + .01], 0.0
        if station["kind"] == "PICKUP":
            box = next(b for b in self.session.config["bins"] if b["id"] == bin_id)
            return np.asarray(box["position_m"]), 0.0
        return np.array([*station["center_xy_m"], .01]), 0.0

    def start(self, command):
        if self.active:
            return {"accepted": False, "reason": "AGV_CONTROLLER_BUSY"}
        p = command["payload"]
        obj = self.vehicles[p["agv_id"]]
        kind = command["kind"]
        active = {"command": command, "elapsed": 0.0}
        if kind in {"MOVE_AGV", "MOVE_EMPTY_AGV"}:
            goal, yaw = self._dock(p["agv_id"], p["station_id"])
            start = obj.position()
            aisle = self.session.config["route"]["aisle_y_m"]
            points = [np.array([start[0], aisle, 0]), np.array([goal[0], aisle, 0]), goal]
            if np.linalg.norm(start - goal) < .02:
                points = [goal]
            active.update(points=points, index=0, target_yaw=yaw)
        else:
            if self.actual_station(p["agv_id"]) != p["station_id"]:
                return {"accepted": False, "reason": "ACTUAL_AGV_STATION_MISMATCH"}
            group = self.groups.get(p["bin_id"])
            if group is None:
                group = CargoGroup(self.stage, p["bin_id"], p["cube_ids"])
                self.groups[p["bin_id"]] = group
            if kind == "LOAD_CARGO":
                target, yaw = self._deck(p["agv_id"])
            elif kind == "HANDOVER_CARGO":
                if self.actual_station(p["replacement_agv_id"]) != p["station_id"]:
                    return {"accepted": False, "reason": "REPLACEMENT_NOT_AT_HANDOVER_STATION"}
                target, yaw = self._deck(p["replacement_agv_id"])
            else:
                target, yaw = self._unload_target(p["station_id"], p["bin_id"])
            active.update(group=group, origin=group.box.position(), target=target,
                          start_yaw=group.box.yaw(), target_yaw=yaw)
        self.active = active
        self.session.status = f"{p['agv_id']}: {kind} -> {p['station_id']}"
        self.session.log("AGV_ACTION_STARTED", command_id=command["id"], kind=kind, agv_id=p["agv_id"])
        return {"accepted": True}

    def _confirm_stop(self, stop):
        import factory_library as f
        agv_id = stop["payload"]["agv_id"]
        f.confirm_agv_stopped(self.session.state, stop["id"] + "_STOP", stop["id"], agv_id,
                             self.actual_station(agv_id), agv_id in self.loaded)

    def stop(self, command):
        agv_id = command["payload"]["agv_id"]
        if self.active:
            p = self.active["command"]["payload"]
            if agv_id in (p["agv_id"], p.get("replacement_agv_id")):
                if self.active["command"]["kind"] not in {"MOVE_AGV", "MOVE_EMPTY_AGV"}:
                    self.stop_waiting.append(command)
                    return {"accepted": True}
                self.active = None
        self._confirm_stop(command)
        return {"accepted": True}

    def _follow_loaded(self):
        moving_bin = self.active["command"]["payload"].get("bin_id") if self.active and "group" in self.active else None
        for agv_id, group in self.loaded.items():
            if group.box.path.rsplit("/", 1)[-1] != moving_bin:
                group.place(*self._deck(agv_id))

    def step(self, dt):
        import factory_library as f
        self._follow_loaded()
        if not self.active:
            return
        a = self.active; command = a["command"]; p = command["payload"]; kind = command["kind"]
        if kind in {"MOVE_AGV", "MOVE_EMPTY_AGV"}:
            obj = self.vehicles[p["agv_id"]]
            target = a["points"][a["index"]]
            delta = target - obj.position()
            distance = np.linalg.norm(delta)
            speed = self.session.settings["agv_speed_m_s"]
            if distance > .002:
                obj.set_yaw(math.degrees(math.atan2(delta[1], delta[0])))
                obj.set_position(obj.position() + delta * min(1.0, speed * dt / distance))
            self._follow_loaded()
            if np.linalg.norm(obj.position() - target) > .003:
                return
            a["index"] += 1
            if a["index"] < len(a["points"]):
                return
            obj.set_yaw(a["target_yaw"])
            self._follow_loaded()
            if self.actual_station(p["agv_id"]) != p["station_id"]:
                raise RuntimeError("AGV arrival tolerance not reached; no arrival report was sent.")
            if kind == "MOVE_EMPTY_AGV":
                f.confirm_vehicle_position(self.session.state, command["id"] + "_ARRIVED", command["id"], p["agv_id"], p["station_id"])
            else:
                f.confirm_arrival(self.session.state, command["id"] + "_ARRIVED", command["id"], p["agv_id"], p["station_id"])
        else:
            a["elapsed"] += dt
            fraction = min(1.0, a["elapsed"] / self.session.settings["cargo_transfer_seconds"])
            smooth = fraction * fraction * (3 - 2 * fraction)
            position = a["origin"] + (a["target"] - a["origin"]) * smooth
            position[2] += math.sin(math.pi * fraction) * .12
            yaw_delta = (a["target_yaw"] - a["start_yaw"] + 180) % 360 - 180
            a["group"].place(position, a["start_yaw"] + yaw_delta * smooth)
            if fraction < 1:
                return
            a["group"].place(a["target"], a["target_yaw"])
            if np.linalg.norm(a["group"].box.position() - a["target"]) > .01:
                raise RuntimeError("Cargo transfer pose not reached; no completion report was sent.")
            if kind == "LOAD_CARGO":
                self.loaded[p["agv_id"]] = a["group"]
                f.confirm_loading(self.session.state, command["id"] + "_LOADED", command["id"], p["agv_id"], p["bin_id"], p["cube_ids"])
                if p["agv_id"] in self.session.fault_after_loading:
                    self.session.fault_after_loading.remove(p["agv_id"])
                    f.report_agv_fault(self.session.state, p["agv_id"], "SCHEDULED_LOADED_FAULT")
            elif kind == "HANDOVER_CARGO":
                self.loaded.pop(p["agv_id"], None)
                self.loaded[p["replacement_agv_id"]] = a["group"]
                f.confirm_cargo_handover(self.session.state, command["id"] + "_HANDOVER", command["id"],
                                         p["agv_id"], p["replacement_agv_id"], p["bin_id"], p["cube_ids"], p["station_id"])
            else:
                self.loaded.pop(p["agv_id"], None)
                reporter = f.confirm_recovery_unload if kind == "RECOVERY_UNLOAD" else f.confirm_unloading
                reporter(self.session.state, command["id"] + "_UNLOADED", command["id"], p["agv_id"],
                         p["bin_id"], p["cube_ids"], p["station_id"], a["target"].tolist())
                self.unloaded_counts[p["station_id"]] = self.unloaded_counts.get(p["station_id"], 0) + 1
        self.session.status = f"{p['agv_id']}: confirmed {kind} at {p['station_id']}"
        self.session.log("VISIBLE_AGV_ACTION_CONFIRMED", command_id=command["id"], kind=kind, agv_id=p["agv_id"])
        self.active = None
        waiting, self.stop_waiting = self.stop_waiting, []
        for stop in waiting:
            self._confirm_stop(stop)
