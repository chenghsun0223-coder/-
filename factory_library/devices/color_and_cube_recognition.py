"""管理色票與唯一方塊 ID，並僅依相機 RGB 觀測產生判色結果。"""
from copy import deepcopy
from hashlib import sha256
from statistics import median
import json
import math

from ..state_tracking.progress_and_event_log import (
    atomic, require, identifier, positive, vector, english_label, once_report,
)
from .equipment_and_regions import _new, location, require_camera


def _swatch(state, rgb_srgb, edited_id=None):
    rgb = vector(rgb_srgb, "rgb_srgb")
    require(all(0 <= x <= 1 for x in rgb), "INVALID_RGB", "sRGB 各通道必須介於 0 與 1。")
    require(not any(c["id"] != edited_id and c["enabled"] and c["rgb_srgb"] == rgb
                    for c in state.data["colors"].values()),
            "DUPLICATE_SWATCH", "色票與其他有效顏色完全相同，將造成判色歧義。")
    return rgb


def _invalidate_observations(state):
    for cube in state.data["cubes"].values():
        if cube["status"] in {"AVAILABLE", "ASSIGNED"}:
            cube.update(detected_color_id=None, observation=None)


@atomic
def add_color(state, id, display_name_en, rgb_srgb):
    _new(state, "colors", id)
    english_label(display_name_en)
    rgb = _swatch(state, rgb_srgb)
    state.data["colors"][id] = {"id": id, "display_name_en": display_name_en, "rgb_srgb": rgb,
                                 "enabled": True, "status": "ACTIVE"}
    _invalidate_observations(state)
    state.emit("COLOR_ADDED", [id])
    return state.data["colors"][id]


@atomic
def update_color(state, id, display_name_en, rgb_srgb):
    color = state.get("colors", id)
    english_label(display_name_en)
    rgb = _swatch(state, rgb_srgb, id)
    color.update(display_name_en=display_name_en, rgb_srgb=rgb)
    _invalidate_observations(state)
    state.emit("COLOR_UPDATED", [id])
    return color


@atomic
def replace_color(state, old_color_id, new_color_id, display_name_en, rgb_srgb):
    color = state.get("colors", old_color_id)
    identifier(new_color_id)
    require(new_color_id not in state.data["colors"], "DUPLICATE_ID", "替換後的顏色 ID 已存在。")
    english_label(display_name_en)
    rgb = _swatch(state, rgb_srgb, old_color_id)
    del state.data["colors"][old_color_id]
    color.update(id=new_color_id, display_name_en=display_name_en, rgb_srgb=rgb)
    state.data["colors"][new_color_id] = color
    rule = state.data["sorting_rules"].pop(old_color_id, None)
    if rule:
        rule["color_id"] = new_color_id
        state.data["sorting_rules"][new_color_id] = rule
    for recipe in state.data["recipes"].values():
        if old_color_id in recipe["counts"]:
            recipe["counts"][new_color_id] = recipe["counts"].pop(old_color_id)
    if state.data["batch_recipe"]:
        recipe_id = state.data["batch_recipe"]["id"]
        state.data["batch_recipe"] = deepcopy(state.data["recipes"][recipe_id])
    for task in state.data["tasks"].values():
        if task.get("color_id") == old_color_id and task["status"] != "COMPLETED":
            task["color_id"] = new_color_id
    _invalidate_observations(state)
    state.emit("COLOR_REPLACED", [old_color_id, new_color_id])
    return color


@atomic
def register_cube(state, id, location_id, position_m, size_m, slot=None, weight_kg=None):
    """登錄現有場景物件，不讀取或接受場景預設顏色作為相機觀測。"""
    _new(state, "cubes", id)
    area = location(state, location_id)
    position = vector(position_m)
    positive(size_m, "size_m")
    if weight_kg is not None:
        positive(weight_kg, "weight_kg")
    if area.get("kind") != "CONVEYOR":
        if slot is None:
            occupied = {c["slot"] for c in state.data["cubes"].values() if c["location_id"] == location_id}
            slot = next((i for i in range(area["capacity"]) if i not in occupied), None)
        require(type(slot) is int and 0 <= slot < area["capacity"], "INVALID_SLOT", "來源區格號不合法或容量不足。")
        require(not any(c["location_id"] == location_id and c["slot"] == slot for c in state.data["cubes"].values()),
                "SLOT_OCCUPIED", "方塊來源格位已使用。")
    state.data["cubes"][id] = {"id": id, "location_id": location_id, "position_m": position,
                                "size_m": size_m, "slot": slot, "weight_kg": weight_kg,
                                "status": "AVAILABLE", "detected_color_id": None, "observation": None,
                                "batch_id": None, "task_id": None, "owner_arm_id": None,
                                "destination_id": None, "original_destination_id": None,
                                "command_id": None, "held": False, "container_id": None}
    state.emit("CUBE_REGISTERED", [id, location_id])
    return state.data["cubes"][id]


@atomic
def register_batch(state, id, cube_ids):
    _new(state, "batches", id)
    require(isinstance(cube_ids, list) and cube_ids and len(set(cube_ids)) == len(cube_ids),
            "INVALID_CUBE_IDS", "批次須包含不重複的現有方塊 ID。")
    maximum = state.data["catalog"].get("limits", {}).get("max_cubes_per_batch")
    require(maximum is None or len(cube_ids) <= maximum, "BATCH_TOO_LARGE", "批次方塊總量超過型錄上限。")
    for cube_id in cube_ids:
        cube = state.get("cubes", cube_id)
        require(cube["batch_id"] is None and cube["status"] == "AVAILABLE", "CUBE_ALREADY_BATCHED", "方塊已屬於其他批次或作業。")
        cube["batch_id"] = id
    state.data["batches"][id] = {"id": id, "cube_ids": list(cube_ids)}
    state.emit("BATCH_REGISTERED", [id, *cube_ids])
    return state.data["batches"][id]


def classify_rgb_patch_against_palette(rgb_patch, colors_by_id, palette_distance_threshold=.30):
    """沿用 1.4.0 的亮前景、色度距離、支持像素及次佳候選歧義檢查。"""
    require(type(palette_distance_threshold) in (int, float)
            and math.isfinite(palette_distance_threshold) and 0 < palette_distance_threshold <= .5,
            "INVALID_THRESHOLD", "判色距離門檻必須介於 0 與 0.5 之間。")
    image = rgb_patch.tolist() if hasattr(rgb_patch, "tolist") else rgb_patch
    if not isinstance(image, (list, tuple)) or not image:
        return None, 0, float("inf")
    pixels = []
    width = None
    for row in image:
        if not isinstance(row, (list, tuple)) or not row or (width is not None and len(row) != width):
            return None, 0, float("inf")
        width = len(row)
        for pixel in row:
            if not isinstance(pixel, (list, tuple)) or len(pixel) < 3:
                return None, 0, float("inf")
            channels = [float(x) for x in pixel[:3]]
            if not all(math.isfinite(x) for x in channels):
                return None, 0, float("inf")
            pixels.append(channels)
    if not pixels:
        return None, 0, float("inf")
    scale = 255.0 if max(max(p) for p in pixels) > 1 else 1.0
    pixels = [[min(1.0, max(0.0, x / scale)) for x in p] for p in pixels]
    brightness = sorted(max(p) for p in pixels)
    # NumPy 預設 quantile 的線性內插公式，以標準函式庫保持相同門檻行為。
    index = (len(brightness) - 1) * .84
    lower, upper = math.floor(index), math.ceil(index)
    quantile = brightness[lower] + (brightness[upper] - brightness[lower]) * (index - lower)
    floor = max(.70, quantile)
    foreground = [p for p in pixels if max(p) >= floor and max(p) - min(p) >= .02]
    if not foreground:
        return None, 0, float("inf")
    chroma = [[x / max(sum(p), 1e-6) for x in p] for p in foreground]
    candidates = []
    for color_id, color in colors_by_id.items():
        if not color.get("enabled"):
            continue
        target = color["rgb_srgb"]
        target = [x / max(sum(target), 1e-6) for x in target]
        distances = [math.dist(p, target) for p in chroma]
        candidates.append((color_id, sum(d <= palette_distance_threshold for d in distances), median(distances)))
    if not candidates:
        return None, 0, float("inf")
    candidates.sort(key=lambda item: (-item[1], item[2], item[0]))
    color_id, count, distance = candidates[0]
    runner_up = candidates[1][1] if len(candidates) > 1 else 0
    if count < 10 or runner_up >= max(10, math.ceil(count * .30)):
        return None, count, distance
    return color_id, count, distance


@atomic
def record_camera_observation(state, report_id, camera_id, cube_id, rgb_patch):
    """可信任的相機介接回報裁切影像；未知或模糊的結果保留 None。"""
    image = rgb_patch.tolist() if hasattr(rgb_patch, "tolist") else rgb_patch
    image_hash = sha256(json.dumps(image, allow_nan=True, separators=(",", ":")).encode("utf-8")).hexdigest()
    payload = {"type": "CAMERA_OBSERVATION", "camera_id": camera_id, "cube_id": cube_id,
               "image_hash": image_hash}

    def apply():
        cube = state.get("cubes", cube_id)
        require(cube["status"] in {"AVAILABLE", "ASSIGNED"}, "CUBE_IN_MOTION", "不可覆寫搬運中或已完成方塊的觀測。")
        require_camera(state, camera_id, cube["location_id"])
        color_id, pixels, distance = classify_rgb_patch_against_palette(image, state.data["colors"])
        observation = {"camera_id": camera_id, "report_id": report_id, "image_hash": image_hash,
                       "detected_color_id": color_id, "supporting_pixels": pixels,
                       "palette_distance": distance if math.isfinite(distance) else None}
        cube.update(detected_color_id=color_id, observation=observation)
        state.emit("CAMERA_CLASSIFIED" if color_id else "CAMERA_COLOR_UNKNOWN",
                   [cube_id, camera_id, cube["batch_id"], cube["location_id"]], **observation)
        return observation

    return once_report(state, report_id, payload, apply)


@atomic(affects_planning=False)
def report_cube_position(state, report_id, cube_id, position_m):
    """保存位置觀測與去重紀錄；計畫執行時另以最新座標檢查可達性，不改變方塊歸屬。"""
    position = vector(position_m)
    payload = {"type": "CUBE_POSITION", "cube_id": cube_id, "position_m": position}

    def apply():
        cube = state.get("cubes", cube_id)
        require(cube["status"] in {"AVAILABLE", "ASSIGNED"}, "CUBE_IN_MOTION", "搬運中的位置須由對應動作回報。")
        cube["position_m"] = position
        state.emit("CUBE_POSITION_OBSERVED", [cube_id, cube["location_id"]], position_m=position)
        return {"cube_id": cube_id, "position_m": position}

    return once_report(state, report_id, payload, apply)


@atomic
def report_cube_weight(state, report_id, cube_id, weight_kg):
    positive(weight_kg, "weight_kg")
    payload = {"type": "CUBE_WEIGHT", "cube_id": cube_id, "weight_kg": weight_kg}

    def apply():
        cube = state.get("cubes", cube_id)
        cube["weight_kg"] = weight_kg
        state.emit("CUBE_WEIGHT_RECORDED", [cube_id, cube["container_id"]], weight_kg=weight_kg)
        from ..agv_transport.bin_loading_and_dispatch import evaluate_shipping
        shipping = evaluate_shipping(state, cube["container_id"]) if cube["container_id"] else None
        return {**payload, "shipping": shipping}

    return once_report(state, report_id, payload, apply)
