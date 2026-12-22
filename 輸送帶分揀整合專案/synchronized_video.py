"""直接擷取 Isaac Sim 的三維相機與真實程式碼執行位置，輸出同步並排影片。"""
from collections import OrderedDict
from datetime import datetime, timezone
from pathlib import Path
from time import monotonic
import json
import os
import shutil
import subprocess


class SynchronizedCodeVideo:
    """每一畫格使用同一次模擬更新後的相機影像、設備狀態及 Python 行事件。"""

    def __init__(self, output_path, ffmpeg_executable=None, fps=10):
        from PIL import Image, ImageDraw, ImageFont
        self.Image, self.ImageDraw = Image, ImageDraw
        self.output = Path(output_path).resolve()
        if self.output.exists():
            raise FileExistsError("The video output already exists: " + str(self.output))
        candidate = ffmpeg_executable or shutil.which("ffmpeg")
        if not candidate or not Path(candidate).is_file():
            raise FileNotFoundError("FFmpeg is required; pass --ffmpeg-executable or put ffmpeg on PATH.")
        self.ffmpeg, self.fps = str(candidate), int(fps)
        self.output.parent.mkdir(parents=True, exist_ok=True)
        fonts = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
        self.font = ImageFont.truetype(str(fonts / "msjh.ttc"), 22)
        self.heading = ImageFont.truetype(str(fonts / "msjh.ttc"), 28)
        self.small = ImageFont.truetype(str(fonts / "msjh.ttc"), 17)
        self.code_font = ImageFont.truetype(str(fonts / "consola.ttf"), 17)
        self.code_cjk_font = ImageFont.truetype(str(fonts / "msjh.ttc"), 17)
        self.session = self.trace = self.camera = self.process = self.log_handle = None
        self.started = None
        self.started_utc = None
        self.completed_at = None
        self.last_image = None
        self.preview_path = None
        self.frames_written = 0
        self.next_capture = 0.
        self.manifest = []
        self.code_cache = OrderedDict()

    def bind(self, session, trace):
        from isaacsim.sensors.camera import Camera
        self.session, self.trace = session, trace
        self.preview_path = session.runtime / "synchronized_video_preview.png"
        self.camera = Camera(prim_path=session.builder.OVERVIEW, name="code_video_overview",
                             resolution=(1120, 760))
        self.camera.initialize()

    @property
    def ready(self):
        return self.started is not None

    def status(self):
        return {"requested": True, "ready": self.ready, "output": str(self.output),
                "preview_file": str(self.preview_path), "fps": self.fps,
                "frames_written": self.frames_written,
                "elapsed_s": 0 if not self.ready else monotonic() - self.started,
                "started_utc": self.started_utc}

    def _wrap(self, text, font, width):
        rows, current = [], ""
        for character in text:
            if current and font.getlength(current + character) > width:
                rows.append(current); current = ""
            current += character
        rows.append(current)
        return rows

    def _source_image(self, hit):
        key = (hit["file"], hit["line"], hit["source_sha256"])
        if key in self.code_cache:
            self.code_cache.move_to_end(key)
            return self.code_cache[key]
        image = self.Image.new("RGB", (800, 850), "#10151e")
        draw = self.ImageDraw.Draw(image)
        source = hit["source_lines"]
        selected = hit["line"] - 1
        before, row_count = [], 0
        first = max(0, (selected // 12) * 12 - 4)
        for index in range(first, selected):
            font = self.code_cjk_font if any(ord(c) > 127 for c in source[index]) else self.code_font
            wrapped = self._wrap(source[index], font, 708)
            before.append((index, wrapped, font)); row_count += len(wrapped)
        while row_count > 26 and before:
            row_count -= len(before.pop(0)[1])
        rows = before
        for index in range(selected, min(len(source), selected + 30)):
            font = self.code_cjk_font if any(ord(c) > 127 for c in source[index]) else self.code_font
            rows.append((index, self._wrap(source[index], font, 708), font))
        y = 8
        for index, wrapped, font in rows:
            if y >= 832:
                break
            selected_line = index == selected
            if selected_line:
                draw.rectangle((0, y - 2, 799, min(849, y + len(wrapped) * 25)), fill="#59441e")
                draw.polygon([(7, y + 5), (17, y + 11), (7, y + 17)], fill="#ffc74a")
            draw.text((23, y), str(index + 1).rjust(4), font=self.code_font,
                      fill="#ffc74a" if selected_line else "#758ba2")
            for continuation, text in enumerate(wrapped):
                draw.text((79, y), text or " ", font=font,
                          fill="#fff0b2" if selected_line else "#dbe4ee")
                y += 25
                if y >= 842:
                    break
        self.code_cache[key] = image
        if len(self.code_cache) > 8:
            self.code_cache.popitem(last=False)
        return image

    def _compose(self, rgba, hit):
        import numpy as np
        pixels = np.asarray(rgba)[..., :3]
        if pixels.dtype != np.uint8:
            pixels = np.clip(pixels * (255 if pixels.max() <= 1 else 1), 0, 255).astype(np.uint8)
        image = self.Image.new("RGB", (1920, 1080), "#10151e")
        image.paste(self.Image.fromarray(pixels), (0, 0))
        draw = self.ImageDraw.Draw(image)
        draw.rectangle((0, 0, 1119, 46), fill="#192230")
        draw.text((20, 7), "ISAAC SIM  ·  3D CONVEYOR", font=self.heading, fill="#dbe4ee")
        with self.session.state._lock:
            cubes = list(self.session.state.data["cubes"].values())
            total = len(cubes)
            observed = sum(c["detected_color_id"] is not None for c in cubes)
            placed = sum(c["status"] == "PLACED" for c in cubes)
            bins = {key: len(box["cube_ids"]) for key, box in self.session.state.data["bins"].items()}
        with self.session.lock:
            instruction = next((event["instruction"] for event in reversed(self.session.messages)
                                if event["event"] == "INSTRUCTION_QUEUED"), "等待中文指令")
        draw.text((22, 780), "中文指令", font=self.heading, fill="#6fd8be")
        for index, row in enumerate(self._wrap(instruction, self.font, 1075)[:2]):
            draw.text((22, 823 + index * 29), row, font=self.font, fill="#dbe4ee")
        draw.text((22, 895), "相機判色 " + str(observed) + "/" + str(total)
                  + "    已確認入箱 " + str(placed) + "/" + str(total),
                  font=self.heading, fill="#8ae1ba")
        draw.text((22, 944), "   |   ".join(key + ": " + str(value) for key, value in bins.items()),
                  font=self.font, fill="#b6cbdf")
        for index, row in enumerate(self._wrap(self.session.status, self.small, 1080)[:2]):
            draw.text((22, 989 + index * 25), row, font=self.small, fill="#98adc4")
        draw.line((1119, 0, 1119, 1080), fill="#40536a", width=2)
        draw.text((1139, 16), "Python 真實執行程式碼", font=self.heading, fill="#6fd8be")
        if hit:
            draw.text((1139, 60), Path(hit["file"]).name, font=self.font, fill="#a9c9f4")
            label = hit["function"] + "  |  第 " + str(hit["line"]) + " 行"
            for index, row in enumerate(self._wrap(label, self.small, 755)[:2]):
                draw.text((1139, 96 + index * 23), row, font=self.small, fill="#ffd87d")
            context = "  ".join(str(key) + "=" + str(value) for key, value in hit["context"].items())
            draw.text((1139, 148), context[:90], font=self.small, fill="#98adc4")
            image.paste(self._source_image(hit), (1120, 185))
            draw = self.ImageDraw.Draw(image)
            draw.text((1139, 1046), "line 事件 #" + str(hit["sequence"])
                      + "  ·  " + str(hit["age_ms"]) + " ms 前", font=self.small, fill="#98adc4")
        else:
            draw.text((1145, 230), "等待實際的 Python line 事件", font=self.font, fill="#98adc4")
        return image, observed, placed

    def _start_encoder(self):
        self.log_handle = (self.session.runtime / "synchronized_video_encoder.log").open("wb")
        command = [self.ffmpeg, "-hide_banner", "-loglevel", "error", "-f", "rawvideo",
                   "-pixel_format", "rgb24", "-video_size", "1920x1080", "-framerate", str(self.fps),
                   "-i", "pipe:0", "-an", "-c:v", "libx264", "-threads", "4", "-preset", "veryfast",
                   "-crf", "20", "-g", str(self.fps * 2), "-pix_fmt", "yuv420p",
                   "-movflags", "+faststart", "-n", str(self.output)]
        options = {"creationflags": subprocess.CREATE_NO_WINDOW} if os.name == "nt" else {}
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                        stderr=self.log_handle, **options)
        self.started = monotonic()
        self.started_utc = datetime.now(timezone.utc).isoformat()

    def step(self):
        import omni.replicator.core as rep
        if not self.session.camera_ready or monotonic() < self.next_capture:
            return
        rep.orchestrator.step(delta_time=0., pause_timeline=False)
        rgba = self.camera.get_rgba()
        if rgba is None or rgba.ndim != 3 or rgba.size == 0:
            return
        hit = self.trace.snapshot()["latest"]
        image, observed, placed = self._compose(rgba, hit)
        if not self.ready:
            image.save(self.preview_path)
            self._start_encoder()
        now = monotonic()
        target_frame = max(self.frames_written, round((now - self.started) * self.fps))
        if self.last_image is not None and self.frames_written < target_frame:
            previous = self.last_image.tobytes()
            while self.frames_written < target_frame:
                self.process.stdin.write(previous)
                self.frames_written += 1
        self.process.stdin.write(image.tobytes())
        self.frames_written += 1
        self.last_image = image
        self.manifest.append({"frame": self.frames_written - 1,
                              "video_time_s": (self.frames_written - 1) / self.fps,
                              "time_utc": datetime.now(timezone.utc).isoformat(),
                              "observed": observed, "placed": placed,
                              "trace_sequence": None if not hit else hit["sequence"],
                              "file": None if not hit else hit["file"],
                              "line": None if not hit else hit["line"]})
        self.next_capture = now + 1 / self.fps
        if self.session.belt_state == "COMPLETED" and self.completed_at is None:
            self.completed_at = now

    def close(self):
        if self.process:
            self.process.stdin.close()
            code = self.process.wait(timeout=30)
            self.log_handle.close()
            if code:
                raise RuntimeError("FFmpeg did not finish the synchronized video; see the encoder log.")
            (self.session.runtime / "synchronized_video_frames.jsonl").write_text(
                "".join(json.dumps(row, ensure_ascii=False) + "\n" for row in self.manifest), encoding="utf-8")
        product = getattr(self.camera, "_render_product", None)
        if product is not None and callable(getattr(product, "destroy", None)):
            product.destroy()
