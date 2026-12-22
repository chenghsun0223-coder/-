"""依真實執行紀錄將影片右側整理為單向捲動的程式流程導讀。"""
from bisect import bisect_left
from pathlib import Path
from tempfile import TemporaryDirectory
import argparse
import ast
import hashlib
import json
import os
import subprocess


def _read_records(path):
    return [json.loads(line) for line in Path(path).read_text(encoding="utf-8").splitlines()
            if line.strip()]


def build_sequential_steps(session_directory, source_root, frame_count, fps=40,
                           minimum_hold_s=0.45):
    """選出有來源可核對的關鍵行，依已錄下的畫格安排單向閱讀順序。"""
    session, root = Path(session_directory), Path(source_root).resolve()
    samples = _read_records(session / "synchronized_video_frames.jsonl")
    trace = _read_records(session / "execution_trace.jsonl")
    if not samples or not trace:
        raise ValueError("The recording needs frame samples and actual Python line events.")
    sequences = [row["trace_sequence"] for row in samples]
    if sequences != sorted(sequences):
        raise ValueError("Frame samples are not in execution order.")
    sources, seen, steps = {}, set(), []
    phases = {0: "接近並下降到方塊", 2: "閉合夾爪", 3: "抬起方塊",
              4: "移到目的料箱", 5: "下降到放置位置", 6: "鬆開夾爪",
              7: "收回手臂並返回待命"}
    for hit in trace:
        relative = Path(hit["file"])
        path = (root / relative).resolve()
        if not path.is_relative_to(root):
            raise ValueError("A source path is outside the project.")
        if path not in sources:
            raw = path.read_bytes()
            text = raw.decode("utf-8-sig")
            sources[path] = (hashlib.sha256(raw).hexdigest(), text.splitlines(), ast.parse(text))
        digest, lines, tree = sources[path]
        if digest != hit["source_sha256"]:
            raise ValueError("The recorded source has changed: " + str(relative))
        line = lines[hit["line"] - 1].strip()
        function, context = hit["function"], hit["context"]
        key = label = None
        if function == "ConveyorSession._observe" and "image = self.camera.get_rgba()" in line:
            key, label = ("camera_ready",), "讀取實際三維相機畫面"
        elif function == "ConveyorSession.submit" and "self.queue.put(" in line:
            key, label = ("instruction",), "接收中文指令，排入工作佇列"
        elif function == "ConveyorPlanner.__call__" and "with build_opener(" in line:
            key, label = ("llm",), "送交 Ollama，等待結構化計畫"
        elif function == "execute_plan" and "return _commit_plan(" in line:
            key, label = ("plan",), "呼叫計畫驗證與執行"
        elif function == "ConveyorSession._advance_belt" and "shape.set_position(" in line:
            key, label = ("belt",), "啟動輸送帶，依回報更新位置"
        elif function == "ConveyorSession._observe" and "record_camera_observation(" in line:
            key, label = ("classification",), "以相機影像判色，建立分揀工作"
        elif function == "ArmMotion.step":
            cube, phase = context.get("cube_id"), context.get("phase")
            if cube and phase in phases and "robot.apply(" in line:
                if phase != 3:
                    key, label = ("phase", cube, phase), phases[phase]
            if cube and phase == 3 and "cube.set_position(robot.tip()" in line:
                key, label = ("phase", cube, phase), phases[phase]
            if cube and "f.confirm_grasp(" in line:
                key, label = ("grasp", cube), "回報夾取結果，確認方塊已在手上"
            if cube and "f.confirm_place(" in line:
                key, label = ("place", cube), "回報實際放置，更新入箱數量"
        elif function == "ConveyorSession.step" and "self.status = \"Batch completed:" in line:
            key, label = ("complete",), "整批入箱完成，手臂已歸位"
        if key is None or key in seen:
            continue
        sample_index = bisect_left(sequences, hit["sequence"])
        if sample_index == len(samples):
            raise ValueError("A selected event has no corresponding captured video frame.")
        statements = [node for node in ast.walk(tree) if isinstance(node, ast.stmt)
                      and node.lineno <= hit["line"] <= node.end_lineno]
        node = min(statements, key=lambda item: item.end_lineno - item.lineno)
        end = node.body[0].lineno - 1 if isinstance(node, (ast.With, ast.AsyncWith)) else node.end_lineno
        excerpt = "\n".join(lines[node.lineno - 1:end])
        indent = min(len(row) - len(row.lstrip()) for row in excerpt.splitlines() if row.strip())
        excerpt = "\n".join(row[indent:] for row in excerpt.splitlines())
        captured_frame = int(samples[sample_index]["frame"])
        shown_frame = max(captured_frame, steps[-1]["frame"] + round(fps * minimum_hold_s)
                          if steps else 0)
        if shown_frame >= frame_count:
            raise ValueError("The sequential guide would extend beyond the original recording.")
        steps.append({"ordinal": len(steps) + 1, "frame": shown_frame,
                      "captured_frame": captured_frame, "key": list(key), "label": label,
                      "file": hit["file"], "line": hit["line"], "code": excerpt,
                      "context": context, "sequence": hit["sequence"]})
        seen.add(key)
    if not steps or steps[-1]["key"] != ["complete"]:
        raise ValueError("A confirmed completed batch is required for the complete guide.")
    if max(step["frame"] - step["captured_frame"] for step in steps) > fps:
        raise ValueError("Reading delays exceed one second; use a shorter minimum hold.")
    return steps


class SequentialCodePanels:
    """保留一份連續程式節錄，只向下新增步驟並平順捲動。"""

    def __init__(self, steps):
        from PIL import Image, ImageDraw, ImageFont
        self.Image, self.ImageDraw = Image, ImageDraw
        fonts = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
        self.title_font = ImageFont.truetype(str(fonts / "msjh.ttc"), 27)
        self.label_font = ImageFont.truetype(str(fonts / "msjh.ttc"), 21)
        self.small_font = ImageFont.truetype(str(fonts / "msjh.ttc"), 16)
        self.code_font = ImageFont.truetype(str(fonts / "consola.ttf"), 17)
        self.code_cjk_font = ImageFont.truetype(str(fonts / "msjh.ttc"), 17)
        self.steps, self.blocks, self.starts = steps, [], []
        for step in steps:
            wrapped = []
            for line in step["code"].splitlines():
                font = self.code_cjk_font if any(ord(c) > 127 for c in line) else self.code_font
                current = ""
                for character in line:
                    if current and font.getlength(current + character) > 684:
                        wrapped.append((current, font)); current = ""
                    current += character
                wrapped.append((current, font))
            height = 76 + len(wrapped) * 25
            self.blocks.append((height, wrapped))
            self.starts.append(sum(item[0] for item in self.blocks[:-1]))
        self.canvas = Image.new("RGB", (800, sum(item[0] for item in self.blocks)), "#10151e")
        for index in range(len(steps)):
            self.canvas.paste(self._block(index, False), (0, self.starts[index]))
        self.body_top, self.body_height = 192, 804

    def _block(self, index, active):
        step = self.steps[index]
        height, wrapped = self.blocks[index]
        image = self.Image.new("RGB", (800, height), "#493b20" if active else "#10151e")
        draw = self.ImageDraw.Draw(image)
        accent = "#ffc74a" if active else "#6f879d"
        draw.text((18, 12), f"{step['ordinal']:03}", font=self.code_font, fill=accent)
        draw.text((76, 9), "# " + step["label"], font=self.label_font,
                  fill="#ffe3a1" if active else "#94b3b5")
        y = 42
        for line, font in wrapped:
            draw.text((76, y), line, font=font, fill="#fff1c2" if active else "#c2ceda")
            y += 25
        location = f"{Path(step['file']).name}:{step['line']}  |  event #{step['sequence']}"
        draw.text((76, y + 3), location, font=self.small_font, fill="#899caf")
        draw.line((16, height - 1, 783, height - 1), fill="#253244")
        return image

    def offset(self, index):
        return max(0, self.starts[index] + self.blocks[index][0] - self.body_height)

    def render(self, index, offset=None):
        step = self.steps[index]
        image = self.Image.new("RGB", (800, 1080), "#10151e")
        draw = self.ImageDraw.Draw(image)
        draw.text((20, 16), "Python 程式流程｜由上往下", font=self.title_font, fill="#6fd8be")
        draw.text((20, 58), "原始碼節錄，依本次執行事件排序", font=self.small_font, fill="#adc3d8")
        draw.text((20, 87), "控制迴圈的重複行已合併，固定單向閱讀", font=self.small_font, fill="#adc3d8")
        draw.text((20, 120), f"目前：第 {step['ordinal']:03} / {len(self.steps):03} 個步驟",
                  font=self.label_font, fill="#ffd87d")
        context = "   ".join(str(step["context"][key]) for key in ("arm_id", "cube_id")
                             if key in step["context"])
        draw.text((20, 157), context or "共用指令與分揀流程", font=self.small_font, fill="#adc3d8")
        top = self.offset(index) if offset is None else round(offset)
        body = self.canvas.crop((0, top, 800, top + self.body_height))
        body.paste(self._block(index, True), (0, self.starts[index] - top))
        shown_bottom = self.starts[index] + self.blocks[index][0] - top
        if shown_bottom < self.body_height:
            self.ImageDraw.Draw(body).rectangle((0, shown_bottom, 799, self.body_height), fill="#10151e")
        image.paste(body, (0, self.body_top))
        draw = self.ImageDraw.Draw(image)
        draw.line((0, 1010, 800, 1010), fill="#324253")
        draw.text((20, 1025), "流程導讀：每次往下新增一個已到達的關鍵步驟", font=self.small_font, fill="#9cabbc")
        draw.text((20, 1053), "編號為閱讀順序；原始檔名與行號列在各步驟下方", font=self.small_font, fill="#9cabbc")
        return image


def render_sequential_video(input_video, output_video, session_directory, source_root,
                            ffmpeg_executable, frame_count, fps=40):
    """只替換影片右側的導讀畫面，保留原有影像順序與完整播放時間。"""
    source, output = Path(input_video).resolve(), Path(output_video).resolve()
    if not source.is_file() or output.exists() or source == output:
        raise ValueError("The input must exist and the output must be a new file.")
    steps = build_sequential_steps(session_directory, source_root, frame_count, fps)
    panels = SequentialCodePanels(steps)
    output.parent.mkdir(parents=True, exist_ok=True)
    creation_flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    with TemporaryDirectory(prefix="factory_sequential_code_") as temporary:
        directory, entries = Path(temporary), []
        for index, step in enumerate(steps):
            end = steps[index + 1]["frame"] if index + 1 < len(steps) else frame_count
            before = panels.offset(index - 1) if index else 0
            target = panels.offset(index)
            animation = min(8, end - step["frame"]) if target > before else 1
            for tween in range(animation):
                position = (tween + 1) / animation
                offset = before + (target - before) * (position * position * (3 - 2 * position))
                path = directory / f"pane_{len(entries):04}.png"
                panels.render(index, offset).save(path, compress_level=1)
                duration = (end - step["frame"] - animation + 1) / fps if tween == animation - 1 else 1 / fps
                entries.append((path.name, duration))
        if steps[0]["frame"] > 0:
            raise ValueError("The recording must include a camera checkpoint at its first frame.")
        manifest = directory / "panels.ffconcat"
        text = ["ffconcat version 1.0"]
        for name, duration in entries:
            text.extend([f"file '{name}'", f"option framerate {fps}", f"duration {duration:.9f}"])
        text.extend([f"file '{entries[-1][0]}'", f"option framerate {fps}"])
        manifest.write_text("\n".join(text) + "\n", encoding="utf-8")
        print(json.dumps({"event": "SEQUENTIAL_GUIDE_READY", "steps": len(steps),
                          "panels": len(entries), "frames": frame_count,
                          "max_reading_delay_s": max(s["frame"] - s["captured_frame"] for s in steps) / fps}), flush=True)
        command = [str(ffmpeg_executable), "-hide_banner", "-nostdin", "-nostats", "-n",
                   "-threads", "2", "-i", str(source), "-f", "concat", "-safe", "0", "-i", str(manifest),
                   "-filter_complex", "[0:v][1:v]overlay=1120:0:eof_action=repeat:repeatlast=1:format=auto[v]",
                   "-map", "[v]", "-frames:v", str(frame_count),
                   "-fps_mode", "passthrough", "-c:v", "libx264", "-threads", "4",
                   "-preset", "medium", "-crf", "26", "-g", str(fps * 4), "-pix_fmt", "yuv420p",
                   "-an", "-movflags", "+faststart", str(output)]
        result = subprocess.run(command, capture_output=True, encoding="utf-8", errors="replace",
                                creationflags=creation_flags)
        if result.returncode:
            raise RuntimeError("FFmpeg could not render the guide:\n" + result.stderr)
    return steps


def main():
    parser = argparse.ArgumentParser(description="Render a sequential source-code guide beside a recorded conveyor video.")
    parser.add_argument("--input", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--session-directory", required=True)
    parser.add_argument("--source-root", default=str(Path(__file__).resolve().parent.parent))
    parser.add_argument("--ffmpeg-executable", required=True)
    parser.add_argument("--frames", type=int, required=True)
    parser.add_argument("--fps", type=int, default=40)
    args = parser.parse_args()
    if args.frames < 1 or args.fps < 1:
        parser.error("Frame count and frame rate must be positive.")
    steps = render_sequential_video(args.input, args.output, args.session_directory, args.source_root,
                                    args.ffmpeg_executable, args.frames, args.fps)
    print(json.dumps({"event": "SEQUENTIAL_VIDEO_COMPLETED", "output": str(Path(args.output).resolve()),
                      "steps": len(steps), "frames": args.frames, "duration_s": args.frames / args.fps}), flush=True)


if __name__ == "__main__":
    main()
