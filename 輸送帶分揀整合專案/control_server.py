"""提供限本機的指令與狀態連線，僅接收固定指令及控制要求。"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Thread
from pathlib import Path
from urllib.parse import parse_qs, urlsplit
import json


def start_control_server(application, port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, status, value, content_type="application/json; charset=utf-8"):
            payload = (value if content_type.startswith("text/") else json.dumps(value, ensure_ascii=False)).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers(); self.wfile.write(payload)

        def do_GET(self):
            if urlsplit(self.path).path == "/workflow-progress":
                trace = getattr(application, "execution_trace", None)
                if trace is None:
                    self.reply(409, {"error": "Launch with --show-code or --trace-code to enable execution tracing."}); return
                try:
                    query = parse_qs(urlsplit(self.path).query)
                    after = int(query.get("after", ["0"])[0])
                    session_id = query.get("session_id", [None])[0]
                    result = trace.workflow_snapshot(after, session_id)
                    session = application.session
                    if session is None:
                        result["simulation"] = {"ready": False, "status": "Loading existing scene"}
                    else:
                        with session.lock:
                            result["simulation"] = {"ready": True, "status": session.status,
                                                    "paused": session.paused, "planning": session.planning,
                                                    "belt_state": session.belt_state}
                    self.reply(200, result)
                except (ValueError, TypeError) as error:
                    self.reply(400, {"error": str(error)})
                return
            if self.path == "/code":
                page = Path(__file__).with_name("程式碼執行視窗.html").read_text(encoding="utf-8")
                self.reply(200, page, "text/html; charset=utf-8"); return
            if self.path == "/execution-trace":
                trace = getattr(application, "execution_trace", None)
                if trace is None:
                    self.reply(409, {"error": "Launch with --show-code or --trace-code to enable execution tracing."}); return
                self.reply(200, trace.snapshot()); return
            if self.path == "/video-status":
                recorder = getattr(application, "video_recorder", None)
                self.reply(200, recorder.status() if recorder else {"requested": False}); return
            if self.path not in {"/status", "/health"}:
                self.reply(404, {"error": "Unknown endpoint"}); return
            session = application.session
            self.reply(200, session.snapshot() if session else {"ready": False, "status": "Loading existing scene"})

        def do_POST(self):
            try:
                length = int(self.headers.get("Content-Length", 0))
                if not 0 < length <= 128000:
                    raise ValueError("Invalid request size")
                value = json.loads(self.rfile.read(length).decode("utf-8"))
                session = application.session
                if session is None:
                    raise ValueError("The existing scene is still loading")
                if self.path == "/instruction":
                    result = session.submit(value["instruction"])
                elif self.path == "/control":
                    result = session.request_control(value)
                elif self.path == "/scene":
                    application.request_scene(int(value["scenario"]))
                    result = {"accepted": True, "status": "SCENE_REQUESTED"}
                else:
                    self.reply(404, {"error": "Unknown endpoint"}); return
                self.reply(202, result)
            except Exception as error:
                self.reply(400, {"error": str(error)})

    server = ThreadingHTTPServer(("127.0.0.1", int(port)), Handler)
    server.daemon_threads = True
    Thread(target=server.serve_forever, name="FactoryLocalControl", daemon=True).start()
    return server
