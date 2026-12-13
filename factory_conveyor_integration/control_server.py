"""提供限本機的指令與狀態連線，僅接收固定指令及控制要求。"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Thread
import json


def start_control_server(application, port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, status, value):
            payload = json.dumps(value, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers(); self.wfile.write(payload)

        def do_GET(self):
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
