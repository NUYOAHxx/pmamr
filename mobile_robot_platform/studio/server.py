"""Loopback-only HTTP transport. No user paths or server-side saves."""
import json
import logging
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .config import effective, number, presets, new_presets, migrate

STATIC = Path(__file__).resolve().parent / "static"
TYPES = {".png": "image/png",".html": "text/html", ".css": "text/css", ".js": "text/javascript"}
MAX_BODY = 128 * 1024


def unique_object(items):
    obj = dict(items)
    if len(obj) != len(items):
        raise ValueError("JSON 字段不能重复")
    return obj


def reject_constant(_):
    raise ValueError("JSON 中不能使用非有限数")


def assets():
    if STATIC.is_symlink():
        raise ValueError("静态资源目录不能是符号链接")
    from sim.chassis import templates
    module = "export default " + json.dumps(templates(), separators=(",", ":"))
    result = {"/model3d/parts.js": ("text/javascript", module.encode())}
    for path in STATIC.rglob("*"):
        if path.suffix in TYPES and path.is_file() and path.resolve() == path:
            result["/" + path.relative_to(STATIC).as_posix()] = (TYPES[path.suffix], path.read_bytes())
    if "/index.html" in result:
        result["/"] = result["/index.html"]
    return result


def validate_step(data):
    if set(data) != {"params", "scene", "cmd", "state", "dt"}:
        raise ValueError("驾驶请求字段不完整或未知")
    number(data["dt"], "步长", 0, 1)
    scene = data["scene"]
    obs = scene["obstacles"]
    if not isinstance(obs, list) or len(obs) > 128:
        raise ValueError("障碍物列表最多 128 个")
    for obj in obs:
        for key in ("length", "width"):
            number(obj[key], key, .0001, 10000)
    for obj in [scene["start"], *obs]:
        for key in ("x", "y", "yaw"):
            number(obj[key], key)
    cmd = data["cmd"]
    if type(cmd.get("stop", False)) is not bool:
        raise ValueError("停止标志应为布尔值")
    for key in ("vx", "vy", "wz"):
        number(cmd[key], key)
    state = data["state"]
    if state is not None:
        for key in ("x", "y", "yaw", "t"):
            number(state[key], key, 0 if key == "t" else -1e9, 1e9)
        for key in ("vx", "vy", "wz"):
            number(state.get(key, 0), key, -100, 100)
        wheels = state["wheels"]
        if not isinstance(wheels, list) or len(wheels) != len(data["params"]["wheels"]):
            raise ValueError("状态轮数错误")
        for wheel in wheels:
            for key in ("speed", "steer"):
                number(wheel[key], key)


class Handler(BaseHTTPRequestHandler):
    timeout = 5

    def log_message(self, *args):
        pass

    def respond(self, status, data, mime="application/json"):
        body = data if isinstance(data, bytes) else json.dumps(data, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; style-src 'self' 'unsafe-inline'; "
                         "img-src 'self' data: blob:; object-src 'none'; base-uri 'none'; frame-ancestors 'none'")
        if mime == "model/vnd.usda":
            self.send_header("Content-Disposition", 'attachment; filename="vehicle.usda"')
        self.end_headers()
        self.wfile.write(body)

    def allowed(self):
        host = f"127.0.0.1:{self.server.server_port}"
        return (self.headers.get_all("Host") == [host]
                and self.headers.get_all("Origin", []) in ([], ["http://" + host])
                and self.headers.get("Sec-Fetch-Site") in (None, "same-origin", "none"))

    def do_GET(self):
        if not self.allowed():
            return self.respond(403, {"error": "仅支持本机同源访问"})
        if self.path == "/api/new":
            return self.respond(200, new_presets())
        if self.path == "/api/presets":
            return self.respond(200, presets())
        if self.path in self.server.assets:
            mime, body = self.server.assets[self.path]
            return self.respond(200, body, mime)
        self.respond(404, {"error": "未找到资源"})

    def do_POST(self):
        if not self.allowed():
            return self.respond(403, {"error": "仅支持本机同源访问"})
        if self.path not in ("/api/step", "/api/load", "/api/validate", "/api/usd"):
            return self.respond(404, {"error": "未知接口"})
        if self.headers.get_content_type() != "application/json":
            return self.respond(415, {"error": "请求必须为 JSON"})
        lengths = self.headers.get_all("Content-Length", [])
        if ("Transfer-Encoding" in self.headers or len(lengths) != 1 or
                not lengths[0].isdigit() or len(lengths[0]) > 6 or int(lengths[0]) > MAX_BODY):
            return self.respond(413, {"error": "需要有效的请求长度，上限 128 KiB"})
        try:
            raw = self.rfile.read(int(lengths[0]))
            if len(raw) != int(lengths[0]):
                raise ValueError("请求数据不完整")
            data = json.loads(raw.decode("utf-8"), object_pairs_hook=unique_object,
                              parse_constant=reject_constant)
            if not isinstance(data, dict):
                raise ValueError("请求应为 JSON 对象")
            if self.path == "/api/step":
                from .drive import step
                validate_step(data)
                return self.respond(200, step(data))
            if self.path == "/api/load":
                return self.respond(200, migrate(data))
            checked, vehicle, _ = effective(data)
            if self.path == "/api/validate":
                return self.respond(200, checked)
            from sim import build_stage
            stage = build_stage(vehicle)
            return self.respond(200, stage.GetRootLayer().ExportToString().encode(), "model/vnd.usda")
        except ImportError:
            msg = ("当前 Python 缺少可用的 OpenUSD（pxr），请用已安装 pxr 的环境启动工作台。"
                   if self.path == "/api/usd" else "驾驶模块未就绪")
            self.respond(503, {"error": msg})
        except (KeyError, TypeError, IndexError, AttributeError, RecursionError, ArithmeticError,
                UnicodeError, json.JSONDecodeError):
            self.respond(400, {"error": "请求格式或数值无效"})
        except ValueError as exc:
            self.respond(400, {"error": str(exc)})
        except Exception:
            logging.exception("Studio request failed")
            self.respond(500, {"error": "计算失败，详见本地终端"})


def make_server(port=0):
    files = assets()
    presets()
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.assets = files
    return server
