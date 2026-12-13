"""Studio schema, request and context tests without binding a port."""
import io
import json
import shutil
import subprocess
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from studio.config import models, presets
from studio.server import Handler, assets


class Workbench(unittest.TestCase):
    def test_edit(self):
        for key, p in presets().items():
            p.update(height=.7, wheel_radius=.075, max_wheel_speed=18)
            v, lim = models(json.loads(json.dumps(p)))
            self.assertEqual(v.drive, key)
            self.assertEqual(v.envelope.height_m, .7)
            self.assertEqual(lim.forward_mps, p["max_vx"])
            for w in v.wheels:
                self.assertAlmostEqual(w.xyz_m[2], -.275)
                self.assertEqual(w.drive_max_radps, 18)
        p = presets()["dual_steer"]
        p["wheels"][0]["x"] = .18
        self.assertEqual(models(p)[0].wheels[0].xyz_m[0], .18)

    def test_reject(self):
        p = presets()["diff"]
        for change in (dict(track=.3), dict(max_vy=.3), dict(wheel_width=.2),
                       dict(length=True), dict(width=float("nan")), dict(max_vx=-1),
                       dict(path="/tmp/file"), dict(wheels=[]), dict(wheelbase=.1)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                models({**p, **change})
        p = presets()["dual_steer"]
        p["wheels"][0] = p["wheels"][1]
        with self.assertRaises(ValueError):
            models(p)

    @staticmethod
    def request(path, obj=None, host="127.0.0.1:8000", extra="", mime="application/json"):
        data = b"" if obj is None else json.dumps(obj).encode()
        method = "POST" if obj is not None else "GET"
        header = (f"{method} {path} HTTP/1.1\r\nHost: {host}\r\nContent-Type: {mime}\r\n"
                  f"Content-Length: {len(data)}\r\n{extra}\r\n")
        sock = Mock()
        sock.makefile.return_value = io.BytesIO(header.encode()+data)
        chunks = []
        sock.sendall.side_effect = lambda part: chunks.append(bytes(part))
        Handler(sock, ("127.0.0.1", 42), SimpleNamespace(server_port=8000, assets=assets()))
        headers, body = b"".join(chunks).split(b"\r\n\r\n", 1)
        return int(headers.split()[1]), body

    def test_http(self):
        self.assertIn("工作台".encode(), self.request("/")[1])
        self.assertEqual(self.request("/app.js")[0], 200)
        self.assertEqual(json.loads(self.request("/api/presets")[1]), presets())
        p = presets()["mecanum"]
        self.assertEqual(json.loads(self.request("/api/validate", p)[1]), p)
        self.assertEqual(self.request("/api/validate", dict(p, track=123))[0], 400)
        for path in ("/../server.py", "/%2e%2e/server.py", "/config/fixture.json", "/api/save"):
            self.assertEqual(self.request(path)[0], 404)
        self.assertEqual(self.request("/", host="invalid")[0], 403)
        self.assertEqual(self.request("/api/step", {}, extra="Origin: http://invalid\r\n")[0], 403)
        self.assertEqual(self.request("/api/step", {}, mime="text/plain")[0], 415)
        self.assertEqual(self.request("/api/step", "x"*131073)[0], 413)

    def test_step(self):
        data = dict(params=presets()["diff"], state=None, scene=dict(
            start=dict(x=0, y=0, yaw=0), obstacles=[]), cmd=dict(vx=.2, vy=0, wz=0), dt=.05)
        for _ in range(2):
            code, raw = self.request("/api/step", data)
            self.assertEqual(code, 200, raw)
            data["state"] = json.loads(raw)
        self.assertAlmostEqual(data["state"]["t"], .1)
        self.assertGreater(data["state"]["x"], 0)
        for bad in (dict(dt=-1), dict(dt=2), dict(scene={}), dict(cmd=[]), dict(state=False)):
            self.assertEqual(self.request("/api/step", dict(data, **bad))[0], 400)

    def test_usd(self):
        p = presets()["diff"]
        with patch("sim.build_stage", side_effect=ImportError):
            status, body = self.request("/api/usd", p)
            self.assertEqual(status, 503)
            self.assertIn("pxr", json.loads(body)["error"])
        with patch("sim.build_stage") as build:
            build.return_value.GetRootLayer.return_value.ExportToString.return_value = "#usda 1.0"
            self.assertEqual(self.request("/api/usd", p), (200, b"#usda 1.0"))

    @unittest.skipUnless(shutil.which("node"), "optional Node context test")
    def test_context(self):
        script = """
        import assert from 'node:assert/strict';
        import {createContext} from 'data:text/javascript;base64,APP';
        const ctx=createContext({diff:{drive:'diff'}});
        let last;
        const off=ctx.subscribe(v=>last=v);
        ctx.set({state:{t:2}});
        assert.equal(last,ctx.get());
        assert.equal(last.params.drive,'diff');
        off();
        ctx.set({state:null});
        assert.equal(last.state.t,2);
        globalThis.fetch=async(url, opts)=>{
          assert.equal(url,'/api/step');
          assert.equal(JSON.parse(opts.body).dt,.1);
          return {ok:true,json:()=>({t:.1})};
        };
        assert.equal((await ctx.step({dt:.1})).t,.1);
        assert.equal(ctx.get().state,null);
        """
        import base64
        app = Path(__file__).resolve().parents[1] / "studio/static/app.js"
        subprocess.run(["node", "--input-type=module"], check=True, text=True,
                       input=script.replace("APP", base64.b64encode(app.read_bytes()).decode()))


if __name__ == "__main__":
    unittest.main()
