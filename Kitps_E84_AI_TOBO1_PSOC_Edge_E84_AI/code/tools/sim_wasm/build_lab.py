"""构建对照实验固件，复用原项目源码，不改实机配置。"""
import base64
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import build_firmware as fw

here = Path(fw.HERE)
esp = Path(fw.CODE) / "ESP32_ov2640"
out = here.parent / "sim_3d" / "lab_wasm.js"
files = [here / "vision_host.c", *(esp / p for p in (
    "algorithm/track_algorithm.c", "algorithm/filter.c", "algorithm/predict.c",
    "Vision/feature.c", "Vision/roi/roi_select.c"))]
digest = hashlib.sha256(fw.source_hash().encode())
for p in files + [Path(__file__), Path(fw.__file__)] + sorted(esp.glob("algorithm/*.h")) + sorted((esp / "Vision").rglob("*.h")):
    digest.update(p.read_bytes().replace(b"\r\n", b"\n"))
key = digest.hexdigest()[:16]
if "--check" in sys.argv:
    sys.exit(0 if out.exists() and key in out.read_text(encoding="utf8") else "请重新运行 build_lab.py")

sdk, clang = fw.clang_path()
with tempfile.TemporaryDirectory(dir=Path(fw.REPO) / ".tools") as tmp:
    wasm = Path(tmp) / "vision.wasm"
    subprocess.run([clang, "--target=wasm32-wasi", "--sysroot=" + sdk + "/share/wasi-sysroot",
                    "-I" + str(esp), "-DTRACK_TIME_MS=sim_time", "-O2", "-nostartfiles",
                    "-Wl,--no-entry,--strip-all,--export=pixels,--export=seed,--export=process,--export=px,--export=py",
                    *map(str, files), "-lm", "-o", str(wasm)], check=True, env=dict(os.environ, TMP=tmp, TEMP=tmp))
    data = dict(hash=key, vision=base64.b64encode(wasm.read_bytes()).decode(),
                noAim=base64.b64encode(fw.compile_h7(["-DEXP_PREDICTIVE_AIM=0"])).decode())
out.write_text("/* 由 build_lab.py 生成 */\n(function(r){var data=" + json.dumps(data) +
               ";if(typeof module!=='undefined')module.exports=data;else r.SIM_LAB=data;})(this);\n", encoding="utf8")
