"""Produce the readable single-file Windows edition from the tested modules."""

import re
import sys
from pathlib import Path
from airframe import iea_files

STARTUP = r'''#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""IEA GCS 0.9.0 · Windows / Python 3.13 · GPS map, SITL controls, USB FC and ELRS diagnostics."""
import os
import sys
import subprocess
from importlib.util import find_spec
from pathlib import Path


def prepare():
    if find_spec("PySide6") and find_spec("pymavlink") and find_spec("serial"):
        try:
            if find_spec("serial.tools.list_ports"):
                return
        except (ImportError, AttributeError):
            pass
    folder = Path(__file__).resolve().parent
    # The development workspace already has the tested virtual environment.
    local = folder.parent / ".venv" / "Lib" / "site-packages"
    if (folder.name == "IEA-GCS" and (folder.parent / "work" / "iea-build").is_dir()
            and sys.version_info[:2]==(3,13) and (local/"PySide6").is_dir() and (local/"pymavlink").is_dir()
            and (local/"serial"/"tools"/"list_ports.py").is_file()):
        sys.path.insert(0, str(local))
        return
    from tkinter import Tk, Label, messagebox
    root=Tk()
    root.withdraw()
    if sys.version_info[:2]!=(3,13) or sys.platform!="win32":
        messagebox.showinfo("IEA GCS","Windows용 Python 3.13 x64를 설치한 뒤 열어 줘.")
        raise SystemExit(1)
    env=folder / "_IEA_GCS_py313"
    target=env / "Lib" / "site-packages"
    if (not (target / "PySide6").exists() or not (target / "pymavlink").exists()
            or not (target / "serial"/"tools"/"list_ports.py").is_file()):
        if not messagebox.askyesno("IEA GCS  |  첫 실행",
                "전용 폴더에 PySide6-Essentials, pymavlink, pyserial을 설치할까?\n"
                "인터넷 연결이 필요해. 기본 Python 환경은 변경하지 않아.\n\n"+str(env)):
            raise SystemExit(0)
        root.title("IEA GCS  |  첫 실행")
        root.resizable(False,False)
        label=Label(root,text="가상 환경을 준비하고 있어. 잠시만 기다려 줘.",padx=30,pady=28)
        label.pack()
        root.deiconify()
        root.update()
        jobs=[[sys.executable,"-m","venv",str(env)],
              [str(env/"Scripts"/"python.exe"),"-m","pip","install","--disable-pip-version-check",
               "PySide6-Essentials==6.12.1","pymavlink==2.4.50","pyserial==3.5"]]
        root.protocol("WM_DELETE_WINDOW",lambda: None)
        try:
            for i,args in enumerate(jobs):
                if i:label.config(text="관제 화면과 MAVLink 통신 패키지를 설치하고 있어. 잠시 기다려 줘.")
                process=subprocess.Popen(args,creationflags=subprocess.CREATE_NO_WINDOW)
                while process.poll() is None:
                    root.update()
                    root.after(100)
                if process.returncode:
                    raise RuntimeError("설치 단계 "+str(i+1)+"에서 작업을 완료하지 못했어.")
        except (RuntimeError,OSError) as err:
            messagebox.showerror("설치 실패",str(err)+"\n폴더 쓰기 권한과 인터넷 연결을 확인해 줘.")
            raise SystemExit(1)
    root.destroy()
    sys.path.insert(0, str(target))


if __name__=="__main__":
    prepare()
'''

here = Path(__file__).resolve().parent
output = Path(sys.argv[1]) if len(sys.argv) > 1 else here / "IEA-GCS.pyw"
chunks = [STARTUP]
for name in ("airframe", "flight", "fc_serial", "elrs", "station", "drawing", "gps_map",
             "sitl_control", "rp3", "rp3_ui", "app"):
    source = (here / (name + ".py")).read_text(encoding="utf8")
    source = re.sub(r"(?ms)^from drawing import \(.*?^\)\n", "", source)
    source = re.sub(r"(?m)^from (?:airframe|flight|fc_serial|elrs|station|drawing|gps_map|sitl_control|rp3|rp3_ui) import [^\n]+\n", "", source)
    chunks.append("# ==== " + name + ".py ====\n" + source)
result = "\n\n".join(chunks)
compile(result, str(output), "exec")
for profile, data in iea_files().items():
    (here.parent / "sitl" / profile).write_text(data, encoding="ascii", newline="\n")
output.write_text(result, encoding="utf-8", newline="\r\n")
print(output)
