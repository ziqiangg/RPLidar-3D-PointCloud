"""
청미프 라이다 도구 — 2D 지도 만들기 → 3D 만들기 → 결과 보기 → 코드 업데이트를 한 창에서 (노트북)

  python laptop/gui.py        (또는 저장소 폴더의 run_gui.bat 더블클릭)

하는 일
  - 계산은 하지 않는다. laptop/slam2d.py, laptop/tilt3d.py를 "실행만" 한다.
  - 실행할 때 로그 첫 줄에 실제 명령어를 찍는다 → GUI 없이도 같은 결과를 낼 수 있음 (보고서에 그대로 옮기기)
  - 옵션 칸은 각 스크립트의 build_parser()를 읽어 자동으로 만든다 (laptop/gui_options.py)
  - 녹화 파일(walk*.csv), data/, recordings/, config.yaml은 지우거나 덮어쓰지 않는다

설계서: docs/GUI_DESIGN.md
"""
import io
import json
import math
import os
import queue
import re
import shutil
import subprocess
import sys
import threading
import traceback
import urllib.error
import urllib.request
import webbrowser
import zipfile
from fnmatch import fnmatch
from pathlib import Path

import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import tkinter.font as tkfont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import gui_options  # noqa: E402

SETTINGS_PATH = os.path.join(ROOT, "gui_settings.json")
ZIP_URL = "https://github.com/kimdduramy/rplidar-3d-pointcloud/archive/refs/heads/main.zip"
SEARCH_DIRS = ["data", "recordings"]  # 녹화·결과 파일을 찾는 폴더

SCRIPTS = {"2d": "laptop/slam2d.py", "3d": "laptop/tilt3d.py"}

# 위에 보일 옵션 (나머지는 "고급 옵션" 안). 팀이 써 보며 여기만 고치면 됨
MAIN_OPTIONS = {
    "2d": {"start": "시작 시각 (초)", "end": "끝 시각 (초)", "blind": "몸에 가린 각도 (°)"},
    # 3D 탭은 위쪽 칸을 따로 만든다 (높이 정하는 방법 라디오 때문에)
    "3d": {"poses": "", "height": "", "tilt": "", "ceiling": "", "down": "", "align": ""},
}
MAIN_HINTS = {
    "start": "녹화 초반을 뺄 때. 비워도 돼요",
    "end": "비워도 돼요",
    "blind": "가슴 앞에 들었을 때 예: 150, 210. 비워도 돼요",
}
# 화면에 칸을 만들지 않는 옵션 (GUI가 알아서 정함)
HIDDEN = {"2d": {"file", "no_show"}, "3d": {"file", "show"}}

ALIGN_TEXT = {"stretch": "stretch — 다른 녹화에서 경로를 빌려옴", "time": "time — 같은 순간 기록"}

RESULT_KINDS = [("_map.png", "2D 지도 그림"), ("_3d.html", "3D 뷰어"), ("_3d.png", "3D 그림"), ("_traj.csv", "경로")]

# 업데이트(ZIP)할 때 복사하는 것. config.yaml, data/, recordings/, gui_settings.json은 복사 안 함
UPDATE_DIRS = ("laptop", "rpi", "chungmi", "docs")
UPDATE_FILES = ("README.md", "CLAUDE.md", "run_gui.bat")

WARN_BG = "#fff3b0"
ERR_FG = "#c00000"
NO_INTERNET = 99  # 업데이트 작업이 돌려주는 "인터넷 안 됨" 코드


# ---------------------------------------------------------------- 파일·경로 도우미
def rel(path):
    """저장소 안이면 'recordings/walk10.csv'처럼 짧게, 밖이면 전체 경로"""
    if not path:
        return ""
    try:
        r = os.path.relpath(os.path.abspath(path), ROOT)
    except ValueError:  # 윈도우에서 다른 드라이브
        return os.path.abspath(path)
    if r.startswith(".."):
        return os.path.abspath(path)
    return r.replace(os.sep, "/")


def absp(path):
    return path if os.path.isabs(path) else os.path.join(ROOT, path)


def is_recording(name):
    """walk*.csv 녹화 파일인지 (walk03_193012.csv 포함, _map/_traj 결과는 제외)"""
    n = name.lower()
    return n.startswith("walk") and n.endswith(".csv") and not re.search(r"_(map|traj|3d)\.csv$", n)


def find_files(test, extra_dir=None):
    found = set()
    dirs = [os.path.join(ROOT, d) for d in SEARCH_DIRS]
    if extra_dir and os.path.isdir(extra_dir):
        dirs.append(extra_dir)
    for d in dirs:
        for dirpath, _, files in os.walk(d):
            for f in files:
                if test(f):
                    found.add(rel(os.path.join(dirpath, f)))
    return sorted(found)


def quote(arg):
    return f'"{arg}"' if (not arg or any(c in arg for c in ' \t"&')) else arg


def show_cmd(cmd):
    """로그에 찍을 명령어. 파이썬 실행 파일 경로 대신 python이라고 쓴다."""
    parts = ["python" if (i == 0 and c == sys.executable) else c for i, c in enumerate(cmd)]
    return "> " + " ".join(quote(p) for p in parts)


def open_path(path):
    """파일·폴더를 윈도우 탐색기(또는 기본 프로그램)로 열기"""
    if sys.platform == "win32":
        os.startfile(path)
    elif sys.platform == "darwin":
        subprocess.Popen(["open", path])
    else:
        subprocess.Popen(["xdg-open", path])


def reveal_file(path):
    """탐색기에서 파일을 선택한 상태로 열기"""
    if sys.platform == "win32":
        subprocess.Popen(["explorer", "/select,", os.path.normpath(path)])
    elif sys.platform == "darwin":
        subprocess.Popen(["open", "-R", path])
    else:
        open_path(os.path.dirname(path))


def open_in_browser(path):
    webbrowser.open(Path(path).resolve().as_uri())


def load_settings():
    try:
        with open(SETTINGS_PATH, encoding="utf-8") as f:
            s = json.load(f)
        return s if isinstance(s, dict) else {}
    except Exception:  # 없거나 깨졌으면 기본값으로 시작 (오류 안 띄움)
        return {}


# ---------------------------------------------------------------- 업데이트
def update_allowed(relpath):
    parts = relpath.split("/")
    if any(p in ("", ".", "..") for p in parts) or ":" in parts[0]:
        return False
    if fnmatch(parts[-1].lower(), "walk*.csv"):  # 녹화 파일은 어디에 있든 안 건드림
        return False
    if len(parts) > 1:
        return parts[0] in UPDATE_DIRS
    return relpath in UPDATE_FILES or fnmatch(relpath, "requirements_*.txt")


def zip_update(emit, url=ZIP_URL):
    """git이 없을 때: ZIP을 받아 허용된 코드 파일만 덮어쓴다. 아무 파일도 지우지 않는다."""
    emit("깃허브에서 최신 코드(ZIP)를 내려받는 중...")
    try:
        with urllib.request.urlopen(url, timeout=60) as r:
            data = r.read()
        zf = zipfile.ZipFile(io.BytesIO(data))
    except (urllib.error.URLError, OSError, zipfile.BadZipFile) as e:
        emit(f"내려받기 실패: {e}")
        return NO_INTERNET
    plan = []
    for info in zf.infolist():
        if info.is_dir():
            continue
        top_rest = info.filename.split("/", 1)  # 맨 위 폴더(rplidar-3d-pointcloud-main/) 빼기
        if len(top_rest) == 2 and update_allowed(top_rest[1]):
            plan.append((top_rest[1], info))
    if not plan:
        emit("ZIP 안에 코드 파일이 없어요 — 아무것도 바꾸지 않았어요")
        return 1
    # 먼저 모두 읽어 둔다 (도중에 실패하면 아무 파일도 안 바뀌게)
    contents = [(r, zf.read(info)) for r, info in plan]
    n_new = n_changed = 0
    for r, new in contents:
        dst = os.path.join(ROOT, *r.split("/"))
        old = None
        if os.path.exists(dst):
            with open(dst, "rb") as f:
                old = f.read()
        if old == new:
            continue
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with open(dst, "wb") as f:
            f.write(new)
        if old is None:
            n_new += 1
            emit(f"  새 파일: {r}")
        else:
            n_changed += 1
            emit(f"  바뀜: {r}")
    emit(f"업데이트 끝: 바뀐 파일 {n_changed}개, 새 파일 {n_new}개 "
         "(data/, recordings/, config.yaml은 건드리지 않았어요)")
    return 0


# ---------------------------------------------------------------- 화면 부품
class ScrollFrame(ttk.Frame):
    """세로 스크롤이 되는 칸. 내용은 self.inner에 넣는다."""

    def __init__(self, master):
        super().__init__(master)
        self.canvas = tk.Canvas(self, highlightthickness=0, borderwidth=0)
        bar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas, padding=8)
        win = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=bar.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        bar.pack(side="right", fill="y")
        self.inner.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(win, width=e.width))
        self.bind_all("<MouseWheel>", self._wheel, add="+")
        self.bind_all("<Button-4>", self._wheel, add="+")
        self.bind_all("<Button-5>", self._wheel, add="+")

    def _wheel(self, e):
        w = self.winfo_containing(e.x_root, e.y_root)
        while w is not None and w is not self:
            if isinstance(w, (tk.Text, ttk.Treeview, ttk.Combobox)):
                return
            w = w.master
        if w is None or not self.winfo_ismapped():
            return
        step = -1 if (getattr(e, "num", 0) == 4 or getattr(e, "delta", 0) > 0) else 1
        self.canvas.yview_scroll(step, "units")


class OptionForm(ttk.Frame):
    """옵션 목록(gui_options.option_list)으로 입력칸을 자동으로 만든다."""

    def __init__(self, master, options, labels=None, hints=None, wrap=360):
        super().__init__(master)
        self.options = options
        self.labels = labels or {}
        self.vars = {}
        self.columnconfigure(2, weight=1)
        for row, o in enumerate(options):
            label = self.labels.get(o["dest"]) or o["flag"]
            hint = (hints or {}).get(o["dest"], o["help"])
            if o["kind"] in ("flag", "flag_off"):
                v = tk.BooleanVar(value=False)
                ttk.Checkbutton(self, text=o["flag"], variable=v).grid(row=row, column=0, columnspan=2,
                                                                       sticky="w", pady=2)
            else:
                ttk.Label(self, text=label).grid(row=row, column=0, sticky="w", padx=(0, 6), pady=2)
                if o["kind"] == "choice":
                    v = tk.StringVar(value=str(o["default"]))
                    ttk.Combobox(self, textvariable=v, values=o["choices"], state="readonly",
                                 width=10).grid(row=row, column=1, sticky="w")
                elif o["kind"] == "pair":
                    v = (tk.StringVar(), tk.StringVar())
                    box = ttk.Frame(self)
                    ttk.Entry(box, textvariable=v[0], width=6).pack(side="left")
                    ttk.Label(box, text=" ~ ").pack(side="left")
                    ttk.Entry(box, textvariable=v[1], width=6).pack(side="left")
                    box.grid(row=row, column=1, sticky="w")
                else:
                    v = tk.StringVar(value="" if o["default"] is None else str(o["default"]))
                    ttk.Entry(self, textvariable=v, width=12).grid(row=row, column=1, sticky="w")
            ttk.Label(self, text=hint, foreground="#555", wraplength=wrap).grid(
                row=row, column=2, sticky="w", padx=(8, 0))
            self.vars[o["dest"]] = v

    def _label(self, o):
        return self.labels.get(o["dest"]) or o["flag"]

    def _num(self, o, text):
        if o["type"] in ("float", "int"):
            try:
                return float(text)
            except ValueError:
                raise ValueError(f"'{self._label(o)}' 칸에는 숫자를 넣어 주세요 (지금: {text})")
        return text

    def args(self):
        """기본값과 다른 칸만 명령어 옵션으로. 잘못 넣은 칸이 있으면 ValueError(안내 글)"""
        out = []
        for o in self.options:
            v = self.vars[o["dest"]]
            k = o["kind"]
            if k in ("flag", "flag_off"):
                if v.get():
                    out.append(o["flag"])
            elif k == "pair":
                a, b = v[0].get().strip(), v[1].get().strip()
                if not a and not b:
                    continue
                if not a or not b:
                    raise ValueError(f"'{self._label(o)}' 칸은 숫자 두 개를 모두 넣어 주세요")
                self._num(o, a), self._num(o, b)
                out += [o["flag"], a, b]
            else:
                text = v.get().strip()
                if not text:
                    continue
                val = self._num(o, text)
                default = o["default"]
                if default is not None:
                    try:
                        same = float(val) == float(default) if o["type"] in ("float", "int") else val == str(default)
                    except (TypeError, ValueError):
                        same = False
                    if same:
                        continue
                out += [o["flag"], text]
        return out

    def values(self):
        return {d: ([x.get() for x in v] if isinstance(v, tuple) else v.get()) for d, v in self.vars.items()}

    def set_values(self, vals):
        for d, val in (vals or {}).items():
            v = self.vars.get(d)
            try:
                if isinstance(v, tuple):
                    v[0].set(val[0])
                    v[1].set(val[1])
                elif v is not None:
                    v.set(val)
            except Exception:
                pass


class Collapsible(ttk.Frame):
    """눌러서 펼치고 접는 칸 (고급 옵션)"""

    def __init__(self, master, title):
        super().__init__(master)
        self.title = title
        self.open = tk.BooleanVar(value=False)
        self.btn = ttk.Button(self, text="▶ " + title, command=self.toggle, style="Link.TButton")
        self.btn.pack(anchor="w")
        self.body = ttk.Frame(self, padding=(16, 4, 0, 4))

    def toggle(self, value=None):
        self.open.set(not self.open.get() if value is None else bool(value))
        if self.open.get():
            self.body.pack(fill="x")
            self.btn.configure(text="▼ " + self.title)
        else:
            self.body.pack_forget()
            self.btn.configure(text="▶ " + self.title)


class Preview(ttk.Frame):
    """오른쪽 미리보기: 큰 글씨 요약 + 안내 한 줄 + 결과 그림"""

    def __init__(self, master, big_font):
        super().__init__(master, padding=6)
        self.summary = ttk.Label(self, text="", font=big_font, wraplength=420, justify="left")
        self.summary.pack(anchor="w", fill="x")
        self.hint = ttk.Label(self, text="", foreground="#555", wraplength=420, justify="left")
        self.hint.pack(anchor="w", fill="x")
        self.caption = ttk.Label(self, text="", foreground="#777")
        self.caption.pack(anchor="w")
        self.image_box = ttk.Label(self, anchor="center")
        self.image_box.pack(fill="both", expand=True)
        self.path = None
        self._img = None
        self._job = None
        self.image_box.bind("<Configure>", self._schedule)
        self.bind("<Configure>", self._rewrap)

    def _rewrap(self, e):
        w = max(200, e.width - 20)
        self.summary.configure(wraplength=w)
        self.hint.configure(wraplength=w)

    def show(self, path=None, summary="", hint=""):
        self.path = path if path and os.path.exists(path) else None
        self.summary.configure(text=summary)
        self.hint.configure(text=hint)
        self.caption.configure(text=rel(self.path) if self.path else "")
        self._render()

    def _schedule(self, _e=None):
        if self._job:
            self.after_cancel(self._job)
        self._job = self.after(150, self._render)

    def _render(self):
        self._job = None
        if not self.path:
            self._img = None
            self.image_box.configure(image="", text="(결과 그림이 여기에 보여요)")
            return
        try:
            img = tk.PhotoImage(file=self.path)
        except tk.TclError:
            self._img = None
            self.image_box.configure(image="", text="그림을 열 수 없어요: " + os.path.basename(self.path))
            return
        aw = max(100, self.image_box.winfo_width())
        ah = max(100, self.image_box.winfo_height())
        fit = min(aw / img.width(), ah / img.height(), 1.0)  # 비율 유지하며 줄이기
        # PhotoImage는 정수배만 되므로 (2배 키움 ÷ k)와 (÷ k) 중 칸에 더 꽉 차는 쪽을 고름
        k1 = max(1, math.ceil(1 / fit))
        k2 = max(2, math.ceil(2 / fit))
        if 2 / k2 > 1 / k1 and img.width() * img.height() <= 4_000_000:
            self._img = img.zoom(2).subsample(k2)
        else:
            self._img = img.subsample(k1) if k1 > 1 else img
        self.image_box.configure(image=self._img, text="")


# ---------------------------------------------------------------- 메인 창
class App:
    def __init__(self, root):
        self.root = root
        self.settings = load_settings()
        self.q = queue.Queue()
        self.proc = None
        self.busy = False
        self._quiet_fail = False
        self.run_lines = []
        self.run_buttons = []
        self.tab_preview = {}  # 탭마다 마지막 미리보기 (path, summary, hint)

        root.title("청미프 라이다 도구")
        root.geometry(self.settings.get("geometry") or "1200x800")
        root.minsize(900, 600)
        self._fonts()

        # 스크립트 옵션 읽기 (실패해도 창은 띄움: 업데이트 버튼으로 고칠 수 있게)
        self.opts, self.opt_err = {}, {}
        for key, script in SCRIPTS.items():
            path = absp(script)
            try:
                if not os.path.exists(path):
                    raise FileNotFoundError(f"{script} 파일이 없어요 (예전 ZIP일 수 있어요)")
                self.opts[key] = gui_options.script_options(path)
            except BaseException as e:  # SystemExit 포함
                self.opt_err[key] = f"{type(e).__name__}: {e}"

        self._build()
        self._load_tab_settings()
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.after(100, self._poll)
        for key, err in self.opt_err.items():
            self.log(f"{SCRIPTS[key]}를 읽지 못했어요 — {err}", "err")
            if "No module named" in err:
                self.log("  필요한 패키지 설치: pip install -r requirements_laptop.txt", "err")
            else:
                self.log("  오른쪽 위 [업데이트] 버튼으로 최신 코드를 받아 보세요", "err")

    # ------------------------------------------------ 모양
    def _fonts(self):
        fam = None
        if sys.platform == "win32":
            fam = "Malgun Gothic"
        elif sys.platform == "darwin":
            fam = "Apple SD Gothic Neo"
        for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont"):
            f = tkfont.nametofont(name)
            if fam:
                f.configure(family=fam)
            f.configure(size=10)
        base = tkfont.nametofont("TkDefaultFont").actual()
        self.big_font = tkfont.Font(family=base["family"], size=13, weight="bold")
        self.bold_font = tkfont.Font(family=base["family"], size=10, weight="bold")
        self.log_font = tkfont.Font(family=base["family"], size=10)
        st = ttk.Style()
        st.configure("Link.TButton", relief="flat")
        st.configure("Run.TButton", font=self.bold_font, padding=(14, 6))

    def _build(self):
        top = ttk.Frame(self.root, padding=(8, 6))
        top.pack(fill="x")
        ttk.Label(top, text="청미프 라이다 도구", font=self.big_font).pack(side="left")
        self.update_btn = ttk.Button(top, text="업데이트", command=self.on_update)
        self.update_btn.pack(side="right")
        self.run_buttons.append(self.update_btn)
        self.status = ttk.Label(top, text="", foreground="#b05000", font=self.bold_font)
        self.status.pack(side="right", padx=12)

        vpane = ttk.PanedWindow(self.root, orient="vertical")
        vpane.pack(fill="both", expand=True, padx=8, pady=(0, 8))
        hpane = ttk.PanedWindow(vpane, orient="horizontal")
        vpane.add(hpane, weight=3)

        self.nb = ttk.Notebook(hpane)
        hpane.add(self.nb, weight=3)
        pv = ttk.LabelFrame(hpane, text="미리보기")
        hpane.add(pv, weight=2)
        self.preview = Preview(pv, self.big_font)
        self.preview.pack(fill="both", expand=True)
        # 처음 칸 나누기: 왼쪽 입력 55%, 오른쪽 미리보기 45% (마우스로 경계를 끌어 바꿀 수 있음)
        self.root.after(200, lambda: hpane.sashpos(0, int(hpane.winfo_width() * 0.55)))

        logf = ttk.LabelFrame(vpane, text="실행 로그")
        vpane.add(logf, weight=1)
        bar = ttk.Frame(logf)
        bar.pack(fill="x")
        ttk.Button(bar, text="로그 지우기", command=self.clear_log).pack(side="right", padx=4, pady=2)
        self.logtext = tk.Text(logf, height=10, wrap="word", font=self.log_font, state="disabled")
        sb = ttk.Scrollbar(logf, command=self.logtext.yview)
        self.logtext.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        self.logtext.pack(fill="both", expand=True)
        self.logtext.tag_configure("cmd", font=self.bold_font, foreground="#1a4fa0")
        self.logtext.tag_configure("warn", background=WARN_BG)
        self.logtext.tag_configure("err", foreground=ERR_FG)
        self.logtext.tag_configure("ok", foreground="#1b7a1b")

        self.tab2d = self._tab_2d()
        self.tab3d = self._tab_3d()
        self.tabres = self._tab_results()
        self.nb.bind("<<NotebookTabChanged>>", self._on_tab)

    # ------------------------------------------------ 공용: 파일 고르기 줄
    def _file_row(self, parent, row, label, var, values_fn, filetypes, on_pick=None):
        ttk.Label(parent, text=label, font=self.bold_font).grid(row=row, column=0, sticky="w", pady=3)
        cb = ttk.Combobox(parent, textvariable=var, values=values_fn(), width=40)
        cb.grid(row=row, column=1, sticky="we", pady=3)
        cb.configure(postcommand=lambda: cb.configure(values=values_fn()))

        def browse():
            start = os.path.dirname(absp(var.get())) if var.get() else self.settings.get("last_dir") or ROOT
            p = filedialog.askopenfilename(parent=self.root, initialdir=start, filetypes=filetypes)
            if p:
                var.set(rel(p))
                self.settings["last_dir"] = os.path.dirname(p)
                if on_pick:
                    on_pick()

        ttk.Button(parent, text="찾아보기…", command=browse).grid(row=row, column=2, padx=4)
        if on_pick:
            cb.bind("<<ComboboxSelected>>", lambda e: on_pick())
            cb.bind("<FocusOut>", lambda e: on_pick())
        return cb

    def _recordings(self):
        return find_files(is_recording, self.settings.get("last_dir"))

    def _trajs(self):
        return find_files(lambda f: f.lower().endswith("_traj.csv"), self.settings.get("last_dir"))

    def _error_tab(self, key, title):
        sf = ScrollFrame(self.nb)
        self.nb.add(sf, text=title)
        ttk.Label(sf.inner, text=f"{SCRIPTS[key]}를 읽지 못해서 이 탭을 쓸 수 없어요.\n\n{self.opt_err[key]}\n\n"
                  "오른쪽 위 [업데이트] 버튼으로 최신 코드를 받은 뒤 GUI를 다시 켜 보세요.\n"
                  "패키지가 없다는 오류면: pip install -r requirements_laptop.txt",
                  foreground=ERR_FG, wraplength=600, justify="left").pack(anchor="w")
        return sf

    # ------------------------------------------------ 2D 탭
    def _tab_2d(self):
        if "2d" not in self.opts:
            self.form2d_main = self.form2d_adv = None
            return self._error_tab("2d", "2D 지도")
        sf = ScrollFrame(self.nb)
        self.nb.add(sf, text="2D 지도")
        f = sf.inner
        f.columnconfigure(1, weight=1)
        ttk.Label(f, text="수평으로 들고 걸은 녹화로 2D 지도와 걸어간 경로를 만들어요 (laptop/slam2d.py).",
                  foreground="#555").grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 6))
        self.file2d = tk.StringVar()
        self._file_row(f, 1, "녹화 파일", self.file2d, self._recordings,
                       [("녹화 파일", "walk*.csv"), ("CSV", "*.csv"), ("모든 파일", "*.*")], self._picked_2d)

        opts = self.opts["2d"]
        main = [o for o in opts if o["dest"] in MAIN_OPTIONS["2d"]]
        adv = [o for o in opts if o["dest"] not in MAIN_OPTIONS["2d"] and o["dest"] not in HIDDEN["2d"]]
        self.form2d_main = OptionForm(f, main, MAIN_OPTIONS["2d"], MAIN_HINTS)
        self.form2d_main.grid(row=2, column=0, columnspan=3, sticky="we", pady=(6, 0))
        self.adv2d = Collapsible(f, "고급 옵션")
        self.adv2d.grid(row=3, column=0, columnspan=3, sticky="we", pady=(8, 0))
        self.form2d_adv = OptionForm(self.adv2d.body, adv)
        self.form2d_adv.pack(fill="x")

        btns = ttk.Frame(f)
        btns.grid(row=4, column=0, columnspan=3, sticky="w", pady=12)
        b = ttk.Button(btns, text="2D 지도 만들기", style="Run.TButton", command=self.run_2d)
        b.pack(side="left")
        self.run_buttons.append(b)
        return sf

    def _map_png(self, csv_path):
        base = os.path.splitext(absp(csv_path))[0]
        name = os.path.basename(base)
        for p in (base + "_map.png", os.path.join(os.path.dirname(base), "results", name + "_map.png")):
            if os.path.exists(p):
                return p
        return None

    def _picked_2d(self):
        p = self.file2d.get().strip()
        png = self._map_png(p) if p else None
        if png:
            self._set_preview(self.tab2d, png, "", "이미 만든 지도예요. 다시 만들려면 [2D 지도 만들기]를 누르세요.")

    def run_2d(self):
        p = self.file2d.get().strip()
        if not p or not os.path.isfile(absp(p)):
            messagebox.showwarning("녹화 파일", "녹화 파일을 골라 주세요 (walk*.csv).", parent=self.root)
            return
        try:
            args = self.form2d_main.args() + self.form2d_adv.args()
        except ValueError as e:
            messagebox.showwarning("입력 확인", str(e), parent=self.root)
            return
        cmd = [sys.executable, SCRIPTS["2d"], p] + args + ["--no-show"]
        self.save_settings()
        self.run_command(cmd, lambda code, lines: self._done_2d(code, lines, p))

    def _done_2d(self, code, lines, p):
        if code != 0:
            return
        summary = next((ln.strip() for ln in lines if "걸은 거리" in ln and "시작-끝 거리" in ln), "")
        warn = [ln.strip() for ln in lines if ln.strip().startswith("⚠")]
        base = os.path.splitext(absp(p))[0]
        self._set_preview(self.tab2d, base + "_map.png", summary.replace(" | ", "\n"), "\n".join(warn))
        traj = base + "_traj.csv"
        if os.path.exists(traj) and hasattr(self, "poses3d"):
            self.poses3d.set(rel(traj))  # 3D 탭 경로 파일 기본값 = 마지막으로 만든 경로
            self.log(f"3D 탭의 위치(경로) 파일을 {rel(traj)}로 채웠어요", "ok")

    # ------------------------------------------------ 3D 탭
    def _tab_3d(self):
        if "3d" not in self.opts:
            self.form3d_adv = None
            return self._error_tab("3d", "3D")
        sf = ScrollFrame(self.nb)
        self.nb.add(sf, text="3D")
        f = sf.inner
        f.columnconfigure(1, weight=1)
        ttk.Label(f, text="기울여 든 녹화 + 같은 코스 수평 녹화의 경로로 3D를 만들어요 (laptop/tilt3d.py).",
                  foreground="#555").grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 6))
        self.file3d = tk.StringVar()
        self.poses3d = tk.StringVar()
        self._file_row(f, 1, "기울인 녹화", self.file3d, self._recordings,
                       [("녹화 파일", "walk*.csv"), ("CSV", "*.csv"), ("모든 파일", "*.*")], self._picked_3d)
        self._file_row(f, 2, "위치(경로) 파일", self.poses3d, self._trajs,
                       [("경로 파일", "*_traj.csv"), ("CSV", "*.csv"), ("모든 파일", "*.*")])
        ttk.Label(f, text="2D 탭에서 같은 코스를 수평으로 걸은 녹화로 만든 *_traj.csv", foreground="#555").grid(
            row=3, column=1, columnspan=2, sticky="w")

        # 높이 정하는 방법
        self.mode3d = tk.StringVar(value="ceiling")
        box = ttk.LabelFrame(f, text="높이 정하는 방법", padding=8)
        box.grid(row=4, column=0, columnspan=3, sticky="we", pady=(10, 0))
        box.columnconfigure(3, weight=1)
        ttk.Radiobutton(box, text="천장 높이로 계산", value="ceiling", variable=self.mode3d,
                        command=self._mode_changed).grid(row=0, column=0, columnspan=4, sticky="w")
        ttk.Label(box, text="천장 높이").grid(row=1, column=1, sticky="w", padx=(20, 6))
        self.ceiling3d = tk.StringVar()
        self.ceil_entry = ttk.Entry(box, textvariable=self.ceiling3d, width=8)
        self.ceil_entry.grid(row=1, column=2, sticky="w")
        ttk.Label(box, text="m  — 바닥·천장 거리로 높이와 기울기를 함께 계산 (가장 정확)",
                  foreground="#555").grid(row=1, column=3, sticky="w", padx=4)
        ttk.Radiobutton(box, text="높이·기울기 직접 입력", value="direct", variable=self.mode3d,
                        command=self._mode_changed).grid(row=2, column=0, columnspan=4, sticky="w", pady=(8, 0))
        ttk.Label(box, text="라이다 높이").grid(row=3, column=1, sticky="w", padx=(20, 6))
        self.height3d = tk.StringVar(value="2.0")
        self.height_entry = ttk.Entry(box, textvariable=self.height3d, width=8)
        self.height_entry.grid(row=3, column=2, sticky="w")
        ttk.Label(box, text="m  — 바닥에서 라이다까지", foreground="#555").grid(row=3, column=3, sticky="w", padx=4)
        ttk.Label(box, text="기울기").grid(row=4, column=1, sticky="w", padx=(20, 6))
        self.tilt3d = tk.StringVar()
        self.tilt_entry = ttk.Entry(box, textvariable=self.tilt3d, width=8)
        self.tilt_entry.grid(row=4, column=2, sticky="w")
        ttk.Label(box, text="°  수평 기준 (수직에서 25°면 65°). 비우면 자동 계산", foreground="#b05000",
                  font=self.bold_font).grid(row=4, column=3, sticky="w", padx=4)

        # 숙인 방향
        self.down3d = tk.StringVar(value="0")
        dbox = ttk.LabelFrame(f, text="아래로 숙인 쪽", padding=8)
        dbox.grid(row=5, column=0, columnspan=3, sticky="we", pady=(10, 0))
        ttk.Radiobutton(dbox, text="라이다 0° 표시(삼각형) 쪽  (--down 0)", value="0",
                        variable=self.down3d).pack(anchor="w")
        ttk.Radiobutton(dbox, text="반대쪽  (--down 180)", value="180", variable=self.down3d).pack(anchor="w")
        ttk.Label(dbox, text="3D가 거꾸로 보이거나 천장 높이가 이상하면 이것을 바꿔 보세요.",
                  foreground="#555").pack(anchor="w")

        # 위치 맞추기
        abox = ttk.Frame(f)
        abox.grid(row=6, column=0, columnspan=3, sticky="we", pady=(10, 0))
        ttk.Label(abox, text="위치 맞추기", font=self.bold_font).pack(side="left", padx=(0, 8))
        align_opt = next((o for o in self.opts["3d"] if o["dest"] == "align"), None)
        choices = (align_opt or {}).get("choices") or ["stretch", "time"]
        self.align_values = [ALIGN_TEXT.get(c, c) for c in choices]
        self.align3d = tk.StringVar(value=ALIGN_TEXT.get("stretch", self.align_values[0]))
        ttk.Combobox(abox, textvariable=self.align3d, values=self.align_values, state="readonly",
                     width=34).pack(side="left")

        # 고급 옵션 (자동)
        adv = [o for o in self.opts["3d"] if o["dest"] not in MAIN_OPTIONS["3d"] and o["dest"] not in HIDDEN["3d"]]
        self.adv3d = Collapsible(f, "고급 옵션 (핸드폰 기울기 등)")
        self.adv3d.grid(row=7, column=0, columnspan=3, sticky="we", pady=(10, 0))
        self.form3d_adv = OptionForm(self.adv3d.body, adv)
        self.form3d_adv.pack(fill="x")

        btns = ttk.Frame(f)
        btns.grid(row=8, column=0, columnspan=3, sticky="w", pady=12)
        b = ttk.Button(btns, text="3D 만들기", style="Run.TButton", command=self.run_3d)
        b.pack(side="left")
        self.run_buttons.append(b)
        self.viewer_btn = ttk.Button(btns, text="3D 뷰어 열기", command=self.open_viewer, state="disabled")
        self.viewer_btn.pack(side="left", padx=8)
        self._mode_changed()
        return sf

    def _mode_changed(self):
        ceil = self.mode3d.get() == "ceiling"
        self.ceil_entry.configure(state="normal" if ceil else "disabled")
        self.height_entry.configure(state="disabled" if ceil else "normal")
        self.tilt_entry.configure(state="disabled" if ceil else "normal")

    def _html_3d(self):
        p = self.file3d.get().strip()
        return os.path.splitext(absp(p))[0] + "_3d.html" if p else None

    def _picked_3d(self):
        html = self._html_3d()
        has = bool(html and os.path.exists(html))
        self.viewer_btn.configure(state="normal" if has else "disabled")
        png = html[:-5] + ".png" if html else None
        if png and os.path.exists(png):
            self._set_preview(self.tab3d, png, "", "이미 만든 3D예요. [3D 뷰어 열기]로 돌려 볼 수 있어요.")

    def open_viewer(self):
        html = self._html_3d()
        if html and os.path.exists(html):
            open_in_browser(html)
        else:
            messagebox.showinfo("3D 뷰어", "아직 3D를 만들지 않았어요. [3D 만들기]를 먼저 누르세요.", parent=self.root)

    def _float(self, text, name):
        try:
            return float(text)
        except ValueError:
            raise ValueError(f"'{name}' 칸에는 숫자를 넣어 주세요 (지금: {text})")

    def run_3d(self):
        p, poses = self.file3d.get().strip(), self.poses3d.get().strip()
        if not p or not os.path.isfile(absp(p)):
            messagebox.showwarning("기울인 녹화", "기울여서 찍은 녹화 파일을 골라 주세요.", parent=self.root)
            return
        if not poses or not os.path.isfile(absp(poses)):
            messagebox.showwarning("위치(경로) 파일",
                                   "위치(경로) 파일(*_traj.csv)을 골라 주세요.\n"
                                   "없으면 2D 탭에서 같은 코스를 수평으로 걸은 녹화로 먼저 지도를 만드세요.",
                                   parent=self.root)
            return
        try:
            args = ["--poses", poses]
            if self.mode3d.get() == "ceiling":
                c = self.ceiling3d.get().strip()
                if not c:
                    raise ValueError("천장 높이(m)를 넣어 주세요. 모르면 '높이·기울기 직접 입력'을 고르세요.")
                if self._float(c, "천장 높이") <= 0:
                    raise ValueError("천장 높이는 0보다 커야 해요.")
                args += ["--ceiling", c]  # --height/--tilt와 같이 넘기지 않음
            else:
                h = self.height3d.get().strip() or "2.0"
                if self._float(h, "라이다 높이") <= 0:
                    raise ValueError("라이다 높이는 0보다 커야 해요.")
                t = self.tilt3d.get().strip()
                if t:
                    tv = self._float(t, "기울기")
                    if not 0 < tv < 90:
                        raise ValueError("기울기는 수평 기준 0~90° 사이로 넣어 주세요.\n"
                                         "(수직에서 25°라면 90 − 25 = 65°)")
                args += ["--height", h, "--tilt", t or "auto"]
            args += ["--down", self.down3d.get()]
            align = next((c for c, txt in ALIGN_TEXT.items() if txt == self.align3d.get()), self.align3d.get())
            if align != "stretch":
                args += ["--align", align]
            args += self.form3d_adv.args()
        except ValueError as e:
            messagebox.showwarning("입력 확인", str(e), parent=self.root)
            return
        cmd = [sys.executable, SCRIPTS["3d"], p] + args
        self.save_settings()
        self.viewer_btn.configure(state="disabled")
        self.run_command(cmd, lambda code, lines: self._done_3d(code, lines, p))

    def _done_3d(self, code, lines, p):
        self._picked_3d()
        if code != 0:
            return
        main = next((ln.strip() for ln in lines if ln.startswith("높이 ") and "기울기" in ln), "")
        m = next((re.search(r"천장 높이 약 [\d.]+ ?m", ln) for ln in lines if ln.startswith("확인용:")), None)
        summary = "\n".join(x for x in [main.split(", 숙인")[0], m.group(0) if m else ""] if x)
        warn = [ln.strip() for ln in lines if ln.strip().startswith("⚠")]
        hint = "실제 천장과 많이 다르면 '아래로 숙인 쪽'을 바꿔 보세요."
        base = os.path.splitext(absp(p))[0] + "_3d"
        self._set_preview(self.tab3d, base + ".png", summary, "\n".join([hint] + warn))

    # ------------------------------------------------ 결과 탭
    def _tab_results(self):
        f = ttk.Frame(self.nb, padding=8)
        self.nb.add(f, text="결과")
        ttk.Label(f, text="팀원과 3D를 공유하려면 _3d.html을 깃허브 docs/3d 폴더에 올리세요 "
                  "(Add file → Upload files).", foreground="#555", wraplength=600).pack(anchor="w")
        bar = ttk.Frame(f)
        bar.pack(fill="x", pady=6)
        ttk.Button(bar, text="새로 고침", command=self.refresh_results).pack(side="left")
        ttk.Button(bar, text="폴더 열기", command=self.open_result_folder).pack(side="left", padx=6)
        ttk.Label(bar, text="두 번 누르기: 그림은 미리보기, html은 브라우저, csv는 탐색기", foreground="#555").pack(
            side="left", padx=6)
        cols = ("name", "kind", "time", "folder")
        tv = ttk.Treeview(f, columns=cols, show="headings", selectmode="browse")
        for c, t, w in zip(cols, ("파일 이름", "종류", "수정 시각", "폴더"), (200, 100, 140, 180)):
            tv.heading(c, text=t)
            tv.column(c, width=w, anchor="w")
        sb = ttk.Scrollbar(f, command=tv.yview)
        tv.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        tv.pack(fill="both", expand=True)
        tv.bind("<Double-1>", self._open_result)
        self.results = tv
        return f

    def refresh_results(self):
        import time
        tv = self.results
        tv.delete(*tv.get_children())
        items = []
        for d in SEARCH_DIRS:
            for dirpath, _, files in os.walk(os.path.join(ROOT, d)):
                for fn in files:
                    kind = next((k for suf, k in RESULT_KINDS if fn.lower().endswith(suf)), None)
                    if kind:
                        p = os.path.join(dirpath, fn)
                        items.append((os.path.getmtime(p), p, fn, kind))
        for mt, p, fn, kind in sorted(items, reverse=True):  # 최신이 위
            tv.insert("", "end", iid=p, values=(fn, kind, time.strftime("%Y-%m-%d %H:%M", time.localtime(mt)),
                                                rel(os.path.dirname(p))))

    def _open_result(self, _e=None):
        sel = self.results.selection()
        if not sel:
            return
        p = sel[0]
        if not os.path.exists(p):
            self.refresh_results()
            return
        if p.lower().endswith(".png"):
            self._set_preview(self.tabres, p, os.path.basename(p), "")
        elif p.lower().endswith(".html"):
            open_in_browser(p)
        else:
            reveal_file(p)

    def open_result_folder(self):
        sel = self.results.selection()
        folder = os.path.dirname(sel[0]) if sel else os.path.join(ROOT, "recordings")
        if not os.path.isdir(folder):
            folder = ROOT
        open_path(folder)

    # ------------------------------------------------ 미리보기
    def _set_preview(self, tab, path, summary, hint):
        self.tab_preview[str(tab)] = (path, summary, hint)
        if self.nb.select() == str(tab):
            self.preview.show(path, summary, hint)

    def _on_tab(self, _e=None):
        cur = self.nb.select()
        if cur == str(self.tabres):
            self.refresh_results()
        self.preview.show(*self.tab_preview.get(cur, (None, "", "")))

    # ------------------------------------------------ 로그
    def log(self, text, tag=None):
        if tag is None and text.lstrip().startswith("⚠"):
            tag = "warn"
        t = self.logtext
        t.configure(state="normal")
        t.insert("end", text + "\n", tag or ())
        t.see("end")
        t.configure(state="disabled")

    def clear_log(self):
        self.logtext.configure(state="normal")
        self.logtext.delete("1.0", "end")
        self.logtext.configure(state="disabled")

    # ------------------------------------------------ 실행기 (별도 스레드)
    def _set_busy(self, busy, text=""):
        self.busy = busy
        for b in self.run_buttons:
            b.configure(state="disabled" if busy else "normal")
        self.status.configure(text=text)

    def run_task(self, title, func, done):
        """func(emit) → 종료 코드. 별도 스레드에서 돌리고, 출력은 한 줄씩 로그로."""
        if self.busy:
            return
        self.run_lines = []
        self._set_busy(True, "실행 중…")

        def emit(line):
            self.q.put(("line", line))

        def work():
            try:
                code = func(emit)
            except Exception:
                emit(traceback.format_exc().rstrip())
                code = 1
            self.q.put(("done", code, done))

        if title:
            self.log("")
            self.log(title, "cmd")
        threading.Thread(target=work, daemon=True).start()

    def run_command(self, cmd, done=None):
        def func(emit):
            env = dict(os.environ, PYTHONIOENCODING="utf-8", PYTHONUNBUFFERED="1", MPLBACKEND="Agg")
            try:
                self.proc = subprocess.Popen(
                    cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                    text=True, encoding="utf-8", errors="replace", env=env,
                    creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            except OSError as e:
                emit(f"실행할 수 없어요: {e}")
                return 1
            for line in self.proc.stdout:
                line = line.rstrip("\r\n")
                if "\r" in line:  # 진행 표시가 \r로 덮어쓰는 경우 마지막 것만
                    line = line.split("\r")[-1]
                emit(line)
            code = self.proc.wait()
            self.proc = None
            return code

        self.run_task(show_cmd(cmd), func, done)

    def _poll(self):
        try:
            while True:
                item = self.q.get_nowait()
                if item[0] == "line":
                    self.run_lines.append(item[1])
                    self.log(item[1])
                else:
                    self._finish(item[1], item[2])
        except queue.Empty:
            pass
        self.root.after(80, self._poll)

    def _finish(self, code, done):
        self._set_busy(False)
        lines = list(self.run_lines)
        if code == 0:
            self.log("✔ 끝 (성공)", "ok")
        elif code != NO_INTERNET:
            self.log(f"✘ 실패 (종료 코드 {code}) — 마지막 20줄:", "err")
            for ln in lines[-20:]:
                self.log(ln, "err")
        if done:
            try:
                done(code, lines)
            except Exception:
                self.log(traceback.format_exc().rstrip(), "err")
        if code != 0 and code != NO_INTERNET and not self._quiet_fail:
            messagebox.showerror("실행 실패", "실행 실패 — 로그를 확인하세요", parent=self.root)
        self._quiet_fail = False

    # ------------------------------------------------ 업데이트
    def on_update(self):
        if self.busy:
            return
        use_git = os.path.isdir(os.path.join(ROOT, ".git")) and shutil.which("git")
        how = "git pull로" if use_git else "깃허브 ZIP을 받아서"
        if not messagebox.askyesno(
                "업데이트", f"{how} 최신 코드를 받아요.\n\n"
                "코드(laptop, rpi, chungmi, docs 등)만 바뀌고,\n"
                "녹화 파일(data/, recordings/)과 config.yaml은 그대로예요.\n\n계속할까요?", parent=self.root):
            return
        if use_git:
            self.run_command(["git", "pull"], self._done_git)
        else:
            self.run_task("> 업데이트 (ZIP 내려받기)", zip_update, self._done_zip)

    def _done_git(self, code, lines):
        text = "\n".join(lines)
        if code != 0:
            if re.search(r"resolve host|unable to access|Could not read from remote|timed out", text, re.I):
                self._quiet_fail = True
                messagebox.showwarning("업데이트", "인터넷 연결을 확인하세요.", parent=self.root)
            return
        if re.search(r"Already up to date|이미 업데이트", text, re.I):
            messagebox.showinfo("업데이트", "이미 최신 코드예요.", parent=self.root)
        else:
            messagebox.showinfo("업데이트", "업데이트 완료 — GUI를 다시 켜 주세요", parent=self.root)

    def _done_zip(self, code, lines):
        if code == NO_INTERNET:
            messagebox.showwarning("업데이트", "인터넷 연결을 확인하세요.\n(아무 파일도 바꾸지 않았어요)",
                                   parent=self.root)
        elif code == 0:
            messagebox.showinfo("업데이트", "업데이트 완료 — GUI를 다시 켜 주세요", parent=self.root)

    # ------------------------------------------------ 설정 기억
    def _load_tab_settings(self):
        s = self.settings
        t2 = s.get("2d") or {}
        if self.form2d_main is not None:
            self.file2d.set(t2.get("file", ""))
            self.form2d_main.set_values(t2.get("main"))
            self.form2d_adv.set_values(t2.get("adv"))
            self.adv2d.toggle(t2.get("adv_open", False))
            self._picked_2d()
        t3 = s.get("3d") or {}
        if self.form3d_adv is not None:
            self.file3d.set(t3.get("file", ""))
            self.poses3d.set(t3.get("poses", ""))
            if t3.get("mode") in ("ceiling", "direct"):
                self.mode3d.set(t3["mode"])
            self.ceiling3d.set(t3.get("ceiling", ""))
            self.height3d.set(t3.get("height", "2.0"))
            self.tilt3d.set(t3.get("tilt", ""))
            if t3.get("down") in ("0", "180"):
                self.down3d.set(t3["down"])
            if t3.get("align") in self.align_values:
                self.align3d.set(t3["align"])
            self.form3d_adv.set_values(t3.get("adv"))
            self.adv3d.toggle(t3.get("adv_open", False))
            self._mode_changed()
            self._picked_3d()
        self._on_tab()

    def save_settings(self):
        s = self.settings
        s["geometry"] = self.root.geometry()
        if self.form2d_main is not None:
            s["2d"] = {"file": self.file2d.get(), "main": self.form2d_main.values(),
                       "adv": self.form2d_adv.values(), "adv_open": self.adv2d.open.get()}
        if self.form3d_adv is not None:
            s["3d"] = {"file": self.file3d.get(), "poses": self.poses3d.get(), "mode": self.mode3d.get(),
                       "ceiling": self.ceiling3d.get(), "height": self.height3d.get(), "tilt": self.tilt3d.get(),
                       "down": self.down3d.get(), "align": self.align3d.get(),
                       "adv": self.form3d_adv.values(), "adv_open": self.adv3d.open.get()}
        try:
            with open(SETTINGS_PATH, "w", encoding="utf-8") as f:
                json.dump(s, f, ensure_ascii=False, indent=2)
        except OSError:
            pass

    def on_close(self):
        proc = self.proc
        if proc is not None and proc.poll() is None:  # 실행 중이면 끝내고 닫기
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
        self.save_settings()
        self.root.destroy()


def main():
    if sys.platform == "win32":
        try:  # 고해상도 화면에서 글씨가 흐리지 않게
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
