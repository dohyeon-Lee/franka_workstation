"""Synchronized LeRobot playback and folder-scoped HF upload review."""
import json
import sys
import time
import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from tkinter import filedialog, ttk, messagebox

import av
import pyarrow.parquet as pq
import yaml
from PIL import ImageTk

COLLECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from hf_upload import UploadDialog

BG, PANEL, TEXT, MUTED, ACCENT = "#10151e", "#1c2635", "#edf3fa", "#9faec3", "#61dfc4"


def clock(seconds):
    minutes, seconds = divmod(int(seconds), 60)
    return f"{minutes:02}:{seconds:02}"


@dataclass
class Episode:
    label: str
    task: str
    length: int
    fps: float
    views: list
    dataset: Path
    outcome: str


def episodes(root):
    files = [p for p in root.glob("**/lerobot/meta/info.json") if ".trash" not in p.parts]
    if (root / "meta/info.json").is_file() and root.name != "lerobot":
        files.append(root / "meta/info.json")
    for path in sorted(files, key=lambda p: p.stat().st_mtime, reverse=True):
        try:
            info = json.loads(path.read_text())
            fps = float(info["fps"])
            cameras = [k for k, v in info["features"].items() if v["dtype"] == "video"]
            cameras.sort(key=lambda k: ("wrist" not in k, k))
            folder = path.parents[1]
            for table in sorted((path.parent / "episodes").glob("*/*.parquet")):
                columns = [k for k in pq.read_schema(table).names
                           if k in ("episode_index", "tasks", "length") or k.startswith("videos/")]
                for row in pq.read_table(table, columns=columns).to_pylist():
                    views = []
                    for key in cameras:
                        prefix = f"videos/{key}/"
                        video = info["video_path"].format(
                            video_key=key, chunk_index=row[prefix + "chunk_index"],
                            file_index=row[prefix + "file_index"])
                        views.append((key.split(".")[-1], folder / video,
                                      round(row[prefix + "from_timestamp"] * fps)))
                    length = row["length"]
                    if views and length > 0:
                        outcome = folder.parent.name
                        label = f"{outcome.title()}   /   Episode {row['episode_index']:04d}   /   {clock(length/fps)}"
                        yield Episode(label, "  •  ".join(row.get("tasks") or []), length, fps,
                                      views, folder.parent.parent, outcome)
        except Exception as exc:
            print(f"Cannot load {path}: {exc}", flush=True)


class Video:
    def __init__(self, path):
        self.container = av.open(str(path))
        self.stream = self.container.streams.video[0]
        self.frames = None
        self.index = -1

    def read(self, target, fps, width):
        if self.frames is None or target < self.index or target > self.index + 15:
            self.container.seek(int(target / fps / self.stream.time_base), stream=self.stream)
            self.frames = self.container.decode(self.stream)
            self.index = -1
        while self.index < target:
            self.frame = next(self.frames, None)
            if self.frame is None:
                raise ValueError(f"Video ended before frame {target}")
            self.index = round(self.frame.time * fps)
        if self.index != target:
            raise ValueError(f"Missing video frame {target}")
        height = round(width * self.frame.height / self.frame.width)
        return self.frame.reformat(width=width, height=height, format="rgb24").to_image()


class Decoder:
    """All reads and seeks run on a single worker, away from Tk."""
    def __init__(self):
        self.videos = {}

    def close(self):
        for video in self.videos.values():
            video.container.close()
        self.videos.clear()

    def read(self, episode, index, width):
        if self.videos.keys() != {path for _, path, _ in episode.views}:
            self.close()
            for _, path, _ in episode.views:
                self.videos[path] = Video(path)
        return [self.videos[path].read(start + index, episode.fps, width)
                for _, path, start in episode.views]


class Viewer:
    def __init__(self, window):
        self.window = window
        window.title("Demo viewer & sender")
        window.geometry(f"{min(1340, window.winfo_screenwidth()-60)}x{min(720, window.winfo_screenheight()-100)}")
        window.configure(bg=BG, padx=24, pady=18)
        self.decoder = Decoder()
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = self.episode = self.shown = None
        self.playing = False
        self.index = 0
        self.views = []
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TCombobox", padding=7, font=("DejaVu Sans", 11))
        header = self.row()
        self.label(header, "Demo viewer & sender", 18, TEXT).pack(side="left")
        self.label(window, "Send one folder at a time. The filter applies to uploads. Episode selection is for playback only.",
                   10, MUTED).pack(fill="x", pady=(4, 0))
        self.button(header, "Open folder", self.choose).pack(side="right")
        self.button(header, "Refresh", self.refresh).pack(side="right", padx=8)
        scope = self.row()
        self.full = tk.BooleanVar(window, False)
        self.scope_buttons = []
        for label, value in [("Success only", False), ("Success + Failure", True)]:
            button = self.button(scope, label, lambda choice=value: self.set_scope(choice))
            button.pack(side="left", padx=(0, 4), pady=(12, 8))
            self.scope_buttons.append(button)
        self.send_button = self.button(scope, "Send to HF", self.send, True)
        self.send_button.pack(side="right", pady=(12, 8))
        self.summary = self.label(scope, "", 10, MUTED)
        self.summary.pack(side="right", padx=12)
        fields = self.row()
        self.folder_menu, self.menu = [
            ttk.Combobox(fields, state="readonly", font=("DejaVu Sans", 11), width=18)
            for _ in range(2)]
        for col, (title, menu) in enumerate([("Dataset folder",self.folder_menu),("Episode",self.menu)]):
            fields.columnconfigure(col, weight=1, uniform="fields")
            padding = (0,8) if col == 0 else (8,0)
            self.label(fields, title, 10, MUTED).grid(row=0,column=col,sticky="w",padx=padding)
            menu.grid(row=1,column=col,sticky="ew",padx=padding,pady=(4,8))
        self.folder_menu.bind("<<ComboboxSelected>>", self.filter_episodes)
        self.menu.bind("<<ComboboxSelected>>", self.select)
        self.task = self.label(window, "", 11, ACCENT)
        self.task.pack(fill="x")
        self.canvas = tk.Frame(window, bg=BG)
        self.canvas.pack(fill="both", expand=True, pady=14)
        self.position = tk.IntVar()
        self.slider = tk.Scale(window, orient="horizontal", showvalue=False, variable=self.position, bg=BG,
                               troughcolor=PANEL, activebackground=ACCENT, highlightthickness=0,
                               bd=0, sliderlength=20, width=14, command=self.seek)
        self.slider.configure(bg=ACCENT)
        self.slider.pack(fill="x", pady=(0, 12))
        controls = self.row()
        self.play = self.button(controls, "Play", self.toggle, True)
        self.play.configure(width=7)
        self.play.pack(side="left")
        for title, step in [("<  Frame", -1), ("Frame  >", 1)]:
            self.button(controls, title, lambda s=step: self.step(s)).pack(side="left", padx=(8, 0))
        self.speed = ttk.Combobox(controls, values=["0.25x", "0.5x", "1x", "1.5x", "2x"],
                                  width=6, state="readonly")
        self.speed.current(2)
        self.speed.pack(side="right")
        self.counter = self.label(controls, "", 11, TEXT)
        self.counter.pack(side="right", padx=14)
        self.status = self.label(window, "", 10, MUTED)
        self.status.pack(fill="x", pady=(12, 0))
        window.bind("<space>", self.toggle)
        for key, delta in [("Left", -1), ("Right", 1)]:
            window.bind(f"<{key}>", lambda e, d=delta: self.step(d))
        window.protocol("WM_DELETE_WINDOW", self.close)
        config = yaml.safe_load((COLLECT / "config.yaml").read_text())
        self.root = (COLLECT / Path(config["collector"].get("dataset_root","../datasets")).expanduser()).resolve()
        self.dataset_root = self.root
        self.refresh()
        self.tick()

    def row(self):
        row = tk.Frame(self.window, bg=BG)
        row.pack(fill="x")
        return row

    @staticmethod
    def label(parent, text, size, color):
        return tk.Label(parent, text=text, anchor="w", bg=BG, fg=color, font=("DejaVu Sans", size))

    @staticmethod
    def button(parent, title, command, primary=False):
        return tk.Button(parent, text=title, command=command, relief="flat", bd=0,
                         bg=ACCENT if primary else PANEL, fg=BG if primary else TEXT,
                         font=("DejaVu Sans", 10, "bold"), padx=14, pady=8, cursor="hand2")

    def send(self):
        self.pause()
        if not self.can_send:
            return
        try:
            UploadDialog(self, self.dataset_root, self.folder.name, self.full.get())
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
            text = str(exc) if type(exc) is ValueError else "Check viewer/config.yaml and the local datasets directory."
            messagebox.showerror("Send to HF", text, parent=self.window)

    def choose(self):
        self.pause()
        folder = filedialog.askdirectory(initialdir=self.root)
        if folder:
            path = Path(folder).resolve()
            # Keep the local folder selector available when opening a child path.
            if path.is_relative_to(self.dataset_root):
                self.root = self.dataset_root
                self.refresh(preferred=next((p for p in (path, *path.parents)
                                             if p.parent == self.dataset_root), None))
            else:
                self.root = path
                self.refresh()

    def refresh(self, preferred=None):
        self.pause()
        groups = {}
        for episode in episodes(self.root):
            groups.setdefault(episode.dataset, []).append(episode)
        self.groups = groups
        self.folders = list(groups)
        names = [str(p.relative_to(self.root)) if self.root in p.parents else p.name for p in self.folders]
        self.folder_menu.configure(values=names)
        self.folder_menu.set("")
        preferred = preferred or getattr(self, "folder", None)
        if self.folders:
            self.folder_menu.current(self.folders.index(preferred) if preferred in groups else 0)
        self.filter_episodes()

    def set_scope(self, full):
        self.full.set(full)
        self.filter_episodes()

    def filter_episodes(self, event=None):
        full = self.full.get()
        for value, button in enumerate(self.scope_buttons):
            button.configure(bg=ACCENT if value == full else PANEL, fg=BG if value == full else TEXT)
        index = self.folder_menu.current()
        self.folder = self.folders[index] if index >= 0 else None
        self.items = [ep for ep in self.groups.get(self.folder, []) if full or ep.outcome != "failure"]
        self.menu.configure(values=[ep.label for ep in self.items])
        self.menu.set("")
        if self.items:
            previous = next((i for i,ep in enumerate(self.items) if self.episode and
                             ep.dataset == self.episode.dataset and ep.label == self.episode.label), 0)
            self.menu.current(previous)
        self.can_send = bool(self.items and self.folder.parent == self.dataset_root
                             and not self.folder.is_symlink()
                             and all(ep.outcome in ("success","failure") for ep in self.items))
        self.send_button.configure(state="normal" if self.can_send else "disabled")
        count = len(self.items)
        self.summary.configure(text=(f"HF scope: {count} episode{'s' if count != 1 else ''}"
                                    if self.can_send else "Playback only" if self.items else "No episodes"))
        self.select()

    def select(self, event=None):
        self.pause()
        self.window.focus_set()
        for child in self.canvas.winfo_children():
            child.destroy()
        self.views.clear()
        self.index = 0
        self.shown = self.request = None
        self.episode = self.items[self.menu.current()] if self.items else None
        self.counter.configure(text="")
        self.position.set(0)
        if not self.episode:
            self.task.configure(text="No successful episodes. Choose Success + Failure." if self.folder else
                                "No episodes found. Open a dataset folder or refresh.")
            self.status.configure(text=str(self.root))
            return
        self.slider.configure(to=self.episode.length - 1)
        self.task.configure(text=self.episode.task)
        self.status.configure(text=f"{self.episode.fps:g} fps    /    Space: play or pause    /    Left and right: step    /    {self.root}")
        for i, (name, _, _) in enumerate(self.episode.views):
            panel = tk.Frame(self.canvas, bg=BG)
            panel.place(relx=i/len(self.episode.views), rely=0, relwidth=1/len(self.episode.views), relheight=1)
            self.label(panel, name.replace("_", " ").upper(), 10, MUTED).pack(fill="x", pady=6)
            view = tk.Label(panel, bg=PANEL, bd=0)
            view.pack(fill="both", expand=True, padx=3)
            self.views.append(view)

    def pause(self):
        self.playing = False
        self.play.configure(text="Play")

    def toggle(self, event=None):
        if self.playing:
            self.pause()
        elif self.episode:
            if self.index == self.episode.length - 1:
                self.index = 0
            self.playing = True
            self.deadline = time.monotonic()
            self.play.configure(text="Pause")
        return "break"

    def seek(self, value):
        self.pause()
        self.index = int(value)

    def step(self, delta):
        if self.episode:
            self.seek(max(0, min(self.episode.length - 1, self.index + delta)))
        return "break"

    def tick(self):
        if self.episode and self.views[0].winfo_width() > 1:
            width = max(2, min(self.views[0].winfo_width(), int(self.views[0].winfo_height()*16/9)))
            key = (id(self.episode), self.index, width)
            if self.pending and self.pending.done():
                if self.request == key:
                    try:
                        for view, image in zip(self.views, self.pending.result()):
                            view.photo = ImageTk.PhotoImage(image)
                            view.configure(image=view.photo)
                        self.position.set(self.index)
                        self.counter.configure(text=(
                            f"{clock(self.index/self.episode.fps)} / {clock(self.episode.length/self.episode.fps)}"
                            f"     Frame {self.index+1} / {self.episode.length}"))
                    except Exception as exc:
                        self.pause()
                        self.status.configure(text=f"Playback error: {exc}")
                    self.shown = key
                self.pending = None
            if self.shown == key and self.playing and time.monotonic() >= self.deadline:
                if self.index == self.episode.length - 1:
                    self.pause()
                else:
                    self.index += 1
                    period = 1 / (self.episode.fps * float(self.speed.get()[:-1]))
                    self.deadline = max(time.monotonic(), self.deadline + period)
                    key = (id(self.episode), self.index, width)
            if not self.pending and self.shown != key:
                self.request = key
                self.pending = self.worker.submit(self.decoder.read, self.episode, self.index, width)
        self.window.after(8, self.tick)

    def close(self):
        self.worker.submit(self.decoder.close)
        self.worker.shutdown()
        self.window.destroy()


if __name__ == "__main__":
    app = tk.Tk()
    Viewer(app)
    app.mainloop()
