"""Select local datasets and run the existing private Hugging Face uploader."""
import json
from pathlib import Path
import queue
import re
import subprocess
import threading
import tkinter as tk
from tkinter import messagebox, ttk

import yaml

VIEWER = Path(__file__).resolve().parents[1]
BG, PANEL, TEXT, MUTED, ACCENT = "#10151e", "#1c2635", "#edf3fa", "#9faec3", "#61dfc4"


def destination(root):
    config = yaml.safe_load((VIEWER / "config.yaml").read_text())
    configured = (VIEWER.parents[1] / "datasets").resolve()
    if configured != root:
        raise ValueError("Dataset roots differ")
    hf = config["hf"]
    return hf["repo_id"] + "/" + hf["path_in_repo"].rstrip("/")


def plan(root, target, name, full):
    if not isinstance(name, str) or not re.fullmatch(r'[\w-][\w.-]*', name):
        raise ValueError("Select one local dataset folder.")
    counts = {}
    for split in (("success", "failure") if full else ("success",)):
        path = root / name / split / "lerobot/meta/info.json"
        if path.is_file() and path.resolve() == path:
            n = int(json.loads(path.read_text())["total_episodes"])
            if n > 0:
                counts[split] = n
    if not counts:
        raise ValueError("No matching recordings. Refresh the viewer.")
    return {"root": str(root), "destination": target, "folders": {name: counts}}


def command(selection, full, check=False):
    args = [str(VIEWER / "run.sh"), "--send", "--viewer-plan", json.dumps(selection)]
    if full:
        args.append("--full")
    if check:
        args.append("--check")
    elif "approval" not in selection:
        args.append("--remote-check")
    return args


def transfer(args, events):
    # Keep shell output, credentials and SDK tracebacks out of the UI.
    error = "Transfer failed. Check the dataset, network and HF permissions."
    try:
        with subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True, errors="replace") as proc:
            for line in proc.stdout:
                if line.startswith("VIEWER_REPORT "):
                    events.put(("report", json.loads(line.split(" ",1)[1])))
                if line.startswith("VIEWER "):
                    events.put(("progress", line[7:].strip()))
                if line.startswith("ERROR: "):
                    message = line[7:].strip()
                    if message.isascii() and "hf_" not in message:
                        error = message
            result = proc.wait()
    except (OSError, ValueError):
        result = 1
        error = "Could not start the viewer upload process."
    events.put(("error", error) if result else ("complete", ""))


class UploadDialog:
    def __init__(self, viewer, root, selected, full):
        self.target = destination(root)
        self.full = full
        self.selection = plan(root, self.target, selected, full)
        for split in ("success", "failure"):
            shown = sum(ep.outcome == split for ep in viewer.items)
            if shown != self.selection["folders"][selected].get(split, 0):
                raise ValueError("Episode list changed. Refresh the viewer before sending.")
        self.busy = False
        self.events = queue.Queue()
        self.window = w = tk.Toplevel(viewer.window)
        w.title("Send to Hugging Face")
        w.configure(bg=BG, padx=22, pady=20)
        w.geometry("680x265")
        w.minsize(580,255)
        w.transient(viewer.window)
        w.protocol("WM_DELETE_WINDOW", self.close)
        w.bind("<Escape>", lambda _: self.close())
        w.grab_set()
        viewer.label(w, "Send to Hugging Face", 17, TEXT).pack(fill="x")
        viewer.label(w, "Private dataset   /   " + self.target, 10, ACCENT).pack(fill="x", pady=(5,12))
        scope = "Success + Failure" if full else "Success only"
        viewer.label(w, f"{selected}   /   {scope}   /   {len(viewer.items)} episodes",11,TEXT).pack(fill="x")
        self.bar = ttk.Progressbar(w,mode="indeterminate")
        self.bar.pack(fill="x",pady=(12,6))
        self.status = viewer.label(w, "", 10, MUTED)
        self.status.configure(wraplength=560, justify="left")
        self.status.pack(fill="x")
        footer = tk.Frame(w, bg=BG)
        footer.pack(side="bottom", fill="x")
        self.submit = viewer.button(footer, "Review upload", self.review, True)
        self.submit.pack(side="right")
        self.check = viewer.button(footer, "Check locally", lambda:self.start(True))
        self.check.pack(side="right", padx=8)
        self.cancel = viewer.button(footer,"Close",self.close)
        self.cancel.pack(side="left")
        self.controls = [self.submit,self.check,self.cancel]
        self.review()

    def review(self):
        self.start(False)

    def confirm(self, report):
        lines = [self.target, ""]
        for path, counts in report["folders"].items():
            lines.append(f"{path}: {counts['new']} new, {counts['updated']} metadata updates, "
                         f"{counts['identical']} unchanged")
        lines.extend(["", f"Upload {report['bytes']/2**20:.2f} MiB of changes?",
                      "Identical files are skipped. No remote files will be deleted."])
        if messagebox.askyesno("Confirm incremental upload", "\n".join(lines),
                               parent=self.window, default="no"):
            self.start(False, report["approval"])
        else:
            self.status.configure(text="Cancelled. Nothing uploaded.",fg=MUTED)

    def start(self, check, approval=None):
        if self.busy or not self.selection:
            return
        self.busy, self.local = True, check
        self.approved = approval is not None
        self.report = None
        for widget in self.controls:
            widget.configure(state="disabled")
        self.status.configure(text="Checking local recordings...",fg=MUTED)
        self.bar.start()
        selection = dict(self.selection)
        if approval:
            selection["approval"] = approval
        args = command(selection,self.full,check)
        threading.Thread(target=transfer,args=(args,self.events),daemon=True).start()
        self.window.after(100,self.poll)

    def poll(self):
        while not self.events.empty():
            event, text = self.events.get()
            if event == "report":
                self.report = text
                continue
            if event == "progress":
                if text == "validated":
                    text = "Local check passed." if self.local else "Checking HF access..."
                self.status.configure(text=text[:1].upper()+text[1:])
                continue
            self.bar.stop()
            self.busy = False
            for widget in self.controls:
                widget.configure(state="normal")
            if event == "error":
                self.status.configure(text=text,fg="#ff9c90")
            elif self.local:
                self.status.configure(text="Local check passed. Nothing uploaded.",fg=ACCENT)
            elif not self.report:
                self.status.configure(text="No comparison result. Check the sender version.",fg="#ff9c90")
            else:
                count = sum(c["new"]+c["updated"] for c in self.report["folders"].values())
                if not count:
                    self.status.configure(text="Already up to date. Nothing uploaded.",fg=ACCENT)
                elif self.approved:
                    self.status.configure(text=f"Upload complete. {count} files sent.",fg=ACCENT)
                else:
                    self.confirm(self.report)
            return
        self.window.after(100,self.poll)

    def close(self):
        if not self.busy:
            self.window.destroy()
