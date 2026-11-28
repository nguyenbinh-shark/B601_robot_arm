"""Desktop controls for local B601-RS simulation."""

from collections import deque
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import tkinter as tk
from tkinter import filedialog, ttk

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco as mj
import numpy as np
from PIL import Image, ImageTk

from .desktop_plots import DEMO, LIVE, JointPlots
from .grasp_sim import GraspSimulation
from .interface import CONTROL_PERIOD
from .model import ROOT
from .sim_link import DesktopSession
from .telemetry import SAMPLE_STEPS, CsvRecording, Sample, read_trace

ROS_IMAGE = "b601-ros-sim:jazzy"
SHARED_ROS_CONTAINER = "b601-mujoco-shared"
OUTPUT = ROOT / "artifacts" / "desktop"
CAMERAS = ("Toàn cảnh", "Trên cao", "Cổ tay D405")
BACKENDS = {"Servo vị trí": "position", "HAC momen": "hac", "HAC thích nghi": "adaptive"}
TRAJECTORIES = {"Chuyển đoạn khớp": "joint", "Đường thẳng TCP": "cartesian", "Bước mượt": "step"}


def ros_command(with_rviz=True, session=None):
    command = [
        "docker", "run", "--rm", "--init", "--network", "none",
        "--name", SHARED_ROS_CONTAINER if session is not None else "b601-mujoco-ros",
        "--user", f"{os.getuid()}:{os.getgid()}",
        "--env", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
        "--env", "ROS_LOG_DIR=/tmp/b601-ros-logs",
        "--env", "PYTHONDONTWRITEBYTECODE=1",
    ]
    for directory in ("b601", "models", "ros2"):
        command += ["--volume", f"{ROOT / directory}:/work/{directory}:ro"]
    if session is not None:
        command += ["--volume", f"{session.directory}:/work/desktop-session:rw",
                    "--env", "B601_SIM_SESSION=/work/desktop-session"]
    if with_rviz:
        command += ["--env", "DISPLAY", "--env", "QT_X11_NO_MITSHM=1",
                    "--env", "LIBGL_ALWAYS_SOFTWARE=1",
                    "--volume", "/tmp/.X11-unix:/tmp/.X11-unix:ro"]
        xauth = Path(os.environ.get("XAUTHORITY", Path.home() / ".Xauthority"))
        if xauth.is_file():
            command += ["--volume", f"{xauth.resolve()}:/tmp/b601.Xauthority:ro",
                        "--env", "XAUTHORITY=/tmp/b601.Xauthority"]
    return [*command, ROS_IMAGE, "bash", "/work/ros2/start_sim.sh", "true" if with_rviz else "false"]


class Desktop:
    def __init__(self, window):
        self.window = window
        window.title("B601-RS · Mô phỏng đồng bộ")
        window.geometry("1120x720")
        window.minsize(780, 540)
        window.configure(background="#edf2f6")
        window.protocol("WM_DELETE_WINDOW", self.close)

        style = ttk.Style(window)
        style.theme_use("clam")
        style.configure("TFrame", background="#edf2f6")
        style.configure("TLabel", background="#edf2f6", foreground="#192e45", font=("DejaVu Sans", 10))
        style.configure("Title.TLabel", font=("DejaVu Sans", 24, "bold"))
        style.configure("Section.TLabel", font=("DejaVu Sans", 12, "bold"))
        style.configure("TButton", padding=(10, 6), font=("DejaVu Sans", 10))
        style.configure("Primary.TButton", background="#145a78", foreground="white")
        style.map("Primary.TButton", background=[("active", "#1b7591"), ("disabled", "#8498a6")],
                  foreground=[("disabled", "#e0e7eb")])

        self.sim = GraspSimulation()
        self.renderer = mj.Renderer(self.sim.model, width=640, height=480)
        self.camera = mj.MjvCamera()
        self.camera.lookat[:] = (.31, -.035, .22)
        self.camera.distance = 1.24
        self.camera.azimuth = 129
        self.camera.elevation = -30
        self.camera_name = tk.StringVar(value=CAMERAS[0])
        self.sim_status = tk.StringVar(value="Đã mở scene B601-RS")
        self.job_status = tk.StringVar(value="Sẵn sàng")
        self.record_status = tk.StringVar(value="CSV · Phiên MuJoCo đang xem")
        self.job = None
        self.job_kind = None
        self.log_path = None
        self.stopping = False
        self.closing = False
        self.running = False
        self.session = None
        self.remote_epoch = None
        self.remote_busy = False
        self.last_update = time.monotonic()
        self.accumulator = 0.
        self.last_paint = 0.
        self.last_plot = 0.
        self.preview = None
        self.steps_since_sample = 0
        self.live_samples = deque(maxlen=round(15. / (CONTROL_PERIOD * SAMPLE_STEPS)) + 1)
        self.recording = None
        self.demo_trace = None
        self.demo_samples = []
        self.tracking = []
        self.sliders = []
        self.scales = []

        view = ttk.Frame(window, padding=(22, 12))
        view.pack(fill="both", expand=True)
        view.columnconfigure(0, weight=4, minsize=430)
        view.columnconfigure(1, weight=1, minsize=285)
        view.rowconfigure(2, weight=1)
        ttk.Label(view, text="B601-RS", style="Title.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(view, textvariable=self.sim_status).grid(row=1, column=0, sticky="w", pady=(0, 12))
        self.tabs = ttk.Notebook(view)
        self.tabs.grid(row=2, column=0, sticky="nsew", padx=(0, 12))
        self.camera_tab = ttk.Frame(self.tabs, padding=6)
        self.tabs.add(self.camera_tab, text="Camera")
        self.plots = JointPlots(self.tabs, self.plot_samples, self.export_demo)
        self.tabs.add(self.plots, text="Đồ thị")
        self.tabs.bind("<<NotebookTabChanged>>", self.view_changed)

        self.image = tk.Canvas(self.camera_tab, width=1, height=1, highlightthickness=0,
                               background="#223343")
        self.image_id = self.image.create_image(0, 0)
        self.image.bind("<Configure>", self.resize_preview)
        self.image.pack(fill="both", expand=True)

        bar = ttk.Frame(self.camera_tab)
        bar.pack(fill="x", pady=(8, 0))
        self.play = ttk.Button(bar, text="Chạy", style="Primary.TButton", command=self.toggle)
        self.play.pack(side="left", padx=(0, 8))
        self.reset_button = ttk.Button(bar, text="Đặt lại", command=self.reset)
        self.reset_button.pack(side="left", padx=(0, 12))
        selector = ttk.Combobox(bar, textvariable=self.camera_name, values=CAMERAS, width=16, state="readonly")
        selector.pack(side="left")
        selector.bind("<<ComboboxSelected>>", lambda _event: self.paint())

        right = ttk.Notebook(view)
        right.grid(row=2, column=1, sticky="nsew")
        panel = ttk.Frame(right, padding=10)
        right.add(panel, text="Điều khiển")
        panel.columnconfigure(1, weight=1)
        ttk.Label(panel, text="Điều khiển MuJoCo", style="Section.TLabel").grid(row=0, columnspan=3, sticky="w")
        ttk.Label(panel, text="Góc đặt (°) và hành trình mỗi ngón (mm)").grid(row=1, columnspan=3, sticky="w")
        for i, (low, high) in enumerate(self.sim.limits):
            scale = 180. / np.pi if i < 6 else 1000.
            variable = tk.DoubleVar(value=0.)
            text = tk.StringVar(value="0.0")
            self.sliders.append(variable)
            self.tracking.append(text)
            ttk.Label(panel, text=f"J{i + 1}" if i < 6 else "Kẹp").grid(row=i + 2, column=0, sticky="w")
            slider = ttk.Scale(panel, from_=low * scale, to=high * scale, variable=variable,
                               command=lambda value, label=text: label.set(f"{float(value):.1f}"))
            slider.grid(row=i + 2, column=1, sticky="ew", padx=10, pady=3)
            self.scales.append(slider)
            ttk.Label(panel, width=6, textvariable=text).grid(row=i + 2, column=2, sticky="e")
        self.apply_button = ttk.Button(panel, text="Áp dụng điểm đặt", command=self.apply_target)
        self.apply_button.grid(row=9, columnspan=3, sticky="w", pady=(7, 13))

        jobs = ttk.Frame(right, padding=10)
        right.add(jobs, text="Demo & ROS 2")
        ttk.Label(jobs, text="Demo quỹ đạo", style="Section.TLabel").pack(anchor="w")
        self.backend = tk.StringVar(value=next(iter(BACKENDS)))
        self.trajectory = tk.StringVar(value="Đường thẳng TCP")
        for variable, choices in ((self.backend, BACKENDS), (self.trajectory, TRAJECTORIES)):
            ttk.Combobox(jobs, textvariable=variable, values=tuple(choices), state="readonly").pack(
                fill="x", pady=(4, 0))
        self.demo_button = ttk.Button(jobs, text="Chạy demo", command=self.demo)
        self.demo_button.pack(anchor="w", pady=(7, 13))

        ttk.Separator(jobs).pack(fill="x", pady=(0, 9))
        ttk.Label(jobs, text="MoveIt 2 và RViz2", style="Section.TLabel").pack(anchor="w")
        self.ros_button = ttk.Button(jobs, text="Mở MoveIt + RViz", style="Primary.TButton", command=self.open_ros)
        self.ros_button.pack(anchor="w", pady=(6, 5))
        job_buttons = ttk.Frame(jobs)
        job_buttons.pack(anchor="w")
        self.stop_button = ttk.Button(job_buttons, text="Dừng", command=self.stop_job, state="disabled")
        self.stop_button.pack(side="left")
        ttk.Button(job_buttons, text="Nhật ký", command=self.show_log).pack(side="left", padx=(10, 0))
        ttk.Label(jobs, textvariable=self.job_status, wraplength=250).pack(anchor="w", pady=(6, 0))

        recording_bar = ttk.Frame(view)
        recording_bar.grid(row=3, columnspan=2, sticky="ew", pady=(8, 0))
        self.record_button = ttk.Button(recording_bar, text="Ghi CSV", command=self.toggle_recording)
        self.record_button.pack(side="left")
        ttk.Label(recording_bar, textvariable=self.record_status, wraplength=580).pack(side="left", padx=(12, 0))
        self.reset()
        self.update()

    def paint(self):
        name = self.camera_name.get()
        camera = {CAMERAS[0]: self.camera, CAMERAS[1]: "overhead_rgb", CAMERAS[2]: "wrist_rgb"}[name]
        self.renderer.update_scene(self.sim.data, camera=camera)
        self.preview = Image.fromarray(self.renderer.render())
        self.resize_preview()
        self.last_paint = time.monotonic()

    def resize_preview(self, _event=None):
        width, height = self.image.winfo_width(), self.image.winfo_height()
        if self.preview is None or min(width, height) < 2:
            return
        ratio = min(width / self.preview.width, height / self.preview.height)
        size = (max(1, round(self.preview.width * ratio)), max(1, round(self.preview.height * ratio)))
        self.photo = ImageTk.PhotoImage(self.preview.resize(size, Image.Resampling.BILINEAR), master=self.image)
        self.image.itemconfigure(self.image_id, image=self.photo)
        self.image.coords(self.image_id, width / 2, height / 2)

    def view_changed(self, _event=None):
        if self.tabs.select() == str(self.plots):
            self.plots.draw()
        else:
            self.paint()

    def plot_samples(self, source):
        return self.demo_samples if source == DEMO else self.live_samples

    def csv_path(self, prefix):
        try:
            OUTPUT.mkdir(parents=True, exist_ok=True)
        except OSError as error:
            self.record_status.set(f"Lỗi thư mục CSV · {error}")
            return None
        name = filedialog.asksaveasfilename(
            parent=self.window, title="Lưu dữ liệu CSV", initialdir=OUTPUT,
            initialfile=f"{prefix}-{time.strftime('%Y%m%d-%H%M%S')}.csv",
            defaultextension=".csv", filetypes=[("CSV", "*.csv")],
        )
        return Path(name) if name else None

    def toggle_recording(self):
        if self.recording is not None:
            self.stop_recording()
            return
        path = self.csv_path("telemetry")
        if path is None:
            return
        try:
            self.recording = CsvRecording(path, include_gripper=True)
            if self.session is None:
                self.recording.append(Sample.from_sim(self.sim))
                self.steps_since_sample = 0
        except OSError as error:
            self.stop_recording(error)
            return
        self.record_button.configure(text="Dừng và lưu CSV")
        self.record_status.set(f"Đang ghi · {path.name} · 50 Hz mô phỏng")

    def stop_recording(self, error=None):
        recording, self.recording = self.recording, None
        if recording is not None:
            try:
                recording.close()
            except OSError as close_error:
                error = error or close_error
            self.record_status.set(f"Đã lưu {recording.rows} mẫu · {recording.path.name}")
        if error is not None:
            self.record_status.set(f"Lỗi ghi CSV · {error}")
        self.record_button.configure(text="Ghi CSV")

    def export_demo(self):
        samples = self.demo_samples
        if not samples:
            return
        path = self.csv_path("demo")
        if path is None:
            return
        try:
            csv_file = CsvRecording(path, include_gripper=False)
            try:
                for sample in samples:
                    csv_file.append(sample)
            finally:
                csv_file.close()
        except OSError as error:
            self.record_status.set(f"Lỗi xuất demo · {error}")
        else:
            self.record_status.set(f"Đã xuất {len(samples)} mẫu demo · {path.name}")

    def sample(self):
        self.steps_since_sample = 0
        sample = Sample.from_sim(self.sim)
        self.live_samples.append(sample)
        if self.recording is not None:
            try:
                self.recording.append(sample)
            except OSError as error:
                self.stop_recording(error)

    def reset(self):
        if self.session is not None:
            self.send_remote(type="reset")
            return
        self.running = False
        self.accumulator = 0.
        self.stop_recording()
        self.play.configure(text="Chạy")
        self.sim.reset()
        self.live_samples.clear()
        self.sample()
        self.reflect_targets()
        self.sim_status.set("Tạm dừng · trạng thái khởi tạo")
        self.view_changed()

    def reflect_targets(self):
        for i, (variable, label) in enumerate(zip(self.sliders, self.tracking, strict=True)):
            value = self.sim.target[i] * (180. / np.pi if i < 6 else 1000.)
            variable.set(value)
            label.set(f"{value:.1f}")

    def toggle(self):
        if self.session is not None:
            self.send_remote(type="running", value=not self.running)
            return
        self.running = not self.running
        self.play.configure(text="Tạm dừng" if self.running else "Chạy")
        self.sim_status.set("Đang mô phỏng" if self.running else "Tạm dừng")

    def apply_target(self):
        values = np.array([variable.get() for variable in self.sliders])
        values[:6] = np.deg2rad(values[:6])
        values[6] /= 1000.
        if self.session is not None:
            self.send_remote(type="target", values=values.tolist())
            return
        self.sim.target[:] = np.clip(values, *self.sim.limits.T)
        if not self.running:
            self.toggle()

    def remote_controls(self, blocked):
        state = ["disabled"] if blocked else ["!disabled"]
        for widget in (self.apply_button, self.play, self.reset_button, *self.scales):
            widget.state(state)

    def send_remote(self, **message):
        if self.session.link is not None:
            try:
                self.session.link.send(message)
            except OSError as error:
                self.sim_status.set(f"Lỗi gửi lệnh đến MuJoCo · {error}")

    def receive_remote(self):
        changed = False
        try:
            for message in self.session.receive():
                if message["type"] == "error":
                    self.job_status.set(message["text"])
                    continue
                epoch = message["epoch"]
                busy = message["busy"]
                first = self.remote_epoch is None
                reset = not first and epoch != self.remote_epoch
                previous_target = self.sim.target
                previous_time = self.sim.data.time
                self.sim.restore(message["snapshot"])
                if reset:
                    self.stop_recording()
                    self.live_samples.clear()
                if message["sample"] and (not self.live_samples or self.sim.data.time > self.live_samples[-1].time + 1e-9):
                    self.sample()
                self.steps_since_sample = message["sample_phase"]
                if first or reset or busy or self.remote_busy or not np.array_equal(previous_target, self.sim.target):
                    self.reflect_targets()
                if first or busy != self.remote_busy:
                    self.remote_controls(busy)
                self.remote_epoch, self.remote_busy = epoch, busy
                self.running = message["running"]
                self.play.configure(text="Tạm dừng" if self.running else "Chạy")
                activity = "MoveIt đang thực thi" if busy else ("Đang mô phỏng" if self.running else "Tạm dừng")
                self.sim_status.set(f"Đồng bộ với RViz · {activity}")
                changed |= first or reset or previous_time != self.sim.data.time
            if self.session.link is not None and self.session.link.eof and not self.stopping:
                self.sim_status.set("Phiên RViz đã ngắt kết nối")
                self.stop_job()
        except (OSError, ValueError) as error:
            self.sim_status.set(f"Lỗi đồng bộ với RViz · {error}")
            self.stop_job()
        return changed

    def update(self):
        now = time.monotonic()
        changed = False
        if self.session is not None:
            changed = self.receive_remote()
        elif self.running:
            self.accumulator += min(now - self.last_update, .075)
            while self.accumulator >= CONTROL_PERIOD:
                self.sim.step()
                self.accumulator -= CONTROL_PERIOD
                self.steps_since_sample += 1
                if self.steps_since_sample == SAMPLE_STEPS:
                    self.sample()
            changed = True
        if changed:
            if self.tabs.select() == str(self.plots):
                if self.plots.source.get() == LIVE and now - self.last_plot >= .25:
                    self.plots.draw()
                    self.last_plot = now
            elif now - self.last_paint >= .07:
                self.paint()
        self.last_update = now
        self.poll_job()
        if self.closing and self.job is None:
            self.renderer.close()
            self.window.destroy()
        else:
            self.window.after(20, self.update)

    def start(self, kind, command, message):
        self.log_path = OUTPUT / f"{kind}-{time.time_ns()}.log"
        try:
            OUTPUT.mkdir(parents=True, exist_ok=True)
            with self.log_path.open("wb") as output:
                self.job = subprocess.Popen(command, cwd=ROOT, stdout=output,
                                            stderr=subprocess.STDOUT, start_new_session=True)
        except OSError as error:
            self.job_status.set(f"Lỗi khởi động · {error}")
            return
        self.job_kind = kind
        self.job_status.set(message)
        self.demo_button.configure(state="disabled")
        self.ros_button.configure(state="disabled")
        self.stop_button.configure(state="normal")

    def demo(self):
        backend = BACKENDS[self.backend.get()]
        trajectory = TRAJECTORIES[self.trajectory.get()]
        self.demo_trace = OUTPUT / f"demo-{time.time_ns()}.npz"
        self.start("demo", [sys.executable, "-m", "b601.demo", "--backend", backend,
                            "--trajectory", trajectory, "--out", str(self.demo_trace)], "Đang chạy demo quỹ đạo")

    def open_ros(self):
        if not shutil.which("docker"):
            self.job_status.set("Cần Docker để mở môi trường ROS 2 Jazzy")
            return
        image = subprocess.run(["docker", "image", "inspect", ROS_IMAGE], capture_output=True)
        if image.returncode:
            self.start("docker-build", ["docker", "build", "--quiet", "-t", ROS_IMAGE, "ros2"],
                       "Đang chuẩn bị ROS 2 Jazzy trong Docker")
        else:
            try:
                self.session = DesktopSession(dict(self.sim.snapshot(), sample_phase=self.steps_since_sample))
            except (OSError, ValueError) as error:
                self.job_status.set(f"Không mở được kết nối mô phỏng · {error}")
                return
            self.sim_status.set("Đang kết nối với MoveIt và RViz")
            self.plots.source.set(LIVE)
            self.remote_controls(True)
            self.start("ros", ros_command(session=self.session), "MuJoCo, RViz và đồ thị dùng chung trạng thái")
            if self.job is None:
                self.close_session()

    def close_session(self):
        self.session.close()
        self.session = None
        self.remote_epoch = None
        self.remote_busy = False
        self.running = False
        self.accumulator = 0.
        self.remote_controls(False)
        self.play.configure(text="Chạy")
        self.sim_status.set("Tạm dừng · tiếp tục cục bộ từ trạng thái cuối")
        self.reflect_targets()

    def poll_job(self):
        if self.job is None or self.job.poll() is None:
            return
        code, kind, stopped = self.job.returncode, self.job_kind, self.stopping
        self.job, self.job_kind, self.stopping = None, None, False
        self.ros_button.configure(state="normal")
        self.demo_button.configure(state="normal")
        self.stop_button.configure(state="disabled")
        if kind == "ros" and self.session is not None:
            self.close_session()
        if kind == "demo" and not stopped and self.demo_trace.is_file():
            try:
                self.demo_samples = read_trace(self.demo_trace)
            except (OSError, ValueError, KeyError) as error:
                self.job_status.set(f"Lỗi đọc vết demo · {error}")
                return
            if self.demo_samples:
                self.plots.select_demo()
                self.tabs.select(self.plots)
                self.plots.draw()
        if stopped:
            self.job_status.set("Đã dừng")
        elif code:
            self.job_status.set(f"Kết thúc với mã lỗi {code} · xem Nhật ký")
        elif kind == "docker-build" and not self.closing:
            self.open_ros()
        else:
            self.job_status.set("Demo hoàn tất · đã lưu vết NPZ" if kind == "demo" else "Đã đóng phiên ROS 2")

    def stop_job(self):
        if self.job is None or self.job.poll() is not None or self.stopping:
            return
        self.stopping = True
        self.job_status.set("Đang dừng")
        self.stop_button.configure(state="disabled")
        try:
            os.killpg(self.job.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass

    def show_log(self):
        if self.log_path is None:
            self.job_status.set("Nhật ký xuất hiện sau khi chạy demo hoặc mở ROS 2")
            return
        log_window = tk.Toplevel(self.window)
        log_window.title(self.log_path.name)
        field = tk.Text(log_window, width=105, height=27, font=("DejaVu Sans Mono", 10), wrap="word")
        field.pack(fill="both", expand=True, padx=12, pady=12)
        current_log = self.log_path

        def refresh():
            with current_log.open("rb") as stream:
                stream.seek(max(0, current_log.stat().st_size - 24000))
                contents = stream.read(24000).decode("utf-8", errors="replace")
            field.configure(state="normal")
            field.delete("1.0", "end")
            field.insert("end", contents or "Đang chờ đầu ra...")
            field.configure(state="disabled")
            field.see("end")
            log_window.after(650, refresh)

        refresh()

    def close(self):
        self.closing = True
        self.running = False
        self.stop_recording()
        self.stop_job()


def main():
    window = tk.Tk()
    Desktop(window)
    window.mainloop()


if __name__ == "__main__":
    main()
