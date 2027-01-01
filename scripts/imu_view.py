"""Read-only desktop monitor for RM27 status and transmitted packet copies."""
import math
import os
import shutil
import socket
import struct
import subprocess
import time
from pathlib import Path

import gi
gi.require_version("Gtk", "3.0")
from gi.repository import Gtk, GLib

runtime = Path(os.environ["RM27_FEED_DIR"])
tx_path = runtime / "tx.sock"
rx_header = ("unix_s,sof_hex,version,msg_id,seq,length,stamp_ms,yaw_deg,pitch_up_deg,"
             "roll_deg,speed_mps,mode,color,status,fault,crc_hex,pose_ok,raw_hex")
tx_header = ("unix_s,sof_hex,version,msg_id,seq,length,stamp_ms,target_yaw_deg,"
             "target_pitch_deg,target_valid,fire_advice,vision_fault,crc_hex,crc_ok,raw_hex")
tx_format = struct.Struct("<2sBBHHIffBBBH")


def decode_tx(packet):
    if len(packet) != tx_format.size or packet[:4] != b"\xa5\x5a\x01\x02":
        return None
    sof, ver, msg, seq, length, stamp, yaw, pitch, valid, advice, fault, check = tx_format.unpack(packet)
    if length != 15:
        return None
    crc = 0xffff
    for byte in packet[:-2]:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xa001 if crc & 1 else 0)
    return [f"{time.time():.6f}", sof.hex().upper(), ver, msg, seq, length, stamp,
            yaw, pitch, valid, advice, fault, f"{check:04X}", int(crc == check), packet.hex().upper()]


def label(parent, text=""):
    item = Gtk.Label(label=text, xalign=0)
    parent.pack_start(item, False, False, 0)
    return item


def describe(bits, names):
    return " · ".join(name for i, name in enumerate(names) if bits & (1 << i)) or "无"


class Panel:
    def __init__(self, title, names, directory, header):
        self.path = Path(directory).resolve()
        self.header = header
        self.log = self.frame = None
        self.total = self.count = self.updates = self.last = self.changed = 0
        self.start = time.monotonic()
        self.errors = self.malformed = 0
        self.problem = ""
        box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=9)
        columns.add(box)
        row = Gtk.Box()
        box.add(row)
        label(row).set_markup(f"<big><b>{title}</b></big>")
        row.pack_end(Gtk.LinkButton.new_with_label(self.path.as_uri(), "查看历史"), False, False, 0)
        self.state = label(box)
        self.rates = label(box)
        cards = Gtk.Grid(column_homogeneous=True, column_spacing=8, row_spacing=6)
        box.add(cards)
        self.values = []
        for i, name in enumerate(names):
            card = Gtk.Frame(label=name)
            value = Gtk.Label(label="—", margin=7)
            card.add(value)
            cards.attach(card, i % 2, i // 2, 1, 1)
            self.values.append(value)
        self.fields = label(box, "等待数据\n")
        self.flags = label(box, "\n")
        self.flags.set_line_wrap(True)
        self.flags.set_max_width_chars(48)
        box.add(Gtk.Separator())
        self.raw = label(box, "原始帧 HEX\n")
        self.raw.set_selectable(True)
        self.record = label(box, "本次监视尚无记录")
        self.record.set_ellipsize(3)
        try:
            self.path.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            self.save_error(exc)

    def save_error(self, exc):
        self.record.set_text(f"历史保存失败：{exc}")
        self.log = False

    def accept(self, data):
        self.last = time.monotonic()
        if not self.frame or data[6] != self.frame[6]:
            self.changed = self.last
            self.updates += 1
        self.count += 1
        self.frame = data
        self.total += 1
        if self.log is False:
            return
        try:
            if (self.total - 1) % 120000 == 0:
                if self.log:
                    self.log.close()
                if shutil.disk_usage(self.path).free < 1024**3:
                    raise OSError("剩余空间不足 1 GiB")
                name = time.strftime("%Y%m%d-%H%M%S") + f"-{time.time_ns()}.csv"
                self.log = (self.path / name).open("x", encoding="ascii")
                self.log.write(self.header + "\n")
                self.record.set_tooltip_text(self.log.name)
            self.log.write(",".join(map(str, data)) + "\n")
        except OSError as exc:
            self.save_error(exc)

    def refresh(self, now):
        dt = now - self.start
        if dt >= 1:
            self.rates.set_text(f"{self.count/dt:.1f} Hz   时间戳更新 {self.updates/dt:.1f} Hz"
                                f"   CRC 错 {self.errors}   格式错 {self.malformed}")
            self.start, self.count, self.updates = now, 0, 0
            if self.log:
                try:
                    self.log.flush()
                    self.record.set_text(f"已记录 {self.total:,} 帧   ·   {Path(self.log.name).name}")
                except OSError as exc:
                    self.save_error(exc)
        if not self.frame:
            self.state.set_text(self.problem or ("等待主控数据" if self is rx else "等待发送 · 仅检测模式不发包"))
            return
        data = self.frame
        _, sof, ver, msg, seq, length, stamp = data[:7]
        stale = now - self.last > .25 or bool(self.problem)
        if self is rx:
            yaw, pitch, roll, speed, mode, color, status, fault, check, valid, packet = data[7:]
            s, f = int(status), int(fault)
            note = ("时间戳停滞" if now-self.changed > .25 else "姿态有效" if valid=="1" else "姿态无效")
            ok = note == "姿态有效"
            crc_ok = True
            vals = [f"{float(v):.2f}°" for v in (yaw, pitch, roll)] + [f"{float(speed):.2f}"]
            enabled = [ok]*3 + [math.isfinite(float(speed)) and float(speed) >= 14.0]
            modes = {"0":"手动", "1":"仅跟踪", "2":"自瞄"}
            colors = {"0":"未知", "1":"红", "2":"蓝"}
            extra = f"模式 {mode} · {modes.get(mode,'未知')}    敌方 {color} · {colors.get(color,'未知')}"
            detail = describe(f, ["IMU 设备异常", "执行机构异常", "视觉通信超时", "姿态反馈异常"])
            self.flags.set_text(f"状态 0x{s:02X}   IMU 有效 {s&1}   接管 {(s>>3)&1}\n"
                                f"故障 0x{f:02X}   {detail}")
        else:
            yaw, pitch, valid, advice, fault, check, crc_ok, packet = data[7:]
            ok = bool(crc_ok)
            note = "本机写入成功" if ok else "副本 CRC 错误"
            vals = [f"{yaw:.2f}°", f"{pitch:.2f}°", str(valid), str(advice)]
            enabled = [bool(valid and ok)]*2 + [ok, ok]
            extra = "无有效目标" if not valid else "目标有效"
            detail = describe(fault, ["相机异常", "推理异常", "姿态异常", "处理超时", "标定或配置异常"])
            self.flags.set_text(f"视觉故障 0x{fault:02X}   {fault:08b}\n{detail}")
        if stale:
            note = self.problem or ("接收已停" if self is rx else "未见新发送")
        tint = "#11845b" if ok and not stale else "#d45b25"
        self.state.set_markup(f'<span foreground="{tint}" weight="bold">{GLib.markup_escape_text(note)}</span>'
                              f'    最近序号 {seq}    时间戳 {stamp} ms')
        for item, value, active in zip(self.values, vals, enabled):
            item.set_markup(f"<big><b>{value}</b></big>")
            item.set_sensitive(not stale and active)
        self.fields.set_text(f"{sof}   v{ver}   类型 0x{int(msg):02X}   载荷 {length} B   CRC {check} "
                             f"{'通过' if crc_ok else '错误'}\n{extra}")
        self.raw.set_markup("<tt>" + "\n".join(bytes.fromhex(packet[i:i+34]).hex(" ").upper()
                                               for i in range(0,len(packet),34)) + "</tt>")
        for widget in (self.fields, self.flags, self.raw):
            widget.set_sensitive(not stale)


def receive(fd, condition):
    try:
        chunk = os.read(fd, 65536)
        if not chunk:
            raise OSError("接收已停止")
        pending.extend(chunk)
        lines = pending.split(b"\n")
        pending[:] = lines.pop()
        for line in lines:
            row = line.decode("ascii")
            if row.startswith("#"):
                rx.errors, rx.malformed = row[1:].split(",")
            else:
                rx.accept(row.split(","))
    except OSError as exc:
        rx.problem = str(exc)
        return False
    return True


def transmitted(fd, condition):
    try:
        for _ in range(32):
            data = decode_tx(listener.recv(256))
            if data is None:
                tx.malformed += 1
                continue
            tx.errors += int(not data[-2])
            tx.accept(data)
    except BlockingIOError:
        pass
    except OSError as exc:
        tx.problem = str(exc)
        return False
    return True


def refresh():
    now = time.monotonic()
    rx.refresh(now)
    tx.refresh(now)
    if not rx.frame or rx.problem or now-rx.last > .25:
        feedback.set_text("暂无新主控反馈")
    elif int(rx.frame[14]) & 4:
        feedback.set_markup('<span foreground="#d45b25" weight="bold">主控报告视觉通信超时 · 0x04</span>')
    else:
        feedback.set_text("主控未报告视觉通信超时")
    return True


window = Gtk.Window(title="实时数据包")
window.set_position(Gtk.WindowPosition.CENTER)
window.set_border_width(16)
box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10)
window.add(box)
top = Gtk.Box(spacing=18)
box.add(top)
label(top).set_markup("<big><b>实时数据包</b></big>    460800 · 8N1")
feedback = label(top)
box.add(Gtk.Separator())
columns = Gtk.Box(spacing=16)
box.add(columns)
rx = Panel("接收 RX   主控 → R1 · 34 B", ("Yaw 偏航", "Pitch 抬头为正", "Roll 横滚", "弹速 m/s"),
           "logs/imu", rx_header)
columns.add(Gtk.Separator(orientation=Gtk.Orientation.VERTICAL))
tx = Panel("发送 TX   R1 → 主控 · 25 B", ("目标 Yaw", "目标 Pitch", "目标有效", "开火建议"),
           "logs/tx", tx_header)
box.add(Gtk.Separator())
label(box, "只读监视   ·   下方为最近一帧 HEX   ·   发送只表示本机串口写入成功，主控没有逐帧回执")
window.connect("destroy", Gtk.main_quit)

pending = bytearray()
proc = None
listener = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
bound = False
try:
    # imu-r1.sh already holds the per-user monitor lock.
    if tx_path.is_socket():
        tx_path.unlink()
    listener.bind(str(tx_path))
    bound = True
    listener.setblocking(False)
    GLib.io_add_watch(listener.fileno(), GLib.IO_IN, transmitted)
except OSError as exc:
    tx.problem = str(exc)
try:
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as feed:
        feed.settimeout(3)
        feed.connect(str(runtime / "bus"))
        feed.sendall(b"I")
        if feed.recv(1) != b"1":
            raise OSError("共享服务未响应")
        feed.settimeout(None)
        proc = subprocess.Popen(["build/imu_monitor", "--stdin"], stdin=feed, stdout=subprocess.PIPE)
    GLib.io_add_watch(proc.stdout.fileno(), GLib.IO_IN | GLib.IO_HUP | GLib.IO_ERR, receive)
except OSError as exc:
    rx.problem = str(exc)
refresh()
GLib.timeout_add(100, refresh)
window.show_all()
try:
    Gtk.main()
finally:
    listener.close()
    if bound:
        tx_path.unlink(missing_ok=True)
    if proc:
        proc.terminate()
        proc.communicate()
    for panel in (rx, tx):
        if panel.log:
            panel.log.close()
