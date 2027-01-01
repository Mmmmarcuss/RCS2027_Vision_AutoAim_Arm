"""GTK view of the read-only RM27 receiver. Start from the project root."""
import os
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

import gi
gi.require_version("Gtk", "3.0")
from gi.repository import Gtk, GLib

history = Path("logs/imu").resolve()
port = sys.argv[1]
header = ("unix_s,sof_hex,version,msg_id,seq,length,stamp_ms,yaw_deg,pitch_up_deg,"
          "roll_deg,speed_mps,mode,color,status,fault,crc_hex,pose_ok,raw_hex\n")
window = Gtk.Window(title="IMU 实时姿态")
window.set_position(Gtk.WindowPosition.CENTER)
window.set_border_width(20)
box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=12)
window.add(box)


def label(parent, text=""):
    item = Gtk.Label(label=text, xalign=0)
    parent.pack_start(item, False, False, 0)
    return item


top = Gtk.Box()
box.add(top)
label(top).set_markup("<big><b>IMU 实时姿态</b></big>    主控 → R1   /   只读")
link = Gtk.LinkButton.new_with_label(history.as_uri(), "查看历史")
top.pack_end(link, False, False, 0)
state = label(box, "等待主控数据")
rates = label(box)
cards = Gtk.Box(homogeneous=True, spacing=12)
box.add(cards)
values = []
for name in ("Yaw  偏航", "Pitch  抬头为正", "Roll  横滚", "弹速  m/s"):
    card = Gtk.Frame(label=name)
    cards.add(card)
    value = Gtk.Label(label="—", margin=12)
    card.add(value)
    values.append(value)
fields = label(box)
flags = label(box)
box.add(Gtk.Separator())
label(box, "最近通过校验的原始帧    /    HEX")
raw = label(box)
raw.set_selectable(True)
record = label(box, "尚未写入数据")
source = label(box, os.path.realpath(port) + "    ·    460800   8N1")
window.connect("destroy", Gtk.main_quit)
window.show_all()

proc = log = frame = None
pending = bytearray()
last = changed = count = updates = total = 0
crc = malformed = "0"
start = time.monotonic()


def receive(fd, condition):
    global log, frame, last, changed, count, updates, total, crc, malformed
    try:
        chunk = os.read(fd, 65536)
        if not chunk:
            if proc.args[-1] == "--stdin" or proc.wait() == 0:
                Gtk.main_quit()
            state.set_text("接收已停止，请检查串口连接或占用情况后重新打开")
            return False
        pending.extend(chunk)
        lines = pending.split(b"\n")
        pending[:] = lines.pop()
        for line in lines:
            row = line.decode("ascii")
            if row.startswith("#"):
                crc, malformed = row[1:].split(",")
                continue
            data = row.split(",")
            last = time.monotonic()
            if not frame or data[6] != frame[6]:
                changed = last
                updates += 1
            frame = data
            count += 1
            if total % 120000 == 0:
                if log:
                    log.close()
                if shutil.disk_usage(history).free < 1024**3:
                    raise OSError("剩余空间不足 1 GiB")
                path = history / (time.strftime("%Y%m%d-%H%M%S") + f"-{time.time_ns()}.csv")
                log = path.open("x", encoding="ascii")
                log.write(header)
            log.write(row + "\n")
            total += 1
    except OSError as exc:
        record.set_text(f"读写失败，监视已停止   {exc}")
        proc.terminate()
        return False
    return True


def refresh():
    global start, count, updates
    now = time.monotonic()
    dt = now - start
    if dt >= 1:
        rates.set_text(f"收帧 {count/dt:.1f} Hz     时间戳更新 {updates/dt:.1f} Hz"
                       f"     CRC 错误 {crc}     格式异常 {malformed}")
        start, count, updates = now, 0, 0
        if log and not log.closed and proc.poll() is None:
            try:
                log.flush()
                record.set_text(f"已记录 {total:,} 帧    {Path(log.name).name}")
            except OSError as exc:
                record.set_text(f"保存失败，监视已停止   {exc}")
                proc.terminate()
    if proc.poll() is not None:
        state.set_text("接收已停止，请检查串口连接或占用情况后重新打开")
        return False
    if not frame:
        state.set_text("等待主控数据，请检查 USB 串口和供电")
        return True
    (_, sof, ver, msg, seq, length, stamp, yaw, pitch, roll, speed,
     mode, color, status, fault, check, valid, packet) = frame
    stale = now - last > .25
    note = ("通信超时" if stale else "时间戳停滞" if now - changed > .25
            else "姿态无效" if valid != "1" else "姿态有效")
    tint = "#11845b" if note == "姿态有效" else "#d45b25"
    state.set_markup(f'<span foreground="{tint}" weight="bold">{note}</span>    最近一帧   {seq}    主控时间 {stamp} ms')
    for item, val in zip(values, (yaw, pitch, roll, speed)):
        item.set_markup(f"<big><b>{float(val):.2f}</b></big>" + ("°" if item != values[3] else ""))
        item.set_sensitive(not stale and (note == "姿态有效" if item != values[3] else bool(int(status)&2)))
    modes = {"0":"手动", "1":"仅跟踪", "2":"自瞄"}
    colors = {"0":"未知", "1":"红", "2":"蓝"}
    fields.set_text(f"帧头 {sof}    版本 {ver}    类型 0x{int(msg):02X}    载荷 {length} B    CRC 0x{check}  通过\n"
                    f"模式 {mode} · {modes.get(mode,'未定义')}      敌方颜色 {color} · {colors.get(color,'未定义')}")
    s, f = int(status), int(fault)
    faults = ["IMU 设备异常", "云台执行机构异常", "视觉通信超时", "姿态反馈异常"] + ["保留"] * 4
    detail = "  ".join(f"bit{i} {name}" for i, name in enumerate(faults) if f & (1<<i))
    flags.set_text(f"状态 0x{s:02X}   {s:08b}     IMU 有效 {s&1}    弹速有效 {(s>>1)&1}    视觉接管 {(s>>3)&1}\n"
                   f"故障 0x{f:02X}   {f:08b}     " + (detail or "无"))
    raw.set_markup("<tt>" + "\n".join(bytes.fromhex(packet[i:i+34]).hex(" ").upper()
                                        for i in range(0,len(packet),34)) + "</tt>")
    return True


try:
    history.mkdir(parents=True, exist_ok=True)
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as feed:
        feed.settimeout(3)
        feed.connect(os.path.join(os.environ["RM27_FEED_DIR"],"bus"))
        feed.sendall(b"I")
        if feed.recv(1)!=b"1":
            raise OSError("共享服务未响应")
        feed.settimeout(None)
        source.set_text("共享采集服务    ·    只读    ·    460800 8N1")
        proc = subprocess.Popen(["build/imu_monitor", "--stdin"], stdin=feed, stdout=subprocess.PIPE)
    if proc:
        GLib.io_add_watch(proc.stdout.fileno(), GLib.IO_IN | GLib.IO_HUP | GLib.IO_ERR, receive)
        GLib.timeout_add(100, refresh)
except OSError as exc:
    state.set_text(str(exc))
try:
    Gtk.main()
finally:
    if proc:
        proc.terminate()
        proc.communicate()
    if log:
        log.close()
