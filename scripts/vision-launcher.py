"""R1 desktop manager for vision preview and auto-aim control."""
import os
import sys
from pathlib import Path
import subprocess
import socket
import threading
import time
import gi
gi.require_version("Gtk","3.0")
from gi.repository import Gtk, GLib, Gio

root=Path(__file__).resolve().parents[1]
base=Path(GLib.get_user_config_dir())
login=base/"autostart/rm27-vision-view.desktop"
setting=base/"rm27/vision-view-mode"
color_setting=base/"rm27/enemy-color"
log=root/"build/vision-view.log"

MODES=("detect","track","full")

def monitor(app):
    bus=f"/dev/shm/rm27-{os.getuid()}/bus"
    while not app.done.is_set():
        try:
            with socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET) as feed:
                feed.settimeout(1)
                feed.connect(bus)
                feed.sendall(b"I")
                if feed.recv(1)!=b"1":
                    raise OSError("handshake")
                feed.settimeout(None)
                with subprocess.Popen([root/"build/imu_monitor","--stdin"],stdin=feed,
                                      stdout=subprocess.PIPE,text=True) as proc:
                    app.reader=proc
                    try:
                        app.sample=None
                        stamp=seq=None
                        changed=0
                        for line in proc.stdout:
                            if app.done.is_set(): break
                            if line.startswith("#"): continue
                            row=line.split(",")
                            if row[4]==seq: continue
                            seq=row[4]
                            now=time.monotonic()
                            if stamp!=row[6]:
                                stamp,changed=row[6],now
                            app.sample=(now,changed,row[16]=="1",int(row[14])&4)
                    finally:
                        proc.terminate()
                        app.reader=None
        except (OSError,ValueError,IndexError):
            pass
        if app.done.wait(1): break

def save(mode, enabled):
    if mode not in MODES:
        raise ValueError(mode)
    setting.parent.mkdir(parents=True,exist_ok=True)
    setting.write_text(mode)
    if enabled:
        login.parent.mkdir(parents=True,exist_ok=True)
        tmp=login.with_suffix(".tmp")
        tmp.write_text("[Desktop Entry]\nType=Application\nName=RM27 视觉自瞄\n"
                       f'Exec=bash "{root}/scripts/vision-r1.sh" --login\nTerminal=false\n')
        tmp.replace(login)
    else:
        login.unlink(missing_ok=True)

if "--test" in sys.argv:
    assert os.environ.get("XDG_CONFIG_HOME","").startswith("/tmp/")
    save("track",True)
    assert "--login" in login.read_text() and setting.read_text()=="track"
    save("full",True)
    assert setting.read_text()=="full"
    save("detect",False)
    assert not login.exists()
    print("login settings passed")
    sys.exit(0)

class Launcher(Gtk.Application):
    def __init__(self):
        super().__init__(application_id="org.rm27.VisionView",flags=Gio.ApplicationFlags.FLAGS_NONE)
        self.proc=None

    def do_activate(self):
        if self.get_windows():
            self.win.present()
            return
        self.win=Gtk.ApplicationWindow(application=self,title="启动自瞄")
        self.win.set_default_size(430,450)
        self.win.set_border_width(22)
        box=Gtk.Box(orientation=Gtk.Orientation.VERTICAL,spacing=12)
        self.win.add(box)
        title=Gtk.Label(xalign=0)
        title.set_markup("<big><b>启动自瞄</b></big>    ·    视觉控制")
        box.add(title)
        saved=setting.read_text().strip() if setting.exists() else "detect"
        self.detect=Gtk.RadioButton.new_with_label_from_widget(None,"仅检测（只读预览，不发包）")
        self.track=Gtk.RadioButton.new_with_label_from_widget(self.detect,"检测 + 跟踪（发包，不开火）")
        self.full=Gtk.RadioButton.new_with_label_from_widget(self.detect,"完整控制（发包，开火建议 0/1）")
        for r,mode in ((self.detect,"detect"),(self.track,"track"),(self.full,"full")):
            r.set_active(saved==mode)
        for r in (self.detect,self.track,self.full): box.add(r)
        saved_color=color_setting.read_text().strip() if color_setting.exists() else "auto"
        self.color_red=Gtk.RadioButton.new_with_label_from_widget(None,"敌方装甲板：红色")
        self.color_blue=Gtk.RadioButton.new_with_label_from_widget(self.color_red,"敌方装甲板：蓝色")
        self.color_auto=Gtk.RadioButton.new_with_label_from_widget(self.color_red,"敌方装甲板：自动（下位机）")
        for r,c in ((self.color_red,"red"),(self.color_blue,"blue"),(self.color_auto,"auto")):
            r.set_active(saved_color==c)
        color_row=Gtk.Box(spacing=12)
        for r in (self.color_red,self.color_blue,self.color_auto): color_row.pack_start(r,False,False,0)
        box.add(color_row)
        box.add(Gtk.Label(label="敌方颜色在下位机无回传时生效；仅检测为只读预览，跟踪/完整控制会向主控发包",xalign=0))
        self.serial=Gtk.Label(xalign=0)
        self.serial.set_line_wrap(True)
        box.add(self.serial)
        self.done=threading.Event()
        self.sample=self.reader=None
        threading.Thread(target=monitor,args=(self,),daemon=True).start()
        self.check_serial()
        GLib.timeout_add(250,self.check_serial)
        box.add(Gtk.Separator())
        self.auto=Gtk.CheckButton(label="开机自启动（登录桌面后启动所选模式）")
        self.auto.set_active(login.is_file())
        box.add(self.auto)
        self.status=Gtk.Label(label="仅检测预览按 Q/Esc 退出；自瞄模式点击“停止”结束",xalign=0)
        self.status.set_line_wrap(True)
        box.add(self.status)
        row=Gtk.Box(spacing=12)
        self.options=Gtk.Button(label="保存设置")
        self.options.connect("clicked",self.persist)
        self.action=Gtk.Button(label="启动")
        self.action.get_style_context().add_class("suggested-action")
        self.action.connect("clicked",self.toggle)
        for b in (self.options,self.action):row.pack_start(b,True,True,0)
        box.pack_end(row,False,False,0)
        self.win.connect("delete-event",self.close)
        self.win.show_all()
        if "--login" in sys.argv and login.is_file():
            self.toggle()
            self.win.iconify()

    def check_serial(self,*_):
        ports=sorted(str(p) for pattern in ("ttyUSB*", "ttyACM*")
                     for p in Path("/dev").glob(pattern) if p.is_char_device())
        sample=self.sample
        now=time.monotonic()
        if sample and now-sample[0]<0.5:
            pose="无效" if not sample[2] else ("更新中" if now-sample[1]<0.5 else "时间戳停滞")
            msg="主控收包正常 · IMU "+pose
            if sample[3]: msg+="\n主控报告视觉通信超时（0x04）"
        elif not ports:
            msg="未发现 USB 串口"
        elif self.reader is None:
            msg="已发现串口 · 等待共享采集服务"
        else:
            msg="已发现串口 · 暂无新主控帧"
        self.serial.set_text(msg)
        return True

    def persist(self,*_):
        try:
            if self.full.get_active(): self.mode="full"
            elif self.track.get_active(): self.mode="track"
            else: self.mode="detect"
            self.color="red" if self.color_red.get_active() else ("blue" if self.color_blue.get_active() else "auto")
            save(self.mode,self.auto.get_active())
            color_setting.write_text(self.color)
            self.status.set_text("已保存，下次登录自动启动所选模式" if self.auto.get_active() else "已保存，自动启动已关闭")
            return True
        except OSError as e:
            self.status.set_text(str(e))
            return False

    def toggle(self,*_):
        if self.proc:
            self.proc.terminate()
            return
        if not self.persist():return
        try:
            with log.open("w") as out:
                self.proc=subprocess.Popen(["bash","scripts/vision-r1.sh",self.mode,self.color],cwd=root,
                                           stdout=out,stderr=subprocess.STDOUT)
        except OSError as e:
            self.status.set_text(str(e))
            return
        self.action.set_label("停止")
        for r in (self.detect,self.track,self.full):r.set_sensitive(False)
        self.status.set_text("自瞄已启动，向下位机发包" if self.mode in ("track","full")
                             else "预览进程已启动，等待共享相机画面")
        GLib.timeout_add(400,self.watch)

    def watch(self):
        code=self.proc.poll()
        if code is None:return True
        self.proc=None
        self.action.set_label("启动")
        for r in (self.detect,self.track,self.full):r.set_sensitive(True)
        self.status.set_text("已停止" if code in (0,-15) else "启动失败，请查看 build/vision-view.log")
        self.win.present()
        return False

    def close(self,*_):
        self.done.set()
        reader=self.reader
        if reader is not None: reader.terminate()
        if self.proc:self.proc.terminate()
        return False

sys.exit(Launcher().run([sys.argv[0]]))
