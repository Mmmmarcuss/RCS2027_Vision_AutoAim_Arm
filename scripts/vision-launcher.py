"""R1 desktop manager for the read-only preview."""
import os
import sys
from pathlib import Path
import subprocess
import gi
gi.require_version("Gtk","3.0")
from gi.repository import Gtk, GLib, Gio

root=Path(__file__).resolve().parents[1]
base=Path(GLib.get_user_config_dir())
login=base/"autostart/rm27-vision-view.desktop"
setting=base/"rm27/vision-view-mode"
log=root/"build/vision-view.log"

def save(mode, enabled):
    if mode not in ("detect","track"):
        raise ValueError(mode)
    setting.parent.mkdir(parents=True,exist_ok=True)
    setting.write_text(mode)
    if enabled:
        login.parent.mkdir(parents=True,exist_ok=True)
        tmp=login.with_suffix(".tmp")
        tmp.write_text("[Desktop Entry]\nType=Application\nName=RM27 只读视觉预览\n"
                       f'Exec=bash "{root}/scripts/vision-r1.sh" --login\nTerminal=false\n')
        tmp.replace(login)
    else:
        login.unlink(missing_ok=True)

if "--test" in sys.argv:
    assert os.environ.get("XDG_CONFIG_HOME","").startswith("/tmp/")
    save("track",True)
    assert "--login" in login.read_text() and setting.read_text()=="track"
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
        self.win.set_default_size(400,325)
        self.win.set_border_width(22)
        box=Gtk.Box(orientation=Gtk.Orientation.VERTICAL,spacing=12)
        self.win.add(box)
        title=Gtk.Label(xalign=0)
        title.set_markup("<big><b>视觉预览</b></big>    ·    只读")
        box.add(title)
        self.detect=Gtk.RadioButton.new_with_label_from_widget(None,"仅检测")
        self.track=Gtk.RadioButton.new_with_label_from_widget(self.detect,"检测 + 跟踪（画面编号）")
        self.track.set_active(setting.exists() and setting.read_text().strip()=="track")
        for r in (self.detect,self.track): box.add(r)
        box.add(Gtk.Label(label="开启自瞄    ·    不可用，未连接云台控制",xalign=0))
        box.add(Gtk.Separator())
        self.auto=Gtk.CheckButton(label="开机自启动（登录桌面后启动所选预览）")
        self.auto.set_active(login.is_file())
        box.add(self.auto)
        self.status=Gtk.Label(label="按 Q 或 Esc 退出预览",xalign=0)
        self.status.set_line_wrap(True)
        box.add(self.status)
        row=Gtk.Box(spacing=12)
        self.options=Gtk.Button(label="保存设置")
        self.options.connect("clicked",self.persist)
        self.action=Gtk.Button(label="启动预览")
        self.action.get_style_context().add_class("suggested-action")
        self.action.connect("clicked",self.toggle)
        for b in (self.options,self.action):row.pack_start(b,True,True,0)
        box.pack_end(row,False,False,0)
        self.win.connect("delete-event",self.close)
        self.win.show_all()
        if "--login" in sys.argv and login.is_file():
            self.toggle()
            self.win.iconify()

    def persist(self,*_):
        try:
            self.mode="track" if self.track.get_active() else "detect"
            save(self.mode,self.auto.get_active())
            self.status.set_text("已保存，下次登录自动启动预览" if self.auto.get_active() else "已保存，自动启动已关闭")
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
                self.proc=subprocess.Popen(["bash","scripts/vision-r1.sh",self.mode],cwd=root,
                                           stdout=out,stderr=subprocess.STDOUT)
        except OSError as e:
            self.status.set_text(str(e))
            return
        self.action.set_label("停止预览")
        for r in (self.detect,self.track):r.set_sensitive(False)
        self.status.set_text("预览进程已启动，等待共享相机画面")
        GLib.timeout_add(400,self.watch)

    def watch(self):
        code=self.proc.poll()
        if code is None:return True
        self.proc=None
        self.action.set_label("启动预览")
        for r in (self.detect,self.track):r.set_sensitive(True)
        self.status.set_text("预览已停止" if code in (0,-15) else "启动失败，请查看 build/vision-view.log")
        self.win.present()
        return False

    def close(self,*_):
        if self.proc:self.proc.terminate()
        return False

sys.exit(Launcher().run([sys.argv[0]]))
