"""Run in project root after sourcing build/r1-env.sh. No physical devices."""
import os, pty, tempfile, time, subprocess, socket, struct
from pathlib import Path

def packet(i):
    data=struct.pack("<2sBBHHIffffBBBB",b"\xa5\x5a",1,1,i,24,i*10,2,1,0,0,0,0,1,0)
    crc=65535
    for b in data:
        crc ^= b
        for _ in range(8):
            crc=(crc>>1) ^ (0xa001 if crc&1 else 0)
    return data+struct.pack("<H",crc)

with tempfile.TemporaryDirectory(dir="/dev/shm") as folder:
    root=Path(folder)
    os.environ.update(RM27_FEED_DIR=folder,RM27_SIM_CAMERA="1")
    port=root/"serial"
    def attach():
        master,slave=pty.openpty()
        port.unlink(missing_ok=True)
        port.symlink_to(os.ttyname(slave))
        return master,slave
    m,s=attach()
    cfg=root/"config"
    cfg.write_text(f"com_port: {port}\n")
    server=subprocess.Popen(["build/desktop_feed",cfg])
    children=[]
    viewers=[]
    def probe(*args):
        children.append(subprocess.Popen(["build/feed_probe",*args],stdout=subprocess.PIPE,text=True))
    def viewer():
        sock=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        sock.settimeout(2)
        sock.connect(str(root/"bus"))
        sock.sendall(b"I")
        assert sock.recv(1)==b"1"
        return sock
    try:
        for _ in range(100):
            if (root/"bus").exists():break
            time.sleep(.05)
        viewers=[viewer(),viewer()]
        probe()
        probe()
        probe("slow")
        time.sleep(.18)
        for i in range(1,210):
            if i==38:
                viewers.pop().close()
                viewers.append(viewer())
            if i==65:
                os.close(m)
                os.close(s)
                time.sleep(.15)
                m,s=attach()
                time.sleep(.6)
            data=packet(i)
            os.write(m,data)
            for sock in viewers:
                got=b""
                while len(got)<len(data):
                    chunk=sock.recv(1024)
                    assert chunk
                    got+=chunk
                assert got==data
            time.sleep(.01)
        rows=[]
        for child in children:
            out,_=child.communicate(timeout=12)
            assert child.returncode==0
            rows.append({int(line.split()[0]):line.split()[1:] for line in out.splitlines()})
        common=set(rows[0]).intersection(*rows[1:])
        assert len(common)>15
        diff=[(k,[r[k] for r in rows]) for k in sorted(common) if not rows[0][k]==rows[1][k]==rows[2][k]]
        assert not diff,diff[:5]
        for log in rows[:2]:
            assert any(v[1]=='0' and v[3]=='1' for v in log.values())
            assert any(int(v[1])>0 and v[3]=='1' for v in log.values())
            assert any(int(v[1])>0 and v[3]=='0' for v in log.values())
        print("PASS: 209 packets per viewer, reopen, reconnect, matching camera/pose frames:",len(common))
        for v in viewers:v.close()
        assert server.wait(timeout=11)==0 and not (root/"frames").exists()
        print("PASS: idle shutdown")
    finally:
        for child in children+[server]:
            if child.poll() is None:child.terminate()
        os.close(m)
        os.close(s)
