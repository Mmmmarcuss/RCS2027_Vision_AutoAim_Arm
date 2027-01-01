"""Grouped hand-eye calibration. Orientations are measured about a fixed pivot."""
from pathlib import Path
import sys
import csv

import cv2 as cv
import numpy as np
import yaml

ROOT = Path("assets/img_with_q/handeye")
CFG = yaml.safe_load(Path("configs/hero.yaml").read_text())
K = np.array(CFG["camera_matrix"], float).reshape(3, 3)
D = np.array(CFG["distort_coeffs"], float)
A = np.array(CFG["R_gimbal2imubody"], float).reshape(3, 3)
SIZE = CFG["pattern_cols"], CFG["pattern_rows"]
GRID = np.zeros((np.prod(SIZE), 3))
GRID[:, :2] = np.indices(SIZE[::-1])[::-1].reshape(2, -1).T * CFG["center_distance_mm"] / 1000
GRID -= GRID.mean(0)
ZERO = np.zeros(3)
cv.setNumThreads(3)


def rot(v):
    return cv.Rodrigues(v)[0]


def transform(r, t):
    return np.r_[rot(r).ravel(), np.asarray(t).ravel()]


def read_group(folder):
    paths = sorted(folder.glob("*.jpg"), key=lambda p: int(p.stem))
    if len(paths) < 6:
        raise ValueError(f"{folder.name} 只有 {len(paths)} 张，至少需要 6 张")
    poses, points = [], []
    for path in paths:
        q = np.loadtxt(path.with_suffix(".txt"))
        if q.shape != (4,) or not abs(np.linalg.norm(q)-1) < 1e-3:
            raise ValueError(f"四元数异常 {path}")
        w, x, y, z = q / np.linalg.norm(q)
        cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        poses.append(A.T @ (np.eye(3) + 2*(w*cross + cross@cross)) @ A)
        im = cv.imread(str(path))
        if im is None or im.shape[:2] != (1080, 1440):
            raise ValueError(f"图像尺寸异常 {path}")
        ok, pts = cv.findChessboardCornersSB(im, SIZE)
        if not ok:
            raise ValueError(f"未识别全部角点 {path}")
        pts = pts.reshape(-1, 2)
        # Keep the same physical origin within a group if detection flips 180 degrees.
        if points and (pts[-1]-pts[0]) @ (points[0][-1]-points[0][0]) < 0:
            pts = pts[::-1]
        points.append(pts)
    g = np.array(poses)
    if np.linalg.svd((g-g.mean(0)).reshape(-1, 3), compute_uv=False)[-1] < 0.01:
        raise ValueError(f"{folder.name} 转动不足，请增加不同方向的俯仰和偏航")
    return g, np.array(points, float)


def seed(group, camera):
    g, uv = group[:2]
    ok, r, t = cv.solvePnP(GRID, uv[0], K, D)
    if not ok or t[2, 0] <= 0:
        raise ValueError("无法初始化棋盘位姿")
    c = rot(camera[:3])
    return transform(g[0] @ c @ rot(r), g[0] @ (c @ t.ravel() + camera[3:]))


def error(group, camera, board):
    g, uv = group[:2]
    if len(board) == 7:
        # Local linear yaw drift per training segment. Validation has no correction.
        a = group[2] * board[6]
        m = np.zeros_like(g)
        m[:,0,0] = m[:,1,1] = np.cos(a)
        m[:,0,1] = -np.sin(a)
        m[:,1,0] = np.sin(a)
        m[:,2,2] = 1
        g = m @ g
    world = GRID @ rot(board[:3]).T + board[3:6]
    xyz = (world @ g - camera[3:]) @ rot(camera[:3])
    if xyz[..., 2].min() <= 0:
        raise ValueError("棋盘位于相机后方，请检查姿态方向和初始外参")
    image = cv.projectPoints(xyz.reshape(-1, 3), ZERO, ZERO, K, D)[0]
    return image.reshape(uv.shape) - uv


def rms(e):
    return float(np.sqrt(np.mean(np.sum(e**2, axis=-1))))


def fit(groups, camera, fixed=False):
    # Levenberg-Marquardt on shared camera and one nuisance pose per group.
    width = 6 if fixed else 7
    start = 6 if fixed else 0
    p = np.zeros(6 + width*len(groups))
    p[:6] = camera
    blocks = [slice(i,i+width) for i in range(6,p.size,width)]
    for group, block in zip(groups, blocks):
        p[block][:6] = seed(group, camera)
    damping = 1e-3
    for _ in range(75):
        h = np.zeros((p.size, p.size))
        b = np.zeros(p.size)
        cost = 0
        for i, group in zip(blocks, groups):
            e = error(group, p[:6], p[i]).ravel()
            cost += e @ e
            idx = np.r_[0:6, i.start:i.stop][start:]
            j = np.empty((len(e), len(idx)))
            for k, index in enumerate(idx):
                trial = p.copy()
                trial.flat[index] += 1e-6
                j[:, k] = (error(group, trial[:6], trial[i]).ravel()-e)/1e-6
            h[np.ix_(idx, idx)] += j.T @ j
            b[idx] += j.T @ e
        h = h[start:, start:]
        if np.linalg.matrix_rank(h) < len(h):
            raise ValueError("外参约束不足，请补充双轴转动样本")
        for _ in range(12):
            step = np.linalg.solve(h + damping*np.diag(h.diagonal()), b[start:])
            trial = p.copy()
            trial.ravel()[start:] -= step
            try:
                new = sum(np.sum(error(g, trial[:6], trial[i])**2)
                          for i, g in zip(blocks, groups))
            except ValueError:
                new = np.inf
            if new <= cost:
                p = trial
                damping = max(damping/3, 1e-12)
                break
            damping *= 10
        if np.linalg.norm(step) < 1e-8 or abs(cost-new) < 1e-9*max(1, cost):
            break
        if new > cost:
            raise ValueError("优化未收敛，检查组内是否移动过标定板")
    else:
        raise ValueError("达到迭代上限，检查组内姿态一致性")
    return [p[:6]] + [p[i] for i in blocks]



def load_groups():
    split_file = ROOT / "splits.yaml"
    splits = yaml.safe_load(split_file.read_text()) if split_file.exists() else {}
    folders = sorted((int(d.name[6:]), d) for d in ROOT.glob("group_*")
                     if d.is_dir() and d.name[6:].isdigit())
    groups = {}
    for n, d in folders:
        paths = sorted(d.glob("*.jpg"), key=lambda f:int(f.stem))
        if len(paths) < 6:
            if paths:
                print(f"{d.name} 仅有 {len(paths)} 张，保留但不参与求解")
            continue
        print(f"读取 {d.name} 共 {len(paths)} 张", flush=True)
        g, u = read_group(d)
        t = np.array([p.stat().st_mtime for p in paths])
        cuts = [i for i,p in enumerate(paths) if int(p.stem) in splits.get(n, [])]
        meta = d/"frames.csv"
        if meta.exists():
            with meta.open() as f:
                rows = {r["id"]: r for r in csv.DictReader(f)}
            if any(p.stem not in rows for p in paths):
                raise ValueError(f"{d.name} 图像与时钟记录不匹配")
            stamps = [int(rows[p.stem]["stamp_ms"]) for p in paths]
            dt = [(b-a) % 2**32 for a,b in zip(stamps, stamps[1:])]
            cuts.extend(i for i,x in enumerate(dt,1) if x >= 2**31)
            t = np.cumsum([0]+dt)*0.001
            checks = [float(r["return_delta_deg"]) for r in rows.values() if r["return_delta_deg"]]
            if checks:
                print("末次回位偏航差 %+.3f°" % checks[-1])
            else:
                print("无回位样本")
        bounds = sorted(set([0,len(paths)] + cuts))
        for a,b in zip(bounds,bounds[1:]):
            name = d.name if len(bounds)==2 else f"{d.name}/{paths[a].stem}-{paths[b-1].stem}"
            if b-a < 6:
                print(f"{name} 样本不足，不参与求解")
                continue
            groups[name] = (g[a:b],u[a:b],t[a:b]-t[a])
    return groups


def solve(groups):
    train = dict(groups)
    hold = train.pop("group_05", None)
    if hold is None or not train:
        raise ValueError("需要完整的第 5 组独立验证数据和至少一组训练数据")
    init = transform(np.array(CFG["R_camera2gimbal"], float).reshape(3,3),
                     CFG["t_camera2gimbal"])
    camera, *boards = fit(list(train.values()), init)
    errors, diagnostics = [], []
    for (name, group), board in zip(train.items(), boards):
        e = error(group, camera, board)
        errors.append(e)
        diagnostics.append(dict(group=name, count=len(e), rms_px=rms(e),
                                yaw_correction_deg_s=float(np.degrees(board[6])),
                                frame_rms_px=[rms(v) for v in e]))
    ref = tuple(v[::2] for v in hold[:2])
    test = tuple(v[1::2] for v in hold[:2])
    board = fit([ref], camera, fixed=True)[1]
    val = error(test,camera,board)
    return dict(R_camera2gimbal=rot(camera[:3]).ravel().tolist(),
                t_camera2gimbal=camera[3:].tolist(), R_gimbal2imubody=A.ravel().tolist(),
                groups=diagnostics,train_rms_px=rms(np.concatenate(errors)),
                validation_group=5, validation_rms_px=rms(val),
                validation_frame_rms_px=[rms(v) for v in val])


if __name__ == "__main__":
    try:
        results = solve(load_groups())
        out = ROOT / "candidate.yaml"
        out.with_suffix(".tmp").write_text(yaml.safe_dump(results,sort_keys=False))
        out.with_suffix(".tmp").replace(out)
        for g in results["groups"]:
            print("{group}  {count} 张   {rms_px:.3f} px   偏航补偿 {yaw_correction_deg_s:+.4f}°/s".format(**g))
        print("联合 RMS %.3f px   第五组独立验证 RMS %.3f px" %
              (results["train_rms_px"],results["validation_rms_px"]))
        print("结果保存在",out,"，未修改 hero.yaml")
    except (ValueError,OSError,cv.error,np.linalg.LinAlgError) as exc:
        sys.exit(str(exc))
