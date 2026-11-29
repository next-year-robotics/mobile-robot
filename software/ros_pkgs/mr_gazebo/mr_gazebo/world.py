"""Gazebo 집 월드 생성기.

할머니 방(침대 · 출발 자리), 서재(책상 · 마커 5), 주방(탁자 · 마커 7)으로 된 7.0 × 5.0 m 집을 SDF로 쓴다.
벽은 0.9 m로 낮게 잘라 위에서 내려다보는 카메라가 방 안을 볼 수 있게 했다(라이다 높이 0.25 m에는 충분하다).

좌표는 world = map 프레임이다. 장소 마커는 부스와 같은 ArUco 4X4_50, 검은 변 8 cm이고,
작업대 높이 마커(10번)는 탁자 위에 눕혀 둔다(config/arm.yaml workspace.table_marker).
마커는 텍스처가 아니라 검은 칸 상자로 만든다. 면마다 텍스처 방향이 달라 거울상이 되는 일을 피한다.

    python3 -m mr_gazebo.world ~/.cache/mr_gazebo     # house.sdf와 텍스처를 쓴다
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw

WORLD = 'house'
WALL_H = 0.9
WALL_T = 0.10
TABLE_TOP = 0.47           # 팔 받침(바닥에서 0.464 m) 높이에 맞춘 낮은 탁자
MARKER = 0.08              # 검은 변 [m]
APRON_IN = 0.09            # 탁자 윗판 앞 모서리에서 마커가 붙은 앞판까지 들어간 거리

# 할머니 앞, 할머니를 보는 쪽. 할머니 정강이에서 0.73 m: 충돌 감시 정지 구역(차체 앞 0.25~0.55 m) 밖이라 Nav2로 돌아올 수 있다
HOME = (2.15, 3.60, math.pi)
PLACES = {
    'desk': {'label': '책상', 'marker_id': 5, 'stop': (5.70, 3.97, math.pi / 2)},
    'kitchen': {'label': '주방 탁자', 'marker_id': 7, 'stop': (5.70, 1.03, -math.pi / 2)},
}
# 이름, 모양, 크기(구: r, 원기둥: (r, h), 상자: (x, y, z)), RGB, 위치(x, y), yaw, 질량
OBJECTS = [
    ('약통', 'pill', 'cyl', (0.022, 0.07), (0.94, 0.94, 0.92), (5.70, 4.40), 0.0, 0.06),
    ('리모컨', 'remote', 'box', (0.13, 0.04, 0.02), (0.12, 0.12, 0.14), (5.57, 4.37), math.radians(70), 0.10),
    ('안경집', 'glasses', 'box', (0.14, 0.055, 0.04), (0.55, 0.27, 0.16), (5.84, 4.40), math.radians(100), 0.08),
    ('귤', 'tangerine', 'sphere', 0.028, (0.98, 0.55, 0.12), (5.62, 0.60), 0.0, 0.08),
    ('물병', 'bottle', 'cyl', (0.033, 0.18), (0.55, 0.78, 0.95), (5.80, 0.62), 0.0, 0.15),
]
GRANDMA_HAND = (1.25, 3.60, 0.62)             # 건넨 물건을 두는 곳(할머니 무릎 앞)


# ------------------------------------------------------------------ SDF 조각
def _f(v) -> str:
    return ' '.join(f'{x:.4f}'.rstrip('0').rstrip('.') if isinstance(x, float) else str(x) for x in v)


def mat(rgb, rough=0.85, tex: str | None = None, emissive=None) -> str:
    r, g, b = rgb
    pbr = f'<pbr><metal><roughness>{rough}</roughness><metalness>0</metalness>' + \
          (f'<albedo_map>{tex}</albedo_map>' if tex else '') + '</metal></pbr>'
    em = f'<emissive>{_f(emissive)} 1</emissive>' if emissive else ''
    if tex:
        r = g = b = 1.0
    return (f'<material><ambient>{r * .9:.3f} {g * .9:.3f} {b * .9:.3f} 1</ambient><diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>'
            f'<specular>0.08 0.08 0.08 1</specular>{em}{pbr}</material>')


def geom(shape: str, size) -> str:
    if shape == 'box':
        return f'<geometry><box><size>{_f(size)}</size></box></geometry>'
    if shape == 'cyl':
        return f'<geometry><cylinder><radius>{size[0]}</radius><length>{size[1]}</length></cylinder></geometry>'
    if shape == 'sphere':
        return f'<geometry><sphere><radius>{size}</radius></sphere></geometry>'
    raise ValueError(shape)


def visual(name, shape, size, rgb, pose=(0, 0, 0, 0, 0, 0), **kw) -> str:
    return f'<visual name="{name}"><pose>{_f(pose)}</pose>{geom(shape, size)}{mat(rgb, **kw)}</visual>'


def collision(name, shape, size, pose=(0, 0, 0, 0, 0, 0), mu=0.8) -> str:
    return (f'<collision name="{name}"><pose>{_f(pose)}</pose>{geom(shape, size)}'
            f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>')


def static_model(name, pose, parts: list[str]) -> str:
    return f'<model name="{name}"><static>true</static><pose>{_f(pose)}</pose><link name="link">{"".join(parts)}</link></model>'


def block(name, x0, x1, y0, y1, z0, z1, rgb, collide=True, **kw) -> str:
    """축에 나란한 상자 하나짜리 정적 모델(벽·가구)."""
    size = (x1 - x0, y1 - y0, z1 - z0)
    pose = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, 0, 0, 0)
    parts = [visual('v', 'box', size, rgb, **kw)]
    if collide:
        parts.append(collision('c', 'box', size))
    return static_model(name, pose, parts)


def boxes(name, items, collide=True) -> str:
    """여러 상자를 한 정적 모델로. items: (x0, x1, y0, y1, z0, z1, rgb, kw)."""
    parts = []
    for i, (x0, x1, y0, y1, z0, z1, rgb, kw) in enumerate(items):
        size = (x1 - x0, y1 - y0, z1 - z0)
        p = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, 0, 0, 0)
        vis_kw = {k: v for k, v in kw.items() if not k.startswith('_')}
        parts.append(visual(f'v{i}', 'box', size, rgb, pose=p, **vis_kw))
        if collide and kw.get('_collide', True):
            parts.append(collision(f'c{i}', 'box', size, pose=p))
    return static_model(name, (0, 0, 0, 0, 0, 0), parts)


# ------------------------------------------------------------------ ArUco (검은 칸 상자)
def aruco_bits(mid: int) -> np.ndarray:
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    img = cv2.aruco.drawMarker(d, mid, 6) if hasattr(cv2.aruco, 'drawMarker') else cv2.aruco.generateImageMarker(d, mid, 6)
    return img < 128                       # True = 검은 칸, [행(위→아래), 열(왼→오)]


def marker_model(name: str, mid: int, centre, normal: str) -> str:
    """normal: '+y' '-y' (세운 판, 위쪽이 +z) 또는 '+z'(눕힌 판, 위쪽이 +y)."""
    c = MARKER / 6
    plate = c * 8
    bits = aruco_bits(mid)
    parts = []
    # 판 좌표: u = 보는 사람의 오른쪽, v = 위, w = 판 바깥(보는 사람 쪽)
    if normal == '-y':
        U, V, W = (1, 0, 0), (0, 0, 1), (0, -1, 0)
    elif normal == '+y':
        U, V, W = (-1, 0, 0), (0, 0, 1), (0, 1, 0)
    elif normal == '+z':
        U, V, W = (1, 0, 0), (0, 1, 0), (0, 0, 1)
    else:
        raise ValueError(normal)
    R = np.array([U, V, W], float).T        # 열 = 판 축의 월드 방향

    def put(nm, u, v, w, su, sv, sw, rgb, emissive=None):
        p = R @ np.array([u, v, w])
        s = np.abs(R @ np.array([su, sv, sw]))
        parts.append(visual(nm, 'box', tuple(s), rgb, pose=(*p, 0, 0, 0), rough=1.0, emissive=emissive))

    put('white', 0, 0, 0.0015, plate, plate, 0.003, (0.97, 0.97, 0.95), emissive=(0.25, 0.25, 0.24))
    k = 0
    for r in range(6):
        cstart = None
        for col in range(7):
            black = col < 6 and bits[r, col]
            if black and cstart is None:
                cstart = col
            if not black and cstart is not None:
                n = col - cstart
                u = (cstart + n / 2) * c - 3 * c
                v = 3 * c - (r + 0.5) * c
                put(f'b{k}', u, v, 0.0033, n * c, c, 0.0006, (0.02, 0.02, 0.02))
                k += 1
                cstart = None
    return static_model(name, (*centre, 0, 0, 0), parts)


# ------------------------------------------------------------------ 텍스처
def _wood(path: Path, w_m: float, h_m: float, base=(176, 132, 88), px_per_m=200) -> None:
    W, H = int(w_m * px_per_m), int(h_m * px_per_m)
    rng = np.random.default_rng(7)
    img = Image.new('RGB', (W, H), base)
    d = ImageDraw.Draw(img)
    plank = int(0.14 * px_per_m)
    for i, y in enumerate(range(0, H, plank)):
        tone = rng.integers(-16, 16)
        col = tuple(int(np.clip(c + tone, 0, 255)) for c in base)
        off = rng.integers(0, int(1.2 * px_per_m))
        d.rectangle([0, y, W, y + plank - 2], fill=col)
        for x in range(-off, W, int(1.2 * px_per_m)):
            d.line([x, y, x, y + plank], fill=tuple(c - 40 for c in col), width=2)
        d.line([0, y + plank - 1, W, y + plank - 1], fill=tuple(c - 50 for c in base), width=2)
        for _ in range(6):
            yy = y + rng.integers(2, plank - 2)
            d.line([0, yy, W, yy], fill=tuple(int(np.clip(c - 10 + tone, 0, 255)) for c in base), width=1)
    img.save(path)


def _tile(path: Path, w_m: float, h_m: float, px_per_m=160) -> None:
    W, H = int(w_m * px_per_m), int(h_m * px_per_m)
    img = Image.new('RGB', (W, H), (226, 222, 212))
    d = ImageDraw.Draw(img)
    t = int(0.30 * px_per_m)
    for x in range(0, W, t):
        d.line([x, 0, x, H], fill=(186, 180, 170), width=2)
    for y in range(0, H, t):
        d.line([0, y, W, y], fill=(186, 180, 170), width=2)
    img.save(path)


def _rug(path: Path, w_m: float, h_m: float, base, line, px_per_m=200) -> None:
    W, H = int(w_m * px_per_m), int(h_m * px_per_m)
    img = Image.new('RGB', (W, H), base)
    d = ImageDraw.Draw(img)
    m = int(0.08 * px_per_m)
    d.rectangle([m, m, W - m, H - m], outline=line, width=6)
    d.rectangle([2 * m, 2 * m, W - 2 * m, H - 2 * m], outline=line, width=2)
    img.save(path)


# ------------------------------------------------------------------ 사람(할머니, 원기둥·구로 만든 정적 모델)
def grandma(pose) -> str:
    skin, top, pants, hair = (0.93, 0.78, 0.66), (0.62, 0.55, 0.78), (0.42, 0.42, 0.46), (0.85, 0.85, 0.84)
    seat = 0.47
    p = []
    # 허벅지(앞으로) · 정강이(아래로) · 발
    for s, y in (('l', 0.10), ('r', -0.10)):
        p.append(visual(f'thigh_{s}', 'cyl', (0.065, 0.40), pants, pose=(0.18, y, seat + 0.05, 0, math.pi / 2, 0)))
        p.append(visual(f'shin_{s}', 'cyl', (0.055, 0.44), pants, pose=(0.38, y, seat - 0.19, 0, 0, 0)))
        p.append(visual(f'foot_{s}', 'box', (0.22, 0.09, 0.06), (0.35, 0.3, 0.3), pose=(0.44, y, 0.03, 0, 0, 0)))
        p.append(collision(f'shin_c_{s}', 'cyl', (0.055, 0.44), pose=(0.38, y, seat - 0.19, 0, 0, 0)))
    p.append(visual('hips', 'box', (0.26, 0.36, 0.16), pants, pose=(0.0, 0, seat + 0.06, 0, 0, 0)))
    p.append(visual('torso', 'cyl', (0.17, 0.50), top, pose=(-0.03, 0, seat + 0.38, 0, -0.08, 0)))
    p.append(visual('shoulders', 'box', (0.20, 0.42, 0.12), top, pose=(-0.04, 0, seat + 0.58, 0, 0, 0)))
    p.append(visual('neck', 'cyl', (0.045, 0.08), skin, pose=(-0.03, 0, seat + 0.68, 0, 0, 0)))
    p.append(visual('head', 'sphere', 0.105, skin, pose=(-0.02, 0, seat + 0.80, 0, 0, 0)))
    p.append(visual('hair', 'sphere', 0.108, hair, pose=(-0.05, 0, seat + 0.83, 0, 0, 0)))
    p.append(visual('bun', 'sphere', 0.055, hair, pose=(-0.15, 0, seat + 0.88, 0, 0, 0)))
    # 팔: 위팔은 아래로, 아래팔은 무릎 위로 앞으로
    for s, y in (('l', 0.23), ('r', -0.23)):
        p.append(visual(f'uarm_{s}', 'cyl', (0.045, 0.30), top, pose=(-0.02, y, seat + 0.43, 0, 0.15, 0)))
        p.append(visual(f'farm_{s}', 'cyl', (0.04, 0.28), skin, pose=(0.12, y * 0.8, seat + 0.28, 0, math.pi / 2 - 0.25, 0)))
        p.append(visual(f'hand_{s}', 'sphere', 0.045, skin, pose=(0.25, y * 0.6, seat + 0.24, 0, 0, 0)))
    # 안경
    p.append(visual('eyeglasses', 'box', (0.01, 0.14, 0.03), (0.15, 0.15, 0.15), pose=(0.085, 0, seat + 0.81, 0, 0, 0)))
    return static_model('grandma', pose, p)


def camera_model(name, pose, topic, w, h, hfov, rate) -> str:
    return (f'<model name="{name}"><static>true</static><pose>{_f(pose)}</pose><link name="link">'
            f'<sensor name="cam" type="camera"><camera><horizontal_fov>{hfov}</horizontal_fov>'
            f'<image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>'
            f'<clip><near>0.1</near><far>40</far></clip></camera><always_on>1</always_on>'
            f'<update_rate>{rate}</update_rate><visualize>false</visualize><topic>{topic}</topic></sensor>'
            f'</link></model>')


def object_model(model, shape, size, rgb, xy, yaw, mass) -> str:
    if shape == 'sphere':
        h = 2 * size
        I = (2 / 5 * mass * size ** 2,) * 3
    elif shape == 'cyl':
        r, h = size
        I = (mass * (3 * r * r + h * h) / 12, mass * (3 * r * r + h * h) / 12, mass * r * r / 2)
    else:
        sx, sy, h = size
        I = (mass * (sy * sy + h * h) / 12, mass * (sx * sx + h * h) / 12, mass * (sx * sx + sy * sy) / 12)
    z = TABLE_TOP + h / 2 + 0.001
    extra = ''
    if model == 'pill':       # 뚜껑
        extra = visual('cap', 'cyl', (0.023, 0.018), (0.95, 0.42, 0.18), pose=(0, 0, h / 2 - 0.006, 0, 0, 0))
    if model == 'bottle':
        extra = visual('cap', 'cyl', (0.014, 0.025), (0.15, 0.35, 0.8), pose=(0, 0, h / 2 + 0.012, 0, 0, 0))
    if model == 'tangerine':
        # 완전한 구는 물리 계산 중에 조금씩 굴러 자리를 벗어난다(2026-11-28 19 cm). 귤처럼 납작하게: 시각은 타원체,
        # 충돌은 낮은 원기둥으로 둔다
        h = 0.048
        z = TABLE_TOP + h / 2 + 0.001
        leaf = visual('leaf', 'box', (0.016, 0.008, 0.003), (0.2, 0.55, 0.2), pose=(0.004, 0, h / 2, 0, 0.2, 0))
        return (f'<model name="{model}"><pose>{_f((*xy, z, 0, 0, yaw))}</pose><link name="link">'
                f'<inertial><mass>{mass}</mass><inertia><ixx>2.5e-5</ixx><iyy>2.5e-5</iyy><izz>3.1e-5</izz>'
                f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>'
                f'<visual name="v"><geometry><ellipsoid><radii>0.029 0.029 0.024</radii></ellipsoid></geometry>{mat(rgb, rough=0.5)}</visual>'
                f'{leaf}{collision("c", "cyl", (0.027, h), mu=1.0)}</link></model>')
    if model == 'remote':
        extra = ''.join(visual(f'btn{i}', 'cyl', (0.006, 0.004), (0.8, 0.2, 0.2) if i == 0 else (0.7, 0.7, 0.7),
                               pose=(0.045 - i * 0.022, 0, h / 2, 0, 0, 0)) for i in range(4))
    return (f'<model name="{model}"><pose>{_f((*xy, z, 0, 0, yaw))}</pose><link name="link">'
            f'<inertial><mass>{mass}</mass><inertia><ixx>{I[0]:.2e}</ixx><iyy>{I[1]:.2e}</iyy><izz>{I[2]:.2e}</izz>'
            f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>'
            f'{visual("v", shape, size, rgb, rough=0.5)}{extra}{collision("c", shape, size, mu=1.0)}'
            f'</link></model>')


def table_model(name: str, x0: float, x1: float, front_y: float, depth: float, facing: str, mid: int, wood) -> str:
    """낮은 탁자. facing: '-y'(로봇이 -y 쪽에서 다가옴) 또는 '+y'. 앞판(마커 자리)은 윗판 앞 모서리에서 APRON_IN 들어가 있다."""
    sgn = 1 if facing == '-y' else -1           # 탁자 안쪽 방향
    y_front, y_back = front_y, front_y + sgn * depth
    ya, yb = sorted((y_front, y_back))
    top_t = 0.03
    items = [(x0, x1, ya, yb, TABLE_TOP - top_t, TABLE_TOP, wood, {'rough': 0.6})]
    apron_y = front_y + sgn * APRON_IN
    leg = 0.05
    for lx in (x0 + 0.04, x1 - 0.04 - leg):
        for ly in (apron_y, y_back - sgn * (0.04 + leg)):
            lya, lyb = sorted((ly, ly + sgn * leg))
            items.append((lx, lx + leg, lya, lyb, 0, TABLE_TOP - top_t, wood, {}))
    # 앞판: 마커를 붙이는 판(바닥 0.33 ~ 윗판 아래)
    aya, ayb = sorted((apron_y, apron_y + sgn * 0.02))
    items.append((x0 + 0.04, x1 - 0.04, aya, ayb, 0.33, TABLE_TOP - top_t, wood, {}))
    # 아래 선반
    items.append((x0 + 0.06, x1 - 0.06, ya + 0.12, yb - 0.04, 0.10, 0.12, wood, {}))
    out = boxes(name, items)
    mx = (x0 + x1) / 2
    my = apron_y - sgn * 0.0005
    out += marker_model(f'{name}_marker_{mid}', mid, (mx, my, 0.385), facing)   # 판 윗변 0.438 m: 윗판(0.44 m~)에 가리지 않게
    # 작업대 높이 마커(10번): 윗판 위, 로봇 쪽 왼편
    tx = mx - 0.32 if facing == '-y' else mx + 0.32
    ty = front_y + sgn * 0.10
    out += marker_model(f'{name}_marker_10', 10, (tx, ty, TABLE_TOP), '+z')
    return out


# ------------------------------------------------------------------ 월드
def build(out: Path, rtf: float = 1.0) -> Path:
    """rtf: Gazebo 실시간 비율 목표. 시뮬레이션 시각을 따르는 노드(Nav2 · AMCL · EKF · errand_nav)는 그만큼 빨리 돈다."""
    out = Path(out).expanduser()
    tex = out / 'tex'
    tex.mkdir(parents=True, exist_ok=True)
    _wood(tex / 'floor_bed.png', 3.2, 2.6, base=(184, 142, 96))
    _wood(tex / 'floor_study.png', 3.8, 2.6, base=(168, 124, 82))
    _tile(tex / 'floor_kitchen.png', 3.8, 2.4)
    _tile(tex / 'floor_hall.png', 3.2, 2.4)
    _rug(tex / 'rug_bed.png', 1.4, 1.0, (196, 168, 150), (150, 110, 96))
    _rug(tex / 'rug_study.png', 1.6, 1.1, (120, 140, 150), (80, 96, 106))
    T = lambda n: f'file://{tex / n}'

    wall = (0.93, 0.91, 0.87)
    wall_in = (0.89, 0.87, 0.83)
    wood = (0.62, 0.45, 0.30)
    wood_dark = (0.40, 0.28, 0.20)
    W, H, h, t = 7.0, 5.0, WALL_H, WALL_T
    m = []
    # 바닥(방마다 다른 재질)
    m.append(block('floor_bed', 0, 3.2, 2.4, 5.0, -0.02, 0.0, wall, tex=T('floor_bed.png'), rough=0.7))
    m.append(block('floor_study', 3.2, 7.0, 2.4, 5.0, -0.02, 0.0, wall, tex=T('floor_study.png'), rough=0.7))
    m.append(block('floor_kitchen', 3.2, 7.0, 0, 2.4, -0.02, 0.0, wall, tex=T('floor_kitchen.png'), rough=0.5))
    m.append(block('floor_hall', 0, 3.2, 0, 2.4, -0.02, 0.0, wall, tex=T('floor_hall.png'), rough=0.5))
    m.append(block('ground', -6, 13, -6, 11, -0.06, -0.02, (0.55, 0.60, 0.50), collide=True))
    # 바깥벽
    m.append(block('wall_s', -t / 2, W + t / 2, -t / 2, t / 2, 0, h, wall))
    m.append(block('wall_n', -t / 2, W + t / 2, H - t / 2, H + t / 2, 0, h, wall))
    m.append(block('wall_w', -t / 2, t / 2, 0, H, 0, h, wall))
    m.append(block('wall_e', W - t / 2, W + t / 2, 0, H, 0, h, wall))
    # 안벽: 방 ↔ 서재(문 y 3.25~4.25), 서재 ↔ 주방(문 x 4.6~5.6), 현관·욕실은 닫힘
    m.append(block('wall_bs_1', 3.2 - t / 2, 3.2 + t / 2, 2.4, 3.25, 0, h, wall_in))
    m.append(block('wall_bs_2', 3.2 - t / 2, 3.2 + t / 2, 4.25, 5.0, 0, h, wall_in))
    m.append(block('wall_hk', 3.2 - t / 2, 3.2 + t / 2, 0, 2.4, 0, h, wall_in))
    m.append(block('wall_mid_1', 0, 4.6, 2.4 - t / 2, 2.4 + t / 2, 0, h, wall_in))
    m.append(block('wall_mid_2', 5.6, 7.0, 2.4 - t / 2, 2.4 + t / 2, 0, h, wall_in))
    # ---- 할머니 방
    m.append(boxes('bed', [
        (0.10, 1.05, 2.90, 4.90, 0.0, 0.30, wood, {}),
        (0.12, 1.03, 2.92, 4.88, 0.30, 0.45, (0.96, 0.95, 0.92), {'rough': 1.0}),
        (0.14, 1.01, 3.30, 4.86, 0.45, 0.47, (0.80, 0.74, 0.86), {'rough': 1.0, '_collide': False}),
        (0.25, 0.90, 4.50, 4.85, 0.45, 0.55, (0.98, 0.98, 0.98), {'rough': 1.0, '_collide': False}),
        (0.10, 1.05, 4.88, 4.95, 0.0, 0.85, wood_dark, {}),
    ]))
    m.append(boxes('nightstand', [(0.10, 0.50, 2.45, 2.85, 0, 0.50, wood, {}),
                                  (0.22, 0.38, 2.57, 2.73, 0.50, 0.53, (0.9, 0.85, 0.7), {'_collide': False})]))
    m.append(boxes('wardrobe', [(2.05, 3.10, 4.40, 4.95, 0, 1.20, (0.83, 0.79, 0.72), {}),
                                (2.57, 2.58, 4.39, 4.40, 0.1, 1.15, wood_dark, {'_collide': False})]))
    m.append(block('rug_bed', 1.25, 2.65, 3.0, 4.0, 0.0, 0.004, wall, collide=False, tex=T('rug_bed.png'), rough=1.0))
    m.append(grandma((0.98, 3.60, 0.0, 0, 0, 0)))
    # 창(바깥벽에 붙인 판)
    m.append(block('window_bed', 1.2, 2.2, 4.94, 4.955, 0.45, 0.88, (0.70, 0.84, 0.95), collide=False, rough=0.2))
    # ---- 서재
    m.append(table_model('desk', 5.20, 6.20, 4.30, 0.65, '-y', PLACES['desk']['marker_id'], wood))
    m.append(boxes('bookshelf', [(6.55, 6.95, 2.80, 4.20, 0, 1.20, (0.80, 0.76, 0.70), {})] +
                   [(6.56, 6.60, 2.85 + i * 0.27, 3.05 + i * 0.27, 0.15 + (i % 3) * 0.35, 0.40 + (i % 3) * 0.35,
                     [(0.7, 0.3, 0.25), (0.25, 0.4, 0.6), (0.3, 0.55, 0.35)][i % 3], {'_collide': False}) for i in range(5)]))
    m.append(boxes('armchair', [(3.55, 4.25, 4.25, 4.90, 0, 0.42, (0.48, 0.58, 0.52), {}),
                                (3.55, 4.25, 4.75, 4.90, 0.42, 0.80, (0.44, 0.54, 0.48), {}),
                                (3.55, 3.68, 4.25, 4.90, 0.42, 0.60, (0.44, 0.54, 0.48), {}),
                                (4.12, 4.25, 4.25, 4.90, 0.42, 0.60, (0.44, 0.54, 0.48), {})]))
    # 커피 테이블은 서재 왼쪽 아래 구석. 가운데(문 ↔ 책상 ↔ 주방 문 길)를 비운다
    m.append(boxes('coffee_table', [(3.32, 3.92, 2.52, 2.88, 0.36, 0.40, wood, {}),
                                    (3.36, 3.42, 2.56, 2.84, 0, 0.36, wood_dark, {}),
                                    (3.82, 3.88, 2.56, 2.84, 0, 0.36, wood_dark, {})]))
    m.append(block('rug_study', 3.9, 5.5, 2.6, 3.7, 0.0, 0.004, wall, collide=False, tex=T('rug_study.png'), rough=1.0))
    m.append(boxes('plant', [(6.60, 6.85, 4.55, 4.85, 0, 0.30, (0.75, 0.45, 0.32), {}),
                             (6.62, 6.83, 4.57, 4.83, 0.30, 0.75, (0.30, 0.55, 0.32), {'_collide': False})]))
    # ---- 주방
    m.append(table_model('kitchen_table', 5.20, 6.20, 0.70, 0.65, '+y', PLACES['kitchen']['marker_id'], wood))
    m.append(boxes('counter', [(3.27, 3.87, 0.05, 2.30, 0, 0.85, (0.92, 0.92, 0.90), {}),
                               (3.25, 3.89, 0.05, 2.32, 0.85, 0.88, (0.35, 0.35, 0.37), {'_collide': False}),
                               (3.40, 3.75, 0.80, 1.30, 0.86, 0.89, (0.70, 0.72, 0.75), {'_collide': False})]))
    m.append(boxes('fridge', [(6.30, 6.95, 1.60, 2.33, 0, 1.25, (0.86, 0.88, 0.90), {}),
                              (6.29, 6.30, 1.70, 1.74, 0.6, 1.1, (0.5, 0.5, 0.5), {'_collide': False})]))
    # ---- 현관·욕실(닫힌 곳)
    m.append(boxes('hall_stuff', [(0.10, 1.00, 0.10, 0.45, 0, 0.9, (0.80, 0.80, 0.78), {}),
                                  (2.20, 3.10, 0.10, 1.20, 0, 0.5, (0.95, 0.95, 0.97), {})]))
    # 물건
    for _label, model, shape, size, rgb, xy, yaw, mass in OBJECTS:
        m.append(object_model(model, shape, size, rgb, xy, yaw, mass))
    # 내려다보는 카메라(발표 화면)
    p = math.atan2(6.4, 5.4)
    m.append(camera_model('overview_cam', (3.5, -2.9, 6.4, 0, p, math.pi / 2), 'overview_camera/image', 1280, 720, 1.0, 12))

    sdf = f'''<?xml version="1.0"?>
<sdf version="1.9">
<world name="{WORLD}">
  <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>{rtf}</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
  <scene><ambient>0.55 0.55 0.55 1</ambient><background>0.80 0.86 0.92 1</background><shadows>true</shadows><grid>false</grid></scene>
  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>2 -3 10 0 0 0</pose>
    <diffuse>0.85 0.83 0.78 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.35 0.45 -0.82</direction></light>
  <light type="point" name="lamp_bed"><pose>1.6 3.7 2.2 0 0 0</pose><diffuse>0.5 0.47 0.42 1</diffuse><cast_shadows>false</cast_shadows>
    <attenuation><range>6</range><constant>0.6</constant><linear>0.08</linear><quadratic>0.02</quadratic></attenuation></light>
  <light type="point" name="lamp_study"><pose>5.1 3.7 2.2 0 0 0</pose><diffuse>0.5 0.48 0.44 1</diffuse><cast_shadows>false</cast_shadows>
    <attenuation><range>6</range><constant>0.6</constant><linear>0.08</linear><quadratic>0.02</quadratic></attenuation></light>
  <light type="point" name="lamp_kitchen"><pose>5.1 1.2 2.2 0 0 0</pose><diffuse>0.5 0.5 0.5 1</diffuse><cast_shadows>false</cast_shadows>
    <attenuation><range>6</range><constant>0.6</constant><linear>0.08</linear><quadratic>0.02</quadratic></attenuation></light>
  {chr(10).join(x for x in m if x)}
</world>
</sdf>
'''
    path = out / f'{WORLD}.sdf'
    path.write_text(sdf, encoding='utf-8')
    return path


def object_home(model: str) -> tuple[float, float, float, float]:
    """물건의 처음 자리(x, y, z, yaw)."""
    for _l, mdl, shape, size, _rgb, xy, yaw, _m in OBJECTS:
        if mdl == model:
            h = 0.048 if mdl == 'tangerine' else 2 * size if shape == 'sphere' else (size[1] if shape == 'cyl' else size[2])
            return (xy[0], xy[1], TABLE_TOP + h / 2 + 0.001, yaw)
    raise KeyError(model)


if __name__ == '__main__':
    print(build(Path(sys.argv[1] if len(sys.argv) > 1 else '~/.cache/mr_gazebo')))
