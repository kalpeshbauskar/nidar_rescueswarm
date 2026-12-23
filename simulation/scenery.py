"""Random ground pictures and clutter, shared by the mission world and the training photo tool."""
import cv2
import numpy as np

BASE = {"grass": (52, 105, 78), "mud": (62, 88, 118), "sand": (140, 178, 200), "concrete": (150, 152, 150),
        "water": (120, 88, 50), "brown_water": (70, 105, 130), "sim_blue": (128, 77, 26)}


def _noise(rng, n, octaves):
    out = np.zeros((n, n), np.float32)
    for o, amp in octaves:
        out += amp * cv2.resize(rng.random((o, o), np.float32) - 0.5, (n, n), interpolation=cv2.INTER_CUBIC)
    return out


def ground_texture(path, rng, kind=None, n=4096):
    kind = kind or str(rng.choice(list(BASE)))
    img = np.empty((n, n, 3), np.float32)
    img[:] = np.array(BASE[kind], np.float32) * rng.uniform(0.7, 1.3)
    if kind != "sim_blue":                       # plain blue, like the old mission world
        img += (_noise(rng, n, [(6, 1.2), (40, .8), (300, .6), (2048, .9)]) * rng.uniform(15, 45))[..., None]
        patch = _noise(rng, n, [(9, 1), (60, .5)]) > rng.uniform(0.15, 0.45)
        img[patch] = img[patch] * 0.6 + np.array(BASE[str(rng.choice(list(BASE)))], np.float32) * 0.4
        for _ in range(int(rng.integers(0, 6))):  # paths and field edges
            p = [int(v) for v in rng.integers(0, n, 4)]
            cv2.line(img, (p[0], p[1]), (p[2], p[3]),
                     [float(c) for c in np.array(BASE["sand"]) * rng.uniform(.6, 1)], int(rng.integers(10, 90)))
    cv2.imwrite(str(path), np.clip(img, 0, 255).astype(np.uint8))
    return kind


def ground_plane(name, tex, x, y, sx, sy, yaw=0.0, z=0.0):
    return (f'<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 {yaw}</pose><link name="l"><visual name="v">'
            f'<geometry><plane><normal>0 0 1</normal><size>{sx} {sy}</size></plane></geometry>'
            f'<material><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular><pbr><metal><albedo_map>{tex}</albedo_map>'
            f'<roughness>1</roughness><metalness>0</metalness></metal></pbr></material></visual></link></model>')


def clutter(name, rng, x, y):
    """One random box, barrel or ball with no collision: teaches 'this is NOT a person'."""
    s = rng.uniform(.1, 1.0, 3) if rng.random() < .7 else rng.uniform(1.0, 4.0, 3)
    c = rng.uniform(.05, .95, 3) if rng.random() < .5 else np.full(3, rng.uniform(.1, .9))
    r = rng.random()
    shape = (f"<box><size>{s[0]} {s[1]} {s[2]}</size></box>" if r < .5 else
             f"<cylinder><radius>{s[0]/2}</radius><length>{s[2]}</length></cylinder>" if r < .8 else
             f"<sphere><radius>{s[0]/2}</radius></sphere>")
    return (f'<model name="{name}"><static>true</static><pose>{x} {y} {s[2]/2 if s[2] < 2 else .3} 0 '
            f'{0 if rng.random() < .6 else 1.57} {rng.uniform(0, 3.1)}</pose><link name="l"><visual name="v"><geometry>{shape}</geometry>'
            f'<material><ambient>{c[0]} {c[1]} {c[2]} 1</ambient><diffuse>{c[0]} {c[1]} {c[2]} 1</diffuse></material></visual></link></model>')
