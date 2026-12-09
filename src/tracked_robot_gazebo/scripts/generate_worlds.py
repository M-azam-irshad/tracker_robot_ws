#!/usr/bin/env python3
"""Regenerates worlds/*.sdf (deterministic, seeded).   usage: python3 generate_worlds.py
World name is 'sar_world' in every file so the bridge topic names are identical.

Frame: robot spawns at (0,0) facing +X. Gas-source positions below MUST match
config/sensors.yaml (gas_simulator plume_x / plume_y)."""
import math
import os
import random

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds')
WORLD = 'sar_world'


def f(v):
    return f'{v:.4f}'


def pose(x=0, y=0, z=0, r=0, p=0, yw=0):
    return f'<pose>{f(x)} {f(y)} {f(z)} {f(r)} {f(p)} {f(yw)}</pose>'


def rgba(c, a=1.0):
    return f'{c[0]} {c[1]} {c[2]} {a}'


def mat(c, a=1.0):
    return f'<material><ambient>{rgba(c, a)}</ambient><diffuse>{rgba(c, a)}</diffuse></material>'


FRICTION = '<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>'


def box(name, x, y, z, sx, sy, sz, r=0, p=0, yw=0, color=(0.5, 0.5, 0.5), mass=None):
    g = f'<box><size>{f(sx)} {f(sy)} {f(sz)}</size></box>'
    inertial = ''
    if mass is not None:
        ixx = mass * (sy**2 + sz**2) / 12
        iyy = mass * (sx**2 + sz**2) / 12
        izz = mass * (sx**2 + sy**2) / 12
        inertial = (f'<inertial><mass>{mass:.7g}</mass><inertia><ixx>{ixx:.7g}</ixx>'
                    f'<iyy>{iyy:.7g}</iyy><izz>{izz:.7g}</izz></inertia></inertial>')
    static = 'true' if mass is None else 'false'
    return (f'<model name="{name}"><static>{static}</static>{pose(x, y, z, r, p, yw)}'
            f'<link name="link">{inertial}<collision name="c"><geometry>{g}</geometry>{FRICTION}</collision>'
            f'<visual name="v"><geometry>{g}</geometry>{mat(color)}</visual></link></model>')


def cyl(name, x, y, z, rad, length, r=0, p=0, yw=0, color=(0.5, 0.5, 0.5)):
    g = f'<cylinder><radius>{f(rad)}</radius><length>{f(length)}</length></cylinder>'
    return (f'<model name="{name}"><static>true</static>{pose(x, y, z, r, p, yw)}'
            f'<link name="link"><collision name="c"><geometry>{g}</geometry>{FRICTION}</collision>'
            f'<visual name="v"><geometry>{g}</geometry>{mat(color)}</visual></link></model>')


def ghost_sphere(name, x, y, z, rad, color):
    """Visual-only translucent sphere (shows ground-truth gas plume centre)."""
    g = f'<sphere><radius>{f(rad)}</radius></sphere>'
    return (f'<model name="{name}"><static>true</static>{pose(x, y, z)}'
            f'<link name="link"><visual name="v"><geometry>{g}</geometry>{mat(color, 0.25)}'
            f'<cast_shadows>false</cast_shadows></visual></link></model>')


def victim(name, x, y, yaw):
    """Simple lying humanoid: torso, head, legs (static, collidable)."""
    parts = [
        ('torso', (0.0, 0.0, 0.10), f'<box><size>0.50 0.32 0.18</size></box>', (0.95, 0.45, 0.05)),
        ('head', (0.34, 0.0, 0.11), '<sphere><radius>0.10</radius></sphere>', (0.85, 0.65, 0.5)),
        ('legs', (-0.45, 0.0, 0.07), '<box><size>0.50 0.22 0.12</size></box>', (0.15, 0.2, 0.45)),
    ]
    links = ''
    for n, (px, py, pz), g, c in parts:
        links += (f'<collision name="{n}_c">{pose(px, py, pz)}<geometry>{g}</geometry></collision>'
                  f'<visual name="{n}_v">{pose(px, py, pz)}<geometry>{g}</geometry>{mat(c)}</visual>')
    return (f'<model name="{name}"><static>true</static>{pose(x, y, 0, 0, 0, yaw)}'
            f'<link name="link">{links}</link></model>')


def ground():
    g = '<plane><normal>0 0 1</normal><size>200 200</size></plane>'
    return (f'<model name="ground_plane"><static>true</static><link name="link">'
            f'<collision name="c"><geometry>{g}</geometry>{FRICTION}</collision>'
            f'<visual name="v"><geometry>{g}</geometry>{mat((0.35, 0.33, 0.30))}</visual>'
            f'</link></model>')


def point_light(name, x, y, z, diffuse='0.9 0.8 0.6 1', rng=9):
    return (f'<light type="point" name="{name}">{pose(x, y, z)}<cast_shadows>false</cast_shadows>'
            f'<diffuse>{diffuse}</diffuse><specular>0.1 0.1 0.1 1</specular>'
            f'<attenuation><range>{rng}</range><constant>0.4</constant><linear>0.08</linear>'
            f'<quadratic>0.01</quadratic></attenuation></light>')


SUN = ('<light type="directional" name="sun"><cast_shadows>true</cast_shadows>'
       '<pose>0 0 10 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular>'
       '<direction>-0.5 0.1 -0.9</direction></light>')


def keyboard_plugins(speed=0.30):
    # Qt key code, forward speed (m/s), yaw rate (rad/s).
    bindings = [
        (16777235, speed, 0.0),   # Up
        (16777237, -speed, 0.0),  # Down
        (16777234, 0.0, 0.7),    # Left
        (16777236, 0.0, -0.7),   # Right
        (32, 0.0, 0.0),          # Space
    ]
    return '\n'.join(f'''    <plugin filename="gz-sim-triggered-publisher-system" name="gz::sim::systems::TriggeredPublisher">
      <input type="gz.msgs.Int32" topic="/keyboard/keypress">
        <match field="data">{key}</match>
      </input>
      <output type="gz.msgs.Twist" topic="/cmd_vel">linear: {{x: {speed}}}, angular: {{z: {yaw}}}</output>
    </plugin>''' for key, speed, yaw in bindings)


def world(contents, ambient='0.6 0.6 0.6 1', background='0.5 0.6 0.7 1', drive_speed=0.30):
    return f'''<?xml version="1.0" ?>
<!-- AUTO-GENERATED by scripts/generate_worlds.py -->
<sdf version="1.9">
  <world name="{WORLD}">
    <physics name="sim_physics" type="ignored">
      <max_step_size>0.003</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
{keyboard_plugins(drive_speed)}
    <gravity>0 0 -9.81</gravity>
    <scene>
      <ambient>{ambient}</ambient>
      <background>{background}</background>
      <shadows>true</shadows>
    </scene>
{contents}
  </world>
</sdf>
'''


def rubble(rng, prefix, x0, x1, y0, y1, n, smin=0.04, smax=0.09):
    """Create a settled, irregular debris field with mixed mobility."""
    out = []
    for i in range(n):
        # Most fragments are small and movable. A few larger chunks form the
        # structural skeleton of the pile and remain embedded in the floor.
        large = i % 9 == 0
        lo = smin * (1.8 if large else 0.65)
        hi = smax * (2.8 if large else 1.35)
        sx, sy, sz = (rng.uniform(lo, hi) for _ in range(3))
        # Cluster around several pile centres instead of filling the rectangle
        # uniformly. The deterministic seed keeps the scene reproducible.
        cx = rng.uniform(x0, x1)
        cy = rng.uniform(y0, y1)
        x = max(x0, min(x1, cx + rng.gauss(0, 0.22 if large else 0.12)))
        y = max(y0, min(y1, cy + rng.gauss(0, 0.22 if large else 0.12)))
        r, p, yw = rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), rng.uniform(0, math.pi)
        z = rng.uniform(0.25, 0.45) * sz
        shade = rng.uniform(0.25, 0.5)
        mass = None if large else 2400 * sx * sy * sz
        if mass is not None:
            z = (abs(math.sin(p))*sx + abs(math.cos(p)*math.sin(r))*sy
                 + abs(math.cos(p)*math.cos(r))*sz) / 2
        out.append(box(f'{prefix}_{i}', x, y, z, sx, sy, sz, r, p, yw,
                       (shade, shade * 0.95, shade * 0.9), mass=mass))
    return out


def make_empty():
    return world('\n'.join([SUN, ground()]))


def make_test_env():
    rng = random.Random(7)
    c = [SUN, ground()]
    th = math.radians(15)
    L = 2.0
    # 15 deg ramp rising along +X, followed by a plateau
    c.append(box('ramp_15deg', 2.0 + L / 2 * math.cos(th), 0, L / 2 * math.sin(th) - 0.02,
                 L, 1.2, 0.05, 0, -th, 0, (0.55, 0.5, 0.4)))
    top = L * math.sin(th)
    c.append(box('plateau', 2.0 + L * math.cos(th) + 0.75, 0, top / 2 - 0.02, 1.5, 1.2, top,
                 color=(0.5, 0.45, 0.38)))
    # stairs (5 x 6 cm risers) on the -Y side
    for i in range(5):
        c.append(box(f'stair_{i}', 2.0 + i * 0.25 + 0.125, -3.0, 0.03 * (i + 1),
                     0.25, 1.2, 0.06 * (i + 1), color=(0.6, 0.6, 0.62)))
    # speed bumps (cylinders lying along Y)
    for i in range(4):
        c.append(cyl(f'bump_{i}', 2.5 + i * 0.8, 3.0, 0.0, 0.05, 1.6, r=math.pi / 2,
                     color=(0.9, 0.7, 0.1)))
    # rubble field
    c += rubble(rng, 'rubble', 7.0, 11.0, -2.5, 2.5, 80)
    # wall at end
    c.append(box('end_wall', 13.0, 0, 0.75, 0.2, 8.0, 1.5, color=(0.4, 0.4, 0.45)))
    return world('\n'.join(c))


# --- search & rescue world -------------------------------------------------
GAS_SOURCES = [  # name, x, y, sigma, rgb   (keep in sync with config/sensors.yaml)
    ('gas_co', 7.0, 0.5, 2.0, (1.0, 0.5, 0.0)),
    ('gas_ch4', 9.0, 5.5, 1.8, (1.0, 0.1, 0.1)),
    ('gas_h2s', 14.0, -0.8, 1.5, (0.8, 0.9, 0.1)),
]
VICTIMS = [('victim_1', 6.6, -1.0, 0.4), ('victim_2', 9.2, 5.0, -1.2), ('victim_3', 14.6, 0.8, 2.6)]


def make_sar():
    rng = random.Random(42)
    c = [ground()]
    wall_c = (0.28, 0.24, 0.20)
    H, T = 2.5, 0.2
    hw = 1.5  # corridor half width
    x_start, x_end = -1.5, 16.0
    bx, bw = 9.0, 1.25     # side branch centre x, half width
    y_end = 7.5
    # main corridor, south wall (full)
    c.append(box('wall_s', (x_start + x_end) / 2, -hw - T / 2, H / 2, x_end - x_start, T, H, color=wall_c))
    # north wall with opening for the side branch
    l1 = (bx - bw) - x_start
    l2 = x_end - (bx + bw)
    c.append(box('wall_n1', x_start + l1 / 2, hw + T / 2, H / 2, l1, T, H, color=wall_c))
    c.append(box('wall_n2', bx + bw + l2 / 2, hw + T / 2, H / 2, l2, T, H, color=wall_c))
    # end walls
    c.append(box('wall_end', x_end + T / 2, 0, H / 2, T, 2 * hw + 2 * T, H, color=wall_c))
    c.append(box('wall_back', x_start - T / 2, 0, H / 2, T, 2 * hw + 2 * T, H, color=wall_c))
    # side branch
    bl = y_end - hw
    c.append(box('branch_w', bx - bw - T / 2, hw + bl / 2, H / 2, T, bl, H, color=wall_c))
    c.append(box('branch_e', bx + bw + T / 2, hw + bl / 2, H / 2, T, bl, H, color=wall_c))
    c.append(box('branch_end', bx, y_end + T / 2, H / 2, 2 * bw + 2 * T, T, H, color=wall_c))
    # fallen ceiling slabs (tilted, partially blocking)
    c.append(box('slab_1', 4.2, -0.9, 0.03, 0.9, 0.7, 0.05, 0, -0.08, 0.3, (0.4, 0.4, 0.4)))
    c.append(box('slab_2', 11.5, 0.8, 0.03, 0.9, 0.8, 0.05, 0.07, 0, -0.5, (0.4, 0.4, 0.4)))
    c.append(box('slab_3', 9.0, 3.8, 0.03, 0.9, 0.8, 0.05, 0, 0.08, 1.0, (0.4, 0.4, 0.4)))
    # Rubble zones. The spawn area x<2.5 stays clear.
    for args in [('rub_a', 3.0, 5.5, -1.3, 1.3, 45),
                 ('rub_b', 6.0, 8.0, -1.3, 1.3, 45),
                 ('rub_c', 10.5, 13.0, -1.3, 1.3, 45),
                 ('rub_d', 8.0, 10.0, 2.0, 6.5, 55)]:
        c.extend(rubble(rng, *args, smin=0.04, smax=0.10))
    # victims
    for n, x, y, yw in VICTIMS:
        c.append(victim(n, x, y, yw))
    # translucent gas plume centres (ground truth, visual only)
    for n, x, y, s, col in GAS_SOURCES:
        c.append(ghost_sphere(n, x, y, 0.5, s * 0.5, col))
    # dim lighting
    for i, (lx, ly) in enumerate([(2, 0), (6, 0), (10, 0), (14, 0), (9, 4)]):
        c.append(point_light(f'lamp_{i}', lx, ly, 2.2))
    return world('\n'.join(c), ambient='0.18 0.18 0.2 1', background='0.02 0.02 0.03 1', drive_speed=0.60)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    for fn, fnc in [('empty.sdf', make_empty), ('test_environment.sdf', make_test_env),
                    ('search_and_rescue_world.sdf', make_sar)]:
        with open(os.path.join(OUT, fn), 'w') as fh:
            fh.write(fnc())
        print('wrote', fn)
