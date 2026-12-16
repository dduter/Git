"""Experimental v2-hook interface for the yongsoo 2x2 steel pallet.

Coordinates are metres; the pallet origin is the centre of its bottom.
The original mockup is in origin/yongsoo:isaacsim/scene/facility/
mockup_pallet_factory.py, spawn_mockup_2x2_pallet (e69411e7).
"""
import math

SIZE = 1.36
# 다리를 LEG_RAISE 만큼 높여 ForkliftC 포크가 가로대 아래로 들어가게 함 (minjin 4 방향 팔레트와 같은 윗면 0.31 m).
# 포크 구멍: 밑판 윗면 BASE_PLATE_T ~ 가로대 아랫면 0.098 + LEG_RAISE = 0.258 m.
# ForkliftC 포크 날 (Isaac 측정, 바닥 기준): 리프트 0 에서 0.104 ~ 0.142 m, 진입 높이 0.10 에서 0.204 ~ 0.242 m.
LEG_RAISE = 0.16
BASE_PLATE_T = 0.03                 # 모든 다리를 잇는 밑판 두께 (포크 구멍 0.03 ~ 0.258 m)
HEIGHT = 0.15 + LEG_RAISE
DECK_THICKNESS = 0.024
RIM_HEIGHT = 0.12
INNER_RADIUS = 0.303
OUTER_RADIUS = 0.380
WINDOW_HALF_ANGLE = math.radians(24)
SEGMENTS = 48


def deck_cells():
    """Convex radial deck wedges, with four curved hook insertion windows.

    The v2 gripper must be yawed 45 degrees relative to the pallet: its
    hook axes are 45+90*k degrees in tool coordinates, windows are on X/Y.
    Each cell is a 2D polygon; the inner disk remains a load-bearing ledge.
    """
    cells = []
    step = 2 * math.pi / SEGMENTS
    def point(r, a):
        return (r * math.cos(a), r * math.sin(a))
    def edge(a):
        return (SIZE / 2) / max(abs(math.cos(a)), abs(math.sin(a)))
    for i in range(SEGMENTS):
        a, b = i * step, (i + 1) * step
        mid = (a + b) / 2
        distance = abs((mid + math.pi / 4) % (math.pi / 2) - math.pi / 4)
        cells.append([(0.0, 0.0), point(INNER_RADIUS, a), point(INNER_RADIUS, b)])
        cells.append([point(OUTER_RADIUS, a), point(edge(a), a),
                      point(edge(b), b), point(OUTER_RADIUS, b)])
        if distance >= WINDOW_HALF_ANGLE:
            cells.append([point(INNER_RADIUS, a), point(OUTER_RADIUS, a),
                          point(OUTER_RADIUS, b), point(INNER_RADIUS, b)])
    return cells


def deck_convex_cells():
    """deck_cells 와 덮는 영역이 같은, 볼록 조각 수를 줄인 상판 (충돌 조각 120 -> 32).

    - 창이 없는 구간(축 사이 45 도): 중심 -> 사각 테두리(모서리 포함) 부채꼴 하나. 각이 180 도 미만이라 볼록.
    - 창 구간(축 +-22.5 도): 안쪽 원판 부채꼴(중심 -> INNER_RADIUS) 하나 + 창 바깥 띠는 세그먼트마다 하나
      (OUTER_RADIUS 호가 오목해서 더 합치면 볼록 껍질이 갈고리 창을 메움).
    """
    step = 2 * math.pi / SEGMENTS

    def point(r, a):
        return (r * math.cos(a), r * math.sin(a))

    def edge(a):
        return (SIZE / 2) / max(abs(math.cos(a)), abs(math.sin(a)))

    def solid(i):
        mid = (i + 0.5) * step
        return abs((mid + math.pi / 4) % (math.pi / 2) - math.pi / 4) >= WINDOW_HALF_ANGLE

    flags = [solid(i) for i in range(SEGMENTS)]
    if all(flags) or not any(flags):
        raise ValueError("deck_convex_cells: 창과 막힌 구간이 번갈아 있어야 합니다")
    start = next(i for i in range(SEGMENTS) if flags[i] != flags[i - 1])
    runs, cur = [], [start]
    for k in range(1, SEGMENTS):
        i = (start + k) % SEGMENTS
        if flags[i] == flags[cur[-1]]:
            cur.append(i)
        else:
            runs.append(cur)
            cur = [i]
    runs.append(cur)
    cells = []
    for run in runs:
        angles = [(run[0] + k) * step for k in range(len(run) + 1)]
        if angles[-1] - angles[0] >= math.pi:
            raise ValueError("deck_convex_cells: 한 조각의 각이 180 도 이상이면 볼록이 아닙니다")
        if flags[run[0]]:
            cells.append([(0.0, 0.0)] + [point(edge(a), a) for a in angles])
        else:
            cells.append([(0.0, 0.0)] + [point(INNER_RADIUS, a) for a in angles])
            for a, b in zip(angles, angles[1:]):
                cells.append([point(OUTER_RADIUS, a), point(edge(a), a), point(edge(b), b), point(OUTER_RADIUS, b)])
    return cells


def deck_meshes(merged=False):
    """상판 조각을 두께를 준 기둥 Mesh 로: (points, faceVertexCounts, faceVertexIndices) 목록.

    merged=True 면 모든 조각을 Mesh 하나에 담는다 (모양은 같고 prim 만 하나).
    """
    out = []
    for poly in deck_convex_cells():
        n = len(poly)
        points = [(x, y, z) for z in (HEIGHT - DECK_THICKNESS, HEIGHT) for x, y in poly]
        faces = [list(reversed(range(n))), list(range(n, 2 * n))]
        faces += [[j, (j + 1) % n, (j + 1) % n + n, j + n] for j in range(n)]
        out.append((points, [len(f) for f in faces], [v for f in faces for v in f]))
    if not merged:
        return out
    points, counts, indices = [], [], []
    for p, c, idx in out:
        base = len(points)
        points += p
        counts += c
        indices += [base + v for v in idx]
    return [(points, counts, indices)]


def build_steel_pallet(stage, path, center_xy=(0.0, 0.0), base_z=0.0, mass=55.0,
                       *, rigid=True, collide=True):
    """Create the shared 0.15m v2 pallet with optional rigid body and collisions.

    This prototype deliberately does not assert an engineering load rating.
    """
    from pxr import Gf, UsdGeom, UsdPhysics

    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(*center_xy, float(base_z)))
    root.AddRotateZOp().Set(0.0)
    if rigid:
        UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
        UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(float(mass))

    def box(name, center, size, color):
        cube = UsdGeom.Cube.Define(stage, path + '/' + name)
        cube.CreateSizeAttr(1.0)
        cube.AddTranslateOp().Set(Gf.Vec3d(*center))
        cube.AddScaleOp().Set(Gf.Vec3f(*size))
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if collide:
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())

    steel = (0.38, 0.42, 0.47)
    dark = (0.18, 0.21, 0.25)
    rim = (0.78, 0.24, 0.18)
    # 충돌이 있으면 조각마다 convexHull 이 필요해 볼록 조각별 Mesh (deck_convex_cells, 32 개),
    # 충돌이 없는 모형은 Mesh 하나로 합쳐 prim 을 줄인다.
    for i, (points, counts, indices) in enumerate(deck_meshes(merged=not collide)):
        mesh = UsdGeom.Mesh.Define(stage, f'{path}/Deck_{"all" if not collide else f"{i:03d}"}')
        mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
        mesh.CreateFaceVertexCountsAttr(counts)
        mesh.CreateFaceVertexIndicesAttr(indices)
        mesh.CreateSubdivisionSchemeAttr('none')
        mesh.CreateDisplayColorAttr([Gf.Vec3f(*steel)])
        if collide:
            UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
            UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('convexHull')
    # Source mockup dimensions: three stringers, nine legs; one full base plate joins every leg.
    box('BasePlate', (0, 0, BASE_PLATE_T / 2), (SIZE, SIZE, BASE_PLATE_T), dark)
    for i, x in enumerate((-0.615, 0.0, 0.615)):
        if i == 1:
            for suffix, y in (('A', -0.54), ('B', 0.54)):
                box(f'Stringer_{i}{suffix}', (x, y, 0.112 + LEG_RAISE), (0.095, 0.28, 0.028), dark)
        else:
            box(f'Stringer_{i}', (x, 0, 0.112 + LEG_RAISE), (0.095, SIZE, 0.028), dark)
        for j, y in enumerate((-0.615, 0.0, 0.615)):
            box(f'Leg_{i}_{j}', (x, y, 0.056 + LEG_RAISE / 2), (0.095, 0.095, 0.091 + LEG_RAISE), dark)
    for name, center, size in (
        ('North', (0, 0.669, 0.21 + LEG_RAISE), (SIZE, 0.022, RIM_HEIGHT)),
        ('South', (0, -0.669, 0.21 + LEG_RAISE), (SIZE, 0.022, RIM_HEIGHT)),
        ('East', (0.669, 0, 0.21 + LEG_RAISE), (0.022, 1.316, RIM_HEIGHT)),
        ('West', (-0.669, 0, 0.21 + LEG_RAISE), (0.022, 1.316, RIM_HEIGHT)),
    ):
        box('Rim' + name, center, size, rim)
    return root
