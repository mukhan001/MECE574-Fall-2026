from math import sin, cos, pi, sqrt
from pathlib import Path
import json
import struct


def make_mesh(n=72, m=24):
    # Stylized automotive mirror cover, mm. Curved outer surface + flat mounting face.
    v = [(-12.0, 0.0, 85.0)]
    for j in range(1, m + 1):
        t = pi * j / (2 * m)
        r, h = sin(t), cos(t)
        for i in range(n):
            a = 2 * pi * i / n
            c, s = cos(a), sin(a)
            v.append((-12*h + 115*r*c,
                      68*r*s*(1-0.22*r*c),
                      85*h*(1-0.12*r*c) if j < m else 0.0))
    def idx(j, i):
        return 1 + (j-1)*n + i % n
    f = [(0, idx(1, i), idx(1, i+1)) for i in range(n)]
    for j in range(1, m):
        for i in range(n):
            a, b = idx(j,i), idx(j+1,i)
            c, d = idx(j+1,i+1), idx(j,i+1)
            f.extend([(a,b,c), (a,c,d)])
    paint_count = len(f)
    center = len(v)
    v.append((0., 0., 0.))
    f.extend((center, idx(m,i+1), idx(m,i)) for i in range(n))
    return v, f, paint_count


def normal(a,b,c):
    u = [b[i]-a[i] for i in range(3)]
    v = [c[i]-a[i] for i in range(3)]
    w = (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0])
    length = sqrt(sum(x*x for x in w))
    assert length > 1e-9, 'Degenerate triangle'
    return tuple(x/length for x in w)


def main():
    from robodk.robolink import Robolink, ITEM_TYPE_ROBOT, ITEM_TYPE_FRAME, ITEM_TYPE_OBJECT, RUNMODE_SIMULATE
    from robodk.robomath import eye, transl
    RDK = Robolink()
    RDK.setRunMode(RUNMODE_SIMULATE)
    robot = RDK.Item('UR10', ITEM_TYPE_ROBOT)
    frame = RDK.Item('Workpiece_Frame', ITEM_TYPE_FRAME)
    assert robot.Valid() and frame.Valid(), 'Phase 1 items missing'
    q = robot.Joints().list()
    assert len(q) == 7, 'Expected seven axes'
    q[6] = 0.0
    robot.setJoints(q)

    folder = Path.home() / 'G9_3D_Spray_Painting_assets'
    folder.mkdir(exist_ok=True)
    v, f, paint_count = make_mesh()
    stl = folder / 'Mirror_Housing.stl'
    mesh = folder / 'Mirror_Housing_mesh.json'
    with stl.open('wb') as out:
        out.write(b'G9 stylized automotive mirror housing'.ljust(80, b' '))
        out.write(struct.pack('<I', len(f)))
        for face in f:
            a,b,c = [v[i] for i in face]
            out.write(struct.pack('<12fH', *(normal(a,b,c)+a+b+c), 0))
    with mesh.open('w', encoding='utf-8') as out:
        json.dump({'units':'mm', 'vertices':v, 'faces':f, 'paintable_face_count':paint_count, 'paintable_face_indices':list(range(paint_count)), 'mounting_face_indices':list(range(paint_count,len(f)))}, out)

    old = RDK.Item('Mirror_Housing', ITEM_TYPE_OBJECT)
    if old.Valid():
        old.Delete()
    obj = RDK.AddFile(str(stl), frame)
    assert obj.Valid(), 'STL import failed'
    obj.setName('Mirror_Housing')
    obj.setPose(eye(4))
    obj.setColor([0.65,0.68,0.74,1.0])
    obj.setVisible(True)
    RDK.Render(True)

    # Check a point on the imported object's local frame, not merely its center.
    p0 = (obj.PoseAbs()*transl(80,0,25)).Pos()
    try:
        q[6] = 90.0
        robot.setJoints(q)
        p90 = (obj.PoseAbs()*transl(80,0,25)).Pos()
    finally:
        q[6] = 0.0
        robot.setJoints(q)
    d = sqrt(sum((a-b)**2 for a,b in zip(p0,p90)))
    expected = 80*sqrt(2)
    print('='*50)
    print('G9 - PHASE 2 WORKPIECE IMPORT')
    print('Vertices:', len(v))
    print('Triangles:', len(f))
    print('Paintable triangles:', paint_count)
    print('Excluded mounting triangles:', len(f)-paint_count)
    print('Dimensions (mm):', [round(max(p[i] for p in v)-min(p[i] for p in v),2) for i in range(3)])
    print('Object parent:', obj.Parent().Name())
    print('Rotation displacement (mm):', round(d,6))
    print('Expected displacement (mm):', round(expected,6))
    print('Assets folder:', folder)
    passed = obj.Parent().Name() == frame.Name() and abs(d-expected)<0.1
    print('WORKPIECE ROTATION:', 'PASS' if passed else 'FAIL')
    print('='*50)
    RDK.Render(True)
    assert passed, 'Check object attachment before proceeding'


if __name__ == '__main__':
    main()
