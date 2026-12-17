# Issue #77: arithmetic across the Vector3D family (Vector3D, Location,
# Velocity, AngularVelocity, Acceleration) and Vector2D, as the official module:
# result types, values and in-place updates of every combination.
from _support import unwrap
from _support import check_cases, official_cases
import typesafe_carla.carla as carla

# tests/compatibility/arithmetic_cases.py run with the official module
# (/mnt/sata_ssd/carla-venv, the ue5-dev build): per operator, the result of
# each pair (see that file for the format).
OFFICIAL = "+:Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),E,Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),E,Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),E,Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),E,Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),Vector3D(32,-20,16),E,E,E,E,E,E,Vector2D(32,-20);-:Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),E,Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),E,Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),E,Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),E,Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),Vector3D(16,-52,112),E,E,E,E,E,E,Vector2D(16,-52);+=:Vector3D(32,-20,16)&,Vector3D(32,-20,16)&,Vector3D(32,-20,16)&,Vector3D(32,-20,16)&,Vector3D(32,-20,16)&,E,Location(32,-20,16)&,Location(32,-20,16)&,Location(32,-20,16)&,Location(32,-20,16)&,Location(32,-20,16)&,E,Velocity(32,-20,16)&,Velocity(32,-20,16)&,Velocity(32,-20,16)&,Velocity(32,-20,16)&,Velocity(32,-20,16)&,E,AngularVelocity(32,-20,16)&,AngularVelocity(32,-20,16)&,AngularVelocity(32,-20,16)&,AngularVelocity(32,-20,16)&,AngularVelocity(32,-20,16)&,E,Acceleration(32,-20,16)&,Acceleration(32,-20,16)&,Acceleration(32,-20,16)&,Acceleration(32,-20,16)&,Acceleration(32,-20,16)&,E,E,E,E,E,E,Vector2D(32,-20)&;-=:Vector3D(16,-52,112)&,Vector3D(16,-52,112)&,Vector3D(16,-52,112)&,Vector3D(16,-52,112)&,Vector3D(16,-52,112)&,E,Location(16,-52,112)&,Location(16,-52,112)&,Location(16,-52,112)&,Location(16,-52,112)&,Location(16,-52,112)&,E,Velocity(16,-52,112)&,Velocity(16,-52,112)&,Velocity(16,-52,112)&,Velocity(16,-52,112)&,Velocity(16,-52,112)&,E,AngularVelocity(16,-52,112)&,AngularVelocity(16,-52,112)&,AngularVelocity(16,-52,112)&,AngularVelocity(16,-52,112)&,AngularVelocity(16,-52,112)&,E,Acceleration(16,-52,112)&,Acceleration(16,-52,112)&,Acceleration(16,-52,112)&,Acceleration(16,-52,112)&,Acceleration(16,-52,112)&,E,E,E,E,E,E,Vector2D(16,-52)&;*:Vector3D(96,-144,256),Vector3D(12,-18,32),Vector3D(96,-144,256),Vector3D(12,-18,32),Vector3D(96,-144,256),Vector3D(12,-18,32),Vector3D(96,-144,256),Vector3D(12,-18,32),Vector3D(96,-144,256),Vector3D(12,-18,32),Vector2D(96,-144),Vector2D(12,-18);/:Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector2D(6,-9),Vector2D(48,-72);*=:Vector3D(96,-144,256)&,Vector3D(12,-18,32)&,Location(96,-144,256)&,Location(12,-18,32)&,Velocity(96,-144,256)&,Velocity(12,-18,32)&,AngularVelocity(96,-144,256)&,AngularVelocity(12,-18,32)&,Acceleration(96,-144,256)&,Acceleration(12,-18,32)&,Vector2D(96,-144)&,Vector2D(12,-18)&;/=:Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector2D(6,-9),Vector2D(48,-72);r*:Vector3D(96,-144,256),Vector3D(12,-18,32),Vector3D(96,-144,256),Vector3D(12,-18,32),Vector3D(96,-144,256),Vector3D(12,-18,32),Vector3D(96,-144,256),Vector3D(12,-18,32),Vector3D(96,-144,256),Vector3D(12,-18,32),Vector2D(96,-144),Vector2D(12,-18);r/:Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector2D(6,-9),Vector2D(48,-72)"

# `v /= k` on a Location, Velocity, AngularVelocity or Acceleration rebinds
# `v` to a new Vector3D, as in the official module (a type checker reports
# it on a variable annotated with the subclass).
OFFICIAL_ITRUEDIV = "/=:Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector3D(6,-9,16),Vector3D(48,-72,128),Vector2D(6,-9),Vector2D(48,-72)"
assert OFFICIAL_ITRUEDIV in OFFICIAL

check_cases(official_cases("arithmetic_cases").arithmetic_cases(), OFFICIAL)

def test_equality():
    # #70's == on arithmetic results: these cases are True in the official
    # module too (the arithmetic is float32 in both, issue #81).
    V, L = carla.Vector3D, carla.Location
    assert V(0.1, 0.2, 0.3) + V(0.7, 0.0, 0.0) == V(0.8, 0.2, 0.3)
    assert L(1.0, 2.0, 3.0) + V(0.5, 0.5, 0.5) == L(1.5, 2.5, 3.5)
    assert not ((L(1.0, 2.0, 3.0) - L(1.0, 2.0, 3.0)) != V())
    assert V(0.1, 0.0, 0.0) * 3 == V(0.3, 0.0, 0.0)
    assert carla.Vector2D(0.1, 0.2) + carla.Vector2D(0.2, 0.1) == carla.Vector2D(0.3, 0.3)
    l = L(0.1, 0.0, 0.0)
    l += V(0.2, 0.0, 0.0)
    assert l == L(0.3, 0.0, 0.0)

def test_value_semantics():
    """Copies where the official module (C++ values) copies; each expected
    value checked with the official module."""
    V, L, R, T = carla.Vector3D, carla.Location, carla.Rotation, carla.Transform
    loc = L(1.0, 2.0, 3.0)
    t = T(loc)
    loc += V(1.0, 1.0, 1.0)                       # the constructor copied
    assert t.location == L(1.0, 2.0, 3.0)
    rot = R(1.0, 2.0, 3.0)
    t = T(L(), rot)
    rot.yaw = 50.0
    assert t.rotation == R(1.0, 2.0, 3.0)
    l2 = L(1.0, 2.0, 3.0)
    t.location = l2                               # the setter copies
    l2 += V(1.0, 1.0, 1.0)
    assert t.location == L(1.0, 2.0, 3.0)
    t.location += V(10.0, 0.0, 0.0)               # the getter does not
    t.location.x = 7.0
    g = t.location
    g += V(1.0, 1.0, 1.0)
    assert t.location == L(8.0, 3.0, 4.0)
    t.location -= V(1.0, 1.0, 1.0)
    t.location *= 2
    assert t.location == L(14.0, 4.0, 6.0) and isinstance(t.location, carla.Location)

    e = V(1.0, 1.0, 1.0)
    b = carla.BoundingBox(L(), e)
    e *= 5
    b.extent *= 2
    assert b.extent == V(2.0, 2.0, 2.0)

    # A common loop: each Transform keeps its own location.
    pts = []
    p = L()
    for i in range(3):
        pts.append(T(p, R()))
        p += V(1.0, 0.0, 0.0)
    assert [q.location.x for q in pts] == [0.0, 1.0, 2.0]

    d = V(1.0, 0.0, 0.0)
    w = carla.WalkerControl(d)
    d *= 3
    assert w.direction == V(1.0, 0.0, 0.0)
    d2 = V(0.0, 1.0, 0.0)
    w.direction = d2
    d2 *= 3
    w.direction *= 2
    assert w.direction == V(0.0, 2.0, 0.0)
    assert str(w) == "WalkerControl(direction=Vector3D(x=0.000000, y=2.000000, z=0.000000), speed=0.000000, jump=False)", str(w)

    c = L(1.0, 1.0, 1.0)
    pc = carla.VehiclePhysicsControl(center_of_mass=c)
    c *= 2
    assert pc.center_of_mass == L(1.0, 1.0, 1.0)
    wheel = carla.WheelPhysicsControl()
    o = V(1.0, 1.0, 1.0)
    wheel.offset = o
    o *= 3
    gl = wheel.location
    gl += V(1.0, 0.0, 0.0)
    assert wheel.offset == V(1.0, 1.0, 1.0) and wheel.location == L(1.0, 0.0, 0.0)

    tb = T(L(1.0, 0.0, 0.0))
    bt = carla.bone_transform_out()
    bt.world = tb
    tb.location += V(1.0, 0.0, 0.0)
    assert bt.world.location == L(1.0, 0.0, 0.0)
    bt.world.location += V(5.0, 0.0, 0.0)
    assert bt.world.location == L(6.0, 0.0, 0.0)

    det = carla.LidarDetection()
    pt = L(1.0, 1.0, 1.0)
    det.point = pt
    pt += V(1.0, 0.0, 0.0)
    assert det.point == L(1.0, 1.0, 1.0)

def test_snapshot_getters():
    # ActorSnapshot's getters return copies (the official ones return values).
    client = carla.Client("localhost", 2000)
    world = client.get_world()
    bp = world.get_blueprint_library().find("vehicle.audi.tt")
    actor = world.spawn_actor(bp, carla.Transform(carla.Location(1.0, 2.0, 3.0)))
    snap = world.get_snapshot().find(actor.id)
    assert snap is not None
    s = unwrap(snap)
    v = s.get_velocity()
    v += carla.Vector3D(10.0, 0.0, 0.0)
    v *= 10
    tr = s.get_transform()
    tr.location += carla.Vector3D(100.0, 0.0, 0.0)
    assert s.get_velocity() != v and s.get_transform().location != tr.location
    av = s.get_angular_velocity()
    av += carla.Vector3D(1.0, 1.0, 1.0)
    acc = s.get_acceleration()
    acc += carla.Vector3D(1.0, 1.0, 1.0)
    assert s.get_angular_velocity() != av and s.get_acceleration() != acc
    actor.destroy()

test_equality()
test_value_semantics()
test_snapshot_getters()
print("OK")
