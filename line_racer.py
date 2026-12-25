"""Line follower robot. It builds the table, the line and the robot, then drives."""
import random
from math import atan2, cos, hypot, pi, sin

from controller import Supervisor

# ---------- 1. numbers to change ----------
BRAIN = "simple"        # simple, smooth or racer
SPEED = 2.0             # top speed, metres a second
GRIP = 7.0              # racer: how fast it dares to take a corner
LAPS = 3
SEED = 5                # another number gives another start
P = 1.2                 # how hard to steer
SLOW = 0.3              # racer: part of SPEED in the first lap
BRAKE = 4.0             # racer: how hard to brake

LINE = [(-1.67, -0.83), (-0.26, -0.8), (1.62, -0.86), (2.05, -0.21),
        (1.61, 0.08), (0.84, -0.15), (0.49, 0.06), (0.49, 0.61),
        (0.07, 0.78), (-0.72, 0.35), (-1.28, 0.5),
        (-1.77, 0.61), (-2.15, 0.38), (-2.12, -0.46)]
WHEEL, WIDE = 0.033, 0.15               # radius of a wheel, distance between the wheels
TOP, FORCE = 3.45, 0.38                 # a real 12 V motor: top speed, and force at standstill
EYES, STEP, NOTE = 16, 5, 0.02          # light sensors, milliseconds, one note every 2 cm
COLOUR = {"simple": "0.85 0.04 0.03", "smooth": "0.02 0.2 0.9", "racer": "1 0.5 0"}

robot = Supervisor()


# ---------- 2. the table and the line ----------
def curve(points, n=40):
    """A smooth closed line through all the points."""
    path = []
    for i in range(len(points)):
        a, b, c, d = (points[(i + k) % len(points)] for k in (-1, 0, 1, 2))
        for t in (s / n for s in range(n)):
            path.append([b[k] + 0.5 * t * (c[k] - a[k] + t * (2 * a[k] - 5 * b[k] + 4 * c[k] - d[k]
                         + t * (3 * (b[k] - c[k]) + d[k] - a[k]))) for k in (0, 1)])
    return path


PATH = curve(LINE)


def look(colour, rough=0.5, glow="0 0 0"):
    return f"""appearance PBRAppearance {{
      baseColor {colour}  roughness {rough}  metalness 0  emissiveColor {glow} }}"""


def slab(name, z, size, colour):
    return f"""Solid {{ translation 0 0 {z}  name "{name}"  contactMaterial "{name}"
      children [ Shape {{ {look(colour, 0.7)} geometry Box {{ size {size} }} }} ]
      boundingObject Box {{ size {size} }} }}"""


def build_world():
    world = robot.getRoot().getField("children")
    grip = world.getMFNode(0).getField("contactProperties")
    for part, friction in (("tyre", 1.1), ("ball", 0.05)):
        grip.importMFNodeFromString(-1, f"""ContactProperties {{ material1 "{part}" material2 "table"
          coulombFriction [ {friction} ]  bounce 0  softCFM 0.0001  softERP 0.3 }}""")
    camera = world.getMFNode(1)
    camera.getField("position").setSFVec3f([0, -4.3, 4.7])
    camera.getField("orientation").setSFRotation([-0.3827, 0.3827, 0.8408, 1.7433])
    world.importMFNodeFromString(-1, """DirectionalLight {
      direction 0.3 0.5 -1  intensity 2.4  ambientIntensity 0.7  castShadows TRUE }""")
    world.importMFNodeFromString(-1, slab("table", -0.03, "4.7 2.1 0.06", "0.03 0.035 0.05"))
    world.importMFNodeFromString(-1, slab("floor", -0.85, "9 9 0.1", "0.30 0.22 0.15"))


def build_line():
    dots, faces, n = [], [], len(PATH)
    for i, (x, y) in enumerate(PATH):
        after, before = PATH[(i + 1) % n], PATH[i - 1]
        way = atan2(after[1] - before[1], after[0] - before[0])
        for side in (0.0095, -0.0095):  # the line is 19 mm wide
            dots.append(f"{x - side * sin(way):.4f} {y + side * cos(way):.4f} 0.0006")
        k = (i + 1) % n
        faces.append(f"{2 * i} {2 * i + 1} {2 * k + 1} {2 * k} -1")
    robot.getRoot().getField("children").importMFNodeFromString(-1, f"""Shape {{
      {look("1 1 1", 0.6, "0.8 0.8 0.8")} castShadows FALSE  geometry IndexedFaceSet {{
        coord Coordinate {{ point [ {", ".join(dots)} ] }}  coordIndex [ {" ".join(faces)} ] }} }}""")


# ---------- 3. the robot ----------
def block(x, y, z, size, colour, rough=0.4):
    return f"""Pose {{ translation {x} {y} {z}  children [ Shape {{
      {look(colour, rough)} geometry Box {{ size {size} }} }} ] }}"""


def disc(high, radius, colour, rough=0.4):
    return f"""Shape {{ {look(colour, rough)}
      geometry Cylinder {{ height {high} radius {radius} subdivision 48 }} }}"""


def wheel(name, y):
    return f"""HingeJoint {{
      jointParameters HingeJointParameters {{ axis 0 1 0  anchor 0 {y} 0 }}
      device [ RotationalMotor {{ name "{name}"  maxVelocity {TOP / WHEEL}  maxTorque {FORCE} }}
               PositionSensor {{ name "{name} counter" }} ]
      endPoint Solid {{ translation 0 {y} 0  rotation 1 0 0 {pi / 2}  name "{name}"
        contactMaterial "tyre"  physics Physics {{ density -1 mass 0.04 }}
        boundingObject Sphere {{ radius {WHEEL} subdivision 3 }}
        children [ {disc(0.025, WHEEL, "0.02 0.02 0.02", 0.9)} {disc(0.026, 0.023, COLOUR[BRAIN])}
          {disc(0.027, 0.006, "0.7 0.7 0.7")}
          Shape {{ {look("0.02 0.02 0.02")} geometry Box {{ size 0.04 0.006 0.0272 }} }}
          Shape {{ {look("0.02 0.02 0.02")} geometry Box {{ size 0.006 0.04 0.0272 }} }} ] }} }}"""


def build_robot():
    me = robot.getSelf()
    me.getField("boundingObject").importSFNodeFromString(
        "Pose { translation 0.035 0 0.005 children [ Box { size 0.17 0.11 0.02 } ] }")
    me.getField("physics").importSFNodeFromString(
        "Physics { density -1 mass 0.5 centerOfMass [ 0.025 0 -0.008 ] }")
    for part in (
            wheel("left", WIDE / 2), wheel("right", -WIDE / 2),
            block(0.039, 0, 0, "0.158 0.11 0.004", "0.02 0.02 0.025"),    # the board
            block(0, 0.036, -0.012, "0.03 0.05 0.022", "0.6 0.6 0.62", 0.3),    # two motors
            block(0, -0.036, -0.012, "0.03 0.05 0.022", "0.6 0.6 0.62", 0.3),
            block(0.02, 0, 0.014, "0.08 0.045 0.022", COLOUR[BRAIN]),    # the battery
            block(0.085, 0, 0.005, "0.03 0.03 0.005", "0.02 0.25 0.1"),    # the computer
            block(0.125, 0, 0.017, "0.018 0.11 0.004", "0.02 0.25 0.1"),    # the eyes
            block(0.116, 0, 0.008, "0.004 0.11 0.018", "0.02 0.25 0.1"),
            block(0.1, 0, -0.01, "0.022 0.022 0.018", "0.6 0.6 0.62", 0.3),    # holds the ball
            f"""Solid {{ translation 0.1 0 -0.024  name "ball"  contactMaterial "ball"
              children [ Shape {{ {look("0.8 0.8 0.8", 0.2)}
                geometry Sphere {{ radius 0.009 subdivision 3 }} }} ]
              boundingObject Sphere {{ radius 0.009 subdivision 3 }}
              physics Physics {{ density -1 mass 0.01 }} }}""",
            f"""Camera {{ name "eyes"  translation 0.13 0 0.012  rotation 0 1 0 {pi / 2}
              width {EYES}  height 1  fieldOfView 1.7  near 0.005  antiAliasing TRUE }}"""):
        me.getField("children").importMFNodeFromString(-1, part)
    random.seed(SEED)
    start = -random.randrange(8, 30)    # a little behind the start line
    (x, y), (x2, y2) = PATH[start], PATH[start + 1]
    me.getField("translation").setSFVec3f([x, y + random.uniform(-0.01, 0.01), WHEEL + 0.001])
    way = atan2(y2 - y, x2 - x) + random.uniform(-0.1, 0.1)
    me.getField("rotation").setSFRotation([0, 0, 1, way])


# ---------- 4. eyes and motors ----------
def find_line(eyes, last):
    """1 is far left, 0 is the middle, -1 is far right."""
    picture = eyes.getImage()
    light = [eyes.imageGetGray(picture, EYES, i, 0) for i in range(EYES)]
    light = [max(0, v - min(light) - 30) for v in light]
    if sum(light) < 30:
        return 1 if last > 0 else -1    # no line: it left on this side
    return sum(v * (1 - 2 * i / (EYES - 1)) for i, v in enumerate(light)) / sum(light)


def push(motor, want, now):
    """A real motor pushes less when it already turns fast."""
    want = max(-TOP, min(TOP, want))
    left = max(0, 1 - abs(now) / TOP) if abs(want) > abs(now) else 1
    motor.setAvailableTorque(FORCE * left)
    motor.setVelocity(want / WHEEL)


# ---------- 5. the race ----------
def drive():
    eyes = robot.getDevice("eyes")
    motors = [robot.getDevice(n) for n in ("left", "right")]
    counters = [robot.getDevice(n + " counter") for n in ("left", "right")]
    for device in [eyes] + counters:
        device.enable(STEP)
    for m in motors:
        m.setPosition(float("inf"))
        m.setVelocity(0)
    robot.step(200)
    old = [c.getValue() for c in counters]
    me = {"lap": -1, "metres": 0, "bend": 0, "notes": []}
    line, place, start = 0, len(PATH) - 40, 0
    while robot.step(STEP) != -1:
        line = find_line(eyes, line)
        new = [c.getValue() for c in counters]
        left, right = ((b - a) * WHEEL for a, b in zip(old, new))       # metres in this step
        old = new
        me["metres"] += (left + right) / 2
        me["bend"] = (right - left) / WIDE / max((left + right) / 2, 0.001)
        want = globals()[BRAIN](line, me)
        for m, w, now in zip(motors, want, (left, right)):
            push(m, w, now * 1000 / STEP)

        x, y, z = robot.getSelf().getPosition()         # the referee: the brains never see this
        place += min(range(-5, 45), key=lambda k: hypot(PATH[(place + k) % len(PATH)][0] - x,
                                                        PATH[(place + k) % len(PATH)][1] - y))
        off = hypot(PATH[place % len(PATH)][0] - x, PATH[place % len(PATH)][1] - y)
        if place >= len(PATH):
            place -= len(PATH)
            me["lap"], me["metres"] = me["lap"] + 1, 0
            if me["lap"]:
                print(f"{BRAIN} lap {me['lap']}: {robot.getTime() - start:.2f} seconds")
            start = robot.getTime()
        if off > 0.15 or robot.getTime() - start > 30:
            print("CRASH!" if off > 0.15 else "LOST!")
            break
        if me["lap"] == LAPS:
            print("FINISHED")
            for m in motors:
                m.setVelocity(0)
            break
    robot.step(3000)


# ---------- 6. the brains: where is the line? -> speed of the left and right wheel ----------
def simple(line, me):
    if line > 0:                        # the line is on the left
        return 0.3 * SPEED, SPEED
    return SPEED, 0.3 * SPEED


def smooth(line, me, speed=SPEED, extra=0):
    turn = P * line + extra             # far from the middle: turn more
    return speed * (1 - turn), speed * (1 + turn)


def racer(line, me):
    here = int(me["metres"] / NOTE)
    if me["lap"] < 1:                   # lap 1: go slowly, and write down every bend
        if me["lap"] == 0:
            me["notes"] += [me["bend"]] * (here + 1 - len(me["notes"]))
        return smooth(line, me, SPEED * SLOW)
    notes = me["notes"]
    if "map" not in me:                 # make the notes smooth
        me["map"] = [sum(notes[(i + k) % len(notes)] for k in range(-4, 5)) / 9
                     for i in range(len(notes))]
    bends, speed = me["map"], SPEED
    for ahead in range(80):             # look 1.6 metres ahead, further than the eyes can see
        bend = abs(bends[(here + ahead) % len(bends)])
        corner = GRIP / max(bend, 0.01)                         # speed in that corner, squared
        speed = min(speed, (corner + 2 * BRAKE * ahead * NOTE) ** 0.5)
    return smooth(line, me, speed, bends[(here + 2) % len(bends)] * WIDE / 2)


# ---------- 7. start ----------
if robot.getNumberOfDevices() == 0:     # first start: build everything, then start again
    build_world()
    build_line()
    build_robot()
    robot.step(STEP)
    robot.getSelf().restartController()
    robot.step(STEP)
else:
    drive()
