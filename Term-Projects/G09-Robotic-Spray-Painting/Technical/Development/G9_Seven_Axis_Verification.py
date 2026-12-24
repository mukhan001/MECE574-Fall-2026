
from robodk.robolink import *

RDK = Robolink()
RDK.setRunMode(RUNMODE_SIMULATE)

robot = RDK.Item("UR10", ITEM_TYPE_ROBOT)
positioner = RDK.Item("KUKA KP1-V 500")

assert robot.Valid(), "Robot not found"
assert positioner.Valid(), "Positioner not found"

print("=" * 50)
print("G9 - SEVEN AXIS VERIFICATION")
print("=" * 50)

q = robot.Joints().list()

print("Number of axes:", len(q))
print("Initial joints:", q)

assert len(q) == 7, "Synchronization failed"

q_start = q.copy()
q_start[6] = 0

q_test = q_start.copy()
q_test[0] += 10
q_test[6] = 30

robot.MoveJ(q_start)
robot.MoveJ(q_test)

actual = robot.Joints().list()

print("Commanded joints:", q_test)
print("Actual joints:", actual)
print("Positioner joints:", positioner.Joints().list())

error = max(abs(a-b) for a, b in zip(actual, q_test))

print("Maximum joint error:", error)

if error < 0.01:
    print("SEVEN AXIS MOTION: PASS")
else:
    print("SEVEN AXIS MOTION: FAIL")

robot.MoveJ(q_start)

print("Robot base pose:")
print(robot.Parent().PoseAbs())

print("Positioner base pose:")
print(positioner.Parent().PoseAbs())

print("=" * 50)
print("TEST COMPLETED")

