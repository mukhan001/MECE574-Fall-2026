"""
rdk_compat.py - Import the RoboDK API in a version-independent way.

New RoboDK installs ship the 'robodk' package (robodk.robolink / robodk.robomath),
older ones ship 'robolink.py' + 'robodk.py'. Everything else imports from here.
"""
try:
    from robodk.robolink import *      # noqa: F401,F403  (RoboDK 5.5+)
    from robodk.robomath import *      # noqa: F401,F403
except ImportError:                    # pragma: no cover  (older RoboDK)
    from robolink import *             # noqa: F401,F403
    from robodk import *               # noqa: F401,F403
