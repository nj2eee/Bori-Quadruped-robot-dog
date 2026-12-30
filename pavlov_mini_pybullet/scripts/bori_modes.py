"""Simulation keyboard presets. Ctrl takes priority over Shift."""
from geometry_msgs.msg import Twist

RUN = .56


def velocity(x, y, turn, slow=False, fast=False):
    cmd = Twist()
    if slow:
        mode, forward, side, yaw = 'Slow', .08, .03, .25
    elif fast:
        mode, forward, side, yaw = 'Run', RUN, .09, .80
        # The straight-line benchmark does not qualify reverse or cornering at RUN.
        if x < 0 or y or turn:
            forward = .20
    else:
        mode, forward, side, yaw = 'Walk', .16, .07, .65
    cmd.linear.x = forward*x
    cmd.linear.y = side*y
    cmd.angular.z = yaw*turn
    return mode, cmd


class ForwardHold:
    """Confirm forward input in a focused Bullet window on X11/XWayland."""

    def __init__(self):
        import ctypes as c
        import os
        self.window = None
        self.display = None
        if not os.environ.get('DISPLAY'):
            return
        try:
            self.x = c.CDLL('libX11.so.6')
        except OSError:
            return
        self.x.XOpenDisplay.restype = c.c_void_p
        self.display = c.c_void_p(self.x.XOpenDisplay(None))
        if self.display:
            self.codes = [self.x.XKeysymToKeycode(self.display, c.c_ulong(sym))
                          for sym in (ord('w'), 0xff52)]  # XK_Up

    def confirmed(self, w, up):
        """Return None for unsupported displays, False on release or focus loss."""
        import ctypes as c
        if not self.display:
            return None
        focus, revert = c.c_ulong(), c.c_int()
        self.x.XGetInputFocus(self.display, c.byref(focus), c.byref(revert))
        if focus.value <= 1:
            return False
        if self.window is None:
            title = c.c_char_p()
            if not self.x.XFetchName(self.display, focus, c.byref(title)):
                return False
            try:
                if not (title.value or b'').startswith(b'Bullet Physics'):
                    return False
            finally:
                self.x.XFree(title)
            self.window = focus.value
        if self.window != focus.value:
            return False
        keys = (c.c_ubyte * 32)()
        if not self.x.XQueryKeymap(self.display, keys):
            return False
        return any(pressed and code and keys[code//8] & (1 << (code%8))
                   for pressed, code in zip((w, up), self.codes))

    def close(self):
        if self.display:
            self.x.XCloseDisplay(self.display)
            self.display = None
