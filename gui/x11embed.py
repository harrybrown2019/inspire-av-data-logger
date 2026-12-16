"""Show run_bev.sh's OpenCV window inside the GUI (Road test > BEV cameras > View BEV).

The BEV window is moved into a frame of the GUI as soon as it opens, so it never floats on the
desktop, and handed back to the desktop when the GUI closes normally. If the GUI is killed hard,
the X server destroys that window but the BEV process keeps running (cameras and recording are not
affected); restart the BEV to get its window back.

Safety with GNOME (2026-12-13: an earlier version crashed mutter-x11-frames, after which no new
window could open):
  * find() takes the window from the window manager's client list. A plain tree search also
    matches GNOME's frame window, which carries the same title; moving that frame is what went
    wrong before.
  * embed() first withdraws the window the ICCCM way (unmap + synthetic UnmapNotify) and waits
    until the window manager has removed its frame, and only then reparents it.

Uses its own X connection (python-xlib), so an X error (a window that has just closed) raises
here or is ignored, and never takes Tk down.
"""
import time

from Xlib import X, display, error
from Xlib.protocol import event

BEV_TITLES = ("Three-camera detection + depth + fused BEV", "Three-camera fused BEV")


class X11:
    def __init__(self):
        self.d = display.Display()
        self.d.set_error_handler(lambda *a: None)      # async errors (window gone): ignore
        self.root = self.d.screen().root

    def win(self, wid):
        return self.d.create_resource_object("window", wid)

    def find(self, titles):
        """The application window whose title is one of `titles`, from the window manager's client
        list (_NET_CLIENT_LIST); never GNOME's frame window of the same title."""
        try:
            prop = self.root.get_full_property(self.d.intern_atom("_NET_CLIENT_LIST"), X.AnyPropertyType)
        except error.XError:
            prop = None
        for wid in (prop.value if prop else []):
            w = self.win(wid)
            try:
                if w.get_wm_name() in titles:
                    return w
            except error.XError:
                continue
        return None

    def alive(self, w):
        try:
            w.get_geometry()
            return True
        except error.XError:
            return False

    def parent_id(self, w):
        try:
            return w.query_tree().parent.id
        except error.XError:
            return None

    def size(self, w):
        g = w.get_geometry()
        return g.width, g.height

    def withdraw(self, w, timeout=2.0):
        """ICCCM withdraw, then wait until the window manager has let go (parent is the root)."""
        w.unmap()
        ev = event.UnmapNotify(window=w, event=self.root, from_configure=False)
        self.root.send_event(ev, event_mask=X.SubstructureRedirectMask | X.SubstructureNotifyMask)
        self.d.sync()
        end = time.time() + timeout
        while time.time() < end:
            if self.parent_id(w) == self.root.id:
                return True
            time.sleep(0.05)
        return False

    def embed(self, w, parent_wid):
        """Move a managed top-level window into parent_wid. False (window left alone) if the window
        manager did not let go of it."""
        try:
            if self.parent_id(w) != self.root.id and not self.withdraw(w):
                w.map()                                   # WM kept it: show it again where it was
                self.d.sync()
                return False
            w.reparent(self.win(parent_wid), 0, 0)
            w.map()
            self.d.sync()
            return True
        except error.XError:
            return False

    def release(self, w, x=60, y=60):
        """Give a window back to the desktop (the window manager manages it again)."""
        try:
            w.unmap()
            self.d.sync()
            w.reparent(self.root, x, y)
            w.map()
            self.d.sync()
        except error.XError:
            pass

    def place(self, w, x, y):
        try:
            w.configure(x=max(0, int(x)), y=max(0, int(y)))
            self.d.flush()
        except error.XError:
            pass

    def fit(self, w, x, y, width, height):
        """Move and resize an embedded window (its program scales its picture to the new size)."""
        try:
            w.configure(x=max(0, int(x)), y=max(0, int(y)), width=max(1, int(width)), height=max(1, int(height)))
            self.d.flush()
        except error.XError:
            pass

    def activate(self, w):
        """Ask the window manager to show, raise and focus `w` (EWMH _NET_ACTIVE_WINDOW)."""
        try:
            ev = event.ClientMessage(window=w, client_type=self.d.intern_atom("_NET_ACTIVE_WINDOW"),
                                     data=(32, [2, X.CurrentTime, 0, 0, 0]))
            self.root.send_event(ev, event_mask=X.SubstructureRedirectMask | X.SubstructureNotifyMask)
            self.d.flush()
        except error.XError:
            pass
