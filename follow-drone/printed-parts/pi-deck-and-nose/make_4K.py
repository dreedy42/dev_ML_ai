"""Option 4K: 4I's generative deck and front pads + the stress study's camera holder (ribs behind the rails, web on the
radar side, 2.6 mm lips). Run in this folder: python make_4K.py
It writes stl/superseded/Option 4K.stl, because check_opts.py keeps stl/ for the nose on the drone model (4G)."""
import sys, runpy, pathlib, io, contextlib
HERE = pathlib.Path(__file__).resolve().parent
with contextlib.redirect_stdout(io.StringIO()):
    g = runpy.run_path(str(HERE / "make_4I.py"), run_name="__main__")
import nose_opts as NO
from nose_opts import lbox
import deck_nose as B


class _Gen4K(g["_Gen4I"]):
    CAM_FR = 2.6
    RIB, RIB_W, WEB = 5.0, 3.0, 2.5

    def face_part(self):
        f = super().face_part()
        hw = B.CAM_BOARD[0] / 2
        T = self.t_face
        g_out = self.Y_CAM + hw + self.CAM_SIDE
        RN = self.CAM_SLOT + self.CAM_FR
        u_top = B.U_RADAR - B.RADAR[1] / 2 - B.RAIL
        f = f.union(lbox(-T, RN, g_out, self.Y_END + self.WEB, self.U_BOT - self.BAR_H, u_top + 0.01))
        w = hw - self.CAM_LEDGE
        ub = self.U_BOT - self.BAR_H
        yl, yr, r0 = self.Y_FACE[0], self.Y_END + self.WEB, -T - self.RIB
        f = f.union(lbox(r0, -T + 0.01, yl, min(yl + self.RIB_W, self.Y_CAM - w), ub, -0.5))
        f = f.union(lbox(r0, -T + 0.01, max(yr - self.RIB_W, self.Y_CAM + w), yr, ub, -0.5))
        return f.union(lbox(r0, -T + 0.01, yl, yr, ub, self.U_BOT))


NO.OPTIONS[:] = [d for d in NO.OPTIONS if d.key != "4K"]
NO.OPTIONS.append(_Gen4K("4K", "4I deck and front pads, ribbed camera holder, web on the radar side", deck="x", trim=True))
if __name__ == "__main__":
    sys.argv = ["check_opts.py", "4K"]
    runpy.run_path(str(HERE / "check_opts.py"), run_name="__main__")
