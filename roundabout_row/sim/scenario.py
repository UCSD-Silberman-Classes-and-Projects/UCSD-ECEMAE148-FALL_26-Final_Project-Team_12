"""Run the roundabout scenario with the real controller, headless or in a window.

    python -m roundabout_row.sim.scenario --minutes 20 --driver random
    python -m roundabout_row.sim.scenario --view          # drive the human car with the arrow keys
"""
from __future__ import annotations

import argparse
import math
from dataclasses import replace
from typing import Optional

from ..core import DONE, ControllerConfig, Perception, RightOfWayController, Ring, scan_to_xy
from .world import World

PHYSICS_HZ, CONTROL_HZ, SCAN_HZ = 120, 20, 10


class Scenario:
    def __init__(self, exit_name: str = "left", driver: str = "random", human_speed: float = 1.0,
                 cfg: Optional[ControllerConfig] = None, seed: int = 0, gap_model=None):
        self.world = World(exit_name=exit_name, seed=seed)
        cfg = cfg or ControllerConfig()
        # the sim car's own T_clear, the way you would measure it on the real car
        t_clear = math.ceil(self.world.t_clear(cfg.cruise, cfg.accel) * 10) / 10
        self.cfg = replace(cfg, t_clear=t_clear)
        self.ctrl = RightOfWayController(self.cfg, Ring(), gap_model)
        self.world.human.random = driver == "random"
        self.world.human.target = human_speed
        self.speed_cmd = 0.0
        self.ticks = 0
        self.last = None

    def step(self) -> None:
        w = self.world
        self.ticks += 1
        if self.ticks % (PHYSICS_HZ // CONTROL_HZ) == 0:
            scan_xy = None
            if self.ticks % (PHYSICS_HZ // SCAN_HZ) == 0:
                ranges, a0, inc = w.scan()
                scan_xy = scan_to_xy(ranges, a0, inc)
            if w.respawn_at is None:
                self.last = self.ctrl.step(Perception(t=w.t, scan_xy=scan_xy, centroid=0.0,
                                                      yield_line=w.yield_line_row(), exit_mark=w.exit_mark_row()))
                self.speed_cmd = self.last.speed
                if self.last.note:
                    w.events.append(f"t={w.t:.1f}s {self.last.state}: {self.last.note}")
        spawned = w.step(1.0 / PHYSICS_HZ, self.speed_cmd, controller_done=self.ctrl.state == DONE)
        if spawned:
            self.ctrl.reset(w.t)
            self.speed_cmd = 0.8

    def run(self, seconds: float) -> None:
        for _ in range(int(seconds * PHYSICS_HZ)):
            self.step()

    def summary(self) -> dict:
        s = self.world.stats
        return {"entries": s.entries, "collisions": s.collisions, "made_human_brake": s.violations,
                "stuck_in_ring": s.stuck, "avg_wait_s": round(sum(s.waits) / len(s.waits), 2) if s.waits else None,
                "t_clear_s": self.cfg.t_clear, "margin_s": self.cfg.margin}


def view(sc: Scenario):
    """Matplotlib window: up/down change the human car's target speed, space stops it, r toggles random."""
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.patches import Circle, Polygon, Wedge

    from .world import CAR_L, CAR_W, R_IN, R_OUT

    w = sc.world
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_aspect("equal")
    ax.set_xlim(-2.8, 2.8)
    ax.set_ylim(-2.8, 2.8)
    ax.add_patch(Circle((0, 0), R_OUT, color="#2b3452"))
    ax.add_patch(Circle((0, 0), R_IN, color="#1d2540"))
    ax.add_patch(Wedge((0, 0), R_OUT, -115, -65, width=R_OUT - R_IN, color="#d9702f", alpha=0.3))
    ax.plot(w.path.xy[:, 0], w.path.xy[:, 1], color="#999", lw=0.8, ls="--")
    human = Polygon([[0, 0]], color="#8db6e6")
    ego = Polygon([[0, 0]], color="#d9702f")
    ax.add_patch(human)
    ax.add_patch(ego)
    text = ax.text(-2.7, 2.6, "", va="top", family="monospace", fontsize=9)

    def corners(x, y, h):
        c, s = math.cos(h), math.sin(h)
        return [(x + c * u - s * v, y + s * u + c * v) for u, v in
                ((CAR_L / 2, CAR_W / 2), (-CAR_L / 2, CAR_W / 2), (-CAR_L / 2, -CAR_W / 2), (CAR_L / 2, -CAR_W / 2))]

    def on_key(ev):
        h = w.human
        if ev.key == "up":
            h.random, h.target = False, min(2.0, h.target + 0.2)
        elif ev.key == "down":
            h.random, h.target = False, max(0.0, h.target - 0.2)
        elif ev.key == " ":
            h.random, h.target = False, 0.0
        elif ev.key == "r":
            h.random = not h.random

    def frame(_):
        for _ in range(PHYSICS_HZ // 30):
            sc.step()
        human.set_xy(corners(*w.human_pose()))
        ego.set_xy(corners(*w.ego_pose()) if w.respawn_at is None else [[9, 9]])
        st = sc.last
        gap = "-"
        if st is not None and st.estimate is not None and st.go is not None:
            g = st.estimate.gap_s(sc.ctrl.ring)
            gap = "inf" if g == float("inf") else f"{g:.1f} s"
        s = w.stats
        text.set_text(f"state {sc.ctrl.state:<8} gap {gap:>7}  need {sc.cfg.t_clear + sc.cfg.margin:.1f} s\n"
                      f"human {w.human.v:.2f} m/s ({'random' if w.human.random else 'keys'})\n"
                      f"entries {s.entries}  collisions {s.collisions}  made human brake {s.violations}")
        return human, ego, text

    fig.canvas.mpl_connect("key_press_event", on_key)
    anim = FuncAnimation(fig, frame, interval=33, blit=False, cache_frame_data=False)
    plt.show()
    return anim


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--driver", choices=["random", "steady"], default="random")
    ap.add_argument("--human-speed", type=float, default=1.0, help="m/s, for --driver steady")
    ap.add_argument("--exit", choices=["right", "top", "left"], default="left")
    ap.add_argument("--margin", type=float, default=0.5)
    ap.add_argument("--headway", type=float, default=0.8)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--view", action="store_true")
    a = ap.parse_args(argv)
    cfg = ControllerConfig(margin=a.margin, headway=a.headway)
    sc = Scenario(a.exit, a.driver, a.human_speed, cfg, a.seed)
    if a.view:
        view(sc)
        return
    sc.run(a.minutes * 60)
    for line in sc.world.events[-8:]:
        print(line)
    print(sc.summary())


if __name__ == "__main__":
    main()
