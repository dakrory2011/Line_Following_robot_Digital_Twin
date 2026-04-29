#!/usr/bin/env python3
"""
realTimePlotter.py

Real-time dashboard for a mobile robot (x, y, theta) using PyQtGraph.

API:
    rtp = RealTimePlotter(buffer_size=1000, update_frequency=5, angle_in_degrees=False)
    rtp.update_data(t, x, y, theta)
    rtp.close()
"""
from __future__ import annotations
import sys
from collections import deque
from typing import Deque
import numpy as np

# Qt binding: try PyQt6 first, fall back to PySide6
try:
    from PyQt6 import QtWidgets, QtCore
except ModuleNotFoundError:
    from PySide6 import QtWidgets, QtCore  # type: ignore

import pyqtgraph as pg

pg.setConfigOption('background', 'w')
pg.setConfigOption('foreground', 'k')


class RealTimePlotter:
    """
    Real-time plotter for robot state.

    Parameters
    ----------
    buffer_size : int
        Max samples to keep in sliding window.
    update_frequency : int
        Redraw every N calls to update_data.
    angle_in_degrees : bool
        If True, interpret incoming theta as degrees.
    """

    def __init__(self, buffer_size: int = 1000, update_frequency: int = 5, angle_in_degrees: bool = False):
        self.buffer_size: int = buffer_size
        self.update_frequency: int = update_frequency
        self._update_counter: int = 0
        self.angle_in_degrees = angle_in_degrees

        # FIFOs
        self.t_buf: Deque[float] = deque(maxlen=buffer_size)
        self.x_buf: Deque[float] = deque(maxlen=buffer_size)
        self.y_buf: Deque[float] = deque(maxlen=buffer_size)
        self.theta_buf: Deque[float] = deque(maxlen=buffer_size)

        # Qt app
        self._app = (QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv))
        pg.setConfigOptions(antialias=True)

        # Build layout: 2x2
        self.win = pg.GraphicsLayoutWidget(title="Real-Time Robot Monitor")
        self.win.resize(1100, 800)

        # 1) X vs Time
        self.win.addLabel("<b>x (m) vs Time (s)</b>", row=0, col=0)
        self.x_plot = self.win.addPlot(row=1, col=0)
        self.x_plot.setLabel('bottom', 'Time', units='s')
        self.x_plot.setLabel('left', 'x', units='m')
        self.curve_x = self.x_plot.plot(pen=pg.mkPen(width=2))

        # 2) Y vs Time
        self.win.addLabel("<b>y (m) vs Time (s)</b>", row=0, col=1)
        self.y_plot = self.win.addPlot(row=1, col=1)
        self.y_plot.setLabel('bottom', 'Time', units='s')
        self.y_plot.setLabel('left', 'y', units='m')
        self.curve_y = self.y_plot.plot(pen=pg.mkPen(width=2, style=QtCore.Qt.PenStyle.DashLine))

        # 3) Theta vs Time
        self.win.addLabel("<b>θ vs Time</b>", row=2, col=0)
        self.theta_plot = self.win.addPlot(row=3, col=0)
        self.theta_plot.setLabel('bottom', 'Time', units='s')
        self.theta_plot.setLabel('left', 'theta', units='rad' if not self.angle_in_degrees else 'deg')
        self.curve_theta = self.theta_plot.plot(pen=pg.mkPen('r', width=2))

        # 4) XY trajectory with orientation
        self.win.addLabel("<b>Trajectory (x, y)</b>", row=2, col=1)
        self.traj_plot = self.win.addPlot(row=3, col=1)
        self.traj_plot.setLabel('bottom', 'x', units='m')
        self.traj_plot.setLabel('left', 'y', units='m')
        self.traj_plot.setAspectLocked(False)
        self.curve_traj = self.traj_plot.plot(pen=pg.mkPen('b', width=1.5))
        # orientation marker (arrow): use two lines (rod) and a triangle marker (cart orientation)
        self.orient_line = self.traj_plot.plot(pen=pg.mkPen('k', width=2))
        self.orient_cart = self.traj_plot.plot(pen=None, symbol='t', symbolBrush='k', symbolSize=12)

        # show non-blocking
        self.win.show()
        self._app.processEvents()

    def update_data(self, t: float, x: float, y: float, theta: float) -> None:
        """
        Push one sample and refresh every update_frequency calls.

        theta: radians by default unless angle_in_degrees=True
        """
        if self.angle_in_degrees:
            theta = np.deg2rad(theta)

        self.t_buf.append(float(t))
        self.x_buf.append(float(x))
        self.y_buf.append(float(y))
        self.theta_buf.append(float(theta))

        self._update_counter += 1
        if self._update_counter >= self.update_frequency:
            self._update_counter = 0
            self._redraw()

    def close(self) -> None:
        self.win.close()

    # Helpers
    def _deque_to_ndarray(self, dq: Deque[float]) -> np.ndarray:
        return np.fromiter(dq, dtype=float, count=len(dq))

    def _redraw(self) -> None:
        t_arr = self._deque_to_ndarray(self.t_buf)
        x_arr = self._deque_to_ndarray(self.x_buf)
        y_arr = self._deque_to_ndarray(self.y_buf)
        th_arr = self._deque_to_ndarray(self.theta_buf)

        # update time plots
        if t_arr.size:
            self.curve_x.setData(t_arr, x_arr)
            self.curve_y.setData(t_arr, y_arr)
            self.curve_theta.setData(t_arr, th_arr)

        # update trajectory
        if x_arr.size:
            self.curve_traj.setData(x_arr, y_arr)
            # orientation marker uses last sample
            x = x_arr[-1]
            y = y_arr[-1]
            th = th_arr[-1] if th_arr.size else 0.0
            L = 0.3  # length of orientation arrow
            x2 = x + np.cos(th) * L
            y2 = y + np.sin(th) * L
            # line from (x,y) to (x2,y2)
            self.orient_line.setData([x, x2], [y, y2])
            # cart symbol at (x,y)
            self.orient_cart.setData([x], [y])

            # auto-pan if cart near edges
            xrng = self.traj_plot.viewRange()[0]
            yrng = self.traj_plot.viewRange()[1]
            xmin, xmax = xrng
            ymin, ymax = yrng
            padx = max(1.0, (xmax - xmin) * 0.2)
            pady = max(1.0, (ymax - ymin) * 0.2)
            if (x < xmin + 0.05*(xmax - xmin)) or (x > xmax - 0.05*(xmax - xmin)):
                self.traj_plot.setXRange(x - padx, x + padx, padding=0)
            if (y < ymin + 0.05*(ymax - ymin)) or (y > ymax - 0.05*(ymax - ymin)):
                self.traj_plot.setYRange(y - pady, y + pady, padding=0)

        # let Qt process events (non-blocking)
        self._app.processEvents()


# Example usage (local test)
if __name__ == "__main__":
    import math, time
    rtp = RealTimePlotter(buffer_size=1000, update_frequency=2)
    t = 0.0
    dt = 0.01
    try:
        while t < 20.0:
            x = 0.8 * math.cos(0.5 * t)
            y = 0.5 * math.sin(0.7 * t)
            th = 0.5 * math.sin(1.3 * t)  # radians
            rtp.update_data(t, x, y, th)
            t += dt
            time.sleep(dt)
    finally:
        rtp.close()