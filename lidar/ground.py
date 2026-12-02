"""Boden und Tische aus dem Höhenmesser (DISTANCE_SENSOR nach unten).

Der Höhenmesser misst den Abstand zur Fläche direkt unter der Drohne. Fliegt die
Drohne über einen Tisch, wird dieser Abstand schlagartig um die Tischhöhe kürzer.
So schnell kann die Drohne nicht steigen oder sinken -> ein Sprung zwischen zwei
Scans größer als GROUND_STEP ist eine Kante: die Fläche unter der Drohne ist um den
Sprung höher (oder tiefer) geworden, die Drohne selbst ist auf gleicher Höhe geblieben.

GroundTracker liefert daraus pro Scan
  - die Höhe des LiDARs über dem Boden beim Start (bleibt über dem Tisch richtig,
    vorher wäre die ganze 3D-Schicht um die Tischhöhe nach unten gerutscht)
  - die Höhe der Fläche unter der Drohne (0 = Boden, ~0,75 = Tisch)
GroundMap trägt diese Flächenhöhe an der Position der Drohne in eine Karte ein
und findet zusammenhängende erhöhte Flächen (Tische, Kisten, ...).

Startfläche:
  - Der Höhenmesser kennt nur Abstände, keine absolute Höhe. Die Startfläche gilt zuerst
    als Boden. Fliegt die Drohne später über eine tiefere Fläche, wird diese zum Boden und
    alle Höhen werden nachträglich verschoben (3D-Schichten auf ±5 cm genau).
  - Ist die Starthöhe bekannt: main.py --start-hoehe 0.75 (dann keine Automatik).

Grenzen:
  - Höhenmesser mit breitem Messfleck (z. B. VL53L1X, 27°) gleiten über die Kante
    statt zu springen - dann wird die Kante nur teilweise oder gar nicht erkannt.
    Gut geeignet sind schmale Strahlen (TF-Luna, TFmini, LightWare).
  - Erkannt wird nur, worüber die Drohne geflogen ist.
"""
import csv

import cv2
import numpy as np

from config import *  # noqa: F401,F403
from slam import sensor_height, vertical_range


class GroundTracker:
    """start_height = Höhe der Startfläche über dem Boden (z. B. 0.75 bei Start vom Tisch).
    None = automatisch: Startfläche gilt zunächst als Boden. Fliegt die Drohne später über
    eine tiefere Fläche (mind. GROUND_CONFIRM Scans lang), ist das der Boden - dann steht
    in last_shift, um wie viel alle bisherigen Höhen nach oben verschoben werden müssen."""

    def __init__(self, start_height=None):
        self.auto = start_height is None
        self.ground = start_height or 0.0   # Höhe der Fläche unter der Drohne über dem Boden
        self.prev = None           # (t, senkrechter Abstand) der letzten Messung
        self.n_edges = 0           # erkannte Kanten
        self.low = 0               # so viele Scans in Folge über einer Fläche unter dem Boden
        self.last_shift = 0.0      # beim letzten update: Boden neu festgelegt, Höhen + last_shift
        self.total_shift = 0.0     # = Höhe der Startfläche (automatisch ermittelt)

    def update(self, t, sens):
        """-> (LiDAR-Höhe über dem Boden | None, Flächenhöhe unter der Drohne | None)."""
        self.last_shift = 0.0
        r = vertical_range(sens)
        if r is None:                            # kein Höhenmesser: EKF-Höhe, keine Bodeninfo
            return sensor_height(sens), None
        if self.prev is not None:
            dt, dr = t - self.prev[0], r - self.prev[1]
            if 0.0 <= dt <= GROUND_MAX_GAP and abs(dr) > GROUND_STEP:
                self.ground -= dr                # Abstand kürzer -> Fläche höher
                if abs(self.ground) < GROUND_SNAP:
                    self.ground = 0.0            # zurück auf dem Boden: kleine Reste verwerfen
                self.n_edges += 1
        self.prev = (t, r)
        if self.auto and -OBJECT_MAX_H < self.ground < -GROUND_SNAP:   # tiefer als der "Boden"
            self.low += 1
            if self.low >= GROUND_CONFIRM:       # kein einzelner Ausreißer: das ist der Boden
                self.last_shift = -self.ground
                self.total_shift += self.last_shift
                self.ground = 0.0
                self.low = 0
        else:
            self.low = 0
        return self.ground + r + LIDAR_ABOVE_RANGEFINDER, self.ground


class GroundMap:
    """Höhe der Fläche unter der Drohne, gemittelt pro Zelle (gleiches Raster wie die 2D-Karte)."""

    def __init__(self):
        self.res = RESOLUTION
        self.n = int(round(MAP_SIZE_M / RESOLUTION))
        self.origin = -MAP_SIZE_M / 2.0
        self.sum = np.zeros((self.n, self.n), np.float32)
        self.cnt = np.zeros((self.n, self.n), np.int32)
        k = int(np.ceil(GROUND_FOOTPRINT / self.res))
        oy, ox = np.mgrid[-k:k + 1, -k:k + 1]
        disk = np.hypot(ox, oy) * self.res <= GROUND_FOOTPRINT + 1e-9
        self.offs = np.column_stack((ox[disk], oy[disk]))

    def add(self, xy, elev):
        if elev is None or not (-0.3 < elev < OBJECT_MAX_H):    # Ausreißer (z. B. Messfehler)
            return
        c = np.floor((np.asarray(xy[:2]) - self.origin) / self.res).astype(int) + self.offs
        c = c[(c[:, 0] >= 0) & (c[:, 0] < self.n) & (c[:, 1] >= 0) & (c[:, 1] < self.n)]
        self.sum[c[:, 1], c[:, 0]] += elev
        self.cnt[c[:, 1], c[:, 0]] += 1

    def shift(self, dz):
        """Boden neu festgelegt: alle eingetragenen Höhen um dz verschieben."""
        self.sum += dz * self.cnt

    def elevation(self):
        with np.errstate(invalid="ignore", divide="ignore"):
            return np.where(self.cnt > 0, self.sum / np.maximum(self.cnt, 1), np.nan)

    def raised(self):
        """Zellen, die höher als OBJECT_MIN_H über dem Boden liegen (Zeile = y)."""
        e = self.elevation()
        return np.nan_to_num(e, nan=0.0) > OBJECT_MIN_H

    def objects(self):
        """Zusammenhängende erhöhte Flächen -> Liste von dicts (x, y, hoehe, breite, laenge, flaeche)."""
        e = self.elevation()
        raised = self.raised()
        # Mehrere Überflüge über denselben Tisch liegen als Streifen nebeneinander:
        # Streifen mit weniger als OBJECT_MERGE_DIST Abstand gehören zu einem Objekt.
        k = max(1, int(round(OBJECT_MERGE_DIST / 2 / self.res)))
        grown = cv2.dilate(raised.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1,) * 2))
        n, lab = cv2.connectedComponents(grown, connectivity=8)
        out = []
        for i in range(1, n):
            ys, xs = np.nonzero((lab == i) & raised)
            area = len(xs) * self.res ** 2
            if area < OBJECT_MIN_AREA:
                continue
            out.append({
                "x": self.origin + (xs.mean() + 0.5) * self.res,
                "y": self.origin + (ys.mean() + 0.5) * self.res,
                "hoehe": float(np.median(e[ys, xs])),
                "breite": (xs.max() - xs.min() + 1) * self.res,     # in x
                "laenge": (ys.max() - ys.min() + 1) * self.res,     # in y
                "flaeche": area,
            })
        return sorted(out, key=lambda o: -o["flaeche"])

    def floor_points(self, grid, step=2):
        """3D-Punkte des Bodens: freie Zellen der 2D-Karte und alle überflogenen Zellen.
        z = gemessene Flächenhöhe, sonst 0. Jede step-te Zelle (Standard 10 cm)."""
        e = self.elevation()
        mask = (grid.L < FLOOR_FREE_LOGODDS) | (self.cnt > 0)
        sub = np.zeros_like(mask)
        sub[::step, ::step] = True
        ys, xs = np.nonzero(mask & sub)
        z = np.nan_to_num(e[ys, xs], nan=0.0)
        return np.column_stack(((xs + 0.5) * self.res + self.origin,
                                (ys + 0.5) * self.res + self.origin, z))

    def save(self, prefix, grid):
        """_boden.png (Karte, überflogene Flächen nach Höhe eingefärbt) und _objekte.csv."""
        if not self.cnt.any():
            return []
        known = (np.abs(grid.L) >= 0.05) | (self.cnt > 0)
        ys, xs = np.nonzero(known)
        m = 20
        y0, y1 = max(ys.min() - m, 0), min(ys.max() + m + 1, self.n)
        x0, x1 = max(xs.min() - m, 0), min(xs.max() + m + 1, self.n)
        img = cv2.cvtColor(grid.image(grid.L[y0:y1, x0:x1]), cv2.COLOR_GRAY2BGR)
        e = self.elevation()[y0:y1, x0:x1]
        has = np.isfinite(e)
        col = cv2.applyColorMap((np.clip(np.nan_to_num(e), 0, 1.5) / 1.5 * 255).astype(np.uint8),
                                cv2.COLORMAP_TURBO)
        img[np.flipud(has)] = np.flipud(col)[np.flipud(has)]   # Bild: y nach oben
        cv2.imwrite(prefix + "_boden.png", img)

        objs = self.objects()
        with open(prefix + "_objekte.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["x", "y", "hoehe", "breite", "laenge", "flaeche"])
            for o in objs:
                w.writerow([f"{o[k]:.3f}" for k in ("x", "y", "hoehe", "breite", "laenge", "flaeche")])
        print(f"Boden: {prefix}_boden.png, {len(objs)} erhöhte Fläche(n) -> {prefix}_objekte.csv")
        for o in objs:
            print(f"  Objekt bei ({o['x']:.2f}, {o['y']:.2f}) m: {o['hoehe']:.2f} m hoch, "
                  f"ca. {o['breite']:.2f} x {o['laenge']:.2f} m überflogen")
        return objs
