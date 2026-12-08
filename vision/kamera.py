"""Kamera: Intel RealSense (Farbe + Tiefe) oder gespeicherte Aufnahmen aus einem Ordner.

    from kamera import Kamera
    with Kamera() as k:
        a = k.aufnahme()     # a.farbe (BGR), a.tiefe (mm, uint16, auf das Farbbild ausgerichtet), a.intr
        p = punkt_3d(640, 360, a.tiefe, a.intr)   # 3D-Punkt in mm im Kamerasystem

Kamerasystem (RealSense): x nach rechts, y nach unten, z in Blickrichtung.
Direkt starten (▶) zeigt das Live-Bild (Farbe | Tiefe).
"""
import json
import warnings
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

import vision_config as config


@dataclass
class Aufnahme:
    farbe: np.ndarray               # BGR
    tiefe: np.ndarray | None        # mm (uint16), 0 = keine Messung; None = keine Tiefe vorhanden
    intr: dict | None               # fx, fy, ppx, ppy, breite, hoehe
    name: str = ""


class Kamera:
    def __init__(self, quelle=None):
        quelle = config.KAMERA if quelle is None else quelle
        self.dateien = self.pipe = None
        if quelle == "realsense":
            self._realsense_oeffnen()
            return
        ordner = Path(quelle)
        if not ordner.is_dir():
            raise RuntimeError(f"Unbekannte Kamera-Quelle: {quelle}")
        self.dateien = aufnahmen_im_ordner(ordner)
        if not self.dateien:
            raise RuntimeError(f"Keine Bilder in {ordner}")
        self.i = 0
        print(f"Bildquelle: Ordner {ordner} ({len(self.dateien)} Aufnahmen)")

    # --- RealSense -----------------------------------------------------------
    def _realsense_oeffnen(self):
        import pyrealsense2 as rs
        self.rs = rs
        try:
            g = rs.context().query_devices()[0]
            name = g.get_info(rs.camera_info.name)
            seriennr = g.get_info(rs.camera_info.serial_number)
            usb = g.get_info(rs.camera_info.usb_type_descriptor) \
                if g.supports(rs.camera_info.usb_type_descriptor) else "?"
        except (RuntimeError, IndexError):
            raise RuntimeError("Keine RealSense gefunden. Kabel/USB-Port prüfen und den RealSense Viewer "
                               "schließen (er belegt die Kamera).") from None
        fps = config.FPS
        if not usb.startswith("3"):
            fps = min(fps, 6)
            print(f"WARNUNG: Kamera hängt an USB {usb} -> nur {fps} fps. Besser USB-3-Port/Kabel nehmen.")
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_device(seriennr)
        cfg.enable_stream(rs.stream.depth, config.BREITE, config.HOEHE, rs.format.z16, fps)
        cfg.enable_stream(rs.stream.color, config.BREITE, config.HOEHE, rs.format.bgr8, fps)
        try:
            profil = self.pipe.start(cfg)
        except RuntimeError as e:
            raise RuntimeError(f"RealSense lässt sich nicht starten ({e}). USB-3-Port/Kabel? "
                               "RealSense Viewer geschlossen?") from None
        print(f"Kamera: {name}, USB {usb}")
        sensor = profil.get_device().first_depth_sensor()
        self.skala_mm = sensor.get_depth_scale() * 1000
        def setzen(option, wert, text):
            """Kameraoption setzen; die RealSense lehnt das direkt nach dem Start manchmal ab -> neu versuchen."""
            for _ in range(5):
                try:
                    sensor.set_option(option, wert)
                    return
                except RuntimeError:
                    time.sleep(0.3)
            print(f"WARNUNG: {text} ließ sich nicht setzen (läuft mit Standardwert weiter).")

        if config.PRESET and sensor.supports(rs.option.visual_preset):
            for i in range(int(sensor.get_option_range(rs.option.visual_preset).max) + 1):
                if sensor.get_option_value_description(rs.option.visual_preset, i) == config.PRESET:
                    setzen(rs.option.visual_preset, i, f"Preset {config.PRESET}")
        if config.LASER_MAX and sensor.supports(rs.option.laser_power):
            setzen(rs.option.laser_power, sensor.get_option_range(rs.option.laser_power).max, "Laserleistung")
        self.ausrichten = rs.align(rs.stream.color)
        self.raeumlich = rs.spatial_filter()      # kantenerhaltend glätten
        i = profil.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.intr = {"fx": i.fx, "fy": i.fy, "ppx": i.ppx, "ppy": i.ppy, "breite": i.width, "hoehe": i.height}
        for _ in range(30):   # Belichtung einregeln lassen
            self.pipe.wait_for_frames()
        print(f"RealSense offen: {config.BREITE}x{config.HOEHE} @ {fps} fps, Preset {config.PRESET}")

    def _frame(self):
        fs = self.ausrichten.process(self.pipe.wait_for_frames())
        d = self.raeumlich.process(fs.get_depth_frame())
        farbe = np.asanyarray(fs.get_color_frame().get_data()).copy()
        tiefe = np.asanyarray(d.get_data()).astype(np.float32) * self.skala_mm
        return farbe, tiefe

    def bild(self):
        """Schnelles Einzelbild (für die Live-Ansicht), Tiefe ungemittelt."""
        if self.dateien is not None:
            return self.aufnahme()
        farbe, tiefe = self._frame()
        return Aufnahme(farbe, tiefe.astype(np.uint16), self.intr)

    def aufnahme(self):
        """Aufnahme für Auswertung/Speichern: Tiefe = Median über config.MITTELN Bilder (0 = ignoriert)."""
        if self.dateien is not None:
            a = laden(self.dateien[self.i % len(self.dateien)])
            self.i += 1
            return a
        stapel, farbe = [], None
        for _ in range(config.MITTELN):
            farbe, t = self._frame()
            t[t == 0] = np.nan
            stapel.append(t)
        with warnings.catch_warnings():   # Pixel ganz ohne Tiefe -> 0, ohne Warnung
            warnings.simplefilter("ignore", RuntimeWarning)
            tiefe = np.nan_to_num(np.nanmedian(np.stack(stapel), axis=0), nan=0.0)
        return Aufnahme(farbe, tiefe.astype(np.uint16), self.intr, time.strftime("%Y%m%d_%H%M%S"))

    def schliessen(self):
        if self.pipe is not None:
            self.pipe.stop()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.schliessen()


# --- Aufnahmen speichern / laden ---------------------------------------------
def aufnahmen_im_ordner(ordner):
    """Farbbilder im Ordner: <name>_farbe.png aus aufnehmen.py, aber auch beliebige .png/.jpg (ohne Tiefe)."""
    return sorted(p for p in Path(ordner).iterdir()
                  if p.suffix.lower() in (".png", ".jpg", ".jpeg") and not p.stem.endswith("_tiefe"))


def name_von(pfad):
    stem = Path(pfad).stem
    return stem[:-6] if stem.endswith("_farbe") else stem


def speichern(a, ordner=None):
    ordner = Path(ordner or config.AUFNAHMEN)
    ordner.mkdir(parents=True, exist_ok=True)
    name = a.name or time.strftime("%Y%m%d_%H%M%S")
    while (ordner / f"{name}_farbe.png").exists():
        name += "b"
    cv2.imwrite(str(ordner / f"{name}_farbe.png"), a.farbe)
    if a.tiefe is not None:
        cv2.imwrite(str(ordner / f"{name}_tiefe.png"), a.tiefe)
    (ordner / f"{name}_meta.json").write_text(json.dumps({"intr": a.intr}, indent=2))
    return name


def laden(farb_pfad):
    farb_pfad = Path(farb_pfad)
    name = name_von(farb_pfad)
    tiefe_pfad = farb_pfad.with_name(f"{name}_tiefe.png")
    meta_pfad = farb_pfad.with_name(f"{name}_meta.json")
    tiefe = cv2.imread(str(tiefe_pfad), cv2.IMREAD_UNCHANGED) if tiefe_pfad.exists() else None
    intr = json.loads(meta_pfad.read_text())["intr"] if meta_pfad.exists() else None
    return Aufnahme(cv2.imread(str(farb_pfad)), tiefe, intr, name)


# --- 3D ----------------------------------------------------------------------
def tiefe_bei(tiefe, u, v, r=4):
    """Median der gültigen Tiefe (mm) im Fenster um (u, v); None, wenn dort nichts gemessen wurde."""
    if tiefe is None:
        return None
    h, w = tiefe.shape
    u, v = int(round(u)), int(round(v))
    fenster = tiefe[max(0, v - r):min(h, v + r + 1), max(0, u - r):min(w, u + r + 1)]
    gueltig = fenster[fenster > 0]
    return float(np.median(gueltig)) if gueltig.size >= 3 else None


def deprojizieren(u, v, z, intr):
    """Pixel (u, v) + Tiefe z (mm) -> 3D-Punkt (mm) im Kamerasystem (Lochkamera; D435-Farbbild ist
    praktisch verzeichnungsfrei)."""
    return np.array([(u - intr["ppx"]) / intr["fx"] * z, (v - intr["ppy"]) / intr["fy"] * z, z])


def punkt_3d(u, v, tiefe, intr, r=4):
    if intr is None:
        return None
    z = tiefe_bei(tiefe, u, v, r)
    return None if z is None else deprojizieren(u, v, z, intr)


# --- Kistenboden im Bild -------------------------------------------------------
def bereich(form):
    """Kistenboden als (x0, y0, x1, y1) in Pixeln. Ohne bereich.json: ganzes Bild mit 5 % Rand."""
    h, w = form[:2]
    if config.BEREICH_DATEI.exists():
        r = json.loads(config.BEREICH_DATEI.read_text())   # relativ gespeichert
        return int(r["x0"] * w), int(r["y0"] * h), int(r["x1"] * w), int(r["y1"] * h)
    return int(0.05 * w), int(0.05 * h), int(0.95 * w), int(0.95 * h)


def bereich_speichern(x0, y0, x1, y1, form):
    h, w = form[:2]
    config.BEREICH_DATEI.parent.mkdir(parents=True, exist_ok=True)
    config.BEREICH_DATEI.write_text(json.dumps({"x0": x0 / w, "y0": y0 / h, "x1": x1 / w, "y1": y1 / h}))


# --- Anzeige -----------------------------------------------------------------
def tiefe_farbig(tiefe, form):
    if tiefe is None:
        return np.zeros((*form[:2], 3), np.uint8)
    gueltig = tiefe[tiefe > 0]
    if gueltig.size == 0:
        return np.zeros((*tiefe.shape, 3), np.uint8)
    lo, hi = np.percentile(gueltig, [2, 98])
    norm = np.clip((tiefe.astype(np.float32) - lo) / max(1.0, hi - lo) * 255, 0, 255).astype(np.uint8)
    bunt = cv2.applyColorMap(255 - norm, cv2.COLORMAP_TURBO)   # nah = rot, fern = blau
    bunt[tiefe == 0] = 0
    return bunt


def anzeigen(fenster, bild, max_breite=1600, max_hoehe=900):
    """Bild verkleinert anzeigen. Gibt den Skalierungsfaktor zurück."""
    f = min(1.0, max_breite / bild.shape[1], max_hoehe / bild.shape[0])
    cv2.imshow(fenster, cv2.resize(bild, None, fx=f, fy=f) if f < 1 else bild)
    return f


if __name__ == "__main__":
    with Kamera() as k:
        print("Live-Bild (Farbe | Tiefe) – q oder Esc beendet.")
        while True:
            a = k.bild()
            anzeigen("Kamera", np.hstack([a.farbe, tiefe_farbig(a.tiefe, a.farbe.shape)]))
            if cv2.waitKey(1 if k.dateien is None else 500) & 0xFF in (ord("q"), 27):
                break
    cv2.destroyAllWindows()
