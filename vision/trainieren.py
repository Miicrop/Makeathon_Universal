"""YOLO-pose auf den gelabelten Aufnahmen trainieren -> modelle/teile_pose.pt (▶ starten).

Auf der CPU sehr langsam. Besser auf einem PC mit NVIDIA-GPU: Ordner vision/ (mit daten/aufnahmen und
daten/labels) dorthin kopieren, `pip install ultralytics`, `python trainieren.py`, danach
modelle/teile_pose.pt zurückkopieren.

    python trainieren.py 3      # andere Epochenzahl (z. B. kurzer Testlauf)
    python trainieren.py 200 modelle/teile_pose.pt   # vom bisherigen Modell aus weitertrainieren
"""
import random
import shutil
import sys

import kamera as km
import vision_config as config


def datensatz_bauen():
    """Gelabelte Aufnahmen -> daten/datensatz/{images,labels}/{train,val} (zufällig, reproduzierbar)."""
    paare = [(b, config.LABELS / f"{km.name_von(b)}.txt") for b in km.aufnahmen_im_ordner(config.AUFNAHMEN)]
    paare = [(b, l) for b, l in paare if l.exists() and l.read_text().strip()]   # leere = übersprungen
    if len(paare) < 5:
        raise SystemExit(f"Nur {len(paare)} gelabelte Bilder – erst mit labeln.py mehr labeln.")
    shutil.rmtree(config.DATENSATZ, ignore_errors=True)
    random.Random(42).shuffle(paare)
    n_val = max(2, int(len(paare) * config.VAL_ANTEIL))
    for teil, liste in (("val", paare[:n_val]), ("train", paare[n_val:])):
        (config.DATENSATZ / "images" / teil).mkdir(parents=True)
        (config.DATENSATZ / "labels" / teil).mkdir(parents=True)
        for bild, label in liste:
            name = km.name_von(bild)
            shutil.copy(bild, config.DATENSATZ / "images" / teil / f"{name}{bild.suffix}")
            shutil.copy(label, config.DATENSATZ / "labels" / teil / f"{name}.txt")
    teile = sum(len(l.read_text().splitlines()) for _, l in paare)
    print(f"{len(paare) - n_val} Training, {n_val} Prüfung, {teile} gelabelte Teile")
    yaml = config.DATENSATZ / "data.yaml"
    yaml.write_text(f"path: {config.DATENSATZ.as_posix()}\ntrain: images/train\nval: images/val\n"
                    f"kpt_shape: [3, 3]\nflip_idx: [0, 1, 2]\n"
                    # Toleranz der Punkte. Ohne Angabe nimmt YOLO 1/3 -> so großzügig, dass ein Punkt in der
                    # Boxmitte kaum bestraft wird. Zu streng (0.05) -> lernt sehr langsam.
                    f"kpt_oks_sigmas: [{config.KP_SIGMA}, {config.KP_SIGMA}, {config.KP_SIGMA}]\n"
                    f"names:\n  0: teil\n")
    return yaml


def main():
    from ultralytics import YOLO
    import torch

    epochen = int(sys.argv[1]) if len(sys.argv) > 1 else config.EPOCHEN
    basis = sys.argv[2] if len(sys.argv) > 2 else config.BASIS
    yaml = datensatz_bauen()
    geraet = 0 if torch.cuda.is_available() else "cpu"
    print(f"Training auf {'GPU ' + torch.cuda.get_device_name(0) if geraet == 0 else 'CPU (langsam)'} ...")
    laeufe = config.ORDNER / "modelle" / "laeufe"
    YOLO(basis).train(              # Basismodell wird beim ersten Mal aus dem Internet geladen
        data=str(yaml), epochs=epochen, imgsz=config.BILDGROESSE, batch=config.BATCH, device=geraet,
        fliplr=0.5, flipud=0.5,     # Draufsicht + spiegelsymmetrisches Teil -> Spiegeln erlaubt
        degrees=180,                # Teile liegen in jeder Richtung
        scale=0.2, mosaic=0.5,
        project=str(laeufe), name="teile", exist_ok=True,
        patience=100, workers=0 if geraet == "cpu" else 4, plots=True,
    )
    config.MODELL.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy(laeufe / "teile" / "weights" / "best.pt", config.MODELL)
    print(f"\nFertig: {config.MODELL}\nKurven und Beispielbilder: {laeufe / 'teile'}")


if __name__ == "__main__":
    main()
