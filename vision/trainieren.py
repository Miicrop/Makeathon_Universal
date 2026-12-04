"""KI trainieren: Terminal-Ausschnitte (daten/klassen/{plus,minus,leer}) -> modelle/terminal.pt

Mit ▶ starten. Läuft auf CPU (Laptop) in wenigen Minuten, mit NVIDIA-GPU deutlich schneller.
Mehr Durchläufe/größere Bilder: EPOCHEN / BILDGROESSE unten ändern.
"""
import random
import shutil

import vision_config as config

EPOCHEN = 30
BILDGROESSE = 128     # Ausschnitte werden auf diese Größe skaliert (Pixel)
VAL_ANTEIL = 0.2      # Anteil der Bilder, der nur zum Prüfen genutzt wird
BASIS = config.ORDNER / "modelle" / "yolo11n-cls.pt"   # vortrainiertes Startmodell

SPLIT = config.DATEN / "split"


def aufteilen():
    """daten/klassen -> daten/split/{train,val}/<klasse> (zufällig, reproduzierbar)."""
    shutil.rmtree(SPLIT, ignore_errors=True)
    rnd = random.Random(42)
    for k in config.KLASSEN:
        bilder = sorted((config.KLASSEN_ORDNER / k).glob("*.png"))
        if not bilder:
            print(f"  Klasse '{k}': keine Bilder – wird ausgelassen")
            continue
        rnd.shuffle(bilder)
        n_val = max(1, int(len(bilder) * VAL_ANTEIL))
        for teil, liste in (("val", bilder[:n_val]), ("train", bilder[n_val:] or bilder[:1])):
            ziel = SPLIT / teil / k
            ziel.mkdir(parents=True, exist_ok=True)
            for b in liste:
                shutil.copy(b, ziel / b.name)
        print(f"  Klasse '{k}': {len(bilder) - n_val} Training, {n_val} Prüfung")


def main():
    from ultralytics import YOLO
    import torch

    print("Daten aufteilen ...")
    aufteilen()
    geraet = 0 if torch.cuda.is_available() else "cpu"
    print(f"Training auf {'GPU' if geraet == 0 else 'CPU'} ...")

    BASIS.parent.mkdir(parents=True, exist_ok=True)
    if not BASIS.exists():  # einmalig aus dem Internet laden (vor dem Makeathon erledigen!)
        YOLO("yolo11n-cls.pt")
        shutil.move("yolo11n-cls.pt", BASIS)
    modell = YOLO(str(BASIS))
    modell.train(
        data=str(SPLIT), epochs=EPOCHEN, imgsz=BILDGROESSE, device=geraet,
        fliplr=0.0,        # NICHT spiegeln: Ausschnitte sind schon einheitlich ausgerichtet
        erasing=0.0,       # keine Bereiche ausradieren (könnte genau das Terminal treffen)
        project=str(config.ORDNER / "modelle" / "laeufe"), name="terminal", exist_ok=True,
        workers=0, verbose=False, plots=False,
    )
    bestes = config.ORDNER / "modelle" / "laeufe" / "terminal" / "weights" / "best.pt"
    shutil.copy(bestes, config.MODELL)
    genauigkeit = YOLO(str(config.MODELL)).val(data=str(SPLIT), imgsz=BILDGROESSE, device=geraet,
                                              workers=0, verbose=False, plots=False).top1
    print(f"\nFertig: {config.MODELL}\nGenauigkeit auf den Prüfbildern: {genauigkeit:.1%}")


if __name__ == "__main__":
    main()
