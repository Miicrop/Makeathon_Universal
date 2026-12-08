# PolyScope-Programm + Python

Für den Fall, dass der Roboter **am Pendant** programmiert wird und Python nur Infos liefert
(z. B. Vision). Python bewegt den Roboter dabei nicht.

> Achtung: Während ein PolyScope-Programm läuft, **nicht** die Teach-GUI oder ein Programm mit
> `Robot()` starten. Das übernimmt den Roboter und beendet das Pendant-Programm.
> Erlaubt ist nur `PolyScopeBridge` (liest/schreibt Register und I/Os).

## Ablauf
1. Am Laptop `programme/beispiel_polyscope_vision.py` mit ▶ starten. Es läuft dauerhaft.
2. Am Pendant ein Programm bauen, das an der passenden Stelle die Anfrage stellt
   (Inhalt von `vision_anfrage.script`).
3. Danach stehen in PolyScope die Variablen `slot1` … `slot4` bereit:
   Was die Zahlen bedeuten, legt `vision_auswerten()` im Python-Skript fest.
   Damit z. B. per `If slot1 == 2` verzweigen oder bei `-1` anhalten.

## Script am Pendant einbinden
- **Variante A:** Datei per USB-Stick auf den Roboter kopieren und dann
  *Programm → Erweitert → Script → Datei* wählen.
- **Variante B:** *Script → Zeile* bzw. Zuweisungs-Knoten von Hand anlegen:
  1. `write_output_integer_register(12, 1)`
  2. *Warten* bis Ausdruck `read_input_integer_register(18) == 1`
  3. Zuweisungen `slot1 := read_input_integer_register(19)` … `slot4 := read_input_integer_register(22)`
  4. `write_output_integer_register(12, 0)`
  5. *Warten* bis Ausdruck `read_input_integer_register(18) == 0`

## Register-Übersicht

| Richtung          | Python                 | PolyScope                                      |
|-------------------|------------------------|------------------------------------------------|
| Python → PolyScope | `b.send_int(slot, v)`   | `read_input_integer_register(18 + slot)`, slot 0..4 |
| Python → PolyScope | `b.send_float(slot, v)` | `read_input_float_register(18 + slot)`, slot 0..4   |
| PolyScope → Python | `b.read_int(slot)`      | `write_output_integer_register(12 + slot, v)`, slot 0..7 |
| PolyScope → Python | `b.read_float(slot)`    | `write_output_float_register(12 + slot, v)`, slot 0..7   |

`serve()` nutzt Slot 0 in beiden Richtungen für das Frage-Antwort-Spiel. Die Ergebnis-Ints
liegen ab Slot 1, die Floats ab Slot 0.

## Interpreter-Programm für Bin-Picking

Für `programme/bin_picking_programm.py` fährt **Python**, das Pendant-Programm stellt nur den Kanal bereit:

1. Knoten „Gripper Activate“ (Robotiq-URCap) – macht `rq_open_and_wait()` / `rq_close_and_wait()` bekannt
2. Script-Knoten (Zeile): `interpreter_mode()`
3. Programm starten. Python verbindet sich auf Port 30020 und schickt `movej`, `movel`, Greiferbefehle.

Fertig-Meldungen laufen über `write_output_integer_register(19, …)` – nicht gleichzeitig mit der
`PolyScopeBridge` verwenden. Test: `tests/interpretertest.py real`.
