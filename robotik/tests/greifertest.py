"""Greifertest über den Interpreter-Modus (Port 30020): Kann Python den Robotiq-Greifer schalten?

Unter PolyScope X ist der Robotiq-Socket (Port 63352) nicht erreichbar. Stattdessen läuft am Pendant ein
Programm, das die Robotiq-Funktionen kennt und im Interpreter-Modus auf Befehle wartet.

Vorbereitung am Pendant (neues Programm):
  1. Knoten „Gripper Activate“ (oder „Gripper Move“ -> offen) vom Robotiq-URCap einfügen – damit sind die
     Greiferfunktionen im Programm bekannt.
  2. Darunter einen Script-Knoten (Ausdruck/Zeile) mit:   interpreter_mode()
  3. Programm starten. Es bleibt im Interpreter-Modus stehen und wartet.

Start (im Projektordner):
    .\\.venv\\Scripts\\python robotik\\tests\\greifertest.py real
"""
import socket
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # robotik/ finden
from ur.robot import resolve_ip  # noqa: E402

PORT = 30020


class Interpreter:
    def __init__(self, ip):
        self.sock = socket.create_connection((ip, PORT), timeout=10)
        self.puffer = b""

    def senden(self, zeile, timeout=30):
        """Eine URScript-Anweisung senden; Antwort des Roboters ('ack: ...' oder 'discard: ...')."""
        self.sock.settimeout(timeout)
        self.sock.sendall((zeile.strip() + "\n").encode())
        while b"\n" not in self.puffer:
            daten = self.sock.recv(4096)
            if not daten:
                raise RuntimeError("Verbindung vom Roboter geschlossen")
            self.puffer += daten
        antwort, self.puffer = self.puffer.split(b"\n", 1)
        return antwort.decode(errors="replace").strip()

    def schliessen(self):
        self.sock.close()


def frage(text):
    return input(f"{text} [Enter = ja, n = nein] ").strip().lower() != "n"


def main():
    ip = resolve_ip()
    print(f"Roboter: {ip}, Interpreter-Port {PORT}")
    try:
        it = Interpreter(ip)
    except OSError as e:
        print(f"Keine Verbindung ({e}). Dienst „Interpreter Mode“ am Pendant freigegeben?")
        return

    print("\n1. Harmloser Befehl (Meldung am Pendant):")
    antwort = it.senden('textmsg("Hallo von Python")')
    print(f"   -> {antwort}")
    if antwort.startswith("discard"):
        print("   Läuft am Pendant ein Programm mit interpreter_mode()? (Sonst kommt 'discard'.)")
        return

    print("\n2. Greifer öffnen mit rq_open_and_wait()")
    if frage("   Senden? (Greifer öffnet)"):
        print(f"   -> {it.senden('rq_open_and_wait()')}")

    print("\n3. Greifer schließen mit rq_close_and_wait()")
    if frage("   Senden? (Greifer schließt – Finger weg!)"):
        print(f"   -> {it.senden('rq_close_and_wait()')}")

    # Zwischenpositionen (rq_move_and_wait_norm) funktionieren unter URCapX nicht – nur auf/zu.

    print("\nHat sich der Greifer bewegt? 'ack' = Befehl angenommen, 'discard' = Funktion unbekannt o. Ä.")
    it.senden("clear_interpreter()")
    if frage("Interpreter-Modus beenden (Pendant-Programm läuft dann zu Ende)?"):
        try:
            print(f"   -> {it.senden('end_interpreter()', timeout=5)}")
        except (OSError, RuntimeError):
            pass
    it.schliessen()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAbgebrochen.")
