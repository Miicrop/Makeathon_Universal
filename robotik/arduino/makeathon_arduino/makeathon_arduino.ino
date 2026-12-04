// Makeathon-Arduino: einfache Textbefehle über USB (115200 Baud), eine Antwortzeile pro Befehl.
// Gegenstück in Python: robotik/ur/arduino.py
//
//   PING            -> PONG
//   OUT <pin> <0|1> -> OK        digitalen Ausgang setzen (z. B. Relais für Elektromagnet)
//   IN <pin>        -> 0|1       digitalen Eingang lesen (mit Pull-up: offen = 1)
//   AIN <pin>       -> 0..1023   Analogeingang A<pin> lesen
//
// Eigene Befehle unten bei "hier eigene Befehle" ergänzen.

void setup() {
  Serial.begin(115200);
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  // in Befehl + bis zu zwei Zahlen zerlegen
  int s1 = line.indexOf(' ');
  String cmd = s1 < 0 ? line : line.substring(0, s1);
  String rest = s1 < 0 ? "" : line.substring(s1 + 1);
  int s2 = rest.indexOf(' ');
  int a = rest.length() ? rest.substring(0, s2 < 0 ? rest.length() : s2).toInt() : -1;
  int b = s2 < 0 ? -1 : rest.substring(s2 + 1).toInt();
  cmd.toUpperCase();

  if (cmd == "PING") {
    Serial.println("PONG");
  } else if (cmd == "OUT" && a >= 0 && (b == 0 || b == 1)) {
    pinMode(a, OUTPUT);
    digitalWrite(a, b ? HIGH : LOW);
    Serial.println("OK");
  } else if (cmd == "IN" && a >= 0) {
    pinMode(a, INPUT_PULLUP);
    Serial.println(digitalRead(a));
  } else if (cmd == "AIN" && a >= 0) {
    Serial.println(analogRead(A0 + a));
  }
  // --- hier eigene Befehle, z. B.:
  // else if (cmd == "SERVO") { meinServo.write(a); Serial.println("OK"); }
  else {
    Serial.print("ERR unbekannt: ");
    Serial.println(line);
  }
}
