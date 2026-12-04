"""Ein-/Ausgänge des Roboters (Schaltschrank + Tool-Flansch) und Register zu PolyScope.

Wird von Robot und PolyScopeBridge gemeinsam genutzt. Voraussetzung: self.rr (RTDEReceive)
und self._get_io() (liefert RTDEIOInterface).

Nummerierung wie am Pendant:
    Standard-Ausgänge/-Eingänge 0..7 (Schaltschrank, digital_out[0..7] / digital_in[0..7])
    Tool-Ausgänge/-Eingänge     0..1 (Flansch, tool_out[0..1] / tool_in[0..1])
    Analogeingänge              0..1 (Schaltschrank, Spannung oder Strom je nach Einstellung)
"""
import time

TOOL_OFFSET = 16  # Tool-I/Os liegen in den RTDE-Bitmasken ab Bit 16

# Register für den Datenaustausch mit einem PolyScope-Programm (Grenzen von ur_rtde vorgegeben)
TO_POLYSCOPE_FIRST = 18     # Python schreibt -> PolyScope liest mit read_input_..._register(18..22)
TO_POLYSCOPE_COUNT = 5
FROM_POLYSCOPE_FIRST = 12   # PolyScope schreibt write_output_..._register(12..19) -> Python liest
FROM_POLYSCOPE_COUNT = 8


class RobotIO:
    # --- digitale Ausgänge --------------------------------------------------
    def set_output(self, pin, on):
        """Standard-Ausgang 0..7 (Schaltschrank) setzen."""
        self._get_io().setStandardDigitalOut(pin, bool(on))

    def set_tool_output(self, pin, on):
        """Tool-Ausgang 0..1 (Flansch) setzen."""
        self._get_io().setToolDigitalOut(pin, bool(on))

    def get_output(self, pin):
        return self.rr.getDigitalOutState(pin)

    def get_tool_output(self, pin):
        return self.rr.getDigitalOutState(TOOL_OFFSET + pin)

    # --- digitale Eingänge --------------------------------------------------
    def get_input(self, pin):
        """Standard-Eingang 0..7 lesen -> True/False."""
        return self.rr.getDigitalInState(pin)

    def get_tool_input(self, pin):
        """Tool-Eingang 0..1 lesen -> True/False."""
        return self.rr.getDigitalInState(TOOL_OFFSET + pin)

    def wait_for_input(self, pin, value=True, timeout=None, tool=False):
        """Warten, bis ein Eingang den Wert hat (z. B. Sensor löst aus).
        Gibt True zurück, oder False bei Timeout (Sekunden)."""
        read = self.get_tool_input if tool else self.get_input
        start = time.time()
        while read(pin) != value:
            if timeout is not None and time.time() - start > timeout:
                return False
            time.sleep(0.01)
        return True

    # --- analog -------------------------------------------------------------
    def get_analog_input(self, n):
        """Analogeingang 0 oder 1 (V bzw. mA, je nach Einstellung am Pendant)."""
        return self.rr.getStandardAnalogInput0() if n == 0 else self.rr.getStandardAnalogInput1()

    # --- Register: Datenaustausch mit einem PolyScope-Programm -----------------
    # "slot" ist eine einfache Nummer ab 0, die Umrechnung auf Registernummern passiert hier.
    def send_int(self, slot, value):
        """An PolyScope: dort lesbar mit read_input_integer_register(18 + slot), slot 0..4."""
        self._check_slot(slot, TO_POLYSCOPE_COUNT)
        self._get_io().setInputIntRegister(TO_POLYSCOPE_FIRST + slot, int(value))

    def send_float(self, slot, value):
        """An PolyScope: dort lesbar mit read_input_float_register(18 + slot), slot 0..4."""
        self._check_slot(slot, TO_POLYSCOPE_COUNT)
        self._get_io().setInputDoubleRegister(TO_POLYSCOPE_FIRST + slot, float(value))

    def read_int(self, slot):
        """Von PolyScope: dort geschrieben mit write_output_integer_register(12 + slot, x), slot 0..7."""
        self._check_slot(slot, FROM_POLYSCOPE_COUNT)
        return self.rr.getOutputIntRegister(FROM_POLYSCOPE_FIRST + slot)

    def read_float(self, slot):
        """Von PolyScope: dort geschrieben mit write_output_float_register(12 + slot, x), slot 0..7."""
        self._check_slot(slot, FROM_POLYSCOPE_COUNT)
        return self.rr.getOutputDoubleRegister(FROM_POLYSCOPE_FIRST + slot)

    def wait_for_int(self, slot, value, timeout=None):
        """Warten, bis PolyScope in read_int(slot) den Wert schreibt. False bei Timeout."""
        start = time.time()
        while self.read_int(slot) != value:
            if timeout is not None and time.time() - start > timeout:
                return False
            time.sleep(0.01)
        return True

    @staticmethod
    def _check_slot(slot, count):
        if not 0 <= slot < count:
            raise ValueError(f"slot muss 0..{count - 1} sein, nicht {slot}")
