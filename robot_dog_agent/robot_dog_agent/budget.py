"""A number of requests or pictures that several threads share. Plain Python."""
import threading


class Budget:
    def __init__(self, limit):
        self.limit, self.used = limit, 0
        self._lock = threading.Lock()

    def spend(self):
        """True when one more may go out (and counts it)."""
        with self._lock:
            if self.used >= self.limit:
                return False
            self.used += 1
            return True

    def refund(self):
        """One that was counted did not go out."""
        with self._lock:
            self.used -= 1
