"""Serial, exclusive journal for the continuous supervisor."""
import json
import threading


class MissionJournal:
    def __init__(self, path):
        self._stream = path.open("x", encoding="utf-8", buffering=1)
        self._lock = threading.Lock()
        self._sequence = 0

    def append(self, row):
        with self._lock:
            encoded = json.dumps({**row, "journal_sequence": self._sequence})
            self._stream.write(encoded + "\n")
            self._stream.flush()
            self._sequence += 1
            return encoded

    def close(self):
        with self._lock:
            self._stream.close()
