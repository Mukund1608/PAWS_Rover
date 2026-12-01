"""Persistent search sightings and the exact JPEG used for inference."""
import json
import math
import sqlite3
from contextlib import closing
from datetime import datetime, timezone


class Sightings:
    def __init__(self, path):
        self.path = path
        path.parent.mkdir(parents=True, exist_ok=True)
        with closing(sqlite3.connect(path)) as db, db:
            db.execute("CREATE TABLE IF NOT EXISTS sightings (id INTEGER PRIMARY KEY AUTOINCREMENT, details TEXT NOT NULL, photo BLOB NOT NULL)")

    def save(self, animal, confidence, search, photo):
        details = dict(animal=animal, confidence=confidence,
                       time=datetime.now(timezone.utc).isoformat(),
                       position=search['position'], yaw=search['yaw'], plan=search['plan'],
                       distance_m=math.hypot(*search['position']))
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("INSERT INTO sightings(details, photo) VALUES (?, ?)", (json.dumps(details), photo))
            db.execute("DELETE FROM sightings WHERE id IN (SELECT id FROM sightings ORDER BY id DESC LIMIT -1 OFFSET 50)")

    def list(self):
        with closing(sqlite3.connect(self.path)) as db:
            rows = db.execute("SELECT id, details FROM sightings ORDER BY id DESC")
            return [dict(id=key, **json.loads(details)) for key, details in rows]

    def photo(self, key):
        with closing(sqlite3.connect(self.path)) as db:
            row = db.execute("SELECT photo FROM sightings WHERE id = ?", (key,)).fetchone()
            return row[0] if row else None
