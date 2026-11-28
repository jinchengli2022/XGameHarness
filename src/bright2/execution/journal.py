"""Durable request records. Caller serializes access with the session lock."""
from pathlib import Path
from bright2.contracts import atomic_json
from bright2.contracts import identifier

class RequestJournal:
    def __init__(self, work):
        self.directory = Path(work) / 'requests'
        self.records = {}

    def save(self, request_id, record):
        identifier(request_id)
        atomic_json(self.directory / (request_id + '.json'), record)
        self.records[request_id] = record

    def lookup(self, request_id):
        identifier(request_id)
        return self.records.get(request_id)
