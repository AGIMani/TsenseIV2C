"""Session-bound Manus input using the shared SDK connection."""
from copy import deepcopy
import time

from .metric_input import MetricInputRelay
from .manus_source import ManusSource, SOURCE


class ManusInputRelay(MetricInputRelay):
    def __init__(self, *, clock=time.monotonic, keep_alive=False, **options):
        # Track owns one SDK connection across browser/preview session changes.
        # Standalone relay users can still release the SDK on the last close.
        self.keep_alive = keep_alive
        super().__init__(ManusSource(clock=clock, **options), SOURCE, clock=clock,
            stale_after_ms=None, description=dict(transport='manus_sdk'))

    def consume(self, session, revision):
        # Only SDK snapshots may supply landmarks. Reuse a requested sample
        # when available, otherwise use the latest from the selected glove.
        with self.lock:
            channel = self._channel(session)
            current = self._snapshot(channel)
            item = channel['snapshots'].get(revision) if type(revision) is int else None
            if not item or not current['tracking'] or not item[0]['tracking']:
                return current
            saved, read_at = item
            if saved['raw_manus']['glove_id'] != current['raw_manus']['glove_id']:
                return current
            result = deepcopy(saved)
            result['age_ms'] += max(0., self.clock() - read_at) * 1000
            result['source_metadata']['age_ms'] = result['age_ms']
            return result
