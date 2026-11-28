"""Session-local, expiring, single-use plans; never replayed after restart."""
import uuid
from bright2.contracts import CapabilityError

PLAN_TTL_S = 60.

class PlanStore:
    def __init__(self, clock):
        self.clock = clock
        self._plans = {}

    def clear(self):
        self._plans.clear()

    def issue(self, plan, revision):
        token = 'p-' + uuid.uuid4().hex
        plan.update(revision=revision, expires=self.clock() + PLAN_TTL_S)
        self._plans[token] = plan
        return token

    def consume(self, token, revision):
        plan = self._plans.pop(token, None)
        if plan is None or plan['revision'] != revision or self.clock() > plan['expires']:
            raise CapabilityError('PLAN_INVALID', 'Unknown, consumed, superseded or expired plan; replan')
        return plan
