"""Session-local, single-use plans without time expiry; never replayed after restart."""
import uuid
from bright2.contracts import CapabilityError

class PlanStore:
    def __init__(self, clock):
        self.clock = clock
        self._plans = {}

    def clear(self):
        self._plans.clear()

    def issue(self, plan, revision):
        token = 'p-' + uuid.uuid4().hex
        plan.update(revision=revision, issued_at=self.clock())
        self._plans[token] = plan
        return token

    def consume(self, token, revision):
        plan = self._plans.pop(token, None)
        if plan is None or plan['revision'] != revision:
            raise CapabilityError('PLAN_INVALID', 'Unknown, consumed or superseded plan; replan')
        return plan
