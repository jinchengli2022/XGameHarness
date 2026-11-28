"""Opt-in EX001 adapter. Vendor imports are deferred until a real client runs."""
import logging
import time
import uuid

from bright2.adapters.wallx.protocol import GateClosed
from bright2.adapters.wallx.protocol import ManualGate
from bright2.adapters.wallx.trajectory import execution_prefix

logger = logging.getLogger(__name__)


def adapt_sync_client(base, options):
    if options is None:
        return base  # Normal sessions use the exact original class and loop.
    if base.__name__ != "EX001Client" or base.__module__ != "x2robot_client.ex001_client":
        raise ValueError("manual profile requires the reviewed EX001 x86 synchronous client")
    return type("Bright2ManualEX001Client", (ManualSyncMixin, base),
                {"_bright2_options": options})


class ManualSyncMixin:
    def _bright2_cancelled(self):
        return self.action_terminator or self.remote_control or self._destroyed

    def execute_model(self):
        """One permit -> fresh observation -> one API attempt -> configured prefix.

        The original collector, inference telemetry and checked executor remain
        responsible for camera/state conversion, public codec and hardware safety.
        Human wait time is outside inference timing. No automatic API retries.
        """
        if self._bright2_cancelled():
            return
        self._bright2_operator_closed = False
        self._control_loop_active.set()
        original_retries = self.max_retries
        self.max_retries = 1
        options = self._bright2_options
        gate = ManualGate(options.socket_path, self._bright2_cancelled,
                          execute_steps=options.execute_steps, prediction_steps=options.prediction_steps)
        try:
            with gate:
                try:
                    logger.info("BRIGHT2 manual mode waiting for terminal at %s", options.socket_path)
                    while not self._bright2_cancelled():
                        step = gate.next_step()
                        if step is None:
                            self._bright2_operator_closed = True
                            break
                        instruction, reset_history = step
                        gate.check_operator()
                        if not self.set_instruction(instruction, source="bright2_manual"):
                            raise ValueError("client rejected instruction")
                        # No observations are taken until the operator grants a step.
                        self._maybe_apply_interpolate_multiplier()
                        epoch = self._control_epoch
                        inputs = self._collect_sensor_data_checked()
                        if self._bright2_cancelled() or epoch != self._control_epoch:
                            raise GateClosed("control changed while collecting observation")
                        if self._instruction_text_from_inputs(inputs) != instruction:
                            raise ValueError("instruction changed outside the manual terminal")
                        if reset_history:
                            inputs = dict(inputs, reset_history=True)
                        request_id = "bright2-" + uuid.uuid4().hex
                        self._publish_model_io_input(inputs, request_id)
                        gate.check_operator()
                        request_epoch = self.client.connection_epoch
                        outputs = self._inference_with_retry(inputs)
                        if self.client.connection_epoch != request_epoch:
                            raise GateClosed("model connection changed; discard old result")
                        # Vendor only acknowledges its *automatic* reset. An explicit
                        # /new on the first request must not cause another automatic
                        # reset on the next request in the same connection epoch.
                        if reset_history:
                            self.client._public_history_reset_done_epoch = request_epoch
                        self._latency_response_wall_ns = time.time_ns()
                        self._latency_first_command_pending = True
                        self._latency_control_period.reset()
                        self._publish_model_io_output(outputs, request_id)
                        # Validate the entire returned chunk, including the discarded tail.
                        prefix = execution_prefix(outputs,
                                                  prediction_steps=options.prediction_steps,
                                                  execute_steps=options.execute_steps)
                        gate.check_operator()
                        if not self._execute_actions_checked(prefix, expected_control_epoch=epoch):
                            raise GateClosed("execution cancelled by control transition")
                        if self._bright2_cancelled() or epoch != self._control_epoch:
                            raise GateClosed("execution interrupted by control transition")
                        gate.complete(reset_applied=reset_history)
                finally:
                    # Pause/reset while the dispatcher publisher is still alive.
                    # EX001.safe_stop() destroys it and belongs to CLOSE only.
                    # Complete this barrier BEFORE the gate tells the launcher
                    # to exit; STOP/CLOSE then serialize under the state lock.
                    if not self._bright2_cancelled():
                        self._bright2_operator_closed = True
                        self.pause_for_remote_control()
        except GateClosed:
            logger.info("BRIGHT2 manual gate closed; no further model requests")
        finally:
            self.max_retries = original_retries
            self._control_loop_active.clear()
