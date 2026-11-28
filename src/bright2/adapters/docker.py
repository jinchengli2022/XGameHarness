"""Host command adapter. Arguments are arrays, never user-interpolated shell."""
import subprocess
from bright2.contracts import CapabilityError

def run(command, *, input=None, timeout=30, check=True):
    completed = subprocess.run(command, input=input, capture_output=True, timeout=timeout)
    if check and completed.returncode:
        raise CapabilityError("HOST_COMMAND_FAILED", "Host/container command failed; no raw stderr is forwarded",
                              data={"program": command[0], "exit_code": completed.returncode})
    return completed
