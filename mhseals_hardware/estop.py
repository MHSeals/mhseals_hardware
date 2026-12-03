"""E-stop: the RC stop-channel edge, the operator's ``~/estop`` or a stalled heartbeat cuts
ESC power through the thruster group's power pin (tether). Losing RC never cuts: the mux falls through and the command
timeout brings neutral.

ROS-free and clock-injected. The edge is the command_mux rule itself
(``Arbitration.update_rc``), built once from the config's ``mux_section``, the
same one the mux reads, so the two never disagree on the stop or mode channel. The cut
latches until ``clear()`` (the driver's ``~/clear``, ``astro estop clear``): it powers the ESCs
again at neutral, and refuses only while the stop switch is still down.
"""

from mhseals_hardware.command_arbitration import Arbitration, mux_section


class RemoteEstop:
    """Watch RC frames; on the stop edge cut the power pin, go neutral, and latch.

    ``group`` is the claimed thruster group (tether GroupHandle): ``safe()`` and ``power``."""

    def __init__(self, group, config, enabled=True):
        self.group = group
        self.enabled = bool(enabled)
        self.rule = Arbitration.from_config(mux_section(config))
        self.cause = None
        self.since_ns = None

    @property
    def latched(self):
        return self.cause is not None

    def rc(self, channels, now, wall_ns):
        """Feed one RC frame; True when this frame cut the power."""
        edge = self.rule.update_rc(list(channels), now)
        if edge and self.enabled and not self.latched:
            self.cut('rc-stop', wall_ns)
            return True
        return False

    def trip(self, cause, now, wall_ns):
        """A cut not from RC (the operator, a stalled heartbeat); always armed.
        An earlier cut keeps its cause. True when this call cut the power."""
        if self.latched:
            return False
        self.cut(cause, wall_ns)
        return True

    def cut(self, cause, wall_ns):
        """Power off first, then neutral; latch even if a write fails, then re-raise."""
        self.cause, self.since_ns = cause, wall_ns
        power = self.group.power
        error = None
        if power is not None and power.held:
            try:
                power.write(False)
            except Exception as failure:
                error = failure
        try:
            self.group.safe()
        except Exception as failure:
            error = error or failure
        if error is not None:
            raise error

    def clear(self):
        """``(ok, message)``: re-power the ESCs at neutral, unless the stop switch is still down."""
        if self.rule.stop_since is not None:
            return False, 'refused: flip the stop switch back up'
        if not self.latched:
            return True, 'not latched'
        self.group.safe()
        power = self.group.power
        if power is not None and power.held:
            power.write(True)
        cause, self.cause, self.since_ns = self.cause, None, None
        return True, f'cleared ({cause}); ESCs powered at neutral'

    def state(self):
        """For the driver ~/status: whether the cut is armed, and the latch."""
        return {'enabled': self.enabled, 'latched': self.latched,
                'cause': self.cause or '', 'since_ns': self.since_ns}
