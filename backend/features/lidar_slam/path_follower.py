"""One drawn path sent to Nav2's FollowPath action. No ROS imports, so it is testable.

Nav2 fixes the end of a path in the odom frame when it receives it. The worker
therefore submits the same path again when localization moves map -> odom. Each
submit replaces the previous action goal, whose ABORTED result must be ignored.
"""


class PathFollower:
    def __init__(self, send, report, state_name):
        self.send = send                # () -> future of a goal handle
        self.report = report            # (state, text)
        self.state_name = state_name    # action status -> state name
        self.active = True
        self.handle = None
        self.pending = False
        self.ended = None               # how the current goal ended while an update was pending

    def submit(self):
        if not self.active or self.pending:
            return False
        self.pending = True
        self.send().add_done_callback(self._response)
        return True

    def _response(self, future):
        self.pending = False
        try:
            handle = future.result()
        except Exception as exc:
            if self.active and (self.handle is None or self.ended):
                self._finish(self.ended or 'REJECTED', str(exc))
            return
        if not self.active:             # cancelled or finished while waiting: never leave it running
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            if self.handle is None or self.ended:
                self._finish(self.ended or 'REJECTED', 'Path rejected by controller_server')
            return                      # only the update was refused; the current goal still runs
        self.handle = handle
        self.ended = None
        self.report('ACTIVE', '')
        handle.get_result_async().add_done_callback(lambda f: self._result(f, handle))

    def _result(self, future, handle):
        if not self.active:
            return
        try:
            state = self.state_name(future.result().status)
        except Exception as exc:
            self._finish('LOST', str(exc))
            return
        if state == 'SUCCEEDED':
            newer = self.handle if self.handle is not handle else None
            self._finish(state, '')
            if newer is not None:
                newer.cancel_goal_async()
        elif handle is self.handle:
            if self.pending:
                self.ended = state      # replaced by the update, or really ended: its answer decides
            else:
                self._finish(state, 'the path could not be followed (obstacle ahead or no progress)')

    def _finish(self, state, text):
        self.active = False
        self.report(state, text)

    def cancel(self):
        self.active = False
        if self.handle is not None:
            self.handle.cancel_goal_async()
