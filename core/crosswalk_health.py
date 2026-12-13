"""Full-route vision lifecycle: asynchronous results, one latched failure per run."""
class CrosswalkHealth:
    def __init__(self, now, startup_timeout=45., result_timeout=3.):
        self.state='WARMUP';self.started=now;self.last_capture=None
        self.startup_timeout=startup_timeout;self.result_timeout=result_timeout
        self.failure=None;self.failed_at=None

    def fail(self, reason, now):
        if self.state=='DISABLED':return
        self.state='DISABLED';self.failure=str(reason);self.failed_at=now

    def observe(self, message, accepted, now):
        if self.state=='DISABLED':return
        if message.get('error'):
            self.fail(message['error'],now)
        elif accepted:
            self.state='ACTIVE';self.last_capture=float(message['capture_monotonic'])

    def tick(self, now):
        if self.state=='WARMUP' and now-self.started>=self.startup_timeout:
            self.fail('startup_timeout',now)
        elif self.state=='ACTIVE' and now-self.last_capture>=self.result_timeout:
            self.fail('no_fresh_result_for_3s',now)
        return self.state

    def status(self, now):
        return dict(state=self.state,failure=self.failure,failed_at=self.failed_at,
                    capture_age=None if self.last_capture is None else now-self.last_capture,
                    retry_enabled=False,failure_policy='disable_crosswalk_continue_route')
