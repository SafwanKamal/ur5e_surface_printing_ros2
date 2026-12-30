"""Optional independent rosbag2 process. No discovery wait in the CSV path."""
import os
import signal
import subprocess
import threading


class Bag:
    def __init__(self, csv_path, domain):
        self.path = csv_path.with_suffix('.bag')
        self.log = csv_path.with_suffix('.bag.log')
        self.stopping = False
        self.result = ''
        with self.log.open('xb') as output:
            self.proc = subprocess.Popen(
                ['ros2', 'bag', 'record', '-o', str(self.path), '--topics',
                 '/syringe/record', '/syringe/status', '/joint_states', '/tf', '/tf_static', '/clock'],
                stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
                env=dict(os.environ, ROS_DOMAIN_ID=str(domain)))

    def poll(self):
        if self.stopping:
            return self.result or 'Finalizing bag'
        if self.proc.poll() is None:
            return 'Bag running'
        return 'Bag exited • see '+self.log.name

    def finish(self):
        if self.stopping or self.proc.poll() is not None:
            return
        self.stopping = True
        # Do not make pump STOP wait for bag compression and disk I/O.
        threading.Thread(target=self._close, daemon=False).start()

    def _close(self):
        for sig, seconds in ((signal.SIGINT, 20), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
            try:
                os.killpg(self.proc.pid, sig)
                self.proc.wait(timeout=seconds)
                break
            except ProcessLookupError:
                break
            except subprocess.TimeoutExpired:
                continue
        ok = (self.path/'metadata.yaml').is_file() and self.proc.poll() in (0, -signal.SIGINT)
        self.result = 'Bag saved' if ok else 'Check bag • '+self.log.name
