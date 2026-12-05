import threading
import time

from robot_dog_agent.nav_calls import wait_future


class Future:
    def __init__(self, done_after=None):
        self.start, self.done_after = time.monotonic(), done_after

    def done(self):
        return self.done_after is not None and time.monotonic() - self.start >= self.done_after


def spin(future, timeout):
    time.sleep(min(timeout, 0.05))


def test_done_future_returns_true():
    assert wait_future(spin, Future(0.0), threading.Lock(), total=1.0) is True


def test_waits_until_done():
    t0 = time.monotonic()
    assert wait_future(spin, Future(0.2), threading.Lock(), total=2.0) is True
    assert 0.15 < time.monotonic() - t0 < 1.0


def test_gives_up_after_total():
    t0 = time.monotonic()
    assert wait_future(spin, Future(None), threading.Lock(), total=0.3) is False
    assert time.monotonic() - t0 < 0.6


def test_the_lock_is_free_between_spins():
    lock, got = threading.Lock(), []

    def other():
        time.sleep(0.05)
        with lock:            # must not wait for the whole 1 s
            got.append(time.monotonic())
    t = threading.Thread(target=other)
    t0 = time.monotonic()
    t.start()
    wait_future(spin, Future(None), lock, total=1.0, step=0.05)
    t.join()
    assert got and got[0] - t0 < 0.5
