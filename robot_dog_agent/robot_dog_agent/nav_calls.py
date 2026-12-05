"""Waiting for Nav2 with a time limit, holding the shared Nav2 lock only briefly. Plain Python.

BasicNavigator's goToPose / spin / cancelTask spin until Nav2 answers, with no limit, so a dog whose Nav2 has died
would hold the lock that two dogs share (nav2_robot.Nav2Robot nav_lock) for ever and freeze the other one too.
"""
import time

STEP = 0.5  # s of spinning per hold of the lock


def wait_future(spin, future, lock, total, step=STEP):
    """spin(future, timeout) under lock, at most `step` s at a time, until future.done() or `total` s have passed.
    True when it is done."""
    end = time.monotonic() + total
    while not future.done():
        if time.monotonic() > end:
            return False
        with lock:
            spin(future, step)
        time.sleep(0.005)  # let the other dog's thread take the lock in between
    return True
