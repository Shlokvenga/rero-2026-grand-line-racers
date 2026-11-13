"""YOUR CONTROLLER. This and answers.yaml are the only files that count.

control() is called 100 times a second. Everything must live in this one file.
Allowed imports: math, numpy, collections, itertools, functools. Nothing else.
"""


def control(sensors, dt, state):
    """
    sensors: 8 floats in [0, 1], index 0 = leftmost. High means that sensor sees the line.
    dt:      seconds since the last call (always 0.01)
    state:   a dict that is empty at the start of a run and is yours to keep things in
    returns: (left_motor, right_motor), each in [-1, 1]
    """
    # Starter: steer towards whichever side sees more line. It gets around the
    # Boardwalk on a good day. The island will need much better than this.
    left_side = sum(sensors[:4])
    right_side = sum(sensors[4:])
    steer = 0.25 * (left_side - right_side)
    return 0.30 - steer, 0.30 + steer
