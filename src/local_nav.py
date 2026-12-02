
"""
=========================================================
            LOCAL NAVIGATION -- local_nav.py
=========================================================

Inputs:
    prox:      7 horizontal proximity sensor values
    ground:    2 ground sensor values (left, right)
    threshold: horizontal obstacle detection threshold

Outputs:
    None              Local navigation does not take control.
    (left, right)     Local navigation overrides motor commands.
    (0, 0)            Black border detected.

Author: Laurent Duret
Date: 17 November 2026
"""

# =======================================================
# PARAMETERS
# =======================================================

FOLLOW_THRESHOLD = 3000
PARKING_THRESHOLD = 4600
GROUND_BLACK_THRESHOLD = 400

FORWARD_SPEED = 120

CLEAR_LIMIT = 5


# Roue extérieure = celle qui avance, du côté opposé au virage
# Roue intérieure = celle du côté vers lequel on tourne
OUTER_FAR,  OUTER_NEAR  = 120, 80    # strength = 0 -> 1
INNER_FAR,  INNER_NEAR  = 100, -80   # 120/100 ≈ tout droit ; 80/-80 = pivot

# > 1 : reste plus longtemps proche du tout droit, puis tourne vite
STRENGTH_EXPONENT = 0.9

# Sensor value at which avoidance reaches maximum intensity
MAX_OBSTACLE_VALUE = 5000

# =======================================================
# INTERNAL STATE
# =======================================================

_avoiding = False
_clear_count = 0
_direction = "right"

# =======================================================
# HELPER FUNCTIONS
# =======================================================

def obstacle_detected(prox, threshold):
    """Detect obstacles using the five front sensors."""

    sensors = [value > threshold for value in prox[:5]]
    return any(sensors), sensors


SENSOR_OFFSET = 100  # To be calibrated


def choose_direction(prox, threshold):
    """Choose the direction with the least detected obstacle."""

    left_strength = sum(prox[:3])
    right_strength = sum(prox[2:5])

    right_strength -= SENSOR_OFFSET

    if left_strength > right_strength:
        return "right"
    elif right_strength > left_strength:
        return "left"
    else:
        return "right"


def obstacle_strength(prox, threshold):
    """
    Estimate obstacle intensity from the strongest front sensor.
    Returns a value between 0 and 1.
    """

    span = max(1, MAX_OBSTACLE_VALUE - threshold)
    strength = (max(prox[:5]) - threshold) / span
    return max(0.0, min(1.0, strength))


def motor_command(direction, strength):
    """
    Adapt steering intensity according to obstacle proximity.
    """

    s = strength ** STRENGTH_EXPONENT

    outer = int(OUTER_FAR + s * (OUTER_NEAR - OUTER_FAR))
    inner = int(INNER_FAR + s * (INNER_NEAR - INNER_FAR))

    if direction == "right":
        return outer, inner        # roue gauche extérieure
    elif direction == "left":
        return inner, outer
    return FORWARD_SPEED, FORWARD_SPEED


# =======================================================
# MAIN LOCAL NAVIGATION INTERFACE
# =======================================================

def avoid(prox, ground, threshold):
    """
    Decide whether local navigation must override motor control.

    Args:
        prox: 7 horizontal proximity sensor values.
        ground: 2 ground sensor values.
        threshold: horizontal obstacle detection threshold.

    Returns:
        None: no obstacle, normal motion can continue.
        (left, right): override motor commands.
        (0, 0): black border detected.
    """

    global _avoiding, _clear_count, _direction

    # 1. Ground detection (black border)
    if GROUND_BLACK_THRESHOLD is not None:
        if any(value < GROUND_BLACK_THRESHOLD for value in ground):
            return (0, 0)

    # 2. Horizontal obstacle detection
    obstacle, sensors = obstacle_detected(prox, threshold)

    # 3. Start obstacle avoidance
    if not _avoiding and obstacle:
        _avoiding = True
        _clear_count = 0
        _direction = choose_direction(prox, threshold)

    # 4. Update avoidance state
    if _avoiding:

        if obstacle:
            _clear_count = 0
        else:
            _clear_count += 1

        # Resume normal navigation only after
        # several consecutive clear readings.
        if _clear_count >= CLEAR_LIMIT:
            _avoiding = False
            _clear_count = 0
            return None

        # 5. Adapt motor commands to obstacle intensity
        strength = obstacle_strength(prox, threshold)

        return motor_command(_direction, strength)

    return None


def reset():
    """Reset internal navigation state."""

    global _avoiding, _clear_count, _direction

    _avoiding = False
    _clear_count = 0
    _direction = "right"



# =======================================================
# TEST MODULE
# =======================================================

if __name__ == "__main__":

    from tdmclient import ClientAsync
    
    # Select the threshold to test here.    
    TEST_THRESHOLD = FOLLOW_THRESHOLD

    with ClientAsync() as client:

        async def test_sensors():

            with await client.lock() as node:

                await node.wait_for_variables({
                    "prox.horizontal",
                    "prox.ground.delta",
                    "motor.left.target",
                    "motor.right.target"
                })

                print("Thymio connected!")
                print("Starting obstacle avoidance test...")
                print(f"Detection threshold: {TEST_THRESHOLD}")

                reset()

                try:
                    
                    while True:

                        prox = list(node.v.prox.horizontal)
                        ground = list(node.v.prox.ground.delta)

                        left, right = FORWARD_SPEED, FORWARD_SPEED

                        override = avoid(prox, ground, TEST_THRESHOLD)

                        if override is not None:
                            left, right = override
                            state = "LOCAL NAV OVERRIDE"

                            direction = _direction
                            strength = obstacle_strength(prox, TEST_THRESHOLD)

                        else:
                            state = "GLOBAL NAV"
                            direction = "-"
                            strength = 0

                        node.v.motor.left.target = left
                        node.v.motor.right.target = right
                        node.flush()

                        print(
                            f"{state} | "
                            f"Direction: {direction} | "
                            f"Strength: {strength:.2f} | "
                            f"Prox: {prox[:5]} | "
                            f"Motors: ({left}, {right})"
                        )

                        await client.sleep(0.1)


                finally:
                    node.v.motor.left.target = 0
                    node.v.motor.right.target = 0
                    node.flush()
                    print("Motors stopped.")

        client.run_async_program(test_sensors)