from drive_steps import Staircase


def run(plan, start_at=0.060, keep_rolling_to=0.045, gain=6.0, dt=0.1, limit=300.0):
    """A robot that needs start_at to start, keeps rolling down to keep_rolling_to, and lags 0.3 s."""
    t, speed, distance, rolling, commands = 0.0, 0.0, 0.0, False, []
    while t < limit and plan.phase != 'done':
        command = plan.update(t, speed, distance)
        commands.append(command)
        rolling = command >= start_at or (rolling and command >= keep_rolling_to)
        target = gain * (command - keep_rolling_to + 0.01) if rolling else 0.0
        speed += (target - speed) * dt / 0.3
        distance += speed * dt
        t += dt
    return commands, distance


def test_finds_where_it_starts_and_stops_rolling():
    plan = Staircase()
    commands, distance = run(plan)
    assert plan.breakaway == 0.060
    assert plan.rolling_stop == 0.040
    assert plan.reason == 'stopped rolling'
    assert max(commands) == 0.060 and commands[-1] == 0.0
    assert 0.060 in plan.speeds and plan.speeds[0.060]


def test_gives_up_without_motion_and_stops_on_limits():
    plan = Staircase(max_command=0.050)
    run(plan, start_at=0.200)
    assert plan.reason == 'reached max_command without rolling' and plan.breakaway is None
    plan = Staircase(max_distance=0.5)
    run(plan, gain=20.0)
    assert plan.reason.startswith('drove')
    plan = Staircase()
    assert plan.update(0.0, None, 0.0) == 0.0 and plan.reason == 'odometry stale'
