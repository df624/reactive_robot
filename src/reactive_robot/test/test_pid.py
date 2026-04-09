"""Tests for the PID controller — runnable without ROS."""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from reactive_robot.pid import PID


def test_p_only():
    pid = PID(kp=1.0, ki=0.0, kd=0.0)
    out = pid.compute(error=2.0, dt=0.1)
    assert abs(out - 2.0) < 1e-9, f"Expected 2.0, got {out}"


def test_integral_accumulates():
    pid = PID(kp=0.0, ki=1.0, kd=0.0, integral_max=100.0)
    pid.compute(1.0, 0.1)
    pid.compute(1.0, 0.1)
    out = pid.compute(1.0, 0.1)
    # integral ≈ 0.3 after three steps of error=1 dt=0.1
    assert abs(out - 0.3) < 1e-6, f"Expected 0.3, got {out}"


def test_output_clamp():
    pid = PID(kp=10.0, ki=0.0, kd=0.0, output_min=-1.0, output_max=1.0)
    out = pid.compute(100.0, 0.1)
    assert out == 1.0, f"Expected clamped to 1.0, got {out}"
    out = pid.compute(-100.0, 0.1)
    assert out == -1.0, f"Expected clamped to -1.0, got {out}"


def test_reset_clears_integral():
    pid = PID(kp=0.0, ki=1.0, kd=0.0, integral_max=100.0)
    for _ in range(10):
        pid.compute(1.0, 0.1)
    pid.reset()
    out = pid.compute(0.0, 0.1)   # zero error after reset → zero output
    assert abs(out) < 1e-9, f"Expected 0.0 after reset, got {out}"


def test_derivative_zero_on_first_call():
    pid = PID(kp=0.0, ki=0.0, kd=10.0)
    out = pid.compute(5.0, 0.1)
    assert out == 0.0, f"D term should be 0 on first call, got {out}"


def test_derivative_nonzero_on_second_call():
    pid = PID(kp=0.0, ki=0.0, kd=1.0)
    pid.compute(0.0, 0.1)         # first call: D = 0, prev_error = 0
    out = pid.compute(1.0, 0.1)   # second call: D = (1-0)/0.1 = 10
    assert abs(out - 10.0) < 1e-6, f"Expected 10.0, got {out}"


def test_integral_anti_windup():
    pid = PID(kp=0.0, ki=1.0, kd=0.0, integral_max=0.5)
    for _ in range(100):
        pid.compute(1.0, 0.1)
    out = pid.compute(0.0, 0.1)
    # integral must be clamped at 0.5
    assert abs(out - 0.5) < 1e-6, f"Expected anti-windup clamp 0.5, got {out}"


if __name__ == '__main__':
    tests = [
        test_p_only,
        test_integral_accumulates,
        test_output_clamp,
        test_reset_clears_integral,
        test_derivative_zero_on_first_call,
        test_derivative_nonzero_on_second_call,
        test_integral_anti_windup,
    ]
    passed = 0
    for t in tests:
        try:
            t()
            print(f"  PASS  {t.__name__}")
            passed += 1
        except AssertionError as e:
            print(f"  FAIL  {t.__name__}: {e}")
        except Exception as e:
            print(f"  ERROR {t.__name__}: {e}")
    print(f"\n{passed}/{len(tests)} tests passed")
    sys.exit(0 if passed == len(tests) else 1)
