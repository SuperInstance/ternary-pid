use ternary_pid::*;

#[test]
fn one_nan_sample_does_not_kill_the_controller() {
    let mut pid = TernaryPid::new(1.0, 0.1, 0.5);
    assert_eq!(pid.update(0.0, f64::NAN), 0);
    assert_eq!(pid.update(100.0, 0.0), 1);
}

#[test]
fn infinite_sample_is_ignored_too() {
    let mut pid = TernaryPid::new(1.0, 0.1, 0.5);
    assert_eq!(pid.update(0.0, f64::INFINITY), 0);
    assert_eq!(pid.update(100.0, 0.0), 1);
}

#[test]
fn bad_limits_give_zero_instead_of_panic_or_action() {
    for bad in [-1.0, f64::NAN] {
        let mut pid = TernaryPid::new(1.0, 1.0, 0.0);
        pid.integral_limit = bad;
        assert_eq!(pid.update(1.0, 0.0), 0);
        let mut pid = TernaryPid::new(1.0, 1.0, 0.0);
        if bad.is_nan() {
            pid.deadband = bad;
            assert_eq!(pid.update(1.0, 0.0), 0);
        }
    }
}

#[test]
fn unlimited_integral_cannot_overflow_into_nan() {
    let mut pid = TernaryPid::new(1.0, 0.0, 0.0);
    pid.integral_limit = f64::INFINITY;
    pid.update(f64::MAX, 0.0);
    pid.update(f64::MAX, 0.0);
    assert_eq!(pid.update(0.0, 1.0), -1);
}

#[test]
fn derivative_filter_keeps_running_inside_deadband() {
    let mut pid = TernaryPid::new(1.0, 0.0, 1.0);
    pid.deadband = 1.0;
    pid.update(0.0, 0.0);
    pid.update(100.0, 0.0); // big positive derivative
    for _ in 0..200 {
        pid.update(0.0, 0.0); // settled, inside the deadband
    }
    // error -2: old derivative has long decayed, so push backwards
    assert_eq!(pid.update(0.0, 2.0), -1);
}

/// Compare with a plain textbook PID on many random runs.
#[test]
fn matches_a_slow_reference() {
    let mut seed = 1u64;
    let mut rnd = move || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        (seed >> 40) as f64 / (1u64 << 24) as f64
    };
    for _ in 0..2000 {
        let (kp, ki, kd) = (rnd() * 4.0 - 2.0, rnd() - 0.5, rnd() * 4.0 - 2.0);
        let mut pid = TernaryPid::new(kp, ki, kd);
        pid.deadband = rnd();
        pid.integral_limit = rnd() * 5.0;
        pid.derivative_filter = rnd();
        let (mut sum, mut prev, mut filt) = (0.0f64, None::<f64>, 0.0f64);
        for _ in 0..50 {
            let bad = rnd() < 0.05;
            let m = if bad { f64::NAN } else { rnd() * 6.0 - 3.0 };
            let e = 0.0 - m;
            let want = if bad {
                0
            } else {
                if let Some(p) = prev {
                    filt = pid.derivative_filter * (e - p) + (1.0 - pid.derivative_filter) * filt;
                }
                let d = if prev.is_some() { filt } else { 0.0 };
                prev = Some(e);
                if e.abs() < pid.deadband {
                    sum *= 0.95;
                    0
                } else {
                    sum = (sum + e).clamp(-pid.integral_limit, pid.integral_limit);
                    let u = kp * e + ki * sum + kd * d;
                    (u > 0.0) as i8 - (u < 0.0) as i8
                }
            };
            assert_eq!(pid.update(0.0, m), want);
        }
    }
}
