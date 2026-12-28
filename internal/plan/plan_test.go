package plan

import (
	"math"
	"testing"
)

func almostEqual(a, b, tol float64) bool { return math.Abs(a-b) <= tol }

func TestTrapezoidReachesMaxVelocity(t *testing.T) {
	// 10000 steps at 2000 steps/s with 20000 steps/s^2: 50 steps to ramp up
	// (v^2/2a = 4e6/4e4 = 100 steps), 100 steps down, the rest at speed.
	p, err := Plan(10000, 2000, 20000, 0, 0)
	if err != nil {
		t.Fatalf("Plan: %v", err)
	}
	if !almostEqual(p.Peak, 2000, 1e-9) {
		t.Errorf("peak = %g, want 2000", p.Peak)
	}
	if !almostEqual(p.AccelSteps, 100, 1e-9) {
		t.Errorf("accel steps = %g, want 100", p.AccelSteps)
	}
	if !almostEqual(p.CruiseSteps, 9800, 1e-9) {
		t.Errorf("cruise steps = %g, want 9800", p.CruiseSteps)
	}
	want := 0.1 + 4.9 + 0.1 // 5.1 s
	if !almostEqual(p.Duration, want, 1e-9) {
		t.Errorf("duration = %g s, want %g", p.Duration, want)
	}
	if len(p.Phases) != 3 {
		t.Fatalf("phases = %d, want 3", len(p.Phases))
	}
}

func TestShortMoveIsTriangular(t *testing.T) {
	// 50 steps cannot reach 2000 steps/s: the ramps meet at 1000 steps/s,
	// because peak = sqrt(2 * a * d / 2) = sqrt(20000*50) = 1000.
	p, err := Plan(50, 2000, 20000, 0, 0)
	if err != nil {
		t.Fatalf("Plan: %v", err)
	}
	if !almostEqual(p.Peak, 1000, 1e-9) {
		t.Errorf("peak = %g, want 1000", p.Peak)
	}
	if p.CruiseSteps != 0 {
		t.Errorf("cruise steps = %g, want 0", p.CruiseSteps)
	}
	if !almostEqual(p.AccelSteps+p.DecelSteps, 50, 1e-9) {
		t.Errorf("ramps cover %g steps, want 50", p.AccelSteps+p.DecelSteps)
	}
	if !almostEqual(p.Duration, 0.1, 1e-9) { // 2 * 1000/20000
		t.Errorf("duration = %g s, want 0.1", p.Duration)
	}
}

func TestMoveThatStartsAndEndsAtSpeed(t *testing.T) {
	// Cruise only: no ramps at all.
	p, err := Plan(1000, 2000, 20000, 2000, 2000)
	if err != nil {
		t.Fatalf("Plan: %v", err)
	}
	if len(p.Phases) != 1 || p.Phases[0].Kind != "cruise" {
		t.Fatalf("phases = %+v, want a single cruise", p.Phases)
	}
	if !almostEqual(p.Duration, 0.5, 1e-9) {
		t.Errorf("duration = %g s, want 0.5", p.Duration)
	}
}

func TestDeceleratingMove(t *testing.T) {
	p, err := Plan(100, 2000, 20000, 2000, 0)
	if err != nil {
		t.Fatalf("Plan: %v", err)
	}
	if p.AccelSteps != 0 {
		t.Errorf("accel steps = %g, want 0", p.AccelSteps)
	}
	if !almostEqual(p.DecelSteps, 100, 1e-9) {
		t.Errorf("decel steps = %g, want 100", p.DecelSteps)
	}
	if !almostEqual(p.Duration, 0.1, 1e-9) {
		t.Errorf("duration = %g s, want 0.1", p.Duration)
	}
}

func TestImpossibleDecelerationIsAnError(t *testing.T) {
	// 2000 steps/s to a standstill needs 100 steps at this acceleration; 50 is
	// not enough and the planner must say so rather than clip the profile.
	if _, err := Plan(50, 2000, 20000, 2000, 0); err == nil {
		t.Fatal("expected an error for a move that cannot stop in the distance")
	}
}

func TestRejectsNonsense(t *testing.T) {
	cases := []struct {
		name                          string
		distance, vmax, accel, v0, v1 float64
	}{
		{"zero distance", 0, 2000, 20000, 0, 0},
		{"negative distance", -1, 2000, 20000, 0, 0},
		{"zero vmax", 100, 0, 20000, 0, 0},
		{"zero accel", 100, 2000, 0, 0, 0},
		{"start above vmax", 100, 2000, 20000, 3000, 0},
		{"negative start", 100, 2000, 20000, -5, 0},
	}
	for _, c := range cases {
		if _, err := Plan(c.distance, c.vmax, c.accel, c.v0, c.v1); err == nil {
			t.Errorf("%s: expected an error", c.name)
		}
	}
}

func TestTimeAtStepIsMonotonicAndEndsAtDuration(t *testing.T) {
	p, err := Plan(1000, 2000, 20000, 0, 0)
	if err != nil {
		t.Fatalf("Plan: %v", err)
	}
	previous := 0.0
	for i := 1; i <= 1000; i++ {
		tt := p.TimeAtStep(float64(i))
		if tt < previous {
			t.Fatalf("time went backwards at step %d: %g then %g", i, previous, tt)
		}
		previous = tt
	}
	if !almostEqual(p.TimeAtStep(1000), p.Duration, 1e-9) {
		t.Errorf("time at the last step = %g, duration = %g", p.TimeAtStep(1000), p.Duration)
	}
}

func TestVelocityAtStepMatchesTheRamps(t *testing.T) {
	p, err := Plan(10000, 2000, 20000, 0, 0)
	if err != nil {
		t.Fatalf("Plan: %v", err)
	}
	// Halfway up the 100-step ramp: v = sqrt(2 a s) = sqrt(2*20000*50) = 1414.2.
	if v := p.VelocityAtStep(50); !almostEqual(v, math.Sqrt(2e6), 1e-6) {
		t.Errorf("velocity at step 50 = %g, want %g", v, math.Sqrt(2e6))
	}
	if v := p.VelocityAtStep(5000); !almostEqual(v, 2000, 1e-6) {
		t.Errorf("velocity mid-cruise = %g, want 2000", v)
	}
	// The same distance from the other end of the move.
	if v := p.VelocityAtStep(9950); !almostEqual(v, math.Sqrt(2e6), 1e-6) {
		t.Errorf("velocity at step 9950 = %g, want %g", v, math.Sqrt(2e6))
	}
}
