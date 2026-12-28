package schedule

import (
	"math"
	"testing"

	"github.com/youssef-volt/stepgen/internal/plan"
)

func build(t *testing.T, distance, vmax, accel, v0, v1 float64) (plan.Profile, Schedule) {
	t.Helper()
	p, err := plan.Plan(distance, vmax, accel, v0, v1)
	if err != nil {
		t.Fatalf("Plan: %v", err)
	}
	return p, Build(p)
}

func TestOneIntervalPerStep(t *testing.T) {
	_, s := build(t, 1000, 2000, 20000, 0, 0)
	if len(s.IntervalsUS) != 1000 {
		t.Fatalf("intervals = %d, want 1000", len(s.IntervalsUS))
	}
}

func TestTotalIsTheSumOfTheIntervals(t *testing.T) {
	_, s := build(t, 1000, 2000, 20000, 0, 0)
	var sum int64
	for _, v := range s.IntervalsUS {
		sum += int64(v)
	}
	if sum != s.TotalUS {
		t.Errorf("sum = %d, TotalUS = %d", sum, s.TotalUS)
	}
}

func TestQuantisationErrorIsSmallAndBounded(t *testing.T) {
	// One rounding per step, so the error cannot exceed a microsecond per step
	// and in practice is far smaller because the roundings cancel.
	p, s := build(t, 10000, 2000, 20000, 0, 0)
	if math.Abs(float64(s.ErrorUS)) > float64(len(s.IntervalsUS)) {
		t.Errorf("error = %d us over %d steps, worse than one microsecond per step", s.ErrorUS, len(s.IntervalsUS))
	}
	if want := int64(math.Round(p.Duration * 1e6)); s.AnalyticUS != want {
		t.Errorf("analytic = %d us, want %d", s.AnalyticUS, want)
	}
}

func TestCruiseIntervalsAreConstant(t *testing.T) {
	p, s := build(t, 10000, 2000, 20000, 0, 0)
	// The cruise covers steps 101..9900 at 2000 steps/s, so every interval in
	// the middle must be 500 us.
	for i := 200; i < 9000; i++ {
		if s.IntervalsUS[i] != 500 {
			t.Fatalf("interval %d = %d us, want 500", i, s.IntervalsUS[i])
		}
	}
	if p.Peak != 2000 {
		t.Fatalf("peak = %g, want 2000", p.Peak)
	}
}

func TestRampsAreMonotonic(t *testing.T) {
	_, s := build(t, 10000, 2000, 20000, 0, 0)
	for i := 1; i < 100; i++ {
		if s.IntervalsUS[i] > s.IntervalsUS[i-1] {
			t.Fatalf("accel interval %d grew: %d after %d", i, s.IntervalsUS[i], s.IntervalsUS[i-1])
		}
	}
	for i := 9901; i < 10000; i++ {
		if s.IntervalsUS[i] < s.IntervalsUS[i-1] {
			t.Fatalf("decel interval %d shrank: %d after %d", i, s.IntervalsUS[i], s.IntervalsUS[i-1])
		}
	}
}

func TestNeverEmitsAZeroInterval(t *testing.T) {
	// A move so fast that the interval would round to zero: the schedule must
	// clamp, and the velocity error is the price of that clamp.
	_, s := build(t, 1000, 5e6, 1e9, 0, 0)
	for i, v := range s.IntervalsUS {
		if v < MinIntervalUS {
			t.Fatalf("interval %d = %d us, below the floor", i, v)
		}
	}
}

func TestVelocityErrorStaysUnderAFewPercentInTheRamps(t *testing.T) {
	p, s := build(t, 10000, 2000, 20000, 0, 0)
	// The slowest step of this move is 1000 us, so one microsecond of rounding
	// is 0.1% there; the ramps' fastest interval is 250 us, so allow 2%.
	if s.MaxVelocityError > 0.02*p.Peak {
		t.Errorf("max velocity error = %g steps/s, more than 2%% of peak %g", s.MaxVelocityError, p.Peak)
	}
}

func TestDeterministic(t *testing.T) {
	_, a := build(t, 4321, 1750, 9000, 100, 250)
	_, b := build(t, 4321, 1750, 9000, 100, 250)
	if len(a.IntervalsUS) != len(b.IntervalsUS) {
		t.Fatalf("lengths differ: %d vs %d", len(a.IntervalsUS), len(b.IntervalsUS))
	}
	for i := range a.IntervalsUS {
		if a.IntervalsUS[i] != b.IntervalsUS[i] {
			t.Fatalf("interval %d differs: %d vs %d", i, a.IntervalsUS[i], b.IntervalsUS[i])
		}
	}
}

func TestTriangularMoveFitsTheDistance(t *testing.T) {
	p, s := build(t, 50, 2000, 20000, 0, 0)
	if len(s.IntervalsUS) != 50 {
		t.Fatalf("intervals = %d, want 50", len(s.IntervalsUS))
	}
	if math.Abs(float64(s.ErrorUS)) > 50 {
		t.Errorf("error = %d us, worse than one microsecond per step", s.ErrorUS)
	}
	if p.Peak >= 2000 {
		t.Errorf("peak = %g, want below vMax for a triangular move", p.Peak)
	}
}
