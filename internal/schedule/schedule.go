// Package schedule turns a continuous-time profile into integer step intervals.
//
// A stepper driver is fed intervals, not velocities: "wait this many
// microseconds, then take one step". Quantising a continuous profile to whole
// microseconds loses time, and the loss is cumulative, so this package reports
// the difference between the analytic duration and the schedule it emits
// rather than hiding it.
package schedule

import (
	"math"

	"github.com/youssef-volt/stepgen/internal/plan"
)

// Schedule is a step train.
type Schedule struct {
	// IntervalsUS[i] is the delay, in whole microseconds, before step i+1.
	IntervalsUS []uint32
	// TotalUS is the sum of the intervals: the duration of the step train.
	TotalUS int64
	// AnalyticUS is the profile's duration rounded to whole microseconds.
	AnalyticUS int64
	// ErrorUS is TotalUS - AnalyticUS, the cost of quantising every interval.
	ErrorUS int64
	// MaxVelocityError is the largest difference between the velocity an
	// interval implies and the profile's velocity at the middle of that
	// interval, in steps/s. The first and last intervals are excluded: the
	// move starts and ends at a standstill, so the velocity changes by a large
	// fraction across those two steps and comparing one average against one
	// midpoint there measures the comparison, not the schedule.
	MaxVelocityError float64
}

// MinIntervalUS is the shortest interval the generator will emit. One
// microsecond is a stand-in for "faster than any software timer can drive";
// the limit is here so the schedule never emits a zero delay, which would make
// the step train unphysical.
const MinIntervalUS = 1

// Build quantises a profile into whole-microsecond intervals.
func Build(p plan.Profile) Schedule {
	steps := int(math.Round(p.Distance))
	s := Schedule{IntervalsUS: make([]uint32, 0, steps), AnalyticUS: int64(math.Round(p.Duration * 1e6))}

	var previous float64
	for i := 1; i <= steps; i++ {
		t := p.TimeAtStep(float64(i))
		interval := int64(math.Round((t - previous) * 1e6))
		if interval < MinIntervalUS {
			interval = MinIntervalUS
		}
		s.IntervalsUS = append(s.IntervalsUS, uint32(interval))
		s.TotalUS += interval
		previous = t

		// The velocity an interval implies, against the profile's own velocity
		// at the middle of that interval. This is the number that says whether
		// the quantisation is a rounding detail or a wrong move.
		if i > 1 && i < steps {
			implied := 1e6 / float64(interval)
			want := p.VelocityAtStep(float64(i) - 0.5)
			if d := math.Abs(implied - want); d > s.MaxVelocityError {
				s.MaxVelocityError = d
			}
		}
	}
	s.ErrorUS = s.TotalUS - s.AnalyticUS
	return s
}
