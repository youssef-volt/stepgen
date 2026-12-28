// Package plan turns a move into a trapezoidal velocity profile.
//
// The profile is continuous-time: distances in steps, velocities in steps per
// second, acceleration in steps per second squared. Turning it into integer
// microsecond step intervals is the schedule package's job, and keeping the two
// apart is what makes the arithmetic checkable against closed forms.
package plan

import (
	"errors"
	"fmt"
	"math"
)

// Phase is one leg of the profile.
type Phase struct {
	Kind  string  // "accel", "cruise" or "decel"
	Steps float64 // steps travelled in this phase
	V0    float64 // steps/s at the start of the phase
	V1    float64 // steps/s at the end of the phase
}

// Profile is a complete single move.
type Profile struct {
	Distance float64
	VMax     float64
	Accel    float64
	VStart   float64
	VEnd     float64

	Peak   float64 // the highest velocity actually reached
	Phases []Phase

	AccelSteps  float64
	CruiseSteps float64
	DecelSteps  float64

	Duration float64 // seconds, continuous time
}

// Plan computes the profile for one move.
//
// A move that is too short to reach VMax is triangular: the peak is solved from
// the two ramps meeting, which is the case a naive planner gets wrong by
// clipping the trapezoid and losing distance.
func Plan(distance, vMax, accel, vStart, vEnd float64) (Profile, error) {
	switch {
	case distance <= 0:
		return Profile{}, fmt.Errorf("distance must be positive, got %g steps", distance)
	case vMax <= 0:
		return Profile{}, fmt.Errorf("vMax must be positive, got %g steps/s", vMax)
	case accel <= 0:
		return Profile{}, fmt.Errorf("accel must be positive, got %g steps/s^2", accel)
	case vStart < 0 || vEnd < 0:
		return Profile{}, errors.New("vStart and vEnd cannot be negative")
	case vStart > vMax || vEnd > vMax:
		return Profile{}, fmt.Errorf("vStart (%g) and vEnd (%g) must not exceed vMax (%g)", vStart, vEnd, vMax)
	}

	p := Profile{Distance: distance, VMax: vMax, Accel: accel, VStart: vStart, VEnd: vEnd}

	accelDist := (vMax*vMax - vStart*vStart) / (2 * accel)
	decelDist := (vMax*vMax - vEnd*vEnd) / (2 * accel)

	if accelDist+decelDist <= distance {
		p.Peak = vMax
		p.AccelSteps = accelDist
		p.DecelSteps = decelDist
		p.CruiseSteps = distance - accelDist - decelDist
	} else {
		// Triangular: the two ramps meet at a peak below vMax.
		peakSq := (2*accel*distance + vStart*vStart + vEnd*vEnd) / 2
		peak := math.Sqrt(peakSq)
		if peak < vStart || peak < vEnd {
			return Profile{}, fmt.Errorf("cannot decelerate from %g to %g steps/s in %g steps", vStart, vEnd, distance)
		}
		p.Peak = peak
		p.AccelSteps = (peak*peak - vStart*vStart) / (2 * accel)
		p.DecelSteps = (peak*peak - vEnd*vEnd) / (2 * accel)
		p.CruiseSteps = distance - p.AccelSteps - p.DecelSteps
		if p.CruiseSteps < 1e-9 {
			p.CruiseSteps = 0
		}
	}

	if p.AccelSteps > 0 {
		p.Phases = append(p.Phases, Phase{Kind: "accel", Steps: p.AccelSteps, V0: vStart, V1: p.Peak})
	}
	if p.CruiseSteps > 0 {
		p.Phases = append(p.Phases, Phase{Kind: "cruise", Steps: p.CruiseSteps, V0: p.Peak, V1: p.Peak})
	}
	if p.DecelSteps > 0 {
		p.Phases = append(p.Phases, Phase{Kind: "decel", Steps: p.DecelSteps, V0: p.Peak, V1: vEnd})
	}

	p.Duration = (p.Peak-vStart)/accel + p.CruiseSteps/p.Peak + (p.Peak-vEnd)/accel
	if p.Peak == 0 {
		return Profile{}, errors.New("profile has zero peak velocity")
	}
	return p, nil
}

// TimeAtStep returns the time, in seconds from the start of the move, at which
// the given distance from the start is reached. It inverts the profile
// analytically, which is why the schedule can be checked against closed forms
// instead of against itself.
func (p Profile) TimeAtStep(s float64) float64 {
	if s <= 0 {
		return 0
	}
	if s >= p.Distance {
		return p.Duration
	}
	a := p.Accel
	tAccel := (p.Peak - p.VStart) / a
	if s <= p.AccelSteps {
		// s = v0 t + a t^2 / 2
		return (-p.VStart + math.Sqrt(p.VStart*p.VStart+2*a*s)) / a
	}
	if s <= p.AccelSteps+p.CruiseSteps {
		return tAccel + (s-p.AccelSteps)/p.Peak
	}
	// Deceleration: s_rel = peak t - a t^2 / 2
	sRel := s - p.AccelSteps - p.CruiseSteps
	return tAccel + p.CruiseSteps/p.Peak + (p.Peak-math.Sqrt(p.Peak*p.Peak-2*a*sRel))/a
}

// VelocityAtStep returns the profile's velocity at a distance from the start.
func (p Profile) VelocityAtStep(s float64) float64 {
	if s <= 0 {
		return p.VStart
	}
	if s >= p.Distance {
		return p.VEnd
	}
	if s <= p.AccelSteps {
		return math.Sqrt(p.VStart*p.VStart + 2*p.Accel*s)
	}
	if s <= p.AccelSteps+p.CruiseSteps {
		return p.Peak
	}
	sRel := s - p.AccelSteps - p.CruiseSteps
	return math.Sqrt(p.VEnd*p.VEnd + 2*p.Accel*(p.DecelSteps-sRel))
}
