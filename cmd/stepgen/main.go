// stepgen: plan a stepper move and emit the step intervals a driver would be fed.
//
// The numbers this prints are the point of the tool. A move either fits its
// distance exactly or it does not, and the quantisation of a continuous profile
// into whole microseconds costs time that a driver will spend, so the tool
// reports that cost instead of rounding it away.
package main

import (
	"encoding/json"
	"flag"
	"fmt"
	"os"
	"strings"

	"github.com/youssef-volt/stepgen/internal/plan"
	"github.com/youssef-volt/stepgen/internal/schedule"
)

func main() {
	var (
		steps  = flag.Float64("steps", 10000, "move distance in steps")
		vmax   = flag.Float64("vmax", 2000, "maximum velocity in steps/s")
		accel  = flag.Float64("accel", 20000, "acceleration in steps/s^2")
		v0     = flag.Float64("vstart", 0, "velocity at the start of the move in steps/s")
		v1     = flag.Float64("vend", 0, "velocity at the end of the move in steps/s")
		table  = flag.Int("table", 0, "print the first and last N intervals (0 prints none)")
		asJSON = flag.Bool("json", false, "print the plan and the schedule as JSON")
	)
	flag.Parse()

	p, err := plan.Plan(*steps, *vmax, *accel, *v0, *v1)
	if err != nil {
		fmt.Fprintf(os.Stderr, "stepgen: %v\n", err)
		os.Exit(2)
	}
	s := schedule.Build(p)

	if *asJSON {
		out := struct {
			Steps       float64  `json:"steps"`
			VMax        float64  `json:"vmax"`
			Accel       float64  `json:"accel"`
			VStart      float64  `json:"vstart"`
			VEnd        float64  `json:"vend"`
			Peak        float64  `json:"peak_steps_per_s"`
			AccelSteps  float64  `json:"accel_steps"`
			CruiseSteps float64  `json:"cruise_steps"`
			DecelSteps  float64  `json:"decel_steps"`
			DurationUS  int64    `json:"analytic_us"`
			ScheduleUS  int64    `json:"schedule_us"`
			ErrorUS     int64    `json:"error_us"`
			Intervals   []uint32 `json:"intervals_us"`
		}{p.Distance, p.VMax, p.Accel, p.VStart, p.VEnd, p.Peak, p.AccelSteps, p.CruiseSteps,
			p.DecelSteps, s.AnalyticUS, s.TotalUS, s.ErrorUS, s.IntervalsUS}
		enc := json.NewEncoder(os.Stdout)
		enc.SetIndent("", "  ")
		if err := enc.Encode(out); err != nil {
			fmt.Fprintf(os.Stderr, "stepgen: %v\n", err)
			os.Exit(1)
		}
	} else {
		kinds := make([]string, 0, len(p.Phases))
		for _, ph := range p.Phases {
			kinds = append(kinds, fmt.Sprintf("%s(%g steps)", ph.Kind, ph.Steps))
		}
		fmt.Printf("phases:      %s\n", strings.Join(kinds, " -> "))
		fmt.Printf("peak:        %.1f steps/s\n", p.Peak)
		fmt.Printf("analytic:    %d us\n", s.AnalyticUS)
		fmt.Printf("schedule:    %d us\n", s.TotalUS)
		fmt.Printf("error:       %d us\n", s.ErrorUS)
		if *table > 0 {
			fmt.Println("intervals (first and last):")
			n := *table
			if n > len(s.IntervalsUS)/2 {
				n = len(s.IntervalsUS) / 2
			}
			for i := 0; i < n; i++ {
				fmt.Printf("  %6d  %d us\n", i, s.IntervalsUS[i])
			}
			for i := len(s.IntervalsUS) - n; i < len(s.IntervalsUS); i++ {
				fmt.Printf("  %6d  %d us\n", i, s.IntervalsUS[i])
			}
		}
	}

	// One line, greppable, with everything a reader would want to check.
	fmt.Printf("RESULT steps=%d peak_steps_per_s=%.1f phases=%d analytic_us=%d schedule_us=%d error_us=%d max_velocity_error=%.2f intervals=%d\n",
		int(p.Distance), p.Peak, len(p.Phases), s.AnalyticUS, s.TotalUS, s.ErrorUS, s.MaxVelocityError, len(s.IntervalsUS))
}
