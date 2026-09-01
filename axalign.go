// Пакет axalign определяет реальную ориентацию акселерометра, установленного в
// транспортное средство.
//
// Две точки вычисления:
//
//   - Ускорение свободного падения на стоянке. Стоянку видно по зажиганию.
//     Так находим ось Z.
//   - Ускорение при разгоне и в повороте. Оно должно совпасть с ускорением,
//     посчитанным по координатам. Так находим оси X и Y.
//
// Align принимает телеметрию по возрастанию времени и возвращает те же
// показания в осях машины.
package axalign

import (
	"math"
	"time"

	"github.com/golang/geo/r3"
	"github.com/golang/geo/s2"
)

const (
	gravity = 9.8
	window  = 6 * time.Second

	earthRadius = 6371008.8
)

type (
	Vector3  = r3.Vector
	Ignition uint8
	axes     struct{ forward, left, up Vector3 }
)

const (
	IgnitionOff Ignition = iota
	IgnitionOn
	IgnitionRunning
	IgnitionRest
)

func (i Ignition) resting() bool { return i != IgnitionRunning }

type Sample struct {
	Time     time.Time
	Accel    Vector3
	Lat, Lon float64
	Ignition Ignition
}

// Align возвращает показания в осях машины: по одному на каждое входное и в том
// же порядке.
func Align(samples []Sample) []Vector3 {
	a := solveAxes(collect(samples))

	out := make([]Vector3, len(samples))
	for i, s := range samples {
		out[i] = Vector3{
			X: a.forward.Dot(s.Accel),
			Y: a.left.Dot(s.Accel),
			Z: a.up.Dot(s.Accel),
		}
	}

	return out
}

type (
	point struct {
		t  time.Time
		at s2.Point
	}
	reading struct {
		t time.Time
		a Vector3
	}
	drive struct {
		sensor  Vector3
		forward float64
		right   float64
	}
)

func collect(samples []Sample) (rest []Vector3, driving []drive) {
	var (
		points   []point
		readings []reading
	)

	for _, s := range samples {
		if s.Ignition.resting() {
			rest = append(rest, s.Accel)
		}

		cutoff := s.Time.Add(-window)
		readings = append(readings, reading{s.Time, s.Accel})
		for readings[0].t.Before(cutoff) {
			readings = readings[1:]
		}
		points = append(points, point{s.Time, s2.PointFromLatLng(s2.LatLngFromDegrees(s.Lat, s.Lon))})
		for points[0].t.Before(cutoff) {
			points = points[1:]
		}

		if d, ok := observe(points, readings); ok {
			driving = append(driving, d)
		}
	}

	return rest, driving
}

func observe(points []point, readings []reading) (drive, bool) {
	first, last := points[0], points[len(points)-1]
	span := last.t.Sub(first.t)
	if len(points) < 3 || span < window*3/4 {
		return drive{}, false
	}

	mid := points[len(points)/2]

	dt1 := mid.t.Sub(first.t).Seconds()
	dt2 := last.t.Sub(mid.t).Seconds()
	dist1 := first.at.Distance(mid.at).Radians() * earthRadius
	dist2 := mid.at.Distance(last.at).Radians() * earthRadius

	half := (dt1 + dt2) / 2
	speed := (dist1 + dist2) / (dt1 + dt2)
	forward := (dist2/dt2 - dist1/dt1) / half
	turn := -s2.TurnAngle(first.at, mid.at, last.at)
	right := speed * turn.Radians() / half

	return drive{
		sensor:  weightedMean(readings, first.t, mid.t, last.t),
		forward: forward,
		right:   right,
	}, true
}

func weightedMean(readings []reading, from, peak, to time.Time) Vector3 {
	var (
		sum       Vector3
		weightSum float64
	)

	for _, r := range readings {
		var w float64
		switch {
		case r.t.Before(from) || r.t.After(to):
			continue
		case r.t.Before(peak):
			w = r.t.Sub(from).Seconds() / peak.Sub(from).Seconds()
		default:
			w = to.Sub(r.t).Seconds() / to.Sub(peak).Seconds()
		}

		sum = sum.Add(r.a.Mul(w))
		weightSum += w
	}

	return sum.Mul(1 / weightSum)
}

func solveAxes(rest []Vector3, driving []drive) axes {
	up := meanGravity(rest)
	e1 := up.Ortho()
	e2 := up.Cross(e1)

	var sumX, sumY float64
	for _, d := range driving {
		horizontal := d.sensor.Sub(up.Mul(d.sensor.Dot(up)))
		px, py := horizontal.Dot(e1), horizontal.Dot(e2)

		sumX += d.forward*px - d.right*py
		sumY += d.right*px + d.forward*py
	}

	norm := math.Hypot(sumX, sumY)
	cos, sin := sumX/norm, sumY/norm
	forward := e1.Mul(cos).Add(e2.Mul(sin))
	left := e1.Mul(-sin).Add(e2.Mul(cos))

	return axes{forward: forward, left: left, up: up}
}

func meanGravity(rest []Vector3) Vector3 {
	sum := Vector3{}
	for _, accel := range rest {
		sum = sum.Add(accel.Normalize())
	}

	return sum.Normalize()
}
