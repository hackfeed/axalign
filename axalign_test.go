package axalign

import (
	"math"
	"math/rand"
	"testing"
	"time"

	"github.com/golang/geo/s1"
	"github.com/golang/geo/s2"
)

func degrees(d float64) s1.Angle { return s1.Angle(d) * s1.Degree }

func mounting(roll, pitch, yaw float64) axes {
	rotate := func(v Vector3) Vector3 {
		p := s2.Point{Vector: v}
		p = s2.Rotate(p, s2.Point{Vector: Vector3{X: 1}}, degrees(roll))
		p = s2.Rotate(p, s2.Point{Vector: Vector3{Y: 1}}, degrees(pitch))
		p = s2.Rotate(p, s2.Point{Vector: Vector3{Z: 1}}, degrees(yaw))
		return p.Vector
	}
	return axes{
		forward: rotate(Vector3{X: 1}),
		left:    rotate(Vector3{Y: 1}),
		up:      rotate(Vector3{Z: 1}),
	}
}

func toSensor(m axes, v Vector3) Vector3 {
	return m.forward.Mul(v.X).Add(m.left.Mul(v.Y)).Add(m.up.Mul(v.Z))
}

func axisErrorDeg(got, want axes) float64 {
	worst := 0.0
	for _, pair := range [][2]Vector3{
		{got.forward, want.forward}, {got.left, want.left}, {got.up, want.up},
	} {
		if a := pair[0].Angle(pair[1]).Degrees(); a > worst {
			worst = a
		}
	}
	return worst
}

func move(p s2.Point, course, meters float64) s2.Point {
	pole := s2.PointFromLatLng(s2.LatLngFromDegrees(90, 0))
	target := s2.Rotate(pole, p, -degrees(course))
	return s2.InterpolateAtDistance(s1.Angle(meters/earthRadius), p, target)
}

func wave(amp, period, t float64) float64 { return amp * math.Sin(2*math.Pi*t/period) }

func waveRate(amp, period, t float64) float64 {
	return amp * (2 * math.Pi / period) * math.Cos(2*math.Pi*t/period)
}

func speed(t float64) float64   { return 12 + wave(6, 20, t) + wave(3, 9, t) }
func accel(t float64) float64   { return waveRate(6, 20, t) + waveRate(3, 9, t) }
func course(t float64) float64  { return wave(40, 25, t) + wave(15, 11, t) }
func turn(t float64) float64    { return waveRate(40, 25, t) + waveRate(15, 11, t) }
func lateral(t float64) float64 { return -speed(t) * degrees(turn(t)).Radians() }

const (
	parkTime   = 90.0
	driveTime  = 420.0
	posNoise   = 0.4
	accelNoise = 0.05
	slope      = 2.0
)

func generate(mount axes) []Sample {
	rng := rand.New(rand.NewSource(7))
	start := time.Date(2026, 3, 14, 8, 0, 0, 0, time.UTC)
	at := s2.PointFromLatLng(s2.LatLngFromDegrees(55.751244, 37.618423))

	var out []Sample
	for t := 0.0; t <= 2*parkTime+driveTime; t++ {
		var vehicle Vector3
		ignition := IgnitionOff

		switch dt := t - parkTime; {
		case dt >= 0 && dt < driveTime:
			vehicle = Vector3{X: accel(dt), Y: lateral(dt), Z: gravity}
			ignition = IgnitionRunning
			at = move(at, course(dt), speed(dt))
		case dt >= driveTime:
			tilt := s2.Point{Vector: Vector3{Z: 1}}
			tilt = s2.Rotate(tilt, s2.Point{Vector: Vector3{X: 1}}, degrees(slope))
			tilt = s2.Rotate(tilt, s2.Point{Vector: Vector3{Y: 1}}, -degrees(slope))
			vehicle = tilt.Mul(gravity)
			ignition = IgnitionRest
		default:
			vehicle = Vector3{Z: gravity}
		}

		raw := toSensor(mount, vehicle)

		noisy := move(at, 0, rng.NormFloat64()*posNoise)
		noisy = move(noisy, 90, rng.NormFloat64()*posNoise)
		ll := s2.LatLngFromPoint(noisy)

		out = append(out, Sample{
			Time: start.Add(time.Duration(t * float64(time.Second))),
			Accel: Vector3{
				X: raw.X + rng.NormFloat64()*accelNoise,
				Y: raw.Y + rng.NormFloat64()*accelNoise,
				Z: raw.Z + rng.NormFloat64()*accelNoise,
			},
			Lat:      ll.Lat.Degrees(),
			Lon:      ll.Lng.Degrees(),
			Ignition: ignition,
		})
	}
	return out
}

func TestRecoversMounting(t *testing.T) {
	cases := []struct {
		name             string
		roll, pitch, yaw float64
	}{
		{"боком", 0, 0, 90},
		{"на боку", 90, 0, 0},
		{"вверх ногами и задом наперёд", 180, 0, 180},
		{"произвольный угол", 37, -21, 143},
	}
	for _, c := range cases {
		t.Run(c.name, func(t *testing.T) {
			want := mounting(c.roll, c.pitch, c.yaw)
			got := solveAxes(collect(generate(want)))
			if e := axisErrorDeg(got, want); e > 2 {
				t.Errorf("ошибка осей %.2f°, ожидалось не больше 2", e)
			}
		})
	}
}

func TestAlignedOutput(t *testing.T) {
	samples := generate(mounting(37, -21, 143))
	out := Align(samples)

	if len(out) != len(samples) {
		t.Fatalf("получено %d показаний на %d записей", len(out), len(samples))
	}

	var worstRest, worstDrive float64
	for i, s := range samples {
		want := Vector3{Z: gravity}
		if s.Ignition == IgnitionRunning {
			dt := float64(i) - parkTime
			want = Vector3{X: accel(dt), Y: lateral(dt), Z: gravity}
		}
		e := out[i].Sub(want).Norm()
		if s.Ignition == IgnitionRunning && e > worstDrive {
			worstDrive = e
		} else if s.Ignition != IgnitionRunning && e > worstRest {
			worstRest = e
		}
	}
	if worstRest > 0.7 {
		t.Errorf("худшая ошибка на стоянке %.2f м/с², ожидалось не больше 0.7", worstRest)
	}
	if worstDrive > 0.9 {
		t.Errorf("худшая ошибка в движении %.2f м/с², ожидалось не больше 0.9", worstDrive)
	}
}
