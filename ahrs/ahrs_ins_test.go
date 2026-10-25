package ahrs

import (
	"math"
	"testing"
)

// TestINSAHRSAttitudeAtRest is the contract between the daemon and INSAHRS
// that TestKalmanAHRSAttitudeAtRest is for KalmanAHRS: fed the drivers'
// accelerometer with the sensor quaternion and calibrations the daemon hands
// SimpleState, standing still with no GPS fix (the hangar), it settles on the
// attitude SimpleState reports, with the same g-load and slip.
func TestINSAHRSAttitudeAtRest(t *testing.T) {
	const (
		dt   = 0.05
		secs = 60.0
		tol  = 0.5 // deg
	)
	tilt := func(deg float64, axis [3]float64) [4]float64 {
		h := deg * Deg / 2
		return [4]float64{math.Cos(h), axis[0] * math.Sin(h), axis[1] * math.Sin(h), axis[2] * math.Sin(h)}
	}
	cases := []struct {
		name        string
		q           [4]float64
		roll, pitch float64
		aNorm       float64
	}{
		{"level, chip aligned", [4]float64{1, 0, 0, 0}, 0, 0, 1},
		{"hangar attitude, chip aligned", [4]float64{1, 0, 0, 0}, 0, 9, 1},
		{"chip tilted 17 deg about the wing", tilt(17, [3]float64{0, 1, 0}), 0, 9, 1},
		{"chip tilted 17 deg about the nose", tilt(17, [3]float64{1, 0, 0}), 3, 9, 1},
		{"I-RVDX sensor quaternion", [4]float64{0.0008540788764084712, 0.14747589890389523, -0.005727889129517793, 0.989048695022907}, 0, 9, 1},
		{"chip yawed 90 and tilted 20", [4]float64{0.6963642, 0.1227878, 0.1227878, 0.6963642}, -5, 4, 1},
		{"accelerometer reading 0.877 g", tilt(17, [3]float64{0, 1, 0}), 0, 9, 0.877},
	}
	for _, c := range cases {
		a := atRest(c.q, c.roll*Deg, c.pitch*Deg, c.aNorm)
		cal := atRest(c.q, 0, 0, c.aNorm)
		d := [3]float64{0, 0, 0}
		simple := NewSimpleAHRS()
		simple.SetCalibrations(&cal, &d)
		simple.SetSensorQuaternion(&c.q)
		ins := NewINSAHRS()
		ins.SetCalibrations(&cal, &d)
		ins.SetSensorQuaternion(&c.q)
		sm, im := NewMeasurement(), NewMeasurement()
		for i := 0; float64(i)*dt < secs; i++ {
			for _, m := range []*Measurement{sm, im} {
				m.T = 1000 + float64(i)*dt
				m.SValid = true
				m.A1, m.A2, m.A3 = a[0], a[1], a[2]
			}
			simple.Compute(sm)
			ins.Compute(im)
		}
		ir, ip, _ := ins.RollPitchHeading()
		t.Logf("%s: truth %.1f/%.1f  ins %.2f/%.2f (tilt sigma %.2f, valid %v)", c.name, c.roll, c.pitch, ir/Deg, ip/Deg, ins.tiltSigma()/Deg, ins.Valid())
		if math.Abs(ir/Deg-c.roll) > tol || math.Abs(ip/Deg-c.pitch) > tol || !ins.Valid() {
			t.Errorf("%s: roll/pitch %.2f/%.2f valid %v, want %.1f/%.1f and valid", c.name, ir/Deg, ip/Deg, ins.Valid(), c.roll, c.pitch)
		}
		if math.Abs(ins.GLoad()-simple.GLoad()) > 0.01 || math.Abs(ins.SlipSkid()-simple.SlipSkid()) > 0.5 {
			t.Errorf("%s: g-load %.3f slip/skid %.2f, want %.3f %.2f as SimpleState", c.name, ins.GLoad(), ins.SlipSkid(), simple.GLoad(), simple.SlipSkid())
		}
		if g := ins.GetSensorQuaternion(); math.Abs(g[0]*c.q[0]+g[1]*c.q[1]+g[2]*c.q[2]+g[3]*c.q[3]) < 0.9999 {
			t.Errorf("%s: GetSensorQuaternion %v, want %v", c.name, *g, c.q)
		}
	}
}

// TestINSAHRSThroughAerobaticFigures flies TestKalmanAHRSThroughAerobaticFigures'
// figures and sensor errors through INSAHRS.  The attitude stays within
// insWorstIdeal of the truth with ideal sensors and insWorst with the sensor
// errors, is back within insBack of its accuracy before the figure from 5 s
// after it, and is Valid while more than aeroWrong off for no longer than
// insValidWrong.
//
// Measured: before the figures 0.4 deg (KalmanAHRS 1.5); with ideal sensors
// worst 4.7 deg (the 4 s aileron roll; the loop 2.2, the inverted pass without
// GPS 2.2, the vertical line 1.3).  A gyro reading 3% high costs 8-9 deg in
// the rolls: without a magnetometer nothing but the gyro holds the attitude
// through 360 deg in 4 s, and the error only shows in the GPS velocity after.
// GyroScaleSigma keeps that honest: Valid while wrong 0.3 s at worst, where
// with it 0 the same roll is called valid for 20 s.
func TestINSAHRSThroughAerobaticFigures(t *testing.T) {
	const (
		insWorstIdeal = 6.0  // deg
		insWorst      = 10.0 // deg
		insBack       = 1.5  // deg
		insValidWrong = 1.0  // s
	)
	for _, fig := range aeroFigures {
		for _, sens := range aeroSensorCases {
			fig, sens := fig, sens
			t.Run(fig.name+", "+sens.name, func(t *testing.T) {
				t.Parallel()
				k := NewINSAHRS()
				c, d, q := [3]float64{0, 0, 1}, [3]float64{0, 0, 0}, [4]float64{1, 0, 0, 0}
				k.SetCalibrations(&c, &d)
				k.SetSensorQuaternion(&q)
				r := flyAerobaticEngine(fig, sens, k)
				t.Logf("ins: before %4.1f  worst %5.1f  after %4.1f deg, valid while wrong %4.1f s", r.before, r.worst, r.after, r.validWrong)
				limit := insWorst
				if sens.name == aeroSensorCases[0].name {
					limit = insWorstIdeal
				}
				if r.worst > limit {
					t.Errorf("attitude off by up to %.1f deg through the figure, want at most %.1f", r.worst, limit)
				}
				if r.after > r.before+insBack {
					t.Errorf("attitude off by %.1f deg from 5 s after the figure, %.1f before it", r.after, r.before)
				}
				if r.validWrong > insValidWrong {
					t.Errorf("Valid for %.2f s while more than %.0f deg off, want at most %.1f", r.validWrong, aeroWrong, insValidWrong)
				}
			})
		}
	}
}
